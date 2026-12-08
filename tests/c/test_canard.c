/*
 * Unit tests for c/core/dc_canard.c and c/core/dc_canard.h (libcanard 0.2 shim).
 */
#include "dronecan_core.h"
#include "dc_canard.h"
#include "dc_test.h"

static uint8_t c_arena_rx[8192];
static uint8_t c_arena_tx[8192];
static uint8_t c_arena_small[64];

typedef struct {
    unsigned rx_count;
    uint16_t last_dtid;
    uint16_t last_len;
    uint8_t last_src;
    uint8_t last_tid;
    uint8_t last_type;
    bool last_canfd;
    bool last_tao;
    uint8_t last_data[256];
    bool accept_enabled;
    uint64_t accept_sig;
} c_ctx_t;

static c_ctx_t g_cctx;

static bool c_should_accept(const CanardInstance* ins, uint64_t* out_sig, uint16_t dtid,
                            CanardTransferType type, uint8_t src)
{
    (void)ins; (void)type; (void)src;
    c_ctx_t* c = (c_ctx_t*)canardGetUserReference(ins);
    if (c == NULL || !c->accept_enabled) return false;
    if (dtid == 999U) return false;
    *out_sig = c->accept_sig ? c->accept_sig : (0x0102030405060700ULL | dtid);
    return true;
}

static void c_on_rx(CanardInstance* ins, CanardRxTransfer* t)
{
    c_ctx_t* c = (c_ctx_t*)canardGetUserReference(ins);
    if (c == NULL) return;
    c->rx_count++;
    c->last_dtid = t->data_type_id;
    c->last_len = t->payload_len;
    c->last_src = t->source_node_id;
    c->last_tid = t->transfer_id;
    c->last_type = t->transfer_type;
#if CANARD_ENABLE_CANFD
    c->last_canfd = t->canfd;
#endif
#if CANARD_ENABLE_TAO_OPTION
    c->last_tao = t->tao;
#endif
    if (t->payload_head != NULL && t->payload_len <= sizeof c->last_data) {
        memcpy(c->last_data, t->payload_head, t->payload_len);
    }
    canardReleaseRxTransferPayload(ins, t);
}

/* @verifies REQ-CANARD-HLR-001, REQ-CANARD-LLR-001, REQ-CANARD-LLR-002 [normal, robustness] (canard_init_and_id) */
static void canard_init_and_id(void)
{
    static CanardInstance ins;
    memset(&g_cctx, 0, sizeof g_cctx);

    /* Unaligned arena pointer (mem_arena + 1) aligns upward to 8 bytes cleanly. */
    canardInit(&ins, c_arena_rx + 1, sizeof c_arena_rx - 1U, c_on_rx, c_should_accept, &g_cctx);
    DC_CHECK(canardGetUserReference(&ins) == &g_cctx);
    DC_CHECK(canardGetLocalNodeID(&ins) == 0U);
    /* Invalid IDs while local node ID == 0 (id == 0 and id > 127) are ignored. */
    canardSetLocalNodeID(&ins, 0U);
    DC_CHECK(canardGetLocalNodeID(&ins) == 0U);
    canardSetLocalNodeID(&ins, 128U);
    DC_CHECK(canardGetLocalNodeID(&ins) == 0U);
    canardSetLocalNodeID(&ins, 42U);
    DC_CHECK(canardGetLocalNodeID(&ins) == 42U);
    canardSetLocalNodeID(&ins, 200U); /* already set -> ignored */
    DC_CHECK(canardGetLocalNodeID(&ins) == 42U);
    canardForgetLocalNodeID(&ins);
    DC_CHECK(canardGetLocalNodeID(&ins) == 0U);

#ifndef SFWA_QA_TARGET_TEST
    /* Oversized host arena (> 0xFFF0 blocks) caps block pool cleanly at 0xFFF0. */
    static uint8_t big_canard_arena[6 * 1024 * 1024];
    canardInit(&ins, big_canard_arena, sizeof big_canard_arena, NULL, NULL, NULL);
    DC_CHECK(canardGetPoolAllocatorStatistics(&ins).capacity_blocks == 0xFFF0U);
#endif

    const CanardPoolAllocatorStatistics st = canardGetPoolAllocatorStatistics(&ins);
    DC_CHECK(st.capacity_blocks > 0U && st.current_usage_blocks == 0U);

    /* NULL arena / tiny arena (< 8 bytes, and < fixed overhead) initialize gracefully with 0 blocks. */
    canardInit(&ins, NULL, 0U, NULL, NULL, NULL);
    DC_CHECK(canardGetPoolAllocatorStatistics(&ins).capacity_blocks == 0U);
    canardInit(&ins, c_arena_small + 1, 3U, NULL, NULL, NULL);
    DC_CHECK(canardGetPoolAllocatorStatistics(&ins).capacity_blocks == 0U);
    canardInit(&ins, c_arena_small, sizeof c_arena_small, NULL, NULL, NULL);
    DC_CHECK(canardGetPoolAllocatorStatistics(&ins).capacity_blocks == 0U);

    /* Seed cache: > DC_CANARD_SEED_CACHE (8) distinct signatures exercises both cache hits and FIFO wrap! */
    canardInit(&ins, c_arena_tx, sizeof c_arena_tx, NULL, NULL, NULL);
    canardSetLocalNodeID(&ins, 10U);
    uint8_t tid = 0U;
    uint8_t pay[2] = {1U, 2U};
    for (unsigned k = 0U; k < 12U; k++) {
        const uint64_t sig = 0x1111111111111100ULL + (k % 10U);
        const int16_t r = canardBroadcast(&ins, sig, (uint16_t)(1000U + k), &tid, 16U, pay, 2U
#if CANARD_ENABLE_DEADLINE
                                          , 0ULL
#endif
#if CANARD_MULTI_IFACE
                                          , 1U
#endif
#if CANARD_ENABLE_CANFD
                                          , false
#endif
        );
        DC_CHECK(r == 1);
        canardPopTxQueue(&ins);
    }
}

/* @verifies REQ-CANARD-HLR-002, REQ-CANARD-LLR-003, REQ-CANARD-LLR-004, REQ-CANARD-LLR-005 [normal, robustness] (canard_tx_and_rx) */
static void canard_tx_and_rx(void)
{
    static CanardInstance tx, rx;
    memset(&g_cctx, 0, sizeof g_cctx);
    g_cctx.accept_enabled = true;

    canardInit(&tx, c_arena_tx, sizeof c_arena_tx, NULL, NULL, NULL);
    canardInit(&rx, c_arena_rx, sizeof c_arena_rx, c_on_rx, c_should_accept, &g_cctx);
    canardSetLocalNodeID(&tx, 10U);
    canardSetLocalNodeID(&rx, 20U);

    /* Empty TX queue peek (twice to exercise cached empty hit) & deadline. */
    DC_CHECK(canardPeekTxQueue(&tx) == NULL);
    DC_CHECK(canardPeekTxQueue(&tx) == NULL);
#if CANARD_ENABLE_DEADLINE
    DC_CHECK(canardPeekTxQueueDeadline(&tx) == 0ULL);
#endif

    /* BroadcastObj and RequestOrRespondObj + NULL transfer_id robustness. */
    CanardTxTransfer tr;
    canardInitTxTransfer(&tr);
    uint8_t tid = 0U;
    uint8_t pay[100];
    for (unsigned i = 0U; i < sizeof pay; i++) pay[i] = (uint8_t)(i + 3U);
    tr.transfer_type = CanardTransferTypeBroadcast;
    tr.data_type_signature = 0x01020304050607D0ULL;
    tr.data_type_id = 2000U;
    tr.inout_transfer_id = &tid;
    tr.priority = 16U;
    tr.payload = pay;
    tr.payload_len = 30U;
#if CANARD_ENABLE_DEADLINE
    tr.deadline_usec = 5000000ULL;
#endif
#if CANARD_MULTI_IFACE
    tr.iface_mask = 1U;
#endif
#if CANARD_ENABLE_CANFD
    tr.canfd = false;
#endif
    g_cctx.accept_sig = tr.data_type_signature;
    DC_CHECK(canardBroadcastObj(&tx, &tr) > 1);
    DC_CHECK(tid == 1U);

    /* Peek cache: two consecutive peeks return identical cached frame pointer; deadline matches. */
    CanardCANFrame* f0 = canardPeekTxQueue(&tx);
    CanardCANFrame* f1 = canardPeekTxQueue(&tx);
    DC_CHECK(f0 != NULL && f0 == f1 && (f0->id & CANARD_CAN_FRAME_EFF) != 0U);
#if CANARD_ENABLE_DEADLINE
    DC_CHECK(canardPeekTxQueueDeadline(&tx) == 5000000ULL);
#endif

    /* Feed all frames to rx -> delivered. */
    uint64_t now = 1000000ULL;
    for (CanardCANFrame* f = canardPeekTxQueue(&tx); f != NULL; f = canardPeekTxQueue(&tx)) {
        DC_CHECK(canardHandleRxFrame(&rx, f, now += 50U) == CANARD_OK);
        canardPopTxQueue(&tx);
    }
    DC_CHECK(g_cctx.rx_count == 1U && g_cctx.last_len == 30U && memcmp(g_cctx.last_data, pay, 30U) == 0);

    /* Request & Response via canardRequestOrRespondObj and canardRequestOrRespond. */
    tr.transfer_type = CanardTransferTypeRequest;
    tr.data_type_id = 40U;
    tr.payload_len = 4U;
    DC_CHECK(canardRequestOrRespondObj(&tx, 20U, &tr) == 1);
    CanardCANFrame* rf = canardPeekTxQueue(&tx);
    DC_CHECK(rf != NULL && canardHandleRxFrame(&rx, rf, now += 50U) == CANARD_OK);
    canardPopTxQueue(&tx);
    DC_CHECK(g_cctx.rx_count == 2U && g_cctx.last_type == CanardTransferTypeRequest);

    /* Service response (transfer_type = Response). */
    DC_CHECK(canardRequestOrRespond(&tx, 20U, tr.data_type_signature, 40U, &tid, 16U,
                                    CanardResponse, pay, 4U
#if CANARD_ENABLE_DEADLINE
                                    , 0ULL
#endif
#if CANARD_MULTI_IFACE
                                    , 1U
#endif
#if CANARD_ENABLE_CANFD
                                    , false
#endif
    ) == 1);
    rf = canardPeekTxQueue(&tx);
#if CANARD_ENABLE_DEADLINE
    DC_CHECK(canardPeekTxQueueDeadline(&tx) == 0U); /* DC_DEADLINE_NEVER reports as 0 */
#endif
    DC_CHECK(rf != NULL && canardHandleRxFrame(&rx, rf, now += 50U) == CANARD_OK);
    canardPopTxQueue(&tx);
    DC_CHECK(g_cctx.rx_count == 3U && g_cctx.last_type == CanardTransferTypeResponse);

#if CANARD_ENABLE_CANFD
    /* CAN FD broadcast through shim. */
    tr.transfer_type = CanardTransferTypeBroadcast;
    tr.data_type_id = 2000U;
    tr.payload_len = 80U;
    tr.canfd = true;
    DC_CHECK(canardBroadcastObj(&tx, &tr) == 2);
    for (CanardCANFrame* f = canardPeekTxQueue(&tx); f != NULL; f = canardPeekTxQueue(&tx)) {
        DC_CHECK(f->canfd);
        DC_CHECK(canardHandleRxFrame(&rx, f, now += 50U) == CANARD_OK);
        canardPopTxQueue(&tx);
    }
    DC_CHECK(g_cctx.rx_count == 4U && g_cctx.last_canfd && g_cctx.last_len >= 80U);
#endif

    /* Error path mapping in canardBroadcast*, canardRequestOrRespond*, shim_send, and canardHandleRxFrame. */
    /* Wrong transfer_type for *Obj helpers, NULL payload with len==0 vs len>0, priority>31, and dc_send ARGUMENT. */
    CanardTxTransfer bad_tr;
    canardInitTxTransfer(&bad_tr);
    bad_tr.transfer_type = CanardTransferTypeRequest;
    bad_tr.inout_transfer_id = &tid;
    DC_CHECK(canardBroadcastObj(&tx, &bad_tr) == -CANARD_ERROR_INVALID_ARGUMENT);
    bad_tr.transfer_type = CanardTransferTypeBroadcast;
    DC_CHECK(canardRequestOrRespondObj(&tx, 20U, &bad_tr) == -CANARD_ERROR_INVALID_ARGUMENT);
    /* NULL payload with len == 0 succeeds; NULL payload with len > 0 fails; priority > 31 fails. */
    bad_tr.data_type_id = 2000U;
    bad_tr.payload = NULL;
    bad_tr.payload_len = 0U;
    DC_CHECK(canardBroadcastObj(&tx, &bad_tr) == 1);
    canardPopTxQueue(&tx);
    bad_tr.payload_len = 4U;
    DC_CHECK(canardBroadcastObj(&tx, &bad_tr) == -CANARD_ERROR_INVALID_ARGUMENT);
    bad_tr.payload = pay;
    bad_tr.priority = 32U;
    DC_CHECK(canardBroadcastObj(&tx, &bad_tr) == -CANARD_ERROR_INVALID_ARGUMENT);
    /* dc_send returning DC_ERR_ARGUMENT (service destination == 0) maps to -CANARD_ERROR_INVALID_ARGUMENT. */
    bad_tr.priority = 16U;
    bad_tr.transfer_type = CanardTransferTypeRequest;
    bad_tr.data_type_id = 40U;
    DC_CHECK(canardRequestOrRespondObj(&tx, 0U, &bad_tr) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardBroadcast(&tx, 0ULL, 2000U, NULL, 16U, pay, 2U
#if CANARD_ENABLE_DEADLINE
                             , 0ULL
#endif
#if CANARD_MULTI_IFACE
                             , 1U
#endif
#if CANARD_ENABLE_CANFD
                             , false
#endif
    ) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardRequestOrRespond(&tx, 20U, 0ULL, 40U, NULL, 16U, CanardRequest, pay, 2U
#if CANARD_ENABLE_DEADLINE
                                    , 0ULL
#endif
#if CANARD_MULTI_IFACE
                                    , 1U
#endif
#if CANARD_ENABLE_CANFD
                                    , false
#endif
    ) == -CANARD_ERROR_INVALID_ARGUMENT);
    /* Anonymous multi-frame -> NODE_ID_NOT_SET. */
    canardForgetLocalNodeID(&tx);
    DC_CHECK(canardBroadcast(&tx, 0ULL, 1U, &tid, 16U, pay, 80U
#if CANARD_ENABLE_DEADLINE
                             , 0ULL
#endif
#if CANARD_MULTI_IFACE
                             , 1U
#endif
#if CANARD_ENABLE_CANFD
                             , false
#endif
    ) == -CANARD_ERROR_NODE_ID_NOT_SET);
    canardSetLocalNodeID(&tx, 10U);
    /* TX out of memory (0-block instance). */
    static CanardInstance tiny_ins;
    canardInit(&tiny_ins, c_arena_small, sizeof c_arena_small, c_on_rx, c_should_accept, &g_cctx);
    canardSetLocalNodeID(&tiny_ins, 10U);
    DC_CHECK(canardBroadcast(&tiny_ins, 0ULL, 2000U, &tid, 16U, pay, 2U
#if CANARD_ENABLE_DEADLINE
                             , 0ULL
#endif
#if CANARD_MULTI_IFACE
                             , 1U
#endif
#if CANARD_ENABLE_CANFD
                             , false
#endif
    ) == -CANARD_ERROR_OUT_OF_MEMORY);

    /* RX error paths. */
    CanardCANFrame bf;
    memset(&bf, 0, sizeof bf);
    bf.id = 0x123U; bf.data_len = 2U; /* non-EFF */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
    bf.id = CANARD_CAN_FRAME_EFF | CANARD_CAN_FRAME_RTR;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
    bf.id = CANARD_CAN_FRAME_EFF | CANARD_CAN_FRAME_ERR;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 10U;
    bf.data_len = 0U; /* bad frame */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
    bf.data_len = (uint8_t)(DC_FRAME_MAX + 1U); /* oversized frame */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
#if CANARD_ENABLE_CANFD
    bf.data_len = 12U; bf.canfd = false; /* classic frame > 8 bytes rejected */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
#endif
    /* Malformed anonymous frame (SOT=0) hits dc_rx_frame DC_RX_BAD_FRAME -> default (-CANARD_ERROR_RX_SHORT_FRAME). */
    bf.id = CANARD_CAN_FRAME_EFF | (1U << 8) | 0U;
    bf.data_len = 2U; bf.data[1] = 0x40U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_SHORT_FRAME);
#if CANARD_MULTI_IFACE
    /* Same transfer repeated immediately on secondary interface -> DC_RX_OTHER_IFACE -> CANARD_OK. */
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 60U;
    bf.data_len = 2U; bf.data[1] = 0xC0U; bf.iface_id = 0U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == CANARD_OK);
    bf.iface_id = 1U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 5U) == CANARD_OK);
    bf.iface_id = 0U;
#endif
#if CANARD_ENABLE_TAO_OPTION
    /* tao_disabled == true suppresses TAO even on classic CAN frames. */
    rx.tao_disabled = true;
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 61U;
    bf.data_len = 2U; bf.data[1] = 0xC0U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == CANARD_OK && !g_cctx.last_tao);
    rx.tao_disabled = false;
#endif
    /* Unwanted dtid=999 -> NOT_WANTED. */
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)999U << 8) | 10U;
    bf.data_len = 2U; bf.data[1] = 0xC0U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_NOT_WANTED);
    /* Wrong address (service to dst=99) -> WRONG_ADDRESS. */
    bf.id = CANARD_CAN_FRAME_EFF | (40U << 16) | 0x8000U | (99U << 8) | 0x80U | 10U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now) == -CANARD_ERROR_RX_WRONG_ADDRESS);
    /* Duplicate TID on dtid=2000 from src=10 -> UNEXPECTED_TID. */
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 55U;
    bf.data[1] = 0xC0U;
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == CANARD_OK);
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == -CANARD_ERROR_RX_MISSED_START ||
             canardHandleRxFrame(&rx, &bf, now += 10U) < 0);
    /* Bad start (non-SOT on existing session) & bad toggle & bad CRC. */
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 56U;
    bf.data_len = 2U; bf.data[1] = 0xC0U; /* establish session for src=56 */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == CANARD_OK);
    bf.data_len = 4U; bf.data[3] = 0x01U; /* non-SOT on existing session */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == -CANARD_ERROR_RX_MISSED_START);
    bf.data[3] = 0xA1U; /* SOT with toggle=1 */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == -CANARD_ERROR_RX_WRONG_TOGGLE);
    bf.data[3] = 0x81U; /* SOT with toggle=0 */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == CANARD_OK);
    bf.data[3] = 0x61U; /* EOT with toggle=1, bad CRC */
    DC_CHECK(canardHandleRxFrame(&rx, &bf, now += 10U) == -CANARD_ERROR_RX_BAD_CRC);
    /* Out of memory on 1-block rx instance: 1st sender takes the block, 2nd sender gets OUT_OF_MEMORY! */
    static uint8_t one_blk_arena[768];
    static CanardInstance one_ins;
    canardInit(&one_ins, one_blk_arena, sizeof one_blk_arena, c_on_rx, c_should_accept, &g_cctx);
    const uint16_t cap_blks = canardGetPoolAllocatorStatistics(&one_ins).capacity_blocks;
    DC_CHECK(cap_blks >= 1U && cap_blks <= 16U);
    for (uint8_t s_id = 1U; s_id <= (uint8_t)cap_blks; s_id++) {
        bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | s_id;
        bf.data_len = 2U; bf.data[1] = 0xC0U;
        DC_CHECK(canardHandleRxFrame(&one_ins, &bf, now += 10U) == CANARD_OK);
    }
    bf.id = CANARD_CAN_FRAME_EFF | ((uint32_t)2000U << 8) | 99U;
    bf.data_len = 2U; bf.data[1] = 0xC0U;
    DC_CHECK(canardHandleRxFrame(&one_ins, &bf, now += 10U) == -CANARD_ERROR_OUT_OF_MEMORY);
    /* Too long (> DC_CANARD_BUFFER_SIZE 512 bytes) -> OUT_OF_MEMORY/TOO_LONG. */
    static uint8_t big_pay[600];
    DC_CHECK(canardBroadcast(&tx, tr.data_type_signature, 2000U, &tid, 16U, big_pay, sizeof big_pay
#if CANARD_ENABLE_DEADLINE
                             , 0ULL
#endif
#if CANARD_MULTI_IFACE
                             , 1U
#endif
#if CANARD_ENABLE_CANFD
                             , false
#endif
    ) > 1);
    int16_t big_err = CANARD_OK;
    for (CanardCANFrame* f = canardPeekTxQueue(&tx); f != NULL; f = canardPeekTxQueue(&tx)) {
        const int16_t hr = canardHandleRxFrame(&rx, f, now += 10U);
        if (hr < 0 && big_err == CANARD_OK) big_err = hr;
        canardPopTxQueue(&tx);
    }
    DC_CHECK(big_err < 0);

    /* RX when should_accept is NULL or on_reception is NULL. */
    static CanardInstance nocb;
    canardInit(&nocb, c_arena_tx, sizeof c_arena_tx, NULL, NULL, NULL);
    DC_CHECK(canardHandleRxFrame(&nocb, &bf, now += 10U) == -CANARD_ERROR_RX_NOT_WANTED);
    canardInit(&nocb, c_arena_tx, sizeof c_arena_tx, NULL, c_should_accept, &g_cctx);
    DC_CHECK(canardHandleRxFrame(&nocb, &bf, now += 10U) == CANARD_OK);

    /* Stale transfer cleanup. */
    canardCleanupStaleTransfers(&rx, now + 3000000ULL);
    DC_CHECK(canardGetPoolAllocatorStatistics(&rx).current_usage_blocks == 0U);
}

/* @verifies REQ-CANARD-HLR-003, REQ-CANARD-LLR-006, REQ-CANARD-LLR-007, REQ-CANARD-LLR-008, REQ-CANARD-LLR-009 [normal, robustness] (canard_scalars_and_helpers) */
static void canard_scalars_and_helpers(void)
{
    uint8_t buf[32];
    memset(buf, 0, sizeof buf);

    /* canardEncodeScalar + canardDecodeScalar across 1, 2, 4, 8 byte widths, signed & unsigned, and > 64 clamp. */
    const uint8_t u8_in = 0x15U;
    const int8_t i8_in = -5;
    const uint16_t u16_in = 0x1234U;
    const int16_t i16_in = -123;
    const uint32_t u32_in = 0x12345678U;
    const int32_t i32_in = -45678;
    const uint64_t u64_in = 0x0123456789ABCDEFULL;
    const int64_t i64_in = -0x123456789LL;

    canardEncodeScalar(buf, 0U, 5U, &u8_in);
    canardEncodeScalar(buf, 5U, 4U, &i8_in);
    canardEncodeScalar(buf, 9U, 16U, &u16_in);
    canardEncodeScalar(buf, 25U, 12U, &i16_in);
    canardEncodeScalar(buf, 37U, 32U, &u32_in);
    canardEncodeScalar(buf, 69U, 24U, &i32_in);
    canardEncodeScalar(buf, 93U, 64U, &u64_in);
    canardEncodeScalar(buf, 157U, 40U, &i64_in);
    /* bit_length == 1 (bool true & false), NULL pointers, bit_length == 0 and > 64 no-ops. */
    const bool b_true = true, b_false = false;
    canardEncodeScalar(buf, 200U, 1U, &b_true);
    canardEncodeScalar(buf, 201U, 1U, &b_false);
    const int8_t pos_i5 = 5;
    canardEncodeScalar(buf, 202U, 5U, &pos_i5);
    canardEncodeScalar(NULL, 0U, 8U, &u8_in);
    canardEncodeScalar(buf, 0U, 8U, NULL);
    canardEncodeScalar(buf, 0U, 0U, &u8_in);
    uint8_t clamp_buf[16];
    memset(clamp_buf, 0, sizeof clamp_buf);
    canardEncodeScalar(clamp_buf, 0U, 80U, &u64_in);

    CanardRxTransfer rt;
    memset(&rt, 0, sizeof rt);
    rt.payload_head = buf;
    rt.payload_len = sizeof buf;

    uint8_t u8_out = 0U; int8_t i8_out = 0;
    uint16_t u16_out = 0U; int16_t i16_out = 0;
    uint32_t u32_out = 0U; int32_t i32_out = 0;
    uint64_t u64_out = 0ULL; int64_t i64_out = 0;

    DC_CHECK(canardDecodeScalar(&rt, 0U, 5U, false, &u8_out) == 5 && u8_out == u8_in);
    DC_CHECK(canardDecodeScalar(&rt, 5U, 4U, true, &i8_out) == 4 && i8_out == i8_in);
    DC_CHECK(canardDecodeScalar(&rt, 9U, 16U, false, &u16_out) == 16 && u16_out == u16_in);
    DC_CHECK(canardDecodeScalar(&rt, 25U, 12U, true, &i16_out) == 12 && i16_out == i16_in);
    DC_CHECK(canardDecodeScalar(&rt, 37U, 32U, false, &u32_out) == 32 && u32_out == u32_in);
    DC_CHECK(canardDecodeScalar(&rt, 69U, 24U, true, &i32_out) == 24 && i32_out == i32_in);
    DC_CHECK(canardDecodeScalar(&rt, 93U, 64U, false, &u64_out) == 64 && u64_out == u64_in);
    DC_CHECK(canardDecodeScalar(&rt, 157U, 40U, true, &i64_out) == 40 && i64_out == i64_in);

    /* Positive signed decode (sign bit 0), bit_length == 1 (bool true/false), bit_length == 64 signed, invalid args. */
    bool b_out = false;
    DC_CHECK(canardDecodeScalar(&rt, 200U, 1U, false, &b_out) == 1 && b_out == true);
    DC_CHECK(canardDecodeScalar(&rt, 201U, 1U, false, &b_out) == 1 && b_out == false);
    DC_CHECK(canardDecodeScalar(&rt, 202U, 5U, true, &i8_out) == 5 && i8_out == 5);
    DC_CHECK(canardDecodeScalar(&rt, 0U, 5U, true, &i8_out) == 5 && i8_out == 5 - 16); /* sign bit 1 */
    DC_CHECK(canardDecodeScalar(&rt, 0U, 6U, true, &i8_out) == 6);
    DC_CHECK(canardDecodeScalar(&rt, 93U, 64U, true, &i64_out) == 64);
    DC_CHECK(canardDecodeScalar(NULL, 0U, 8U, false, &u8_out) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardDecodeScalar(&rt, 0U, 8U, false, NULL) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardDecodeScalar(&rt, 0U, 0U, false, &u8_out) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardDecodeScalar(&rt, 0U, 65U, false, &u64_out) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardDecodeScalar(&rt, 0U, 1U, true, &i8_out) == -CANARD_ERROR_INVALID_ARGUMENT);
    DC_CHECK(canardDecodeScalar(&rt, (uint32_t)(sizeof buf * 8U), 8U, false, &u8_out) == 0);
    DC_CHECK(canardDecodeScalar(&rt, (uint32_t)(sizeof buf * 8U - 4U), 16U, false, &u16_out) == 4);

    /* Float16 wrappers. */
    DC_CHECK(canardConvertNativeFloatToFloat16(1.0f) == 0x3C00U);
    DC_CHECK(canardConvertFloat16ToNativeFloat(0x3C00U) == 1.0f);

    /* CAN ID extraction helpers: broadcast, anonymous broadcast, service request, service response. */
    const uint32_t id_bcast = ((uint32_t)16U << 24) | ((uint32_t)341U << 8) | 10U;
    const uint32_t id_anon  = ((uint32_t)16U << 24) | (0x1234U << 10) | (1U << 8) | 0U;
    const uint32_t id_req   = ((uint32_t)16U << 24) | (40U << 16) | 0x8000U | (20U << 8) | 0x80U | 10U;
    const uint32_t id_resp  = ((uint32_t)16U << 24) | (40U << 16) | (20U << 8) | 0x80U | 10U;

    DC_CHECK(extractTransferType(id_bcast) == CanardTransferTypeBroadcast);
    DC_CHECK(extractDataType(id_bcast) == 341U);
    DC_CHECK(extractTransferType(id_anon) == CanardTransferTypeBroadcast);
    DC_CHECK(extractDataType(id_anon) == 1U);
    DC_CHECK(extractTransferType(id_req) == CanardTransferTypeRequest);
    DC_CHECK(extractDataType(id_req) == 40U);
    DC_CHECK(extractTransferType(id_resp) == CanardTransferTypeResponse);
    DC_CHECK(extractDataType(id_resp) == 40U);
}

static const dc_test_case_t CASES[] = {
    {"canard_init_and_id", canard_init_and_id},
    {"canard_tx_and_rx", canard_tx_and_rx},
    {"canard_scalars_and_helpers", canard_scalars_and_helpers},
};

DC_TEST_MAIN("test_canard", CASES)
