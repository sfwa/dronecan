/*
 * libcanard compatibility shim (see dc_canard.h).  MIT licence.
 */
#include "dronecan_core.h"
#include "dc_canard.h"

#if DC_FEATURE_CANARD_SHIM

#ifndef DC_CANARD_BUFFER_SIZE
#define DC_CANARD_BUFFER_SIZE 512U       /* the generator sets this to the largest configured part */
#endif
/* The delivery buffer, CAN FD padding included, must fit the transport's 16-bit size. */
#if DC_FRAME_FD && DC_CANARD_BUFFER_SIZE > 65472U
#error "DC_CANARD_BUFFER_SIZE above 65472 bytes cannot hold CAN FD padding: leave the largest types out of FD builds"
#elif DC_CANARD_BUFFER_SIZE > 65535U
#error "DC_CANARD_BUFFER_SIZE above 65535 bytes"
#endif

/* libcanard's API carries 64-bit signatures; the transport wants each type's 16-bit CRC seed.
 * A few recent pairs are cached, since a node uses a handful of types over and over. */
static uint16_t seed_of(CanardInstance* ins, uint64_t signature)
{
    for (unsigned i = 0; i < DC_CANARD_SEED_CACHE; i++) {
        if (ins->seed_cache[i].used && (ins->seed_cache[i].signature == signature)) {
            return ins->seed_cache[i].seed;
        }
    }
    uint8_t b[8];
    for (unsigned i = 0; i < 8U; i++) {
        const unsigned shift = 8U * i;
        b[i] = (uint8_t)(signature >> shift);
    }
    const uint16_t seed = dc_crc16(0xFFFFU, b, 8);
    const unsigned slot = ins->seed_next % DC_CANARD_SEED_CACHE;
    ins->seed_next++;
    ins->seed_cache[slot].signature = signature;
    ins->seed_cache[slot].seed = seed;
    ins->seed_cache[slot].used = true;
    return seed;
}

static bool shim_accept(dc_node_t* node, uint8_t transfer, uint16_t dtid, uint8_t source, uint16_t* seed)
{
    CanardInstance* ins = (CanardInstance*)(void*)node;
    uint64_t signature = 0;
    if ((ins->should_accept == NULL) ||
        (!ins->should_accept(ins, &signature, dtid, (CanardTransferType)transfer, source))) {
        return false;
    }
    *seed = seed_of(ins, signature);
    return true;
}

static void shim_deliver(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    (void)user;
    CanardInstance* ins = (CanardInstance*)(void*)node;
    CanardRxTransfer rx = {
        .timestamp_usec = t->timestamp_us,
        .payload_head = t->payload,
        .payload_len = t->length,
        .data_type_id = t->data_type_id,
        .transfer_type = t->transfer,
        .transfer_id = t->transfer_id,
        .priority = t->priority,
        .source_node_id = t->source,
#if CANARD_ENABLE_TAO_OPTION
#if DC_FRAME_FD
        .tao = !t->canfd && !ins->tao_disabled,
#else
        .tao = !ins->tao_disabled,
#endif
#endif
#if CANARD_ENABLE_CANFD
        .canfd = t->canfd,
#endif
    };
    if (ins->on_reception != NULL) {
        ins->on_reception(ins, &rx);
    }
}

/* @implements REQ-CANARD-HLR-001, REQ-CANARD-LLR-001, REQ-CANARD-LLR-002, CON-CORE-001 */
void canardInit(CanardInstance* ins, void* mem_arena, size_t mem_arena_size, CanardOnTransferReception on_reception,
                CanardShouldAcceptTransfer should_accept, void* user_reference)
{
    dc_zero(ins, sizeof *ins);
    ins->should_accept = should_accept;
    ins->on_reception = on_reception;
    ins->user_reference = user_reference;
    ins->tx_seq_seen = 0xFFFFU;
    /* The arena, aligned, becomes one delivery buffer (the longest receivable transfer) and a
     * pool of blocks that the transmit queue, receive sessions and reassembly all share, as
     * libcanard's block pool is shared. */
    uintptr_t p = (uintptr_t)mem_arena;
    const size_t skew = (size_t)((8U - (p & 7U)) & 7U);
    /* No arena (or none left once aligned): NULL and 0, with no arithmetic on a NULL pointer. */
    const bool usable = (mem_arena != NULL) && (mem_arena_size > skew);
    const size_t size = usable ? (mem_arena_size - skew) : 0U;
    uint8_t* arena = usable ? ((uint8_t*)mem_arena + skew) : NULL;
    dc_node_config_t c;
    dc_zero(&c, sizeof c);
#if CANARD_MULTI_IFACE
    enum { CANARD_MAX_IFACES = (DC_MAX_IFACES < 8U) ? DC_MAX_IFACES : 8U };
    c.interfaces = (uint8_t)CANARD_MAX_IFACES;   /* 8-bit masks */
#else
    c.interfaces = 1U;
#endif
#if CANARD_ENABLE_CANFD
    c.fd = true;
#endif
    c.accept = shim_accept;
    c.accept_handler = shim_deliver;
#if DC_FRAME_FD
    c.dynamic_buffer_size = (uint16_t)(DC_CANARD_BUFFER_SIZE + 63U);
#else
    c.dynamic_buffer_size = (uint16_t)DC_CANARD_BUFFER_SIZE;
#endif
    c.dynamic_blocks = 0;
    const size_t fixed = dc_node_arena_size(&c);
    enum {
        CANARD_BLK_MIN = (sizeof(dc_session_t) > sizeof(dc_tx_entry_t)) ? sizeof(dc_session_t) : sizeof(dc_tx_entry_t),
        CANARD_BLK_ALIGNED = (CANARD_BLK_MIN + 7U) & (~(size_t)7U)
    };
    size_t blocks = (size > fixed) ? ((size - fixed) / CANARD_BLK_ALIGNED) : 0U;
    if (blocks > 0xFFF0U) {
        blocks = 0xFFF0U;
    }
    c.dynamic_blocks = (uint16_t)blocks;
    if (dc_node_init(&ins->node, &c, arena, size) != DC_OK) {
        dc_zero(&c, sizeof c);
        (void)dc_node_init(&ins->node, &c, NULL, 0);
    }
}

void* canardGetUserReference(const CanardInstance* ins) { return ins->user_reference; }

void canardSetLocalNodeID(CanardInstance* ins, uint8_t id)
{
    if ((ins->node.node_id == (uint8_t)CANARD_BROADCAST_NODE_ID) &&
        (id >= (uint8_t)CANARD_MIN_NODE_ID) && (id <= (uint8_t)CANARD_MAX_NODE_ID)) {
        dc_node_set_id(&ins->node, id);
    }
}

uint8_t canardGetLocalNodeID(const CanardInstance* ins) { return ins->node.node_id; }

void canardForgetLocalNodeID(CanardInstance* ins) { dc_node_set_id(&ins->node, 0); }

void canardInitTxTransfer(CanardTxTransfer* transfer) { dc_zero(transfer, sizeof *transfer); }

static int16_t send_error(int32_t r)
{
    if (r == DC_ERR_FULL) {
        return -CANARD_ERROR_OUT_OF_MEMORY;
    }
    if (r == DC_ERR_ANONYMOUS) {
        return -CANARD_ERROR_NODE_ID_NOT_SET;
    }
    return -CANARD_ERROR_INVALID_ARGUMENT;
}

static int16_t shim_send(CanardInstance* ins, uint8_t destination, const CanardTxTransfer* t)
{
    if ((t->inout_transfer_id == NULL) || ((t->payload == NULL) && (t->payload_len > 0U)) || (t->priority > 31U)) {
        return -CANARD_ERROR_INVALID_ARGUMENT;
    }
    const dc_tx_t x = {
        .transfer = (uint8_t)t->transfer_type,
        .data_type_id = t->data_type_id,
        .crc_seed = seed_of(ins, t->data_type_signature),
        .destination = destination,
        .priority = t->priority,
        .transfer_id = *t->inout_transfer_id,
#if CANARD_ENABLE_CANFD
        .fd = t->canfd,
#endif
#if CANARD_MULTI_IFACE
        .iface_mask = t->iface_mask,
#endif
        /* libcanard's sends carry no time, so the core's default (relative to the time passed to
         * dc_send) would be an absolute 1 s here: a frame without a deadline never expires, as in
         * libcanard without CANARD_ENABLE_DEADLINE, and reports deadline 0 as before. */
#if CANARD_ENABLE_DEADLINE
        .deadline_us = (t->deadline_usec != 0U) ? t->deadline_usec : DC_DEADLINE_NEVER,
#else
        .deadline_us = DC_DEADLINE_NEVER,
#endif
        .payload = t->payload,
        .length = t->payload_len,
    };
    const int32_t r = dc_send(&ins->node, &x, 0);
    if (r < 0) {
        return send_error(r);
    }
    if (t->transfer_type != CanardTransferTypeResponse) {
        *t->inout_transfer_id = (uint8_t)((*t->inout_transfer_id + 1U) & 31U);
    }
    return (int16_t)r;
}

int16_t canardBroadcastObj(CanardInstance* ins, CanardTxTransfer* transfer)
{
    if (transfer->transfer_type != CanardTransferTypeBroadcast) {
        return -CANARD_ERROR_INVALID_ARGUMENT;
    }
    return shim_send(ins, 0, transfer);
}

int16_t canardRequestOrRespondObj(CanardInstance* ins, uint8_t destination, CanardTxTransfer* transfer)
{
    if (transfer->transfer_type == CanardTransferTypeBroadcast) {
        return -CANARD_ERROR_INVALID_ARGUMENT;
    }
    return shim_send(ins, destination, transfer);
}

/* @implements REQ-CANARD-HLR-002, REQ-CANARD-LLR-003 */
int16_t canardBroadcast(CanardInstance* ins, uint64_t signature, uint16_t data_type_id, uint8_t* inout_transfer_id,
                        uint8_t priority, const void* payload, uint16_t payload_len
#if CANARD_ENABLE_DEADLINE
                        , uint64_t tx_deadline
#endif
#if CANARD_MULTI_IFACE
                        , uint8_t iface_mask
#endif
#if CANARD_ENABLE_CANFD
                        , bool canfd
#endif
                        )
{
    CanardTxTransfer t;
    canardInitTxTransfer(&t);
    t.transfer_type = CanardTransferTypeBroadcast;
    t.data_type_signature = signature;
    t.data_type_id = data_type_id;
    t.inout_transfer_id = inout_transfer_id;
    t.priority = priority;
    t.payload = (const uint8_t*)payload;
    t.payload_len = payload_len;
#if CANARD_ENABLE_DEADLINE
    t.deadline_usec = tx_deadline;
#endif
#if CANARD_MULTI_IFACE
    t.iface_mask = iface_mask;
#endif
#if CANARD_ENABLE_CANFD
    t.canfd = canfd;
#endif
    return canardBroadcastObj(ins, &t);
}

int16_t canardRequestOrRespond(CanardInstance* ins, uint8_t destination, uint64_t signature, uint8_t data_type_id,
                               uint8_t* inout_transfer_id, uint8_t priority, CanardRequestResponse kind,
                               const void* payload, uint16_t payload_len
#if CANARD_ENABLE_DEADLINE
                               , uint64_t tx_deadline
#endif
#if CANARD_MULTI_IFACE
                               , uint8_t iface_mask
#endif
#if CANARD_ENABLE_CANFD
                               , bool canfd
#endif
                               )
{
    CanardTxTransfer t;
    canardInitTxTransfer(&t);
    t.transfer_type = (kind == CanardRequest) ? CanardTransferTypeRequest : CanardTransferTypeResponse;
    t.data_type_signature = signature;
    t.data_type_id = data_type_id;
    t.inout_transfer_id = inout_transfer_id;
    t.priority = priority;
    t.payload = (const uint8_t*)payload;
    t.payload_len = payload_len;
#if CANARD_ENABLE_DEADLINE
    t.deadline_usec = tx_deadline;
#endif
#if CANARD_MULTI_IFACE
    t.iface_mask = iface_mask;
#endif
#if CANARD_ENABLE_CANFD
    t.canfd = canfd;
#endif
    return canardRequestOrRespondObj(ins, destination, &t);
}

/* @implements REQ-CANARD-HLR-002, REQ-CANARD-LLR-004 */
CanardCANFrame* canardPeekTxQueue(const CanardInstance* cins)
{
    CanardInstance* ins = (CanardInstance*)(uintptr_t)cins;
    /* Drivers peek repeatedly while the mailboxes are busy: copy only when the queue changed. */
    if (ins->tx_seq_seen == ins->node.tx_seq) {
        return ins->tx_frame_valid ? &ins->tx_frame : NULL;
    }
    const dc_frame_t* f = dc_tx_peek(&ins->node, DC_IFACE_ALL, 0);
    ins->tx_seq_seen = ins->node.tx_seq;
    ins->tx_frame_valid = f != NULL;
    if (f == NULL) {
        return NULL;
    }
    CanardCANFrame* out = &ins->tx_frame;
    out->id = f->id | CANARD_CAN_FRAME_EFF;
    out->iface_id = 0;
    out->data_len = f->len;
#if CANARD_ENABLE_CANFD
    dc_copy(out->data, f->data, f->len);
#else
    dc_copy(out->data, f->data, 8);  /* a constant length the compiler copies inline */
#endif
#if CANARD_ENABLE_DEADLINE
    out->deadline_usec = (f->deadline_us != DC_DEADLINE_NEVER) ? f->deadline_us : 0U;
#endif
#if CANARD_MULTI_IFACE
    out->iface_mask = f->iface;
#endif
#if CANARD_ENABLE_CANFD
    out->canfd = (f->flags & DC_FRAME_FLAG_FD) != 0U;
#endif
    return out;
}

#if CANARD_ENABLE_DEADLINE
uint64_t canardPeekTxQueueDeadline(const CanardInstance* ins)
{
    const dc_frame_t* f = dc_tx_peek((dc_node_t*)(uintptr_t)&ins->node, DC_IFACE_ALL, 0);
    return ((f != NULL) && (f->deadline_us != DC_DEADLINE_NEVER)) ? f->deadline_us : 0U;
}
#endif

void canardPopTxQueue(CanardInstance* ins) { dc_tx_pop(&ins->node, DC_IFACE_ALL); }

/* @implements REQ-CANARD-HLR-002, REQ-CANARD-LLR-005 */
int16_t canardHandleRxFrame(CanardInstance* ins, const CanardCANFrame* frame, uint64_t timestamp_usec)
{
    if (((frame->id & CANARD_CAN_FRAME_EFF) == 0U) ||
        ((frame->id & (CANARD_CAN_FRAME_RTR | CANARD_CAN_FRAME_ERR)) != 0U) ||
        (frame->data_len < 1U) || (frame->data_len > sizeof(frame->data))) {
        /* The frame's own buffer bounds it (8 bytes without CANARD_ENABLE_CANFD, though a library
         * generated with CAN FD frames has a DC_FRAME_MAX of 64): a longer data_len would be read
         * past the end. */
        return -CANARD_ERROR_RX_INCOMPATIBLE_PACKET;
    }
    dc_frame_t f;
    f.id = frame->id & CANARD_CAN_EXT_ID_MASK;
    f.len = frame->data_len;
#if CANARD_MULTI_IFACE
    f.iface = frame->iface_id;
#else
    f.iface = 0U;   /* one interface: every frame is on it */
#endif
    f.flags = 0;
#if CANARD_ENABLE_CANFD
    if (frame->canfd) {
        f.flags = DC_FRAME_FLAG_FD;
    } else if (frame->data_len > 8U) {
        return -CANARD_ERROR_RX_INCOMPATIBLE_PACKET;   /* no classic frame is longer */
    } else {
        /* classic frame of valid length */
    }
#endif
#if CANARD_ENABLE_CANFD
    dc_copy(f.data, frame->data, frame->data_len);
#else
    dc_copy(f.data, frame->data, sizeof(frame->data));   /* 8: a constant length the compiler copies inline */
#endif
    switch (dc_rx_frame(&ins->node, &f, timestamp_usec)) {
    case DC_RX_DELIVERED:
    case DC_RX_ACCEPTED:
#if CANARD_MULTI_IFACE
    case DC_RX_OTHER_IFACE:
#endif
        return CANARD_OK;
    case DC_RX_NOT_WANTED: return -CANARD_ERROR_RX_NOT_WANTED;
    case DC_RX_WRONG_ADDRESS: return -CANARD_ERROR_RX_WRONG_ADDRESS;
    case DC_RX_MISSED_START: return -CANARD_ERROR_RX_MISSED_START;
    case DC_RX_WRONG_TOGGLE: return -CANARD_ERROR_RX_WRONG_TOGGLE;
    case DC_RX_UNEXPECTED_TID: return -CANARD_ERROR_RX_UNEXPECTED_TID;
    case DC_RX_BAD_CRC: return -CANARD_ERROR_RX_BAD_CRC;
    case DC_RX_NO_MEMORY:
    case DC_RX_TOO_LONG: return -CANARD_ERROR_OUT_OF_MEMORY;
    default: return -CANARD_ERROR_RX_SHORT_FRAME;
    }
}

void canardCleanupStaleTransfers(CanardInstance* ins, uint64_t now) { dc_node_tick(&ins->node, now); }

/* @implements REQ-CANARD-HLR-003, REQ-CANARD-LLR-006 */
int16_t canardDecodeScalar(const CanardRxTransfer* t, uint32_t bit_offset, uint8_t bit_length, bool is_signed,
                           void* out)
{
    if ((t == NULL) || (out == NULL) || (bit_length < 1U) || (bit_length > 64U) || ((bit_length == 1U) && is_signed)) {
        return -CANARD_ERROR_INVALID_ARGUMENT;
    }
    const uint32_t total = (uint32_t)t->payload_len * 8U;
    if (bit_offset >= total) {
        return 0;
    }
    const uint32_t rem = total - bit_offset;
    const uint8_t n = (uint8_t)((rem < bit_length) ? rem : bit_length);
    /* Chapter 3 layout, read in 32-bit halves so builds without DC_FEATURE_WIDE work too. */
    uint64_t v = (uint64_t)dc_rd(t->payload_head, (int32_t)bit_offset, (n > 32U) ? 32U : n);
    if (n > 32U) {
        const uint32_t hi_off = bit_offset + 32U;
        const unsigned hi_bits = (unsigned)n - 32U;
        v |= ((uint64_t)dc_rd(t->payload_head, (int32_t)hi_off, hi_bits)) << 32U;
    }
    const unsigned sign_bit = (unsigned)n - 1U;
    if (is_signed && (n < 64U) && (((v >> sign_bit) & 1U) != 0U)) {
        v |= (~(uint64_t)0U) << n;
    }
    if (bit_length == 1U) {
        const bool b = v != 0U;
        dc_copy(out, &b, sizeof(b));
    } else if (bit_length <= 8U) {
        const uint8_t x = (uint8_t)v;
        dc_copy(out, &x, 1);
    } else if (bit_length <= 16U) {
        const uint16_t x = (uint16_t)v;
        dc_copy(out, &x, 2);
    } else if (bit_length <= 32U) {
        const uint32_t x = (uint32_t)v;
        dc_copy(out, &x, 4);
    } else {
        dc_copy(out, &v, 8);
    }
    return (int16_t)n;
}

/* @implements REQ-CANARD-HLR-003, REQ-CANARD-LLR-007 */
void canardEncodeScalar(void* destination, uint32_t bit_offset, uint8_t bit_length, const void* value)
{
    if ((destination == NULL) || (value == NULL) || (bit_length < 1U) || (bit_length > 64U)) {
        return;
    }
    uint64_t v = 0;
    if (bit_length == 1U) {
        bool b = false;
        dc_copy(&b, value, sizeof(b));
        v = b ? 1ULL : 0ULL;
    } else if (bit_length <= 8U) {
        uint8_t x; dc_copy(&x, value, 1); v = x;
    } else if (bit_length <= 16U) {
        uint16_t x; dc_copy(&x, value, 2); v = x;
    } else if (bit_length <= 32U) {
        uint32_t x; dc_copy(&x, value, 4); v = x;
    } else {
        dc_copy(&v, value, 8);
    }
    /* Chapter 3 layout, a value byte at a time through a 16-bit window over two buffer bytes;
     * only the field's own bits change, so neighbouring fields are kept. */
    uint8_t* p = &((uint8_t*)destination)[bit_offset >> 3];
    const unsigned off = (unsigned)(bit_offset & 7U);
    unsigned left = bit_length;
    while (left > 0U) {
        const unsigned chunk = (left < 8U) ? left : 8U;
        const unsigned shift = 16U - chunk - off;
        const uint32_t mask = (((uint32_t)1U << chunk) - 1U) << shift;
        const uint32_t bits = ((uint32_t)v << shift) & mask;
        *p = (uint8_t)(((uint32_t)*p & ~(mask >> 8)) | (bits >> 8));
        p++;
        if ((off + chunk) > 8U) {
            *p = (uint8_t)(((uint32_t)*p & ~mask) | bits);
        }
        v >>= 8;
        left -= chunk;
    }
}

void canardReleaseRxTransferPayload(CanardInstance* ins, CanardRxTransfer* transfer)
{
    (void)ins;
    (void)transfer;      /* buffers are released when the callback returns */
}

CanardPoolAllocatorStatistics canardGetPoolAllocatorStatistics(CanardInstance* ins)
{
    CanardPoolAllocatorStatistics s;
    s.capacity_blocks = ins->node.block_count;
    s.current_usage_blocks = (uint16_t)(ins->node.block_count - ins->node.free_count);
    s.peak_usage_blocks = ins->node.peak_used;
    return s;
}

/* @implements REQ-CANARD-HLR-003, REQ-CANARD-LLR-008 */
uint16_t canardConvertNativeFloatToFloat16(float value) { return dc_float_to_half(value, false); }

float canardConvertFloat16ToNativeFloat(uint16_t value) { return dc_half_to_float(value); }

/* @implements REQ-CANARD-HLR-003, REQ-CANARD-LLR-009 */
CanardTransferType extractTransferType(uint32_t id)
{
    if (((id >> 7) & 1U) == 0U) {
        return CanardTransferTypeBroadcast;
    }
    return (((id >> 15) & 1U) != 0U) ? CanardTransferTypeRequest : CanardTransferTypeResponse;
}

uint16_t extractDataType(uint32_t id)
{
    if (extractTransferType(id) == CanardTransferTypeBroadcast) {
        uint16_t dtid = (uint16_t)((id >> 8) & 0xFFFFU);
        if ((id & 0x7FU) == (uint32_t)CANARD_BROADCAST_NODE_ID) {
            dtid &= 3U;
        }
        return dtid;
    }
    return (uint16_t)((id >> 16) & 0xFFU);
}

#endif /* DC_FEATURE_CANARD_SHIM */
