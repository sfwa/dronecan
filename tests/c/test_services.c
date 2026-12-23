/*
 * Unit tests for c/core/dc_services.c and c/core/dc_services.h.
 */
#define DC_ALLOCATOR_STATUS_SENDERS 4U
#include "dc_services_types.h"
#include "dc_test.h"

#ifdef SFWA_QA_TARGET_TEST
#include "dc_services_codecs.c"
#endif

#define S_SEC 1000000ULL

static uint32_t s_prng_state = 0x12345678U;
static uint32_t s_prng(void* user)
{
    (void)user;
    s_prng_state = s_prng_state * 1103515245U + 12345U;
    return s_prng_state >> 8;
}

static _Alignas(8) uint8_t s_arena[4][8192];
static dc_node_t s_nodes[4];
static dc_services_t s_svcs[4];
static dc_subscription_t s_subs[4][4];

typedef struct {
    unsigned alloc_cb_count;
    uint8_t last_alloc_id;
    uint8_t last_alloc_uid[16];
    unsigned ns_cb_count;
    uint8_t last_ns_src;
    uint32_t last_ns_uptime;
} s_obs_t;

static s_obs_t s_obs;

static void s_on_alloc(uint8_t node_id, const uint8_t uid[16], void* user)
{
    s_obs_t* o = (s_obs_t*)user;
    o->alloc_cb_count++;
    o->last_alloc_id = node_id;
    memcpy(o->last_alloc_uid, uid, 16U);
}

static void s_on_ns(uint8_t src, const struct uavcan_protocol_NodeStatus* st, void* user)
{
    s_obs_t* o = (s_obs_t*)user;
    o->ns_cb_count++;
    o->last_ns_src = src;
    o->last_ns_uptime = st->uptime_sec;
}

static void s_setup_node(unsigned idx, uint8_t id, bool fd, uint8_t uid_seed, uint8_t pending_reqs, uint64_t now)
{
    memset(&s_svcs[idx], 0, sizeof s_svcs[idx]);
    for (unsigned i = 0U; i < 16U; i++) {
        s_svcs[idx].info.hardware_version.unique_id[i] = (uint8_t)(uid_seed + i);
    }
    s_svcs[idx].info.software_version.major = 1U;
    s_svcs[idx].info.software_version.minor = 2U;
    s_svcs[idx].info.name.len = 4U;
    memcpy(s_svcs[idx].info.name.data, "node", 4U);
    s_svcs[idx].random = s_prng;

    const dc_subscription_t tmpl[] = { DC_SERVICES_SUBSCRIPTIONS(&s_svcs[idx]) };
    const size_t nsubs = sizeof tmpl / sizeof tmpl[0];
    memcpy(s_subs[idx], tmpl, sizeof tmpl);

    dc_node_config_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.subscriptions = s_subs[idx];
    cfg.subscription_count = (uint16_t)nsubs;
    cfg.node_id = id;
    cfg.fd = fd;
    cfg.tx_capacity = 48U;
    cfg.tid_slots = 8U;
    cfg.pending_requests = pending_reqs;
    DC_CHECK(dc_node_init(&s_nodes[idx], &cfg, s_arena[idx], sizeof s_arena[idx]) == DC_OK);
    dc_services_init(&s_svcs[idx], &s_nodes[idx], now);
}

static void s_deliver_bus(unsigned count, uint64_t now)
{
    for (unsigned tx = 0U; tx < count; tx++) {
        const dc_frame_t* f;
        while ((f = dc_tx_peek(&s_nodes[tx], DC_IFACE_ALL, now)) != NULL) {
            dc_frame_t copy = *f;
            copy.iface = 0U;
            dc_tx_pop(&s_nodes[tx], DC_IFACE_ALL);
            for (unsigned rx = 0U; rx < count; rx++) {
                if (rx != tx) {
                    (void)dc_rx_frame(&s_nodes[rx], &copy, now);
                }
            }
        }
    }
}

/* @verifies REQ-SVC-HLR-001, REQ-SVC-LLR-001, REQ-SVC-LLR-002, REQ-SVC-LLR-003, REQ-SVC-HLR-002, REQ-SVC-LLR-004 [normal, robustness] (services_status_and_info) */
static void services_status_and_info(void)
{
    uint64_t now = 5U * S_SEC;
    s_setup_node(0U, 10U, false, 0x10U, 2U, now);
    s_setup_node(1U, 20U, false, 0x20U, 2U, now);

    /* Compile-time service arena sizing macros match DC_SERVICES_SUBSCRIPTIONS() and dc_node_arena_size(). */
    {
        static _Alignas(8) uint8_t svc_exact_arena[DC_NODE_ARENA_SIZE(
            DC_SERVICES_SUBSCRIPTION_COUNT,
            DC_SERVICES_SENDER_COUNT,
            DC_SERVICES_RX_BUFFERS,
            48U, 8U, 2U)];
        const dc_subscription_t tmpl[] = { DC_SERVICES_SUBSCRIPTIONS(&s_svcs[0]) };
        DC_CHECK(DC_SERVICES_SUBSCRIPTION_COUNT == (sizeof tmpl / sizeof tmpl[0]));
        dc_node_config_t exact_cfg;
        memset(&exact_cfg, 0, sizeof exact_cfg);
        exact_cfg.subscriptions = tmpl;
        exact_cfg.subscription_count = DC_SERVICES_SUBSCRIPTION_COUNT;
        exact_cfg.node_id = 10U;
        exact_cfg.tx_capacity = 48U;
        exact_cfg.tid_slots = 8U;
        exact_cfg.pending_requests = 2U;
        DC_CHECK(sizeof svc_exact_arena == dc_node_arena_size(&exact_cfg));
        dc_node_t tmp_node;
        DC_CHECK(dc_node_init(&tmp_node, &exact_cfg, svc_exact_arena, sizeof svc_exact_arena - 1U) == DC_ERR_ARENA);
        DC_CHECK(dc_node_init(&tmp_node, &exact_cfg, svc_exact_arena, sizeof svc_exact_arena) == DC_OK);

        /* Declarative DC_SERVICES_ARENA_SIZE() with DC_NO_SUBS and with an app subscription list. */
        static _Alignas(8) uint8_t svc_nosubs_arena[DC_SERVICES_ARENA_SIZE(DC_NO_SUBS, 48U, 8U, 2U)];
        _Static_assert(sizeof svc_nosubs_arena == sizeof svc_exact_arena, "DC_SERVICES_ARENA_SIZE(DC_NO_SUBS) parity");
#define TEST_SVC_XFER DC_TRANSFER_MESSAGE, 2000U, 0x1234U, 29U
#define TEST_SVC_APP_SUBS(X) X(TEST_SVC_XFER, 3U, NULL, NULL)
        const dc_subscription_t combined_subs[] = {
            DC_SERVICES_SUBSCRIPTIONS(&s_svcs[0]),
            TEST_SVC_APP_SUBS(DC_SUB_ENTRY)
        };
        static _Alignas(8) uint8_t svc_combo_arena[DC_SERVICES_ARENA_SIZE(TEST_SVC_APP_SUBS, 48U, 8U, 2U)];
        exact_cfg.subscriptions = combined_subs;
        exact_cfg.subscription_count = (uint16_t)(sizeof combined_subs / sizeof combined_subs[0]);
        DC_CHECK(sizeof svc_combo_arena == dc_node_arena_size(&exact_cfg));
        DC_CHECK(dc_node_init(&tmp_node, &exact_cfg, svc_combo_arena, sizeof svc_combo_arena - 1U) == DC_ERR_ARENA);
        DC_CHECK(dc_node_init(&tmp_node, &exact_cfg, svc_combo_arena, sizeof svc_combo_arena) == DC_OK);
#undef TEST_SVC_APP_SUBS
#undef TEST_SVC_XFER
    }

    /* Pre-init timestamp (< uptime_base_us) in both tick and GetNodeInfo leaves uptime unchanged;
     * non-REQUEST transfer to dc_services_on_get_node_info is ignored. */
    dc_services_tick(&s_svcs[0], now - 1000U);
    DC_CHECK(s_svcs[0].info.status.uptime_sec == 0U);
    dc_transfer_t early_req;
    memset(&early_req, 0, sizeof early_req);
    early_req.transfer = DC_TRANSFER_MESSAGE;
    early_req.timestamp_us = now - 1000U;
    dc_services_on_get_node_info(&s_nodes[0], &early_req, &s_svcs[0]); /* wrong transfer kind */
    early_req.transfer = DC_TRANSFER_REQUEST;
    early_req.source = 20U;
    dc_services_on_get_node_info(&s_nodes[0], &early_req, &s_svcs[0]); /* now < uptime_base_us inside update_status */
    DC_CHECK(s_svcs[0].info.status.uptime_sec == 0U);
    while (dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now) != NULL) dc_tx_pop(&s_nodes[0], DC_IFACE_ALL);

    /* Default status_period_ms (0 -> 1000 ms) and custom non-zero period scheduling. */
    DC_CHECK(s_svcs[0].status_period_ms == 1000U);
    dc_services_tick(&s_svcs[0], now + 1000000U);
    DC_CHECK(s_svcs[0].info.status.uptime_sec == 1U);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 1000000U) != NULL);
    dc_tx_pop(&s_nodes[0], DC_IFACE_ALL);
    /* Before next_status_us elapses, no NodeStatus is emitted. */
    dc_services_tick(&s_svcs[0], now + 1500000U);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 1500000U) == NULL);

    /* Non-zero status_period_ms preserved across dc_services_init and respected by tick. */
    s_svcs[0].status_period_ms = 250U;
    dc_services_init(&s_svcs[0], &s_nodes[0], now + 1500000U);
    DC_CHECK(s_svcs[0].status_period_ms == 250U && s_svcs[0].info.status.uptime_sec == 0U);
    dc_services_tick(&s_svcs[0], now + 1500000U);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 1500000U) != NULL);
    dc_tx_pop(&s_nodes[0], DC_IFACE_ALL);
    dc_services_tick(&s_svcs[0], now + 2005000U);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 2005000U) != NULL);
    dc_tx_pop(&s_nodes[0], DC_IFACE_ALL);

    /* GetNodeInfo server: responds in classic format and (when FD enabled) FD format. */
    uint8_t empty[1] = {0};
    DC_CHECK(dc_request(&s_nodes[1], 10U, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                        UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 16U, empty, 0U, now + 2005000U, NULL, NULL) >= 0);
    s_deliver_bus(2U, now + 2006000U);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 2006000U) != NULL);
    /* Drain response. */
    s_deliver_bus(2U, now + 2007000U);

    /* Un-encodable GetNodeInfo name (> 80 bytes -> encoder returns negative -> gracefully dropped). */
    s_svcs[0].info.name.len = 99U;
    dc_transfer_t fake_req;
    memset(&fake_req, 0, sizeof fake_req);
    fake_req.transfer = DC_TRANSFER_REQUEST;
    fake_req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    fake_req.source = 20U;
    fake_req.timestamp_us = now + 2008000U;
    dc_services_on_get_node_info(&s_nodes[0], &fake_req, &s_svcs[0]);
    DC_CHECK(dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now + 2008000U) == NULL);
    s_svcs[0].info.name.len = 4U;
}

/* @verifies REQ-SVC-HLR-003, REQ-SVC-LLR-005, REQ-SVC-LLR-006, REQ-SVC-LLR-007 [normal, robustness] (services_allocation_client) */
static void services_allocation_client(void)
{
    uint64_t now = S_SEC;

    /* 1. Classic CAN 3-stage allocation (6 + 6 + 4) + preferred_node_id > 127 clamp + random == NULL fallback. */
    s_setup_node(0U, 1U, false, 0xA0U, 2U, now);   /* allocator */
    s_setup_node(1U, 0U, false, 0xB0U, 0U, now);   /* allocatee */
    dc_allocator_enable(&s_svcs[0], true);
    s_svcs[1].preferred_node_id = 200U; /* > 127 -> clamped to 0 */
    s_svcs[1].random = NULL;            /* exercises random == NULL guards in init, rx, and tick */
    dc_services_init(&s_svcs[1], &s_nodes[1], now);
    dc_allocator_enable(&s_svcs[1], true); /* node_id == 0 -> alloc_register_self returns early */
    dc_services_tick(&s_svcs[1], now + 100U); /* node_id == 0 && random == NULL -> falls through to allocator_tick & status guard */
    dc_transfer_t null_rng_t;
    memset(&null_rng_t, 0, sizeof null_rng_t);
    null_rng_t.transfer = DC_TRANSFER_MESSAGE;
    dc_services_on_allocation(&s_nodes[1], &null_rng_t, &s_svcs[1]); /* allocation_client_rx random == NULL */
    dc_allocator_enable(&s_svcs[1], false);
    s_svcs[1].random = s_prng;
    dc_services_init(&s_svcs[1], &s_nodes[1], now);

    /* Feed malformed Allocation payload + anonymous allocation from another node (bus activity timer reset)
     * + mismatched UID prefix + non-anonymous length==0 to allocatee before normal run. */
    dc_transfer_t bad_t;
    memset(&bad_t, 0, sizeof bad_t);
    bad_t.transfer = DC_TRANSFER_MESSAGE;
    bad_t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID;
    bad_t.source = 1U;
    bad_t.length = 0U; /* decode fails (< 1 byte) */
    bad_t.timestamp_us = now + 100U;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]);

    uint8_t other_buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    struct uavcan_protocol_dynamic_node_id_Allocation am;
    memset(&am, 0, sizeof am);
    am.node_id = 0U; am.first_part_of_unique_id = true; am.unique_id.len = 6U;
    memset(am.unique_id.data, 0xEE, 6U);
    int32_t alen = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&am, other_buf, true);
    bad_t.source = 0U; bad_t.payload = other_buf; bad_t.length = (uint16_t)alen;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]); /* anonymous peer -> rule B reset */
    bad_t.source = 1U;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]); /* non-matching prefix from allocator */
    am.unique_id.len = 0U;
    alen = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&am, other_buf, true);
    bad_t.length = (uint16_t)alen;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]); /* len == 0 from allocator */
    /* Full 16-byte match with node_id == 0 and node_id == 126 (ignored since allocated ID must be 1..125). */
    am.node_id = 0U; am.unique_id.len = 16U;
    memcpy(am.unique_id.data, s_svcs[1].info.hardware_version.unique_id, 16U);
    alen = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&am, other_buf, true);
    bad_t.length = (uint16_t)alen;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]);
    am.node_id = 126U;
    alen = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&am, other_buf, true);
    bad_t.length = (uint16_t)alen;
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]);
    DC_CHECK(s_nodes[1].node_id == 0U);

    /* Run classic multi-stage allocation to completion! */
    for (unsigned step = 0U; step < 300U && s_nodes[1].node_id == 0U; step++) {
        now += 20000U;
        dc_node_tick(&s_nodes[0], now);
        dc_node_tick(&s_nodes[1], now);
        dc_services_tick(&s_svcs[0], now);
        dc_services_tick(&s_svcs[1], now);
        s_deliver_bus(2U, now);
    }
    DC_CHECK(s_nodes[1].node_id >= 1U && s_nodes[1].node_id <= 125U);

    /* Once allocated, allocatee ignores further allocation messages. */
    dc_services_on_allocation(&s_nodes[1], &bad_t, &s_svcs[1]);

#if DC_FRAME_FD
    /* 2. CAN FD single-stage 16-byte allocation. */
    now += S_SEC;
    s_setup_node(0U, 1U, true, 0xA0U, 2U, now);
    s_setup_node(1U, 0U, true, 0xC0U, 0U, now);
    s_svcs[1].preferred_node_id = 55U;
    dc_allocator_enable(&s_svcs[0], true);
    for (unsigned step = 0U; step < 150U && s_nodes[1].node_id == 0U; step++) {
        now += 20000U;
        dc_services_tick(&s_svcs[0], now);
        dc_services_tick(&s_svcs[1], now);
        s_deliver_bus(2U, now);
    }
    DC_CHECK(s_nodes[1].node_id == 55U);
#endif
}

/* @verifies REQ-SVC-HLR-004, REQ-SVC-LLR-008, REQ-SVC-LLR-009, REQ-SVC-LLR-010, REQ-SVC-LLR-011 [normal, robustness] (services_allocator_server) */
static void services_allocator_server(void)
{
    uint64_t now = S_SEC;
    memset(&s_obs, 0, sizeof s_obs);
    s_setup_node(0U, 10U, false, 0x10U, 2U, now);
    s_svcs[0].on_allocated = s_on_alloc;
    s_svcs[0].on_allocated_user = &s_obs;

    /* Invalid argument tests on dc_allocator_* APIs + alloc_register_self edge cases (node==NULL, zero UID, init w/ enabled). */
    dc_services_t uninit_svc;
    memset(&uninit_svc, 0, sizeof uninit_svc);
    dc_allocator_enable(&uninit_svc, true); /* s->node == NULL -> returns safely */
    /* Node with all-zero unique_id + allocator_enabled already true before dc_services_init. */
    s_setup_node(2U, 15U, false, 0x00U, 0U, now);
    memset(s_svcs[2].info.hardware_version.unique_id, 0, 16U);
    s_svcs[2].allocator_enabled = true;
    dc_services_init(&s_svcs[2], &s_nodes[2], now);
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[2], 15U) && dc_allocator_count(&s_svcs[2]) == 0U);
    /* Lazy self-registration on allocator_server_rx and allocator_tick after node ID is assigned post-enable. */
    s_setup_node(2U, 0U, false, 0x25U, 0U, now);
    dc_allocator_enable(&s_svcs[2], true); /* node_id == 0 -> alloc_self_registered stays false */
    dc_node_set_id(&s_nodes[2], 16U);
    dc_transfer_t lazy_tr;
    memset(&lazy_tr, 0, sizeof lazy_tr);
    lazy_tr.transfer = DC_TRANSFER_MESSAGE; lazy_tr.source = 99U;
    dc_services_on_allocation(&s_nodes[2], &lazy_tr, &s_svcs[2]); /* hits !alloc_self_registered in allocator_server_rx */
    DC_CHECK(s_svcs[2].alloc_self_registered);
    s_setup_node(2U, 0U, false, 0x26U, 0U, now);
    dc_allocator_enable(&s_svcs[2], true);
    dc_node_set_id(&s_nodes[2], 17U);
    dc_services_tick(&s_svcs[2], now + 100U); /* hits !alloc_self_registered in allocator_tick */
    DC_CHECK(s_svcs[2].alloc_self_registered);

    DC_CHECK(!dc_allocator_seed(&s_svcs[0], 0U, s_svcs[0].info.hardware_version.unique_id));
    DC_CHECK(!dc_allocator_seed(&s_svcs[0], 128U, s_svcs[0].info.hardware_version.unique_id));
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 5U, NULL)); /* NULL uid marks occupied with all-zero uid */
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], NULL) == 0U);
    DC_CHECK(!dc_allocator_is_occupied(&s_svcs[0], 0U));
    DC_CHECK(!dc_allocator_is_occupied(&s_svcs[0], 128U));
    dc_allocator_clear(&s_svcs[0]);
    DC_CHECK(dc_allocator_get(&s_svcs[0], 0U) == NULL);

    /* Enable allocator (registers self ID 10), disable, re-enable. */
    dc_allocator_enable(&s_svcs[0], true);
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[0], 10U));
    DC_CHECK(dc_allocator_count(&s_svcs[0]) == 1U);
    DC_CHECK(dc_allocator_get(&s_svcs[0], 0U) != NULL);
    DC_CHECK(dc_allocator_get(&s_svcs[0], 1U) == NULL);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], s_svcs[0].info.hardware_version.unique_id) == 10U);
    dc_allocator_enable(&s_svcs[0], false);
    dc_allocator_enable(&s_svcs[0], true);

    /* Seed valid entry, update same UID to new ID (moves occupied bit), overwrite ID with new UID,
     * and seed with all-zero UID (ignored in find_uid). */
    uint8_t uid1[16], uid2[16], zero_uid[16];
    memset(zero_uid, 0, 16U);
    for (unsigned i = 0U; i < 16U; i++) { uid1[i] = (uint8_t)(0x40U + i); uid2[i] = (uint8_t)(0x60U + i); }
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 42U, uid1));
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 42U);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], zero_uid) == 0U);
    /* Same UID re-seeded to same ID (no-op update) and then to a different ID (43). */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 42U, uid1));
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 43U, uid1));
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 43U && dc_allocator_is_occupied(&s_svcs[0], 43U));
    /* Different UID takes over occupied ID 43 (stale entry replaced). */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 43U, uid2));
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid2) == 43U);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 0U);
    /* Seed an all-zero UID at ID 44, then verify find_uid skips it. */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 44U, zero_uid));
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[0], 44U));

    /* Fill table to DC_ALLOCATOR_MAX_ENTRIES to test table-full rejection. */
    dc_allocator_clear(&s_svcs[0]);
    for (unsigned k = 0U; k < DC_ALLOCATOR_MAX_ENTRIES; k++) {
        uint8_t u[16];
        memset(u, (int)(k + 1U), 16U);
        DC_CHECK(dc_allocator_seed(&s_svcs[0], (uint8_t)(k + 1U), u));
    }
    uint8_t u_extra[16];
    memset(u_extra, 0xFE, 16U);
    DC_CHECK(!dc_allocator_seed(&s_svcs[0], 100U, u_extra));

    /* Custom [allocator_min_id, allocator_max_id] bounds, preferred ID upward search,
     * preferred ID downward search, invalid range (min > max), and exhausted pool! */
    dc_allocator_clear(&s_svcs[0]);
    s_svcs[0].allocator_min_id = 50U;
    s_svcs[0].allocator_max_id = 52U;
    /* Feed anonymous 16-byte FD-style / multi-stage allocation requests directly to test all branches:
     * - bad decode (< 1 byte), len == 0, non-first when query_len == 0,
     * - 500 ms follow-up timeout clearing query_len,
     * - stage 1 (6 bytes), stage 2 (6 bytes), stage 3 (4 bytes),
     * - overlong chunk (> 16 total),
     * - preferred_id == 51 (free -> 51), preferred_id == 51 again (taken -> upward 52),
     * - preferred_id == 52 (52 taken -> downward 50), preferred_id == 50 (all 50..52 full -> no reply!),
     * - known UID re-request returns its existing ID even when pool is full! */
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    dc_transfer_t tr;
    memset(&tr, 0, sizeof tr);
    tr.transfer = DC_TRANSFER_MESSAGE;
    tr.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID;
    tr.source = 0U;
    tr.timestamp_us = now;

    /* Bad decode. */
    tr.payload = buf; tr.length = 0U;
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);

    struct uavcan_protocol_dynamic_node_id_Allocation req;
    /* len == 0 ignored, and classic len > 6 (e.g. 8) ignored (m.unique_id.len > max_req). */
    memset(&req, 0, sizeof req); req.first_part_of_unique_id = true; req.unique_id.len = 0U;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    req.unique_id.len = 8U;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);

    /* Non-first when query_len == 0 ignored. */
    req.first_part_of_unique_id = false; req.unique_id.len = 6U;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);

    /* First part (6 bytes), then follow-up timeout (> 500 ms) cleared by allocator_server_rx directly AND by tick! */
    req.first_part_of_unique_id = true; req.unique_id.len = 6U; memcpy(req.unique_id.data, uid1, 6U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 6U);
    tr.timestamp_us = now + 600000U;
    req.first_part_of_unique_id = false; /* timed out -> resets query_len to 0, then non-first rejected! */
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 0U);
    now = tr.timestamp_us;
    req.first_part_of_unique_id = true;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 6U);
    dc_services_tick(&s_svcs[0], now + 600000U);
    DC_CHECK(s_svcs[0].alloc_query_len == 0U);

    /* Multi-stage 6 + 6 + 6 (> 16 bytes -> truncated/clamped or rejected) and normal 6 + 6 + 4 for uid1 (pref 51). */
    now += 700000U;
    tr.timestamp_us = now;
    req.node_id = 51U; req.first_part_of_unique_id = true; req.unique_id.len = 6U; memcpy(req.unique_id.data, uid1, 6U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    req.first_part_of_unique_id = false; req.unique_id.len = 6U; memcpy(req.unique_id.data, uid1 + 6, 6U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    req.unique_id.len = 6U; /* 12 + 6 > 16 -> rejected as oversized chunk */
    memcpy(req.unique_id.data, uid1 + 12, 4U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 0U);
    /* Complete stage 3 with exact 4 remaining bytes -> allocates 51! */
    req.node_id = 51U; req.first_part_of_unique_id = true; req.unique_id.len = 6U; memcpy(req.unique_id.data, uid1, 6U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    req.first_part_of_unique_id = false; req.unique_id.len = 6U; memcpy(req.unique_id.data, uid1 + 6, 6U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    req.unique_id.len = 4U; memcpy(req.unique_id.data, uid1 + 12, 4U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 51U);

    /* Second UID (uid2) with pref=51 (taken -> upward finds 52) via single-stage 16-byte FD request. */
    tr.canfd = true;
    req.node_id = 51U; req.first_part_of_unique_id = true; req.unique_id.len = 16U; memcpy(req.unique_id.data, uid2, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid2) == 52U);

    /* Third UID (uid3) with pref=52 (taken, upward empty -> downward finds 50). */
    uint8_t uid3[16], uid4[16];
    memset(uid3, 0x77, 16U); memset(uid4, 0x88, 16U);
    req.node_id = 52U; req.first_part_of_unique_id = true; req.unique_id.len = 16U; memcpy(req.unique_id.data, uid3, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid3) == 50U);

    /* Fourth UID (uid4) when [50..52] is completely full (pref=50, pref=10 < lo, and pref=0) -> not allocated. */
    req.node_id = 50U; memcpy(req.unique_id.data, uid4, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 0U);
    req.node_id = 10U; /* preferred < lo when [lo..hi] all occupied */
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 0U);
    req.node_id = 0U;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 0U);

    /* Known UID (uid1) re-requesting while pool is full still receives its existing ID 51! */
    memcpy(req.unique_id.data, uid1, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid1) == 51U);

    /* Invalid ranges: max_id > 125 and min_id > max_id; then pref < min / pref > max clamping. */
    s_svcs[0].allocator_min_id = 50U; s_svcs[0].allocator_max_id = 126U;
    memcpy(req.unique_id.data, uid4, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 0U);
    s_svcs[0].allocator_min_id = 60U; s_svcs[0].allocator_max_id = 55U;
    memcpy(req.unique_id.data, uid4, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 0U);

    s_svcs[0].allocator_min_id = 60U; s_svcs[0].allocator_max_id = 65U;
    req.node_id = 10U; /* < min_id -> clamped to 60 */
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid4) == 60U);

    uint8_t uid5[16];
    memset(uid5, 0x99, 16U);
    req.node_id = 120U; /* > max_id -> clamped to 65 */
    memcpy(req.unique_id.data, uid5, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uid5) == 65U);

    /* Non-anonymous allocation message received by allocator server -> ignored by allocator_on_allocation. */
    tr.source = 40U;
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);

    /* New allocator edge cases from main:
     * 1. All-zero 16-byte UID allocation query is rejected without allocating.
     * 2. Existing UID seeded on maintenance ID 126 (> 125) is reassigned into 1..125.
     * 3. Moving UID A onto an ID held by UID B clears B's slot (held != slot); seeding NULL on held ID clears it.
     * 4. Full allocation table (DC_ALLOCATOR_MAX_ENTRIES) refuses to grant an unrecorded ID. */
    dc_allocator_clear(&s_svcs[0]);
    s_svcs[0].allocator_min_id = 1U;
    s_svcs[0].allocator_max_id = 125U;
    uint8_t uA[16], uB[16], uZ[16];
    memset(uA, 0xA1, 16U); memset(uB, 0xB2, 16U); memset(uZ, 0, 16U);
    /* Move uA onto ID 52 already held by uB -> held != slot branch! */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 51U, uA));
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 52U, uB));
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 52U, uA));
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uA) == 52U && dc_allocator_find_uid(&s_svcs[0], uB) == 0U);
    /* Seed NULL onto held ID 52 -> clears existing entry while keeping occupied bit. */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 52U, NULL));
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uA) == 0U && dc_allocator_is_occupied(&s_svcs[0], 52U));
    /* All-zero 16-byte UID query rejected. */
    tr.source = 0U; tr.timestamp_us = now += S_SEC;
    req.node_id = 0U; req.first_part_of_unique_id = true; req.unique_id.len = 16U;
    memcpy(req.unique_id.data, uZ, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 0U);
    /* Seed uA at maintenance ID 126 -> allocation query moves uA into 1..125. */
    DC_CHECK(dc_allocator_seed(&s_svcs[0], 126U, uA));
    memcpy(req.unique_id.data, uA, 16U);
    tr.timestamp_us = now += S_SEC;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    const uint8_t moved = dc_allocator_find_uid(&s_svcs[0], uA);
    DC_CHECK(moved >= 1U && moved <= 125U);
    /* Fill all DC_ALLOCATOR_MAX_ENTRIES slots while free node IDs still exist -> alloc_store_entry returns false! */
    dc_allocator_clear(&s_svcs[0]);
    for (uint8_t k = 0U; k < DC_ALLOCATOR_MAX_ENTRIES; k++) {
        uint8_t uk[16];
        memset(uk, (uint8_t)(k + 1U), 16U);
        DC_CHECK(dc_allocator_seed(&s_svcs[0], (uint8_t)(k + 2U), uk));
    }
    memcpy(req.unique_id.data, uB, 16U);
    tr.timestamp_us = now += S_SEC;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, false);
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], uB) == 0U);
}

/* Frames are stamped as they arrive, so one can be later than the `now` its loop pass read before
 * draining the receive queue, and two interfaces' frames can be slightly out of order.  Neither
 * makes a query or a node look timed out.
 * @verifies REQ-SVC-HLR-004, REQ-SVC-HLR-005, REQ-SVC-LLR-009, REQ-SVC-LLR-012, REQ-SVC-LLR-013 [robustness] (services_allocator_clock_order) */
static void services_allocator_clock_order(void)
{
    const uint64_t now = 100U * S_SEC;
    s_setup_node(0U, 1U, false, 0x10U, 2U, now);
    dc_allocator_enable(&s_svcs[0], true);

    struct uavcan_protocol_dynamic_node_id_Allocation req;
    memset(&req, 0, sizeof req);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    dc_transfer_t tr;
    memset(&tr, 0, sizeof tr);
    tr.transfer = DC_TRANSFER_MESSAGE;
    tr.payload = buf;
    req.first_part_of_unique_id = true;
    req.unique_id.len = 6U;
    memset(req.unique_id.data, 0xA5, 16U);
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);

    /* First part stamped 1 ms after the tick's time: the query goes on. */
    tr.timestamp_us = now + 1000U;
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 6U);
    dc_services_tick(&s_svcs[0], now);
    DC_CHECK(s_svcs[0].alloc_query_len == 6U);
    /* Second part stamped before the first. */
    req.first_part_of_unique_id = false;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&req, buf, true);
    tr.timestamp_us = now + 500U;
    dc_services_on_allocation(&s_nodes[0], &tr, &s_svcs[0]);
    DC_CHECK(s_svcs[0].alloc_query_len == 12U);
    /* FOLLOWUP_TIMEOUT_MS (500 ms) after the last part it still expires. */
    dc_services_tick(&s_svcs[0], now + 500500U);
    DC_CHECK(s_svcs[0].alloc_query_len == 12U);
    dc_services_tick(&s_svcs[0], now + 500501U);
    DC_CHECK(s_svcs[0].alloc_query_len == 0U);

    /* A checked node's NodeStatus stamped before its previous one is not a node coming back. */
    struct uavcan_protocol_NodeStatus ns;
    memset(&ns, 0, sizeof ns);
    uint8_t ns_buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    tr.source = 40U;
    tr.payload = ns_buf;
    tr.length = (uint16_t)dc_encode_uavcan_protocol_NodeStatus(&ns, ns_buf, true);
    tr.timestamp_us = now + (2U * S_SEC);
    dc_services_on_node_status(&s_nodes[0], &tr, &s_svcs[0]);
    uint64_t at = now + (2U * S_SEC);
    for (unsigned r = 0U; r < 3U; r++) {               /* never answers: checked after three requests */
        dc_services_tick(&s_svcs[0], at);
        DC_CHECK(s_svcs[0].alloc_discover_node == 40U);
        at += DC_REQUEST_TIMEOUT_US + 1U;
        dc_node_tick(&s_nodes[0], at);
    }
    dc_services_tick(&s_svcs[0], at);
    DC_CHECK(s_svcs[0].alloc_discover_node == 0U);     /* not asked again */
    tr.timestamp_us -= 20000U;
    dc_services_on_node_status(&s_nodes[0], &tr, &s_svcs[0]);
    dc_services_tick(&s_svcs[0], at);
    DC_CHECK(s_svcs[0].alloc_discover_node == 0U);
    /* Back within OFFLINE_TIMEOUT_MS: still checked.  Back after it: asked again. */
    tr.timestamp_us += 2900000U;
    dc_services_on_node_status(&s_nodes[0], &tr, &s_svcs[0]);
    dc_services_tick(&s_svcs[0], at);
    DC_CHECK(s_svcs[0].alloc_discover_node == 0U);
    tr.timestamp_us += 3100000U;
    dc_services_on_node_status(&s_nodes[0], &tr, &s_svcs[0]);
    dc_services_tick(&s_svcs[0], at);
    DC_CHECK(s_svcs[0].alloc_discover_node == 40U);
}

/* @verifies REQ-SVC-HLR-005, REQ-SVC-LLR-012, REQ-SVC-LLR-013, REQ-SVC-LLR-014 [normal, robustness] (services_allocator_discovery) */
static void services_allocator_discovery(void)
{
    uint64_t now = S_SEC;
    memset(&s_obs, 0, sizeof s_obs);
    s_setup_node(0U, 1U, false, 0x10U, 2U, now);   /* allocator with pending_requests=2 */
    s_setup_node(1U, 30U, false, 0x30U, 0U, now);  /* responding peer node */
    s_svcs[0].on_allocated = s_on_alloc;
    s_svcs[0].on_allocated_user = &s_obs;
    s_svcs[0].on_node_status = s_on_ns;
    s_svcs[0].on_node_status_user = &s_obs;
    dc_allocator_enable(&s_svcs[0], true);

    /* 1. Peer 30 broadcasts NodeStatus -> observer notified + allocator discovers peer 30 via GetNodeInfo!
     *    Also verify allocation requests are deferred both while alloc_discover bitmap is non-zero AND
     *    while alloc_discover_node != 0. */
    now += S_SEC;
    dc_services_tick(&s_svcs[1], now);
    s_deliver_bus(2U, now);
    DC_CHECK(s_obs.ns_cb_count == 1U && s_obs.last_ns_src == 30U);
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[0], 30U));
    dc_transfer_t defer_tr;
    memset(&defer_tr, 0, sizeof defer_tr);
    defer_tr.transfer = DC_TRANSFER_MESSAGE; defer_tr.source = 0U; defer_tr.timestamp_us = now;
    dc_services_on_allocation(&s_nodes[0], &defer_tr, &s_svcs[0]); /* deferred: alloc_discover[30>>3] != 0 */
    dc_services_tick(&s_svcs[0], now + 1000U); /* sends GetNodeInfo request -> alloc_discover_node == 30 */
    dc_services_on_allocation(&s_nodes[0], &defer_tr, &s_svcs[0]); /* deferred: alloc_discover_node != 0 */
    /* NodeStatus from peer 30 while alloc_discover_node == 30 does NOT re-queue discover bit. */
    struct uavcan_protocol_NodeStatus ns_tmp;
    memset(&ns_tmp, 0, sizeof ns_tmp);
    uint8_t ns_tmp_buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t ns_tmp_len = dc_encode_uavcan_protocol_NodeStatus(&ns_tmp, ns_tmp_buf, true);
    dc_transfer_t nst_dup;
    memset(&nst_dup, 0, sizeof nst_dup);
    nst_dup.transfer = DC_TRANSFER_MESSAGE; nst_dup.source = 30U; nst_dup.payload = ns_tmp_buf; nst_dup.length = (uint16_t)ns_tmp_len;
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]);
    s_deliver_bus(2U, now + 2000U);            /* peer 30 receives req & queues resp */
    s_deliver_bus(2U, now + 3000U);            /* allocator receives resp & stores UID! */
    DC_CHECK(dc_allocator_find_uid(&s_svcs[0], s_svcs[1].info.hardware_version.unique_id) == 30U);
    /* NodeStatus from already-checked peer 30 (normal, restart via uptime decrease, and comeback after OFFLINE_TIMEOUT_MS),
     * plus from self (node_id 1) and wrong transfer kind. */
    ns_tmp.uptime_sec = 10U;
    nst_dup.timestamp_us = now + 4000U;
    nst_dup.length = (uint16_t)dc_encode_uavcan_protocol_NodeStatus(&ns_tmp, ns_tmp_buf, true);
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]); /* higher uptime, within timeout -> stays checked */
    /* Comeback after OFFLINE_TIMEOUT_MS (> 3000 ms) -> clears alloc_checked and re-queues discovery! */
    ns_tmp.uptime_sec = 20U;
    nst_dup.timestamp_us = now + 5000000ULL;
    nst_dup.length = (uint16_t)dc_encode_uavcan_protocol_NodeStatus(&ns_tmp, ns_tmp_buf, true);
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]);
    /* Re-mark checked and test uptime decrease (restart within timeout) -> also clears alloc_checked! */
    dc_services_tick(&s_svcs[0], now + 5001000ULL);
    s_deliver_bus(2U, now + 5002000ULL);
    s_deliver_bus(2U, now + 5003000ULL);
    ns_tmp.uptime_sec = 1U;
    nst_dup.timestamp_us = now + 5004000ULL;
    nst_dup.length = (uint16_t)dc_encode_uavcan_protocol_NodeStatus(&ns_tmp, ns_tmp_buf, true);
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]);
    dc_services_tick(&s_svcs[0], now + 5005000ULL);
    s_deliver_bus(2U, now + 5006000ULL);
    s_deliver_bus(2U, now + 5007000ULL);
    nst_dup.source = 1U;
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]); /* source == node->node_id */
    nst_dup.transfer = DC_TRANSFER_REQUEST;
    dc_services_on_node_status(&s_nodes[0], &nst_dup, &s_svcs[0]); /* transfer != MESSAGE */

    /* alloc_store_entry notification MC/DC paths via GetNodeInfoResponse (notify=true):
     * - same UID moving to new ID (changed=true, notify=true, on_allocated!=NULL and ==NULL)
     * - same ID with different UID (notify=true, on_allocated!=NULL and ==NULL) */
    uint8_t gni_buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    struct uavcan_protocol_GetNodeInfoResponse gni;
    memset(&gni, 0, sizeof gni);
    memcpy(gni.hardware_version.unique_id, s_svcs[1].info.hardware_version.unique_id, 16U);
    int32_t gni_len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&gni, gni_buf, true);
    dc_transfer_t gni_tr;
    memset(&gni_tr, 0, sizeof gni_tr);
    gni_tr.transfer = DC_TRANSFER_RESPONSE; gni_tr.payload = gni_buf; gni_tr.length = (uint16_t)gni_len;
    gni_tr.source = 30U; /* same UID, same ID -> changed=false */
    dc_services_on_get_node_info_response(&s_nodes[0], &gni_tr, &s_svcs[0]);
    gni_tr.source = 33U; /* same UID moved to ID 33 -> changed=true, on_allocated!=NULL */
    dc_services_on_get_node_info_response(&s_nodes[0], &gni_tr, &s_svcs[0]);
    s_svcs[0].on_allocated = NULL;
    gni_tr.source = 34U; /* same UID moved to ID 34 -> changed=true, on_allocated==NULL */
    dc_services_on_get_node_info_response(&s_nodes[0], &gni_tr, &s_svcs[0]);
    /* Different UID on existing ID 34 (notify=true, on_allocated==NULL then !=NULL). */
    gni.hardware_version.unique_id[0] ^= 0x55U;
    gni_len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&gni, gni_buf, true);
    gni_tr.length = (uint16_t)gni_len;
    dc_services_on_get_node_info_response(&s_nodes[0], &gni_tr, &s_svcs[0]);
    s_svcs[0].on_allocated = s_on_alloc;
    gni.hardware_version.unique_id[0] ^= 0xAAU;
    gni_len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&gni, gni_buf, true);
    gni_tr.length = (uint16_t)gni_len;
    dc_services_on_get_node_info_response(&s_nodes[0], &gni_tr, &s_svcs[0]);

    /* 2. Silent peer 31 sends NodeStatus but never answers GetNodeInfo -> retries 3 times then marks checked! */
    struct uavcan_protocol_NodeStatus ns;
    memset(&ns, 0, sizeof ns);
    uint8_t ns_buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t nslen = dc_encode_uavcan_protocol_NodeStatus(&ns, ns_buf, true);
    dc_transfer_t nst;
    memset(&nst, 0, sizeof nst);
    nst.transfer = DC_TRANSFER_MESSAGE;
    nst.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID;
    nst.source = 31U;
    nst.payload = ns_buf;
    nst.length = (uint16_t)nslen;
    dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]);
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[0], 31U));
    /* Repeat NodeStatus while queued/checked. */
    dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]);
    /* Invalid NodeStatus (bad decode len == 0, source == 0, source > 127). */
    nst.length = 0U; dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]);
    nst.length = (uint16_t)nslen; nst.source = 0U; dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]);
    nst.source = 128U; dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]);

    /* Drive 4 timeout cycles (initial + 3 retries) so peer 31 exhausts retries and gets marked checked. */
    for (unsigned r = 0U; r < 5U; r++) {
        dc_services_tick(&s_svcs[0], now += 10000U);
        /* Tick while alloc_discover_node != 0 (early return branch). */
        dc_services_tick(&s_svcs[0], now += 10000U);
        /* Drain TX so queue does not fill. */
        while (dc_tx_peek(&s_nodes[0], DC_IFACE_ALL, now) != NULL) dc_tx_pop(&s_nodes[0], DC_IFACE_ALL);
        now += DC_REQUEST_TIMEOUT_US + 10000U;
        dc_node_tick(&s_nodes[0], now);
    }
    DC_CHECK(s_svcs[0].alloc_discover_node == 0U);

    /* 3. GetNodeInfoResponse robustness: wrong transfer kind, source == 0, source > 127, disabled allocator,
     *    mismatched timeout source, corrupt GetNodeInfoResponse payload. */
    dc_transfer_t gr;
    memset(&gr, 0, sizeof gr);
    gr.transfer = DC_TRANSFER_REQUEST; gr.source = 30U;
    dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    gr.transfer = DC_TRANSFER_RESPONSE;
    gr.source = 0U; dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    gr.source = 128U; dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    gr.source = 40U; gr.timed_out = true; /* timed out for non-matching node */
    dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    gr.timed_out = false; gr.payload = ns_buf; gr.length = 2U; /* corrupt payload (< GetNodeInfoResponse min) */
    dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    dc_allocator_enable(&s_svcs[0], false);
    dc_services_on_get_node_info_response(&s_nodes[0], &gr, &s_svcs[0]);
    nst.source = 32U;
    dc_services_on_node_status(&s_nodes[0], &nst, &s_svcs[0]); /* disabled allocator still calls on_node_status */

    /* 4. pending_requests == 0 fallback + dc_request failure (tx_capacity == 0) in allocator_tick! */
    s_setup_node(2U, 2U, false, 0x22U, 0U, now);
    dc_allocator_enable(&s_svcs[2], true);
    nst.source = 35U;
    dc_services_on_node_status(&s_nodes[2], &nst, &s_svcs[2]);
    dc_services_tick(&s_svcs[2], now += 1000U);
    DC_CHECK(dc_allocator_is_occupied(&s_svcs[2], 35U));
    DC_CHECK(s_svcs[2].alloc_discover_node == 0U);

    /* dc_request failing inside allocator_tick (pending_requests = 1, tx_capacity = 0 -> r < 0). */
    dc_node_config_t zero_tx_cfg;
    memset(&zero_tx_cfg, 0, sizeof zero_tx_cfg);
    zero_tx_cfg.node_id = 3U; zero_tx_cfg.tx_capacity = 0U; zero_tx_cfg.tid_slots = 2U; zero_tx_cfg.pending_requests = 1U;
    DC_CHECK(dc_node_init(&s_nodes[3], &zero_tx_cfg, s_arena[3], sizeof s_arena[3]) == DC_OK);
    memset(&s_svcs[3], 0, sizeof s_svcs[3]);
    dc_services_init(&s_svcs[3], &s_nodes[3], now);
    dc_allocator_enable(&s_svcs[3], true);
    nst.source = 36U;
    dc_services_on_node_status(&s_nodes[3], &nst, &s_svcs[3]);
    dc_services_tick(&s_svcs[3], now += 1000U);
    DC_CHECK(s_svcs[3].alloc_discover_node == 0U); /* request failed, peer remains queued */
}

static const dc_test_case_t CASES[] = {
    {"services_status_and_info", services_status_and_info},
    {"services_allocation_client", services_allocation_client},
    {"services_allocator_server", services_allocator_server},
    {"services_allocator_clock_order", services_allocator_clock_order},
    {"services_allocator_discovery", services_allocator_discovery},
};

DC_TEST_MAIN("test_services", CASES)
