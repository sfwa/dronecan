/*
 * Built-in services on a virtual bus: an allocatee gets its node ID from a minimal allocator
 * (allocatee rules A to E), then publishes NodeStatus and answers GetNodeInfo.  Run once with
 * classic frames and once with CAN FD (one-stage allocation).  Build with the sanitizers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define MS 1000ULL

static const uint8_t UID[16] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
                                0xA8, 0xA9, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF};

static uint32_t rng = 99;
static uint32_t rnd(void* user) { (void)user; rng = rng * 1103515245U + 12345U; return rng >> 8; }

/* ---- Allocator (the test's side) -------------------------------------------------------- */

static uint8_t got_uid[16], got_len;
static unsigned requests, stages, status_seen, info_seen;
static uint64_t last_request_us, min_gap_us = ~0ULL, max_gap_us;
static uint64_t now;

static void allocator_rx(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)user;
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    CHECK(dc_decode_uavcan_protocol_dynamic_node_id_Allocation(t->payload, t->length, &m, !t->canfd) >= 0);
    if (t->source != 0U) return;
    requests++;
    if (m.first_part_of_unique_id) {
        if (last_request_us) {
            const uint64_t gap = t->timestamp_us - last_request_us;
            if (gap < min_gap_us) min_gap_us = gap;
            if (gap > max_gap_us) max_gap_us = gap;
        }
        last_request_us = t->timestamp_us;
        got_len = 0;
    }
    CHECK(m.unique_id.len <= (t->canfd ? 16U : 6U));
    memcpy(&got_uid[got_len], m.unique_id.data, m.unique_id.len);
    got_len = (uint8_t)(got_len + m.unique_id.len);
    stages++;
    struct uavcan_protocol_dynamic_node_id_Allocation r;
    memset(&r, 0, sizeof r);
    r.unique_id.len = got_len;
    memcpy(r.unique_id.data, got_uid, got_len);
    r.node_id = got_len == 16U ? 77U : 0U;
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&r, buf, !n->cfg.fd);
    CHECK(len > 0);
    CHECK(dc_publish(n, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED,
                     24, buf, (uint16_t)len, t->timestamp_us) > 0);
}

static void status_rx(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)n; (void)user;
    struct uavcan_protocol_NodeStatus m;
    CHECK(dc_decode_uavcan_protocol_NodeStatus(t->payload, t->length, &m, !t->canfd) >= 0);
    CHECK(t->source == 77U && m.health == 1U && m.vendor_specific_status_code == 0xBEEF);
    status_seen++;
}

static void info_rx(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)n; (void)user;
    CHECK(!t->timed_out);
    static struct uavcan_protocol_GetNodeInfoResponse r;
    CHECK(dc_decode_uavcan_protocol_GetNodeInfoResponse(t->payload, t->length, &r, !t->canfd) >= 0);
    CHECK(memcmp(r.hardware_version.unique_id, UID, 16) == 0);
    CHECK(r.name.len == 14 && memcmp(r.name.data, "org.sfwa.test1", 14) == 0);
    CHECK(r.software_version.major == 2 && r.status.uptime_sec >= 1U);
    info_seen++;
}

/* ---- Bus ------------------------------------------------------------------------------- */

static void pump(dc_node_t* from, dc_node_t* to)
{
    const dc_frame_t* f;
    while ((f = dc_tx_peek(from, 0, now)) != NULL) {
        dc_frame_t g = *f;
        g.iface = 0;
        (void)dc_rx_frame(to, &g, now);
        dc_tx_pop(from, 0);
    }
}

static _Alignas(8) uint8_t arena_n[1 << 15], arena_a[1 << 15];

static void run(bool fd)
{
    static dc_services_t svc;
    memset(&svc, 0, sizeof svc);
    memcpy(svc.info.hardware_version.unique_id, UID, 16);
    svc.info.software_version.major = 2;
    svc.info.name.len = 14;
    memcpy(svc.info.name.data, "org.sfwa.test1", 14);
    svc.info.status.health = 1;
    svc.info.status.vendor_specific_status_code = 0xBEEF;
    svc.random = rnd;
    svc.status_period_ms = 500;

    static const dc_subscription_t node_subs[] = { DC_SERVICES_SUBSCRIPTIONS(&svc) };
    dc_node_t node, alloc;
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.subscriptions = node_subs;
    c.subscription_count = sizeof node_subs / sizeof node_subs[0];
    c.node_id = 0;
    c.fd = fd;
    c.tx_capacity = 64;
    c.tid_slots = 4;
    CHECK(dc_node_init(&node, &c, arena_n, sizeof arena_n) == DC_OK);

    static const dc_subscription_t alloc_subs[] = {
        {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED,
         UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 4, allocator_rx, NULL},
        {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
         UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 4, status_rx, NULL},
        {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1, NULL, NULL},
    };
    dc_node_config_t ac = c;
    ac.subscriptions = alloc_subs;
    ac.subscription_count = 3;
    ac.node_id = 1;
    ac.pending_requests = 2;
    CHECK(dc_node_init(&alloc, &ac, arena_a, sizeof arena_a) == DC_OK);

    got_len = 0;
    requests = stages = status_seen = info_seen = 0;
    last_request_us = 0;
    min_gap_us = ~0ULL;
    max_gap_us = 0;
    now = 1000 * MS;
    dc_services_init(&svc, &node, now);
    uint64_t allocated_at = 0;
    for (unsigned step = 0; step < 1000; step++) {          /* 10 s in 10 ms steps */
        now += 10 * MS;
        dc_node_tick(&node, now);
        dc_services_tick(&svc, now);
        dc_node_tick(&alloc, now);
        pump(&node, &alloc);
        pump(&alloc, &node);
        if (node.node_id != 0U && allocated_at == 0U) allocated_at = now;
        if (allocated_at && now == allocated_at + 2000 * MS) {
            uint8_t empty[1];
            CHECK(dc_request(&alloc, 77, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED,
                             30, empty, 0, now, info_rx, NULL) >= 0);
        }
    }
    printf("%s: allocated node %u after %u requests (%u stages) at %.2f s; %u NodeStatus; GetNodeInfo %u\n",
           fd ? "CAN FD" : "classic", node.node_id, requests, stages, (double)(allocated_at - 1000 * MS) / 1e6,
           status_seen, info_seen);
    CHECK(node.node_id == 77U);
    CHECK(memcmp(got_uid, UID, 16) == 0);
    CHECK(stages == (fd ? 1U : 3U) && requests == stages);         /* no extra requests once allocated */
    CHECK(allocated_at - 1000 * MS >= 600 * MS && allocated_at - 1000 * MS <= 1000 * MS + 3 * 410 * MS);
    /* Status every 500 ms from allocation to the end. */
    const unsigned expect = (unsigned)((now - allocated_at) / (500 * MS));
    CHECK(status_seen >= expect && status_seen <= expect + 1U);
    CHECK(info_seen == 1);
}

int main(void)
{
    run(false);
#if DC_FRAME_FD
    run(true);
#endif
    return 0;
}
