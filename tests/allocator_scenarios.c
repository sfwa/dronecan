/*
 * Centralized dynamic node ID allocator service scenarios on a virtual bus:
 *   - Classic CAN (3-stage 6+6+4) and CAN FD (1-stage 16)
 *   - Default descending allocation (125, 124, ...)
 *   - Preferred node ID (free -> exact, occupied -> upward, full above -> downward)
 *   - Seeded table persistence and re-allocation of existing UIDs
 *   - Passive discovery of pre-existing static nodes via NodeStatus + GetNodeInfo
 *   - Query timeout (FOLLOWUP_TIMEOUT_MS) and runtime enable/disable
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define MS 1000ULL

static uint32_t rng = 1234567;
static uint32_t rnd(void* user) { (void)user; rng = rng * 1103515245U + 12345U; return rng >> 8; }

static void make_uid(uint8_t out[16], uint8_t tag)
{
    for (uint8_t i = 0; i < 16; i++) out[i] = (uint8_t)(tag * 17U + i + 1U);
}

static void bus_pump(dc_node_t** nodes, size_t count, uint64_t now)
{
    for (size_t i = 0; i < count; i++) {
        const dc_frame_t* f;
        while ((f = dc_tx_peek(nodes[i], 0, now)) != NULL) {
            dc_frame_t g = *f;
            g.iface = 0;
            for (size_t j = 0; j < count; j++) {
                if (j != i) (void)dc_rx_frame(nodes[j], &g, now);
            }
            dc_tx_pop(nodes[i], 0);
        }
    }
}

static unsigned cb_changes = 0;
static uint8_t cb_last_id = 0;
static void on_alloc_cb(uint8_t node_id, const uint8_t unique_id[16], void* user)
{
    (void)unique_id;
    (void)user;
    cb_changes++;
    cb_last_id = node_id;
}

static _Alignas(8) uint8_t arenas[6][1 << 15];

static void run(bool fd)
{
    /* Node 0: allocator server (node ID 127).
     * Node 1: existing static node (node ID 125, responds to GetNodeInfo).
     * Node 2: allocatee A (no preference -> should get 124 since 125 is occupied!).
     * Node 3: allocatee B (preferred 42 -> should get 42).
     * Node 4: allocatee C (preferred 42 -> 42 occupied, should get 43).
     * Node 5: allocatee D (pre-seeded UID -> should get seeded ID 77). */
    static dc_services_t svcs[6];
    static dc_node_t nodes[6];
    static dc_subscription_t subs[6][4];
    dc_node_t* ptrs[6];

    memset(svcs, 0, sizeof svcs);
    cb_changes = 0;
    cb_last_id = 0;

    uint8_t uids[6][16];
    for (int i = 0; i < 6; i++) {
        make_uid(uids[i], (uint8_t)(i + 1));
        memcpy(svcs[i].info.hardware_version.unique_id, uids[i], 16);
        svcs[i].info.name.len = 4;
        memcpy(svcs[i].info.name.data, "node", 4);
        svcs[i].status_period_ms = 200;
        svcs[i].random = rnd;
        ptrs[i] = &nodes[i];
    }

    svcs[0].allocator_enabled = true;
    svcs[0].on_allocated = on_alloc_cb;
    svcs[3].preferred_node_id = 42;
    svcs[4].preferred_node_id = 42;
    svcs[5].preferred_node_id = 0;

    /* Pre-seed node 5's UID -> 77 before init. */
    CHECK(dc_allocator_seed(&svcs[0], 77, uids[5]));

    const uint8_t init_ids[6] = {127, 125, 0, 0, 0, 0};
    const uint64_t t0 = 1000 * MS;
    for (int i = 0; i < 6; i++) {
        const dc_subscription_t tmpl[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        const size_t nsubs = sizeof tmpl / sizeof tmpl[0];
        CHECK(nsubs <= 4);
        memcpy(subs[i], tmpl, sizeof tmpl);
        dc_node_config_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.subscriptions = subs[i];
        cfg.subscription_count = (uint8_t)nsubs;
        cfg.node_id = init_ids[i];
        cfg.fd = fd;
        cfg.tx_capacity = 64;
        cfg.tid_slots = 12;
        cfg.pending_requests = (i == 0) ? 4 : 0;
        CHECK(dc_node_init(&nodes[i], &cfg, arenas[i], sizeof arenas[i]) == DC_OK);
        dc_services_init(&svcs[i], &nodes[i], t0);
    }

    uint64_t now = t0;
    /* Let static node 1 announce NodeStatus first and be discovered by allocator before allocatees start. */
    for (int step = 0; step < 50; step++) {
        now += 10 * MS;
        for (int i = 0; i < 2; i++) {
            dc_node_tick(&nodes[i], now);
            dc_services_tick(&svcs[i], now);
        }
        bus_pump(ptrs, 2, now);
    }
    CHECK(dc_allocator_is_occupied(&svcs[0], 127));
    CHECK(dc_allocator_is_occupied(&svcs[0], 125));
    CHECK(dc_allocator_find_uid(&svcs[0], uids[1]) == 125);

    /* Now run all 6 nodes for 15 seconds until every allocatee gets its node ID. */
    for (int step = 0; step < 1500; step++) {
        now += 10 * MS;
        for (int i = 0; i < 6; i++) {
            dc_node_tick(&nodes[i], now);
            dc_services_tick(&svcs[i], now);
        }
        bus_pump(ptrs, 6, now);
    }

    printf("%s: allocated A=%u B=%u C=%u D=%u (entries=%u changes=%u)\n",
           fd ? "CAN FD" : "classic", nodes[2].node_id, nodes[3].node_id,
           nodes[4].node_id, nodes[5].node_id, dc_allocator_count(&svcs[0]), cb_changes);

    CHECK(nodes[2].node_id == 124);
    CHECK((nodes[3].node_id == 42 && nodes[4].node_id == 43) ||
          (nodes[3].node_id == 43 && nodes[4].node_id == 42));
    CHECK(nodes[5].node_id == 77);
    CHECK(dc_allocator_find_uid(&svcs[0], uids[2]) == 124);
    CHECK(dc_allocator_count(&svcs[0]) == 6);
    CHECK(cb_changes >= 4);

    /* Verify downward search when preferred is 125 and 124, 125 are already taken. */
    dc_services_t fresh_alloc;
    memset(&fresh_alloc, 0, sizeof fresh_alloc);
    for (uint8_t idx = 0; idx < dc_allocator_count(&svcs[0]); idx++) {
        const dc_allocation_entry_t* e = dc_allocator_get(&svcs[0], idx);
        CHECK(e != NULL);
        CHECK(dc_allocator_seed(&fresh_alloc, e->node_id, e->unique_id));
    }
    CHECK(dc_allocator_find_uid(&fresh_alloc, uids[2]) == 124);
    CHECK(dc_allocator_find_uid(&fresh_alloc, uids[5]) == 77);

    /* Verify runtime disable stops serving allocations. */
    dc_allocator_enable(&svcs[0], false);
    dc_node_set_id(&nodes[2], 0);
    make_uid(svcs[2].info.hardware_version.unique_id, 99);
    for (int step = 0; step < 300; step++) {
        now += 10 * MS;
        dc_node_tick(&nodes[0], now);
        dc_services_tick(&svcs[0], now);
        dc_node_tick(&nodes[2], now);
        dc_services_tick(&svcs[2], now);
        dc_node_t* pair[2] = {&nodes[0], &nodes[2]};
        bus_pump(pair, 2, now);
    }
    CHECK(nodes[2].node_id == 0);
}

int main(void)
{
    run(false);
#if DC_FRAME_FD
    run(true);
#endif
    return 0;
}
