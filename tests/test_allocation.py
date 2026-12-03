"""Dynamic node ID allocation: the C client and server (c/core/dc_services.c) and the Python
server (dronecan.app.dynamic_node_id)."""

import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import CC, VirtualBusMixin, WARN, generate, run_c  # noqa: E402


ALLOCATOR_TYPES = {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                   'uavcan.protocol.dynamic_node_id.Allocation': 'both'}


ALLOCATOR_BUS_RUN = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define N 3
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static void uid(uint8_t out[16], uint8_t tag) { for (uint8_t i = 0; i < 16; i++) out[i] = (uint8_t)(tag * 17U + i + 1U); }
static int tag(const uint8_t u[16]) {
    for (uint8_t t = 0; t < 8; t++) { uint8_t v[16]; uid(v, t); if (memcmp(u, v, 16) == 0) return t; }
    return -1;      /* all zero: no unique ID */
}
static void changed(uint8_t node_id, const uint8_t u[16], void* user) { (void)user; printf("cb %u %d\n", node_id, tag(u)); }
static _Alignas(8) uint8_t arenas[N][1 << 15];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];

/* Node 0: allocator (127).  Node 1: a static node on static_id with unique ID 1.
 * Node 2: an allocatee with unique ID 2.  seeds: (node ID, unique ID tag) pairs. */
static void run(uint8_t static_id, const int (*seeds)[2], int nseeds)
{
    memset(svcs, 0, sizeof svcs);
    const uint8_t ids[N] = {127, static_id, 0};
    for (int i = 0; i < N; i++) {
        uid(svcs[i].info.hardware_version.unique_id, (uint8_t)(i == 0 ? 7 : i));
        svcs[i].status_period_ms = 200;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    svcs[0].on_allocated = changed;
    for (int k = 0; k < nseeds; k++) {
        uint8_t u[16]; uid(u, (uint8_t)seeds[k][1]);
        if (!dc_allocator_seed(&svcs[0], (uint8_t)seeds[k][0], u)) printf("seed refused\n");
    }
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = ids[i]; c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) printf("init failed\n");
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 1500 && nodes[2].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    uint8_t u1[16], u2[16]; uid(u1, 1); uid(u2, 2);
    printf("allocated %u uid1 %u uid2 %u\n", nodes[2].node_id, dc_allocator_find_uid(&svcs[0], u1),
           dc_allocator_find_uid(&svcs[0], u2));
}
"""


ALLOCATOR_BUS = ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    /* The table (from storage) binds unique ID 2 to 42, but another node now holds 42. */
    static const int stale[][2] = {{42, 2}};
    run(42, stale, 1);
    printf("--\n");
    /* The table binds unique ID 1 to 42 and 3 to 50; node 1 is found on 50. */
    static const int moved[][2] = {{42, 1}, {50, 3}};
    run(50, moved, 2);
    printf("occupied 42 %d 50 %d\n", dc_allocator_is_occupied(&svcs[0], 42), dc_allocator_is_occupied(&svcs[0], 50));
    return 0;
}
"""


ALLOCATOR_MANY = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define STATICS 8
#define N (STATICS + 2)
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[N][1 << 16];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];
int main(void)
{
    /* Node 0: allocator (127).  Nodes 1..STATICS: static on 10, 11, ...  Last: an allocatee. */
    for (int i = 0; i < N; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = i == 0 ? 127 : i == N - 1 ? 0 : (uint8_t)(9 + i);
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS, last = 0;
    int found = 0;
    for (int step = 0; step < 3000; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
        int k = 0;
        for (int i = 1; i < N - 1; i++) {
            k += dc_allocator_find_uid(&svcs[0], svcs[i].info.hardware_version.unique_id) == 9 + i;
        }
        if (k > found) { found = k; last = now - 1000 * MS; }
    }
    printf("identified %d last %u ms allocated %u\n", found, (unsigned)(last / MS), nodes[N - 1].node_id);
    return 0;
}
"""


class CClient(unittest.TestCase):
    """The C allocation client."""

    def test_allocation_client_refuses_tool_node_ids(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 14];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
int main(void) {
    static dc_services_t s;
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(i + 1);
    s.random = rnd;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1000000);
    const uint8_t ids[3] = {126, 127, 77};
    for (int k = 0; k < 3; k++) {
        struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
        m.node_id = ids[k];
        m.unique_id.len = 16;
        memcpy(m.unique_id.data, s.info.hardware_version.unique_id, 16);
        uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
        const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, true);
        if (len < 0) return 3;
        dc_transfer_t t; memset(&t, 0, sizeof t);
        t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 10;
        t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = 2000000U + (uint64_t)k;
        dc_services_on_allocation(&n, &t, &s);
        printf("%u\n", n.node_id);
    }
    return 0;
}
""")
        # 126 and 127 are for maintenance tools: the node keeps asking, and takes 77.
        self.assertEqual(out.split(), ['0', '0', '77'])


class CServer(unittest.TestCase):
    """The C allocation server."""

    def test_allocator_keeps_no_shared_writable_state(self):
        # Separate allocator instances may run on separate threads: nothing they write is static.
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        obj = os.path.join(tmp, 'dronecan.o')
        subprocess.check_call([CC] + WARN + ['-O1', '-c', os.path.join(tmp, 'dronecan.c'), '-o', obj])
        syms = subprocess.run(['nm', obj], capture_output=True, text=True, check=True).stdout.splitlines()
        local_state = [line for line in syms if line.split()[-2:-1] in (['b'], ['d'])]
        self.assertEqual(local_state, [])

    def test_seeded_binding_is_checked_when_its_id_announces(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS).split('--\n')[0].splitlines()
        # GetNodeInfo shows unique ID 1 on 42: it takes the ID, and unique ID 2 is given another.
        self.assertIn('cb 42 1', out)
        self.assertEqual(out[-1], 'allocated 125 uid1 42 uid2 125')

    def test_moving_a_unique_id_reconciles_the_table(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS).split('--\n')[1].splitlines()
        # Unique ID 1 moves from 42 to 50: unique ID 3 loses 50, and 42 is reported unbound (it
        # stays occupied until the table is cleared).
        self.assertIn('cb 50 1', out)
        self.assertIn('cb 42 -1', out)
        self.assertEqual(out[-2:], ['allocated 125 uid1 50 uid2 125', 'occupied 42 1 50 1'])

    def test_seeding_a_unique_id_elsewhere_moves_it(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    static dc_services_t s;
    uint8_t a[16], b[16];
    memset(a, 0xA1, 16); memset(b, 0xB2, 16);
    dc_allocator_seed(&s, 42, a);
    dc_allocator_seed(&s, 50, b);
    dc_allocator_seed(&s, 50, a);
    printf("%u %u %u %d %d\n", dc_allocator_count(&s), dc_allocator_find_uid(&s, a), dc_allocator_find_uid(&s, b),
           dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    return 0;
}
""")
        # One binding (a on 50); b's is replaced. 42 stays occupied until the table is cleared.
        self.assertEqual(out.split(), ['1', '50', '0', '1', '1'])

    def test_allocator_grants_nothing_a_full_table_cannot_record(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        # Two entries: the allocator's own, and the static node found on 50 (replacing the seed).
        out = run_c(tmp, ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    static const int seeds[][2] = {{50, 3}};
    run(50, seeds, 1);
    printf("occupied 125 %d entries %u\n", dc_allocator_is_occupied(&svcs[0], 125), dc_allocator_count(&svcs[0]));
    return 0;
}
""", extra=['-DDC_ALLOCATOR_MAX_ENTRIES=2U']).splitlines()
        self.assertEqual(out[-2:], ['allocated 0 uid1 50 uid2 0', 'occupied 125 0 entries 2'])

    def test_vacated_id_stays_occupied_until_cleared(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    static dc_services_t s;
    uint8_t a[16];
    memset(a, 0xA1, 16);
    dc_allocator_seed(&s, 42, a);
    dc_allocator_seed(&s, 50, a);
    printf("%d %d\n", dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    dc_allocator_clear(&s);
    printf("%d %d\n", dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    return 0;
}
""")
        self.assertEqual(out.split(), ['1', '1', '0', '0'])

    def test_allocator_sees_every_node_on_the_bus(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define N 6
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[N][1 << 16];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];
int main(void)
{
    /* Node 0: allocator (127).  Nodes 1..4: static on 10..13.  Node 5: allocatee preferring 12. */
    for (int i = 0; i < N; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    svcs[N - 1].preferred_node_id = 12;
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = i == 0 ? 127 : i == N - 1 ? 0 : (uint8_t)(9 + i);
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 3000 && nodes[N - 1].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    printf("allocated %u occupied", nodes[N - 1].node_id);
    for (uint8_t id = 10; id <= 13; id++) printf(" %d", dc_allocator_is_occupied(&svcs[0], id));
    printf("\n");
    return 0;
}
""")
        # Four nodes publish NodeStatus: all four IDs are occupied, so 12 goes to no one else.
        self.assertEqual(out.strip(), 'allocated 14 occupied 1 1 1 1')

    def test_undecodable_discovery_reply_releases_discovery(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[3][1 << 16];
static dc_services_t svcs[2];       /* the allocator and the allocatee */
static dc_node_t nodes[3];          /* 0: allocator, 1: allocatee, 2: a node whose replies do not decode */
static unsigned replies;
static void garbled(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)u;
    uint8_t p[122];                 /* the name, last, would be 81 bytes: one past its maximum */
    memset(p, 'x', sizeof p);
    p[40] = 0;                      /* no certificate of authenticity */
    if (dc_respond(n, t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, p, sizeof p, t->timestamp_us) > 0) replies++;
}
int main(void)
{
    static const dc_subscription_t sub42[] = {
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 1, garbled, NULL}};
    static dc_subscription_t subs[2][4];
    for (int i = 0; i < 2; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    for (int i = 0; i < 3; i++) {
        dc_node_config_t c; memset(&c, 0, sizeof c);
        if (i < 2) {
            const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
            memcpy(subs[i], t, sizeof t);
            c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        } else {
            c.subscriptions = sub42; c.subscription_count = 1;
        }
        c.node_id = i == 0 ? 127 : i == 1 ? 0 : 42;
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        if (i < 2) dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 3000 && nodes[1].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < 3; i++) dc_node_tick(&nodes[i], now);
        for (int i = 0; i < 2; i++) dc_services_tick(&svcs[i], now);
        if (step % 50 == 0) {
            uint8_t st[7] = {0};
            (void)dc_publish(&nodes[2], UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 16, st, 7, now);
        }
        for (int i = 0; i < 3; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < 3; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    printf("allocated %u replies %u occupied %d\n", nodes[1].node_id, replies, dc_allocator_is_occupied(&svcs[0], 42));
    return 0;
}
""").split()
        # Three tries (the first and two retries) get replies that do not decode; then the
        # allocator gives up on 42 (still occupied) and serves the allocatee.
        self.assertEqual(out, ['allocated', '125', 'replies', '3', 'occupied', '1'])

    def _many(self, extra=()):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_MANY, extra=list(extra)).split()
        return int(out[1]), int(out[3]), int(out[6])

    def test_allocator_identifies_nodes_at_bus_speed(self):
        # Eight static nodes, one GetNodeInfo response session: each was ~2 s (on its last retry).
        identified, last_ms, allocated = self._many()
        self.assertEqual((identified, allocated), (8, 125))
        self.assertLess(last_ms, 500)

    def test_short_request_timeout_still_identifies_every_node(self):
        # With 500 ms, three tries ended inside the 2 s a previous replier kept the session.
        identified, last_ms, allocated = self._many(['-DDC_REQUEST_TIMEOUT_US=500000U'])
        self.assertEqual((identified, allocated), (8, 125))
        self.assertLess(last_ms, 500)

    def test_allocator_checks_an_id_again_after_its_node_restarts(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
static void info(uint8_t src, uint8_t tag, uint64_t now) {
    static struct uavcan_protocol_GetNodeInfoResponse r; memset(&r, 0, sizeof r);
    uid(r.hardware_version.unique_id, tag);
    static uint8_t buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&r, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_RESPONSE; t.source = src;
    t.destination = 127; t.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID; t.timestamp_us = now;
    dc_services_on_get_node_info_response(&n, &t, &s);
}
/* An anonymous allocation request for unique ID `tag`: 1 if the allocator answered. */
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    uid(m.unique_id.data, tag);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0; t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames > 0;
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0);
    status(42, 100, now);
    info(42, 1, now);                                 /* unique ID 1 holds 42 */
    status(42, 101, now += S);
    printf("steady %d\n", request(1, now));           /* 1 asks again: 42 is granted */
    status(42, 3, now += S);                          /* 42 restarted: perhaps another device */
    printf("restarted %d\n", request(1, now));        /* not granted until 42 is asked again */
    info(42, 2, now);                                 /* it was: unique ID 2 */
    status(42, 4, now += S);
    const int granted = request(1, now);
    uint8_t one[16]; uid(one, 1);
    printf("granted %d %u\n", granted, dc_allocator_find_uid(&s, one));     /* a free ID, not 42 */
    status(42, 10, now += 6 * S);                     /* back after more than OFFLINE_TIMEOUT_MS */
    printf("returned %d\n", request(2, now));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['steady 1', 'restarted 0', 'granted 1 125', 'returned 0'])

    def test_allocator_without_request_slots_drops_unverified_bindings(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void changed(uint8_t node_id, const uint8_t u[16], void* user) {
    (void)user; printf("cb %u %u\n", node_id, u[0]);
}
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    s.on_allocated = changed;
    uint8_t one[16]; uid(one, 1);
    if (!dc_allocator_seed(&s, 42, one)) return 3;      /* from storage: unique ID 1 holds 42 */
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 0;   /* cannot ask */
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    status(42, 100, 2 * S);                  /* some node on 42: perhaps not unique ID 1 */
    dc_services_tick(&s, 2 * S + 1000);
    printf("bound %u occupied %d\n", dc_allocator_find_uid(&s, one), dc_allocator_is_occupied(&s, 42));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['cb 42 0', 'bound 0 occupied 1'])

    def test_c_allocator_never_grants_a_restored_maintenance_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    static const int seeds[][2] = {{126, 2}};     /* from storage: unique ID 2 holds 126 */
    run(50, seeds, 1);
    printf("occupied 126 %d\n", dc_allocator_is_occupied(&svcs[0], 126));
    return 0;
}
""").splitlines()
        words = out[-2].split()
        self.assertEqual(words[:2] + words[3:5], ['allocated', words[1], '50', 'uid2'], out)
        self.assertTrue(1 <= int(words[1]) <= 125, out)
        self.assertEqual(words[5], words[1], out)          # the binding moved to the granted ID
        self.assertEqual(out[-1], 'occupied 126 1')

    def test_allocator_ignores_a_late_answer_to_an_earlier_discovery(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15], arena2[1 << 14];
static dc_services_t s;
static dc_node_t n, m;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static int last_tid = -1;
static void drain(uint64_t now) {                  /* the allocator's frames: note a request's TID */
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&n, 0, now)) != NULL) {
        if (f->id & 0x80U) last_tid = f->data[f->len - 1U] & 0x1F;
        dc_tx_pop(&n, 0);
    }
}
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus st; memset(&st, 0, sizeof st);
    st.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&st, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
/* Node 42 answers the request with transfer ID tid, giving unique ID `tag`. */
static void answer(uint8_t tid, uint8_t tag, uint64_t now) {
    static struct uavcan_protocol_GetNodeInfoResponse r; memset(&r, 0, sizeof r);
    uid(r.hardware_version.unique_id, tag);
    static uint8_t buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&r, buf, false);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.source = 127; req.destination = 42; req.transfer_id = tid;
    req.priority = 30; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    if (dc_respond(&m, &req, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, buf, (uint16_t)len, now) < 0) printf("respond failed\n");
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&m, 0, now)) != NULL) {
        dc_frame_t g = *f; g.iface = 0;
        (void)dc_rx_frame(&n, &g, now);
        dc_tx_pop(&m, 0);
    }
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_node_config_t c2; memset(&c2, 0, sizeof c2);
    c2.node_id = 42; c2.tx_capacity = 64; c2.tid_slots = 4;
    if (dc_node_init(&m, &c2, arena2, sizeof arena2) != DC_OK) return 3;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    drain(now);
    status(42, 100, now);
    dc_services_tick(&s, now += S / 10);
    drain(now);
    const int first = last_tid;                      /* the first discovery request */
    now += 2 * S;                                     /* no answer in time */
    dc_node_tick(&n, now);
    dc_services_tick(&s, now);
    drain(now);
    const int second = last_tid;                     /* the retry */
    answer((uint8_t)first, 1, now += S / 10);         /* late: from whoever held 42 before */
    uint8_t one[16], two[16]; uid(one, 1); uid(two, 2);
    printf("late %d %u %u\n", second != first, dc_allocator_find_uid(&s, one), s.alloc_discover_node);
    answer((uint8_t)second, 2, now += S / 10);        /* the answer to the retry */
    printf("current %u %u\n", dc_allocator_find_uid(&s, two), s.alloc_discover_node);
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['late 1 0 42', 'current 42 0'])


class PythonServer(VirtualBusMixin, unittest.TestCase):
    """The Python allocation server."""

    def test_allocator_range_ends(self):
        import ctypes
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock, CNodeLibrary
        from test_python import sim_node_library
        # (range, preferred ID, expected): both ends usable; a preference outside the range is not
        for low, high, preferred, expected in ((5, 5, 0, 5), (1, 1, 0, 1), (100, 125, 1, 100), (100, 125, 0, 125)):
            tmp = tempfile.mkdtemp()
            lib = sim_node_library(tmp)
            clock = VirtualClock()
            bus = VirtualBus(clock)
            server = Node(bus.attach(), node_id=127, clock=clock)
            monitor = dronecan.app.node_monitor.NodeMonitor(server)
            dronecan.app.dynamic_node_id.CentralizedServer(server, monitor, dynamic_node_id_range=(low, high))
            c = CNodeLibrary(bus, lib)
            c.lib.sim_set_preferred.argtypes = [ctypes.c_uint8]
            c.lib.sim_set_preferred(preferred)
            bus.run(6.0, nodes=[server])
            c.lib.sim_node_id.restype = ctypes.c_uint8
            self.assertEqual(c.lib.sim_node_id(), expected, (low, high, preferred))

    def test_allocation_server_single_stage_fd(self):
        dc = self.dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        server = Node(bus.attach(), node_id=127, clock=clock)
        monitor = dc.app.node_monitor.NodeMonitor(server)
        dc.app.dynamic_node_id.CentralizedServer(server, monitor)
        anon = Node(bus.attach(), node_id=None, clock=clock)
        uid = list(range(1, 17))
        got = []
        anon.add_handler(dc.uavcan.protocol.dynamic_node_id.Allocation, lambda e: got.append(
            (e.message.node_id, list(e.message.unique_id))))
        anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True, unique_id=uid),
                       canfd=True)
        bus.run(0.2, nodes=[server, anon])
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0][1], uid)
        self.assertNotEqual(got[0][0], 0)

    def test_allocator_replaces_stale_mapping(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace

        def info(uid):
            return ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: uid))) if uid is not None else None

        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0, node_info=info(bytes([9] * 16)),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        def offline(node_id):
            raise KeyError(node_id)

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=offline)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        ev = dc.app.node_monitor.NodeMonitor.UpdateEvent

        def event(node_id, uid, kind=ev.EVENT_ID_INFO_UPDATE):
            return ns(EVENT_ID_NEW=ev.EVENT_ID_NEW, EVENT_ID_INFO_UPDATE=ev.EVENT_ID_INFO_UPDATE,
                      event_id=kind, entry=ns(node_id=node_id, info=info(uid)))

        def allocate(uid):
            sent = []
            srv._query = uid
            srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            return sent[0].node_id

        a, b, c = bytes(range(1, 17)), bytes(range(101, 117)), bytes(range(201, 217))
        srv._allocation_table.set(a, 42)
        srv._allocation_table.set(c, 43)
        srv._handle_monitor_event(event(42, b))                       # node b found on a's old ID
        srv._handle_monitor_event(event(43, None, ev.EVENT_ID_NEW))    # 43 back, not identified yet
        try:
            self.assertNotIn(allocate(a), (42, 43))
            self.assertEqual(allocate(c), 43)                         # may be c itself: kept
        finally:
            srv.close()

    def test_allocator_range_must_be_valid(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True)
        for bad in ((100, 200), (10, 5), (0, 5), (1, 126)):
            with self.assertRaises(ValueError, msg=bad):
                dc.app.dynamic_node_id.CentralizedServer(node, monitor, dynamic_node_id_range=bad)
        dc.app.dynamic_node_id.CentralizedServer(node, monitor, dynamic_node_id_range=(1, 125)).close()

    def test_allocator_binds_a_moved_unique_id_once(self):
        import dronecan as dc
        table = dc.app.dynamic_node_id.CentralizedServer.AllocationTable(':memory:')
        try:
            uids = [bytes([k] * 16) for k in (1, 2, 3)]
            for k, uid in enumerate(uids):           # moved within the second: the rows' ts are equal
                table.set(uid, 40 + 2 * k)
                table.set(uid, 41 + 2 * k)
            self.assertEqual([table.get_node_id(u) for u in uids], [41, 43, 45])
            for old in (40, 42, 44):                  # the ID left behind stays occupied, bound to nobody
                self.assertTrue(table.is_known_node_id(old))
                self.assertIsNone(table.get_unique_id(old))
            self.assertEqual(sorted(n for u, n in table.get_entries() if u is not None), [41, 43, 45])
        finally:
            table.close()

    def test_python_allocator_never_grants_a_restored_maintenance_id(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))

        def get(node_id):
            raise KeyError(node_id)                     # offline

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=get)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            a = bytes(range(1, 17))
            srv._allocation_table.set(a, 126)           # a stored table binds it to 126
            sent = []
            srv._query = a
            with self.assertLogs('dronecan.app.dynamic_node_id', 'WARNING'):
                srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
            self.assertEqual(srv._allocation_table.get_node_id(a), 125)
            self.assertTrue(srv._allocation_table.is_known_node_id(126))         # still occupied
            self.assertIsNone(srv._allocation_table.get_unique_id(126))
        finally:
            srv.close()


class BothServers(unittest.TestCase):
    """The same case through the C server and the Python server."""

    def test_allocators_grant_nothing_to_an_all_zero_unique_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    for (int i = 0; i < 16; i++) m.unique_id.data[i] = tag == 0U ? 0U : (uint8_t)(tag + i);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    if (len < 0) return -1;
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0;
    t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames;
}
int main(void) {
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(200 + i);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1000000);
    uint64_t now = 2000000;
    while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0);
    for (int k = 0; k < 3; k++) printf("zero %d\n", request(0, now += 1000));
    printf("set %d\n", request(1, now += 1000) > 0);
    printf("occupied 125 %d 124 %d\n", dc_allocator_is_occupied(&s, 125), dc_allocator_is_occupied(&s, 124));
    return 0;
}
""")
        # Three restarts of an unprogrammed node take no IDs; a real unique ID gets the highest.
        self.assertEqual(out.splitlines(), ['zero 0', 'zero 0', 'zero 0', 'set 1', 'occupied 125 1 124 0'])

        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            sent = []
            for uid in (bytes(16), bytes(16), bytes(range(1, 17))):
                srv._query = uid
                srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
        finally:
            srv.close()

    def test_allocators_drop_a_binding_whose_holder_never_identifies(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void changed(uint8_t node_id, const uint8_t u[16], void* user) {
    (void)user; printf("cb %u %u\n", node_id, u[0]);
}
static void drain(uint64_t now) { while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0); }
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
static void no_answer(uint8_t src, uint64_t now) {
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.transfer = DC_TRANSFER_RESPONSE; t.source = src; t.destination = 127; t.timed_out = true;
    t.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID; t.timestamp_us = now;
    dc_services_on_get_node_info_response(&n, &t, &s);
}
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    uid(m.unique_id.data, tag);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0; t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames > 0;
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    s.on_allocated = changed;
    uint8_t one[16]; uid(one, 1);
    if (!dc_allocator_seed(&s, 42, one)) return 3;      /* from storage: unique ID 1 holds 42 */
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    drain(now);
    status(42, 100, now);                    /* a node on 42 that never answers GetNodeInfo */
    for (int k = 0; k < 3; k++) {
        dc_services_tick(&s, now += S / 10);
        drain(now);
        no_answer(42, now += S);
    }
    printf("bound %u occupied %d\n", dc_allocator_find_uid(&s, one), dc_allocator_is_occupied(&s, 42));
    const int granted = request(1, now);
    printf("granted %d %u\n", granted, dc_allocator_find_uid(&s, one));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['cb 42 0', 'bound 0 occupied 1', 'cb 125 1', 'granted 1 125'])

        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        online = {42: ns(node_id=42, info=None)}          # identity unknown, retries exhausted

        def get(node_id):
            return online[node_id]

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=get)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            a = bytes(range(1, 17))
            srv._allocation_table.set(a, 42)
            sent = []
            srv._query = a
            srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
            self.assertTrue(srv._allocation_table.is_known_node_id(42))          # still occupied
            self.assertIsNone(srv._allocation_table.get_unique_id(42))           # by nobody known
        finally:
            srv.close()


if __name__ == '__main__':
    unittest.main()
