"""The full-profile transport (dc_node): the Phase 0 transport vectors and virtual-bus scenarios.

Every transport vector must pass, including rx.interleaved (two sessions per subscription).
The scenarios (tests/node_scenarios.c) run under AddressSanitizer and UndefinedBehaviorSanitizer.
Then sessions and pending requests, build options and limits, and the node services.
"""

import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, os.path.join(ROOT, 'conformance', 'lib'))
sys.path.insert(0, HERE)

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402
from sfwa_dronecan.dsdl import crc16_ccitt_false  # noqa: E402
from test_roundtrip import STANDARD_DIRS  # noqa: E402
from test_transport import TRANSFER, VECTORS, carr  # noqa: E402
import report  # noqa: E402
from support import WARN, generate, run_c  # noqa: E402

CC = os.environ.get('CC', 'cc')
SAN = ['-g', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']

PRELUDE = r'''
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static unsigned g_count;
static _Alignas(8) uint8_t arena[1 << 16];
static void on_rx(dc_node_t* n, const dc_transfer_t* x, void* user) {
    (void)n; (void)user;
    printf("%s{\"kind\":\"%s\",\"dtid\":%u,\"src\":%u,\"tid\":%u,\"payload\":\"", g_count++ ? "," : "",
           x->transfer == DC_TRANSFER_MESSAGE ? "message" : x->transfer == DC_TRANSFER_REQUEST ? "request" : "response",
           x->data_type_id, x->source, x->transfer_id);
    for (unsigned i = 0; i < x->length; i++) printf("%02X", x->payload[i]);
    printf("\"}");
}
static void rx(dc_node_t* n, uint32_t id, const uint8_t* d, uint8_t len, bool fd, uint64_t now) {
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = id; f.len = len; f.flags = fd ? DC_FRAME_FLAG_FD : 0;
    memcpy(f.data, d, len);
    (void)dc_rx_frame(n, &f, now);
}
static void tx_dump(dc_node_t* n) {
    const dc_frame_t* f;
    while ((f = dc_tx_peek(n, DC_IFACE_ALL, 0)) != NULL) {
        printf("%s{\"id\":\"%08X\",\"data\":\"", g_count++ ? "," : "", (unsigned)f->id);
        for (unsigned i = 0; i < f->len; i++) printf("%02X", f->data[i]);
        printf("\",\"fd\":%s}", (f->flags & DC_FRAME_FLAG_FD) ? "true" : "false");
        dc_tx_pop(n, DC_IFACE_ALL);
    }
}
'''


def vector_harness(cases):
    out = [PRELUDE, 'int main(void) {', '    static dc_node_t n;']
    for c in cases:
        out.append('    /* %s */ {' % c['id'])
        out.append('    g_count = 0;')
        if c['kind'] == 'tx':
            x = c['transfer']
            arr, n = carr(x['payload'])
            seed = crc16_ccitt_false(int(x['signature'], 16).to_bytes(8, 'little'))
            out.append('    static const uint8_t p[] = %s;' % arr)
            out.append('    dc_node_config_t cfg; memset(&cfg, 0, sizeof cfg); cfg.node_id = %d; cfg.tx_capacity = 64;'
                       % x['src'])
            out.append('    if (dc_node_init(&n, &cfg, arena, sizeof arena) != DC_OK) return 1;')
            out.append('    dc_tx_t t; memset(&t, 0, sizeof t);')
            out.append('    t.transfer = %s; t.data_type_id = %d; t.crc_seed = 0x%04XU; t.destination = %d; t.priority = %d;'
                       ' t.transfer_id = %d; t.fd = %s; t.payload = p; t.length = %d;'
                       % (TRANSFER[x['kind']], x['dtid'], seed, x['dst'] or 0, x['prio'], x['tid'],
                          'true' if x['fd'] else 'false', n))
            out.append('    printf("{\\"id\\":\\"%s\\",\\"status\\":\\"ok\\",\\"frames\\":[");' % c['id'])
            out.append('    if (dc_send(&n, &t, 1000000) < 0) printf("{}");')
            out.append('    tx_dump(&n);')
        else:
            subs = []
            for a in c['accept']:
                seed = crc16_ccitt_false(int(a['signature'], 16).to_bytes(8, 'little'))
                subs.append('{%s, %d, 0x%04XU, 600, 4, on_rx, NULL}' % (TRANSFER[a['kind']], a['dtid'], seed))
            out.append('    static const dc_subscription_t subs[] = {%s};' % ', '.join(subs))
            out.append('    dc_node_config_t cfg; memset(&cfg, 0, sizeof cfg); cfg.node_id = %d; cfg.tx_capacity = 4;'
                       ' cfg.subscriptions = subs; cfg.subscription_count = %d;' % (c['node_id'], len(subs)))
            out.append('    if (dc_node_init(&n, &cfg, arena, sizeof arena) != DC_OK) return 1;')
            out.append('    printf("{\\"id\\":\\"%s\\",\\"status\\":\\"ok\\",\\"delivered\\":[");' % c['id'])
            for f in c['frames']:
                arr, n = carr(f['data'])
                out.append('    { static const uint8_t d[] = %s; rx(&n, 0x%sU, d, %d, %s, %dULL); }' % (
                    arr, f['id'], n, 'true' if f['fd'] else 'false', f['t_us'] + 1000000))
        out.append('    printf("]}\\n");')
        out.append('    }')
    out += ['    return 0;', '}']
    return '\n'.join(out) + '\n'


def build(tmp, frame='both', services=()):
    ns = dsdl.load(STANDARD_DIRS)
    types = {'uavcan.protocol.NodeStatus': config.parse_spec('both')}
    if services:      # the test's allocator side decodes what the services encode
        types['uavcan.protocol.GetNodeInfo'] = config.parse_spec('both')
        types['uavcan.protocol.dynamic_node_id.Allocation'] = config.parse_spec('both')
    cfg = config.Config('full', frame, False, types, services=services)
    header, source = cgen.generate(ns, config.Plan(ns, cfg))
    cgen.write(tmp, header, source)


class Transport(unittest.TestCase):
    def test_vectors(self):
        with open(VECTORS) as f:
            cases = json.load(f)['cases']
        tmp = tempfile.mkdtemp()
        build(tmp)
        with open(os.path.join(tmp, 'h.c'), 'w') as f:
            f.write(vector_harness(cases))
        exe = os.path.join(tmp, 'h')
        subprocess.check_call([CC, '-std=c11', '-Wall', '-Wextra', '-Werror'] + SAN +
                              ['-I' + tmp, os.path.join(tmp, 'h.c'), os.path.join(tmp, 'dronecan.c'), '-o', exe])
        out = subprocess.run([exe], capture_output=True, text=True, check=True).stdout
        results = {}
        for line in out.splitlines():
            r = json.loads(line)
            results[r['id']] = r
        failures = []
        for c in cases:
            outcome = report.outcome_tx(c, results.get(c['id'])) if c['kind'] == 'tx' else \
                report.outcome_rx(c, results.get(c['id']))
            if outcome[0] != 'pass':
                failures.append((c['id'], outcome[1]))
        print('\n%d transport cases; failures: %s' % (len(cases), failures), file=sys.stderr)
        self.assertEqual(failures, [])

    def test_scenarios(self):
        for frame in ('both', 'classic'):
            tmp = tempfile.mkdtemp()
            build(tmp, frame)
            exe = os.path.join(tmp, 'scenarios')
            subprocess.check_call([CC, '-std=c11', '-Wall', '-Wextra', '-Werror'] + SAN +
                                  ['-DDC_FEATURE_DYNAMIC=1', '-I' + tmp, os.path.join(HERE, 'node_scenarios.c'),
                                   os.path.join(tmp, 'dronecan.c'),
                                   '-o', exe])
            r = subprocess.run([exe], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr[-3000:])


    def test_services(self):
        for frame in ('both', 'classic'):
            tmp = tempfile.mkdtemp()
            build(tmp, frame, ('node', 'allocation'))
            exe = os.path.join(tmp, 'services')
            subprocess.check_call([CC, '-std=c11', '-Wall', '-Wextra', '-Werror'] + SAN +
                                  ['-I' + tmp, os.path.join(HERE, 'services_scenarios.c'), os.path.join(tmp, 'dronecan.c'),
                                   '-o', exe])
            r = subprocess.run([exe], capture_output=True, text=True)
            print('\n' + r.stdout.strip(), file=sys.stderr)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr[-3000:])

    def test_allocator_service(self):
        for frame in ('both', 'classic'):
            tmp = tempfile.mkdtemp()
            build(tmp, frame, ('node', 'allocation', 'allocator'))
            exe = os.path.join(tmp, 'allocator')
            subprocess.check_call([CC, '-std=c11', '-Wall', '-Wextra', '-Werror'] + SAN +
                                  ['-I' + tmp, os.path.join(HERE, 'allocator_scenarios.c'), os.path.join(tmp, 'dronecan.c'),
                                   '-o', exe])
            r = subprocess.run([exe], capture_output=True, text=True)
            print('\n' + r.stdout.strip(), file=sys.stderr)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr[-3000:])


class Sessions(unittest.TestCase):
    """Transfer IDs, reception sessions and pending requests."""

    def test_busy_descriptor_not_evicted(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r'''
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[8192] __attribute__((aligned(8)));
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 1;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    const uint8_t p[7] = {0};
    int32_t a = dc_publish(&n, 341, 0x1111, 16, p, 7, 1000000);
    int32_t b = dc_publish(&n, 342, 0x2222, 16, p, 7, 1500000);     /* slot busy: refused */
    int32_t c2 = dc_publish(&n, 342, 0x2222, 16, p, 7, 3100000);    /* idle 2.1 s: reused */
    printf("%d %d %d\n", (int)a, (int)b, (int)c2);
    return 0;
}
''')
        self.assertEqual(out.split(), ['1', '-10', '1'])

    def test_c_request_refuses_pending_transfer_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[65536] __attribute__((aligned(8)));
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; }
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 64; c.tid_slots = 2; c.pending_requests = 40;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    int32_t r = 0;
    for (int i = 0; i < 32; i++) r = dc_request(&n, 20, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    int32_t wrapped = dc_request(&n, 20, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    int32_t other = dc_request(&n, 21, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    printf("%d %d %d\n", (int)r, (int)wrapped, (int)other);
    return 0;
}
""")
        self.assertEqual(out.split(), ['31', '-10', '0'])

    def test_c_older_frames_keep_sessions(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena_a[8192], arena_b[8192], arena_r[16384];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
static bool accept(dc_node_t* n, uint8_t tr, uint16_t dtid, uint8_t src, uint16_t* seed) {
    (void)n; (void)tr; (void)src;
    if (dtid != 20000) return false;
    *seed = 0x1234;
    return true;
}
static int take(dc_node_t* n, dc_frame_t* out) {
    int k = 0;
    const dc_frame_t* f;
    while (k < 4 && (f = dc_tx_peek(n, 0, 0)) != NULL) {
        out[k] = *f;
        out[k++].iface = 0;     /* received on interface 0 (iface holds a mask on transmit) */
        dc_tx_pop(n, 0);
    }
    return k;
}
static void sender(dc_node_t* n, uint8_t* arena, size_t size, uint8_t id) {
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = id; c.tx_capacity = 8; c.tid_slots = 2;
    dc_node_init(n, &c, arena, size);
}
int main(void) {
    static const uint8_t p[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    dc_node_t a, b, r;
    dc_frame_t fa[4], fb[4];
    sender(&a, arena_a, sizeof arena_a, 20);
    sender(&b, arena_b, sizeof arena_b, 21);
    dc_publish(&a, 20000, 0x1234, 16, p, sizeof p, 0);
    dc_publish(&b, 20000, 0x1234, 16, p, sizeof p, 0);
    const int na = take(&a, fa), nb = take(&b, fb);
    if (na != 2 || nb != 2) return 2;
    /* 1. One sender slot, taken by node 20 mid-transfer; a delayed start frame from node 21,
     * stamped earlier, must not evict it. */
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 20000, 0x1234, 16, 1, h, NULL}};
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 3;
    dc_rx_frame(&r, &fa[0], 10000000);
    const int late = dc_rx_frame(&r, &fb[0], 9000000);
    dc_rx_frame(&r, &fa[1], 10001000);
    printf("static %d %d\n", late, got);
    /* 2. The shared pool: a tick with an earlier time must not reap the active session. */
    got = 0;
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 4; c.accept = accept; c.accept_handler = h;
    c.dynamic_blocks = 32; c.dynamic_buffer_size = 64;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 4;
    dc_rx_frame(&r, &fa[0], 10000000);
    dc_node_tick(&r, 9000000);
    dc_rx_frame(&r, &fa[1], 10001000);
    printf("dynamic %d\n", got);
    /* 3. A transfer ID descriptor in use is not evicted by a call stamped earlier. */
    memset(&c, 0, sizeof c);
    c.node_id = 30; c.tx_capacity = 8; c.tid_slots = 1;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 5;
    const int32_t first = dc_publish(&r, 20000, 0x1234, 16, p, 2, 10000000);
    const int32_t other = dc_publish(&r, 20001, 0x1234, 16, p, 2, 9000000);
    printf("tid %d %d\n", (int)first, (int)other);
    return 0;
}
""", extra=['-DDC_FEATURE_DYNAMIC=1'])
        self.assertEqual(out.splitlines(), ['static -27 1', 'dynamic 1', 'tid 1 -10'])

    def test_c_send_and_receive_checks(self):
        prog = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[16384];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
static unsigned queued(dc_node_t* n, int* fd) {
    unsigned k = 0;
    const dc_frame_t* f;
    while ((f = dc_tx_peek(n, 0, 0)) != NULL) { *fd = (f->flags & DC_FRAME_FLAG_FD) != 0; dc_tx_pop(n, 0); k++; }
    return k;
}
int main(void) {
    static const uint8_t p[200] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 2; c.tid_slots = 1;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    /* A requested format the build leaves out, and a transfer kind that is none of the three. */
    dc_tx_t x; memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = p; x.length = 2;
    x.fd = BUILD_HAS_CLASSIC;              /* the format this build does not have, when it has one */
    printf("format %d\n", BUILD_HAS_BOTH ? 0 : (int)dc_send(&n, &x, 1000));
    x.fd = !BUILD_HAS_CLASSIC;
    x.transfer = 3; x.data_type_id = 1; x.destination = 20;       /* valid as a service otherwise */
    printf("kind %d\n", (int)dc_send(&n, &x, 1000));
    int fd = -1;
    queued(&n, &fd);
    /* dc_publish sends in the build's own format, and a failed send gives its slot back. */
    printf("full %d\n", (int)dc_publish(&n, 20000, 0x1234, 16, p, 200, 1000));    /* 4+ frames, 2 free */
    printf("other %d\n", (int)dc_publish(&n, 20001, 0x1234, 16, p, 2, 2000));
    printf("fd %d\n", (queued(&n, &fd), fd));
    /* A subscription count without a table. */
    dc_node_config_t bad = c; bad.subscription_count = 1; bad.subscriptions = NULL;
    printf("table %d %d\n", (int)dc_node_init(&n, &bad, arena, sizeof arena), dc_node_arena_size(&bad) > 0);
    /* A frame tagged with an interface the node does not have. */
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 20000, 0x1234, 32, 1, h, NULL}};
    memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 11; c.tx_capacity = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 3;
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (20000UL << 8) | 20U; f.len = 3; f.data[2] = 0xC0; f.iface = 7;
    f.flags = BUILD_HAS_CLASSIC ? 0 : DC_FRAME_FLAG_FD;
    const int r7 = dc_rx_frame(&n, &f, 1000);
    f.iface = 0;
    const int r0 = dc_rx_frame(&n, &f, 2000);
    printf("iface %d %d %d\n", r7, r0, got);
    return 0;
}
"""
        for frame, classic, both in (('classic', 1, 0), ('fd', 0, 0), ('both', 1, 1)):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame=frame)
            out = run_c(tmp, prog.replace('BUILD_HAS_CLASSIC', str(classic)).replace('BUILD_HAS_BOTH', str(both)),
                        extra=['-fsanitize=address,undefined', '-fno-sanitize-recover=all'])
            self.assertEqual(out.splitlines(), ['format %d' % (0 if both else -1), 'kind -1', 'full -10', 'other 1',
                                                'fd %d' % (0 if classic else 1), 'table -1 1', 'iface -22 1 1'], frame)

    def test_default_deadline_applies_at_time_zero(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 13];
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 8; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    const uint8_t p[7] = {0};
    if (dc_publish(&n, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 16, p, 7, 0) != 1) return 3;
    const int still = dc_tx_peek(&n, 0, 0) != NULL;               /* no clock: kept */
    const int late = dc_tx_peek(&n, 0, 2000000) != NULL;          /* past now + DC_TX_TIMEOUT_US */
    printf("%d %d %u\n", still, late, (unsigned)n.stats.tx_expired);
    return 0;
}
""")
        self.assertEqual(out.split(), ['1', '0', '1'])

    def test_reply_takes_only_a_finished_session_and_only_when_wanted(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arenas[4][1 << 15];
static dc_node_t nodes[4];          /* 0: the requester (10); 1..3: servers 20, 21, 22 */
static unsigned got[4], timeouts;
static void on_reply(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)n; (void)u;
    if (t->timed_out) { timeouts++; return; }
    if (t->source >= 20 && t->source <= 22 && t->length == 60) got[t->source - 19]++;
}
static void on_request(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)u;
    uint8_t p[60];                  /* nine classic frames */
    memset(p, t->destination, sizeof p);
    (void)dc_respond(n, t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, p, sizeof p, t->timestamp_us);
}
static dc_frame_t frames[4][16];
static int count[4];
static void collect(int i, uint64_t now)
{
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
        frames[i][count[i]] = *f; frames[i][count[i]].iface = 0; count[i]++;
        dc_tx_pop(&nodes[i], 0);
    }
}
static int feed(int i, int from, int to, uint64_t now)   /* returns the start frame's result */
{
    int first = 0;
    for (int k = from; k < to; k++) {
        const int r = dc_rx_frame(&nodes[0], &frames[i][k], now);
        if (k == from) first = r;
    }
    return first;
}
int main(void)
{
    static const dc_subscription_t rsub[] = {
        {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1, on_reply, NULL}};
    static const dc_subscription_t qsub[] = {
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 1, on_request, NULL}};
    for (int i = 0; i < 4; i++) {
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = i == 0 ? rsub : qsub; c.subscription_count = 1;
        c.node_id = i == 0 ? 10 : (uint8_t)(19 + i);
        c.tx_capacity = 32; c.tid_slots = 4; c.pending_requests = i == 0 ? 3 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
    }
    const uint64_t t0 = 10000000;
    for (uint8_t server = 20; server <= 22; server++) {
        if (dc_request(&nodes[0], server, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                       UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 30, NULL, 0, t0, on_reply, NULL) < 0) return 3;
    }
    collect(0, t0);
    for (int k = 0; k < count[0]; k++) {
        for (int i = 1; i < 4; i++) (void)dc_rx_frame(&nodes[i], &frames[0][k], t0);
    }
    for (int i = 1; i < 4; i++) collect(i, t0);
    /* 20's reply is mid-reassembly: 21's may not take its session. */
    feed(1, 0, 2, t0 + 1000);
    printf("mid %d\n", feed(2, 0, count[2], t0 + 2000));
    feed(1, 2, count[1], t0 + 3000);
    /* 20's is finished: 21's (still wanted) takes the session. */
    printf("finished %d\n", feed(2, 0, count[2], t0 + 4000));
    /* 22's request times out; its late reply is wanted by no request and takes nothing. */
    dc_node_tick(&nodes[0], t0 + 1500000);
    printf("late %d\n", feed(3, 0, count[3], t0 + 1500000));
    /* A repeat of 21's reply is still dropped by its session. */
    feed(2, 0, count[2], t0 + 1600000);
    printf("got %u %u %u timeouts %u\n", got[1], got[2], got[3], timeouts);
    return 0;
}
""").splitlines()
        # -27: DC_RX_NO_MEMORY (no session); 0: start frame accepted.
        self.assertEqual(out, ['mid -27', 'finished 0', 'late -27', 'got 1 1 0 timeouts 1'])


class Configuration(unittest.TestCase):
    """Build options and the limits dc_node_init checks."""

    def test_frame_format_left_out_of_build(self):
        for frame, fd_flag, expect in (('classic', 1, 'refused'), ('fd', 0, 'refused'), ('both', 1, 'delivered')):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame=frame)
            out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[8192];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
int main(void) {
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 341, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 7, 1, h, NULL}};
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (341UL << 8) | 20U; f.len = 8; f.data[7] = 0xC0; f.flags = FDFLAG;
    dc_rx_frame(&n, &f, 1000000);
    printf("%s\n", got ? "delivered" : "refused");
    return 0;
}
""".replace('FDFLAG', 'DC_FRAME_FLAG_FD' if fd_flag else '0'))
            self.assertEqual(out.strip(), expect, frame)

    def test_arena_size_overflow_on_32_bit(self):
        import shutil
        clang = shutil.which('clang')
        if clang is None or not sys.platform.startswith('linux'):
            self.skipTest('needs clang for a freestanding i386 build')
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        stub = os.path.join(tmp, 'stub')
        os.makedirs(stub)
        with open(os.path.join(stub, 'string.h'), 'w') as f:
            f.write('#include <stddef.h>\nvoid* memcpy(void*, const void*, size_t);\nvoid* memset(void*, int, size_t);\n'
                    'void* memmove(void*, const void*, size_t);\nint memcmp(const void*, const void*, size_t);\n'
                    'size_t strlen(const char*);\n')
        with open(os.path.join(tmp, 't.c'), 'w') as f:
            f.write(r"""
#include "dronecan.h"
void* memcpy(void* d, const void* s, size_t n) { char* a = d; const char* b = s; while (n--) *a++ = *b++; return d; }
void* memmove(void* d, const void* s, size_t n) { return memcpy(d, s, n); }
void* memset(void* d, int v, size_t n) { char* a = d; while (n--) *a++ = (char)v; return d; }
int memcmp(const void* x, const void* y, size_t n) { const unsigned char* a = x; const unsigned char* b = y;
    for (; n; n--, a++, b++) if (*a != *b) return *a - *b; return 0; }
size_t strlen(const char* s) { size_t n = 0; while (s[n]) n++; return n; }
static dc_subscription_t subs[258];
static _Alignas(8) unsigned char arena[4096];
static int test(void) {
    if (sizeof(size_t) != 4) return 10;
    for (int i = 0; i < 258; i++) {
        subs[i].transfer = DC_TRANSFER_MESSAGE; subs[i].data_type_id = (uint16_t)(20000 + i);
        subs[i].max_payload = 65472; subs[i].senders = 255;
    }
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 258; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_arena_size(&c) != SIZE_MAX) return 11;          /* not a wrapped, small size */
    dc_node_t n;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_ERR_ARENA) return 12;
    c.subscription_count = 1;                                     /* a size that fits is still exact */
    if (dc_node_arena_size(&c) == SIZE_MAX || dc_node_arena_size(&c) < 255U * 65535U) return 13;
    return 0;
}
void _start(void) {
    int code = test();
    __asm__ volatile("int $0x80" :: "a"(1), "b"(code));
    for (;;) {}
}
""")
        exe = os.path.join(tmp, 't32')
        r = subprocess.run([clang, '--target=i386-linux-gnu', '-std=c11', '-O1', '-ffreestanding', '-nostdlib', '-static',
                            '-fuse-ld=lld', '-w', '-I' + stub, '-I' + tmp, os.path.join(tmp, 't.c'),
                            os.path.join(tmp, 'dronecan.c'), '-o', exe], capture_output=True, text=True)
        if r.returncode != 0:
            self.skipTest('no freestanding i386 toolchain: ' + r.stderr[-300:])
        try:
            code = subprocess.run([exe], timeout=60).returncode
        except OSError as ex:
            self.skipTest('cannot run i386 binaries: %s' % ex)
        self.assertEqual(code, 0)

    def test_c_null_arena_needs_no_pointer_arithmetic(self):
        import shutil
        clang = shutil.which('clang')
        if clang is None:
            self.skipTest('needs clang (its pointer-overflow check traps without a runtime)')
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        src = os.path.join(tmp, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    dc_node_t n; dc_node_config_t c;
    memset(&c, 0, sizeof c);
    printf("%u %d\n", (unsigned)dc_node_arena_size(&c), dc_node_init(&n, &c, NULL, 0));
    return 0;
}
""")
        exe = os.path.join(tmp, 't')
        subprocess.check_call([clang] + WARN + ['-O1', '-fsanitize=pointer-overflow', '-fsanitize-trap=pointer-overflow',
                                                '-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
        r = subprocess.run([exe], capture_output=True, text=True)
        self.assertEqual((r.returncode, r.stdout.split()), (0, ['0', '0']))

    def test_node_refuses_interfaces_past_eight(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[65536] __attribute__((aligned(8)));
int main(void) {
    dc_node_t n; dc_node_config_t c;
    for (uint8_t k = 8; k <= 9; k++) {
        memset(&c, 0, sizeof c);
        c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2; c.interfaces = k;
        printf("%d ", dc_node_init(&n, &c, arena, sizeof arena));
    }
    printf("%d\n", DC_ERR_ARGUMENT);
    return 0;
}
""", extra=['-DDC_MAX_IFACES=9U'])
        ok8, bad9, arg = out.split()
        self.assertEqual((ok8, bad9), ('0', arg))


class Services(unittest.TestCase):
    """The node services (c/core/dc_services.c) other than allocation."""

    def test_c_services_and_node_limits(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                       'uavcan.protocol.dynamic_node_id.Allocation': 'both'},
                 frame='both', services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
static unsigned drain(dc_node_t* n, uint64_t now) {
    unsigned k = 0;
    while (dc_tx_peek(n, 0, now) != NULL) { dc_tx_pop(n, 0); k++; }
    return k;
}
static void name(dc_services_t* s, const char* v) {
    memset(s, 0, sizeof *s);
    s->info.name.len = (uint8_t)strlen(v);
    memcpy(s->info.name.data, v, s->info.name.len);
}
int main(void) {
    dc_node_t n; dc_node_config_t c;
    /* 1. A transmit mask naming only interfaces the node lacks. */
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_tx_t x; memset(&x, 0, sizeof x);
    const uint8_t p[2] = {1, 2};
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = p; x.length = 2;
    x.iface_mask = 2;
    printf("mask %d %u\n", (int)dc_send(&n, &x, 1000000), drain(&n, 1000000));
    /* 2. CAN FD padding pushing a receive buffer past 16 bits. */
    dc_subscription_t sub; memset(&sub, 0, sizeof sub);
    sub.transfer = DC_TRANSFER_MESSAGE; sub.data_type_id = 20000; sub.crc_seed = 1;
    dc_node_config_t big = c; big.subscriptions = &sub; big.subscription_count = 1;
    sub.max_payload = 65535;
    size_t need = dc_node_arena_size(&big);
    void* a = aligned_alloc(8, (need + 65536 + 7) & ~(size_t)7);
    printf("fd65535 %d\n", dc_node_init(&n, &big, a, (need + 65536 + 7) & ~(size_t)7));
    sub.max_payload = 65472;
    need = dc_node_arena_size(&big);
    printf("fd65472 %d\n", dc_node_init(&n, &big, a, need));
    free(a);
    /* 3. GetNodeInfo answered from each instance's own buffer. */
    static dc_services_t s1, s2;
    name(&s1, "org.sfwa.one"); name(&s2, "org.sfwa.second");
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 32; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 3;
    dc_services_init(&s1, &n, 1000000);
    dc_services_init(&s2, &n, 1000000);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    req.source = 20; req.destination = 10; req.priority = 30; req.timestamp_us = 1000000;
    dc_services_on_get_node_info(&n, &req, &s1);
    dc_services_on_get_node_info(&n, &req, &s2);
    static uint8_t want[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&s1.info, want, 1);
    const int ok = len > 0 && memcmp(s1.response, want, (size_t)len) == 0;   /* s2 did not overwrite it */
    printf("info %d\n", ok);
    drain(&n, 1000000);
    /* 4. A late tick with both the follow-up and the next request due sends one stage. */
    static dc_services_t s3;
    name(&s3, "org.sfwa.anon");
    s3.random = rnd;
    memset(&c, 0, sizeof c);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 4;
    dc_services_init(&s3, &n, 1000000);
    s3.followup_pending = true; s3.followup_offset = 6; s3.followup_at_us = 1100000;
    s3.request_at_us = 1200000;
    dc_services_tick(&s3, 5000000);
    printf("stages %u %d\n", drain(&n, 5000000), s3.request_at_us > 5000000);
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['mask -1 0', 'fd65535 -1', 'fd65472 0', 'info 1', 'stages 1 1'])

    def test_c_empty_payload_and_early_timestamps(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both'},
                 frame='both', services=('node',))
        src = os.path.join(tmp, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
int main(void) {
    dc_node_t n; dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    /* An empty transfer with no payload pointer: no copy from NULL (UBSan stops on one). */
    dc_tx_t x; memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = NULL; x.length = 0;
    printf("empty %d\n", (int)dc_send(&n, &x, 1000000));
    x.fd = true;
    printf("emptyfd %d\n", (int)dc_send(&n, &x, 1000000));
    /* A request stamped before the services started (drained late) leaves the uptime alone. */
    static dc_services_t s; memset(&s, 0, sizeof s);
    dc_services_init(&s, &n, 5000000);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    req.source = 20; req.destination = 10; req.priority = 30; req.timestamp_us = 1000000;
    dc_services_on_get_node_info(&n, &req, &s);
    printf("uptime %u\n", (unsigned)s.info.status.uptime_sec);
    req.timestamp_us = 7500000;
    dc_services_on_get_node_info(&n, &req, &s);
    printf("uptime %u\n", (unsigned)s.info.status.uptime_sec);
    return 0;
}
""")
        exe = os.path.join(tmp, 't')
        subprocess.check_call([CC] + WARN + ['-g', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                                             '-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
        try:
            r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:
            self.fail('the uptime count ran on from an early timestamp')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), ['empty 1', 'emptyfd 1', 'uptime 0', 'uptime 2'])

    def test_c_one_format_services_encode_for_send_format(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                       'uavcan.protocol.dynamic_node_id.Allocation': 'both'},
                 frame='fd', services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 14];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;        /* c.fd left false: the build is FD only */
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    static dc_services_t s;
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(i + 1);
    s.random = rnd;
    dc_services_init(&s, &n, 1000000);
    dc_services_tick(&s, 5000000);
    const dc_frame_t* f = dc_tx_peek(&n, 0, 5000000);
    if (f == NULL) return 3;
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    const int32_t r = dc_decode_uavcan_protocol_dynamic_node_id_Allocation(f->data, (size_t)(f->len - 1U), &m, false);
    printf("%d %d %u %d\n", r >= 0, (f->flags & DC_FRAME_FLAG_FD) != 0, m.unique_id.len,
           (int)m.first_part_of_unique_id);
    return 0;
}
""")
        # The whole unique ID in one CAN FD request, as the frames that carry it.
        self.assertEqual(out.split(), ['1', '1', '16', '1'])

    def test_compile_time_arena_macros(self):
        """DC_NODE_ARENA_SIZE*, DC_SUB_BUFFER_SIZE, and DC_SERVICES_* match dc_node_arena_size() across builds."""
        cxx = os.environ.get('CXX', 'c++')
        for frame in ('classic', 'fd', 'both'):
            for services in ((), ('node',), ('node', 'allocation'), ('node', 'allocation', 'allocator')):
                tmp = tempfile.mkdtemp()
                build(tmp, frame=frame, services=services)
                if services:
                    svc_code = r'''
static dc_services_t svc;
static const dc_subscription_t subs[] = {
    DC_SERVICES_SUBSCRIPTIONS(&svc),
    {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
     UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 0, on_rx, NULL},
};
#define SUB_CNT (DC_SERVICES_SUBSCRIPTION_COUNT + 1U)
#define SND_CNT (DC_SERVICES_SENDER_COUNT + 1U)
#define RX_BUFS (DC_SERVICES_RX_BUFFERS + DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 0U))
'''
                else:
                    svc_code = r'''
static const dc_subscription_t subs[] = {
    {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
     UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 0, on_rx, NULL},
    {DC_TRANSFER_MESSAGE, 2000U, 0x1234U, 37U, 3U, on_rx, NULL},
};
#define SUB_CNT 2U
#define SND_CNT (1U + 3U)
#define RX_BUFS (DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, 0U) + DC_SUB_BUFFER_SIZE(37U, 3U))
'''
                body = r'''
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static void on_rx(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; }
static bool accept_fn(dc_node_t* n, uint8_t tr, uint16_t id, uint8_t src, uint16_t* seed) {
    (void)n; (void)tr; (void)id; (void)src; *seed = 0U; return true;
}
''' + svc_code + r'''
static _Alignas(8) uint8_t static_arena[DC_NODE_ARENA_SIZE(SUB_CNT, SND_CNT, RX_BUFS, 16U, 4U, 2U)];
static _Alignas(8) uint8_t dyn_arena[DC_NODE_ARENA_SIZE_DYNAMIC(SUB_CNT, SND_CNT, RX_BUFS, 16U, 12U, 257U, 4U, 2U)];
int main(void) {
    dc_node_t n;
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.subscriptions = subs;
    c.subscription_count = SUB_CNT;
    c.node_id = 10U;
    c.tx_capacity = 16U;
    c.tid_slots = 4U;
    c.pending_requests = 2U;
    if (sizeof subs / sizeof subs[0] != SUB_CNT) return 1;
    if (sizeof static_arena != dc_node_arena_size(&c)) return 2;
    if (dc_node_init(&n, &c, static_arena, sizeof static_arena - 1U) != DC_ERR_ARENA) return 3;
    if (dc_node_init(&n, &c, static_arena, sizeof static_arena) != DC_OK) return 4;
    c.accept = accept_fn;
    c.accept_handler = on_rx;
    c.dynamic_blocks = 12U;
    c.dynamic_buffer_size = 257U;
    if (sizeof dyn_arena != dc_node_arena_size(&c)) return 5;
    if (dc_node_init(&n, &c, dyn_arena, sizeof dyn_arena - 1U) != DC_ERR_ARENA) return 6;
    if (dc_node_init(&n, &c, dyn_arena, sizeof dyn_arena) != DC_OK) return 7;
    printf("ok %zu %zu\n", sizeof static_arena, sizeof dyn_arena);
    return 0;
}
'''
                # Test strict C11 with -DDC_FEATURE_DYNAMIC=1, plus DC_ALLOCATOR_STATUS_SENDERS=0 override on allocator.
                variants = [['-DDC_FEATURE_DYNAMIC=1']]
                if 'allocator' in services:
                    variants.append(['-DDC_FEATURE_DYNAMIC=1', '-DDC_ALLOCATOR_STATUS_SENDERS=0U'])
                for idx, defs in enumerate(variants):
                    src = os.path.join(tmp, 'arena_%d.c' % idx)
                    exe = os.path.join(tmp, 'arena_%d' % idx)
                    with open(src, 'w') as f:
                        f.write(body)
                    subprocess.check_call(
                        [CC, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wpedantic',
                         '-Wconversion', '-Wsign-conversion'] + SAN + defs +
                        ['-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
                    r = subprocess.run([exe], capture_output=True, text=True, check=True)
                    self.assertTrue(r.stdout.startswith('ok '), (frame, services, defs, r.stdout))

                # Verify C++17 static alignas(8) usage on the full services build.
                if services == ('node', 'allocation', 'allocator'):
                    cpp_src = os.path.join(tmp, 'arena_cpp.cc')
                    cpp_obj = os.path.join(tmp, 'arena_cpp.o')
                    with open(cpp_src, 'w') as f:
                        f.write(r'''
#include "dronecan.h"
alignas(8) uint8_t cpp_static_arena[DC_NODE_ARENA_SIZE(
    DC_SERVICES_SUBSCRIPTION_COUNT, DC_SERVICES_SENDER_COUNT, DC_SERVICES_RX_BUFFERS, 16U, 4U, 2U)];
alignas(8) uint8_t cpp_dyn_arena[DC_NODE_ARENA_SIZE_DYNAMIC(
    DC_SERVICES_SUBSCRIPTION_COUNT, DC_SERVICES_SENDER_COUNT, DC_SERVICES_RX_BUFFERS, 16U, 8U, 128U, 4U, 2U)];
static_assert(sizeof(cpp_static_arena) > 0, "static arena");
static_assert(sizeof(cpp_dyn_arena) > sizeof(cpp_static_arena), "dyn arena");
''')
                    subprocess.check_call([cxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
                                           '-I' + tmp, '-c', cpp_src, '-o', cpp_obj])

    def test_declarative_helpers_and_node_template(self):
        """DC_XFER_*, DC_SUB*, DC_ARENA_SIZE*, and generated dronecan_node_template.c compile and initialize."""
        ns = dsdl.load(STANDARD_DIRS)
        cases = [
            ('full', 'classic', ('node',), {
                'uavcan.equipment.esc.RawCommand': 'view',
                'uavcan.equipment.esc.Status': 'encode',
            }),
            ('full', 'both', ('node', 'allocation'), {
                'uavcan.protocol.param.GetSet': 'request:both,response:both',
                'uavcan.Timestamp': 'decode',   # no default DTID -> tests DC_XFER_*_AT(dtid)
            }),
            ('full', 'both', ('node', 'allocation', 'allocator'), {
                'uavcan.equipment.esc.Status': 'decode',
            }),
            ('full', 'fd', (), {
                'uavcan.protocol.NodeStatus': 'encode+view',
            }),
            ('full', 'classic', ('node',), None),   # generate-all (no -t)
            ('bootloader', 'classic', (), {
                'uavcan.protocol.NodeStatus': 'encode',
                'uavcan.protocol.file.Read': 'request:both,response:both',
            }),
            ('bootloader', 'fd', (), {
                'uavcan.protocol.file.Read': 'request:both,response:both',
            }),
        ]
        for profile, frame, services, type_specs in cases:
            tmp = tempfile.mkdtemp()
            types = None if type_specs is None else {k: config.parse_spec(v) for k, v in type_specs.items()}
            cfg = config.Config(profile, frame, False, types, services=services)
            plan = config.Plan(ns, cfg)
            header, source = cgen.generate(ns, plan)
            tmpl = cgen.node_template(plan)
            cgen.write(tmp, header, source, {'dronecan_node_template.c': tmpl})
            # Every generated template must compile cleanly with strict warnings + -Wmissing-prototypes,
            # link with dronecan.c, and succeed in app_can_init() / app_boot_init().
            driver = os.path.join(tmp, 'driver.c')
            if profile == 'bootloader':
                with open(driver, 'w') as f:
                    f.write('void app_boot_init(void);\nint main(void) { app_boot_init(); return 0; }\n')
            else:
                with open(driver, 'w') as f:
                    f.write('#include <stdint.h>\nint app_can_init(uint64_t now_us);\n'
                            'void app_can_tick(uint64_t now_us);\n'
                            'int main(void) { if (app_can_init(1000000ULL) != 0) return 1; app_can_tick(1010000ULL); return 0; }\n')
            exe = os.path.join(tmp, 'node_tmpl_test')
            subprocess.check_call(
                [CC, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wshadow', '-Wmissing-prototypes'] + SAN +
                ['-I' + tmp, os.path.join(tmp, 'dronecan_node_template.c'), driver,
                 os.path.join(tmp, 'dronecan.c'), '-o', exe])
            subprocess.check_call([exe])

        # Verify CLI `generate` emits dronecan_node_template.c alongside dronecan.h and dronecan.c.
        cli_out = tempfile.mkdtemp()
        subprocess.check_call(
            [sys.executable, '-m', 'sfwa_dronecan', 'generate', '-o', cli_out,
             '--frame', 'classic', '--services', 'node',
             '-t', 'uavcan.equipment.esc.RawCommand=view',
             '-t', 'uavcan.equipment.esc.Status=encode'] + STANDARD_DIRS,
            env=dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python')),
            stdout=subprocess.DEVNULL)
        for fname in ('dronecan.h', 'dronecan.c', 'dronecan_node_template.c'):
            self.assertTrue(os.path.isfile(os.path.join(cli_out, fname)), fname)

        # Verify C++17 compatibility of DC_XFER_*, DC_SUB_ENTRY, and DC_SERVICES_ARENA_SIZE.
        cxx = os.environ.get('CXX', 'c++')
        cpp_src = os.path.join(cli_out, 'decl.cc')
        cpp_obj = os.path.join(cli_out, 'decl.o')
        with open(cpp_src, 'w') as f:
            f.write(r'''
#include "dronecan.h"
static void on_cmd(dc_node_t*, const dc_transfer_t*, void*) {}
#define CPP_SUBS(X) X(DC_XFER_UAVCAN_EQUIPMENT_ESC_RAWCOMMAND, 2U, on_cmd, nullptr)
static dc_services_t g_svc;
extern const dc_subscription_t g_subs[2];
const dc_subscription_t g_subs[2] = {
    DC_SERVICES_SUBSCRIPTIONS(&g_svc),
    CPP_SUBS(DC_SUB_ENTRY)
};
alignas(8) uint8_t g_arena[DC_SERVICES_ARENA_SIZE(CPP_SUBS, 16U, 4U, 0U)];
static_assert(sizeof(g_subs) / sizeof(g_subs[0]) == 2U, "subs count");
static_assert(sizeof(g_arena) > 0U, "arena size");
''')
        subprocess.check_call([cxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
                               '-I' + cli_out, '-c', cpp_src, '-o', cpp_obj])


if __name__ == '__main__':
    unittest.main()
