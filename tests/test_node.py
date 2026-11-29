"""The full-profile transport (dc_node): the Phase 0 transport vectors and virtual-bus scenarios.

Every transport vector must pass, including rx.interleaved (two sessions per subscription).
The scenarios (tests/node_scenarios.c) run under AddressSanitizer and UndefinedBehaviorSanitizer.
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


if __name__ == '__main__':
    unittest.main()
