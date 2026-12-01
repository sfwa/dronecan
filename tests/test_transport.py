"""Bootloader transport profile against the Phase 0 transport vectors.

Builds the bootloader profile twice (classic CAN and CAN FD) and runs each vector on the build
whose frame format it uses.  Every case must pass except rx.interleaved: the profile
reassembles one multi-frame transfer at a time by design, so the second of two interleaved
transfers is dropped.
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
import report  # noqa: E402  (conformance comparison helpers)

VECTORS = os.path.join(ROOT, 'conformance', 'vectors', 'transport.json')
TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.protocol.debug.LogMessage', 'uavcan.protocol.GetNodeInfo',
         'uavcan.protocol.dynamic_node_id.Allocation', 'uavcan.protocol.RestartNode']
EXPECTED_FAILURES = {'rx.interleaved'}
TRANSFER = {'message': 'DC_TRANSFER_MESSAGE', 'request': 'DC_TRANSFER_REQUEST', 'response': 'DC_TRANSFER_RESPONSE'}

PRELUDE = r'''
#include <stdio.h>
#include "dronecan.h"
static unsigned g_count;
void dc_frame_send(const dc_frame_t* f) {
    printf("%s{\"id\":\"%08X\",\"data\":\"", g_count++ ? "," : "", (unsigned)f->id);
    for (unsigned i = 0; i < f->len; i++) printf("%02X", f->data[i]);
    printf("\",\"fd\":%s}", DC_FRAME_FD ? "true" : "false");
}
static void rx(dc_tiny_t* t, uint32_t id, const uint8_t* d, uint8_t n, uint32_t now, int fd) {
    dc_frame_t f; f.id = id; f.len = n; f.iface = 0; f.flags = fd ? DC_FRAME_FLAG_FD : 0U;
    for (uint8_t i = 0; i < n; i++) f.data[i] = d[i];
    dc_transfer_t x;
    if (!dc_tiny_receive(t, &f, now, &x)) return;
    printf("%s{\"kind\":\"%s\",\"dtid\":%u,\"src\":%u,\"tid\":%u,\"payload\":\"", g_count++ ? "," : "",
           x.transfer == DC_TRANSFER_MESSAGE ? "message" : x.transfer == DC_TRANSFER_REQUEST ? "request" : "response",
           x.data_type_id, x.source, x.transfer_id);
    for (unsigned i = 0; i < x.length; i++) printf("%02X", x.payload[i]);
    printf("\"}");
}
'''


def uses_fd(case):
    if case['kind'] == 'tx':
        return case['transfer']['fd']
    # Any CAN FD frame needs the CAN FD build: a classic build refuses frames marked CAN FD.
    return any(f['fd'] or len(f['data']) > 16 for f in case['frames'])


def carr(h):
    b = bytes.fromhex(h)
    return '{' + (', '.join('0x%02X' % x for x in b) or '0') + '}', len(b)


def harness(cases):
    out = [PRELUDE, 'int main(void) {', '    static uint8_t buf[DC_TINY_BUFFER_SIZE]; static dc_tiny_t t;']
    for c in cases:
        out.append('    /* %s */ {' % c['id'])
        out.append('    g_count = 0;')
        if c['kind'] == 'tx':
            x = c['transfer']
            arr, n = carr(x['payload'])
            seed = crc16_ccitt_false(int(x['signature'], 16).to_bytes(8, 'little'))
            out.append('    static const uint8_t p[] = %s;' % arr)
            out.append('    dc_tiny_init(&t, %d, buf, sizeof buf);' % x['src'])
            out.append('    printf("{\\"id\\":\\"%s\\",\\"status\\":\\"ok\\",\\"frames\\":[");' % c['id'])
            out.append('    dc_tiny_send(&t, %s, %d, 0x%04XU, %d, %d, %d, p, %d);' % (
                TRANSFER[x['kind']], x['dtid'], seed, x['dst'] or 0, x['prio'], x['tid'], n))
        else:
            out.append('    dc_tiny_init(&t, %d, buf, sizeof buf);' % c['node_id'])
            out.append('    printf("{\\"id\\":\\"%s\\",\\"status\\":\\"ok\\",\\"delivered\\":[");' % c['id'])
            for f in c['frames']:
                arr, n = carr(f['data'])
                out.append('    { static const uint8_t d[] = %s; rx(&t, 0x%sU, d, %d, %dU, %d); }' % (
                    arr, f['id'], n, f['t_us'] // 1000 + 1000, 1 if f['fd'] else 0))
        out.append('    printf("]}\\n");')
        out.append('    }')
    out += ['    return 0;', '}']
    return '\n'.join(out) + '\n'


class BootloaderTransport(unittest.TestCase):
    def test_vectors(self):
        with open(VECTORS) as f:
            cases = json.load(f)['cases']
        ns = dsdl.load(STANDARD_DIRS)
        results, failures = {}, []
        for frame in ('classic', 'fd'):
            chosen = [c for c in cases if uses_fd(c) == (frame == 'fd')]
            tmp = tempfile.mkdtemp()
            cfg = config.Config('bootloader', frame, False, {n: config.parse_spec('both') for n in TYPES})
            header, source = cgen.generate(ns, config.Plan(ns, cfg))
            cgen.write(tmp, header, source)
            with open(os.path.join(tmp, 'h.c'), 'w') as f:
                f.write(harness(chosen))
            exe = os.path.join(tmp, 'h')
            subprocess.check_call([os.environ.get('CC', 'cc'), '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                                   '-fsanitize=address,undefined', '-fno-sanitize-recover=all', '-I' + tmp,
                                   os.path.join(tmp, 'h.c'), os.path.join(tmp, 'dronecan.c'), '-o', exe])
            out = subprocess.run([exe], capture_output=True, text=True, check=True).stdout
            for line in out.splitlines():
                r = json.loads(line)
                results[r['id']] = r
        for c in cases:
            outcome = report.outcome_tx(c, results.get(c['id'])) if c['kind'] == 'tx' else \
                report.outcome_rx(c, results.get(c['id']))
            if outcome[0] != 'pass':
                failures.append((c['id'], outcome[1]))
        print('\n%d transport cases; failures: %s' % (len(cases), failures), file=sys.stderr)
        self.assertEqual({f[0] for f in failures}, EXPECTED_FAILURES, failures)


if __name__ == '__main__':
    unittest.main()
