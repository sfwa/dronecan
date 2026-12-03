"""Bootloader transport profile against the Phase 0 transport vectors.

Builds the bootloader profile twice (classic CAN and CAN FD) and runs each vector on the build
whose frame format it uses.  Every case must pass except rx.interleaved: the profile
reassembles one multi-frame transfer at a time by design, so the second of two interleaved
transfers is dropped.  Bootloader then checks what the profile accepts and refuses.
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
from support import generate, run_c  # noqa: E402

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


class Bootloader(unittest.TestCase):
    """What the bootloader profile (c/core/dc_tiny.c) accepts and refuses."""

    BOOT = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static dc_frame_t frames[16];
static int nframes;
void dc_frame_send(const dc_frame_t* f) { frames[nframes++] = *f; }
static void capture(uint8_t src, uint8_t tid, uint16_t length) {
    static uint8_t payload[64];
    for (uint16_t i = 0; i < length; i++) payload[i] = (uint8_t)(src + i);
    dc_tiny_t s;
    dc_tiny_init(&s, src, NULL, 0);
    nframes = 0;
    dc_tiny_send(&s, DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID,
                 UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, 20, 16, tid, payload, length);
}
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_transfer_t out;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    capture(30, 1, 40);                                   /* node 30: only the first frame arrives */
    printf("%d ", dc_tiny_receive(&t, &frames[0], 1000, &out));
    capture(30, 2, 5);                                    /* then a newer single-frame transfer */
    printf("%d ", dc_tiny_receive(&t, &frames[0], 1010, &out));
    capture(31, 1, 40);                                   /* another sender's multi-frame transfer */
    int done = 0;
    for (int i = 0; i < nframes; i++) done += dc_tiny_receive(&t, &frames[i], 1020, &out);
    printf("%d %u", done, (unsigned)(done ? out.source : 0));
    /* An anonymous node takes no service frames, even ones to destination 0. */
    dc_tiny_t anon;
    dc_tiny_init(&anon, 0, buf, sizeof buf);
    dc_frame_t req;
    memset(&req, 0, sizeof req);
    req.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID << 16) | 0x8000UL | 0x80UL | 30UL;
    req.data[0] = 0xC0U;
    req.len = 1;
    printf(" %d\n", dc_tiny_receive(&anon, &req, 1000, &out));
    return 0;
}
"""

    def test_metadata_toggle_and_anonymous(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.debug.LogMessage': 'both'},
                 profile='bootloader')
        out = run_c(tmp, r'''
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static dc_frame_t sent[8]; static int nsent;
void dc_frame_send(const dc_frame_t* f) { if (nsent < 8) sent[nsent++] = *f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t; dc_transfer_t x;
    /* Priority of a received single-frame transfer. */
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (341UL << 8) | 10U; f.len = 8; f.data[7] = 0xC0 | 1;
    x.priority = 165;
    int ok1 = dc_tiny_receive(&t, &f, 100, &x);
    printf("prio %d %d\n", ok1, x.priority);
    /* A multi-frame transfer whose start frame has toggle 1 is not received. */
    uint8_t pl[10] = {0, 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i'};
    uint16_t crc = dc_crc16(UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_CRC_SEED, pl, sizeof pl);
    dc_frame_t a; memset(&a, 0, sizeof a);
    a.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE_ID << 8) | 11U; a.len = 8;
    a.data[0] = (uint8_t)crc; a.data[1] = (uint8_t)(crc >> 8); memcpy(&a.data[2], pl, 5); a.data[7] = 0x80 | 0x20 | 2;
    dc_frame_t b = a; b.len = 6; memcpy(b.data, &pl[5], 5); b.data[5] = 0x40 | 0x20 | 2;
    int r1 = dc_tiny_receive(&t, &a, 200, &x);
    int r2 = dc_tiny_receive(&t, &b, 201, &x);
    printf("toggle %d %d\n", r1, r2);
    /* Anonymous: no multi-frame messages, no services; single frames flagged anonymous. */
    dc_tiny_init(&t, 0, buf, sizeof buf);
    uint8_t big[20] = {0};
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, big, sizeof big);
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 1, 0x1234, 5, 16, 0, big, 3);
    printf("anon-refused %d\n", nsent);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, big, 5);
    printf("anon-single %d %d %d\n", nsent, sent[0].iface, sent[0].flags);
    return 0;
}
''')
        lines = dict(line.split(' ', 1) for line in out.strip().splitlines())
        self.assertEqual(lines['prio'], '1 16')
        self.assertEqual(lines['toggle'], '0 0')
        self.assertEqual(lines['anon-refused'], '0')
        self.assertEqual(lines['anon-single'], '1 1 2')       # iface 1, DC_FRAME_FLAG_ANONYMOUS

    def test_bootloader_refuses_anonymous_services(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
void dc_frame_send(const dc_frame_t* f) { (void)f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t; dc_transfer_t x;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.len = 1; f.data[0] = 0xC0 | 3;
    for (unsigned src = 0; src < 2; src++) {
        f.id = (30UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID << 16) | 0x8000U | (20U << 8) | 0x80U
               | (src ? 30U : 0U);
        printf("%u %d\n", src, (int)dc_tiny_receive(&t, &f, 100 + src, &x));
    }
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['0 0', '1 1'])

    def test_bootloader_empty_transfer(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static int nsent; static uint8_t len;
void dc_frame_send(const dc_frame_t* f) { nsent++; len = f->len; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, 0x1234, 30, 16, 0, NULL, 0);
    printf("%d %d\n", nsent, len);
    return 0;
}
""", extra=['-fsanitize=address,undefined', '-fno-sanitize-recover=all'])
        self.assertEqual(out.split(), ['1', '1'])

    def test_bootloader_refuses_unknown_transfer_kind(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static int nsent;
void dc_frame_send(const dc_frame_t* f) { (void)f; nsent++; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    const uint8_t p[2] = {1, 2};
    dc_tiny_send(&t, 3, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, 0x1234, 30, 16, 0, p, 2);
    dc_tiny_send(&t, 255, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, 0x1234, 30, 16, 0, p, 2);
    printf("%d\n", nsent);
    dc_tiny_send(&t, DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, 0x1234, 30, 16, 0, p, 2);
    printf("%d\n", nsent);
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1'])

    def test_bootloader_buffer_fits_16_bits(self):
        import re
        from sfwa_dronecan.cgen import tiny_stored_bytes
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwaboot')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20050.Whole.uavcan'), 'w') as f:
            f.write('uint8[65535] data\n')
        with open(os.path.join(ns_dir, '20051.Most.uavcan'), 'w') as f:
            f.write('uint8[65533] data\n')
        # On CAN FD a 65535-byte part plus padding cannot be held: refused, not a wrapped capacity.
        with self.assertRaises(ValueError):
            generate(tempfile.mkdtemp(), {'sfwaboot.Whole': 'both'}, dirs=[ns_dir], profile='bootloader', frame='fd')
        # The largest that fits gets a buffer its uint16_t capacity can describe, and big enough.
        header = generate(tempfile.mkdtemp(), {'sfwaboot.Most': 'both'}, dirs=[ns_dir], profile='bootloader',
                          frame='fd')
        size = int(re.search(r'#define DC_TINY_BUFFER_SIZE (\d+)', header).group(1))
        self.assertLessEqual(size, 0xFFFF)
        self.assertGreaterEqual(size, tiny_stored_bytes(65533, True))
        # Classic frames carry no padding: 65535 bytes fit.
        header = generate(tempfile.mkdtemp(), {'sfwaboot.Whole': 'both'}, dirs=[ns_dir], profile='bootloader')
        self.assertIn('#define DC_TINY_BUFFER_SIZE 65535\n', header)

    def test_bootloader_refuses_bad_service_endpoints(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static int nsent; static uint32_t last;
void dc_frame_send(const dc_frame_t* f) { nsent++; last = f->id; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    const uint8_t p[2] = {1, 2};
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 256, 0x1234, 30, 16, 0, p, 2);
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 1, 0x1234, 128, 16, 0, p, 2);
    dc_tiny_send(&t, DC_TRANSFER_RESPONSE, 1, 0x1234, 0, 16, 0, p, 2);
    printf("%d\n", nsent);
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 255, 0x1234, 127, 16, 0, p, 2);
    printf("%d %08X\n", nsent, (unsigned)last);
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1', '%08X' % ((16 << 24) | (255 << 16) | 0x8000 | (127 << 8) | 0x80 | 20)])

    def test_bootloader_refuses_priority_past_31(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include "dronecan.h"
static int nsent; static uint32_t last_id;
void dc_frame_send(const dc_frame_t* f) { nsent++; last_id = f->id; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    const uint8_t p[1] = {0};
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 341, 0x1234, 0, 32, 0, p, 1);     /* would be priority 0 */
    printf("%d\n", nsent);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 341, 0x1234, 0, 31, 0, p, 1);
    printf("%d %u\n", nsent, (unsigned)(last_id >> 24));
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1', '31'])

    def test_bootloader_node_id_past_127_is_anonymous(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include "dronecan.h"
static int nsent; static uint32_t last_id;
void dc_frame_send(const dc_frame_t* f) { nsent++; last_id = f->id; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    const uint8_t p[7] = {0};
    dc_tiny_init(&t, 128, buf, sizeof buf);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 341, 0x1234, 0, 16, 0, p, 7);   /* anonymous: NodeStatus refused */
    printf("%u %d\n", t.node_id, nsent);
    t.node_id = 200;                                                     /* set directly past 7 bits */
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 341, 0x1234, 0, 16, 0, p, 7);
    printf("%d\n", nsent);
    t.node_id = 20;
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 341, 0x1234, 0, 16, 0, p, 7);
    printf("%d %d\n", nsent, (int)((last_id >> 7) & 1U));
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '0', '0', '1', '0'])

    def test_bootloader_refuses_a_null_payload_with_a_length(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static int nsent;
void dc_frame_send(const dc_frame_t* f) { (void)f; nsent++; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t, anon;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_tiny_init(&anon, 0, buf, sizeof buf);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, NULL, 5);          /* one frame */
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 1, 0x1234, 30, 16, 0, NULL, 40);        /* several */
    dc_tiny_send(&anon, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, NULL, 3);       /* discriminator CRC */
    dc_tiny_send(NULL, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, NULL, 0);
    printf("%d ", nsent);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 1, 0x1234, 0, 16, 0, NULL, 0);          /* empty: allowed */
    printf("%d\n", nsent);
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1'])

    def test_bootloader_drops_superseded_reassembly_and_anonymous_services(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        self.assertEqual(run_c(tmp, self.BOOT).split(), ['0', '1', '1', '31', '0'])

    def test_bootloader_refuses_fd_lengths_no_dlc_gives(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader', frame='fd')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
void dc_frame_send(const dc_frame_t* f) { (void)f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_transfer_t out;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    for (uint8_t n = 10; n <= 12; n++) {        /* a response to node 20, one frame of n bytes */
        dc_frame_t f;
        memset(&f, 0, sizeof f);
        f.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID << 16) | (20UL << 8) | 0x80UL | 30UL;
        f.flags = DC_FRAME_FLAG_FD;
        f.len = n;
        f.data[n - 1] = (uint8_t)(0xC0U | n);
        printf("%d ", dc_tiny_receive(&t, &f, 1000U + n, &out));
    }
    printf("\n");
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '0', '1'])

    def test_bootloader_refuses_long_frames_marked_classic(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader', frame='fd')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
void dc_frame_send(const dc_frame_t* f) { (void)f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_transfer_t out;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID << 16) | (20UL << 8) | 0x80UL | 30UL;
    f.len = 12;
    f.data[11] = 0xC1;
    printf("%d ", dc_tiny_receive(&t, &f, 1000U, &out));      /* 12 bytes marked classic */
    f.flags = DC_FRAME_FLAG_FD;
    f.data[11] = 0xC2;
    printf("%d ", dc_tiny_receive(&t, &f, 1010U, &out));
    f.flags = 0;                                              /* a short classic frame: refused too */
    f.len = 8;
    f.data[7] = 0xC3;
    printf("%d\n", dc_tiny_receive(&t, &f, 1020U, &out));
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1', '0'])

    def test_bootloader_checks_identifier_bits_and_classic_format(self):
        program = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
void dc_frame_send(const dc_frame_t* f) { (void)f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_transfer_t out;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID << 16) | (20UL << 8) | 0x80UL | 30UL;
    f.len = 8;
    f.flags = FLAGS;
    const uint32_t id = f.id;
    f.id = id | (1UL << 30);                                  /* a bit above the 29-bit identifier */
    f.data[7] = 0xC1;
    printf("%d ", dc_tiny_receive(&t, &f, 1000U, &out));
    f.id = id;
    f.data[7] = 0xC2;
    printf("%d ", dc_tiny_receive(&t, &f, 1010U, &out));
    f.flags = DC_FRAME_FLAG_FD;                               /* a short CAN FD frame */
    f.data[7] = 0xC3;
    printf("%d\n", dc_tiny_receive(&t, &f, 1020U, &out));
    return 0;
}
"""
        got = {}
        for frame in ('classic', 'fd'):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader', frame=frame)
            got[frame] = run_c(tmp, program.replace('FLAGS', '0')).split()
        # CAN FD build: a wholly classic transfer is refused (forty-second review).
        self.assertEqual(got, {'classic': ['0', '1', '0'], 'fd': ['0', '0', '1']})

    def test_fd_bootloader_refuses_classic_transfers(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.file.BeginFirmwareUpdate': 'both'}, profile='bootloader', frame='fd')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
void dc_frame_send(const dc_frame_t* f) { (void)f; }
int main(void) {
    static uint8_t buf[DC_TINY_BUFFER_SIZE];
    dc_tiny_t t;
    dc_transfer_t out;
    dc_tiny_init(&t, 20, buf, sizeof buf);
    dc_frame_t f;
    memset(&f, 0, sizeof f);
    /* BeginFirmwareUpdate request from 30: source node 0, path "ab" (classic: TAO, no length). */
    f.id = (16UL << 24) | ((uint32_t)UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID << 16) | 0x8000UL |
           (20UL << 8) | 0x80UL | 30UL;
    f.data[0] = 0; f.data[1] = 'a'; f.data[2] = 'b'; f.data[3] = 0xC0;
    f.len = 4;
    printf("%d ", dc_tiny_receive(&t, &f, 1000U, &out));      /* classic single frame */
    f.flags = DC_FRAME_FLAG_FD;                                /* CAN FD: TAO off, length first */
    f.data[1] = 2; f.data[2] = 'a'; f.data[3] = 'b'; f.data[4] = 0xC1;
    f.len = 5;
    int got = dc_tiny_receive(&t, &f, 1010U, &out);
    struct uavcan_protocol_file_BeginFirmwareUpdateRequest r;
    const int32_t d = got ? dc_decode_uavcan_protocol_file_BeginFirmwareUpdateRequest(out.payload, out.length, &r, false) : -1;
    printf("%d %d %u %c%c ", got, d >= 0, (unsigned)r.image_file_remote_path.path.len,
           r.image_file_remote_path.path.data[0], r.image_file_remote_path.path.data[1]);
    /* A wholly classic two-frame transfer: refused too; with its first frame CAN FD (a transfer
     * mixing frame types), taken. */
    const uint8_t payload[11] = {0, 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j'};
    const uint16_t crc = dc_crc16(UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED, payload, sizeof payload);
    for (int mixed = 0; mixed < 2; mixed++) {
        const uint8_t tid = (uint8_t)(2 + mixed);
        dc_frame_t a = f, b = f;
        a.flags = mixed ? DC_FRAME_FLAG_FD : 0U;
        a.len = 8; a.data[0] = (uint8_t)crc; a.data[1] = (uint8_t)(crc >> 8);
        memcpy(&a.data[2], payload, 5); a.data[7] = (uint8_t)(0x80U | tid);
        b.flags = 0U;
        b.len = 7; memcpy(b.data, &payload[5], 6); b.data[6] = (uint8_t)(0x40U | 0x20U | tid);
        (void)dc_tiny_receive(&t, &a, 1100U + 10U * (uint32_t)mixed, &out);
        printf("%d ", dc_tiny_receive(&t, &b, 1105U + 10U * (uint32_t)mixed, &out));
    }
    printf("\n");
    return 0;
}
""")
        self.assertEqual(out.split(), ['0', '1', '1', '2', 'ab', '0', '1'])


if __name__ == '__main__':
    unittest.main()
