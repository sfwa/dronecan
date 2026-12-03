#!/usr/bin/env python3
"""Host encode/decode speed: interpreter, fast path, fast-path views, and dsdlc + libcanard.

Usage: measure_speed.py [--cc CC] [--cflags FLAGS] [--iterations N] [--runs R]

Encodes and decodes four messages in a loop with classic-CAN TAO on, and prints the best of
R runs per cell as a Markdown table.  The library and the benchmark are separate translation
units with no LTO, as they would be in firmware.  Needs the conformance build (for dsdlc output
and libcanard sources).
"""

import argparse
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream')
DSDLC = os.path.join(ROOT, 'conformance', 'build', 'dsdlc_generated')
CANARD = os.path.join(UP, 'libcanard')

# (struct name, label, setup statements)
CASES = [
    ('uavcan_protocol_NodeStatus', 'NodeStatus', 'm.uptime_sec = 1234;'),
    ('uavcan_equipment_esc_RawCommand', 'ESC RawCommand, 8 items',
     'm.cmd.len = 8; for (int k = 0; k < 8; k++) m.cmd.data[k] = (int16_t)(k * 100);'),
    ('uavcan_equipment_gnss_Fix2', 'GNSS Fix2', 'm.latitude_deg_1e8 = 1; m.covariance.len = 6;'),
    ('uavcan_protocol_debug_LogMessage', 'LogMessage, 90 characters', 'm.text.len = 90;'),
]
TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.equipment.esc.RawCommand', 'uavcan.equipment.gnss.Fix2',
         'uavcan.protocol.debug.LogMessage']
DSDLC_SOURCES = TYPES + ['uavcan.Timestamp', 'uavcan.equipment.gnss.ECEFPositionVelocity', 'uavcan.protocol.debug.LogLevel']
VARIANTS = ['interpreter', 'fast', 'view', 'dsdlc']

BENCH = r'''
#include <stdio.h>
#include <string.h>
#include <time.h>
#if defined(USE_SFWA)
#include "dronecan.h"
#else
#include <canard.h>
%(dsdlc_includes)s
#endif
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec + (double)t.tv_nsec * 1e-9; }
static uint8_t buf[1024];
volatile uint32_t sink;
#define N %(n)d
#define R %(runs)d
#if VARIANT == 0      /* interpreter */
#define ENC(T, IDX) n = dc_encode(&dronecan_schema, IDX, DC_PART_MESSAGE, &m, buf, sizeof buf, true)
#define DEC(T, IDX) sink += (uint32_t)dc_decode(&dronecan_schema, IDX, DC_PART_MESSAGE, buf, (size_t)n, &d, true)
#define DTYPE(T) struct T
#elif VARIANT == 1    /* fast path */
#define ENC(T, IDX) n = dc_encode_##T(&m, buf, true)
#define DEC(T, IDX) sink += (uint32_t)dc_decode_##T(buf, (size_t)n, &d, true)
#define DTYPE(T) struct T
#elif VARIANT == 2    /* fast path, view decode */
#define ENC(T, IDX) n = dc_encode_##T(&m, buf, true)
#define DEC(T, IDX) sink += (uint32_t)dc_view_##T(buf, (size_t)n, &d, true)
#define DTYPE(T) struct T##_view
#else                 /* dsdlc + libcanard */
#define ENC(T, IDX) n = (int32_t)T##_encode(&m, buf, true)
#define DEC(T, IDX) { CanardRxTransfer x; memset(&x, 0, sizeof x); x.payload_head = buf; x.payload_len = (uint16_t)n; \
                      x.tao = true; sink += T##_decode(&x, &d); }
#define DTYPE(T) struct T
#endif
#define BENCH(T, IDX, SETUP) { static struct T m; static DTYPE(T) d; memset(&m, 0, sizeof m); SETUP \
    int32_t n = 0; double be = 1e9, bd = 1e9; \
    for (int r = 0; r < R; r++) { \
        double t0 = now(); for (int i = 0; i < N; i++) { ENC(T, IDX); sink += (uint32_t)n; } \
        double t1 = now(); for (int i = 0; i < N; i++) { DEC(T, IDX); } double t2 = now(); \
        if (t1 - t0 < be) be = t1 - t0; \
        if (t2 - t1 < bd) bd = t2 - t1; } \
    printf("%%s %%d %%.1f %%.1f\n", #T, (int)n, be / N * 1e9, bd / N * 1e9); }
int main(void) {
%(cases)s
    return 0;
}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
    ap.add_argument('--cflags', default='-O2')
    ap.add_argument('--iterations', type=int, default=1000000)
    ap.add_argument('--runs', type=int, default=7)
    args = ap.parse_args()
    if not os.path.isdir(DSDLC):
        sys.exit('run conformance/run.py first')
    ns = dsdl.load([os.path.join(UP, 'DSDL', 'uavcan')])
    tmp = tempfile.mkdtemp(prefix='dc_speed_')
    # One build for every sfwa variant: struct and view decode, generated encode, interpreter.
    cfg = config.Config('full', 'both', False, {n: config.parse_spec('all') for n in TYPES})
    plan = config.Plan(ns, cfg)
    gen = os.path.join(tmp, 'gen')
    header, source = cgen.generate(ns, plan)
    cgen.write(gen, header, source)
    cases = '\n'.join('    BENCH(%s, DC_TYPE_%s, %s)' % (t, t.upper(), setup) for t, _, setup in CASES)
    includes = '\n'.join('#include <%s.h>' % n for n in TYPES)
    with open(os.path.join(tmp, 'bench.c'), 'w') as f:
        f.write(BENCH % {'dsdlc_includes': includes, 'n': args.iterations, 'runs': args.runs, 'cases': cases})
    flags = args.cflags.split() + ['-std=c11', '-w']
    results = {}
    for v, name in enumerate(VARIANTS):
        exe = os.path.join(tmp, name)
        if name == 'dsdlc':
            srcs = [os.path.join(CANARD, 'canard.c')] + [os.path.join(DSDLC, 'src', n + '.c') for n in DSDLC_SOURCES]
            cmd = [args.cc] + flags + ['-DVARIANT=3', '-DCANARD_ENABLE_CANFD=1', '-I' + os.path.join(DSDLC, 'include'),
                                       '-I' + CANARD, os.path.join(tmp, 'bench.c')] + srcs
        else:
            cmd = [args.cc] + flags + ['-DVARIANT=%d' % v, '-DUSE_SFWA', '-I' + gen, os.path.join(tmp, 'bench.c'),
                                       os.path.join(gen, 'dronecan.c')]
        subprocess.check_call(cmd + ['-o', exe])
        for line in subprocess.check_output([exe]).decode().splitlines():
            t, n, enc, dec = line.split()
            results[(name, t)] = (int(n), float(enc), float(dec))
    print('Host encode / decode time per message, best of %d runs of %d (%s %s, TAO on).\n'
          % (args.runs, args.iterations, os.path.basename(args.cc), args.cflags))
    print('| Message | Bytes | Interpreter | Fast path | Fast path, view decode | dsdlc + libcanard |')
    print('| --- | --- | --- | --- | --- | --- |')
    for t, label, _ in CASES:
        sizes = {results[(v, t)][0] for v in VARIANTS}
        assert len(sizes) == 1, (t, sizes)
        cells = ['%.0f / %.0f ns' % results[(v, t)][1:] for v in VARIANTS]
        print('| %s | %d | %s |' % (label, sizes.pop(), ' | '.join(cells)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
