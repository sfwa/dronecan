#!/usr/bin/env python3
"""Estimated Cortex-M4F and Cortex-M7 cycles for the codecs, the transport and the libcanard shim.

Usage: measure_cycles.py [--profile cortex-m4f ...] [--cflags FLAGS] [--mcu-bench DIR]
                         [--json FILE] [--baseline FILE]

Runs real ELFs under sfwa/mcu-bench (https://github.com/sfwa/mcu-bench), which counts executed
instructions in QEMU and models each one's cycles, pipeline stalls, branches and, on the M7,
dual issue.  Flash wait states and cache misses are not modelled.

  codec   dc_encode_X / dc_decode_X, generated code and interpreter, classic CAN
  node    encode + dc_publish + drain the queue (TX); dc_rx_frame per frame + decode (RX)
  shim    the same through the libcanard API, configured as measure_shim.py configures AP_Periph

Each figure is cycles per message.  --json saves a run; --baseline prints the change from a
saved one.  Needs arm-none-eabi-gcc, mcu-bench (installed, or --mcu-bench naming a checkout) and
the conformance build (for the DSDL).
"""

import argparse
import concurrent.futures
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

DSDL = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL', 'uavcan')

# (C name, macro prefix, label, setup statements)
CASES = [
    ('uavcan_protocol_NodeStatus', 'UAVCAN_PROTOCOL_NODESTATUS', 'NodeStatus', 'm.uptime_sec = 1234;'),
    ('uavcan_equipment_esc_RawCommand', 'UAVCAN_EQUIPMENT_ESC_RAWCOMMAND', 'esc.RawCommand',
     'm.cmd.len = 8; for (int k = 0; k < 8; k++) m.cmd.data[k] = (int16_t)(k * 100);'),
    ('uavcan_equipment_gnss_Fix2', 'UAVCAN_EQUIPMENT_GNSS_FIX2', 'gnss.Fix2',
     'm.latitude_deg_1e8 = 1; m.longitude_deg_1e8 = 2; m.covariance.len = 6;'
     ' for (int k = 0; k < 6; k++) m.covariance.data[k] = 0.25f * (float)k;'),
    ('uavcan_protocol_debug_LogMessage', 'UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE', 'LogMessage',
     "m.text.len = 90; for (int k = 0; k < 90; k++) m.text.data[k] = (uint8_t)('A' + (k % 26));"),
]
TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.equipment.esc.RawCommand', 'uavcan.equipment.gnss.Fix2',
         'uavcan.protocol.debug.LogMessage']
ITERATIONS = 64          # two full transfer ID cycles; the model is deterministic

CODEC = r'''
#include "dronecan.h"
#include "mcu_bench.h"
static uint8_t buf[1024];
volatile uint32_t sink;
#define BENCH(T, IDX, LABEL, SETUP) { static struct T m; static struct T d; SETUP \
    int32_t n = 0; \
    MCU_BENCH_RUN(LABEL "/generated/encode", ITER, { n = dc_encode_##T(&m, buf, true); sink += (uint32_t)n; }); \
    MCU_BENCH_RUN(LABEL "/generated/decode", ITER, { sink += (uint32_t)dc_decode_##T(buf, (size_t)n, &d, true); }); \
    MCU_BENCH_RUN(LABEL "/interpreter/encode", ITER, { \
        sink += (uint32_t)dc_encode(&dronecan_schema, IDX, DC_PART_MESSAGE, &m, buf, sizeof buf, true); }); \
    MCU_BENCH_RUN(LABEL "/interpreter/decode", ITER, { \
        sink += (uint32_t)dc_decode(&dronecan_schema, IDX, DC_PART_MESSAGE, buf, (size_t)n, &d, true); }); }
int main(void) {
%(calls)s
    return 0;
}
'''

NODE = r'''
#include <string.h>
#include "dronecan.h"
#include "mcu_bench.h"
volatile uint32_t sink;
static uint32_t delivered;
#define HANDLER(T) static void on_##T(dc_node_t* n, const dc_transfer_t* t, void* u) { static struct T d; (void)n; (void)u; \
    if (dc_decode_##T(t->payload, t->length, &d, !t->canfd) >= 0) { delivered++; } }
%(handlers)s
static const dc_subscription_t subs[] = {
%(subs)s
};
static _Alignas(8) uint8_t tx_arena[4096], rx_arena[8192];
static dc_node_t txn, rxn;
static uint8_t buf[1024];
static dc_frame_t seq[32][32];
static int count[32];

#define BENCH(T, M, LABEL, SETUP) { static struct T m; SETUP \
    uint64_t now = 1000; \
    start(); \
    for (int s = 0; s < 32; s++) { \
        int32_t len = dc_encode_##T(&m, buf, !USE_FD); \
        if (dc_publish(&txn, M##_ID, M##_CRC_SEED, 16, buf, (uint16_t)len, now) <= 0) return 2; \
        const dc_frame_t* f; count[s] = 0; \
        while ((f = dc_tx_peek(&txn, 0, now)) != NULL) { seq[s][count[s]] = *f; seq[s][count[s]++].iface = 0; dc_tx_pop(&txn, 0); } \
    } \
    MCU_BENCH_RUN(LABEL "/tx", ITER, { \
        int32_t len = dc_encode_##T(&m, buf, !USE_FD); \
        (void)dc_publish(&txn, M##_ID, M##_CRC_SEED, 16, buf, (uint16_t)len, now); \
        const dc_frame_t* f; \
        while ((f = dc_tx_peek(&txn, 0, now)) != NULL) { sink += f->id + f->len; dc_tx_pop(&txn, 0); } \
        now += 1000; }); \
    for (int k = 0; k < 32; k++) for (int j = 0; j < count[k]; j++) (void)dc_rx_frame(&rxn, &seq[k][j], now); \
    delivered = 0; \
    MCU_BENCH_RUN(LABEL "/rx", ITER, { const int k = mcu_bench_i_ & 31; \
        for (int j = 0; j < count[k]; j++) (void)dc_rx_frame(&rxn, &seq[k][j], now); \
        now += 1000; }); \
    if (delivered != ITER) return 3; }

static int start(void) {
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = 42; c.tx_capacity = 24; c.tid_slots = 4; c.fd = USE_FD;
    if (dc_node_init(&txn, &c, tx_arena, sizeof tx_arena) != DC_OK) return 1;
    c.node_id = 10; c.subscriptions = subs; c.subscription_count = 4;
    return dc_node_init(&rxn, &c, rx_arena, sizeof rx_arena);
}

int main(void) {
%(calls)s
    return 0;
}
'''

SHIM = r'''
#include <string.h>
#include <canard.h>
#include "mcu_bench.h"
%(includes)s
volatile uint32_t sink;
static _Alignas(8) uint8_t tx_pool[POOL], rx_pool[POOL];
static uint8_t buf[1024];
static CanardInstance tx_ins, rx_ins;
static uint64_t want_sig;
static uint16_t want_id;
static uint32_t delivered;
static CanardCANFrame seq[32][32];
static int count[32];

static bool accept(const CanardInstance* ins, uint64_t* sig, uint16_t id, CanardTransferType tt, uint8_t src) {
    (void)ins; (void)src;
    if (tt != CanardTransferTypeBroadcast || id != want_id) return false;
    *sig = want_sig;
    return true;
}
#define HANDLER(T) static void on_##T(CanardInstance* i, CanardRxTransfer* t) { static struct T d; (void)i; \
    if (!T##_decode(t, &d)) delivered++; }
%(handlers)s

static int send(uint8_t* tid, uint16_t id, uint64_t sig, uint32_t len) {
    CanardTxTransfer tx;
    canardInitTxTransfer(&tx);
    tx.transfer_type = CanardTransferTypeBroadcast;
    tx.data_type_signature = sig;
    tx.data_type_id = id;
    tx.inout_transfer_id = tid;
    tx.priority = 16;
    tx.payload = buf;
    tx.payload_len = (uint16_t)len;
    tx.deadline_usec = 10000000ULL;
#if CANARD_MULTI_IFACE
    tx.iface_mask = 1;
#endif
#if CANARD_ENABLE_CANFD
    tx.canfd = USE_FD;
#endif
    return canardBroadcastObj(&tx_ins, &tx);
}

#define BENCH(T, M, LABEL, SETUP) { static struct T m; SETUP \
    uint8_t tid = 0; uint64_t now = 1000; const CanardCANFrame* f; \
    canardInit(&tx_ins, tx_pool, sizeof tx_pool, NULL, NULL, NULL); canardSetLocalNodeID(&tx_ins, 42); \
    canardInit(&rx_ins, rx_pool, sizeof rx_pool, on_##T, accept, NULL); canardSetLocalNodeID(&rx_ins, 10); \
    want_id = M##_ID; want_sig = M##_SIGNATURE; \
    for (int s = 0; s < 32; s++) { \
        if (send(&tid, M##_ID, M##_SIGNATURE, T##_encode(&m, buf, !USE_FD)) <= 0) return 2; \
        count[s] = 0; \
        while ((f = canardPeekTxQueue(&tx_ins)) != NULL) { seq[s][count[s]] = *f; seq[s][count[s]++].iface_id = 0; canardPopTxQueue(&tx_ins); } \
    } \
    MCU_BENCH_RUN(LABEL "/tx", ITER, { \
        (void)send(&tid, M##_ID, M##_SIGNATURE, T##_encode(&m, buf, !USE_FD)); \
        while ((f = canardPeekTxQueue(&tx_ins)) != NULL) { sink += f->id + f->data_len; canardPopTxQueue(&tx_ins); } }); \
    for (int k = 0; k < 32; k++) for (int j = 0; j < count[k]; j++) (void)canardHandleRxFrame(&rx_ins, &seq[k][j], now); \
    delivered = 0; \
    MCU_BENCH_RUN(LABEL "/rx", ITER, { const int k = mcu_bench_i_ & 31; \
        for (int j = 0; j < count[k]; j++) (void)canardHandleRxFrame(&rx_ins, &seq[k][j], now); \
        now += 1000; }); \
    if (delivered != ITER) return 3; }

int main(void) {
%(calls)s
    return 0;
}
'''

SHIM_CLASSIC = ['CANARD_ENABLE_TAO_OPTION=1', 'CANARD_ENABLE_DEADLINE=1', 'CANARD_IFACE_ALL=1', 'POOL=4000', 'USE_FD=0']
SHIM_FD = ['CANARD_ENABLE_CANFD=1', 'CANARD_ENABLE_DEADLINE=1', 'CANARD_MULTI_IFACE=1', 'CANARD_IFACE_ALL=3',
           'POOL=16000', 'USE_FD=1']
# (scenario, frames, config options, defines, program)
SCENARIOS = [
    ('codec', 'classic', {}, [], CODEC),
    ('node classic', 'classic', {}, ['USE_FD=0'], NODE),
    ('node CAN FD', 'both', {}, ['USE_FD=1'], NODE),
    ('shim classic', 'classic', {'dsdlc': True, 'canard_shim': True}, SHIM_CLASSIC, SHIM),
    ('shim CAN FD', 'both', {'dsdlc': True, 'canard_shim': True}, SHIM_FD, SHIM),
]


def build_scenario(ns, tmp, scenario):
    """Generate one scenario's library and program; returns (name, directory, defines)."""
    name, frame, options, defines, program = scenario
    out = os.path.join(tmp, name.replace(' ', '_'))
    cfg = config.Config('full', frame, False, {n: config.parse_spec('both') for n in TYPES}, reflective=False, **options)
    plan = config.Plan(ns, cfg)
    header, source = cgen.generate(ns, plan)
    cgen.write(out, header, source, cgen.dsdlc_headers(plan) if options else None)
    calls = []
    for c, macro, label, setup in CASES:
        calls.append('    BENCH(%s, %s, "%s", %s)' % (c, 'DC_TYPE_' + macro if program is CODEC else macro, label, setup))
    text = program
    for key, value in (
            ('calls', '\n'.join(calls)),
            ('includes', '\n'.join('#include <%s.h>' % n for n in TYPES)),
            ('handlers', '\n'.join('HANDLER(%s)' % c for c, _, _, _ in CASES)),
            ('subs', '\n'.join('    DC_SUB(DC_XFER_%s, 2U, on_%s, NULL),' % (m, c) for c, m, _, _ in CASES))):
        text = text.replace('%(' + key + ')s', value)
    with open(os.path.join(out, 'bench.c'), 'w') as f:
        f.write(text)
    return name, out, defines + ['ITER=%dU' % ITERATIONS]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--profile', action='append', help='mcu-bench profile (default: cortex-m4f and cortex-m7-dp)')
    ap.add_argument('--cflags', default='-Os')
    ap.add_argument('--mcu-bench', default=None, help='sfwa/mcu-bench checkout, when it is not installed')
    ap.add_argument('--json', default=None, help='save the results')
    ap.add_argument('--baseline', default=None, help='results saved by --json to compare with')
    args = ap.parse_args()
    if args.mcu_bench:
        sys.path.insert(0, os.path.join(args.mcu_bench, 'python'))
    try:
        from mcu_bench.runner import compile_and_run
    except ImportError:
        sys.exit('mcu-bench not found: pip install sfwa-mcu-bench, or pass --mcu-bench DIR')
    if not os.path.isdir(DSDL):
        sys.exit('run conformance/run.py first')
    flags = args.cflags.split()
    opt = next((f for f in flags if f.startswith('-O')), '-Os')
    profiles = args.profile or ['cortex-m4f', 'cortex-m7-dp']
    baseline = {}
    if args.baseline:
        with open(args.baseline) as f:
            baseline = json.load(f)

    tmp = tempfile.mkdtemp(prefix='dc_cycles_')
    try:
        ns = dsdl.load([DSDL])
        built = [build_scenario(ns, tmp, s) for s in SCENARIOS]

        def run(job):
            profile, (name, out, defines) = job
            res = compile_and_run([os.path.join(out, 'bench.c'), os.path.join(out, 'dronecan.c')], profile_name=profile,
                                  include_dirs=[out], opt=opt, defines=defines,
                                  cflags=['-std=c11', '-w'] + [f for f in flags if f != opt],
                                  ldflags=['--specs=nano.specs'])
            if res.exit_code != 0:
                raise RuntimeError('%s on %s exited with %d' % (name, profile, res.exit_code))
            return [('%s|%s|%s' % (profile, name, r.name), r) for r in res.regions]

        jobs = [(p, b) for p in profiles for b in built]
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 2) - 1)) as pool:
            rows = [row for rows in pool.map(run, jobs) for row in rows]
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    results = {key: {'cycles': r.cycles_per_iter, 'min': r.cycles_min_per_iter, 'max': r.cycles_max_per_iter,
                     'insns': r.insns_per_iter} for key, r in rows}
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(results, f, indent=1, sort_keys=True)
    print('Estimated cycles per message (mcu-bench, arm-none-eabi-gcc %s).\n' % args.cflags)
    print('| CPU | Scenario | Message | Cycles | [Min..Max] | Instructions |%s'
          % (' Baseline | Change |' if baseline else ''))
    print('| --- | --- | --- | ---: | ---: | ---: |%s' % (' ---: | ---: |' if baseline else ''))
    for key, r in results.items():
        profile, scenario, region = key.split('|')
        line = '| %s | %s | %s | %.0f | %.0f..%.0f | %.0f |' % (profile, scenario, region, r['cycles'], r['min'], r['max'],
                                                                 r['insns'])
        if baseline:
            b = baseline.get(key)
            line += ' %.0f | %+.1f%% |' % (b['cycles'], 100.0 * (r['cycles'] / b['cycles'] - 1.0)) if b else ' - | - |'
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
