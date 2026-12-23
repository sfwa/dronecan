#!/usr/bin/env python3
"""End-to-end TX and RX throughput for the libcanard compatibility API:
sfwa-dronecan (--dsdlc --canard-shim) vs. stock libcanard + dronecan_dsdlc.

Usage: measure_shim.py [--cc CC] [--cflags FLAGS] [--iterations N] [--runs R]

Compiles the identical C benchmark against both libraries using ArduPilot AP_Periph's
compile-time configurations:
  classic (MatekL431-Periph): CANARD_ENABLE_TAO_OPTION=1, CANARD_ENABLE_DEADLINE=1,
                              CANARD_IFACE_ALL=1, 4,000-byte arena, TAO on
  canfd   (CubeOrange-periph): CANARD_ENABLE_CANFD=1, CANARD_ENABLE_DEADLINE=1,
                              CANARD_MULTI_IFACE=1, CANARD_IFACE_ALL=3, 16,000-byte arena, TAO off

TX measures encode -> canardBroadcastObj -> drain canardPeekTxQueue/canardPopTxQueue.
RX measures canardHandleRxFrame across all frames -> callback X_decode.
Library and benchmark are separate translation units with no LTO.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream')
DSDLC = os.path.join(ROOT, 'conformance', 'build', 'dsdlc_generated')
CANARD = os.path.join(UP, 'libcanard')

CASES = [
    ('uavcan_protocol_NodeStatus', 'UAVCAN_PROTOCOL_NODESTATUS', 'NodeStatus',
     'm.uptime_sec = 1234; m.health = 0; m.mode = 0;'),
    ('uavcan_equipment_esc_RawCommand', 'UAVCAN_EQUIPMENT_ESC_RAWCOMMAND', 'esc.RawCommand (8 items)',
     'm.cmd.len = 8; for (int k = 0; k < 8; k++) m.cmd.data[k] = (int16_t)(k * 100);'),
    ('uavcan_equipment_gnss_Fix2', 'UAVCAN_EQUIPMENT_GNSS_FIX2', 'gnss.Fix2',
     'm.latitude_deg_1e8 = 1; m.longitude_deg_1e8 = 2; m.covariance.len = 6;'),
    ('uavcan_protocol_debug_LogMessage', 'UAVCAN_PROTOCOL_DEBUG_LOGMESSAGE', 'LogMessage (90 chars)',
     'm.text.len = 90; for (int k = 0; k < 90; k++) m.text.data[k] = (uint8_t)(\'A\' + (k % 26));'),
]
TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.equipment.esc.RawCommand',
         'uavcan.equipment.gnss.Fix2', 'uavcan.protocol.debug.LogMessage']
DSDLC_SOURCES = TYPES + ['uavcan.Timestamp', 'uavcan.equipment.gnss.ECEFPositionVelocity',
                         'uavcan.protocol.debug.LogLevel']

PROFILES = [
    ('classic', 'MatekL431-Periph (classic CAN)', 'classic', 4000, 0,
     ['-DCANARD_ENABLE_TAO_OPTION=1', '-DCANARD_ENABLE_DEADLINE=1', '-DCANARD_IFACE_ALL=1']),
    ('canfd', 'CubeOrange-periph (CAN FD)', 'both', 16000, 1,
     ['-DCANARD_ENABLE_CANFD=1', '-DCANARD_ENABLE_DEADLINE=1', '-DCANARD_MULTI_IFACE=1', '-DCANARD_IFACE_ALL=3']),
]

BENCH = r'''
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 199309L   /* clock_gettime under -std=c11 */
#endif
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <canard.h>
%(includes)s

static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

#define N %(n)d
#define R %(runs)d
#define POOL_SIZE %(pool_size)d
#define USE_FD %(use_fd)d

static uint8_t tx_pool[POOL_SIZE];
static uint8_t rx_pool[POOL_SIZE];
static uint8_t enc_buf[1024];
static CanardInstance tx_ins;
static CanardInstance rx_ins;

static uint64_t g_accept_sig;
static uint16_t g_accept_id;
static int g_rx_kind;
static uint32_t g_delivered;
static uint32_t g_decode_err;
volatile uint32_t sink;

static struct uavcan_protocol_NodeStatus rx_ns;
static struct uavcan_equipment_esc_RawCommand rx_esc;
static struct uavcan_equipment_gnss_Fix2 rx_gnss;
static struct uavcan_protocol_debug_LogMessage rx_log;

static bool should_accept(const CanardInstance* ins, uint64_t* out_sig, uint16_t dtid,
                          CanardTransferType tt, uint8_t src) {
    (void)ins; (void)src;
    if (tt != CanardTransferTypeBroadcast || dtid != g_accept_id) return false;
    *out_sig = g_accept_sig;
    return true;
}

static void on_rx(CanardInstance* ins, CanardRxTransfer* transfer) {
    (void)ins;
    bool err = true;
    switch (g_rx_kind) {
    case 0: err = uavcan_protocol_NodeStatus_decode(transfer, &rx_ns); sink += rx_ns.uptime_sec; break;
    case 1: err = uavcan_equipment_esc_RawCommand_decode(transfer, &rx_esc); sink += rx_esc.cmd.len; break;
    case 2: err = uavcan_equipment_gnss_Fix2_decode(transfer, &rx_gnss); sink += rx_gnss.covariance.len; break;
    case 3: err = uavcan_protocol_debug_LogMessage_decode(transfer, &rx_log); sink += rx_log.text.len; break;
    default: break;
    }
    if (err) g_decode_err++;
    else g_delivered++;
}

static void run_case(int kind, const char* name, uint16_t dtid, uint64_t sig,
                     uint32_t (*enc_fn)(void*, uint8_t*, bool), void* msg) {
    const bool tao = USE_FD ? false : true;
    canardInit(&tx_ins, tx_pool, sizeof tx_pool, NULL, NULL, NULL);
    canardSetLocalNodeID(&tx_ins, 42);
    canardInit(&rx_ins, rx_pool, sizeof rx_pool, on_rx, should_accept, NULL);
    canardSetLocalNodeID(&rx_ins, 10);

    g_accept_id = dtid;
    g_accept_sig = sig;
    g_rx_kind = kind;

    /* Pre-record 32 sequential transfers (TID 0..31) for the RX benchmark so every
     * iteration passes transfer-ID deduplication without hitting the 2-second timeout. */
    CanardCANFrame seq[32][32];
    int seq_len[32];
    uint8_t tid = 0;
    uint32_t wire_len = 0;
    for (int s = 0; s < 32; s++) {
        wire_len = enc_fn(msg, enc_buf, tao);
        CanardTxTransfer tx;
        canardInitTxTransfer(&tx);
        tx.transfer_type = CanardTransferTypeBroadcast;
        tx.data_type_signature = sig;
        tx.data_type_id = dtid;
        tx.inout_transfer_id = &tid;
        tx.priority = 16;
        tx.payload = enc_buf;
        tx.payload_len = (uint16_t)wire_len;
        tx.deadline_usec = 10000000ULL;
#if CANARD_MULTI_IFACE
        tx.iface_mask = 1;
#endif
#if CANARD_ENABLE_CANFD
        tx.canfd = (USE_FD != 0);
#endif
        int16_t nf = canardBroadcastObj(&tx_ins, &tx);
        if (nf <= 0 || nf > 32) { fprintf(stderr, "tx fail %%s: %%d\n", name, nf); exit(2); }
        int cnt = 0;
        const CanardCANFrame* f;
        while ((f = canardPeekTxQueue(&tx_ins)) != NULL) {
            seq[s][cnt] = *f;
#if CANARD_MULTI_IFACE
            seq[s][cnt].iface_id = 0;
#endif
            cnt++;
            canardPopTxQueue(&tx_ins);
        }
        seq_len[s] = cnt;
    }

    /* Warm up RX session and verify correctness. */
    g_delivered = 0;
    g_decode_err = 0;
    uint64_t ts = 1000;
    for (int s = 0; s < 32; s++) {
        for (int k = 0; k < seq_len[s]; k++) {
            int16_t r = canardHandleRxFrame(&rx_ins, &seq[s][k], ts);
            if (r < 0) { fprintf(stderr, "rx fail %%s: %%d\n", name, r); exit(3); }
        }
        ts += 1000;
    }
    if (g_delivered != 32 || g_decode_err != 0) {
        fprintf(stderr, "verify fail %%s: delivered=%%u err=%%u\n", name, g_delivered, g_decode_err);
        exit(4);
    }

    double best_tx = 1e9, best_rx = 1e9;
    for (int r = 0; r < R; r++) {
        uint8_t tx_tid = 0;
        uint64_t t_now = 1000;
        double t0 = now();
        for (int i = 0; i < N; i++) {
            uint32_t len = enc_fn(msg, enc_buf, tao);
            CanardTxTransfer tx;
            canardInitTxTransfer(&tx);
            tx.transfer_type = CanardTransferTypeBroadcast;
            tx.data_type_signature = sig;
            tx.data_type_id = dtid;
            tx.inout_transfer_id = &tx_tid;
            tx.priority = 16;
            tx.payload = enc_buf;
            tx.payload_len = (uint16_t)len;
            tx.deadline_usec = t_now + 1000000ULL;
#if CANARD_MULTI_IFACE
            tx.iface_mask = 1;
#endif
#if CANARD_ENABLE_CANFD
            tx.canfd = (USE_FD != 0);
#endif
            int16_t nf = canardBroadcastObj(&tx_ins, &tx);
            sink += (uint32_t)nf;
            const CanardCANFrame* f;
            while ((f = canardPeekTxQueue(&tx_ins)) != NULL) {
                sink += f->id + f->data_len;
                canardPopTxQueue(&tx_ins);
            }
            t_now += 1000;
        }
        double t1 = now();

        g_delivered = 0;
        g_decode_err = 0;
        double t2 = now();
        for (int i = 0; i < N; i++) {
            int s = i & 31;
            int cnt = seq_len[s];
            for (int k = 0; k < cnt; k++) {
                (void)canardHandleRxFrame(&rx_ins, &seq[s][k], ts);
            }
            ts += 1000;
        }
        double t3 = now();
        if (g_delivered != (uint32_t)N || g_decode_err != 0) {
            fprintf(stderr, "rx count mismatch %%s: %%u/%%d err=%%u\n", name, g_delivered, N, g_decode_err);
            exit(5);
        }
        if (t1 - t0 < best_tx) best_tx = t1 - t0;
        if (t3 - t2 < best_rx) best_rx = t3 - t2;
    }
    printf("%%s %%u %%d %%.1f %%.1f\n", name, wire_len, seq_len[0], best_tx / N * 1e9, best_rx / N * 1e9);
}

%(wrappers)s

int main(void) {
%(calls)s
    return 0;
}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
    ap.add_argument('--cflags', default='-O2')
    ap.add_argument('--iterations', type=int, default=200000)
    ap.add_argument('--runs', type=int, default=7)
    args = ap.parse_args()
    if not os.path.isdir(DSDLC):
        sys.exit('run conformance/run.py first')

    ns = dsdl.load([os.path.join(UP, 'DSDL', 'uavcan')])
    tmp = tempfile.mkdtemp(prefix='dc_shim_speed_')
    try:
        includes = '\n'.join('#include <%s.h>' % n for n in TYPES)
        wrappers = '\n'.join(
            'static uint32_t enc_%s(void* p, uint8_t* b, bool tao) { return %s_encode((struct %s*)p, b, tao); }'
            % (c, c, c)
            for c, _, _, _ in CASES
        )
        calls = []
        for idx, (c, macro, _, setup) in enumerate(CASES):
            calls.append(
                '    { static struct %s m; memset(&m, 0, sizeof m); %s '
                'run_case(%d, "%s", %s_ID, %s_SIGNATURE, enc_%s, &m); }'
                % (c, setup, idx, c, macro, macro, c)
            )

        print('End-to-end libcanard API throughput (TX / RX ns per message, best of %d runs of %d, %s %s).\n'
              % (args.runs, args.iterations, os.path.basename(args.cc), args.cflags))

        for pname, plabel, frame_mode, pool_size, use_fd, defines in PROFILES:
            pdir = os.path.join(tmp, pname)
            os.makedirs(pdir)
            bench_c = os.path.join(pdir, 'bench.c')
            with open(bench_c, 'w') as f:
                f.write(BENCH % {
                    'includes': includes,
                    'wrappers': wrappers,
                    'calls': '\n'.join(calls),
                    'n': args.iterations,
                    'runs': args.runs,
                    'pool_size': pool_size,
                    'use_fd': use_fd,
                })

            # Generate sfwa-dronecan --dsdlc --canard-shim
            sfwa_dir = os.path.join(pdir, 'sfwa')
            cfg = config.Config('full', frame_mode, False, {n: config.parse_spec('both') for n in TYPES},
                                dsdlc=True, canard_shim=True, reflective=False)
            plan = config.Plan(ns, cfg)
            header, source = cgen.generate(ns, plan)
            cgen.write(sfwa_dir, header, source, cgen.dsdlc_headers(plan))

            flags = args.cflags.split() + ['-std=c11', '-w'] + defines
            res = {}
            for impl in ('stock', 'sfwa'):
                exe = os.path.join(pdir, 'bench_' + impl)
                if impl == 'stock':
                    srcs = [os.path.join(CANARD, 'canard.c')] + [
                        os.path.join(DSDLC, 'src', n + '.c') for n in DSDLC_SOURCES
                    ]
                    cmd = [args.cc] + flags + ['-I' + os.path.join(DSDLC, 'include'), '-I' + CANARD, bench_c] + srcs
                else:
                    cmd = [args.cc] + flags + ['-I' + sfwa_dir, bench_c, os.path.join(sfwa_dir, 'dronecan.c')]
                subprocess.check_call(cmd + ['-o', exe])
                for line in subprocess.check_output([exe]).decode().splitlines():
                    t, wlen, nf, tx_ns, rx_ns = line.split()
                    res[(impl, t)] = (int(wlen), int(nf), float(tx_ns), float(rx_ns))

            print('### %s\n' % plabel)
            print('| Message | Bytes / frames | `dsdlc` + `libcanard` (TX / RX) | `sfwa-dronecan` shim (TX / RX) | Speedup (TX / RX) |')
            print('| --- | --- | ---: | ---: | ---: |')
            for c, _, label, _ in CASES:
                sw, snf, stx, srx = res[('stock', c)]
                fw, fnf, ftx, frx = res[('sfwa', c)]
                assert (sw, snf) == (fw, fnf), (c, sw, snf, fw, fnf)
                print('| %s | %d B / %d | %.0f / %.0f ns | %.0f / %.0f ns | %.2fx / %.2fx |'
                      % (label, sw, snf, stx, srx, ftx, frx, stx / ftx, srx / frx))
            print()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
