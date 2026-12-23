#!/usr/bin/env python3
"""Encode/decode speed: interpreter, fast path, fast-path views, and dsdlc + libcanard.

Usage: measure_speed.py [--target host|cortex-m4|cortex-m7] [--cc CC] [--cflags FLAGS]
                        [--iterations N] [--runs R] [--toolchain DIR] [--qemu PATH]

Encodes and decodes four messages in a loop with classic-CAN TAO on, and prints a Markdown
table.  The library and the benchmark are separate translation units with no LTO, as they
would be in firmware.  Needs the conformance build (for dsdlc output and libcanard sources).

On host (--target host), reports wall-clock ns per message (best of R runs).
On Cortex-M (--target cortex-m4|cortex-m7), cross-compiles with arm-none-eabi-gcc and runs
under QEMU MPS2 with -icount shift=0, reporting executed Thumb-2 instructions per message
measured via the 25 MHz CMSDK Timer0 (1 tick = 40 instructions).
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

TARGETS = {
    'cortex-m4': {
        'label': 'Cortex-M4',
        'machine': 'mps2-an386',
        'cpu': 'cortex-m4',
        'arch_flags': ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard'],
    },
    'cortex-m7': {
        'label': 'Cortex-M7',
        'machine': 'mps2-an500',
        'cpu': 'cortex-m7',
        'arch_flags': ['-mcpu=cortex-m7', '-mthumb', '-mfpu=fpv5-d16', '-mfloat-abi=hard'],
    },
}

MPS2_LD = r'''
MEMORY {
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 4M
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 4M
}
SECTIONS {
  .text : { KEEP(*(.isr_vector)) *(.text*) *(.rodata*) } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  _etext = .;
  .data : AT(_etext) { _sdata = .; *(.data*) _edata = .; } > RAM
  .bss : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
  _estack = ORIGIN(RAM) + LENGTH(RAM);
}
'''

BENCH_HOST = r'''
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 199309L   /* clock_gettime under -std=c11 */
#endif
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

BENCH_CORTEXM = r'''
#include <stdint.h>
#include <string.h>
#if defined(USE_SFWA)
#include "dronecan.h"
#else
#include <canard.h>
%(dsdlc_includes)s
#endif

extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
int main(void);

static void sh_puts(const char* s) {
    register uint32_t r0 __asm__("r0") = 0x04U; /* SYS_WRITE0 */
    register uint32_t r1 __asm__("r1") = (uint32_t)s;
    __asm__ volatile ("bkpt 0xab" : : "r"(r0), "r"(r1) : "memory");
}

static void sh_put_u32(uint32_t v) {
    char tmp[16], buf[16];
    int n = 0, p = 0;
    if (v == 0U) tmp[n++] = '0';
    else while (v != 0U) { tmp[n++] = (char)('0' + (v %% 10U)); v /= 10U; }
    while (n > 0) buf[p++] = tmp[--n];
    buf[p] = '\0';
    sh_puts(buf);
}

static void reset_handler(void) {
    /* Enable FPU CP10/CP11 (Cortex-M4F / Cortex-M7F). */
    *(volatile uint32_t*)0xE000ED88U |= (0xFU << 20);
    __asm__ volatile ("dsb; isb" : : : "memory");
    uint32_t* src = &_etext;
    uint32_t* dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0U;
    (void)main();
    register uint32_t r0 __asm__("r0") = 0x18U;      /* SYS_EXIT */
    register uint32_t r1 __asm__("r1") = 0x20026U;   /* ADP_Stopped_ApplicationExit */
    __asm__ volatile ("bkpt 0xab" : : "r"(r0), "r"(r1) : "memory");
    for (;;) {}
}

__attribute__((section(".isr_vector"), used))
const uint32_t isr_vectors[16] = {
    (uint32_t)&_estack,
    (uint32_t)reset_handler,
};

/* CMSDK Timer0 at 0x40000000 on ARM MPS2 (25 MHz: 40 instructions per tick under -icount shift=0). */
#define TMR0_CTRL (*(volatile uint32_t*)0x40000000U)
#define TMR0_VAL  (*(volatile uint32_t*)0x40000004U)
#define TMR0_RLD  (*(volatile uint32_t*)0x40000008U)

static uint8_t buf[1024];
volatile uint32_t sink;
#define N %(n)d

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

/* Outputs: "<type> <wire_bytes> <enc_ticks> <dec_ticks>" where 1 tick = 40 executed instructions. */
#define BENCH(T, IDX, SETUP) { static struct T m; static DTYPE(T) d; memset(&m, 0, sizeof m); SETUP \
    int32_t n = 0; \
    ENC(T, IDX); DEC(T, IDX); /* warm up */ \
    uint32_t t0 = TMR0_VAL; for (int i = 0; i < N; i++) { ENC(T, IDX); sink += (uint32_t)n; } \
    uint32_t t1 = TMR0_VAL; for (int i = 0; i < N; i++) { DEC(T, IDX); } uint32_t t2 = TMR0_VAL; \
    sh_puts(#T " "); sh_put_u32((uint32_t)n); sh_puts(" "); \
    sh_put_u32(t0 - t1); sh_puts(" "); sh_put_u32(t1 - t2); sh_puts("\n"); }

int main(void) {
    TMR0_RLD = 0xFFFFFFFFU;
    TMR0_VAL = 0xFFFFFFFFU;
    TMR0_CTRL = 1U;
%(cases)s
    return 0;
}
'''


def find_tool(name, search_dir):
    return shutil.which(name, path=search_dir) or shutil.which(name)


def run_host(args, tmp, gen, cases, includes):
    with open(os.path.join(tmp, 'bench.c'), 'w') as f:
        f.write(BENCH_HOST % {'dsdlc_includes': includes, 'n': args.iterations, 'runs': args.runs, 'cases': cases})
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


def run_cortexm(args, tmp, gen, cases, includes):
    spec = TARGETS[args.target]
    gcc = find_tool('arm-none-eabi-gcc', args.toolchain)
    qemu = args.qemu if (args.qemu and os.path.isfile(args.qemu)) else find_tool('qemu-system-arm', args.qemu_dir)
    if not gcc:
        sys.exit('arm-none-eabi-gcc not found')
    if not qemu:
        sys.exit('qemu-system-arm not found')

    ld_path = os.path.join(tmp, 'mps2.ld')
    with open(ld_path, 'w') as f:
        f.write(MPS2_LD)
    with open(os.path.join(tmp, 'bench.c'), 'w') as f:
        f.write(BENCH_CORTEXM % {'dsdlc_includes': includes, 'n': args.iterations, 'cases': cases})

    flags = (spec['arch_flags'] + args.cflags.split() +
             ['-std=c11', '-w', '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
              '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs', '-T', ld_path])
    results = {}
    for v, name in enumerate(VARIANTS):
        elf = os.path.join(tmp, name + '.elf')
        if name == 'dsdlc':
            srcs = [os.path.join(CANARD, 'canard.c')] + [os.path.join(DSDLC, 'src', n + '.c') for n in DSDLC_SOURCES]
            cmd = [gcc] + flags + ['-DVARIANT=3', '-DCANARD_ENABLE_CANFD=1', '-I' + os.path.join(DSDLC, 'include'),
                                   '-I' + CANARD, os.path.join(tmp, 'bench.c')] + srcs
        else:
            cmd = [gcc] + flags + ['-DVARIANT=%d' % v, '-DUSE_SFWA', '-I' + gen, os.path.join(tmp, 'bench.c'),
                                   os.path.join(gen, 'dronecan.c')]
        subprocess.check_call(cmd + ['-o', elf], stderr=subprocess.DEVNULL)
        out = subprocess.check_output([
            qemu, '-M', spec['machine'], '-cpu', spec['cpu'], '-nographic',
            '-icount', 'shift=0,align=off',
            '-semihosting-config', 'enable=on,target=native',
            '-kernel', elf,
        ], stderr=subprocess.STDOUT).decode()
        for line in out.splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[0].startswith('uavcan_'):
                t, n, enc_ticks, dec_ticks = parts
                # 1 tick at 25 MHz under -icount shift=0 = 40 executed instructions.
                enc_insns = int(enc_ticks) * 40.0 / args.iterations
                dec_insns = int(dec_ticks) * 40.0 / args.iterations
                results[(name, t)] = (int(n), enc_insns, dec_insns)

    print('%s encode / decode executed instructions per message (%s %s %s, QEMU %s -icount shift=0, %d iterations, TAO on).\n'
          % (spec['label'], os.path.basename(gcc), ' '.join(spec['arch_flags']), args.cflags, spec['machine'],
             args.iterations))
    print('| Message | Bytes | Interpreter | Fast path | Fast path, view decode | dsdlc + libcanard |')
    print('| --- | --- | --- | --- | --- | --- |')
    for t, label, _ in CASES:
        sizes = {results[(v, t)][0] for v in VARIANTS}
        assert len(sizes) == 1, (t, sizes)
        cells = ['%.0f / %.0f insns' % results[(v, t)][1:] for v in VARIANTS]
        print('| %s | %d | %s |' % (label, sizes.pop(), ' | '.join(cells)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', choices=('host', 'cortex-m4', 'cortex-m7'), default='host')
    ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
    ap.add_argument('--cflags', default=None, help='compiler flags (default: -O2 on host, -Os on Cortex-M)')
    ap.add_argument('--iterations', type=int, default=None, help='iterations per run (default: 1000000 host, 4000 Cortex-M)')
    ap.add_argument('--runs', type=int, default=7)
    ap.add_argument('--toolchain', default=os.path.join(ROOT, '..', 'toolchains',
                                                         'arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi', 'bin'))
    ap.add_argument('--qemu', default=None, help='path to qemu-system-arm binary')
    ap.add_argument('--qemu-dir', default=os.path.join(ROOT, '..', '.toolchains', 'qemu-arm', 'bin'))
    args = ap.parse_args()
    if args.cflags is None:
        args.cflags = '-O2' if args.target == 'host' else '-Os'
    if args.iterations is None:
        args.iterations = 1000000 if args.target == 'host' else 4000
    if not os.path.isdir(DSDLC):
        sys.exit('run conformance/run.py first')

    ns = dsdl.load([os.path.join(UP, 'DSDL', 'uavcan')])
    tmp = tempfile.mkdtemp(prefix='dc_speed_')
    try:
        cfg = config.Config('full', 'both', False, {n: config.parse_spec('all') for n in TYPES})
        plan = config.Plan(ns, cfg)
        gen = os.path.join(tmp, 'gen')
        header, source = cgen.generate(ns, plan)
        cgen.write(gen, header, source)
        cases = '\n'.join('    BENCH(%s, DC_TYPE_%s, %s)' % (t, t.upper(), setup) for t, _, setup in CASES)
        includes = '\n'.join('#include <%s.h>' % n for n in TYPES)
        if args.target == 'host':
            run_host(args, tmp, gen, cases, includes)
        else:
            run_cortexm(args, tmp, gen, cases, includes)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
