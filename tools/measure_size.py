#!/usr/bin/env python3
"""Measure flash cost on Cortex-M0 and Cortex-M4: sfwa-dronecan's interpreter and fast path
against dsdlc + libcanard.

Usage: measure_size.py [--toolchain DIR] [--preset small|periph | --types T ...]

Links a small program that encodes and decodes each type with --gc-sections, subtracts an
empty program, and prints a Markdown table.  The two sfwa-dronecan columns link the same
program (dc_encode_X / dc_decode_X for every part) and differ only in the configured codec.
Needs arm-none-eabi-gcc and the conformance build (for dsdlc output and libcanard sources).
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, config, dsdl, schema  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream')
DSDLC = os.path.join(ROOT, 'conformance', 'build', 'dsdlc_generated')
DEFAULT_TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.protocol.GetNodeInfo',
                 'uavcan.protocol.dynamic_node_id.Allocation', 'uavcan.equipment.esc.RawCommand',
                 'uavcan.equipment.esc.Status', 'uavcan.protocol.debug.LogMessage']
PERIPH_TYPES = DEFAULT_TYPES + [
    'uavcan.protocol.RestartNode', 'uavcan.protocol.param.GetSet', 'uavcan.protocol.file.Read',
    'uavcan.equipment.gnss.Fix2', 'uavcan.equipment.gnss.Auxiliary', 'uavcan.equipment.ahrs.MagneticFieldStrength2',
    'uavcan.equipment.air_data.StaticPressure', 'uavcan.equipment.air_data.StaticTemperature',
    'uavcan.equipment.power.BatteryInfo', 'uavcan.equipment.actuator.ArrayCommand', 'uavcan.equipment.actuator.Status',
    'uavcan.equipment.range_sensor.Measurement', 'uavcan.equipment.indication.LightsCommand',
    'uavcan.equipment.safety.ArmingStatus']
CPUS = {'Cortex-M0': ['-mcpu=cortex-m0', '-mthumb'], 'Cortex-M4': ['-mcpu=cortex-m4', '-mthumb']}
COMMON = ['-Os', '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections', '--specs=nano.specs',
          '--specs=nosys.specs', '-std=c11', '-w']


def parts(t):
    return [('request', 'DC_PART_REQUEST'), ('response', 'DC_PART_RESPONSE')] if t.kind == 'service' \
        else [('message', 'DC_PART_MESSAGE')]


def prefix(t, part):
    return t.full_name.replace('.', '_') + {'message': '', 'request': 'Request', 'response': 'Response'}[part]


def sfwa_main(types):
    lines = ['#include "dronecan.h"', 'static uint8_t buf[1024];', 'int main(void) {']
    for t in types:
        for part, _ in parts(t):
            p = prefix(t, part)
            lines.append('    { static struct %s m; int32_t n = dc_encode_%s(&m, buf, true);'
                         ' (void)dc_decode_%s(buf, (size_t)n, &m, true); }' % (p, p, p))
    lines += ['    return 0;', '}']
    return '\n'.join(lines) + '\n'


REFLECTIVE = [True]


def sfwa_build(ns, types, codec, out):
    cfg = config.Config('full', 'both', False, {t.full_name: config.parse_spec('both') for t in types},
                        {t.full_name: codec for t in types} if codec != 'fast' else None,
                        reflective=REFLECTIVE[0])
    header, source = cgen.generate(ns, config.Plan(ns, cfg))
    cgen.write(out, header, source)
    with open(os.path.join(out, 'main.c'), 'w') as f:
        f.write(sfwa_main(types))


def dsdlc_main(types):
    lines = ['#include <string.h>', '#include <canard.h>']
    for t in types:
        for part, _ in parts(t):
            suffix = {'message': '.h', 'request': '_req.h', 'response': '_res.h'}[part]
            lines.append('#include <%s%s>' % (t.full_name, suffix))
    lines += ['static uint8_t buf[1024];', 'int main(void) {']
    for t in types:
        for part, _ in parts(t):
            p = prefix(t, part)
            lines.append('    { static struct %s m; CanardRxTransfer x; memset(&x, 0, sizeof x);'
                         ' uint32_t n = %s_encode(&m, buf, true); x.payload_head = buf; x.payload_len = (uint16_t)n;'
                         ' x.tao = true; (void)%s_decode(&x, &m); }' % (p, p, p))
    lines += ['    return 0;', '}']
    return '\n'.join(lines) + '\n'


def size_of(gcc, size_tool, flags, sources, includes, tmp, name):
    elf = os.path.join(tmp, name + '.elf')
    subprocess.check_call([gcc] + flags + COMMON + ['-I' + i for i in includes] + sources + ['-o', elf])
    out = subprocess.check_output([size_tool, elf]).decode().splitlines()[1].split()
    return int(out[0]) + int(out[1])        # text + data (flash)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--toolchain', default=os.path.join(ROOT, '..', 'toolchains',
                                                         'arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi', 'bin'))
    ap.add_argument('--types', nargs='*', default=None)
    ap.add_argument('--no-reflective', action='store_true',
                    help='leave out the value-list API and data type ID index (firmware using generated functions)')
    ap.add_argument('--preset', choices=['small', 'periph'], default='small',
                    help='small: 6 node types; periph: 20 types typical of an AP_Periph node')
    args = ap.parse_args()
    REFLECTIVE[0] = not args.no_reflective
    if args.types is None:
        args.types = DEFAULT_TYPES if args.preset == 'small' else PERIPH_TYPES
    gcc = shutil.which('arm-none-eabi-gcc', path=args.toolchain) or shutil.which('arm-none-eabi-gcc')
    size_tool = shutil.which('arm-none-eabi-size', path=args.toolchain) or shutil.which('arm-none-eabi-size')
    if not gcc:
        sys.exit('arm-none-eabi-gcc not found')
    dirs = [os.path.join(UP, 'DSDL', n) for n in ('uavcan', 'dronecan', 'ardupilot', 'com', 'cuav', 'mppt')]
    ns = dsdl.load(dirs)
    types = [ns.types[n] for n in args.types]
    selected = schema.select_types(ns, args.types)
    tmp = tempfile.mkdtemp()
    builds = {codec: os.path.join(tmp, codec) for codec in ('interpreter', 'fast')}
    for codec, out in builds.items():
        sfwa_build(ns, types, codec, out)
    blob = len(schema.build(selected, names=False))
    with open(os.path.join(tmp, 'dsdlc_main.c'), 'w') as f:
        f.write(dsdlc_main(types))
    with open(os.path.join(tmp, 'empty.c'), 'w') as f:
        f.write('int main(void) { return 0; }\n')
    dsdlc_src = []
    for t in types:
        for part, _ in parts(t):
            suffix = {'message': '.c', 'request': '_req.c', 'response': '_res.c'}[part]
            dsdlc_src.append(os.path.join(DSDLC, 'src', t.full_name + suffix))
    nested = [n for n in selected if n.full_name not in args.types]
    dsdlc_src += [os.path.join(DSDLC, 'src', n.full_name + '.c') for n in nested]
    canard = os.path.join(UP, 'libcanard')
    print('Types: %s (%d with nested types). Schema blob %d bytes without names.\n'
          % (', '.join(args.types), len(selected), blob))
    print('| CPU | sfwa-dronecan interpreter | sfwa-dronecan fast path | dsdlc + libcanard codec |')
    print('| --- | --- | --- | --- |')
    for cpu, flags in CPUS.items():
        base = size_of(gcc, size_tool, flags, [os.path.join(tmp, 'empty.c')], [], tmp, 'empty')
        sizes = {}
        for codec, out in builds.items():
            sizes[codec] = size_of(gcc, size_tool, flags, [os.path.join(out, 'main.c'), os.path.join(out, 'dronecan.c')],
                                   [out], tmp, 'sfwa_' + codec) - base
        b = size_of(gcc, size_tool, flags + ['-DCANARD_ENABLE_CANFD=1'],
                    [os.path.join(tmp, 'dsdlc_main.c'), os.path.join(canard, 'canard.c')] + dsdlc_src,
                    [os.path.join(DSDLC, 'include'), canard], tmp, 'dsdlc') - base
        print('| %s | %d bytes | %d bytes | %d bytes |' % (cpu, sizes['interpreter'], sizes['fast'], b))
    return 0


if __name__ == '__main__':
    sys.exit(main())
