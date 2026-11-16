#!/usr/bin/env python3
"""Flash cost of the bootloader profile on Cortex-M0 and Cortex-M4.

Usage: measure_bootloader.py [--toolchain DIR] [--frame classic|fd]

Generates the bootloader profile for the messages a DroneCAN firmware-update bootloader needs,
links a program that calls every generated function and the transport, subtracts an empty
program, and prints a breakdown.  Fails if anything links memcpy, memset or a soft-float
routine, or if the strict build (-Werror -Wconversion) warns.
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

DSDL = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL', 'uavcan')
CONFIG = {
    'uavcan.protocol.NodeStatus': 'encode',
    'uavcan.protocol.GetNodeInfo': 'request:decode,response:encode',
    'uavcan.protocol.dynamic_node_id.Allocation': 'encode+decode',
    'uavcan.protocol.file.BeginFirmwareUpdate': 'request:view,response:encode',
    'uavcan.protocol.file.Read': 'request:encode,response:view',
    'uavcan.protocol.debug.LogMessage': 'encode',
}
CPUS = {'Cortex-M0': ['-mcpu=cortex-m0', '-mthumb'], 'Cortex-M4': ['-mcpu=cortex-m4', '-mthumb']}
FLAGS = ['-Os', '-std=c11', '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections', '-nostartfiles',
         '-Wl,-e,main', '--specs=nano.specs', '--specs=nosys.specs']
FORBIDDEN = ('memcpy', 'memset', 'memmove', '__aeabi_d', '__aeabi_f', '__aeabi_ldiv', '__aeabi_uldiv')

MAIN = r'''
#include "dronecan.h"
volatile uint32_t sink;
void dc_frame_send(const dc_frame_t* f) { sink += f->id + f->data[0]; }
static uint8_t buf[DC_TINY_BUFFER_SIZE], out[512];
static dc_tiny_t t;
int main(void) {
    static dc_frame_t f;
    dc_transfer_t x;
    dc_tiny_init(&t, (uint8_t)sink, buf, sizeof buf);
    static struct uavcan_protocol_NodeStatus ns;
    static struct uavcan_protocol_GetNodeInfoRequest gr;
    static struct uavcan_protocol_GetNodeInfoResponse gi;
    static struct uavcan_protocol_dynamic_node_id_Allocation al;
    static struct uavcan_protocol_file_BeginFirmwareUpdateRequest_view bq;
    static struct uavcan_protocol_file_BeginFirmwareUpdateResponse br;
    static struct uavcan_protocol_file_ReadRequest rq;
    static struct uavcan_protocol_file_ReadResponse_view rr;
    static struct uavcan_protocol_debug_LogMessage lm;
    int32_t n;
    if (dc_tiny_receive(&t, &f, sink, &x)) {
        sink += (uint32_t)dc_decode_uavcan_protocol_GetNodeInfoRequest(x.payload, x.length, &gr, true);
        sink += (uint32_t)dc_decode_uavcan_protocol_dynamic_node_id_Allocation(x.payload, x.length, &al, true);
        sink += (uint32_t)dc_view_uavcan_protocol_file_BeginFirmwareUpdateRequest(x.payload, x.length, &bq, true);
        sink += (uint32_t)dc_view_uavcan_protocol_file_ReadResponse(x.payload, x.length, &rr, true);
    }
    n = dc_encode_uavcan_protocol_NodeStatus(&ns, out, true);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 0, 16, 0, out, (uint16_t)n);
    n = dc_encode_uavcan_protocol_GetNodeInfoResponse(&gi, out, true);
    dc_tiny_send(&t, DC_TRANSFER_RESPONSE, 1, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, 1, 16, 0, out, (uint16_t)n);
    n = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&al, out, true);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 1, 0, 0, 16, 0, out, (uint16_t)n);
    n = dc_encode_uavcan_protocol_file_BeginFirmwareUpdateResponse(&br, out, true);
    dc_tiny_send(&t, DC_TRANSFER_RESPONSE, 40, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED, 1, 16, 0, out, (uint16_t)n);
    n = dc_encode_uavcan_protocol_file_ReadRequest(&rq, out, true);
    dc_tiny_send(&t, DC_TRANSFER_REQUEST, 48, UAVCAN_PROTOCOL_FILE_READ_REQUEST_CRC_SEED, 1, 16, 0, out, (uint16_t)n);
    n = dc_encode_uavcan_protocol_debug_LogMessage(&lm, out, true);
    dc_tiny_send(&t, DC_TRANSFER_MESSAGE, 16383, 0, 0, 16, 0, out, (uint16_t)n);
    return (int)sink;
}
'''


def tool(bindir, name):
    return shutil.which('arm-none-eabi-' + name, path=bindir) or shutil.which('arm-none-eabi-' + name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--toolchain', default=os.path.join(ROOT, '..', 'toolchains',
                                                         'arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi', 'bin'))
    ap.add_argument('--frame', choices=('classic', 'fd'), default='classic')
    args = ap.parse_args()
    gcc, size, nm = tool(args.toolchain, 'gcc'), tool(args.toolchain, 'size'), tool(args.toolchain, 'nm')
    if not gcc:
        sys.exit('arm-none-eabi-gcc not found')
    ns = dsdl.load([DSDL])
    cfg = config.Config('bootloader', args.frame, False, {k: config.parse_spec(v) for k, v in CONFIG.items()})
    plan = config.Plan(ns, cfg)
    tmp = tempfile.mkdtemp()
    header, source = cgen.generate(ns, plan)
    cgen.write(tmp, header, source)
    with open(os.path.join(tmp, 'main.c'), 'w') as f:
        f.write(MAIN)
    with open(os.path.join(tmp, 'empty.c'), 'w') as f:
        f.write('int main(void) { return 0; }\n')
    print('Bootloader profile, %s frames: %s.' % (args.frame, ', '.join(t.full_name for t in plan.types)))
    print('Switches: %s.\n' % ', '.join('%s=%d' % (k, v) for k, v in sorted(plan.features.items())))
    print('| CPU | Total | Transport | Codecs and helpers | C library and soft-float |')
    print('| --- | --- | --- | --- | --- |')
    for cpu, flags in CPUS.items():
        subprocess.check_call([gcc] + flags + ['-Os', '-std=c11', '-pedantic', '-Wall', '-Wextra', '-Werror',
                                               '-Wconversion', '-c', '-I' + tmp, os.path.join(tmp, 'dronecan.c'),
                                               '-o', os.path.join(tmp, 'strict.o')])
        empty, prog = os.path.join(tmp, 'empty.elf'), os.path.join(tmp, 'prog.elf')
        subprocess.check_call([gcc] + flags + FLAGS + [os.path.join(tmp, 'empty.c'), '-o', empty],
                              stderr=subprocess.DEVNULL)
        subprocess.check_call([gcc] + flags + FLAGS + ['-I' + tmp, os.path.join(tmp, 'main.c'),
                                                       os.path.join(tmp, 'dronecan.c'), '-o', prog],
                              stderr=subprocess.DEVNULL)

        def flash(elf):
            text, data = subprocess.check_output([size, elf]).decode().splitlines()[1].split()[:2]
            return int(text) + int(data)

        syms = subprocess.check_output([nm, '--size-sort', '-S', prog]).decode().splitlines()
        groups = {'transport': 0, 'codec': 0, 'libc': 0}
        for line in syms:
            parts = line.split()
            if len(parts) < 4 or parts[2].lower() not in 'tr':
                continue
            sz, name = int(parts[1], 16), parts[3]
            if name.startswith(('dc_tiny', 'deliver', 'fd_round', 'dc_crc16', 'dc_accept')):
                groups['transport'] += sz
            elif name.startswith(('dc_', 'put8', 'get8')):
                groups['codec'] += sz
            elif name.startswith(FORBIDDEN):
                groups['libc'] += sz
        bad = [l.split()[-1] for l in syms if l.split()[-1].startswith(FORBIDDEN)]
        total = flash(prog) - flash(empty)
        print('| %s | %d bytes | %d bytes | %d bytes | %s |' % (cpu, total, groups['transport'], groups['codec'],
                                                            'none' if not bad else ', '.join(bad)))
        if bad:
            sys.exit('forbidden symbols linked: %s' % ', '.join(bad))
    return 0


if __name__ == '__main__':
    sys.exit(main())
