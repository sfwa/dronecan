#!/usr/bin/env python3
"""Flash cost of the transport and node services on Cortex-M0 and Cortex-M4.

Usage: measure_node.py [--toolchain DIR]

Three programs, each with --gc-sections and an empty program subtracted:
  transport     dc_node: receive, publish, request and respond, the transmit queue, tick
  libcanard     canard.c doing the same: handle frames, broadcast, request/respond, queue, cleanup
  node          dc_node plus the built-in services (NodeStatus, GetNodeInfo, allocation client)
                and the fast-path code for their three types
Needs arm-none-eabi-gcc and the conformance build (for libcanard).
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
CPUS = {'Cortex-M0': ['-mcpu=cortex-m0', '-mthumb'], 'Cortex-M4': ['-mcpu=cortex-m4', '-mthumb']}
FLAGS = ['-Os', '-std=c11', '-w', '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections',
         '--specs=nano.specs', '--specs=nosys.specs']

TRANSPORT = r'''
#include "dronecan.h"
volatile uint32_t sink;
static void on_rx(dc_node_t* n, const dc_transfer_t* t, void* u) {
    (void)u; sink += t->length;
    if (t->transfer == DC_TRANSFER_REQUEST) (void)dc_respond(n, t, 0x1234, t->payload, t->length, t->timestamp_us);
}
static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 341, 0x1234, 7, 4, on_rx, 0},
                                         {DC_TRANSFER_REQUEST, 1, 0x1234, 0, 2, on_rx, 0},
                                         {DC_TRANSFER_RESPONSE, 1, 0x1234, 377, 1, on_rx, 0}};
static _Alignas(8) uint8_t arena[4096];
static dc_node_t node;
static uint8_t payload[64];
int main(void) {
    dc_node_config_t c = {0};
    c.subscriptions = subs; c.subscription_count = 3; c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 4;
    c.pending_requests = 2;
    dc_node_init(&node, &c, arena, sizeof arena);
    static dc_frame_t f;
    f.id = sink; f.len = (uint8_t)sink;
    (void)dc_rx_frame(&node, &f, sink);
    (void)dc_publish(&node, 341, 0x1234, 16, payload, (uint16_t)sink, sink);
    (void)dc_request(&node, 42, 1, 0x1234, 16, payload, 0, sink, on_rx, 0);
    const dc_frame_t* out = dc_tx_peek(&node, 0, sink);
    if (out) { sink += out->id; dc_tx_pop(&node, 0); }
    dc_node_tick(&node, sink);
    return (int)sink;
}
'''

LIBCANARD = r'''
#include <canard.h>
volatile uint32_t sink;
static bool accept(const CanardInstance* i, uint64_t* sig, uint16_t id, CanardTransferType t, uint8_t s) {
    (void)i; (void)t; (void)s; *sig = 0x1234; return id == 341 || id == 1;
}
static uint8_t tid;
static void on_rx(CanardInstance* ins, CanardRxTransfer* t) {
    uint8_t b = 0; canardDecodeScalar(t, 0, 8, false, &b); sink += b;
    if (t->transfer_type == CanardTransferTypeRequest) {
        CanardTxTransfer x; canardInitTxTransfer(&x);
        x.transfer_type = CanardTransferTypeResponse; x.data_type_id = 1; x.inout_transfer_id = &t->transfer_id;
        x.payload = &b; x.payload_len = 1;
        canardRequestOrRespondObj(ins, t->source_node_id, &x);
    }
}
static uint8_t pool[4096];
static CanardInstance ins;
static uint8_t payload[64];
int main(void) {
    canardInit(&ins, pool, sizeof pool, on_rx, accept, 0);
    canardSetLocalNodeID(&ins, 10);
    static CanardCANFrame f;
    f.id = sink; f.data_len = (uint8_t)sink;
    canardHandleRxFrame(&ins, &f, sink);
    CanardTxTransfer x; canardInitTxTransfer(&x);
    x.transfer_type = CanardTransferTypeBroadcast; x.data_type_id = 341; x.inout_transfer_id = &tid;
    x.payload = payload; x.payload_len = (uint16_t)sink;
    canardBroadcastObj(&ins, &x);
    x.transfer_type = CanardTransferTypeRequest; x.data_type_id = 1;
    canardRequestOrRespondObj(&ins, 42, &x);
    const CanardCANFrame* out = canardPeekTxQueue(&ins);
    if (out) { sink += out->id; canardPopTxQueue(&ins); }
    canardCleanupStaleTransfers(&ins, sink);
    return (int)sink;
}
'''

NODE = r'''
#include "dronecan.h"
volatile uint32_t sink;
static uint32_t rnd(void* u) { (void)u; return sink; }
static dc_services_t svc;
static const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&svc) };
static _Alignas(8) uint8_t arena[4096];
static dc_node_t node;
int main(void) {
    svc.random = rnd;
    dc_node_config_t c = {0};
    c.subscriptions = subs; c.subscription_count = sizeof subs / sizeof subs[0]; c.tx_capacity = 16; c.tid_slots = 4;
    dc_node_init(&node, &c, arena, sizeof arena);
    dc_services_init(&svc, &node, sink);
    static dc_frame_t f;
    f.id = sink; f.len = (uint8_t)sink;
    (void)dc_rx_frame(&node, &f, sink);
    dc_node_tick(&node, sink);
    dc_services_tick(&svc, sink);
    const dc_frame_t* out = dc_tx_peek(&node, 0, sink);
    if (out) { sink += out->id; dc_tx_pop(&node, 0); }
    return (int)sink;
}
'''


def tool(bindir, name):
    return shutil.which('arm-none-eabi-' + name, path=bindir) or shutil.which('arm-none-eabi-' + name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--toolchain', default=os.path.join(ROOT, '..', 'toolchains',
                                                         'arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi', 'bin'))
    args = ap.parse_args()
    gcc, size = tool(args.toolchain, 'gcc'), tool(args.toolchain, 'size')
    if not gcc:
        sys.exit('arm-none-eabi-gcc not found')
    ns = dsdl.load([os.path.join(UP, 'DSDL', 'uavcan')])
    tmp = tempfile.mkdtemp(prefix='dc_node_size_')
    builds = {}
    for name, frame, services in (('transport', 'classic', ()), ('node', 'classic', ('node', 'allocation')),
                                  ('transport_fd', 'both', ()), ('node_fd', 'both', ('node', 'allocation'))):
        out = os.path.join(tmp, name)
        cfg = config.Config('full', frame, False, {}, services=services)
        header, source = cgen.generate(ns, config.Plan(ns, cfg))
        cgen.write(out, header, source)
        with open(os.path.join(out, 'main.c'), 'w') as f:
            f.write(NODE if services else TRANSPORT)
        builds[name] = out
    with open(os.path.join(tmp, 'canard_main.c'), 'w') as f:
        f.write(LIBCANARD)
    with open(os.path.join(tmp, 'empty.c'), 'w') as f:
        f.write('int main(void) { return 0; }\n')
    canard = os.path.join(UP, 'libcanard')

    def flash(flags, sources, includes, defines=()):
        elf = os.path.join(tmp, 'p.elf')
        subprocess.check_call([gcc] + flags + FLAGS + list(defines) + ['-I' + i for i in includes] + sources +
                              ['-o', elf], stderr=subprocess.DEVNULL)
        text, data = subprocess.check_output([size, elf]).decode().splitlines()[1].split()[:2]
        return int(text) + int(data)

    print('| CPU | Frames | sfwa-dronecan transport | libcanard | Node: transport + services + their codecs |')
    print('| --- | --- | --- | --- | --- |')
    for cpu, flags in CPUS.items():
        base = flash(flags, [os.path.join(tmp, 'empty.c')], [])
        for label, suffix, canard_def in (('classic', '', []), ('classic + CAN FD', '_fd', ['-DCANARD_ENABLE_CANFD=1'])):
            t = builds['transport' + suffix]
            n = builds['node' + suffix]
            a = flash(flags, [os.path.join(t, 'main.c'), os.path.join(t, 'dronecan.c')], [t]) - base
            b = flash(flags, [os.path.join(tmp, 'canard_main.c'), os.path.join(canard, 'canard.c')], [canard],
                      canard_def) - base
            c = flash(flags, [os.path.join(n, 'main.c'), os.path.join(n, 'dronecan.c')], [n]) - base
            print('| %s | %s | %d bytes | %d bytes | %d bytes |' % (cpu, label, a, b, c))
    return 0


if __name__ == '__main__':
    sys.exit(main())
