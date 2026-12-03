#!/usr/bin/env python3
"""Generate the native transport harnesses from vectors/transport.json.

Usage: gen_transport.py <transport.json> <out dir>

Writes <out>/canard_transport.c (libcanard) and <out>/uavcan_transport.cpp
(libuavcan, driven through its real Dispatcher with a mock CAN driver and clock).
Each program prints one JSON object per case.
"""

import json
import os
import sys

TT = {'response': 0, 'request': 1, 'message': 2}


def carr(hexstr):
    b = bytes.fromhex(hexstr)
    return '{' + (', '.join('0x%02X' % x for x in b) if b else '0') + '}', len(b)


CANARD_PRELUDE = r'''
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <canard.h>

typedef struct { uint16_t dtid; uint8_t type; uint64_t sig; } Accept;
static const Accept* g_accept; static unsigned g_accept_n; static unsigned g_count;
static uint8_t g_pool[65536];

static bool should_accept(const CanardInstance* ins, uint64_t* out_sig, uint16_t dtid,
                          CanardTransferType type, uint8_t src) {
    (void)ins; (void)src;
    for (unsigned i = 0; i < g_accept_n; i++) {
        if (g_accept[i].dtid == dtid && g_accept[i].type == (uint8_t)type) { *out_sig = g_accept[i].sig; return true; }
    }
    return false;
}

static void on_rx(CanardInstance* ins, CanardRxTransfer* t) {
    (void)ins;
    printf("%s{\"kind\":\"%s\",\"dtid\":%u,\"src\":%u,\"tid\":%u,\"payload\":\"", g_count++ ? "," : "",
           t->transfer_type == 2 ? "message" : (t->transfer_type == 1 ? "request" : "response"),
           t->data_type_id, t->source_node_id, t->transfer_id);
    for (unsigned i = 0; i < t->payload_len; i++) {
        uint8_t b = 0; canardDecodeScalar(t, i * 8U, 8, false, &b); printf("%02X", b);
    }
    printf("\"}");
}

static void rx_begin(CanardInstance* ins, const char* id, const Accept* acc, unsigned n, uint8_t node) {
    canardInit(ins, g_pool, sizeof g_pool, on_rx, should_accept, NULL);
    canardSetLocalNodeID(ins, node);
    g_accept = acc; g_accept_n = n; g_count = 0;
    printf("{\"id\":\"%s\",\"status\":\"ok\",\"delivered\":[", id);
}

static void rx_frame(CanardInstance* ins, uint32_t id, const uint8_t* d, uint8_t n, bool fd, uint64_t t) {
    CanardCANFrame f; memset(&f, 0, sizeof f);
    f.id = id | CANARD_CAN_FRAME_EFF; memcpy(f.data, d, n); f.data_len = n; f.canfd = fd;
    (void)canardHandleRxFrame(ins, &f, t);
}

static void tx_dump(CanardInstance* ins, const char* id, int16_t res) {
    printf("{\"id\":\"%s\",", id);
    if (res < 0) { printf("\"status\":\"error\",\"detail\":\"libcanard returned %d\"}\n", res); return; }
    printf("\"status\":\"ok\",\"frames\":[");
    unsigned k = 0;
    for (CanardCANFrame* f = canardPeekTxQueue(ins); f != NULL; f = canardPeekTxQueue(ins)) {
        printf("%s{\"id\":\"%08X\",\"data\":\"", k++ ? "," : "", (unsigned)(f->id & CANARD_CAN_EXT_ID_MASK));
        for (unsigned i = 0; i < f->data_len; i++) printf("%02X", f->data[i]);
        printf("\",\"fd\":%s}", f->canfd ? "true" : "false");
        canardPopTxQueue(ins);
    }
    printf("]}\n");
}
'''

UAVCAN_PRELUDE = r'''
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>
#include <uavcan/transport/dispatcher.hpp>
#include <uavcan/transport/transfer_listener.hpp>
#include <uavcan/transport/transfer_sender.hpp>
#include <uavcan/dynamic_memory.hpp>

struct Clock : public uavcan::ISystemClock {
    uint64_t now = 1000000;
    uavcan::MonotonicTime getMonotonic() const override { return uavcan::MonotonicTime::fromUSec(now); }
    uavcan::UtcTime getUtc() const override { return uavcan::UtcTime::fromUSec(now); }
    void adjustUtc(uavcan::UtcDuration) override { }
};

struct RxItem { uavcan::CanFrame frame; uint64_t t; };

struct Iface : public uavcan::ICanIface {
    std::deque<RxItem> rx;
    std::vector<uavcan::CanFrame> tx;
    int16_t send(const uavcan::CanFrame& f, uavcan::MonotonicTime, uavcan::CanIOFlags) override { tx.push_back(f); return 1; }
    int16_t receive(uavcan::CanFrame& out, uavcan::MonotonicTime& mono, uavcan::UtcTime& utc, uavcan::CanIOFlags& flags) override {
        if (rx.empty()) return 0;
        out = rx.front().frame; mono = uavcan::MonotonicTime::fromUSec(rx.front().t); utc = uavcan::UtcTime::fromUSec(rx.front().t);
        flags = 0; rx.pop_front(); return 1;
    }
    int16_t configureFilters(const uavcan::CanFilterConfig*, uint16_t) override { return 0; }
    uint16_t getNumFilters() const override { return 0; }
    uint64_t getErrorCount() const override { return 0; }
};

struct Driver : public uavcan::ICanDriver {
    Iface iface;
    uavcan::ICanIface* getIface(uint8_t i) override { return i == 0 ? &iface : nullptr; }
    uint8_t getNumIfaces() const override { return 1; }
    int16_t select(uavcan::CanSelectMasks& m, const uavcan::CanFrame* (&)[uavcan::MaxCanIfaces], uavcan::MonotonicTime) override {
        m.read = iface.rx.empty() ? 0 : 1; m.write = 1; return 1;
    }
};

static unsigned g_count;

struct Listener : public uavcan::TransferListener {
    Listener(uavcan::TransferPerfCounter& perf, const uavcan::DataTypeDescriptor& d, uavcan::IPoolAllocator& a)
        : uavcan::TransferListener(perf, d, 1024, a) { }
    void handleIncomingTransfer(uavcan::IncomingTransfer& t) override {
        static uint8_t b[2048];
        const int n = t.read(0, b, sizeof b);
        const int tt = t.getTransferType();
        std::printf("%s{\"kind\":\"%s\",\"dtid\":%u,\"src\":%u,\"tid\":%u,\"payload\":\"", g_count++ ? "," : "",
                    tt == 2 ? "message" : (tt == 1 ? "request" : "response"),
                    (unsigned)getDataTypeDescriptor().getID().get(), (unsigned)t.getSrcNodeID().get(),
                    (unsigned)t.getTransferID().get());
        for (int i = 0; i < n; i++) std::printf("%02X", b[i]);
        std::printf("\"}");
        t.release();
    }
};

typedef uavcan::PoolAllocator<uavcan::MemPoolBlockSize * 1024, uavcan::MemPoolBlockSize> Pool;

static uavcan::CanFrame make_frame(uint32_t id, const uint8_t* d, uint8_t n, bool fd) {
    return uavcan::CanFrame(id | uavcan::CanFrame::FlagEFF, d, n, fd);
}

static void tx_dump(const char* id, int res, Driver& drv) {
    std::printf("{\"id\":\"%s\",", id);
    if (res < 0) { std::printf("\"status\":\"error\",\"detail\":\"libuavcan returned %d\"}\n", res); return; }
    std::printf("\"status\":\"ok\",\"frames\":[");
    unsigned k = 0;
    for (const uavcan::CanFrame& f : drv.iface.tx) {
        std::printf("%s{\"id\":\"%08X\",\"data\":\"", k++ ? "," : "", (unsigned)(f.id & uavcan::CanFrame::MaskExtID));
        const unsigned n = uavcan::CanFrame::dlcToDataLength(f.dlc);
        for (unsigned i = 0; i < n; i++) std::printf("%02X", f.data[i]);
        std::printf("\",\"fd\":%s}", f.canfd ? "true" : "false");
    }
    std::printf("]}\n");
}
'''


def gen_canard(vectors):
    out = [CANARD_PRELUDE, 'int main(void) {', '    static CanardInstance ins;']
    for n, case in enumerate(vectors['cases']):
        cid = case['id']
        out.append('    /* %s */' % cid)
        out.append('    {')
        if case['kind'] == 'tx':
            t = case['transfer']
            arr, length = carr(t['payload'])
            out.append('        static const uint8_t payload[] = %s;' % arr)
            out.append('        canardInit(&ins, g_pool, sizeof g_pool, on_rx, should_accept, NULL);')
            if t['src']:
                out.append('        canardSetLocalNodeID(&ins, %d);' % t['src'])
            out.append('        static uint8_t tid; tid = %d;' % t['tid'])
            out.append('        CanardTxTransfer x; canardInitTxTransfer(&x);')
            out.append('        x.transfer_type = (CanardTransferType)%d; x.data_type_signature = 0x%sULL;' % (TT[t['kind']], t['signature']))
            out.append('        x.data_type_id = %d; x.inout_transfer_id = &tid; x.priority = %d;' % (t['dtid'], t['prio']))
            out.append('        x.payload = payload; x.payload_len = %d; x.canfd = %s; x.tao = !%s;' % (length, 'true' if t['fd'] else 'false', 'true' if t['fd'] else 'false'))
            if t['kind'] == 'message':
                out.append('        const int16_t r = canardBroadcastObj(&ins, &x);')
            else:
                out.append('        const int16_t r = canardRequestOrRespondObj(&ins, %d, &x);' % t['dst'])
            out.append('        tx_dump(&ins, "%s", r);' % cid)
        else:
            acc = ', '.join('{%d, %d, 0x%sULL}' % (a['dtid'], TT[a['kind']], a['signature']) for a in case['accept'])
            out.append('        static const Accept acc[] = {%s};' % acc)
            out.append('        rx_begin(&ins, "%s", acc, %d, %d);' % (cid, len(case['accept']), case['node_id']))
            for i, f in enumerate(case['frames']):
                arr, length = carr(f['data'])
                out.append('        { static const uint8_t d[] = %s; rx_frame(&ins, 0x%sU, d, %d, %s, %dULL); }'
                           % (arr, f['id'], length, 'true' if f['fd'] else 'false', f['t_us'] + 1000000))
            out.append('        printf("]}\\n");')
        out.append('    }')
    out += ['    return 0;', '}']
    return '\n'.join(out) + '\n'


def gen_uavcan(vectors):
    out = [UAVCAN_PRELUDE, 'int main() {']
    kinds = {'message': 'uavcan::DataTypeKindMessage', 'request': 'uavcan::DataTypeKindService',
             'response': 'uavcan::DataTypeKindService'}
    for case in vectors['cases']:
        cid = case['id']
        out.append('    /* %s */' % cid)
        out.append('    {')
        out.append('        static Pool pool; Driver drv; Clock clk;')
        out.append('        uavcan::Dispatcher disp(drv, pool, clk);')
        if case['kind'] == 'tx':
            t = case['transfer']
            arr, length = carr(t['payload'])
            out.append('        static const uint8_t payload[] = %s;' % arr)
            if t['src']:
                out.append('        disp.setNodeID(uavcan::NodeID(%d));' % t['src'])
            out.append('        disp.set_options(%s, %s);' % ('true' if t['fd'] else 'false', 'true' if t['fd'] else 'false'))
            out.append('        const uavcan::DataTypeDescriptor dtd(%s, %d, uavcan::DataTypeSignature(0x%sULL), "%s");'
                       % (kinds[t['kind']], t['dtid'], t['signature'], t['type']))
            out.append('        uavcan::TransferSender snd(disp, dtd, uavcan::CanTxQueue::Volatile);')
            out.append('        snd.setPriority(uavcan::TransferPriority(%d));' % t['prio'])
            if not t['src']:
                out.append('        snd.allowAnonymousTransfers();')
            tt = {'message': 'uavcan::TransferTypeMessageBroadcast', 'request': 'uavcan::TransferTypeServiceRequest',
                  'response': 'uavcan::TransferTypeServiceResponse'}[t['kind']]
            dst = 'uavcan::NodeID::Broadcast' if t['dst'] is None else 'uavcan::NodeID(%d)' % t['dst']
            out.append('        const int r = snd.send(payload, %d, clk.getMonotonic() + uavcan::MonotonicDuration::fromMSec(1000),'
                       ' uavcan::MonotonicTime(), %s, %s, uavcan::TransferID(%d));' % (length, tt, dst, t['tid']))
            out.append('        disp.spinOnce();')
            out.append('        tx_dump("%s", r, drv);' % cid)
        else:
            fd = any(f['fd'] for f in case['frames'])
            out.append('        disp.setNodeID(uavcan::NodeID(%d));' % case['node_id'])
            out.append('        disp.set_options(%s, %s);' % ('true' if fd else 'false', 'true' if fd else 'false'))
            out.append('        uavcan::TransferPerfCounter perf;')
            for i, a in enumerate(case['accept']):
                out.append('        const uavcan::DataTypeDescriptor d%d(%s, %d, uavcan::DataTypeSignature(0x%sULL), "%s");'
                           % (i, kinds[a['kind']], a['dtid'], a['signature'], a['type']))
                out.append('        Listener l%d(perf, d%d, pool);' % (i, i))
                if a['kind'] == 'message':
                    out.append('        l%d.allowAnonymousTransfers(); disp.registerMessageListener(&l%d);' % (i, i))
                elif a['kind'] == 'request':
                    out.append('        disp.registerServiceRequestListener(&l%d);' % i)
                else:
                    out.append('        disp.registerServiceResponseListener(&l%d);' % i)
            out.append('        g_count = 0; std::printf("{\\"id\\":\\"%s\\",\\"status\\":\\"ok\\",\\"delivered\\":[");' % cid)
            for f in case['frames']:
                arr, length = carr(f['data'])
                out.append('        { static const uint8_t d[] = %s; clk.now = %dULL;'
                           ' drv.iface.rx.push_back(RxItem{make_frame(0x%sU, d, %d, %s), clk.now}); disp.spinOnce(); }'
                           % (arr, f['t_us'] + 1000000, f['id'], length, 'true' if f['fd'] else 'false'))
            out.append('        std::printf("]}\\n");')
            for i, a in enumerate(case['accept']):
                if a['kind'] == 'message':
                    out.append('        disp.unregisterMessageListener(&l%d);' % i)
                elif a['kind'] == 'request':
                    out.append('        disp.unregisterServiceRequestListener(&l%d);' % i)
                else:
                    out.append('        disp.unregisterServiceResponseListener(&l%d);' % i)
        out.append('    }')
    out += ['    return 0;', '}']
    return '\n'.join(out) + '\n'


def main():
    vectors_path, out_dir = sys.argv[1:3]
    with open(vectors_path) as f:
        vectors = json.load(f)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'canard_transport.c'), 'w') as f:
        f.write(gen_canard(vectors))
    with open(os.path.join(out_dir, 'uavcan_transport.cpp'), 'w') as f:
        f.write(gen_uavcan(vectors))


if __name__ == '__main__':
    main()
