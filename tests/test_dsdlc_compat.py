"""dronecan_dsdlc compatibility mode.

1. libcanard's own examples (SimpleNode in C, ESCNode_C++ with the C++ wrappers) build and link
   against the dsdlc-mode output in place of dsdlc's, with a stub SocketCAN driver.
2. A C++ loopback over two libcanard instances runs Publisher/Subscriber and Server/Client, so
   multi-frame transfers reach the decoders scattered over libcanard's buffer blocks.
3. For every standard type, random in-range values encode to the same bytes through dsdlc's
   generated code and ours, with TAO on and off, and both decode those bytes back to messages
   that re-encode identically.
"""

import os
import random
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, os.path.join(ROOT, 'conformance', 'harness'))
sys.path.insert(0, HERE)

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402
from sfwa_dronecan.cgen import prefix  # noqa: E402
from test_roundtrip import STANDARD_DIRS, random_part  # noqa: E402
import gen_native  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream')
CANARD = os.path.join(UP, 'libcanard')
DSDLC = os.path.join(ROOT, 'conformance', 'build', 'dsdlc_generated')
EXAMPLE_TYPES = ['uavcan.protocol.NodeStatus', 'uavcan.protocol.GetNodeInfo', 'uavcan.equipment.esc.RawCommand',
                 'uavcan.equipment.esc.Status', 'uavcan.protocol.dynamic_node_id.Allocation',
                 'uavcan.protocol.param.GetSet', 'uavcan.protocol.param.ExecuteOpcode']
VALUES = int(os.environ.get('DC_COMPAT_VALUES', '4'))
CC = os.environ.get('CC', 'cc')
CXX = os.environ.get('CXX', 'c++')

SOCKETCAN_STUB = r'''
#include <socketcan.h>
#if CANARD_ENABLE_CANFD
int16_t socketcanInit(SocketCANInstance* i, const char* n, bool fd) { (void)i; (void)n; (void)fd; return 0; }
#else
int16_t socketcanInit(SocketCANInstance* i, const char* n) { (void)i; (void)n; return 0; }
#endif
int16_t socketcanTransmit(SocketCANInstance* i, const CanardCANFrame* f, int32_t t) { (void)i; (void)f; (void)t; return 1; }
int16_t socketcanReceive(SocketCANInstance* i, CanardCANFrame* f, int32_t t) { (void)i; (void)f; (void)t; return 0; }
'''

LOOPBACK = r'''
#include <canard.h>
#include <canard/publisher.h>
#include <canard/subscriber.h>
#include <canard/service_client.h>
#include <canard/service_server.h>
#include <dronecan_msgs.h>
#include <cstdio>
#include <cstring>

using namespace Canard;

DEFINE_HANDLER_LIST_HEADS();
DEFINE_TRANSFER_OBJECT_HEADS();

/* An Interface over a libcanard instance; frames go straight to the peer's instance. */
class Loop : public Interface {
public:
    Loop(uint8_t index, uint8_t node, bool fd) : Interface(index, fd) {
        canardInit(&ins, pool, sizeof pool, on_rx, should_accept, this);
        canardSetLocalNodeID(&ins, node);
    }
    Loop* peer = nullptr;
    bool broadcast(const Transfer& t) override { return send(t, 0); }
    bool request(uint8_t dst, const Transfer& t) override { return send(t, dst); }
    bool respond(uint8_t dst, const Transfer& t) override { return send(t, dst); }
    uint8_t get_node_id() const override { return canardGetLocalNodeID(&ins); }
private:
    CanardInstance ins;
    uint8_t pool[8192];
    bool send(const Transfer& t, uint8_t dst) {
        CanardTxTransfer x;
        canardInitTxTransfer(&x);
        x.transfer_type = t.transfer_type;
        x.data_type_signature = t.data_type_signature;
        x.data_type_id = t.data_type_id;
        x.inout_transfer_id = t.inout_transfer_id;
        x.priority = t.priority;
        x.payload = (const uint8_t*)t.payload;
        x.payload_len = (uint16_t)t.payload_len;
        x.canfd = t.canfd;
        x.tao = !t.canfd;
        const int16_t r = t.transfer_type == CanardTransferTypeBroadcast ? canardBroadcastObj(&ins, &x)
                                                                         : canardRequestOrRespondObj(&ins, dst, &x);
        if (r < 0) return false;
        for (const CanardCANFrame* f = canardPeekTxQueue(&ins); f != nullptr; f = canardPeekTxQueue(&ins)) {
            CanardCANFrame copy = *f;
            canardPopTxQueue(&ins);
            canardHandleRxFrame(&peer->ins, &copy, 1000);
        }
        return true;
    }
    static bool should_accept(const CanardInstance* i, uint64_t* sig, uint16_t id, CanardTransferType type, uint8_t src) {
        (void)src;
        Loop* self = (Loop*)canardGetUserReference(i);
        return self->accept_message(id, type, *sig);
    }
    static void on_rx(CanardInstance* i, CanardRxTransfer* t) {
        Loop* self = (Loop*)canardGetUserReference(i);
        self->handle_message(*t);
    }
};

static Loop* g_server_if;
static int status_seen, info_seen, failures;
static Server<uavcan_protocol_GetNodeInfoRequest>* g_server;

static void on_status(const CanardRxTransfer&, const uavcan_protocol_NodeStatus& m) {
    status_seen++;
    if (m.uptime_sec != 1234U || m.vendor_specific_status_code != 0xBEEF) failures++;
}

static void on_request(const CanardRxTransfer& t, const uavcan_protocol_GetNodeInfoRequest&) {
    uavcan_protocol_GetNodeInfoResponse r;
    memset(&r, 0, sizeof r);
    r.status.uptime_sec = 77;
    r.software_version.major = 3;
    r.software_version.image_crc = 0x0123456789ABCDEFULL;
    for (unsigned i = 0; i < 16; i++) r.hardware_version.unique_id[i] = (uint8_t)(i * 7);
    r.hardware_version.certificate_of_authenticity.len = 100;
    for (unsigned i = 0; i < 100; i++) r.hardware_version.certificate_of_authenticity.data[i] = (uint8_t)(255 - i);
    const char* name = "org.sfwa.dronecan.compatibility.test.node";
    r.name.len = (uint8_t)strlen(name);
    memcpy(r.name.data, name, r.name.len);
    g_server->respond(t, r);
}

static void on_info(const CanardRxTransfer&, const uavcan_protocol_GetNodeInfoResponse& r) {
    info_seen++;
    const char* name = "org.sfwa.dronecan.compatibility.test.node";
    if (r.status.uptime_sec != 77 || r.software_version.image_crc != 0x0123456789ABCDEFULL ||
        r.hardware_version.certificate_of_authenticity.len != 100 ||
        r.hardware_version.certificate_of_authenticity.data[99] != 156 || r.hardware_version.unique_id[15] != 105 ||
        r.name.len != strlen(name) || memcmp(r.name.data, name, r.name.len) != 0) {
        failures++;
    }
}

int main() {
    for (int fd = 0; fd <= 1; fd++) {
        Loop a(0, 10, fd != 0), b(1, 42, fd != 0);
        a.peer = &b;
        b.peer = &a;
        g_server_if = &b;
        StaticCallback<uavcan_protocol_NodeStatus> status_cb(on_status);
        Subscriber<uavcan_protocol_NodeStatus> sub(status_cb, 1);
        StaticCallback<uavcan_protocol_GetNodeInfoRequest> req_cb(on_request);
        Server<uavcan_protocol_GetNodeInfoRequest> server(b, req_cb);
        g_server = &server;
        StaticCallback<uavcan_protocol_GetNodeInfoResponse> info_cb(on_info);
        Client<uavcan_protocol_GetNodeInfoResponse> client(a, info_cb);
        Publisher<uavcan_protocol_NodeStatus> pub(a);
        uavcan_protocol_NodeStatus st;
        memset(&st, 0, sizeof st);
        st.uptime_sec = 1234;
        st.vendor_specific_status_code = 0xBEEF;
        if (!pub.broadcast(st)) failures++;
        uavcan_protocol_GetNodeInfoRequest req;
        if (!client.request(42, req)) failures++;
    }
    printf("status %d, info %d, failures %d\n", status_seen, info_seen, failures);
    return (status_seen == 2 && info_seen == 2 && failures == 0) ? 0 : 1;
}
'''


def generate(tmp, types, frame='both', codec='fast', shim=False):
    ns = dsdl.load(STANDARD_DIRS)
    if types is None:
        types = sorted(ns.types)
    spec = {n: config.parse_spec('both') for n in types}
    codecs = {n: codec for n in types} if codec != 'fast' else None
    cfg = config.Config('full', frame, False, spec, codecs, dsdlc=True, canard_shim=shim)
    plan = config.Plan(ns, cfg)
    header, source = cgen.generate(ns, plan)
    cgen.write(tmp, header, source, cgen.dsdlc_headers(plan))
    return ns, plan


class Examples(unittest.TestCase):
    """Each test runs twice: on libcanard itself, and on the libcanard shim (no canard.c)."""

    def test_libcanard_examples_build(self):
        for shim in (False, True):
            with self.subTest(shim=shim):
                self.examples(shim)

    def test_cxx_loopback(self):
        for shim in (False, True):
            with self.subTest(shim=shim):
                self.loopback(shim)

    def examples(self, shim):
        tmp = tempfile.mkdtemp()
        generate(tmp, EXAMPLE_TYPES, shim=shim)
        with open(os.path.join(tmp, 'socketcan_stub.c'), 'w') as f:
            f.write(SOCKETCAN_STUB)
        inc = ['-I' + tmp, '-I' + CANARD, '-I' + os.path.join(CANARD, 'drivers', 'socketcan')]
        common_c = [os.path.join(tmp, 'dronecan.c'), os.path.join(tmp, 'socketcan_stub.c')]
        if not shim:
            common_c.append(os.path.join(CANARD, 'canard.c'))
        objs = []
        for src in common_c:
            obj = os.path.join(tmp, os.path.basename(src) + '.o')
            subprocess.check_call([CC, '-std=c11', '-w', '-c'] + inc + [src, '-o', obj])
            objs.append(obj)
        subprocess.check_call([CC, '-std=gnu11', '-w'] + inc + [os.path.join(CANARD, 'examples', 'SimpleNode', 'simple_node.c')]
                              + objs + ['-o', os.path.join(tmp, 'simple_node')])
        subprocess.check_call([CXX, '-std=c++11', '-w', '-DDRONECAN_CXX_WRAPPERS'] + inc +
                              [os.path.join(CANARD, 'examples', 'ESCNode_C++', 'esc_node.cpp')] + objs +
                              ['-o', os.path.join(tmp, 'esc_node')])

    def loopback(self, shim):
        tmp = tempfile.mkdtemp()
        generate(tmp, EXAMPLE_TYPES, shim=shim)
        flags = ['-DCANARD_ENABLE_CANFD=1', '-I' + tmp, '-I' + CANARD]
        objs = []
        sources = [os.path.join(tmp, 'dronecan.c')] + ([] if shim else [os.path.join(CANARD, 'canard.c')])
        for src in sources:
            obj = os.path.join(tmp, os.path.basename(src) + '.o')
            warn = ['-Wall', '-Wextra', '-Werror'] if shim else ['-w']
            subprocess.check_call([CC, '-std=c11', '-g'] + warn + ['-fsanitize=address,undefined', '-c'] + flags +
                                  [src, '-o', obj])
            objs.append(obj)
        with open(os.path.join(tmp, 'loop.cpp'), 'w') as f:
            f.write(LOOPBACK)
        exe = os.path.join(tmp, 'loop')
        subprocess.check_call([CXX, '-std=c++11', '-g', '-Wall', '-Wextra', '-Werror', '-DDRONECAN_CXX_WRAPPERS',
                               '-fsanitize=address,undefined'] + flags + [os.path.join(tmp, 'loop.cpp')] + objs + ['-o', exe])
        r = subprocess.run([exe], capture_output=True, text=True)
        print('\n%s: %s' % ('shim' if shim else 'libcanard', r.stdout.strip()), file=sys.stderr)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr[-2000:])


class Shim(unittest.TestCase):
    def test_shim_scenarios(self):
        """Concurrent reassembly in a 4000-byte pool, seed cache, peek cache, pool statistics."""
        for canfd in (False, True):
            with self.subTest(canfd=canfd):
                tmp = tempfile.mkdtemp()
                generate(tmp, EXAMPLE_TYPES, frame='both' if canfd else 'classic', shim=True)
                exe = os.path.join(tmp, 'shim')
                defs = ['-DCANARD_ENABLE_CANFD=1'] if canfd else []
                subprocess.check_call([CC, '-std=c11', '-g', '-O1', '-Wall', '-Wextra', '-Werror',
                                       '-fsanitize=address,undefined', '-fno-sanitize-recover=all'] + defs +
                                      ['-I' + tmp, os.path.join(HERE, 'shim_scenarios.c'), os.path.join(tmp, 'dronecan.c'),
                                       '-o', exe])
                r = subprocess.run([exe], capture_output=True, text=True)
                print('\n' + r.stdout.strip(), file=sys.stderr)
                self.assertEqual(r.returncode, 0, r.stdout + r.stderr[-3000:])


def compare_source(cases, headers):
    out = ['#include <stdio.h>', '#include <string.h>', '#include <stdbool.h>', '#include <canard.h>']
    out += ['#include <%s>' % h for h in headers]
    out += ['static uint8_t b[16384];',
            'static void hex(const char* id, const char* op, const uint8_t* p, uint32_t n) {',
            '    printf("%s %s ", id, op); for (uint32_t i = 0; i < n; i++) printf("%02X", p[i]); printf("\\n"); }',
            'int main(void) {']
    for cid, p, lines, tao in cases:
        out += ['    { static struct %s m, d; memset(&m, 0, sizeof m); memset(&d, 0, sizeof d);' % p]
        out += ['      ' + l for l in lines]
        out += ['      uint32_t n = %s_encode(&m, b, %s); hex("%s", "enc", b, n);' % (p, tao, cid),
                '      CanardRxTransfer t; memset(&t, 0, sizeof t); t.payload_head = b; t.payload_len = (uint16_t)n;',
                '      t.tao = %s; t.canfd = !%s;' % (tao, tao),
                '      if (%s_decode(&t, &d)) { printf("%s dec error\\n"); }' % (p, cid),
                '      else { static uint8_t c[16384]; uint32_t k = %s_encode(&d, c, %s); hex("%s", "re", c, k); } }' % (p, tao, cid)]
    out += ['    return 0;', '}']
    return '\n'.join(out) + '\n'


def dsdlc_known_bug(ours, theirs, enc):
    """dsdlc's TAO array loop computes payload_len*8-7 unsigned, so an empty payload (a message
    that is only an empty tail array) underflows and is rejected.  We decode it, as the spec says."""
    cid = ours.split()[0]
    return theirs == cid + ' dec error' and enc.get(cid) == '' and ours.split()[1] == 're'


class ByteCompatibility(unittest.TestCase):
    def test_same_bytes_as_dsdlc(self):
        self.compare('fast')

    def test_same_bytes_as_dsdlc_interpreter(self):
        self.compare('interpreter')

    def compare(self, codec):
        if not os.path.isdir(DSDLC):
            self.skipTest('run conformance/run.py first to generate dsdlc output')
        tmp = tempfile.mkdtemp()
        ns, plan = generate(tmp, None, codec=codec)
        mini = gen_native.dsdl_mini.Namespace(STANDARD_DIRS)
        target = gen_native.Target(cpp=False)
        rng = random.Random(5)
        cases, headers = [], set()
        for t in plan.types:
            for pname, part in t.parts():
                headers.add(t.full_name + {'message': '.h', 'request': '_req.h', 'response': '_res.h'}[pname])
                for k in range(VALUES):
                    lines = []
                    target.assign_part(lines, 'm', mini.get(t.full_name), pname, random_part(rng, part))
                    for tao in ('true', 'false'):
                        cases.append(('%s.%s.%d.%s' % (t.full_name, pname, k, tao[0]), prefix(t, pname), lines, tao))
        src = compare_source(cases, sorted(headers))
        outputs = []
        for name, inc, extra in (('ours', [tmp], [os.path.join(tmp, 'dronecan.c')]),
                                 ('dsdlc', [os.path.join(DSDLC, 'include')],
                                  [os.path.join(DSDLC, 'src', f) for f in os.listdir(os.path.join(DSDLC, 'src'))
                                   if f.endswith('.c') and not f.startswith(('root.', 'conformance.'))])):
            d = os.path.join(tmp, name)
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'cmp.c'), 'w') as f:
                f.write(src)
            exe = os.path.join(d, 'cmp')
            subprocess.check_call([CC, '-std=c11', '-O1', '-w', '-DCANARD_ENABLE_CANFD=1'] + ['-I' + i for i in inc] +
                                  ['-I' + CANARD, os.path.join(d, 'cmp.c'), os.path.join(CANARD, 'canard.c')] + extra +
                                  ['-o', exe])
            outputs.append(subprocess.check_output([exe]).decode().splitlines())
        enc = {l.split()[0]: l.split()[2] if len(l.split()) > 2 else '' for l in outputs[0] if ' enc ' in l}
        diff = [(a, b) for a, b in zip(*outputs) if a != b and not dsdlc_known_bug(a, b, enc)]
        print('\n%s: %d lines compared, %d differ' % (codec, len(outputs[0]), len(diff)), file=sys.stderr)
        self.assertEqual(len(outputs[0]), len(outputs[1]))
        self.assertEqual(diff, [], diff[:5])


if __name__ == '__main__':
    unittest.main()
