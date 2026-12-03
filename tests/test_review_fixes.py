"""Regression tests for review findings: each case failed before its fix.

First review:

- transport: a restarted multi-frame transfer, and a continuation frame with no transfer in
  progress, through the dynamic (shared pool) reassembly path;
- outgoing transfer ID descriptors are not evicted while in use (4.1);
- bootloader transport: priority, start-frame toggle, anonymous limits, transmit metadata;
- interpreter: non-negative INT values in a narrow build, value-list API per direction;
- generator: service parts with nested types; a full TAO structure array followed by a
  partial item (interpreter and fast path); integer literals as DSDL array sizes.

Fourth review (drivers and node):
- python-can keeps the CAN FD flag; the SocketCAN fallback opens CAN_RAW and enables FD frames;
- the file driver waits out its timeout; DroneCANSerial.read() waits up to its timeout;
- a request whose transfer ID is still outstanding is refused;
- the POSIX serial port refuses a baud rate it cannot set.

Third review (Python layer and schema):
- a service handler sees only requests, a response sniffer only responses;
- an anonymous node broadcasts valid anonymous messages and is refused others;
- DroneCANSerial closes the node it created; a collector's length drops expired entries;
- configs keep part overrides next to a wildcard; slice assignment respects max_size;
- message data type ID 65535 survives in the schema.

Seventh review:
- the SocketCAN fallback passes the interface name as a C string; the canard shim refuses an
  FD delivery buffer past 16 bits; a frame in a format the build leaves out is refused;
- static arrays are sent only at their size; compound elements are copied in; a request or response to a
  node ID outside 1..127 sends nothing; C/C++ keywords as field names are escaped;
- the allocation server answers a complete CAN FD unique ID at once.

Forty-second review:
- a CAN FD bootloader build refuses a wholly classic transfer (its codecs follow the CAN FD TAO
  rule; a transfer mixing frame types is still taken); the
  allocator takes a GetNodeInfo response only when it matches its pending discovery request.

Forty-first review:
- SLCAN close() detaches the transmit queue's feeder however the worker stopped, including a
  worker that exited on its own before close().

Fortieth review:
- multicast and MAVCAN close() detach the transmit queue's feeder however the worker stopped;
  decoding sizes its value array from the payload, not the type's largest instance; SocketCAN
  configures its socket before starting the writer and closes it when that fails; python-can
  versions are compared as numbers.

Thirty-ninth review:
- MAVCAN applies bus and filter changes while it plays a log, and refuses a target system outside
  0..255 before starting the worker; OVERRIDE_SIGNATURE is the whole wire signature in the
  pydronecan-compatible parser too; the SocketCAN fallback closes its descriptor once; the dsdlc
  decoders gather on the stack in at most DC_CANARD_DECODE_STACK bytes (X_decode_scratch takes
  the caller's buffer).

Thirty-eighth review:
- MAVCAN refuses a bus number outside 1..256 in its constructor, before the worker starts (as
  set_bus() does); the C and Python allocators never grant 126 or 127 from a restored binding:
  the ID stays occupied and the unique ID gets an allocatable one.

Thirty-seventh review:
- the multicast and MAVCAN constructors wait for the I/O process to open its link, so a link that
  cannot open raises there and a MAVCAN log refuses the first send; MAVCAN takes only its
  vehicle's frames on its bus; an SLCAN CLI command's enqueue is bounded by its timeout.

Thirty-sixth review:
- a log file open for playback refuses sends, and a node on it sends no NodeStatus; multicast and
  MAVCAN close() terminate an I/O process that does not stop in time; a refused transfer leaves
  the transfer ID counter as it was (a partly sent one has used its ID); a request is registered
  before the outgoing hooks run, so a hook that spins the node sees the response.

Thirty-fifth review:
- a Scheduler with no events left has no deadline (instead of a TypeError); MAVCAN refuses sends
  once its link is a read-only MAVLink log, and changes its bus or filter list only after the
  command is queued; the node monitor counts a GetNodeInfo retry only once the request is queued;
  the serial tunnel's keepalive runs on the monotonic clock; outgoing transfer hooks run only
  after the driver has taken every frame.

Thirty-fourth review:
- SLCAN terminates its I/O process and stops its logging thread when adapter initialisation
  fails or times out; the firmware updater removes its hook, handler and timer when its first
  request raises; the multicast worker keeps retrying a reconnect that fails (the first
  connection's failure is still reported); the serial tunnel takes only its own protocol.

Thirty-third review:
- an SLCAN CLI command with a zero timeout expires at once; python-can and SocketCAN refuse sends
  once closed; make_node() closes the driver when the node cannot be built; the bootloader
  transport refuses IDs wider than 29 bits and, in a classic build, any frame marked CAN FD.

Thirty-second review:
- drivers refuse a CAN ID outside the frame's format (11 or 29 bits) before queueing it; a zero
  source-clock overflow period is refused instead of read as "never wraps"; the CAN FD
  bootloader transport refuses a frame over 8 bytes not marked CAN FD.

Thirty-first review:
- the log-file, SocketCAN, python-can, SLCAN and virtual bus drivers check frame lengths as the
  network drivers do (a classic frame over 8 bytes is refused, a CAN FD one padded to a DLC
  length), so the log writer writes only records its reader takes; the firmware updater ignores
  the node's reads from other file servers; python-can and SocketCAN close() return when the
  backend is blocked in a send.

Thirtieth review:
- the multicast and MAVLink drivers refuse a classic frame over 8 bytes and pad a CAN FD frame to
  a length a DLC gives before queueing it; closing the runtime transport from its accept callback
  frees the node once rx() returns, not under the C call; SLCAN discards input that grows past
  MAX_PENDING_INPUT with no record end.

Twenty-ninth review:
- SLCAN close() terminates its I/O process when the transmit queue has no room for the stop
  command, instead of waiting forever; a zero phase-error threshold reaches the timestamp
  estimator's check (and is refused) instead of being replaced by the default.

Twenty-eighth review:
- the firmware updater goes by the latest image read (an error after good reads fails the update);
  a frame over 8 bytes not marked CAN FD is refused (core and the CAN FD libcanard shim); a
  service request with a zero timeout expires at once; DSDL loading does not follow a directory
  link back to an ancestor.

Twenty-seventh review:
- the python-can driver no longer calls flush_tx_buffer() after a send (python-can defines it as
  discarding queued frames); periodic events skip deadlines missed in a pause instead of
  replaying them.

Twenty-sixth review:
- an allocator that cannot send requests drops the binding of every ID it sees a node on (the ID
  stays occupied); size selection measures the directions dsdlc mode generates; the classic
  libcanard shim refuses frames longer than its 8-byte buffer.

Twenty-fifth review:
- both allocators drop a binding whose node ID is held by a node that never identifies itself; a
  firmware update succeeds only after update mode or a successful read of the image; size
  selection weighs the service types too; MAVCAN stops reconnecting once its parent is gone;
  SLCAN pads CAN FD records to their DLC and refuses oversized frames; a named python-can bustype
  without python-can is refused; the native core builds with MSVC.

Twenty-fourth review:
- the C allocator asks a node ID for its unique ID again when its node restarts or returns after
  OFFLINE_TIMEOUT_MS; promiscuous reception refuses service frames addressed to node 0; a refused
  request leaves its transfer ID for the next; the timestamp estimator starts over when the target
  clock steps back; multicast and MAVCAN refuse sends once their I/O process has exited.

Twenty-third review:
- SocketCAN and python-can close() sends the frames queued before it (up to CLOSE_TIMEOUT on a
  bus that takes none); both allocators grant nothing to an all-zero unique ID; MAVCAN reconnects
  when the 1 Hz forwarding refresh fails; parameter enumeration stops at index 8191 and get()
  refuses indices a request cannot carry.

Twenty-second review:
- CAN FD frame lengths no DLC gives are refused (transport and bootloader); SocketCAN and
  python-can drop remote and error frames; a fresh union renders its first field; MAVCAN closes
  the link it replaces; file playback refuses speedups that are not positive or -1; the POSIX
  serial fallback reports a readable end of file, so SLCAN reopens the port; transmit hooks run
  for every completed send and on close.

Twenty-first review:
- the bootloader drops a reassembly a newer single-frame transfer of its stream supersedes, and
  takes no service frames while anonymous; MAVCAN drops frames longer than their format; the
  node monitor's offline callbacks can look the node up; remote names that are not UTF-8 do not
  raise; a reloaded type leaves the data type ID it no longer has.

Twentieth review:
- reception keeps chapter 4.1's transfer ID rule exactly (Ben's choice); a node first seen
  through a GetNodeInfo response is announced as new;
  primitive arrays past 32768 values convert; C nodes on a virtual bus get no standard frames.

Nineteenth review:
- the Python allocator binds a moved unique ID to its new node ID only (the ID it leaves stays
  occupied, bound to nobody), so two moves in one second cannot hand out the old ID; the
  bootloader refuses a NULL payload with a length; `make_node('vbus:...')` runs on the bus's clock.

Eighteenth review:
- a dsdlc build selecting one part of a service generates both halves; the file server answers a
  path that is not UTF-8; MAVCAN drops RTR, error and over-long standard frames; Linux interface
  names take the native SocketCAN driver unless a python-can bustype is named, and both SocketCAN
  paths close their socket on a failed open;
- a node refuses more than 8 interfaces whatever DC_MAX_IFACES is; $CC keeps shell quoting.

Responses to pending requests (after the seventeenth review):
- a reply to one of the node's pending requests takes over a finished session when none is free,
  so the allocator identifies nodes at bus speed and short request timeouts no longer leave
  nodes unidentified; a session mid-reassembly is never taken, and unsolicited replies take none.

Seventeenth review:
- the allocator keeps a NodeStatus session for every node ID, so a busy bus does not hide
  occupied IDs; a GetNodeInfo reply that does not decode releases discovery like a timeout;
- the libcanard shim's sends without a deadline never expire (its sends carry no time); the
  bootloader treats a node ID past 127 as anonymous;
- driver I/O hooks dispatch over a snapshot; a zero clock-rate error is kept.

Sixteenth review:
- the bootloader refuses priorities past 31; the default transmit deadline applies at time zero;
  the allocation client refuses node IDs 126 and 127; the allocator grants nothing its full table
  cannot record, and the ID a moved unique ID leaves stays occupied until the table is cleared;
- the node monitor dispatches over a snapshot; SLCAN drops and counts frames when its receive
  queue is full; multicast packets with the RTR or error flag are dropped.

Fifteenth review (the C allocator):
- discovery replies are decoded into the allocator's own instance; a seeded binding is checked
  with GetNodeInfo when its ID announces, so another node there takes the ID; moving a unique ID
  removes the binding it lands on (and reports the ID it leaves unbound).

Fourteenth review:
- an additive load_dsdl reports a data type ID it takes from another loaded type; the libcanard shim does
  no arithmetic on a NULL arena; python-can receive failures raise DriverError; transfer hooks
  dispatch over a snapshot; SocketCAN sends CAN FD without bit rate switching unless asked; a
  transfer mixing CAN FD and classic frames is decoded both ways and refused when ambiguous;
  serial tunnel replies are filtered by device.

Thirteenth review:
- Python nodes receive any payload the transport takes (vendor types over 8 KB); the runtime
  transport refuses CAN IDs past 29 bits and accept callbacks' seeds outside 16 bits; a
  vendor-only load_dsdl keeps the standard namespaces; the multicast and MAVLink drivers report a
  dead I/O process; assigned compound fields are deep copies (types are shared, not copied);
- the bootloader refuses service type IDs over 255 and destinations outside 1..127;
- periodic() needs a positive period; reserved log levels are logged; the allocator's range must
  lie in 1..125; a chosen anonymous discriminator is kept; multicast frames longer than their
  format are dropped; log headers with unknown flags are refused; a handler removing itself does
  not hide the next one.

Twelfth review:
- one-format builds encode the built-in services for the format they send; the bootloader
  transport sends only messages, requests and responses, and refuses (at generation) accepted
  parts whose padded transfer does not fit its 16-bit buffer; a node needing no arena may pass
  NULL without pointer arithmetic on it;
- Python automatic service replies use the request's frame format; a multicast frame whose send
  fails is sent again after reconnecting; the allocator records a different node found on an
  allocated ID.

Eleventh review:
- C sends refuse a frame format the build leaves out and unknown transfer kinds; dc_publish sends
  in a one-format build's format; a failed send gives its transfer ID slot back; a subscription
  count without a table and frames from interfaces the node lacks are refused (the one-interface
  libcanard shim still takes any iface_id, as libcanard does); the arena size
  does not wrap on 32-bit targets; the bootloader sends an empty transfer without a payload;
- Python transport times may not be negative; a failed MAVCAN send reconnects and resends; a log
  ending in part of a header is reported.

Tenth review:
- the bootloader transport refuses anonymous service frames; dsdlc gather buffers near 16 bits
  keep their capacity;
- the multicast self filter matches address and port; full multicast and MAVLink transmit queues
  raise TxQueueFullError; types directly in a standard namespace are exported;
- compat sees structure changes under OVERRIDE_SIGNATURE; the longest classic transfer frames.

Ninth review:
- frames, ticks and sends stamped earlier than a session's or descriptor's last use do not make
  it idle; closing a transport waits for calls in progress and later calls are refused;
- strict encoding checks only a union's active field; OVERRIDE_SIGNATURE must fit 64 bits;
- the log file driver calls the I/O hooks; a named virtual bus is created once under races;
- DSDL names that give one C identifier are refused.

Eighth review:
- an empty C transfer with no payload pointer copies nothing; a request stamped before the
  services started leaves the uptime alone;
- the Python transport checks its arguments before ctypes narrows them, and keeps room for CAN FD
  padding; Transfer.from_frames keeps the wire payload;
- the SocketCAN fallback raises write and read errors; a full multicast receive queue drops frames
  without stopping the worker; SLCAN records must match their DLC;
- a parameter read by name has no index; union enumerators and constants that collide in C are refused.

Sixth review:
- GetNodeInfo responses are encoded in each service instance's own buffer; a transmit mask
  naming no configured interface is refused; one allocation stage per tick; CAN FD
  subscriptions whose padded buffer would overflow 16 bits are refused;
- an empty payload makes a complete Transfer; the firmware updater counts only reads of its
  own image while updating.

Fifth review (PR #1 threads still open):
- log files keep the last frame's timestamp and refuse impossible headers; python-can works
  without a bitrate and keeps backend timestamps; process drivers block instead of polling;
- JSON conversion of string-like arrays; messages are unhashable; a final held virtual-bus
  frame is processed in the run; a closed NodeMonitor stops; explicit zero timestamps;
- spin() counts every frame; SocketCAN fallback writes FD frames whole; SLCAN 'd' records;
- a C request whose transfer ID is still pending is refused; a raising response callback
  still retires its request; GetInfo takes the size from the file system;
- the native cache key names the target; '#' inside a DSDL character literal; mppt loads.

PR #1 review:
- the file server confines requests to its lookup roots;
- Node priority 0; the allocator uses both ends of its range;
- SLCAN standard frames, log playback spacing with speedup, python-can's extended flag;
- anonymous messages need a data type ID that fits the anonymous CAN ID.
"""
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))     # test_python's helpers
os.environ.setdefault('SFWA_DRONECAN_CACHE', os.path.join(tempfile.gettempdir(), 'sfwa_dronecan_test_cache'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

UAVCAN = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL', 'uavcan')
CC = os.environ.get('CC', 'cc')
WARN = ['-std=c11', '-Wall', '-Wextra', '-Werror']


def generate(tmp, types, dirs=None, **kw):
    ns = dsdl.load(dirs or [UAVCAN])
    cfg = config.Config(kw.pop('profile', 'full'), kw.pop('frame', 'classic'), False,
                        {n: config.parse_spec(s) for n, s in types.items()}, kw.pop('codecs', None), **kw)
    header, source = cgen.generate(ns, config.Plan(ns, cfg))
    cgen.write(tmp, header, source)
    return header


def run_c(tmp, program, extra=()):
    src = os.path.join(tmp, 't.c')
    with open(src, 'w') as f:
        f.write(program)
    exe = os.path.join(tmp, 't')
    subprocess.check_call([CC] + WARN + list(extra) + ['-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
    return subprocess.run([exe], capture_output=True, text=True, check=True).stdout


class Transport(unittest.TestCase):
    SEED = 0x1234

    def frames(self, payload, tid):
        from sfwa_dronecan.runtime.transport import Transport as T, MESSAGE
        tx = T(lambda *a: None, node_id=10)
        tx.send(MESSAGE, 16383, self.SEED, payload, tid, priority=16)
        return [(f.id, f.data) for f in tx.drain()]

    def receiver(self):
        from sfwa_dronecan.runtime.transport import Transport as T
        return T(lambda t, d, s: self.SEED, node_id=1)

    def test_restarted_transfer(self):
        payload = bytes(range(40))
        fr = self.frames(payload, 3)
        rx, got, now = self.receiver(), [], 1000
        for cid, data in fr[:2] + fr:            # two frames, then the whole transfer again
            now += 100
            got += rx.rx(cid, data, now)[1]
        self.assertEqual([t.payload for t in got], [payload])

    def test_delayed_duplicate_start(self):
        payload = bytes(range(40))
        fr = self.frames(payload, 3)
        rx, got, now = self.receiver(), [], 1000
        for k in (0, 1, 2, 0, 3, 4, 5):             # a late copy of the start frame mid-transfer
            now += 100
            got += rx.rx(fr[k][0], fr[k][1], now)[1]
        self.assertEqual(len(fr), 6)
        self.assertEqual([t.payload for t in got], [payload])

    def test_continuation_without_start(self):
        fr = self.frames(bytes(range(40)), 3)
        rx, now = self.receiver(), 1000
        for cid, data in fr:
            now += 100
            rx.rx(cid, data, now)
        r, got = rx.rx(fr[0][0], bytes([0x40 | 4]), now + 100)   # lone end frame, next transfer ID
        self.assertEqual(got, [])
        self.assertEqual(r, -23)                                  # DC_RX_MISSED_START


class TransferIds(unittest.TestCase):
    def test_busy_descriptor_not_evicted(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r'''
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[8192] __attribute__((aligned(8)));
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 1;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    const uint8_t p[7] = {0};
    int32_t a = dc_publish(&n, 341, 0x1111, 16, p, 7, 1000000);
    int32_t b = dc_publish(&n, 342, 0x2222, 16, p, 7, 1500000);     /* slot busy: refused */
    int32_t c2 = dc_publish(&n, 342, 0x2222, 16, p, 7, 3100000);    /* idle 2.1 s: reused */
    printf("%d %d %d\n", (int)a, (int)b, (int)c2);
    return 0;
}
''')
        self.assertEqual(out.split(), ['1', '-10', '1'])


class Bootloader(unittest.TestCase):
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


class Interpreter(unittest.TestCase):
    def test_nonnegative_int_in_narrow_build(self):
        tmp = tempfile.mkdtemp()
        h = generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, codecs={'uavcan.protocol.NodeStatus': 'interpreter'})
        self.assertIn('#define DC_FEATURE_WIDE 0', h)
        out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    dc_value_t v[5] = {{DC_VALUE_INT, {.i = 3000000000LL}}, {DC_VALUE_UINT, {.u = 0}}, {DC_VALUE_UINT, {.u = 0}},
                       {DC_VALUE_UINT, {.u = 0}}, {DC_VALUE_UINT, {.u = 0}}};
    uint8_t out[16];
    dc_encode_values(&dronecan_schema, 0, DC_PART_MESSAGE, v, 5, out, sizeof out, true);
    printf("%u\n", (unsigned)(out[0] | (out[1] << 8) | (out[2] << 16) | ((uint32_t)out[3] << 24)));
    return 0;
}
''')
        self.assertEqual(out.strip(), '3000000000')

    def test_value_api_per_direction(self):
        for direction, present, absent in (('encode', 'dc_encode_values', 'dc_decode_values'),
                                           ('decode', 'dc_decode_values', 'dc_encode_values')):
            tmp = tempfile.mkdtemp()
            h = generate(tmp, {'uavcan.protocol.NodeStatus': direction},
                         codecs={'uavcan.protocol.NodeStatus': 'interpreter'})
            body = h[h.index('#if DC_FEATURE_VALUES'):]
            subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o',
                                                 os.path.join(tmp, 'x.o')])
            nm = subprocess.run(['nm', os.path.join(tmp, 'x.o')], capture_output=True, text=True).stdout
            self.assertIn(present, nm, direction)
            self.assertNotIn(absent + '\n', nm.replace('_bits', ''), direction)
            self.assertIn(absent, body)                  # declared, but only under its direction's switch

    def test_reflective_switch(self):
        tmp = tempfile.mkdtemp()
        h = generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, codecs={'uavcan.protocol.NodeStatus': 'interpreter'},
                     reflective=False)
        self.assertIn('#define DC_FEATURE_VALUES 0', h)
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o', os.path.join(tmp, 'x.o')])


class Generator(unittest.TestCase):
    def test_service_parts(self):
        for spec in ('request:encode', 'response:decode', 'request:decode+view'):
            for codecs in (None, {'uavcan.protocol.file.Read': 'interpreter'}):
                tmp = tempfile.mkdtemp()
                generate(tmp, {'uavcan.protocol.file.Read': spec}, codecs=codecs)
                subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o',
                                                     os.path.join(tmp, 'x.o')])

    def test_service_part_schema_passes_check(self):
        for spec in ('request:encode', 'response:decode'):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.file.Read': spec}, codecs={'uavcan.protocol.file.Read': 'interpreter'})
            out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) { printf("%d\n", dc_schema_check(dronecan_schema.blob, dronecan_schema.size)); return 0; }
''')
            self.assertEqual(out.strip(), '0', spec)

    def test_tao_variable_partial_item(self):
        """Fix2 with one ECEF item (maximum 1) and most of a second, variable-length one."""
        from sfwa_dronecan import values as V
        from sfwa_dronecan.runtime.codec import Codec, CodecError
        ns = dsdl.load([UAVCAN])
        fix2, ecef = ns.types['uavcan.equipment.gnss.Fix2'], ns.types['uavcan.equipment.gnss.ECEFPositionVelocity']

        def zero(part):
            out = {}
            for f in part.fields:
                t = f.type
                if f.name is None:
                    continue
                if t.category == 'compound':
                    out[f.name] = zero(t.request)
                elif t.category == 'array':
                    el = 0.0 if t.element.category == 'primitive' and t.element.kind == 'float' else 0
                    out[f.name] = [] if t.mode == 'dynamic' else [el] * t.max_size
                else:
                    out[f.name] = 0.0 if t.kind == 'float' else (False if t.kind == 'bool' else 0)
            return out

        m, e = zero(fix2.request), zero(ecef.request)
        e['covariance'] = [1.0, 2.0, 3.0]
        m['ecef_position_velocity'] = [e]
        c = Codec([fix2])
        base, _ = c.encode(fix2, 0, V.to_values(fix2, 'message', m), True)
        item, _ = Codec([ecef]).encode(ecef, 0, V.to_values(ecef, 'message', e), False)
        partial, extra = base + item[:-2], base + item     # partial: longer than the item's minimum size
        got = V.from_values(fix2, 'message', c.decode(fix2, 0, partial, True)[0])
        self.assertEqual(len(got['ecef_position_velocity']), 1)
        with self.assertRaises(CodecError):
            c.decode(fix2, 0, extra, True)
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.equipment.gnss.Fix2': 'decode'})
        prog = ['#include <stdio.h>', '#include "dronecan.h"', 'int main(void) {']
        for name, p in (('partial', partial), ('extra', extra)):
            prog.append('  { static const uint8_t b[] = {%s}; struct uavcan_equipment_gnss_Fix2 m;' % ', '.join(map(str, p)))
            prog.append('    int32_t r = dc_decode_uavcan_equipment_gnss_Fix2(b, sizeof b, &m, true);')
            prog.append('    printf("%d ", r >= 0 ? (int)m.ecef_position_velocity.len : (int)r); }')
        prog += ['  return 0;', '}']
        self.assertEqual(run_c(tmp, '\n'.join(prog) + '\n').split(), ['1', '-5'])

    # Unions inside TAO items: equal-width arms with an invalid tag value (3 arms), with none
    # (4 arms, 2 arms), at odd bit offsets, and as the item itself.
    UNION_DSDL = {
        'U3.uavcan': '@union\nuint6 a\nuint6 b\nuint6 c\n',
        'U4.uavcan': '@union\nuint6 a\nuint6 b\nuint6 c\nuint6 d\n',
        'U2.uavcan': '@union\nuint7 a\nint7 b\n',
        'Holder.uavcan': 'uint3 k\nU3 u\nU4 v\nU2 w\n',
        'Top.uavcan': 'uint8 y\nHolder[<=2] items\n',
        'Top3.uavcan': 'U3[<=1] items\n',
    }

    def test_full_tao_array_trial_item_differential(self):
        """Every type ending in a TAO array of structures, filled to its maximum and followed by
        each prefix of one more valid item, and by random bytes: the fast path's skip worker and
        the interpreter's trial decode must reach the same result (keep the items, too many, or
        a malformed item)."""
        import random
        from tao_cases import tao_struct_tails
        from test_roundtrip import DIRS, random_value
        from sfwa_dronecan import values as V
        from sfwa_dronecan.runtime.codec import Codec, CodecError
        custom = os.path.join(tempfile.mkdtemp(), 'sfwatest')
        os.makedirs(custom)
        for name, text in self.UNION_DSDL.items():
            with open(os.path.join(custom, name), 'w') as f:
                f.write(text)
        dirs = DIRS + [custom]
        ns = dsdl.load(dirs)
        cases = tao_struct_tails(ns)
        self.assertGreater(len(cases), 5)
        rng = random.Random(7)
        payloads = []                                   # (case index, payload)
        for ci, (t, pname, arr) in enumerate(cases):
            part = t.response if pname == 'response' else t.request
            for _ in range(4):
                value = {f.name: random_value(rng, f.type) for f in part.fields if f.name is not None}
                value[part.fields[-1].name] = [random_value(rng, arr.element) for _ in range(arr.max_size)]
                c = Codec([t])
                base, _ = c.encode(t, 1 if pname == 'response' else 0, V.to_values(t, pname, value), True)
                el = arr.element
                item, _ = Codec([el]).encode(el, 0, V.to_values(el, 'message', random_value(rng, el)), False)
                for k in range(len(item) + 1):
                    payloads.append((ci, base + item[:k]))
                payloads.append((ci, base + item + bytes([rng.randrange(256)])))
                for _ in range(8):                      # malformed suffixes
                    payloads.append((ci, base + bytes(rng.randrange(256) for _ in range(rng.randint(1, len(item) + 2)))))
        tmp = tempfile.mkdtemp()
        generate(tmp, {t.full_name: '%s:decode' % pname if t.kind == 'service' else 'decode'
                       for t, pname, _ in cases}, dirs=dirs)
        prog = ['#include <stdio.h>', '#include "dronecan.h"', 'int main(void) {']
        for ci, p in payloads:
            t, pname, _ = cases[ci]
            pre = cgen.prefix(t, pname)
            prog.append('  { static const uint8_t b[] = {%s}; static struct %s m;' % (', '.join(map(str, p)) or '0', pre))
            prog.append('    printf("%%d\\n", (int)dc_decode_%s(b, %d, &m, true)); }' % (pre, len(p)))
        prog += ['  return 0;', '}']
        fast = [int(x) for x in run_c(tmp, '\n'.join(prog) + '\n').split()]
        interp = []
        for ci, p in payloads:
            t, pname, _ = cases[ci]
            try:
                _, bits = Codec([t]).decode(t, 1 if pname == 'response' else 0, p, True)
                interp.append((bits + 7) // 8)
            except CodecError as ex:
                interp.append(ex.code)
        self.assertEqual(fast, interp)
        self.assertIn(-5, fast)                         # some trial items were complete
        self.assertIn(-4, fast)                         # some had a union tag naming no arm

    def test_tao_partial_item_at_maximum(self):
        for codecs in (None, {'uavcan.equipment.actuator.ArrayCommand': 'interpreter'}):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.equipment.actuator.ArrayCommand': 'both'}, codecs=codecs)
            out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    uint8_t b[64];
    for (int i = 0; i < 64; i++) b[i] = (uint8_t)i;
    const int lens[] = {60, 61, 63, 64};
    for (int k = 0; k < 4; k++) {
        struct uavcan_equipment_actuator_ArrayCommand m;
        int32_t r = dc_decode_uavcan_equipment_actuator_ArrayCommand(b, (size_t)lens[k], &m, true);
        printf("%d ", r >= 0 ? (int)m.commands.len : (int)r);
    }
    return 0;
}
''')
            self.assertEqual(out.split(), ['15', '15', '15', '-5'], codecs)

    def test_array_size_literals(self):
        tmp = tempfile.mkdtemp()
        os.makedirs(os.path.join(tmp, 'ns'))
        with open(os.path.join(tmp, 'ns', 'T.uavcan'), 'w') as f:
            f.write('uint8[0x10] a\nuint8[0b10] b\nuint8[+2] c\nuint8[<=0o7] d\nuint8[<0x10] e\n')
        with open(os.path.join(tmp, 'ns', 'Bad.uavcan'), 'w') as f:
            f.write('uint8[1.5] a\n')
        ns = dsdl.Namespace()
        ns.add_root(os.path.join(tmp, 'ns'))
        t = ns.get('ns.T')
        self.assertEqual([(f.type.mode, f.type.max_size) for f in t.request.fields],
                         [('static', 16), ('static', 2), ('static', 2), ('dynamic', 7), ('dynamic', 15)])
        with self.assertRaises(dsdl.DsdlError):
            ns.get('ns.Bad')



class FileServer(unittest.TestCase):
    def test_confined_to_roots(self):
        from dronecan.app.file_server import _try_resolve_relative_path as resolve
        tmp = tempfile.mkdtemp()
        root = os.path.join(tmp, 'firmware')
        os.makedirs(os.path.join(root, 'sub'))
        for path in (os.path.join(tmp, 'secret'), os.path.join(root, 'fw.bin'), os.path.join(root, 'sub', 'a.bin')):
            with open(path, 'w') as f:
                f.write('x')
        os.symlink(os.path.join(tmp, 'secret'), os.path.join(root, 'link'))
        self.assertEqual(resolve([root], 'fw.bin'), os.path.realpath(os.path.join(root, 'fw.bin')))
        self.assertEqual(resolve([root], 'sub/../sub/a.bin'), os.path.realpath(os.path.join(root, 'sub', 'a.bin')))
        for bad in ('../secret', os.path.join(tmp, 'secret'), 'link', '..', 'sub/../../secret'):
            self.assertIsNone(resolve([root], bad), bad)
        entry = os.path.join(root, 'fw.bin')            # a lookup entry naming a file
        self.assertIsNotNone(resolve([entry], 'fw.bin'))
        self.assertIsNone(resolve([entry], 'w.bin'))


class NodeAndApps(unittest.TestCase):
    def test_priority_zero(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        b = Node(bus.attach(), node_id=20, clock=clock)
        seen = []
        b.add_transfer_hook(lambda t: seen.append((t.payload._type.full_name, t.transfer_priority))
                            if t.direction == 'rx' else None)
        a.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1), priority=0)
        a.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None, priority=0)
        bus.run(0.2, nodes=[a, b])
        self.assertIn(('uavcan.protocol.debug.KeyValue', 0), seen)
        self.assertIn(('uavcan.protocol.GetNodeInfo', 0), seen)

    def test_allocator_range_ends(self):
        import ctypes
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock, CNodeLibrary
        from test_python import sim_node_library
        # (range, preferred ID, expected): both ends usable; a preference outside the range is not
        for low, high, preferred, expected in ((5, 5, 0, 5), (1, 1, 0, 1), (100, 125, 1, 100), (100, 125, 0, 125)):
            tmp = tempfile.mkdtemp()
            lib = sim_node_library(tmp)
            clock = VirtualClock()
            bus = VirtualBus(clock)
            server = Node(bus.attach(), node_id=127, clock=clock)
            monitor = dronecan.app.node_monitor.NodeMonitor(server)
            dronecan.app.dynamic_node_id.CentralizedServer(server, monitor, dynamic_node_id_range=(low, high))
            c = CNodeLibrary(bus, lib)
            c.lib.sim_set_preferred.argtypes = [ctypes.c_uint8]
            c.lib.sim_set_preferred(preferred)
            bus.run(6.0, nodes=[server])
            c.lib.sim_node_id.restype = ctypes.c_uint8
            self.assertEqual(c.lib.sim_node_id(), expected, (low, high, preferred))


class Drivers(unittest.TestCase):
    def test_slcan_standard_frame(self):
        from dronecan.driver import slcan
        from dronecan.driver.common import CANFrame

        class Conn:
            def __init__(self):
                self.out = b''

            def write(self, b):
                self.out += b

            def flush(self):
                pass

        w = slcan.TxWorker.__new__(slcan.TxWorker)
        w._conn = Conn()
        w._send_frame(CANFrame(0x123, bytearray([1, 2]), False))
        w._send_frame(CANFrame(0x1001550A, bytearray([3]), True))
        self.assertEqual(w._conn.out, b't12320102\rT1001550A103\r')

    def test_file_playback_spacing(self):
        import importlib
        import struct
        filedrv = importlib.import_module('dronecan.driver.file')
        from dronecan.dsdl import common
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, 'log.bin')
        with open(path, 'wb') as f:
            for t in (0.0, 10.0, 20.0):
                data = b'\x01'
                f.write(struct.pack('<HQHHHL', filedrv.FILE_MAGIC, int((100.0 + t) * 1e6),
                                    common.crc16_from_bytes(data), len(data), 0, 0x1001550A | (1 << 31)) + data)

        class Clock:
            now = 500.0

        real_time = filedrv.time

        class FakeTime:
            @staticmethod
            def monotonic():
                return Clock.now

            @staticmethod
            def time():
                return Clock.now

            @staticmethod
            def sleep(dt):
                Clock.now += dt

        filedrv.time = FakeTime
        try:
            d = filedrv.file(path, readonly=True, speedup=2)
            emitted = []
            while len(emitted) < 3 and Clock.now < 600:
                if d.receive(0.01) is not None:
                    emitted.append(round(Clock.now - 500.0, 1))
                else:
                    Clock.now += 0.01
            d.close()
        finally:
            filedrv.time = real_time
        self.assertEqual(emitted, [0.0, 5.0, 10.0])

    def test_file_playback_through_node(self):
        import importlib
        import struct
        import dronecan
        from dronecan import transport
        from dronecan.dsdl import common
        from dronecan.node import Node
        filedrv = importlib.import_module('dronecan.driver.file')
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, 'log.bin')
        with open(path, 'wb') as f:
            for k in range(2):                         # two multi-frame transfers, 1 s apart
                msg = dronecan.uavcan.protocol.debug.LogMessage(source='rec', text='recorded message %d' % k)
                frames = transport.Transfer(payload=msg, source_node_id=10, transfer_id=k, transfer_priority=16).to_frames()
                for i, fr in enumerate(frames):
                    data = bytes(fr.bytes)
                    t = 100.0 + k + 0.005 * i
                    f.write(struct.pack('<HQHHHL', filedrv.FILE_MAGIC, int(t * 1e6), common.crc16_from_bytes(data),
                                        len(data), 0, fr.message_id | (1 << 31)) + data)

        class FakeTime:
            now = 500.0

            @staticmethod
            def monotonic():
                return FakeTime.now

            @staticmethod
            def time():
                return FakeTime.now

            @staticmethod
            def sleep(dt):
                FakeTime.now += dt

        real_time = filedrv.time
        filedrv.time = FakeTime
        try:
            for speedup in (1, 2, -1):
                FakeTime.now = 500.0
                node = Node(filedrv.file(path, readonly=True, speedup=speedup), clock=FakeTime.monotonic)
                got = []
                node.add_handler(dronecan.uavcan.protocol.debug.LogMessage, lambda e: got.append(str(e.message.text)))
                while FakeTime.now < 504.0:
                    node.spin(0)
                    FakeTime.now += 0.001
                node.close()
                self.assertEqual(got, ['recorded message 0', 'recorded message 1'], speedup)
        finally:
            filedrv.time = real_time

    def test_python_can_standard_frames(self):
        from dronecan.driver import python_can
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')

        class Msg:
            arbitration_id, data, is_extended_id = 0x123, bytearray([1]), False

        class Bus:
            @staticmethod
            def recv(timeout=None):
                return Msg()

        d = python_can.PythonCAN.__new__(python_can.PythonCAN)
        d._bus = Bus()
        d._io_hooks = []
        d._check_write_feedback = lambda: None
        self.assertFalse(d.receive(0).extended)


class Anonymous(unittest.TestCase):
    def test_message_id_must_fit(self):
        from sfwa_dronecan.runtime.transport import Transport as T, MESSAGE, TransportError
        tx = T(lambda *a: None, node_id=0)
        self.assertEqual(tx.send(MESSAGE, 1, 0x1234, b'\x01\x02', 0), 1)
        with self.assertRaises(TransportError):
            tx.send(MESSAGE, 4, 0x1234, b'\x01\x02', 0)



class PythonLayer(unittest.TestCase):
    def setUp(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        self.dronecan, self.Node = dronecan, Node
        self.clock = VirtualClock()
        self.bus = VirtualBus(self.clock)

    def node(self, node_id=None, **kw):
        return self.Node(self.bus.attach(), node_id=node_id, clock=self.clock, **kw)

    def test_service_handlers_by_direction(self):
        dc = self.dronecan
        server = self.node(10, catch_handler_exceptions=False)
        client = self.node(20)
        monitor = self.node(30, catch_handler_exceptions=False)
        seen = []
        server.add_handler(dc.uavcan.protocol.GetNodeInfo,
                           lambda e: seen.append(('server sniffer', dc.is_response(e.response))), sniff_response=True)

        def monitor_server(e):
            seen.append(('monitor server', dc.is_request(e.request)))
            return dc.uavcan.protocol.GetNodeInfo.Response()
        monitor.add_handler(dc.uavcan.protocol.GetNodeInfo, monitor_server)
        monitor.add_handler(dc.uavcan.protocol.GetNodeInfo,
                            lambda e: seen.append(('monitor sniffer', dc.is_response(e.response))), sniff_response=True)
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, lambda e: None)
        self.bus.run(0.5, nodes=[server, client, monitor])
        # The server's sniffer never sees the request it serves; the monitor sniffs the response
        # without its own server handler being handed it.
        self.assertEqual(seen, [('monitor sniffer', True)])

    def test_anonymous_broadcast(self):
        dc = self.dronecan
        anon = self.node()
        listener = self.node(50)
        got = []
        listener.add_handler(dc.uavcan.protocol.dynamic_node_id.Allocation,
                             lambda e: got.append(e.transfer.source_node_id))
        anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True,
                                                                     unique_id=[1, 2, 3, 4, 5, 6]))
        self.bus.run(0.1, nodes=[anon, listener])
        self.assertEqual(got, [0])
        with self.assertRaises(dc.UAVCANException):          # ID 341 does not fit an anonymous CAN ID
            anon.broadcast(dc.uavcan.protocol.NodeStatus())
        with self.assertRaises(dc.UAVCANException):          # anonymous transfers are single-frame
            anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(unique_id=list(range(16))))

    def test_serial_closes_its_node(self):
        from dronecan.utility import DroneCANSerial
        s = DroneCANSerial('vbus:review-serial', 5, 0, node_id=100)
        driver = s.node.can_driver
        s.close()
        self.assertIsNone(s.node)
        self.assertTrue(driver._closed)
        s.close()                                            # again: no error

    def test_collector_length_expires(self):
        dc = self.dronecan
        sender = self.node(10)
        collector_node = self.node(20)
        col = dc.app.message_collector.MessageCollector(collector_node, dc.uavcan.protocol.debug.KeyValue, timeout=1.0)
        sender.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        self.bus.run(0.1, nodes=[sender, collector_node])
        self.assertEqual(len(col), 1)
        self.bus.run(2.0, nodes=[sender, collector_node])
        self.assertEqual(len(col), 0)
        self.assertEqual(list(col), [])

    def test_slice_assignment_capacity(self):
        dc = self.dronecan
        m = dc.uavcan.equipment.esc.RawCommand(cmd=[1, 2])
        limit = dc.get_dronecan_data_type(m.cmd).max_size
        with self.assertRaises(IndexError):
            m.cmd[:] = list(range(limit + 1))
        self.assertEqual(list(m.cmd), [1, 2])
        m.cmd[:] = list(range(limit))
        self.assertEqual(len(m.cmd), limit)


class ConfigAndSchema(unittest.TestCase):
    def test_wildcard_with_part_override_round_trips(self):
        import json
        spec = {'uavcan.protocol.file.Read': {'*': {'encode'}, 'response': {'decode'}}}
        cfg = config.Config('full', 'classic', False, spec)
        path = os.path.join(tempfile.mkdtemp(), 'c.json')
        with open(path, 'w') as f:
            json.dump(cfg.to_json(), f)
        back = config.Config.from_json(path)
        self.assertEqual(back.requested, spec)

    def test_message_id_65535(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwamax')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '65535.Max.uavcan'), 'w') as f:
            f.write('uint8 x\n')
        with open(os.path.join(ns_dir, 'NoId.uavcan'), 'w') as f:
            f.write('uint8 y\n')
        ns = dsdl.load([ns_dir])
        cfg = config.Config('full', 'classic', False, {'sfwamax.Max': {'*': {'encode', 'decode'}},
                                                       'sfwamax.NoId': {'*': {'encode', 'decode'}}},
                            {'sfwamax.Max': 'interpreter', 'sfwamax.NoId': 'interpreter'})
        header, source = cgen.generate(ns, config.Plan(ns, cfg))
        cgen.write(tmp, header, source)
        out = run_c(tmp, r"""
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    const int32_t t = dc_type_find(&dronecan_schema, DC_KIND_MESSAGE, 65535);
    printf("%d %d %d %d\n", dc_schema_check(dronecan_schema.blob, dronecan_schema.size), (int)(t >= 0 ? dc_type_id(&dronecan_schema, (uint16_t)t) : -2),
           (int)dc_type_id(&dronecan_schema, DC_TYPE_SFWAMAX_NOID), (int)t);
    return 0;
}
""")
        check, found_id, noid, t = out.split()
        self.assertEqual((check, found_id, noid), ('0', '65535', '-1'))



class DriversAndRequests(unittest.TestCase):
    def test_python_can_fd_flag(self):
        from dronecan.driver import python_can
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')

        class Msg:
            arbitration_id, data, is_extended_id, is_fd = 0x1001550A, bytearray(range(12)), True, True

        class Bus:
            @staticmethod
            def recv(timeout=None):
                return Msg()

        d = python_can.PythonCAN.__new__(python_can.PythonCAN)
        d._bus, d._io_hooks = Bus(), []
        d._check_write_feedback = lambda: None
        self.assertTrue(d.receive(0).canfd)

    def test_socketcan_fallback_socket(self):
        import ctypes
        import importlib
        sc = importlib.import_module('dronecan.driver.socketcan')
        if sc.NATIVE_SOCKETCAN:
            self.skipTest('native SocketCAN in use; the fallback is not compiled in')
        calls = []

        class FakeLibc:
            def socket(self, *a):
                calls.append(('socket',) + a)
                return 7

            def setsockopt(self, fd, level, opt, value, size):
                calls.append(('setsockopt', fd, level, opt))
                return 0

            def fcntl(self, *a):
                return 0

            def if_nametoindex(self, name):
                ctypes.set_errno(0)
                return 3

            def bind(self, *a):
                return 0

        real = sc.libc
        sc.libc = FakeLibc()
        try:
            sc.get_socket('can0')
        finally:
            sc.libc = real
        self.assertEqual(calls[0][1:], (sc.AF_CAN, __import__('socket').SOCK_RAW, sc.CAN_RAW))
        self.assertIn(('setsockopt', 7, sc.SOL_CAN_RAW, sc.CAN_RAW_FD_FRAMES), calls)

    def test_file_driver_waits_out_timeout(self):
        import importlib
        import struct
        from dronecan.dsdl import common
        filedrv = importlib.import_module('dronecan.driver.file')
        path = os.path.join(tempfile.mkdtemp(), 'log.bin')
        with open(path, 'wb') as f:
            for t in (0.0, 10.0):
                data = b'\x01'
                f.write(struct.pack('<HQHHHL', filedrv.FILE_MAGIC, int((100.0 + t) * 1e6),
                                    common.crc16_from_bytes(data), 1, 0, 0x1001550A | (1 << 31)) + data)

        class FakeTime:
            now = 500.0

            @staticmethod
            def monotonic():
                return FakeTime.now

            @staticmethod
            def time():
                return FakeTime.now

            @staticmethod
            def sleep(dt):
                FakeTime.now += dt

        real = filedrv.time
        filedrv.time = FakeTime
        try:
            d = filedrv.file(path, readonly=True)
            self.assertIsNotNone(d.receive(0.5))           # first frame is due now
            self.assertIsNone(d.receive(0.5))              # next one is 10 s away
            self.assertAlmostEqual(FakeTime.now, 500.5)    # ... and the timeout was waited out
            self.assertIsNotNone(d.receive(None))          # no timeout: block until it is due
            self.assertAlmostEqual(FakeTime.now, 510.0)
            d.close()
        finally:
            filedrv.time = real

    def test_serial_read_waits_for_timeout(self):
        import time
        from dronecan.utility import DroneCANSerial
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus
        bus = VirtualBus(name=None)
        node = Node(bus.attach(), node_id=100)
        s = DroneCANSerial('unused', 5, 0, node=node, timeout=0.2)
        t0 = time.monotonic()
        self.assertEqual(bytes(s.read(10)), b'')
        self.assertGreaterEqual(time.monotonic() - t0, 0.19)
        s.close()

    def test_outstanding_request_collision(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=20, clock=clock)
        req = dronecan.uavcan.protocol.param.GetSet.Request(index=0)   # nobody answers
        for _ in range(32):
            client.request(req, 10, lambda e: None, timeout=5.0)
        with self.assertRaises(dronecan.UAVCANException):
            client.request(req, 10, lambda e: None, timeout=5.0)
        with self.assertRaises(dronecan.UAVCANException):             # a different priority too
            client.request(req, 10, lambda e: None, priority=3, timeout=5.0)
        client.request(req, 11, lambda e: None, timeout=5.0)           # another server is fine

    def test_posix_serial_rejects_unsettable_rate(self):
        import pty
        from dronecan.driver import posix_serial
        try:
            master, slave = pty.openpty()
        except OSError:
            self.skipTest('no pseudo-terminals here')
        try:
            name = os.ttyname(slave)
            posix_serial.Serial(name, 115200).close()
            with self.assertRaises(posix_serial.SerialException):
                posix_serial.Serial(name, 1234567)
        finally:
            os.close(master)
            os.close(slave)


def _log(path, frames):
    """Write (time s, CAN ID, extended, data, fd) records in the log driver's format."""
    import struct
    import importlib
    from dronecan.dsdl import common
    filedrv = importlib.import_module('dronecan.driver.file')
    with open(path, 'wb') as f:
        for t, can_id, ext, data, fd in frames:
            f.write(struct.pack('<HQHHHL', filedrv.FILE_MAGIC, int(t * 1e6), common.crc16_from_bytes(data),
                                len(data), filedrv.FILE_FLAG_CANFD if fd else 0,
                                can_id | ((1 << 31) if ext else 0)) + data)


class FifthReview(unittest.TestCase):
    def setUp(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        self.dronecan, self.Node = dronecan, Node
        self.clock = VirtualClock()
        self.bus = VirtualBus(self.clock)

    def node(self, node_id=None, **kw):
        return self.Node(self.bus.attach(), node_id=node_id, clock=self.clock, **kw)

    def test_log_last_timestamp_and_bad_header(self):
        import importlib
        from dronecan.driver.common import DriverError
        filedrv = importlib.import_module('dronecan.driver.file')
        tmp = tempfile.mkdtemp()
        good = os.path.join(tmp, 'good.bin')
        _log(good, [(100.0, 0x1001550A, True, b'\x01', False), (102.5, 0x1001550A, True, b'\x02', False)])
        d = filedrv.file(good, readonly=True)
        self.assertEqual(d.get_start_timestamp(), 100.0)
        self.assertEqual(d.get_last_timestamp(), 102.5)
        d.close()
        # The CRC covers the data only (the format pydronecan writes), so a corrupt length or ID
        # has to be caught by the header itself.
        for name, frame in (('long', (1.0, 0x1001550A, True, bytes(9), False)),
                            ('std', (1.0, 0x1001550A, False, b'\x01', False))):
            path = os.path.join(tmp, name + '.bin')
            _log(path, [frame])
            with self.assertRaises(DriverError):
                filedrv.file(path, readonly=True)

    def test_python_can_optional_bitrate_and_backend_stamp(self):
        import time
        from dronecan.driver import python_can
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')
        import can
        made = []

        class Bus:
            def __init__(self, **kw):
                made.append(kw)

            def shutdown(self):
                pass

        real = can.interface.Bus
        can.interface.Bus = Bus
        try:
            d = python_can.PythonCAN('can0')
            d.close()
            python_can.PythonCAN('can0', bitrate=500000).close()
        finally:
            can.interface.Bus = real
        self.assertNotIn('bitrate', made[0])
        self.assertEqual(made[1]['bitrate'], 500000)

        stamp = time.time() - 0.25

        class Msg:
            arbitration_id, data, is_extended_id, timestamp = 0x1001550A, bytearray([1]), True, stamp

        class RecvBus:
            @staticmethod
            def recv(timeout=None):
                return Msg()

        d = python_can.PythonCAN.__new__(python_can.PythonCAN)
        d._bus, d._io_hooks = RecvBus(), []
        d._check_write_feedback = lambda: None
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        d._mono_to_real_estimator = TimestampEstimator()
        mono_before = time.monotonic()
        f = d.receive(0)
        self.assertEqual(f.ts_real, stamp)
        self.assertLess(f.ts_monotonic, mono_before - 0.2)

    def test_process_drivers_block(self):
        import importlib
        import queue
        import time
        mcast = importlib.import_module('dronecan.driver.mcast')
        calls = []

        class Q:
            def get(self, block=True, timeout=None):
                calls.append(timeout)
                if timeout:
                    time.sleep(timeout)
                raise queue.Empty

        d = mcast.mcast.__new__(mcast.mcast)
        d.rx_queue, d._io_hooks, d.proc = Q(), [], None
        t0 = time.monotonic()
        self.assertIsNone(d.receive(0.2))
        self.assertGreaterEqual(time.monotonic() - t0, 0.19)
        self.assertEqual(calls, [0.2])                 # one blocking wait, not a polling loop
        try:
            mavcan = importlib.import_module('dronecan.driver.mavcan')
        except ImportError:
            return
        calls.clear()
        m = mavcan.MAVCAN.__new__(mavcan.MAVCAN)
        m.rx_queue, m._io_hooks = Q(), []
        self.assertIsNone(m.receive(0.05))
        self.assertEqual(calls, [0.05])

    def test_json_string_like_arrays(self):
        from dronecan.introspect import to_json_compatible_object
        dc = self.dronecan
        r = dc.uavcan.protocol.GetNodeInfo.Response(name='org.sfwa.test')
        self.assertEqual(to_json_compatible_object(r)['name'], 'org.sfwa.test')
        r.name = [0x6f, 0x6b, 0x01]                       # not printable: stays a list
        self.assertEqual(to_json_compatible_object(r)['name'], [0x6f, 0x6b, 0x01])

    def test_messages_unhashable(self):
        dc = self.dronecan
        a = dc.uavcan.protocol.debug.KeyValue(key='k', value=1)
        self.assertEqual(a, dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        with self.assertRaises(TypeError):
            hash(a)

    def test_vbus_final_held_frame_processed(self):
        from sfwa_dronecan.vbus import Faults
        dc = self.dronecan
        self.bus.faults = Faults(reorder=1.0)              # every lone frame is held
        a, b = self.node(10), self.node(20)
        got = []
        b.add_handler(dc.uavcan.protocol.debug.KeyValue, lambda e: got.append(e.message.key))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='z', value=1))     # one frame
        self.bus.run(0.01, nodes=[a, b])
        self.assertEqual(got, ['z'])

    def test_node_monitor_close(self):
        dc = self.dronecan
        server, mon_node = self.node(10), self.node(30)
        before = len(mon_node._handler_dispatcher._handlers)
        monitor = dc.app.node_monitor.NodeMonitor(mon_node)
        self.assertEqual(len(mon_node._handler_dispatcher._handlers), before + 2)
        monitor.close()
        # Both handlers go, the GetNodeInfo response sniffer included.
        self.assertEqual(len(mon_node._handler_dispatcher._handlers), before)
        updates = []
        monitor.add_update_handler(updates.append)
        client = self.node(20)
        server.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: dc.uavcan.protocol.GetNodeInfo.Response())
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, lambda e: None)
        self.bus.run(0.5, nodes=[server, client, mon_node])
        self.assertEqual(updates, [])

    def test_zero_timestamps_kept(self):
        from dronecan.driver.common import CANFrame
        f = CANFrame(0x123, bytearray([1]), False, ts_monotonic=0.0, ts_real=0.0)
        self.assertEqual((f.ts_monotonic, f.ts_real), (0.0, 0.0))

    def test_spin_counts_every_frame(self):
        from sfwa_dronecan.vbus import VirtualBus
        dc = self.dronecan
        bus = VirtualBus()                         # nodes on the real clock: spin() waits it out
        a, b = self.Node(bus.attach(), node_id=10), self.Node(bus.attach(), node_id=20)
        for i in range(3):
            a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k%d' % i, value=i))
        # The first read takes one frame; the rest arrive in later iterations of the same spin.
        self.assertEqual(b.spin(0.05), 3)

    def test_socketcan_fallback_sends_fd_whole(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        # In a child without socket.CAN_RAW, so the ctypes fallback is the one compiled in.
        script = """
import importlib, socket
if hasattr(socket, 'CAN_RAW'):
    del socket.CAN_RAW
sc = importlib.import_module('dronecan.driver.socketcan')
assert not sc.NATIVE_SOCKETCAN
written = []
class FakeLibc:
    def write(self, fd, buf, n):
        written.append(n)
        return n
sc.libc = FakeLibc()
s = sc.CANSocket(5)
s.send(bytes(72))
s.send(bytes(16))
print(written)
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, check=True)
        self.assertEqual(out.stdout.strip(), '[72, 16]')

    def test_slcan_standard_fd_record(self):
        import queue
        from dronecan.driver import slcan
        w = slcan.RxWorker(type('Conn', (), {'timeout': None})(), queue.Queue(), None, None, lambda: False)
        w._process_slcan_line(b'd1239' + b'00' * 12, 1.0, 2.0)
        f = w._output_queue.get_nowait()
        self.assertEqual((f.id, f.extended, f.canfd, len(f.data)), (0x123, False, True, 12))

    def test_c_request_refuses_pending_transfer_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[65536] __attribute__((aligned(8)));
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; }
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 64; c.tid_slots = 2; c.pending_requests = 40;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    int32_t r = 0;
    for (int i = 0; i < 32; i++) r = dc_request(&n, 20, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    int32_t wrapped = dc_request(&n, 20, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    int32_t other = dc_request(&n, 21, 1, 0xEE, 16, NULL, 0, 1000000, h, NULL);
    printf("%d %d %d\n", (int)r, (int)wrapped, (int)other);
    return 0;
}
""")
        self.assertEqual(out.split(), ['31', '-10', '0'])

    def test_raising_response_callback_retires_request(self):
        dc = self.dronecan
        server, client = self.node(10), self.node(20)
        server.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: dc.uavcan.protocol.GetNodeInfo.Response())

        def boom(e):
            raise RuntimeError('callback failed')
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, boom)
        with self.assertRaises(RuntimeError):
            self.bus.run(0.5, nodes=[server, client])
        self.assertEqual(client._outstanding_requests, {})
        self.assertEqual(client._outstanding_request_callbacks, {})

    def test_get_info_size_without_reading(self):
        import builtins
        dc = self.dronecan
        root = tempfile.mkdtemp()
        with open(os.path.join(root, 'fw.bin'), 'wb') as f:
            f.truncate(256 * 1024 * 1024)                  # sparse: nothing to read
        server, client = self.node(10), self.node(20)
        dc.app.file_server.FileServer(server, [root])
        got = []
        client.request(dc.uavcan.protocol.file.GetInfo.Request(path=dc.uavcan.protocol.file.Path(path='fw.bin')),
                       10, lambda e: got.append(e.response))
        real_open = builtins.open
        reads = []

        class Tracking:
            def __init__(self, f):
                self.f = f

            def __enter__(self):
                return self

            def __exit__(self, *a):
                self.f.close()

            def __getattr__(self, name):
                if name == 'read':
                    reads.append(name)
                return getattr(self.f, name)

        builtins.open = lambda *a, **kw: Tracking(real_open(*a, **kw))
        try:
            self.bus.run(0.5, nodes=[server, client])
        finally:
            builtins.open = real_open
        self.assertEqual(got[0].size, 256 * 1024 * 1024)
        self.assertEqual(reads, [])

    def test_native_cache_key_names_target(self):
        import platform
        from sfwa_dronecan.runtime import native
        _, files = native._sources()
        here = native._source_hash(files)
        real = platform.machine
        platform.machine = lambda: 'other-arch'
        try:
            self.assertNotEqual(native._source_hash(files), here)
        finally:
            platform.machine = real

    def test_hash_inside_character_literal(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwahash')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20000.Hash.uavcan'), 'w') as f:
            f.write("uint8 HASH = '#'   # a comment\nuint8 QUOTE = '\\''  # it's quoted\nuint8 x  # a field\n")
        ns = dsdl.load([ns_dir])
        t = ns.get('sfwahash.Hash')
        self.assertEqual([(c.name, c.value) for c in t.request.constants], [('HASH', 35), ('QUOTE', 39)])
        self.assertEqual([f.name for f in t.request.fields], ['x'])

    def test_mppt_loaded_by_default(self):
        dc = self.dronecan
        self.assertTrue(any(n.startswith('mppt.') for n in dc.TYPENAMES))
        self.assertTrue(hasattr(dc, 'mppt'))


class SixthReview(unittest.TestCase):
    def test_c_services_and_node_limits(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                       'uavcan.protocol.dynamic_node_id.Allocation': 'both'},
                 frame='both', services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
static unsigned drain(dc_node_t* n, uint64_t now) {
    unsigned k = 0;
    while (dc_tx_peek(n, 0, now) != NULL) { dc_tx_pop(n, 0); k++; }
    return k;
}
static void name(dc_services_t* s, const char* v) {
    memset(s, 0, sizeof *s);
    s->info.name.len = (uint8_t)strlen(v);
    memcpy(s->info.name.data, v, s->info.name.len);
}
int main(void) {
    dc_node_t n; dc_node_config_t c;
    /* 1. A transmit mask naming only interfaces the node lacks. */
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_tx_t x; memset(&x, 0, sizeof x);
    const uint8_t p[2] = {1, 2};
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = p; x.length = 2;
    x.iface_mask = 2;
    printf("mask %d %u\n", (int)dc_send(&n, &x, 1000000), drain(&n, 1000000));
    /* 2. CAN FD padding pushing a receive buffer past 16 bits. */
    dc_subscription_t sub; memset(&sub, 0, sizeof sub);
    sub.transfer = DC_TRANSFER_MESSAGE; sub.data_type_id = 20000; sub.crc_seed = 1;
    dc_node_config_t big = c; big.subscriptions = &sub; big.subscription_count = 1;
    sub.max_payload = 65535;
    size_t need = dc_node_arena_size(&big);
    void* a = aligned_alloc(8, (need + 65536 + 7) & ~(size_t)7);
    printf("fd65535 %d\n", dc_node_init(&n, &big, a, (need + 65536 + 7) & ~(size_t)7));
    sub.max_payload = 65472;
    need = dc_node_arena_size(&big);
    printf("fd65472 %d\n", dc_node_init(&n, &big, a, need));
    free(a);
    /* 3. GetNodeInfo answered from each instance's own buffer. */
    static dc_services_t s1, s2;
    name(&s1, "org.sfwa.one"); name(&s2, "org.sfwa.second");
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 32; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 3;
    dc_services_init(&s1, &n, 1000000);
    dc_services_init(&s2, &n, 1000000);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    req.source = 20; req.destination = 10; req.priority = 30; req.timestamp_us = 1000000;
    dc_services_on_get_node_info(&n, &req, &s1);
    dc_services_on_get_node_info(&n, &req, &s2);
    static uint8_t want[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&s1.info, want, 1);
    const int ok = len > 0 && memcmp(s1.response, want, (size_t)len) == 0;   /* s2 did not overwrite it */
    printf("info %d\n", ok);
    drain(&n, 1000000);
    /* 4. A late tick with both the follow-up and the next request due sends one stage. */
    static dc_services_t s3;
    name(&s3, "org.sfwa.anon");
    s3.random = rnd;
    memset(&c, 0, sizeof c);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 4;
    dc_services_init(&s3, &n, 1000000);
    s3.followup_pending = true; s3.followup_offset = 6; s3.followup_at_us = 1100000;
    s3.request_at_us = 1200000;
    dc_services_tick(&s3, 5000000);
    printf("stages %u %d\n", drain(&n, 5000000), s3.request_at_us > 5000000);
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['mask -1 0', 'fd65535 -1', 'fd65472 0', 'info 1', 'stages 1 1'])

    def test_empty_payload_transfer_complete(self):
        import dronecan
        from dronecan import transport
        t = transport.Transfer(payload=dronecan.uavcan.protocol.GetNodeInfo.Request(), source_node_id=20,
                               dest_node_id=10, transfer_id=0, service_not_message=True,
                               request_not_response=True)
        self.assertEqual(bytes(t.payload), b'')
        self.assertTrue(t.is_complete)
        self.assertFalse(transport.Transfer().is_complete)
        # A received one too.
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
        seen = []
        b.add_transfer_hook(lambda tr: seen.append(tr.is_complete) if tr.direction == 'rx' else None)
        a.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None)
        bus.run(0.1, nodes=[a, b])
        self.assertEqual(seen[:1], [True])

    def test_firmware_progress_only_from_own_image(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        progress = []
        up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image,
                                                          on_progress=lambda o, n: progress.append(o))

        def read(path, offset):
            t = transport.Transfer()           # as received: the payload is the decoded request
            t.payload = dronecan.uavcan.protocol.file.Read.Request(
                path=dronecan.uavcan.protocol.file.Path(path=path), offset=offset)
            t.source_node_id, t.dest_node_id, t.service_not_message, t.request_not_response = 42, 10, True, True
            t.direction = 'rx'
            up._on_transfer(t)

        read('fw.bin', 100)                   # before the node accepted the update
        up.state = 'updating'
        read('other.bin', 200)                # an unrelated file
        self.assertEqual((progress, up.read_offset, up._saw_update_mode), ([], 0, False))
        read('fw.bin', 300)
        self.assertEqual((progress, up.read_offset), ([300], 300))


class SeventhReview(unittest.TestCase):
    def setUp(self):
        import dronecan
        self.dc = dronecan

    def test_socketcan_fallback_interface_name(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        script = """
import ctypes, importlib, socket
if hasattr(socket, 'CAN_RAW'):
    del socket.CAN_RAW
sc = importlib.import_module('dronecan.driver.socketcan')
real = sc.libc
print(real.if_nametoindex.argtypes == [ctypes.c_char_p])
print(real.if_nametoindex('lo'.encode()) > 0)          # the real call resolves an interface
names = []
class FakeLibc:
    def socket(self, *a): return 7
    def setsockopt(self, *a): return 0
    def fcntl(self, *a): return 0
    def if_nametoindex(self, name):
        names.append(name)
        return 0 if name == b'nosuch0' else 3
    def bind(self, *a): return 0
    def close(self, fd): pass                 # a failed open closes its socket
sc.libc = FakeLibc()
sc.get_socket('can0')
try:
    sc.get_socket('nosuch0')
    print('no error')
except sc.DriverError:
    print('refused')
print(names)
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, check=True)
        self.assertEqual(out.stdout.split('\n')[:4], ['True', 'True', 'refused', "[b'can0', b'nosuch0']"])

    def test_canard_shim_fd_buffer_limit(self):
        tmp = tempfile.mkdtemp()
        with open(os.path.join(tmp, 'c.c'), 'w') as f:
            f.write('#define DC_FRAME_FD 1\n#define DC_FEATURE_DYNAMIC 1\n#define DC_FEATURE_CANARD_SHIM 1\n'
                    '#define DC_CANARD_BUFFER_SIZE 65535U\n#include "dc_canard.c"\n')
        core = cgen.core_dir()
        r = subprocess.run([CC, '-std=c11', '-fsyntax-only', '-I', core, os.path.join(tmp, 'c.c')],
                           capture_output=True, text=True)
        self.assertIn('cannot hold CAN FD padding', r.stderr)
        # The generator refuses the configuration before that.
        ns_dir = os.path.join(tmp, 'sfwabig')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20004.Big.uavcan'), 'w') as f:
            f.write('uint8[<65500] data\n')
        with self.assertRaises(ValueError):
            generate(tempfile.mkdtemp(), {'sfwabig.Big': 'both'}, dirs=[ns_dir], frame='both', dsdlc=True,
                     canard_shim=True)
        generate(tempfile.mkdtemp(), {'sfwabig.Big': 'both'}, dirs=[ns_dir], frame='classic', dsdlc=True,
                 canard_shim=True)

    def test_frame_format_left_out_of_build(self):
        for frame, fd_flag, expect in (('classic', 1, 'refused'), ('fd', 0, 'refused'), ('both', 1, 'delivered')):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame=frame)
            out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[8192];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
int main(void) {
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 341, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 7, 1, h, NULL}};
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (341UL << 8) | 20U; f.len = 8; f.data[7] = 0xC0; f.flags = FDFLAG;
    dc_rx_frame(&n, &f, 1000000);
    printf("%s\n", got ? "delivered" : "refused");
    return 0;
}
""".replace('FDFLAG', 'DC_FRAME_FLAG_FD' if fd_flag else '0'))
            self.assertEqual(out.strip(), expect, frame)

    def test_static_arrays_keep_their_size(self):
        dc = self.dc
        m = dc.uavcan.equipment.ahrs.Solution()
        q = m.orientation_xyzw                          # float16[4]
        del q[0]
        with self.assertRaises(ValueError):             # sent with 4 items: not silently padded
            m._payload(True)
        q.append(0.0)                                   # rebuilt in place (pydronecan's idiom): fine
        m._payload(True)
        q.clear()
        with self.assertRaises(ValueError):
            m._payload(True)
        m.orientation_xyzw = [1.0, 2.0]                 # field assignment pads, visibly
        self.assertEqual(list(m.orientation_xyzw), [1.0, 2.0, 0.0, 0.0])
        m._payload(True)
        with self.assertRaises(AttributeError):
            m.orientation_xyzw = [0.0] * 5
        q = m.orientation_xyzw
        q.from_bytes(b'')                               # from_bytes() pads as well
        self.assertEqual(len(q), 4)

    def test_compound_elements_are_copied(self):
        dc = self.dc
        m = dc.uavcan.protocol.param.GetSet.Response()
        cmd = dc.uavcan.equipment.actuator.ArrayCommand()
        item = dc.uavcan.equipment.actuator.Command(actuator_id=1, command_value=0.5)
        cmd.commands.append(item)
        item.actuator_id = 2
        cmd.commands.append(item)
        item.actuator_id = 3
        self.assertEqual([c.actuator_id for c in cmd.commands], [1, 2])
        with self.assertRaises(ValueError):
            cmd.commands.append(m)                      # not an actuator.Command

    def test_destination_out_of_range_sends_nothing(self):
        dc = self.dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        b = Node(bus.attach(), node_id=1, clock=clock)
        seen = []
        b.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: seen.append(e) or dc.uavcan.protocol.GetNodeInfo.Response())
        for bad in (257, 0, 128, -1):
            with self.assertRaises(dc.UAVCANException):
                a.request(dc.uavcan.protocol.GetNodeInfo.Request(), bad, lambda e: None)
            with self.assertRaises(dc.UAVCANException):
                a.respond(dc.uavcan.protocol.GetNodeInfo.Response(), bad, 0, 16)
        bus.run(0.2, nodes=[a, b])
        self.assertEqual((seen, bus.frames), ([], 0))
        self.assertEqual(a._outstanding_requests, {})

    def test_c_keyword_field_names(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwakw')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20001.Keywords.uavcan'), 'w') as f:
            f.write('uint8 switch\nfloat32 class\nuint8[<4] default\nuint16 x\n')
        with open(os.path.join(ns_dir, 'Choice.uavcan'), 'w') as f:
            f.write('@union\nuint8 int\nuint16 new\n')
        with open(os.path.join(ns_dir, '20002.Holder.uavcan'), 'w') as f:
            f.write('Choice choice\nuint8 delete\n')
        for codecs in (None, {'sfwakw.Keywords': 'fast', 'sfwakw.Holder': 'fast'}):
            out = tempfile.mkdtemp()
            generate(out, {'sfwakw.Keywords': 'both', 'sfwakw.Holder': 'both'}, dirs=[ns_dir], codecs=codecs)
            got = run_c(out, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    struct sfwakw_Keywords k, back; memset(&k, 0, sizeof k); memset(&back, 0, sizeof back);
    k.switch_ = 7; k.class_ = 1.5f; k.default_.len = 2; k.default_.data[1] = 9; k.x = 300;
    uint8_t buf[SFWAKW_KEYWORDS_MAX_SIZE];
    int32_t n = dc_encode_sfwakw_Keywords(&k, buf, 1);
    if (n < 0 || dc_decode_sfwakw_Keywords(buf, (size_t)n, &back, 1) < 0) return 2;
    struct sfwakw_Holder h, hb; memset(&h, 0, sizeof h); memset(&hb, 0, sizeof hb);
    h.choice.union_tag = SFWAKW_CHOICE_NEW; h.choice.new_ = 513; h.delete_ = 4;
    uint8_t hbuf[SFWAKW_HOLDER_MAX_SIZE];
    n = dc_encode_sfwakw_Holder(&h, hbuf, 1);
    if (n < 0 || dc_decode_sfwakw_Holder(hbuf, (size_t)n, &hb, 1) < 0) return 3;
    printf("%d %.1f %d %d %d %d %d\n", back.switch_, (double)back.class_, back.default_.len, back.default_.data[1],
           back.x, hb.choice.new_, hb.delete_);
    return 0;
}
""")
            self.assertEqual(got.strip(), '7 1.5 2 9 300 513 4', codecs)
        # Escaping must not make two members collide.
        with open(os.path.join(ns_dir, '20003.Clash.uavcan'), 'w') as f:
            f.write('uint8 switch\nuint8 switch_\n')
        with self.assertRaises(ValueError):
            generate(tempfile.mkdtemp(), {'sfwakw.Clash': 'both'}, dirs=[ns_dir])

    def test_allocation_server_single_stage_fd(self):
        dc = self.dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        server = Node(bus.attach(), node_id=127, clock=clock)
        monitor = dc.app.node_monitor.NodeMonitor(server)
        dc.app.dynamic_node_id.CentralizedServer(server, monitor)
        anon = Node(bus.attach(), node_id=None, clock=clock)
        uid = list(range(1, 17))
        got = []
        anon.add_handler(dc.uavcan.protocol.dynamic_node_id.Allocation, lambda e: got.append(
            (e.message.node_id, list(e.message.unique_id))))
        anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True, unique_id=uid),
                       canfd=True)
        bus.run(0.2, nodes=[server, anon])
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0][1], uid)
        self.assertNotEqual(got[0][0], 0)


class EighthReview(unittest.TestCase):
    def test_c_empty_payload_and_early_timestamps(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both'},
                 frame='both', services=('node',))
        src = os.path.join(tmp, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
int main(void) {
    dc_node_t n; dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    /* An empty transfer with no payload pointer: no copy from NULL (UBSan stops on one). */
    dc_tx_t x; memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = NULL; x.length = 0;
    printf("empty %d\n", (int)dc_send(&n, &x, 1000000));
    x.fd = true;
    printf("emptyfd %d\n", (int)dc_send(&n, &x, 1000000));
    /* A request stamped before the services started (drained late) leaves the uptime alone. */
    static dc_services_t s; memset(&s, 0, sizeof s);
    dc_services_init(&s, &n, 5000000);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    req.source = 20; req.destination = 10; req.priority = 30; req.timestamp_us = 1000000;
    dc_services_on_get_node_info(&n, &req, &s);
    printf("uptime %u\n", (unsigned)s.info.status.uptime_sec);
    req.timestamp_us = 7500000;
    dc_services_on_get_node_info(&n, &req, &s);
    printf("uptime %u\n", (unsigned)s.info.status.uptime_sec);
    return 0;
}
""")
        exe = os.path.join(tmp, 't')
        subprocess.check_call([CC] + WARN + ['-g', '-O1', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                                             '-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
        try:
            r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:
            self.fail('the uptime count ran on from an early timestamp')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.splitlines(), ['empty 1', 'emptyfd 1', 'uptime 0', 'uptime 2'])

    def test_transport_checks_ranges_before_narrowing(self):
        from sfwa_dronecan.runtime import transport as ct
        t = ct.Transport(lambda *a: None, node_id=10)
        try:
            bad = [dict(destination=257), dict(destination=0), dict(destination=128), dict(destination=-1),
                   dict(priority=256), dict(priority=32), dict(iface_mask=256), dict(transfer_id=-1)]
            for kw in bad:
                args = dict(transfer=ct.REQUEST, data_type_id=1, crc_seed=0x1234, payload=b'', transfer_id=0,
                            destination=20)
                args.update(kw)
                with self.assertRaises(ct.TransportError, msg=kw):
                    t.send(**args)
            for kw in (dict(transfer=3), dict(data_type_id=0x10000), dict(crc_seed=0x10000),
                       dict(destination=300)):
                args = dict(transfer=ct.MESSAGE, data_type_id=20000, crc_seed=0x1234, payload=b'', transfer_id=0)
                args.update(kw)
                with self.assertRaises(ct.TransportError, msg=kw):
                    t.send(**args)
            self.assertEqual(t.drain(), [])                         # nothing went out, least of all to node 1
            self.assertEqual(t.send(ct.REQUEST, 1, 0x1234, b'', 0, destination=20), 1)
            self.assertEqual(len(t.drain()), 1)
            with self.assertRaises(ct.TransportError):
                t.set_node_id(266)
            with self.assertRaises(ct.TransportError):
                t.rx(0x1000, b'\xc0', 0, iface=256)
        finally:
            t.close()
        for kw in (dict(node_id=138), dict(buffer_size=ct.MAX_BUFFER_SIZE + 1), dict(tx_capacity=0x10000),
                   dict(blocks=0x10000)):
            with self.assertRaises(ct.TransportError, msg=kw):
                ct.Transport(lambda *a: None, **kw)

    def test_transport_fd_padding_room(self):
        from sfwa_dronecan.runtime import transport as ct
        n = ct.MAX_BUFFER_SIZE                   # its last CAN FD frame needs 2 bytes of padding
        payload = bytes(i & 0xFF for i in range(n))
        tx = ct.Transport(lambda *a: None, node_id=10, fd=True, tx_capacity=1100, blocks=1200, buffer_size=64,
                          promiscuous=False)
        rx = ct.Transport(lambda tr, dtid, src: 0x1234, node_id=20, fd=True, blocks=8000, buffer_size=n)
        try:
            frames = tx.send(ct.MESSAGE, 20000, 0x1234, payload, 0, fd=True)
            got, last = [], None
            for i, f in enumerate(tx.drain()):
                last, out = rx.rx(f.id, f.data, 1000 + i, fd=f.fd)
                got += out
            self.assertEqual(len(got), 1, ct.RX_RESULTS.get(last, last))
            self.assertEqual(got[0].payload[:n], payload)
            self.assertGreater(frames, 1000)
        finally:
            tx.close()
            rx.close()

    def test_from_frames_keeps_payload_bytes(self):
        import dronecan
        from dronecan import transport
        for canfd in (False, True):
            m = dronecan.uavcan.protocol.debug.LogMessage(text='frames ' * 12, source='review')
            t = transport.Transfer(payload=m, source_node_id=20, transfer_id=3, canfd=canfd)
            wire = bytes(t.payload_bytes)
            back = transport.Transfer()
            back.from_frames(t.to_frames())
            self.assertEqual(bytes(back.payload_bytes)[:len(wire)], wire)
            self.assertEqual(back.payload.text.decode() if hasattr(back.payload.text, 'decode') else
                             str(back.payload.text), 'frames ' * 12)

    def test_socketcan_fallback_raises_write_errors(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        script = """
import ctypes, errno, importlib, socket
if hasattr(socket, 'CAN_RAW'):
    del socket.CAN_RAW
sc = importlib.import_module('dronecan.driver.socketcan')
class FakeLibc:
    def write(self, fd, buf, n):
        ctypes.set_errno(errno.ENOBUFS)
        return -1
    def read(self, fd, buf, n):
        ctypes.set_errno(errno.EAGAIN)
        return -1
sc.libc = FakeLibc()
s = sc.CANSocket(5)
for call in (lambda: s.send(b'\\x00' * 16), lambda: s.recv(72)):
    try:
        print('returned', call())
    except OSError as ex:
        print(errno.errorcode[ex.errno])
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, check=True)
        self.assertEqual(out.stdout.split(), ['ENOBUFS', 'EAGAIN'])

    def test_mcast_full_queue_keeps_worker(self):
        import errno
        import importlib
        import queue
        import socket
        import struct
        import threading
        import time
        import types
        mcast = importlib.import_module('dronecan.driver.mcast')
        packets = []

        class FakeSock:
            def __init__(self, *a):
                pass

            def setsockopt(self, *a):
                pass

            bind = setblocking = connect = close = send = setsockopt

            def getsockname(self):
                return ('127.0.0.1', 1)

            def fileno(self):
                return 0

            def recvfrom(self, n):
                if not packets:
                    raise OSError(errno.EAGAIN, 'empty')
                return packets.pop(0), ('127.0.0.1', 2)

        fake = types.SimpleNamespace(**{k: getattr(socket, k) for k in dir(socket) if k.isupper()})
        fake.socket, fake.error, fake.inet_aton = FakeSock, OSError, socket.inet_aton

        def packet(can_id):
            body = struct.pack('<HI', 0, can_id | (1 << 31)) + b'\xc0'
            return struct.pack('<HH', mcast.MCAST_MAGIC, mcast.common.crc16_from_bytes(body)) + body

        rx, tx, stop = queue.Queue(maxsize=2), queue.Queue(), queue.Queue()
        saved = mcast.socket, mcast.select, mcast.signal
        mcast.socket = fake
        mcast.select = types.SimpleNamespace(select=lambda *a: None)
        mcast.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)   # not main thread
        packets.extend(packet(100 + i) for i in range(5))
        worker = threading.Thread(target=mcast.io_process, args=('mcast:0', tx, rx, stop, os.getpid()), daemon=True)
        try:
            with self.assertLogs('dronecan.driver', 'WARNING'):
                worker.start()
                deadline = time.monotonic() + 10
                while (packets or not rx.full()) and time.monotonic() < deadline:
                    time.sleep(0.01)
                time.sleep(0.1)
            self.assertTrue(worker.is_alive())
            self.assertEqual([rx.get_nowait().id for _ in range(2)], [100, 101])   # the rest were dropped
            packets.append(packet(200))
            self.assertEqual(rx.get(timeout=10).id, 200)                           # and frames still flow
        finally:
            stop.put('QUIT')
            worker.join(5)
            mcast.socket, mcast.select, mcast.signal = saved

    def test_param_get_by_name_has_no_index(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        GetSet = dronecan.uavcan.protocol.param.GetSet

        class FakeNode:
            def request(self, payload, target, callback, priority=None, timeout=None):
                r = GetSet.Response(name='speed')
                r.value.integer_value = 3
                callback(types.SimpleNamespace(response=r))

        got = []
        client = ParamClient(FakeNode(), 20)
        client.get('speed', got.append)
        client.get(0, got.append)
        self.assertEqual([(p.index, p.name, p.value) for p in got], [(None, 'speed', 3), (0, 'speed', 3)])

    def test_union_and_constant_names_that_collide_in_c(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwacase')
        os.makedirs(ns_dir)
        sources = {'Case': '@union\nuint8 x\nuint16 X\n', 'Macro': '@union\nuint8 max_size\nuint16 b\n',
                   'Const': '@union\nuint8 A = 1\nuint8 a\nuint16 b\n', 'Twice': 'uint8 K = 1\nuint8 k = 2\nuint8 v\n',
                   'Fine': '@union\nuint8 x\nuint16 y\n'}
        for i, (name, text) in enumerate(sorted(sources.items())):
            with open(os.path.join(ns_dir, '%d.%s.uavcan' % (20010 + i, name)), 'w') as f:
                f.write(text)
        for name in ('Case', 'Macro', 'Const', 'Twice'):
            with self.assertRaises(ValueError, msg=name):
                generate(tempfile.mkdtemp(), {'sfwacase.' + name: 'both'}, dirs=[ns_dir])
        out = tempfile.mkdtemp()
        generate(out, {'sfwacase.Fine': 'both'}, dirs=[ns_dir])
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(out, 'dronecan.c'), '-o', os.path.join(out, 'x.o')])

    def test_slcan_record_length_matches_dlc(self):
        import queue
        from dronecan.driver import slcan
        from dronecan.driver.common import DriverError
        stamp = type('Stamp', (), {'update': lambda self, hw, local: local})()
        w = slcan.RxWorker(type('Conn', (), {'timeout': None})(), queue.Queue(), stamp, stamp, lambda: False)
        for bad in (b't1238' + b'00' * 7, b't1238' + b'00' * 7 + b'0', b't1238' + b'00' * 8 + b'12',
                    b'T123456788' + b'11' * 3, b'D123456789' + b'00' * 11, b't12', b'T1234'):
            with self.assertRaises(DriverError, msg=bad):
                w._process_slcan_line(bad, 1.0, 2.0)
        self.assertTrue(w._output_queue.empty())
        w._process_slcan_line(b't1238' + b'00' * 8, 1.0, 2.0)
        w._process_slcan_line(b't1232abcd' + b'1234', 1.0, 2.0)             # with a timestamp
        a, b = w._output_queue.get_nowait(), w._output_queue.get_nowait()
        self.assertEqual((len(a.data), bytes(b.data)), (8, b'\xab\xcd'))


class NinthReview(unittest.TestCase):
    def test_c_older_frames_keep_sessions(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena_a[8192], arena_b[8192], arena_r[16384];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
static bool accept(dc_node_t* n, uint8_t tr, uint16_t dtid, uint8_t src, uint16_t* seed) {
    (void)n; (void)tr; (void)src;
    if (dtid != 20000) return false;
    *seed = 0x1234;
    return true;
}
static int take(dc_node_t* n, dc_frame_t* out) {
    int k = 0;
    const dc_frame_t* f;
    while (k < 4 && (f = dc_tx_peek(n, 0, 0)) != NULL) {
        out[k] = *f;
        out[k++].iface = 0;     /* received on interface 0 (iface holds a mask on transmit) */
        dc_tx_pop(n, 0);
    }
    return k;
}
static void sender(dc_node_t* n, uint8_t* arena, size_t size, uint8_t id) {
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = id; c.tx_capacity = 8; c.tid_slots = 2;
    dc_node_init(n, &c, arena, size);
}
int main(void) {
    static const uint8_t p[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    dc_node_t a, b, r;
    dc_frame_t fa[4], fb[4];
    sender(&a, arena_a, sizeof arena_a, 20);
    sender(&b, arena_b, sizeof arena_b, 21);
    dc_publish(&a, 20000, 0x1234, 16, p, sizeof p, 0);
    dc_publish(&b, 20000, 0x1234, 16, p, sizeof p, 0);
    const int na = take(&a, fa), nb = take(&b, fb);
    if (na != 2 || nb != 2) return 2;
    /* 1. One sender slot, taken by node 20 mid-transfer; a delayed start frame from node 21,
     * stamped earlier, must not evict it. */
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 20000, 0x1234, 16, 1, h, NULL}};
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 3;
    dc_rx_frame(&r, &fa[0], 10000000);
    const int late = dc_rx_frame(&r, &fb[0], 9000000);
    dc_rx_frame(&r, &fa[1], 10001000);
    printf("static %d %d\n", late, got);
    /* 2. The shared pool: a tick with an earlier time must not reap the active session. */
    got = 0;
    memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 4; c.accept = accept; c.accept_handler = h;
    c.dynamic_blocks = 32; c.dynamic_buffer_size = 64;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 4;
    dc_rx_frame(&r, &fa[0], 10000000);
    dc_node_tick(&r, 9000000);
    dc_rx_frame(&r, &fa[1], 10001000);
    printf("dynamic %d\n", got);
    /* 3. A transfer ID descriptor in use is not evicted by a call stamped earlier. */
    memset(&c, 0, sizeof c);
    c.node_id = 30; c.tx_capacity = 8; c.tid_slots = 1;
    if (dc_node_init(&r, &c, arena_r, sizeof arena_r) != DC_OK) return 5;
    const int32_t first = dc_publish(&r, 20000, 0x1234, 16, p, 2, 10000000);
    const int32_t other = dc_publish(&r, 20001, 0x1234, 16, p, 2, 9000000);
    printf("tid %d %d\n", (int)first, (int)other);
    return 0;
}
""", extra=['-DDC_FEATURE_DYNAMIC=1'])
        self.assertEqual(out.splitlines(), ['static -27 1', 'dynamic 1', 'tid 1 -10'])

    def test_transport_close_waits_for_calls(self):
        script = """
import threading, time
from sfwa_dronecan.runtime import transport as ct
entered, release = threading.Event(), threading.Event()
def accept(tr, dtid, src):
    entered.set()
    release.wait(5)
    return None
t = ct.Transport(accept, node_id=10)
frame = ((16 << 24) | (20000 << 8) | 20, b'\\x01\\xc0')
feeder = threading.Thread(target=lambda: t.rx(frame[0], frame[1], 1000))
feeder.start()
entered.wait(5)
closer = threading.Thread(target=t.close)
closer.start()
time.sleep(0.3)
print('waits', closer.is_alive(), flush=True)
release.set()
feeder.join(5)
closer.join(5)
print('closed', not closer.is_alive(), flush=True)
for call in (lambda: t.rx(frame[0], frame[1], 2000), lambda: t.send(ct.MESSAGE, 20000, 1, b'', 0),
             t.pop, lambda: t.tick(3000), t.stats):
    try:
        call()
        print('ran', flush=True)
    except ct.TransportError:
        print('refused', flush=True)
t.close()
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split('\n')[:7], ['waits True', 'closed True'] + ['refused'] * 5, out.stderr)

    def test_strict_union_checks_active_field(self):
        import dronecan
        from dronecan import transport
        v = dronecan.uavcan.protocol.param.Value()
        v.real_value = 1e40                              # not representable in float32
        with self.assertRaises(transport.StrictEncodeError):
            v._payload(True, strict=True)
        transport.switch_union_field(v, 'integer_value')
        v.integer_value = 5
        self.assertEqual(v._payload(True, strict=True), v._payload(True))     # the stale field is not sent
        req = dronecan.uavcan.protocol.param.GetSet.Request(name='x')
        req.value.real_value = 1e40
        transport.switch_union_field(req.value, 'integer_value')
        req.value.integer_value = 7
        req._payload(True, strict=True)
        req.value.integer_value = 1 << 70                # the active field is still checked
        with self.assertRaises(transport.StrictEncodeError):
            req._payload(True, strict=True)

    def test_override_signature_range(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwasig')
        os.makedirs(ns_dir)
        path = os.path.join(ns_dir, '20020.Sig.uavcan')
        for value, ok in (('0x1FFFFFFFFFFFFFFFF', False), ('-0x1', False), ('0xCE2B6D6B6BDC0AE8', True)):
            with open(path, 'w') as f:
                f.write('OVERRIDE_SIGNATURE %s\nuint8 x\n' % value)
            if ok:
                t = dsdl.load([ns_dir]).get('sfwasig.Sig')
                self.assertEqual(t.data_type_signature(), 0xCE2B6D6B6BDC0AE8)
            else:
                with self.assertRaises(dsdl.DsdlError, msg=value):
                    dsdl.load([ns_dir])

    def test_file_driver_calls_io_hooks(self):
        import importlib
        from dronecan.driver.common import CANFrame
        filedrv = importlib.import_module('dronecan.driver.file')
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, 'log.bin')
        w = filedrv.file(path)
        sent = []
        w.add_io_hook(lambda d, f: sent.append((d, f.id)))
        w.send_frame(CANFrame(0x1001550A, b'\x01\xc0', True, ts_monotonic=1.0))
        w.close()
        r = filedrv.file(path, readonly=True, speedup=-1)
        seen = []
        r.add_io_hook(lambda d, f: seen.append((d, f.id)))
        frame = r.receive(1.0)
        r.close()
        self.assertEqual(frame.id, 0x1001550A)
        self.assertEqual(sent, [(filedrv.file.FRAME_DIRECTION_OUTGOING, 0x1001550A)])
        self.assertEqual(seen, [(filedrv.file.FRAME_DIRECTION_INCOMING, 0x1001550A)])

    def test_named_vbus_created_once(self):
        import threading
        from sfwa_dronecan.vbus import VirtualBus
        name = 'review-race-%d' % os.getpid()
        real_init = VirtualBus.__init__
        go = threading.Barrier(8)
        got = []

        def slow_init(self, *a, **kw):              # widen the window between lookup and register
            import time
            time.sleep(0.05)
            real_init(self, *a, **kw)

        VirtualBus.__init__ = slow_init
        try:
            def worker():
                go.wait()
                got.append(VirtualBus.named(name))
            threads = [threading.Thread(target=worker) for _ in range(8)]
            for t in threads:
                t.start()
            for t in threads:
                t.join(10)
        finally:
            VirtualBus.__init__ = real_init
        self.assertEqual(len(got), 8)
        self.assertEqual(len({id(b) for b in got}), 1)
        self.assertIs(VirtualBus.named(name), got[0])

    def test_type_names_that_collide_in_c(self):
        tmp = tempfile.mkdtemp()
        for rel, text in (('sfwacol/b_c/20030.D.uavcan', 'uint8 x\n'), ('sfwacol/b/20031.c_D.uavcan', 'uint8 y\n'),
                          ('sfwacol/20032.Foo.uavcan', 'uint8 x\n'), ('sfwacol/20033.FOO.uavcan', 'uint8 y\n'),
                          ('sfwacol/240.Svc.uavcan', 'uint8 x\n---\nuint8 y\n'),
                          ('sfwacol/20034.SvcRequest.uavcan', 'uint8 z\n'),
                          ('sfwacol/20035.Fine.uavcan', 'uint8 z\n')):
            path = os.path.join(tmp, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                f.write(text)
        ns_dir = os.path.join(tmp, 'sfwacol')
        for pair in (('sfwacol.b_c.D', 'sfwacol.b.c_D'), ('sfwacol.Foo', 'sfwacol.FOO'),
                     ('sfwacol.Svc', 'sfwacol.SvcRequest')):
            with self.assertRaises(ValueError, msg=pair):
                generate(tempfile.mkdtemp(), {n: 'both' for n in pair}, dirs=[ns_dir])
        out = tempfile.mkdtemp()
        generate(out, {'sfwacol.b_c.D': 'both', 'sfwacol.Foo': 'both', 'sfwacol.Svc': 'both', 'sfwacol.Fine': 'both'},
                 dirs=[ns_dir])
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(out, 'dronecan.c'), '-o', os.path.join(out, 'x.o')])


class TenthReview(unittest.TestCase):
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

    def test_dsdlc_gather_capacity_near_16_bits(self):
        canard = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'libcanard')
        if not os.path.isfile(os.path.join(canard, 'canard.c')):
            self.skipTest('libcanard not fetched')
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwabig')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20040.Big.uavcan'), 'w') as f:
            f.write('uint8[65535] data\n')
        out = tempfile.mkdtemp()
        generate(out, {'sfwabig.Big': 'both'}, dirs=[ns_dir], dsdlc=True)
        src = os.path.join(out, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t wire[65535];
static struct sfwabig_Big msg;
int main(void) {
    for (unsigned i = 0; i < sizeof wire; i++) wire[i] = (uint8_t)(i * 7U);
    CanardRxTransfer t; memset(&t, 0, sizeof t);
    t.payload_head = wire; t.payload_len = 65535;       /* contiguous, as a single-frame transfer */
    const bool failed = sfwabig_Big_decode(&t, &msg);
    printf("%d %d %d\n", (int)failed, msg.data[100], msg.data[65534]);
    return 0;
}
""")
        exe = os.path.join(out, 't')
        subprocess.check_call([CC, '-std=c11', '-w', '-DDC_CANARD_DECODE_STACK=65535U', '-I' + out, '-I' + canard, src,
                               os.path.join(out, 'dronecan.c'), os.path.join(canard, 'canard.c'), '-o', exe])
        r = subprocess.run([exe], capture_output=True, text=True, check=True)
        self.assertEqual(r.stdout.split(), ['0', str(100 * 7 & 0xFF), str(65534 * 7 & 0xFF)])

    def _mcast_worker(self, packets, sockname, on_send=None, frames=()):
        """Run the multicast I/O process in a thread on fake sockets; returns (module, rx queue, stop).
        on_send(packet) is called for each send; `frames` are queued for transmit before it starts."""
        import errno
        import importlib
        import queue
        import socket
        import threading
        import types
        mcast = importlib.import_module('dronecan.driver.mcast')

        class FakeSock:
            def __init__(self, *a):
                pass

            def setsockopt(self, *a):
                pass

            bind = setblocking = connect = close = setsockopt

            def send(self, pkt):
                if on_send is not None:
                    on_send(pkt)

            def getsockname(self):
                return sockname

            def fileno(self):
                return 0

            def recvfrom(self, n):
                if not packets:
                    raise OSError(errno.EAGAIN, 'empty')
                return packets.pop(0)

        fake = types.SimpleNamespace(**{k: getattr(socket, k) for k in dir(socket) if k.isupper()})
        fake.socket, fake.error, fake.inet_aton = FakeSock, OSError, socket.inet_aton
        rx, tx, stop = queue.Queue(), queue.Queue(), queue.Queue()
        saved = mcast.socket, mcast.select, mcast.signal
        mcast.socket = fake
        mcast.select = types.SimpleNamespace(select=lambda *a: None)
        mcast.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
        for f in frames:
            tx.put(f)
        worker = threading.Thread(target=mcast.io_process, args=('mcast:0', tx, rx, stop, os.getpid()), daemon=True)

        def finish():
            stop.put('QUIT')
            worker.join(5)
            mcast.socket, mcast.select, mcast.signal = saved
        worker.start()
        return mcast, rx, finish

    def test_mcast_self_filter_matches_address_and_port(self):
        import importlib
        import struct
        import time
        m = importlib.import_module('dronecan.driver.mcast')

        def packet(can_id):
            body = struct.pack('<HI', 0, can_id | (1 << 31)) + b'\xc0'
            return struct.pack('<HH', m.MCAST_MAGIC, m.common.crc16_from_bytes(body)) + body

        packets = [(packet(1), ('10.0.0.1', 5000)),         # our own, looped back: dropped
                   (packet(2), ('10.0.0.2', 5000)),         # another host that picked the same port
                   (packet(3), ('10.0.0.1', 5001))]         # another process on this host
        _, rx, finish = self._mcast_worker(packets, ('10.0.0.1', 5000))
        try:
            got = [rx.get(timeout=10).id for _ in range(2)]
            time.sleep(0.1)
            self.assertTrue(rx.empty())
        finally:
            finish()
        self.assertEqual(got, [2, 3])

    def test_tx_queue_full_is_retryable(self):
        script = """
import importlib, queue, sys, types
fake = types.ModuleType('pymavlink')                   # the MAVLink driver only needs it to connect
fake.mavutil = types.ModuleType('pymavlink.mavutil')
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, fake.mavutil
from dronecan.driver.common import AbstractDriver, CANFrame, TxQueueFullError
for name, cls in (('mcast', 'mcast'), ('mavcan', 'MAVCAN')):
    mod = importlib.import_module('dronecan.driver.' + name)
    d = getattr(mod, cls).__new__(getattr(mod, cls))
    AbstractDriver.__init__(d)
    d.proc = None                                       # no I/O process to stop
    d._readonly = types.SimpleNamespace(value=0)        # MAVCAN: a live link, not a log
    hooked = []
    d.add_io_hook(lambda direction, f: hooked.append(f))
    d.tx_queue = queue.Queue(maxsize=1)
    d.send_frame(CANFrame(1, b'\\xc0', True))
    try:
        d.send_frame(CANFrame(2, b'\\xc0', True))
        print(name, 'no error')
    except TxQueueFullError:
        print(name, 'retryable', len(hooked))
    except queue.Full:
        print(name, 'queue.Full', len(hooked))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.splitlines(), ['mcast retryable 1', 'mavcan retryable 1'], out.stderr[-2000:])

    def test_root_namespace_types_exported(self):
        import dronecan
        self.assertEqual(dronecan.uavcan.Timestamp(usec=5).usec, 5)
        self.assertIsNotNone(dronecan.uavcan.CoarseOrientation)
        self.assertIsNotNone(dronecan.uavcan.protocol.NodeStatus)

    def test_compat_sees_changes_under_override_signature(self):
        tmp = tempfile.mkdtemp()
        trees = {'old': 'OVERRIDE_SIGNATURE 0x1234\nuint8 a\nint8 b\n',
                 'new': 'OVERRIDE_SIGNATURE 0x1234\nint8 b\nuint8 a\n',
                 'same': 'OVERRIDE_SIGNATURE 0x1234\nuint8 a\nint8 b\n'}
        for name, text in trees.items():
            d = os.path.join(tmp, name, 'sfwaover')
            os.makedirs(d)
            with open(os.path.join(d, '20050.Pinned.uavcan'), 'w') as f:
                f.write(text)
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))

        def compat(a, b):
            return subprocess.run([sys.executable, '-m', 'sfwa_dronecan', 'compat', '--old', os.path.join(tmp, a, 'sfwaover'),
                                   '--new', os.path.join(tmp, b, 'sfwaover')], env=env, capture_output=True, text=True)
        r = compat('old', 'new')
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn('structure changed under OVERRIDE_SIGNATURE: sfwaover.Pinned', r.stdout)
        r = compat('old', 'same')
        self.assertEqual((r.returncode, r.stdout.strip()), (0, '0 incompatible change(s)'), r.stderr)

    def test_framing_longest_classic_transfer(self):
        from dronecan import transport
        t = transport.Transfer(source_node_id=20, transfer_id=1, service_not_message=False)
        t.data_type_id, t.data_type_crc, t.transfer_priority, t.canfd = 20000, 0x1234, 16, False
        t.payload = bytes(range(256)) * 255 + bytes(255)          # 65535 bytes
        frames = t.to_frames()
        self.assertEqual(len(frames), -(-(65535 + 2) // 7))
        self.assertTrue(frames[0].bytes[-1] & 0x80 and frames[-1].bytes[-1] & 0x40)


class EleventhReview(unittest.TestCase):
    def test_c_send_and_receive_checks(self):
        prog = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[16384];
static int got;
static void h(dc_node_t* n, const dc_transfer_t* t, void* u) { (void)n; (void)t; (void)u; got++; }
static unsigned queued(dc_node_t* n, int* fd) {
    unsigned k = 0;
    const dc_frame_t* f;
    while ((f = dc_tx_peek(n, 0, 0)) != NULL) { *fd = (f->flags & DC_FRAME_FLAG_FD) != 0; dc_tx_pop(n, 0); k++; }
    return k;
}
int main(void) {
    static const uint8_t p[200] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 2; c.tid_slots = 1;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    /* A requested format the build leaves out, and a transfer kind that is none of the three. */
    dc_tx_t x; memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 20000; x.priority = 16; x.payload = p; x.length = 2;
    x.fd = BUILD_HAS_CLASSIC;              /* the format this build does not have, when it has one */
    printf("format %d\n", BUILD_HAS_BOTH ? 0 : (int)dc_send(&n, &x, 1000));
    x.fd = !BUILD_HAS_CLASSIC;
    x.transfer = 3; x.data_type_id = 1; x.destination = 20;       /* valid as a service otherwise */
    printf("kind %d\n", (int)dc_send(&n, &x, 1000));
    int fd = -1;
    queued(&n, &fd);
    /* dc_publish sends in the build's own format, and a failed send gives its slot back. */
    printf("full %d\n", (int)dc_publish(&n, 20000, 0x1234, 16, p, 200, 1000));    /* 4+ frames, 2 free */
    printf("other %d\n", (int)dc_publish(&n, 20001, 0x1234, 16, p, 2, 2000));
    printf("fd %d\n", (queued(&n, &fd), fd));
    /* A subscription count without a table. */
    dc_node_config_t bad = c; bad.subscription_count = 1; bad.subscriptions = NULL;
    printf("table %d %d\n", (int)dc_node_init(&n, &bad, arena, sizeof arena), dc_node_arena_size(&bad) > 0);
    /* A frame tagged with an interface the node does not have. */
    static const dc_subscription_t subs[] = {{DC_TRANSFER_MESSAGE, 20000, 0x1234, 32, 1, h, NULL}};
    memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 1; c.node_id = 11; c.tx_capacity = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 3;
    dc_frame_t f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (20000UL << 8) | 20U; f.len = 3; f.data[2] = 0xC0; f.iface = 7;
    f.flags = BUILD_HAS_CLASSIC ? 0 : DC_FRAME_FLAG_FD;
    const int r7 = dc_rx_frame(&n, &f, 1000);
    f.iface = 0;
    const int r0 = dc_rx_frame(&n, &f, 2000);
    printf("iface %d %d %d\n", r7, r0, got);
    return 0;
}
"""
        for frame, classic, both in (('classic', 1, 0), ('fd', 0, 0), ('both', 1, 1)):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame=frame)
            out = run_c(tmp, prog.replace('BUILD_HAS_CLASSIC', str(classic)).replace('BUILD_HAS_BOTH', str(both)),
                        extra=['-fsanitize=address,undefined', '-fno-sanitize-recover=all'])
            self.assertEqual(out.splitlines(), ['format %d' % (0 if both else -1), 'kind -1', 'full -10', 'other 1',
                                                'fd %d' % (0 if classic else 1), 'table -1 1', 'iface -22 1 1'], frame)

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

    def test_arena_size_overflow_on_32_bit(self):
        import shutil
        clang = shutil.which('clang')
        if clang is None or not sys.platform.startswith('linux'):
            self.skipTest('needs clang for a freestanding i386 build')
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        stub = os.path.join(tmp, 'stub')
        os.makedirs(stub)
        with open(os.path.join(stub, 'string.h'), 'w') as f:
            f.write('#include <stddef.h>\nvoid* memcpy(void*, const void*, size_t);\nvoid* memset(void*, int, size_t);\n'
                    'void* memmove(void*, const void*, size_t);\nint memcmp(const void*, const void*, size_t);\n'
                    'size_t strlen(const char*);\n')
        with open(os.path.join(tmp, 't.c'), 'w') as f:
            f.write(r"""
#include "dronecan.h"
void* memcpy(void* d, const void* s, size_t n) { char* a = d; const char* b = s; while (n--) *a++ = *b++; return d; }
void* memmove(void* d, const void* s, size_t n) { return memcpy(d, s, n); }
void* memset(void* d, int v, size_t n) { char* a = d; while (n--) *a++ = (char)v; return d; }
int memcmp(const void* x, const void* y, size_t n) { const unsigned char* a = x; const unsigned char* b = y;
    for (; n; n--, a++, b++) if (*a != *b) return *a - *b; return 0; }
size_t strlen(const char* s) { size_t n = 0; while (s[n]) n++; return n; }
static dc_subscription_t subs[258];
static _Alignas(8) unsigned char arena[4096];
static int test(void) {
    if (sizeof(size_t) != 4) return 10;
    for (int i = 0; i < 258; i++) {
        subs[i].transfer = DC_TRANSFER_MESSAGE; subs[i].data_type_id = (uint16_t)(20000 + i);
        subs[i].max_payload = 65472; subs[i].senders = 255;
    }
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = 258; c.node_id = 10; c.tx_capacity = 4;
    if (dc_node_arena_size(&c) != SIZE_MAX) return 11;          /* not a wrapped, small size */
    dc_node_t n;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_ERR_ARENA) return 12;
    c.subscription_count = 1;                                     /* a size that fits is still exact */
    if (dc_node_arena_size(&c) == SIZE_MAX || dc_node_arena_size(&c) < 255U * 65535U) return 13;
    return 0;
}
void _start(void) {
    int code = test();
    __asm__ volatile("int $0x80" :: "a"(1), "b"(code));
    for (;;) {}
}
""")
        exe = os.path.join(tmp, 't32')
        r = subprocess.run([clang, '--target=i386-linux-gnu', '-std=c11', '-O1', '-ffreestanding', '-nostdlib', '-static',
                            '-fuse-ld=lld', '-w', '-I' + stub, '-I' + tmp, os.path.join(tmp, 't.c'),
                            os.path.join(tmp, 'dronecan.c'), '-o', exe], capture_output=True, text=True)
        if r.returncode != 0:
            self.skipTest('no freestanding i386 toolchain: ' + r.stderr[-300:])
        try:
            code = subprocess.run([exe], timeout=60).returncode
        except OSError as ex:
            self.skipTest('cannot run i386 binaries: %s' % ex)
        self.assertEqual(code, 0)

    def test_transport_refuses_negative_times(self):
        from sfwa_dronecan.runtime import transport as ct
        t = ct.Transport(lambda *a: None, node_id=10)
        try:
            t.send(ct.MESSAGE, 20000, 0x1234, b'\x01', 0, now_us=1000)
            for call in (lambda: t.tick(-1), lambda: t.rx(0x1000, b'\xc0', -1), lambda: t.pop(now_us=-1)):
                with self.assertRaises(ct.TransportError):
                    call()
            self.assertEqual(len(t.drain(now_us=2000)), 1)      # the queued frame was not expired
        finally:
            t.close()

    def test_mavcan_send_failure_reconnects(self):
        script = r"""
import os, queue, sys, threading, time, types
sent, conns, fail = [], [], [True]
class Mav:
    def can_frame_send(self, *a):
        if fail[0]:
            fail[0] = False
            raise OSError('link down')
        sent.append((len(conns), a[3], a[4]))
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a): pass
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self): self.mav = Mav()
    def recv_match(self, **kw):
        time.sleep(0.005)
        return None
    def packet_loss(self): return 0.0
    def close(self): pass
    def setup_signing(self, *a, **kw): pass
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = lambda url, **kw: conns.append(Conn()) or conns[-1]
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
from dronecan.driver.common import CANFrame
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
tx.put(CANFrame(0x1001550A, bytearray(b'\x01\xc0'), True))
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
deadline = time.monotonic() + 10
while not sent and time.monotonic() < deadline:
    time.sleep(0.05)
stop.put('QUIT')
w.join(5)
print(len(conns), sent[:1])
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.strip(), '2 [(2, 2, %d)]' % (0x1001550A | (1 << 31)), out.stderr[-2000:])

    def test_log_truncated_header(self):
        import importlib
        from dronecan.driver.common import DriverError
        filedrv = importlib.import_module('dronecan.driver.file')
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, 'cut.bin')
        _log(path, [(1.0, 0x1001550A, True, b'\x01', False), (1.5, 0x1001550A, True, b'\x02', False)])
        with open(path, 'rb') as f:
            whole = f.read()
        for cut in (1, 19):
            with open(path, 'wb') as f:
                f.write(whole[:21] + whole[21:21 + cut])               # one record, part of the next header
            with self.assertRaises(DriverError, msg=cut):
                filedrv.file(path, readonly=True)
        with open(path, 'wb') as f:
            f.write(whole[:21])
        d = filedrv.file(path, readonly=True, speedup=-1)
        self.assertEqual(d.receive(1.0).id, 0x1001550A)
        d.close()

    def test_canard_shim_interface_ids(self):
        """A one-interface shim build takes any iface_id; a redundant one refuses ids it lacks."""
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, dsdlc=True, canard_shim=True)
        prog = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t pool[8192];
static int got;
static bool accept(const CanardInstance* ins, uint64_t* sig, uint16_t dtid, CanardTransferType tt, uint8_t src) {
    (void)ins; (void)tt; (void)src;
    *sig = 0x0f0868d0c1a7c6f1ULL;
    return dtid == 341;
}
static void rx(CanardInstance* ins, CanardRxTransfer* t) { (void)ins; (void)t; got++; }
int main(void) {
    CanardInstance ins;
    canardInit(&ins, pool, sizeof pool, rx, accept, NULL);
    canardSetLocalNodeID(&ins, 10);
    for (uint8_t iface = 0; iface < 4; iface++) {
        CanardCANFrame f; memset(&f, 0, sizeof f);
        /* one source per interface, so the redundant build does not take them for copies */
        f.id = (16UL << 24) | (341UL << 8) | (20U + iface) | CANARD_CAN_FRAME_EFF;
        f.data_len = 8;
        f.data[7] = 0xC0U;                                /* single frame */
        f.iface_id = iface;
        const int r = canardHandleRxFrame(&ins, &f, 1000U + iface);
        printf("%u %d %d\n", iface, r, got);
    }
    return 0;
}
"""
        results = {}
        for multi in (0, 1):
            out = run_c(tmp, prog, extra=['-DCANARD_MULTI_IFACE=%d' % multi])
            results[multi] = out.splitlines()
        self.assertEqual(results[0], ['0 0 1', '1 0 2', '2 0 3', '3 0 4'])
        # DC_MAX_IFACES (3) interfaces: id 3 names none of them.
        self.assertEqual(results[1][:3], ['0 0 1', '1 0 2', '2 0 3'])
        self.assertNotEqual(results[1][3].split()[1], '0')
        self.assertEqual(results[1][3].split()[2], '3')


class TwelfthReview(unittest.TestCase):
    def test_c_one_format_services_encode_for_send_format(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                       'uavcan.protocol.dynamic_node_id.Allocation': 'both'},
                 frame='fd', services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 14];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;        /* c.fd left false: the build is FD only */
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    static dc_services_t s;
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(i + 1);
    s.random = rnd;
    dc_services_init(&s, &n, 1000000);
    dc_services_tick(&s, 5000000);
    const dc_frame_t* f = dc_tx_peek(&n, 0, 5000000);
    if (f == NULL) return 3;
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    const int32_t r = dc_decode_uavcan_protocol_dynamic_node_id_Allocation(f->data, (size_t)(f->len - 1U), &m, false);
    printf("%d %d %u %d\n", r >= 0, (f->flags & DC_FRAME_FLAG_FD) != 0, m.unique_id.len,
           (int)m.first_part_of_unique_id);
    return 0;
}
""")
        # The whole unique ID in one CAN FD request, as the frames that carry it.
        self.assertEqual(out.split(), ['1', '1', '16', '1'])

    def test_python_auto_reply_uses_request_format(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        for server_fd, request_fd in ((True, False), (False, True)):
            clock = VirtualClock()
            bus = VirtualBus(clock)
            server = Node(bus.attach(), node_id=10, clock=clock, send_canfd=server_fd)
            client = Node(bus.attach(), node_id=20, clock=clock)
            got = []
            client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10,
                           lambda e: got.append(e.transfer.canfd if e is not None else None), canfd=request_fd)
            bus.run(0.5, nodes=[server, client])
            self.assertEqual(got, [request_fd], (server_fd, request_fd))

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

    def test_c_null_arena_needs_no_pointer_arithmetic(self):
        import shutil
        clang = shutil.which('clang')
        if clang is None:
            self.skipTest('needs clang (its pointer-overflow check traps without a runtime)')
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both')
        src = os.path.join(tmp, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    dc_node_t n; dc_node_config_t c;
    memset(&c, 0, sizeof c);
    printf("%u %d\n", (unsigned)dc_node_arena_size(&c), dc_node_init(&n, &c, NULL, 0));
    return 0;
}
""")
        exe = os.path.join(tmp, 't')
        subprocess.check_call([clang] + WARN + ['-O1', '-fsanitize=pointer-overflow', '-fsanitize-trap=pointer-overflow',
                                                '-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
        r = subprocess.run([exe], capture_output=True, text=True)
        self.assertEqual((r.returncode, r.stdout.split()), (0, ['0', '0']))

    def test_mcast_send_failure_resends(self):
        import struct
        import time
        from dronecan.driver.common import CANFrame
        sent, failures = [], [1]

        def on_send(pkt):
            if failures[0]:
                failures[0] -= 1
                raise OSError(101, 'Network is unreachable')
            sent.append(struct.unpack('<HHHI', pkt[:10])[3] & 0x1FFFFFFF)

        frames = [CANFrame(0x1001, bytearray(b'\x01\x80'), True), CANFrame(0x1002, bytearray(b'\x02\x40'), True)]
        _, rx, finish = TenthReview._mcast_worker(self, [], ('10.0.0.1', 5000), on_send=on_send, frames=frames)
        try:
            deadline = time.time() + 10
            while len(sent) < 2 and time.time() < deadline:
                time.sleep(0.02)
        finally:
            finish()
        self.assertEqual(sent, [0x1001, 0x1002])        # the failed frame, again and in order

    def test_allocator_replaces_stale_mapping(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace

        def info(uid):
            return ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: uid))) if uid is not None else None

        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0, node_info=info(bytes([9] * 16)),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        def offline(node_id):
            raise KeyError(node_id)

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=offline)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        ev = dc.app.node_monitor.NodeMonitor.UpdateEvent

        def event(node_id, uid, kind=ev.EVENT_ID_INFO_UPDATE):
            return ns(EVENT_ID_NEW=ev.EVENT_ID_NEW, EVENT_ID_INFO_UPDATE=ev.EVENT_ID_INFO_UPDATE,
                      event_id=kind, entry=ns(node_id=node_id, info=info(uid)))

        def allocate(uid):
            sent = []
            srv._query = uid
            srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            return sent[0].node_id

        a, b, c = bytes(range(1, 17)), bytes(range(101, 117)), bytes(range(201, 217))
        srv._allocation_table.set(a, 42)
        srv._allocation_table.set(c, 43)
        srv._handle_monitor_event(event(42, b))                       # node b found on a's old ID
        srv._handle_monitor_event(event(43, None, ev.EVENT_ID_NEW))    # 43 back, not identified yet
        try:
            self.assertNotIn(allocate(a), (42, 43))
            self.assertEqual(allocate(c), 43)                         # may be c itself: kept
        finally:
            srv.close()


class ThirteenthReview(unittest.TestCase):
    VENDOR = 'uint8[10000] data\n'

    def _vendor_dir(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwavendor')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20120.Big.uavcan'), 'w') as f:
            f.write(self.VENDOR)
        return ns_dir

    def _python(self, script, *args):
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script] + list(args), env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        return r.stdout.split()

    def test_python_node_receives_long_vendor_types(self):
        out = self._python("""
import sys
import dronecan
from dronecan.node import Node
from sfwa_dronecan.vbus import VirtualBus, VirtualClock
dronecan.load_dsdl(sys.argv[1])
Big = dronecan.thirdparty.sfwavendor.Big
clock = VirtualClock()
bus = VirtualBus(clock)
a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
got = []
b.add_handler(Big, lambda e: got.append(len(e.message.data)))
a.broadcast(Big(data=[i & 0xFF for i in range(10000)]), canfd=True)
bus.run(1.0, nodes=[a, b])
print(got)
""", self._vendor_dir())
        self.assertEqual(out, ['[10000]'])

    def test_runtime_rx_refuses_out_of_range_ids(self):
        from sfwa_dronecan.runtime.transport import Transport, TransportError
        t = Transport(lambda *a: 0x1234, node_id=1)
        try:
            for bad in (-1, 1 << 29, (1 << 29) | 0x0155A0A):
                with self.assertRaises(TransportError, msg=bad):
                    t.rx(bad, b'\x01\xc0', 1000)
            self.assertEqual(t.rx(0x0155A0A, b'\x01\xc0', 1000)[0], 1)      # a valid ID is still taken
        finally:
            t.close()

    def test_vendor_only_load_keeps_standard_namespaces(self):
        out = self._python("""
import sys
import dronecan
dronecan.load_dsdl(sys.argv[1], exclude_dist=True)
print(dronecan.uavcan.protocol.NodeStatus().health, dronecan.uavcan.Timestamp().usec,
      'equipment' in dronecan.uavcan.__dict__, dronecan.thirdparty.sfwavendor.Big.full_name,
      dronecan.thirdparty.dronecan is not None and 'protocol' in dronecan.thirdparty.dronecan.__dict__,
      'protocol' in dronecan.dronecan.__dict__)
""", self._vendor_dir())
        self.assertEqual(out, ['0', '0', 'True', 'sfwavendor.Big', 'True', 'True'])

    def _dead_receive(self, driver):
        import importlib
        import queue
        import threading
        import types
        from dronecan.driver.common import DriverError
        mod = importlib.import_module('dronecan.driver.' + driver)
        d = object.__new__(getattr(mod, {'mcast': 'mcast', 'mavcan': 'MAVCAN'}[driver]))
        d.rx_queue = queue.Queue()
        d.proc = types.SimpleNamespace(is_alive=lambda: False, exitcode=1, join=lambda: None)
        result = []

        def run():
            try:
                d.receive(None)
                result.append('returned')
            except DriverError as ex:
                result.append(type(ex).__name__)
        worker = threading.Thread(target=run, daemon=True)
        worker.start()
        worker.join(4)
        return result

    def test_driver_receive_reports_dead_worker(self):
        import sys as _sys
        import types
        fake = types.ModuleType('pymavlink')               # the MAVLink driver imports it at load
        fake.mavutil = types.ModuleType('pymavlink.mavutil')
        saved = {k: _sys.modules.get(k) for k in ('pymavlink', 'pymavlink.mavutil')}
        if saved['pymavlink'] is None:
            _sys.modules['pymavlink'], _sys.modules['pymavlink.mavutil'] = fake, fake.mavutil
        try:
            for driver in ('mcast', 'mavcan'):
                self.assertEqual(self._dead_receive(driver), ['DriverError'], driver)
        finally:
            for k, v in saved.items():
                if v is None:
                    _sys.modules.pop(k, None)

    def test_compound_field_assignment_is_a_copy(self):
        import dronecan as dc
        status = dc.uavcan.protocol.NodeStatus(uptime_sec=5)
        info = dc.uavcan.protocol.GetNodeInfo.Response()
        info.status = status
        status.uptime_sec = 9
        self.assertEqual(info.status.uptime_sec, 5)
        version = dc.uavcan.protocol.SoftwareVersion(major=1)
        hw = dc.uavcan.protocol.HardwareVersion(major=2)
        info.software_version = version
        info.hardware_version = hw
        hw.unique_id[0] = 7                      # a nested array of the assigned value
        self.assertEqual(info.hardware_version.unique_id[0], 0)
        # The copy keeps the type itself (handlers and introspection compare types).
        self.assertIs(dc.get_dronecan_data_type(info.status), dc.get_dronecan_data_type(status))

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

    def test_periodic_needs_positive_period(self):
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        for bad in (0, -1, 0.0):
            with self.assertRaises(ValueError, msg=bad):
                node.periodic(bad, lambda: None)
        node.periodic(0.5, lambda: None).remove()

    def test_log_monitor_reserved_levels(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        mon = dc.app.log_message_monitor.LogMessageMonitor(ns(add_handler=lambda *a: ns(remove=lambda: None)))
        for level, want, text in ((5, 'ERROR', b'hot'), (2, 'WARNING', b'\xffhot')):   # also not UTF-8
            with self.assertLogs('dronecan.app.log_message_monitor', 'DEBUG') as logs:
                mon._on_message(ns(transfer=ns(source_node_id=3),
                                   message=ns(level=ns(value=level), source=b'esc', text=text)))
            self.assertEqual([r.levelname for r in logs.records], [want], level)
            self.assertIn('hot', logs.output[0])

    def test_allocator_range_must_be_valid(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True)
        for bad in ((100, 200), (10, 5), (0, 5), (1, 126)):
            with self.assertRaises(ValueError, msg=bad):
                dc.app.dynamic_node_id.CentralizedServer(node, monitor, dynamic_node_id_range=bad)
        dc.app.dynamic_node_id.CentralizedServer(node, monitor, dynamic_node_id_range=(1, 125)).close()

    def test_runtime_accept_refuses_bad_seeds(self):
        from sfwa_dronecan.runtime.transport import Transport
        for seed in (65536, -1, 1.5, True):
            t = Transport(lambda *a, s=seed: s, node_id=1)
            try:
                with self.assertLogs('sfwa_dronecan.runtime.transport', 'WARNING'):
                    r, got = t.rx(0x0155A0A, b'\x01\xc0', 1000)
                self.assertEqual(got, [], seed)                  # declined, not narrowed to another seed
            finally:
                t.close()

    def test_anonymous_discriminator_kept(self):
        import dronecan as dc
        from dronecan import transport
        m = dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True, unique_id=[1, 2, 3])
        t = transport.Transfer(payload=m, source_node_id=0, discriminator=0x1234)
        frames = t.to_frames()
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].message_id, t.message_id)
        self.assertEqual((frames[0].message_id >> 10) & 0x3FFF, 0x1234)
        t.discriminator = 0x4000
        with self.assertRaises(transport.TransferError):
            t.to_frames()

    def test_mcast_refuses_lengths_beyond_the_format(self):
        import importlib
        import struct
        import time
        m = importlib.import_module('dronecan.driver.mcast')

        def packet(can_id, data, fd):
            body = struct.pack('<HI', m.MCAST_FLAG_CANFD if fd else 0, can_id | (1 << 31)) + data
            return struct.pack('<HH', m.MCAST_MAGIC, m.common.crc16_from_bytes(body)) + body, ('10.0.0.2', 5000)

        packets = [packet(1, bytes(9), False),          # classic with 9 bytes: dropped
                   packet(2, bytes(8), False),
                   packet(3, bytes(65), True),          # CAN FD with 65 bytes: dropped
                   packet(4, bytes(64), True)]
        _, rx, finish = TenthReview._mcast_worker(self, packets, ('10.0.0.1', 5000))
        try:
            got = [(f.id, len(f.data), f.canfd) for f in (rx.get(timeout=10) for _ in range(2))]
            time.sleep(0.1)
            self.assertTrue(rx.empty())
        finally:
            finish()
        self.assertEqual(got, [(2, 8, False), (4, 64, True)])

    def test_log_refuses_unknown_header_flags(self):
        import importlib
        from dronecan.driver.common import DriverError
        filedrv = importlib.import_module('dronecan.driver.file')
        path = os.path.join(tempfile.mkdtemp(), 'flags.bin')
        _log(path, [(1.0, 0x1001550A, True, b'\x01', False)])
        with open(path, 'rb') as f:
            record = bytearray(f.read())
        record[14] |= 0x02                                   # a flag bit no writer sets
        with open(path, 'wb') as f:
            f.write(bytes(record))
        with self.assertRaises(DriverError):
            filedrv.file(path, readonly=True)

    def test_handler_removing_itself_does_not_hide_the_next(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
        calls = []
        handles = []

        def once(e):
            calls.append('once')
            handles[0].remove()
        handles.append(b.add_handler(dc.uavcan.protocol.debug.KeyValue, once))
        b.add_handler(dc.uavcan.protocol.debug.KeyValue, lambda e: calls.append('next'))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        bus.run(0.2, nodes=[a, b])
        self.assertEqual(calls, ['once', 'next'])


class FourteenthReview(unittest.TestCase):
    def test_additive_load_reports_taken_ids(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwaclash')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '341.Fake.uavcan'), 'w') as f:      # NodeStatus's ID
            f.write('uint8 x\n')
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', """
import sys
import dronecan
kind = dronecan.dsdl.CompoundType.KIND_MESSAGE
dronecan.load_dsdl(sys.argv[1], exclude_dist=True)
print(dronecan.DATATYPES[(341, kind)].full_name)
""", ns_dir], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        # Taken over as pydronecan does (its own tests rely on it), but reported, naming both types.
        self.assertEqual(r.stdout.split(), ['sfwaclash.Fake'])
        self.assertIn('sfwaclash.Fake takes data type ID 341 from uavcan.protocol.NodeStatus', r.stderr)

    def test_canard_shim_null_arena(self):
        import shutil
        clang = shutil.which('clang')
        if clang is None:
            self.skipTest('needs clang (its pointer-overflow check traps without a runtime)')
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, dsdlc=True, canard_shim=True)
        src = os.path.join(tmp, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include "dronecan.h"
static bool accept(const CanardInstance* i, uint64_t* s, uint16_t d, CanardTransferType t, uint8_t n) {
    (void)i; (void)s; (void)d; (void)t; (void)n; return false;
}
static void rx(CanardInstance* i, CanardRxTransfer* t) { (void)i; (void)t; }
int main(void) {
    static CanardInstance ins;
    canardInit(&ins, NULL, 0, rx, accept, NULL);
    printf("ok\n");
    return 0;
}
""")
        exe = os.path.join(tmp, 't')
        subprocess.check_call([clang] + WARN + ['-O1', '-fsanitize=pointer-overflow', '-fsanitize-trap=pointer-overflow',
                                                '-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
        r = subprocess.run([exe], capture_output=True, text=True)
        self.assertEqual((r.returncode, r.stdout.strip()), (0, 'ok'))

    def test_python_can_receive_failure_raises(self):
        from dronecan.driver import python_can
        from dronecan.driver.common import DriverError
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')

        class Bus:
            @staticmethod
            def recv(timeout=None):
                raise OSError(19, 'No such device')

        d = python_can.PythonCAN.__new__(python_can.PythonCAN)
        d._bus = Bus()
        d._io_hooks = []
        d._check_write_feedback = lambda: None
        with self.assertRaises(DriverError):
            d.receive(0)

    def test_transfer_hook_removing_itself_does_not_hide_the_next(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        calls, handles = [], []

        def once(t):
            calls.append('once')
            handles[0].remove()
        handles.append(a.add_transfer_hook(once))
        a.add_transfer_hook(lambda t: calls.append('next'))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        self.assertEqual(calls, ['once', 'next'])

    def test_socketcan_fd_without_bit_rate_switch(self):
        import importlib
        import struct
        import time
        from dronecan.driver.common import CANFrame
        sc = importlib.import_module('dronecan.driver.socketcan')
        r_fd, w_fd = os.pipe()
        sent = []

        class Sock:
            def fileno(self):
                return r_fd

            def setsockopt(self, *a):
                pass

            def send(self, raw):
                sent.append(raw)

            def close(self):
                pass

        saved = sc.get_socket
        sc.get_socket = lambda name: Sock()
        flags = []
        try:
            for kw in ({}, {'bitrate_switch': True}):
                del sent[:]
                d = sc.SocketCAN('vcan0', **kw)
                try:
                    d.send_frame(CANFrame(0x1001, bytearray(range(12)), True, canfd=True))
                    deadline = time.time() + 5
                    while not sent and time.time() < deadline:
                        time.sleep(0.01)
                finally:
                    d.close()
                flags.append(struct.unpack(sc.SocketCAN.FDFRAME_FORMAT, sent[0])[2])
        finally:
            sc.get_socket = saved
            os.close(r_fd)
            os.close(w_fd)
        self.assertEqual(flags, [0, 1])               # CANFD_BRS only when asked for

    def _mixed_log(self, text):
        """A classic (TAO) LogMessage transfer with one continuation sent as a CAN FD frame; the
        texts delivered to a node."""
        import dronecan as dc
        from dronecan import transport
        from dronecan.driver.common import CANFrame
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        msg = dc.uavcan.protocol.debug.LogMessage(source='esc', text=text)
        frames = transport.Transfer(payload=msg, source_node_id=20, transfer_id=3, canfd=False).to_frames()
        self.assertGreater(len(frames), 2)
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        got = []
        node.add_handler(dc.uavcan.protocol.debug.LogMessage, lambda e: got.append(bytes(e.message.text)))
        for i, f in enumerate(frames):
            node._recv_frame(CANFrame(f.message_id, bytearray(f.bytes), True, ts_monotonic=1.0 + i * 1e-4,
                                      canfd=(i == 1)))
        node.close()
        return got

    def test_mixed_format_transfer_ambiguity(self):
        # Read with TAO off, 0x10 is an in-range length (8): both readings decode and disagree.
        self.assertEqual(self._mixed_log(b'\x10' + b'A' * 19), [])
        # Read with TAO off, 0xFE gives a length past the maximum: only the TAO reading decodes.
        self.assertEqual(self._mixed_log(b'\xfe' + b'B' * 19), [b'\xfe' + b'B' * 19])

    def test_serial_tunnel_filters_device(self):
        import types
        from dronecan.utility import DroneCANSerial
        ns = types.SimpleNamespace
        node = ns(add_handler=lambda *a: ns(remove=lambda: None), node_id=100)

        def packet(serial_id, data):
            return ns(transfer=ns(source_node_id=7), message=ns(target_node=100, serial_id=serial_id, buffer=data,
                                                                protocol=ns(protocol=2)))

        for dev, want in ((1, b'one'), (-1, b'onetwo')):
            s = DroneCANSerial(None, 7, dev, node=node)
            s.handle_Targetted(packet(1, b'one'))
            s.handle_Targetted(packet(2, b'two'))
            self.assertEqual(bytes(s.buf), want, dev)
            s.close()


ALLOCATOR_TYPES = {'uavcan.protocol.NodeStatus': 'both', 'uavcan.protocol.GetNodeInfo': 'both',
                   'uavcan.protocol.dynamic_node_id.Allocation': 'both'}

ALLOCATOR_BUS_RUN = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define N 3
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static void uid(uint8_t out[16], uint8_t tag) { for (uint8_t i = 0; i < 16; i++) out[i] = (uint8_t)(tag * 17U + i + 1U); }
static int tag(const uint8_t u[16]) {
    for (uint8_t t = 0; t < 8; t++) { uint8_t v[16]; uid(v, t); if (memcmp(u, v, 16) == 0) return t; }
    return -1;      /* all zero: no unique ID */
}
static void changed(uint8_t node_id, const uint8_t u[16], void* user) { (void)user; printf("cb %u %d\n", node_id, tag(u)); }
static _Alignas(8) uint8_t arenas[N][1 << 15];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];

/* Node 0: allocator (127).  Node 1: a static node on static_id with unique ID 1.
 * Node 2: an allocatee with unique ID 2.  seeds: (node ID, unique ID tag) pairs. */
static void run(uint8_t static_id, const int (*seeds)[2], int nseeds)
{
    memset(svcs, 0, sizeof svcs);
    const uint8_t ids[N] = {127, static_id, 0};
    for (int i = 0; i < N; i++) {
        uid(svcs[i].info.hardware_version.unique_id, (uint8_t)(i == 0 ? 7 : i));
        svcs[i].status_period_ms = 200;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    svcs[0].on_allocated = changed;
    for (int k = 0; k < nseeds; k++) {
        uint8_t u[16]; uid(u, (uint8_t)seeds[k][1]);
        if (!dc_allocator_seed(&svcs[0], (uint8_t)seeds[k][0], u)) printf("seed refused\n");
    }
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = ids[i]; c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) printf("init failed\n");
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 1500 && nodes[2].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    uint8_t u1[16], u2[16]; uid(u1, 1); uid(u2, 2);
    printf("allocated %u uid1 %u uid2 %u\n", nodes[2].node_id, dc_allocator_find_uid(&svcs[0], u1),
           dc_allocator_find_uid(&svcs[0], u2));
}
"""

ALLOCATOR_BUS = ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    /* The table (from storage) binds unique ID 2 to 42, but another node now holds 42. */
    static const int stale[][2] = {{42, 2}};
    run(42, stale, 1);
    printf("--\n");
    /* The table binds unique ID 1 to 42 and 3 to 50; node 1 is found on 50. */
    static const int moved[][2] = {{42, 1}, {50, 3}};
    run(50, moved, 2);
    printf("occupied 42 %d 50 %d\n", dc_allocator_is_occupied(&svcs[0], 42), dc_allocator_is_occupied(&svcs[0], 50));
    return 0;
}
"""


class FifteenthReview(unittest.TestCase):
    def test_allocator_keeps_no_shared_writable_state(self):
        # Separate allocator instances may run on separate threads: nothing they write is static.
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        obj = os.path.join(tmp, 'dronecan.o')
        subprocess.check_call([CC] + WARN + ['-O1', '-c', os.path.join(tmp, 'dronecan.c'), '-o', obj])
        syms = subprocess.run(['nm', obj], capture_output=True, text=True, check=True).stdout.splitlines()
        local_state = [line for line in syms if line.split()[-2:-1] in (['b'], ['d'])]
        self.assertEqual(local_state, [])

    def test_seeded_binding_is_checked_when_its_id_announces(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS).split('--\n')[0].splitlines()
        # GetNodeInfo shows unique ID 1 on 42: it takes the ID, and unique ID 2 is given another.
        self.assertIn('cb 42 1', out)
        self.assertEqual(out[-1], 'allocated 125 uid1 42 uid2 125')

    def test_moving_a_unique_id_reconciles_the_table(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS).split('--\n')[1].splitlines()
        # Unique ID 1 moves from 42 to 50: unique ID 3 loses 50, and 42 is reported unbound (it
        # stays occupied until the table is cleared).
        self.assertIn('cb 50 1', out)
        self.assertIn('cb 42 -1', out)
        self.assertEqual(out[-2:], ['allocated 125 uid1 50 uid2 125', 'occupied 42 1 50 1'])

    def test_seeding_a_unique_id_elsewhere_moves_it(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    static dc_services_t s;
    uint8_t a[16], b[16];
    memset(a, 0xA1, 16); memset(b, 0xB2, 16);
    dc_allocator_seed(&s, 42, a);
    dc_allocator_seed(&s, 50, b);
    dc_allocator_seed(&s, 50, a);
    printf("%u %u %u %d %d\n", dc_allocator_count(&s), dc_allocator_find_uid(&s, a), dc_allocator_find_uid(&s, b),
           dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    return 0;
}
""")
        # One binding (a on 50); b's is replaced. 42 stays occupied until the table is cleared.
        self.assertEqual(out.split(), ['1', '50', '0', '1', '1'])



class SixteenthReview(unittest.TestCase):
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

    def test_default_deadline_applies_at_time_zero(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 13];
int main(void) {
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.node_id = 10; c.tx_capacity = 8; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    const uint8_t p[7] = {0};
    if (dc_publish(&n, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 16, p, 7, 0) != 1) return 3;
    const int still = dc_tx_peek(&n, 0, 0) != NULL;               /* no clock: kept */
    const int late = dc_tx_peek(&n, 0, 2000000) != NULL;          /* past now + DC_TX_TIMEOUT_US */
    printf("%d %d %u\n", still, late, (unsigned)n.stats.tx_expired);
    return 0;
}
""")
        self.assertEqual(out.split(), ['1', '0', '1'])

    def test_allocation_client_refuses_tool_node_ids(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 14];
static uint32_t rnd(void* u) { (void)u; return 12345U; }
int main(void) {
    static dc_services_t s;
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(i + 1);
    s.random = rnd;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_t n; dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 0; c.tx_capacity = 16; c.tid_slots = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1000000);
    const uint8_t ids[3] = {126, 127, 77};
    for (int k = 0; k < 3; k++) {
        struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
        m.node_id = ids[k];
        m.unique_id.len = 16;
        memcpy(m.unique_id.data, s.info.hardware_version.unique_id, 16);
        uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
        const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, true);
        if (len < 0) return 3;
        dc_transfer_t t; memset(&t, 0, sizeof t);
        t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 10;
        t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = 2000000U + (uint64_t)k;
        dc_services_on_allocation(&n, &t, &s);
        printf("%u\n", n.node_id);
    }
    return 0;
}
""")
        # 126 and 127 are for maintenance tools: the node keeps asking, and takes 77.
        self.assertEqual(out.split(), ['0', '0', '77'])

    def test_allocator_grants_nothing_a_full_table_cannot_record(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        # Two entries: the allocator's own, and the static node found on 50 (replacing the seed).
        out = run_c(tmp, ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    static const int seeds[][2] = {{50, 3}};
    run(50, seeds, 1);
    printf("occupied 125 %d entries %u\n", dc_allocator_is_occupied(&svcs[0], 125), dc_allocator_count(&svcs[0]));
    return 0;
}
""", extra=['-DDC_ALLOCATOR_MAX_ENTRIES=2U']).splitlines()
        self.assertEqual(out[-2:], ['allocated 0 uid1 50 uid2 0', 'occupied 125 0 entries 2'])

    def test_vacated_id_stays_occupied_until_cleared(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    static dc_services_t s;
    uint8_t a[16];
    memset(a, 0xA1, 16);
    dc_allocator_seed(&s, 42, a);
    dc_allocator_seed(&s, 50, a);
    printf("%d %d\n", dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    dc_allocator_clear(&s);
    printf("%d %d\n", dc_allocator_is_occupied(&s, 42), dc_allocator_is_occupied(&s, 50));
    return 0;
}
""")
        self.assertEqual(out.split(), ['1', '1', '0', '0'])

    def test_node_monitor_callback_removing_itself_does_not_hide_the_next(self):
        import types
        from dronecan.app.node_monitor import NodeMonitor
        handle = types.SimpleNamespace(remove=lambda: None)
        node = types.SimpleNamespace(add_handler=lambda *a, **k: handle, periodic=lambda *a, **k: handle)
        monitor = NodeMonitor(node)
        seen = []

        def first(event):
            seen.append('first')
            remover.remove()
        remover = monitor.add_update_handler(first)
        monitor.add_update_handler(lambda event: seen.append('second'))
        monitor._call_event_handlers(object())
        monitor._call_event_handlers(object())
        self.assertEqual(seen, ['first', 'second', 'second'])

    def test_slcan_full_receive_queue_drops_and_counts(self):
        import queue
        import types
        from dronecan.driver import slcan
        rx = queue.Queue(maxsize=1)
        worker = slcan.RxWorker(types.SimpleNamespace(timeout=None), rx, None, None, lambda: False)
        with self.assertLogs('dronecan.driver.common', 'WARNING'):
            for _ in range(3):
                worker._process_slcan_line(b'T1E01550A1C0', local_ts_mono=1.0, local_ts_real=2.0)
        self.assertEqual(rx.qsize(), 1)
        self.assertEqual(worker._overflow.dropped, 2)
        rx.get_nowait()
        worker._process_slcan_line(b'T1E01550A1C1', local_ts_mono=1.0, local_ts_real=2.0)
        self.assertEqual(bytes(rx.get_nowait().data), b'\xc1')       # flows again once drained

    def test_mcast_drops_rtr_and_error_frames(self):
        import importlib
        import struct
        import time
        m = importlib.import_module('dronecan.driver.mcast')

        def packet(message_id):
            body = struct.pack('<HI', 0, message_id) + b'\xc0'
            return struct.pack('<HH', m.MCAST_MAGIC, m.common.crc16_from_bytes(body)) + body, ('10.0.0.2', 5000)

        eff = 1 << 31
        packets = [packet(eff | (1 << 30) | 5),        # RTR flag: dropped
                   packet(eff | (1 << 29) | 6),        # error flag: dropped
                   packet(0x800 | 7),                  # standard ID past 11 bits: dropped
                   packet(eff | 8),
                   packet(0x123)]                      # a standard frame
        _, rx, finish = TenthReview._mcast_worker(self, packets, ('10.0.0.1', 5000))
        try:
            got = [(f.id, f.extended) for f in (rx.get(timeout=10) for _ in range(2))]
            time.sleep(0.1)
            self.assertTrue(rx.empty())
        finally:
            finish()
        self.assertEqual(got, [(8, True), (0x123, False)])



class SeventeenthReview(unittest.TestCase):
    def test_allocator_sees_every_node_on_the_bus(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define N 6
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[N][1 << 16];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];
int main(void)
{
    /* Node 0: allocator (127).  Nodes 1..4: static on 10..13.  Node 5: allocatee preferring 12. */
    for (int i = 0; i < N; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    svcs[N - 1].preferred_node_id = 12;
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = i == 0 ? 127 : i == N - 1 ? 0 : (uint8_t)(9 + i);
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 3000 && nodes[N - 1].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    printf("allocated %u occupied", nodes[N - 1].node_id);
    for (uint8_t id = 10; id <= 13; id++) printf(" %d", dc_allocator_is_occupied(&svcs[0], id));
    printf("\n");
    return 0;
}
""")
        # Four nodes publish NodeStatus: all four IDs are occupied, so 12 goes to no one else.
        self.assertEqual(out.strip(), 'allocated 14 occupied 1 1 1 1')

    def test_undecodable_discovery_reply_releases_discovery(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[3][1 << 16];
static dc_services_t svcs[2];       /* the allocator and the allocatee */
static dc_node_t nodes[3];          /* 0: allocator, 1: allocatee, 2: a node whose replies do not decode */
static unsigned replies;
static void garbled(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)u;
    uint8_t p[122];                 /* the name, last, would be 81 bytes: one past its maximum */
    memset(p, 'x', sizeof p);
    p[40] = 0;                      /* no certificate of authenticity */
    if (dc_respond(n, t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, p, sizeof p, t->timestamp_us) > 0) replies++;
}
int main(void)
{
    static const dc_subscription_t sub42[] = {
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 1, garbled, NULL}};
    static dc_subscription_t subs[2][4];
    for (int i = 0; i < 2; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    for (int i = 0; i < 3; i++) {
        dc_node_config_t c; memset(&c, 0, sizeof c);
        if (i < 2) {
            const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
            memcpy(subs[i], t, sizeof t);
            c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        } else {
            c.subscriptions = sub42; c.subscription_count = 1;
        }
        c.node_id = i == 0 ? 127 : i == 1 ? 0 : 42;
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        if (i < 2) dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS;
    for (int step = 0; step < 3000 && nodes[1].node_id == 0; step++) {
        now += 10 * MS;
        for (int i = 0; i < 3; i++) dc_node_tick(&nodes[i], now);
        for (int i = 0; i < 2; i++) dc_services_tick(&svcs[i], now);
        if (step % 50 == 0) {
            uint8_t st[7] = {0};
            (void)dc_publish(&nodes[2], UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, 16, st, 7, now);
        }
        for (int i = 0; i < 3; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < 3; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
    }
    printf("allocated %u replies %u occupied %d\n", nodes[1].node_id, replies, dc_allocator_is_occupied(&svcs[0], 42));
    return 0;
}
""").split()
        # Three tries (the first and two retries) get replies that do not decode; then the
        # allocator gives up on 42 (still occupied) and serves the allocatee.
        self.assertEqual(out, ['allocated', '125', 'replies', '3', 'occupied', '1'])

    def _shim_deadlines(self, extra):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, dsdlc=True, canard_shim=True)
        return run_c(tmp, r"""
#include <stdio.h>
#include "dronecan.h"
static bool accept(const CanardInstance* i, uint64_t* s, uint16_t d, CanardTransferType t, uint8_t n) {
    (void)i; (void)s; (void)d; (void)t; (void)n; return false;
}
static void rx(CanardInstance* i, CanardRxTransfer* t) { (void)i; (void)t; }
static _Alignas(8) uint8_t arena[1 << 14];
static int send(CanardInstance* ins, uint64_t deadline) {
    static uint8_t tid;
    const uint8_t p[7] = {0};
    CanardTxTransfer t;
    canardInitTxTransfer(&t);
    t.transfer_type = CanardTransferTypeBroadcast; t.data_type_signature = 0x0F0868D0C1A7C6F1ULL;
    t.data_type_id = 341; t.inout_transfer_id = &tid; t.priority = 16; t.payload = p; t.payload_len = 7;
#if CANARD_ENABLE_DEADLINE
    t.deadline_usec = deadline;
#else
    (void)deadline;
#endif
    return canardBroadcastObj(ins, &t);
}
int main(void) {
    static CanardInstance ins;
    canardInit(&ins, arena, sizeof arena, rx, accept, NULL);
    canardSetLocalNodeID(&ins, 10);
    if (send(&ins, 0) != 1) return 2;                       /* no deadline */
    canardCleanupStaleTransfers(&ins, 5000000);             /* 5 s of uptime */
    const CanardCANFrame* f = canardPeekTxQueue(&ins);
    printf("kept %d", f != NULL);
#if CANARD_ENABLE_DEADLINE
    printf(" deadline %llu", f != NULL ? (unsigned long long)f->deadline_usec : 1ULL);
    canardPopTxQueue(&ins);
    if (send(&ins, 4000000) != 1) return 3;                 /* one that has passed */
    canardCleanupStaleTransfers(&ins, 5000000);
    printf(" expired %d", canardPeekTxQueue(&ins) == NULL);
#endif
    printf("\n");
    return 0;
}
""", extra=extra).strip()

    def test_canard_shim_sends_without_deadline_do_not_expire(self):
        self.assertEqual(self._shim_deadlines([]), 'kept 1')
        self.assertEqual(self._shim_deadlines(['-DCANARD_ENABLE_DEADLINE=1']), 'kept 1 deadline 0 expired 1')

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

    def test_io_hook_removing_itself_does_not_hide_the_next(self):
        from dronecan.driver.common import AbstractDriver, CANFrame
        driver = AbstractDriver()
        seen = []

        def first(direction, frame):
            seen.append('first')
            remover.remove()
        remover = driver.add_io_hook(first)
        driver.add_io_hook(lambda direction, frame: seen.append('second'))
        frame = CANFrame(0x1001550A, b'\xc0', True)
        driver._rx_hook(frame)
        driver._tx_hook(frame)
        self.assertEqual(seen, ['first', 'second', 'second'])

    def test_zero_clock_rate_error_is_kept(self):
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        self.assertEqual(TimestampEstimator(max_rate_error=0).max_rate_error, 0.0)
        self.assertEqual(TimestampEstimator().max_rate_error, TimestampEstimator.DEFAULT_MAX_DRIFT_PPM / 1e6)



ALLOCATOR_MANY = r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define MS 1000ULL
#define STATICS 8
#define N (STATICS + 2)
static uint32_t rng = 1234567;
static uint32_t rnd(void* u) { (void)u; rng = rng * 1103515245U + 12345U; return rng >> 8; }
static _Alignas(8) uint8_t arenas[N][1 << 16];
static dc_services_t svcs[N];
static dc_node_t nodes[N];
static dc_subscription_t subs[N][4];
int main(void)
{
    /* Node 0: allocator (127).  Nodes 1..STATICS: static on 10, 11, ...  Last: an allocatee. */
    for (int i = 0; i < N; i++) {
        for (uint8_t k = 0; k < 16; k++) svcs[i].info.hardware_version.unique_id[k] = (uint8_t)(i * 17 + k + 1);
        svcs[i].status_period_ms = 500;
        svcs[i].random = rnd;
    }
    svcs[0].allocator_enabled = true;
    for (int i = 0; i < N; i++) {
        const dc_subscription_t t[] = { DC_SERVICES_SUBSCRIPTIONS(&svcs[i]) };
        memcpy(subs[i], t, sizeof t);
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = subs[i]; c.subscription_count = (uint8_t)(sizeof t / sizeof t[0]);
        c.node_id = i == 0 ? 127 : i == N - 1 ? 0 : (uint8_t)(9 + i);
        c.tx_capacity = 64; c.tid_slots = 12; c.pending_requests = i == 0 ? 4 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
        dc_services_init(&svcs[i], &nodes[i], 1000 * MS);
    }
    uint64_t now = 1000 * MS, last = 0;
    int found = 0;
    for (int step = 0; step < 3000; step++) {
        now += 10 * MS;
        for (int i = 0; i < N; i++) { dc_node_tick(&nodes[i], now); dc_services_tick(&svcs[i], now); }
        for (int i = 0; i < N; i++) {
            const dc_frame_t* f;
            while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
                dc_frame_t g = *f; g.iface = 0;
                for (int j = 0; j < N; j++) if (j != i) (void)dc_rx_frame(&nodes[j], &g, now);
                dc_tx_pop(&nodes[i], 0);
            }
        }
        int k = 0;
        for (int i = 1; i < N - 1; i++) {
            k += dc_allocator_find_uid(&svcs[0], svcs[i].info.hardware_version.unique_id) == 9 + i;
        }
        if (k > found) { found = k; last = now - 1000 * MS; }
    }
    printf("identified %d last %u ms allocated %u\n", found, (unsigned)(last / MS), nodes[N - 1].node_id);
    return 0;
}
"""


class PendingResponseSessions(unittest.TestCase):
    def _many(self, extra=()):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_MANY, extra=list(extra)).split()
        return int(out[1]), int(out[3]), int(out[6])

    def test_allocator_identifies_nodes_at_bus_speed(self):
        # Eight static nodes, one GetNodeInfo response session: each was ~2 s (on its last retry).
        identified, last_ms, allocated = self._many()
        self.assertEqual((identified, allocated), (8, 125))
        self.assertLess(last_ms, 500)

    def test_short_request_timeout_still_identifies_every_node(self):
        # With 500 ms, three tries ended inside the 2 s a previous replier kept the session.
        identified, last_ms, allocated = self._many(['-DDC_REQUEST_TIMEOUT_US=500000U'])
        self.assertEqual((identified, allocated), (8, 125))
        self.assertLess(last_ms, 500)

    def test_reply_takes_only_a_finished_session_and_only_when_wanted(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arenas[4][1 << 15];
static dc_node_t nodes[4];          /* 0: the requester (10); 1..3: servers 20, 21, 22 */
static unsigned got[4], timeouts;
static void on_reply(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)n; (void)u;
    if (t->timed_out) { timeouts++; return; }
    if (t->source >= 20 && t->source <= 22 && t->length == 60) got[t->source - 19]++;
}
static void on_request(dc_node_t* n, const dc_transfer_t* t, void* u)
{
    (void)u;
    uint8_t p[60];                  /* nine classic frames */
    memset(p, t->destination, sizeof p);
    (void)dc_respond(n, t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, p, sizeof p, t->timestamp_us);
}
static dc_frame_t frames[4][16];
static int count[4];
static void collect(int i, uint64_t now)
{
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&nodes[i], 0, now)) != NULL) {
        frames[i][count[i]] = *f; frames[i][count[i]].iface = 0; count[i]++;
        dc_tx_pop(&nodes[i], 0);
    }
}
static int feed(int i, int from, int to, uint64_t now)   /* returns the start frame's result */
{
    int first = 0;
    for (int k = from; k < to; k++) {
        const int r = dc_rx_frame(&nodes[0], &frames[i][k], now);
        if (k == from) first = r;
    }
    return first;
}
int main(void)
{
    static const dc_subscription_t rsub[] = {
        {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1, on_reply, NULL}};
    static const dc_subscription_t qsub[] = {
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 1, on_request, NULL}};
    for (int i = 0; i < 4; i++) {
        dc_node_config_t c; memset(&c, 0, sizeof c);
        c.subscriptions = i == 0 ? rsub : qsub; c.subscription_count = 1;
        c.node_id = i == 0 ? 10 : (uint8_t)(19 + i);
        c.tx_capacity = 32; c.tid_slots = 4; c.pending_requests = i == 0 ? 3 : 0;
        if (dc_node_init(&nodes[i], &c, arenas[i], sizeof arenas[i]) != DC_OK) return 2;
    }
    const uint64_t t0 = 10000000;
    for (uint8_t server = 20; server <= 22; server++) {
        if (dc_request(&nodes[0], server, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                       UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 30, NULL, 0, t0, on_reply, NULL) < 0) return 3;
    }
    collect(0, t0);
    for (int k = 0; k < count[0]; k++) {
        for (int i = 1; i < 4; i++) (void)dc_rx_frame(&nodes[i], &frames[0][k], t0);
    }
    for (int i = 1; i < 4; i++) collect(i, t0);
    /* 20's reply is mid-reassembly: 21's may not take its session. */
    feed(1, 0, 2, t0 + 1000);
    printf("mid %d\n", feed(2, 0, count[2], t0 + 2000));
    feed(1, 2, count[1], t0 + 3000);
    /* 20's is finished: 21's (still wanted) takes the session. */
    printf("finished %d\n", feed(2, 0, count[2], t0 + 4000));
    /* 22's request times out; its late reply is wanted by no request and takes nothing. */
    dc_node_tick(&nodes[0], t0 + 1500000);
    printf("late %d\n", feed(3, 0, count[3], t0 + 1500000));
    /* A repeat of 21's reply is still dropped by its session. */
    feed(2, 0, count[2], t0 + 1600000);
    printf("got %u %u %u timeouts %u\n", got[1], got[2], got[3], timeouts);
    return 0;
}
""").splitlines()
        # -27: DC_RX_NO_MEMORY (no session); 0: start frame accepted.
        self.assertEqual(out, ['mid -27', 'finished 0', 'late -27', 'got 1 1 0 timeouts 1'])


class EighteenthReview(unittest.TestCase):
    def test_dsdlc_one_service_part_generates_both_halves(self):
        import re
        tmp = tempfile.mkdtemp()
        header = generate(tmp, {'uavcan.protocol.GetNodeInfo': 'request:decode'}, dsdlc=True)
        names = sorted(set(re.findall(r'\buavcan_protocol_GetNodeInfo(?:Request|Response)_(?:en|de)code\b', header)))
        self.assertEqual(names, ['uavcan_protocol_GetNodeInfoRequest_decode', 'uavcan_protocol_GetNodeInfoRequest_encode',
                                 'uavcan_protocol_GetNodeInfoResponse_decode', 'uavcan_protocol_GetNodeInfoResponse_encode'])
        with self.assertRaises(config.ConfigError):
            generate(tmp, {'uavcan.protocol.GetNodeInfo': 'reply:decode'}, dsdlc=True)

    def test_file_server_answers_a_path_that_is_not_utf8(self):
        import logging
        import types
        import dronecan
        from dronecan.app import file_server
        node = types.SimpleNamespace(is_anonymous=False,
                                     add_handler=lambda dt, cb: types.SimpleNamespace(remove=lambda: None))
        server = file_server.FileServer(node, [tempfile.mkdtemp()])
        P = dronecan.uavcan.protocol.file
        for call, req in ((server._get_info, P.GetInfo.Request(path=P.Path(path=b'\xff\xfe.bin'))),
                          (server._read, P.Read.Request(offset=0, path=P.Path(path=b'\xff\xfe.bin')))):
            e = types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=5), request=req)
            with self.assertLogs(file_server.logger, logging.DEBUG):
                resp = call(e)
            self.assertEqual(resp.error.value, resp.error.UNKNOWN_ERROR)

    def test_mavcan_drops_rtr_error_and_long_standard_frames(self):
        script = r"""
import os, queue, sys, threading, time, types
EXT, RTR, ERR = 1 << 31, 1 << 30, 1 << 29
class Msg:
    def __init__(self, i): self.id, self.data, self.len = i, [1, 2, 0xC0], 3
    bus = 0
    def get_type(self): return 'CAN_FRAME'
    def get_srcSystem(self): return 1
inbox = [Msg(0x1001550A | EXT | RTR), Msg(0x1001550A | EXT | ERR), Msg(0x1001550A), Msg(0x800),
         Msg(0x1001550A | EXT), Msg(0x7FF)]
class Mav:
    def can_frame_send(self, *a): pass
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a): pass
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self): self.mav = Mav()
    def recv_match(self, **kw):
        time.sleep(0.001)
        return inbox.pop(0) if inbox else None
    def packet_loss(self): return 0.0
    def close(self): pass
    def setup_signing(self, *a, **kw): pass
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = lambda url, **kw: Conn()
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
deadline = time.monotonic() + 10
while inbox and time.monotonic() < deadline:
    time.sleep(0.05)
time.sleep(0.2)
stop.put('QUIT')
w.join(5)
got = []
while not rx.empty():
    f = rx.get()
    if hasattr(f, 'extended'):
        got.append('%X/%d' % (f.id, f.extended))
print(' '.join(got))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split(), ['1001550A/1', '7FF/0'], out.stderr[-2000:])

    def test_linux_names_take_native_socketcan_unless_a_bustype_is_named(self):
        import dronecan.driver as drv

        class Native:
            def __init__(self, name, **kw):
                self.name = name

        class Python(Native):
            pass

        saved = drv.SocketCAN, drv.PythonCAN
        drv.SocketCAN, drv.PythonCAN = Native, Python
        try:
            self.assertIs(type(drv.make_driver('can0')), Native)            # CAN FD and bit rate switching
            self.assertIs(type(drv.make_driver('can0', bustype='virtual')), Python)
        finally:
            drv.SocketCAN, drv.PythonCAN = saved

    def test_node_refuses_interfaces_past_eight(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'})
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t arena[65536] __attribute__((aligned(8)));
int main(void) {
    dc_node_t n; dc_node_config_t c;
    for (uint8_t k = 8; k <= 9; k++) {
        memset(&c, 0, sizeof c);
        c.node_id = 10; c.tx_capacity = 16; c.tid_slots = 2; c.interfaces = k;
        printf("%d ", dc_node_init(&n, &c, arena, sizeof arena));
    }
    printf("%d\n", DC_ERR_ARGUMENT);
    return 0;
}
""", extra=['-DDC_MAX_IFACES=9U'])
        ok8, bad9, arg = out.split()
        self.assertEqual((ok8, bad9), ('0', arg))

    def test_socketcan_fallback_closes_its_descriptor_on_setup_errors(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        script = """
import importlib, socket
if hasattr(socket, 'CAN_RAW'):
    del socket.CAN_RAW
sc = importlib.import_module('dronecan.driver.socketcan')
class FakeLibc:
    def __init__(self, index, bound):
        self.index, self.bound, self.closed = index, bound, []
    def socket(self, *a): return 42
    def setsockopt(self, *a): return 0
    def fcntl(self, *a): return 0
    def if_nametoindex(self, name): return self.index
    def bind(self, *a): return self.bound
    def close(self, fd): self.closed.append(fd)
for index, bound in ((0, 0), (3, -1)):
    sc.libc = FakeLibc(index, bound)
    try:
        sc.get_socket('can9')
        print('opened')
    except sc.DriverError:
        print('closed', sc.libc.closed)
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=60)
        self.assertEqual(out.stdout.splitlines(), ['closed [42]', 'closed [42]'], out.stderr[-2000:])

    def test_native_socketcan_closes_its_socket_when_bind_fails(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        import socket
        from dronecan.driver import socketcan
        if not socketcan.NATIVE_SOCKETCAN:
            self.skipTest('no native CAN sockets')
        closed = []

        class Sock:
            def __init__(self, *a):
                pass

            def bind(self, addr):
                raise OSError(19, 'No such device')

            def close(self):
                closed.append(True)

        saved = socket.socket
        socket.socket = Sock
        try:
            with self.assertRaises(OSError):
                socketcan.get_socket('can9')
        finally:
            socket.socket = saved
        self.assertEqual(closed, [True])

    def test_cc_keeps_quoted_paths_and_arguments(self):
        from sfwa_dronecan.runtime import native
        saved = os.environ.get('CC')
        os.environ['CC'] = '"/opt/my cc/bin/gcc" -m64 -DNAME="a b"'
        try:
            self.assertEqual(native._compiler(), ['/opt/my cc/bin/gcc', '-m64', '-DNAME=a b'])
        finally:
            if saved is None:
                del os.environ['CC']
            else:
                os.environ['CC'] = saved


class NineteenthReview(unittest.TestCase):
    def test_allocator_binds_a_moved_unique_id_once(self):
        import dronecan as dc
        table = dc.app.dynamic_node_id.CentralizedServer.AllocationTable(':memory:')
        try:
            uids = [bytes([k] * 16) for k in (1, 2, 3)]
            for k, uid in enumerate(uids):           # moved within the second: the rows' ts are equal
                table.set(uid, 40 + 2 * k)
                table.set(uid, 41 + 2 * k)
            self.assertEqual([table.get_node_id(u) for u in uids], [41, 43, 45])
            for old in (40, 42, 44):                  # the ID left behind stays occupied, bound to nobody
                self.assertTrue(table.is_known_node_id(old))
                self.assertIsNone(table.get_unique_id(old))
            self.assertEqual(sorted(n for u, n in table.get_entries() if u is not None), [41, 43, 45])
        finally:
            table.close()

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

    def test_named_vbus_node_runs_on_the_bus_clock(self):
        import dronecan
        from sfwa_dronecan.vbus import VirtualBus
        name = 'review19-%d' % os.getpid()
        node = dronecan.make_node('vbus:' + name, node_id=10)
        bus = VirtualBus.named(name)
        try:
            self.assertIs(node._clock, bus.clock)
            timed_out = []
            node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 99, timed_out.append, timeout=0.5)
            start = bus.frames
            bus.run(10.0, nodes=[node])                     # simulated seconds, run faster than real time
            self.assertGreaterEqual(bus.frames - start, 9)   # NodeStatus each simulated second
            self.assertEqual(timed_out, [None])              # the request timed out in simulated time
        finally:
            node.close()


class TwentiethReview(unittest.TestCase):
    SEED = 0x1234

    def _frames(self, tids):
        from sfwa_dronecan.runtime.transport import Transport as T, MESSAGE
        tx = T(lambda *a: None, node_id=10)
        out = {}
        try:
            for tid in tids:
                tx.send(MESSAGE, 16383, self.SEED, bytes([tid, 0xEE]), tid, priority=16)
                out[tid] = [(f.id, f.data) for f in tx.drain()]
        finally:
            tx.close()
        return out

    def test_reception_follows_chapter_4_1_transfer_ids(self):
        """Ben (2026-11-30): follow the spec exactly. Any start frame but a repeat of the previous
        transfer ID restarts the session, so a sender restarting its counter is followed at once;
        on a link that reorders frames a late, older transfer is delivered too."""
        from sfwa_dronecan.runtime.transport import Transport as T
        fr = self._frames(range(32))
        rx, now = T(lambda t, d, s: self.SEED, node_id=1), 1000

        def feed(tids, step=100):
            nonlocal now
            got = []
            for tid in tids:
                now += step
                for cid, data in fr[tid]:
                    got += [t.payload[0] for t in rx.rx(cid, data, now)[1]]
            return got

        try:
            self.assertEqual(feed([9, 8, 10, 9, 12]), [9, 8, 10, 9, 12])
            self.assertEqual(feed([12, 0, 1]), [0, 1])          # a repeat is dropped; a restart is not
        finally:
            rx.close()

    def test_node_monitor_announces_a_node_first_seen_by_its_info(self):
        import types
        import dronecan
        ns = types.SimpleNamespace
        node = ns(_clock=lambda: 1.0, add_handler=lambda *a, **k: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None))
        monitor = dronecan.app.node_monitor.NodeMonitor(node)
        events = []
        monitor.add_update_handler(lambda ev: events.append((ev.event_id, ev.entry.node_id)))
        resp = dronecan.uavcan.protocol.GetNodeInfo.Response(name='peer')
        monitor._on_info_response(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), response=resp))
        status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=5)
        monitor._on_node_status(ns(transfer=ns(source_node_id=42, ts_monotonic=1.5), message=status,
                                   node=ns(is_anonymous=False)))
        self.assertEqual(events, [('new', 42), ('info_update', 42)])

    def test_large_primitive_arrays_stay_usable(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwavendor')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20121.Bits.uavcan'), 'w') as f:
            f.write('bool[<=65535] bits\n')
        script = """
import sys
import dronecan
dronecan.load_dsdl(sys.argv[1])
Bits = dronecan.thirdparty.sfwavendor.Bits
m = Bits()
m.bits = [True] * 40000
m2 = Bits(bits=[1, 0] * 30000)
print(len(m.bits), sum(m.bits), len(m2.bits), sum(m2.bits))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script, ns_dir], env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.stdout.split(), ['40000', '40000', '60000', '30000'], r.stderr[-2000:])

    def test_c_nodes_on_a_virtual_bus_get_no_standard_frames(self):
        import ctypes
        from sfwa_dronecan.vbus import VirtualBus, CNodeLibrary, Endpoint, Frame

        class Lib:
            def __init__(self):
                self.ids = []

            def sim_rx(self, can_id, data, n, fd, now):
                self.ids.append(can_id)
                return 0

            def sim_tick(self, now):
                pass

            def sim_tx(self, *a):
                return 0

        bus = VirtualBus()
        c = CNodeLibrary.__new__(CNodeLibrary)      # a C node without building one
        c.lib, c.endpoint = Lib(), Endpoint(bus, 'cnode')
        c._id, c._fd, c._data = ctypes.c_uint32(), ctypes.c_uint8(), (ctypes.c_uint8 * 64)()
        bus.c_nodes.append(c)
        sender = bus._endpoint('py')
        bus.transmit(sender, Frame(0x0A, b'\x01\xc0', False, False))           # standard: not DroneCAN
        bus.transmit(sender, Frame(0x1001550A, b'\x01\xc0', False, True))
        bus.step(0.001)
        self.assertEqual(c.lib.ids, [0x1001550A])


class TwentyFirstReview(unittest.TestCase):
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

    def test_bootloader_drops_superseded_reassembly_and_anonymous_services(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.GetNodeInfo': 'both'}, profile='bootloader')
        self.assertEqual(run_c(tmp, self.BOOT).split(), ['0', '1', '1', '31', '0'])

    def test_mavcan_drops_frames_longer_than_their_format(self):
        script = r"""
import os, queue, sys, threading, time, types
EXT = 1 << 31
class Msg:
    def __init__(self, kind, n, size):
        self.kind, self.id, self.len = kind, 0x1001550A | EXT, n
        self.data = [0xC0] * size
    bus = 0
    def get_type(self): return self.kind
    def get_srcSystem(self): return 1
inbox = [Msg('CAN_FRAME', 9, 8), Msg('CANFD_FRAME', 65, 64), Msg('CAN_FRAME', 8, 8), Msg('CANFD_FRAME', 64, 64)]
class Mav:
    def can_frame_send(self, *a): pass
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a): pass
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self): self.mav = Mav()
    def recv_match(self, **kw):
        time.sleep(0.001)
        return inbox.pop(0) if inbox else None
    def packet_loss(self): return 0.0
    def close(self): pass
    def setup_signing(self, *a, **kw): pass
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = lambda url, **kw: Conn()
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
deadline = time.monotonic() + 10
while inbox and time.monotonic() < deadline:
    time.sleep(0.05)
time.sleep(0.2)
stop.put('QUIT')
w.join(5)
got = []
while not rx.empty():
    f = rx.get()
    if hasattr(f, 'extended'):
        got.append('%d/%d' % (len(f.data), f.canfd))
print(' '.join(got))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split(), ['8/0', '64/1'], out.stderr[-2000:])

    def _monitor(self, now):
        import types
        import dronecan
        ns = types.SimpleNamespace
        node = ns(_clock=lambda: now[0], add_handler=lambda *a, **k: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None))
        return dronecan.app.node_monitor.NodeMonitor(node)

    def test_node_monitor_offline_callback_may_look_the_node_up(self):
        import types
        import dronecan
        ns = types.SimpleNamespace
        now = [1.0]
        monitor = self._monitor(now)
        status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=5)
        monitor._on_node_status(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), message=status,
                                   node=ns(is_anonymous=True)))
        seen = []

        def on_event(ev):
            if ev.event_id == ev.EVENT_ID_OFFLINE:
                seen.append(monitor.exists(42))
                with self.assertRaises(KeyError):
                    monitor.get(42)

        monitor.add_update_handler(on_event)
        now[0] = 1.0 + monitor.TIMEOUT + 1
        with self.assertRaises(KeyError):
            monitor.get(42)
        self.assertEqual(seen, [False])

    def test_remote_names_that_are_not_utf8(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        ns = types.SimpleNamespace
        monitor = self._monitor([1.0])
        events = []
        monitor.add_update_handler(lambda ev: events.append(ev.event_id))
        resp = dronecan.uavcan.protocol.GetNodeInfo.Response(name=b'node\xff')
        monitor._on_info_response(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), response=resp))
        self.assertEqual(events, ['new', 'info_update'])
        r = dronecan.uavcan.protocol.param.GetSet.Response(name=b'p\xfe')
        r.value.string_value = b'v\xff'
        p = ParamClient._param(3, r)
        self.assertEqual((p.name, p.value), ('p�', 'v�'))

    def test_reloaded_type_leaves_its_old_data_type_id(self):
        first, second = tempfile.mkdtemp(), tempfile.mkdtemp()
        for root, name in ((first, '20121.Foo.uavcan'), (second, '20122.Foo.uavcan')):
            os.makedirs(os.path.join(root, 'sfwavendor'))
            with open(os.path.join(root, 'sfwavendor', name), 'w') as f:
                f.write('uint8 x\n')
        script = """
import os, sys
import dronecan
dronecan.load_dsdl(os.path.join(sys.argv[1], 'sfwavendor'))
dronecan.load_dsdl(os.path.join(sys.argv[2], 'sfwavendor'), exclude_dist=True)
print(sorted(k[0] for k, v in dronecan.DATATYPES.items() if v.full_name == 'sfwavendor.Foo'))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script, first, second], env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.stdout.split(), ['[20122]'], r.stderr[-2000:])


class TwentySecondReview(unittest.TestCase):
    def test_fd_lengths_no_dlc_gives_are_refused(self):
        from sfwa_dronecan.runtime.transport import Transport
        rx = Transport(lambda t, d, s: 0x1234, node_id=1)
        try:
            cid = (16 << 24) | (16383 << 8) | 10                     # a message from node 10
            got = {}
            for n, tid in ((10, 1), (12, 2), (15, 3), (16, 4)):        # frame lengths, tail included
                r, transfers = rx.rx(cid, bytes(n - 1) + bytes([0xC0 | tid]), 1000 + tid, fd=True)
                got[n] = (r, len(transfers))
            self.assertEqual(got[10][0], -22)                          # DC_RX_BAD_FRAME
            self.assertEqual(got[15][0], -22)
            self.assertEqual((got[12][1], got[16][1]), (1, 1))
        finally:
            rx.close()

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

    def test_socketcan_and_python_can_drop_remote_and_error_frames(self):
        import queue
        import struct
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        from dronecan.driver import socketcan
        from dronecan.driver.common import AbstractDriver
        if not socketcan.NATIVE_SOCKETCAN:
            self.skipTest('no native CAN sockets')
        packets = [struct.pack('=IB3x8s', 0x1001550A | f, 1, b'\xc0'.ljust(8, b'\0'))
                   for f in (0xC0000000, 0xA0000000, 0x80000000)]           # RTR, error, data

        class Sock:
            def recvmsg(self, *a):
                return packets.pop(0), [], 0, None

        d = socketcan.SocketCAN.__new__(socketcan.SocketCAN)
        AbstractDriver.__init__(d)
        d._write_feedback_queue = queue.Queue()
        d._poll_rx = type('Poll', (), {'poll': lambda self, t: True})()
        d.socket = Sock()
        got = [d.receive(0) for _ in range(3)]
        self.assertEqual(got[:2], [None, None])
        self.assertEqual((got[2].id, got[2].extended), (0x1001550A, True))
        try:
            import can
        except ImportError:
            return
        from dronecan.driver import python_can
        msgs = [can.Message(arbitration_id=0x1001550A, is_extended_id=True, is_remote_frame=True),
                can.Message(arbitration_id=0x1001550A, is_extended_id=True, is_error_frame=True),
                can.Message(arbitration_id=0x1001550A, is_extended_id=True, data=b'\xc0')]
        p = python_can.PythonCAN.__new__(python_can.PythonCAN)
        AbstractDriver.__init__(p)
        p._write_feedback_queue = queue.Queue()
        p._bus = type('Bus', (), {'recv': lambda self, timeout=None: msgs.pop(0)})()
        got = [p.receive(0) for _ in range(3)]
        self.assertEqual(got[:2], [None, None])
        self.assertEqual(got[2].id, 0x1001550A)

    def test_a_fresh_union_shows_its_first_field(self):
        import dronecan
        v = dronecan.uavcan.protocol.param.Value()
        from dronecan.introspect import to_json_compatible_object
        self.assertEqual(to_json_compatible_object(v), {'empty': {}})
        self.assertIn('empty', dronecan.to_yaml(v))
        v.integer_value = 7
        self.assertEqual(to_json_compatible_object(v), {'integer_value': 7})

    def test_mavcan_reconnect_closes_the_old_link(self):
        script = r"""
import os, queue, sys, threading, time, types
conns = []
class Mav:
    def can_frame_send(self, *a): pass
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a): pass
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self):
        self.mav, self.closed = Mav(), False
    def recv_match(self, **kw):
        time.sleep(0.005)
        if self is conns[0]:
            raise OSError('link down')
        return None
    def packet_loss(self): return 0.0
    def close(self): self.closed = True
    def setup_signing(self, *a, **kw): pass
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = lambda url, **kw: conns.append(Conn()) or conns[-1]
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
deadline = time.monotonic() + 10
while len(conns) < 2 and time.monotonic() < deadline:
    time.sleep(0.05)
time.sleep(0.1)
print(len(conns), conns[0].closed, conns[1].closed)
stop.put('QUIT')
w.join(5)
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split(), ['2', 'True', 'False'], out.stderr[-2000:])

    def test_file_playback_refuses_unusable_speedups(self):
        import importlib
        filedrv = importlib.import_module('dronecan.driver.file')
        path = os.path.join(tempfile.mkdtemp(), 'log.bin')
        _log(path, [(1.0, 0x1001550A, True, b'\x01', False)])
        for bad in (0, -2, -0.5, float('nan')):
            with self.assertRaises(ValueError, msg=bad):
                filedrv.file(path, readonly=True, speedup=bad)
        for good in (-1, 0.5, 4):
            filedrv.file(path, readonly=True, speedup=good).close()

    def test_slcan_reopens_a_port_at_end_of_file(self):
        import pty
        from dronecan.driver import posix_serial, slcan
        try:
            master, slave = pty.openpty()
        except OSError:
            self.skipTest('no pseudo-terminals here')
        try:
            port = posix_serial.Serial(os.ttyname(slave), 115200)
            port.timeout = 0
            os.close(master)                         # the other end goes away: readable, no data
            master = None
            r = slcan.RetrySerial.__new__(slcan.RetrySerial)
            r.conn, r.timeout, reopened = port, 0, []

            def retry():
                reopened.append(True)
                r.conn = type('Port', (), {'read': lambda self, n: b'x', 'timeout': 0})()

            r.retry = retry
            r.select_read(0.5)
            self.assertEqual((r.read(10), reopened), (b'x', [True]))
            port.close()
        finally:
            if master is not None:
                os.close(master)
            os.close(slave)

    def test_transmit_hooks_run_for_every_send_and_on_close(self):
        import queue
        import threading
        from dronecan.driver import python_can
        from dronecan.driver.common import AbstractDriver, CANFrame
        p = python_can.PythonCAN.__new__(python_can.PythonCAN)
        AbstractDriver.__init__(p)
        p._write_queue, p._write_feedback_queue = queue.Queue(), queue.Queue()
        p._writer_thread_should_stop = False
        p._writer_thread = threading.Thread(target=lambda: None)
        p._writer_thread.start()
        p._bus = type('Bus', (), {'shutdown': lambda self: None,
                                  'recv': lambda self, timeout=None: None})()
        sent = []
        p.add_io_hook(lambda direction, frame: sent.append((direction, frame.id)))
        for i in range(3):
            p._write_feedback_queue.put(CANFrame(0x100 + i, bytearray(b'\xc0'), True))
        p.receive(0)                                   # one call dispatches all three
        p._write_feedback_queue.put(CANFrame(0x200, bytearray(b'\xc0'), True))
        p.close()                                      # and close the last one
        self.assertEqual([i for _, i in sent], [0x100, 0x101, 0x102, 0x200])



class TwentyThirdReview(unittest.TestCase):
    def test_close_sends_the_frames_queued_before_it(self):
        import errno
        import struct
        import time
        from unittest import mock
        from dronecan.driver import python_can, socketcan
        from dronecan.driver.common import CANFrame
        frames = [CANFrame(0x100 + i, bytearray(b'\xc0'), True) for i in range(20)]
        sent, full = [], [False]

        def record(can_id):
            if full[0]:
                raise OSError(errno.ENOBUFS, 'No buffer space available')
            time.sleep(0.002)
            sent.append(can_id)

        class Sock:
            def __init__(self):
                self.r, self.w = os.pipe()
            def fileno(self): return self.r
            def setsockopt(self, *a): pass
            def send(self, raw): record(struct.unpack('=I', raw[:4])[0] & 0x1FFFFFFF)
            def close(self): os.close(self.r); os.close(self.w)

        class Bus:
            def __init__(self, **kw): pass
            def send(self, msg): record(msg.arbitration_id)
            def flush_tx_buffer(self): pass
            def shutdown(self): pass
            def recv(self, timeout=None): return None

        def make_socketcan():
            with mock.patch.object(socketcan, 'get_socket', lambda name: Sock()):
                return socketcan.SocketCAN('can0')

        makers = [make_socketcan]
        if python_can.PythonCAN is not None:
            def make_python_can():
                with mock.patch.object(python_can.can.interface, 'Bus', Bus):
                    return python_can.PythonCAN('can0', bustype='virtual')
            makers.append(make_python_can)
        for make in makers:
            del sent[:]
            full[0] = False
            d = make()
            for f in frames:
                d.send_frame(f)
            d.close()                                  # right after queueing: nothing is lost
            self.assertEqual(sent, [f.id for f in frames], make.__name__)
            # A bus that never takes a frame holds close() for CLOSE_TIMEOUT, not for ever.
            full[0] = True
            d = make()
            d.CLOSE_TIMEOUT = 0.2
            for f in frames:
                d.send_frame(f)
            started = time.monotonic()
            with self.assertLogs('dronecan.driver', level='WARNING'):     # the unsent frames are reported
                d.close()
            self.assertLess(time.monotonic() - started, 5, make.__name__)

    def test_allocators_grant_nothing_to_an_all_zero_unique_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    for (int i = 0; i < 16; i++) m.unique_id.data[i] = tag == 0U ? 0U : (uint8_t)(tag + i);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    if (len < 0) return -1;
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0;
    t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames;
}
int main(void) {
    for (int i = 0; i < 16; i++) s.info.hardware_version.unique_id[i] = (uint8_t)(200 + i);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1000000);
    uint64_t now = 2000000;
    while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0);
    for (int k = 0; k < 3; k++) printf("zero %d\n", request(0, now += 1000));
    printf("set %d\n", request(1, now += 1000) > 0);
    printf("occupied 125 %d 124 %d\n", dc_allocator_is_occupied(&s, 125), dc_allocator_is_occupied(&s, 124));
    return 0;
}
""")
        # Three restarts of an unprogrammed node take no IDs; a real unique ID gets the highest.
        self.assertEqual(out.splitlines(), ['zero 0', 'zero 0', 'zero 0', 'set 1', 'occupied 125 1 124 0'])

        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            sent = []
            for uid in (bytes(16), bytes(16), bytes(range(1, 17))):
                srv._query = uid
                srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
        finally:
            srv.close()

    def test_mavcan_reconnects_when_the_forwarding_refresh_fails(self):
        script = r"""
import os, queue, sys, threading, time, types
conns = []
class Mav:
    def __init__(self, conn): self.conn = conn
    def can_frame_send(self, *a): pass
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a):
        self.conn.forwards += 1
        if self.conn is conns[0] and self.conn.forwards > 1:
            raise OSError('link down')          # the link dies while idle: the 1 Hz refresh finds it
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self):
        self.mav, self.closed, self.forwards = Mav(self), False, 0
    def recv_match(self, **kw):
        time.sleep(0.005)
        return None
    def packet_loss(self): return 0.0
    def close(self): self.closed = True
    def setup_signing(self, *a, **kw): pass
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = lambda url, **kw: conns.append(Conn()) or conns[-1]
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
deadline = time.monotonic() + 15
while len(conns) < 2 and w.is_alive() and time.monotonic() < deadline:
    time.sleep(0.05)
time.sleep(0.1)
print(len(conns), conns[0].closed, w.is_alive())
stop.put('QUIT')
w.join(5)
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split(), ['2', 'True', 'True'], out.stderr[-2000:])

    def test_parameter_enumeration_stops_at_the_last_index(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        GetSet = dronecan.uavcan.protocol.param.GetSet
        r = GetSet.Response(name='p')
        r.value.integer_value = 1
        pending, asked = [], []

        class FakeNode:                                # a node with 8192 parameters, answering later
            def request(self, payload, target, callback, priority=None, timeout=None):
                asked.append(payload.index)
                pending.append(lambda: callback(types.SimpleNamespace(response=r)))

        done = []
        client = ParamClient(FakeNode(), 20)
        client.fetch_all(done.append)
        while pending and len(asked) <= 8200:
            pending.pop(0)()
        self.assertEqual([len(p) for p in done], [8192])
        self.assertEqual(asked[-1], 8191)
        for bad in (8192, -1):
            with self.assertRaises(ValueError, msg=bad):
                client.get(bad, done.append)


class TwentyFourthReview(unittest.TestCase):
    def test_allocator_checks_an_id_again_after_its_node_restarts(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
static void info(uint8_t src, uint8_t tag, uint64_t now) {
    static struct uavcan_protocol_GetNodeInfoResponse r; memset(&r, 0, sizeof r);
    uid(r.hardware_version.unique_id, tag);
    static uint8_t buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&r, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_RESPONSE; t.source = src;
    t.destination = 127; t.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID; t.timestamp_us = now;
    dc_services_on_get_node_info_response(&n, &t, &s);
}
/* An anonymous allocation request for unique ID `tag`: 1 if the allocator answered. */
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    uid(m.unique_id.data, tag);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0; t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames > 0;
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0);
    status(42, 100, now);
    info(42, 1, now);                                 /* unique ID 1 holds 42 */
    status(42, 101, now += S);
    printf("steady %d\n", request(1, now));           /* 1 asks again: 42 is granted */
    status(42, 3, now += S);                          /* 42 restarted: perhaps another device */
    printf("restarted %d\n", request(1, now));        /* not granted until 42 is asked again */
    info(42, 2, now);                                 /* it was: unique ID 2 */
    status(42, 4, now += S);
    const int granted = request(1, now);
    uint8_t one[16]; uid(one, 1);
    printf("granted %d %u\n", granted, dc_allocator_find_uid(&s, one));     /* a free ID, not 42 */
    status(42, 10, now += 6 * S);                     /* back after more than OFFLINE_TIMEOUT_MS */
    printf("returned %d\n", request(2, now));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['steady 1', 'restarted 0', 'granted 1 125', 'returned 0'])

    def test_promiscuous_reception_refuses_service_frames_to_node_0(self):
        from sfwa_dronecan.runtime import transport as ct
        t = ct.Transport(lambda tr, dtid, src: 0x1234, node_id=10)
        try:
            def response(dest):
                return (30 << 24) | (1 << 16) | (dest << 8) | 0x80 | 20     # GetNodeInfo response from 20
            result, got = t.rx(response(0), b'\xc0', 1000)
            self.assertEqual((ct.RX_RESULTS.get(result, result), got), ('bad frame', []))
            result, got = t.rx(response(30), b'\xc1', 2000)                 # another node's: seen
            self.assertEqual(len(got), 1, ct.RX_RESULTS.get(result, result))
        finally:
            t.close()

    def test_a_refused_request_leaves_its_transfer_id(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=20, clock=clock)
        req = dronecan.uavcan.protocol.param.GetSet.Request(index=0)   # nobody answers
        client.request(req, 10, lambda e: None, timeout=1.0)            # transfer ID 0, given up first
        for _ in range(31):
            client.request(req, 10, lambda e: None, timeout=30.0)
        with self.assertRaises(dronecan.UAVCANException):
            client.request(req, 10, lambda e: None, timeout=30.0)
        clock.advance(1.5)
        client.spin(0)                                                  # transfer ID 0 is free again
        client.request(req, 10, lambda e: None, timeout=30.0)

    def test_timestamps_survive_a_wall_clock_step_back(self):
        from dronecan.driver.timestamp_estimator import SourceTimeResolver, TimestampEstimator
        r = SourceTimeResolver(source_clock_overflow_period=60)
        r.update(1.0, 1000.0)
        r.update(2.0, 1001.0)
        r.update(3.0, 500.0)                                            # NTP stepped the clock back
        est = TimestampEstimator(max_rate_error=100e-6, source_clock_overflow_period=60,
                                 max_phase_error_to_resync=0.05)
        got = [est.update(src, tgt) for src, tgt in ((1.0, 1000.0), (2.0, 1001.0), (3.0, 500.0), (4.0, 501.0))]
        self.assertAlmostEqual(got[2], 500.0, places=3)
        self.assertAlmostEqual(got[3], 501.0, places=3)

    def test_sends_are_refused_once_the_io_process_exits(self):
        import queue
        import types
        import importlib
        from unittest import mock
        from dronecan.driver.common import AbstractDriver, CANFrame, DriverError
        mcast = importlib.import_module('dronecan.driver.mcast')
        mavutil = types.ModuleType('pymavlink.mavutil')
        fake = types.ModuleType('pymavlink')
        fake.mavutil = mavutil
        with mock.patch.dict(sys.modules, {'pymavlink': fake, 'pymavlink.mavutil': mavutil}):
            sys.modules.pop('dronecan.driver.mavcan', None)
            mavcan = importlib.import_module('dronecan.driver.mavcan')
        sys.modules.pop('dronecan.driver.mavcan', None)
        dead = types.SimpleNamespace(is_alive=lambda: False, exitcode=1)
        for cls in (mcast.mcast, mavcan.MAVCAN):
            d = cls.__new__(cls)
            AbstractDriver.__init__(d)
            d.proc, d.tx_queue = dead, queue.Queue()
            hooked = []
            d.add_io_hook(lambda direction, frame: hooked.append(frame))
            with self.assertRaises(DriverError, msg=cls.__name__):
                d.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))
            self.assertEqual((d.tx_queue.qsize(), hooked), (0, []), cls.__name__)
            d.proc = None                       # close() and __del__ see no process to stop


class TwentyFifthReview(unittest.TestCase):
    def test_allocators_drop_a_binding_whose_holder_never_identifies(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void changed(uint8_t node_id, const uint8_t u[16], void* user) {
    (void)user; printf("cb %u %u\n", node_id, u[0]);
}
static void drain(uint64_t now) { while (dc_tx_peek(&n, 0, now) != NULL) dc_tx_pop(&n, 0); }
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
static void no_answer(uint8_t src, uint64_t now) {
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.transfer = DC_TRANSFER_RESPONSE; t.source = src; t.destination = 127; t.timed_out = true;
    t.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID; t.timestamp_us = now;
    dc_services_on_get_node_info_response(&n, &t, &s);
}
static int request(uint8_t tag, uint64_t now) {
    struct uavcan_protocol_dynamic_node_id_Allocation m; memset(&m, 0, sizeof m);
    m.first_part_of_unique_id = true;
    m.unique_id.len = 16;
    uid(m.unique_id.data, tag);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, false);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = 0; t.canfd = true;
    t.data_type_id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID; t.timestamp_us = now;
    dc_services_on_allocation(&n, &t, &s);
    int frames = 0;
    while (dc_tx_peek(&n, 0, now) != NULL) { frames++; dc_tx_pop(&n, 0); }
    return frames > 0;
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    s.on_allocated = changed;
    uint8_t one[16]; uid(one, 1);
    if (!dc_allocator_seed(&s, 42, one)) return 3;      /* from storage: unique ID 1 holds 42 */
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 4;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    drain(now);
    status(42, 100, now);                    /* a node on 42 that never answers GetNodeInfo */
    for (int k = 0; k < 3; k++) {
        dc_services_tick(&s, now += S / 10);
        drain(now);
        no_answer(42, now += S);
    }
    printf("bound %u occupied %d\n", dc_allocator_find_uid(&s, one), dc_allocator_is_occupied(&s, 42));
    const int granted = request(1, now);
    printf("granted %d %u\n", granted, dc_allocator_find_uid(&s, one));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['cb 42 0', 'bound 0 occupied 1', 'cb 125 1', 'granted 1 125'])

        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))
        online = {42: ns(node_id=42, info=None)}          # identity unknown, retries exhausted

        def get(node_id):
            return online[node_id]

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=get)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            a = bytes(range(1, 17))
            srv._allocation_table.set(a, 42)
            sent = []
            srv._query = a
            srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
            self.assertTrue(srv._allocation_table.is_known_node_id(42))          # still occupied
            self.assertIsNone(srv._allocation_table.get_unique_id(42))           # by nobody known
        finally:
            srv.close()

    def test_firmware_update_needs_a_successful_read(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        import types
        Read = dronecan.uavcan.protocol.file.Read
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        for error, want in ((Read.Response().error.NOT_FOUND, False), (Read.Response().error.OK, True)):
            clock = VirtualClock()
            node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
            done = []
            up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image, on_done=lambda ok, why: done.append(ok))
            up.state = 'updating'
            req = transport.Transfer()
            req.payload = Read.Request(path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=0)
            req.source_node_id, req.dest_node_id, req.transfer_id = 42, 10, 5
            req.service_not_message, req.request_not_response, req.direction = True, True, 'rx'
            up._on_transfer(req)
            answer = Read.Response()
            answer.error.value = error
            resp = transport.Transfer(payload=answer, source_node_id=10, dest_node_id=42, transfer_id=5,
                                      service_not_message=True, request_not_response=False)   # as Node.respond()
            resp.direction = 'tx'
            up._on_transfer(resp)
            status = dronecan.uavcan.protocol.NodeStatus(mode=dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL)
            up._on_status(types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=42), message=status))
            self.assertEqual(done, [want], error)

    def test_size_selection_counts_the_service_types(self):
        from unittest import mock
        from sfwa_dronecan import sizing
        ns = dsdl.load([UAVCAN])
        cfg = config.Config('full', 'both', False, {}, services=('node',))
        measured = []

        def cost(self, codecs):
            measured.append(dict(codecs))
            return 100 if not codecs else 50           # the interpreter build is the smaller

        with mock.patch.object(sizing.Measurer, 'cost', cost), \
                mock.patch.object(sizing.Measurer, '_guess_size', staticmethod(lambda cc: 'size')):
            codecs, _ = sizing.select(ns, cfg, 'cc')
        self.assertEqual(sorted(codecs), ['uavcan.protocol.GetNodeInfo', 'uavcan.protocol.NodeStatus'])
        self.assertEqual(set(codecs.values()), {'interpreter'})

    def test_mavcan_stops_reconnecting_once_the_parent_is_gone(self):
        script = r"""
import os, queue, sys, threading, time, types
conns = []
class Mav:
    def can_frame_send(self, *a): pass
    canfd_frame_send = can_frame_send
    def command_long_send(self, *a): pass
    def can_filter_modify_send(self, *a): pass
class Conn:
    fd = None
    def __init__(self): self.mav = Mav()
    def recv_match(self, **kw):
        time.sleep(0.005)
        raise OSError('link down')
    def packet_loss(self): return 0.0
    def close(self): pass
    def setup_signing(self, *a, **kw): pass
def connection(url, **kw):
    if conns:
        raise OSError('no such device')          # the link stays unavailable
    conns.append(Conn())
    return conns[-1]
mavutil = types.ModuleType('pymavlink.mavutil')
mavutil.mavlogfile = type('mavlogfile', (), {})
mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=2, CAN_FILTER_REPLACE=0)
mavutil.mavlink_connection = connection
fake = types.ModuleType('pymavlink'); fake.mavutil = mavutil
sys.modules['pymavlink'], sys.modules['pymavlink.mavutil'] = fake, mavutil
import importlib
mavcan = importlib.import_module('dronecan.driver.mavcan')
mavcan.signal = types.SimpleNamespace(signal=lambda *a: None, SIGINT=None, SIG_IGN=None)
parent = {'alive': True}
mavcan.parent_process_alive = lambda pid: parent['alive']
tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 1, 115200, tx, rx, stop, os.getpid()), daemon=True)
w.start()
time.sleep(1.5)                                  # reconnecting now
parent['alive'] = False                          # the parent died without sending QUIT
w.join(5)
print(w.is_alive())
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(out.stdout.split(), ['False'], out.stderr[-2000:])

    def test_slcan_pads_can_fd_records_to_their_dlc(self):
        import importlib
        slcan = importlib.import_module('dronecan.driver.slcan')
        from dronecan.driver.common import CANFrame, DriverError
        written = []
        conn = type('Port', (), {'write': lambda self, b: written.append(b), 'flush': lambda self: None})()
        w = slcan.TxWorker(conn, None, None, lambda: True)
        w._send_frame(CANFrame(0x1234567, bytearray(range(1, 10)), True, canfd=True))
        self.assertEqual(written, [b'D012345679' + bytes(range(1, 10)).hex().upper().encode() + b'000000\r'])
        d = slcan.SLCAN.__new__(slcan.SLCAN)
        d._stopping = True                                                 # nothing to close at __del__
        with self.assertRaises(DriverError):
            d.send_frame(CANFrame(0x123, bytearray(9), True))            # classic: 8 bytes at most

    def test_named_bustype_without_python_can_is_refused(self):
        from unittest import mock
        import dronecan.driver as drv
        opened = []

        class Native:
            def __init__(self, name, **kw):
                opened.append(name)

        with mock.patch.object(drv, 'PythonCAN', None), mock.patch.object(drv, 'SocketCAN', Native):
            with self.assertRaises(drv.DriverError):
                drv.make_driver('can0', bustype='virtual')
            drv.make_driver('can0')                                        # no bustype: native
        self.assertEqual(opened, ['can0'])

    def test_native_build_uses_msvc(self):
        from unittest import mock
        from sfwa_dronecan.runtime import native
        out = os.path.join(tempfile.mkdtemp(), 'lib.dll')
        cmds = []

        def run(cmd, **kw):
            cmds.append(cmd)
            fe = [a for a in cmd if a.startswith('/Fe')]
            if fe:
                with open(fe[0][3:], 'wb') as f:
                    f.write(b'MZ')
            return subprocess.CompletedProcess(cmd, 0, b'')

        with mock.patch.dict(os.environ, {'CC': 'cl'}), mock.patch.object(native.subprocess, 'run', run):
            native.build(out)                                              # cl from $CC or a developer prompt
        self.assertEqual(cmds[0][:5], ['cl', '/nologo', '/std:c11', '/O2', '/LD'], cmds)
        with open(out, 'rb') as f:
            self.assertEqual(f.read(), b'MZ')

        class Compiler:                                                    # Visual Studio as setuptools finds it
            calls = []

            def compile(self, sources, output_dir=None, include_dirs=None, extra_preargs=None):
                self.calls.append(('compile', extra_preargs))
                return [os.path.join(output_dir, 'binding.obj')]

            def link_shared_object(self, objects, output, build_temp=None):
                self.calls.append(('link', os.path.basename(output)))
                with open(output, 'wb') as f:
                    f.write(b'MZ2')

        env = {k: v for k, v in os.environ.items() if k != 'CC'}
        with mock.patch.dict(os.environ, env, clear=True), mock.patch.object(native.sys, 'platform', 'win32'), \
                mock.patch.object(native.shutil, 'which', lambda name: None), \
                mock.patch.object(native, '_setuptools_msvc', lambda: Compiler()):
            native.build(out)
        self.assertEqual(Compiler.calls, [('compile', ['/std:c11']), ('link', native.LIB_NAME + '.dll')])
        with open(out, 'rb') as f:
            self.assertEqual(f.read(), b'MZ2')


class TwentySixthReview(unittest.TestCase):
    def test_allocator_without_request_slots_drops_unverified_bindings(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15];
static dc_services_t s;
static dc_node_t n;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static void changed(uint8_t node_id, const uint8_t u[16], void* user) {
    (void)user; printf("cb %u %u\n", node_id, u[0]);
}
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus m; memset(&m, 0, sizeof m);
    m.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&m, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    s.on_allocated = changed;
    uint8_t one[16]; uid(one, 1);
    if (!dc_allocator_seed(&s, 42, one)) return 3;      /* from storage: unique ID 1 holds 42 */
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 0;   /* cannot ask */
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_services_init(&s, &n, 1 * S);
    status(42, 100, 2 * S);                  /* some node on 42: perhaps not unique ID 1 */
    dc_services_tick(&s, 2 * S + 1000);
    printf("bound %u occupied %d\n", dc_allocator_find_uid(&s, one), dc_allocator_is_occupied(&s, 42));
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['cb 42 0', 'bound 0 occupied 1'])

    def test_size_selection_measures_what_dsdlc_generates(self):
        import shutil
        from unittest import mock
        from sfwa_dronecan import sizing
        ns = dsdl.load([UAVCAN])
        cfg = config.Config('full', 'classic', False,
                            {'uavcan.protocol.GetNodeInfo': config.parse_spec('request:decode')}, dsdlc=True)
        final = config.Plan(ns, cfg).modes['uavcan.protocol.GetNodeInfo']
        with mock.patch.object(sizing.Measurer, '_guess_size', staticmethod(lambda cc: 'size')):
            m = sizing.Measurer(ns, cfg, 'cc')
        try:
            measured = config.Plan(ns, m._config({})).modes['uavcan.protocol.GetNodeInfo']
        finally:
            shutil.rmtree(m.tmp, ignore_errors=True)
        self.assertEqual(final, {'request': {'encode', 'decode'}, 'response': {'encode', 'decode'}})
        self.assertEqual(measured, final)

    def test_classic_shim_refuses_frames_longer_than_its_buffer(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both', dsdlc=True, canard_shim=True)
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t pool[8192];
static bool accept(const CanardInstance* ins, uint64_t* sig, uint16_t dtid, CanardTransferType tt, uint8_t src) {
    (void)ins; (void)tt; (void)src;
    *sig = 0x0f0868d0c1a7c6f1ULL;
    return dtid == 341;
}
static void rx(CanardInstance* ins, CanardRxTransfer* t) { (void)ins; (void)t; }
int main(void) {
    CanardInstance ins;
    canardInit(&ins, pool, sizeof pool, rx, accept, NULL);
    canardSetLocalNodeID(&ins, 10);
    CanardCANFrame f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (341UL << 8) | 20U | CANARD_CAN_FRAME_EFF;
    f.data_len = 12;                                    /* a CAN FD length; the buffer holds 8 */
    printf("%d %d\n", (int)sizeof f.data, canardHandleRxFrame(&ins, &f, 1000U) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET);
    return 0;
}
""")
        self.assertEqual(out.split(), ['8', '1'])


class TwentySeventhReview(unittest.TestCase):
    def test_python_can_does_not_flush_what_it_sent(self):
        from unittest import mock
        from dronecan.driver import python_can
        from dronecan.driver.common import CANFrame
        if python_can.PythonCAN is None:
            self.skipTest('python-can is not installed')
        queued, sent = [], []

        class Bus:                                      # a backend that buffers transmissions
            def __init__(self, **kw): pass
            def send(self, msg): queued.append(msg.arbitration_id)
            def flush_tx_buffer(self): del queued[:]   # python-can: discard what is still queued
            def shutdown(self): sent.extend(queued)
            def recv(self, timeout=None): return None

        with mock.patch.object(python_can.can.interface, 'Bus', Bus):
            d = python_can.PythonCAN('can0', bustype='virtual')
        for i in range(3):
            d.send_frame(CANFrame(0x100 + i, bytearray(b'\xc0'), True))
        d.close()
        self.assertEqual(sent, [0x100, 0x101, 0x102])

    def test_periodic_skips_missed_deadlines(self):
        from dronecan.node import Scheduler
        now = [0.0]
        s = Scheduler(clock=lambda: now[0])
        calls = []
        s.periodic(1.0, lambda: calls.append(now[0]))
        counts = []
        for t in (1.0, 1000.5, 1001.0, 1001.5):        # suspended for 999 s after the first call
            now[0] = t
            s._poll_scheduler_and_get_next_deadline()
            counts.append(len(calls))
        self.assertEqual(counts, [1, 2, 3, 3])          # one call for the gap, then on the old phase

class TwentyEighthReview(unittest.TestCase):
    def test_firmware_update_goes_by_the_latest_read(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        import types
        Read = dronecan.uavcan.protocol.file.Read
        OK, NOT_FOUND = Read.Response().error.OK, Read.Response().error.NOT_FOUND
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        status = dronecan.uavcan.protocol.NodeStatus
        cases = (((OK, NOT_FOUND), False, False),       # aborted after a good chunk
                 ((OK, NOT_FOUND), True, False),        # even after the node reported update mode
                 ((NOT_FOUND, OK), False, True))        # the node retried and read on
        for answers, update_mode, want in cases:
            clock = VirtualClock()
            node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
            done = []
            up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image, on_done=lambda ok, why: done.append(ok))
            up.state = 'updating'
            for tid, error in enumerate(answers):
                req = transport.Transfer()
                req.payload = Read.Request(path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=0)
                req.source_node_id, req.dest_node_id, req.transfer_id = 42, 10, tid
                req.service_not_message, req.request_not_response, req.direction = True, True, 'rx'
                up._on_transfer(req)
                answer = Read.Response()
                answer.error.value = error
                resp = transport.Transfer(payload=answer, source_node_id=10, dest_node_id=42, transfer_id=tid,
                                          service_not_message=True, request_not_response=False)
                resp.direction = 'tx'
                up._on_transfer(resp)
            source = types.SimpleNamespace(source_node_id=42)
            if update_mode:
                up._on_status(types.SimpleNamespace(transfer=source,
                                                    message=status(mode=status().MODE_SOFTWARE_UPDATE)))
            up._on_status(types.SimpleNamespace(transfer=source, message=status(mode=status().MODE_OPERATIONAL)))
            self.assertEqual(done, [want], (answers, update_mode))

    def test_a_classic_frame_over_8_bytes_is_refused(self):
        from sfwa_dronecan.runtime import transport as ct
        t = ct.Transport(lambda tr, dtid, src: 0x1234, node_id=10)
        try:
            frame_id = (16 << 24) | (341 << 8) | 20                         # NodeStatus from 20
            result, got = t.rx(frame_id, bytes(11) + b'\xc0', 1000, fd=False)
            self.assertEqual((ct.RX_RESULTS.get(result, result), got), ('bad frame', []))
            result, got = t.rx(frame_id, bytes(11) + b'\xc1', 2000, fd=True)
            self.assertEqual(len(got), 1, ct.RX_RESULTS.get(result, result))
        finally:
            t.close()

    def test_fd_shim_refuses_a_long_frame_marked_classic(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, frame='both', dsdlc=True, canard_shim=True)
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static _Alignas(8) uint8_t pool[8192];
static int delivered;
static bool accept(const CanardInstance* ins, uint64_t* sig, uint16_t dtid, CanardTransferType tt, uint8_t src) {
    (void)ins; (void)tt; (void)src;
    *sig = 0x0f0868d0c1a7c6f1ULL;
    return dtid == 341;
}
static void rx(CanardInstance* ins, CanardRxTransfer* t) { (void)ins; (void)t; delivered++; }
int main(void) {
    CanardInstance ins;
    canardInit(&ins, pool, sizeof pool, rx, accept, NULL);
    canardSetLocalNodeID(&ins, 10);
    CanardCANFrame f; memset(&f, 0, sizeof f);
    f.id = (16UL << 24) | (341UL << 8) | 20U | CANARD_CAN_FRAME_EFF;
    f.data_len = 12;
    f.data[11] = 0xC0;
    f.canfd = false;                                    /* no classic frame is this long */
    int r = canardHandleRxFrame(&ins, &f, 1000U) == -CANARD_ERROR_RX_INCOMPATIBLE_PACKET;
    printf("%d %d\n", r, delivered);
    f.data[11] = 0xC1;
    f.canfd = true;
    r = canardHandleRxFrame(&ins, &f, 2000U);
    printf("%d %d\n", r, delivered);
    return 0;
}
""", extra=['-DCANARD_ENABLE_CANFD=1'])
        self.assertEqual(out.splitlines(), ['1 0', '0 1'])

    def test_a_zero_service_timeout_expires_at_once(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        client = Node(VirtualBus(clock).attach(), node_id=20, clock=clock)
        calls = []
        client.request(dronecan.uavcan.protocol.param.GetSet.Request(index=0), 10, calls.append, timeout=0)
        clock.advance(0.01)
        client.spin(0)
        self.assertEqual(calls, [None])

    def test_dsdl_walk_stops_at_a_link_back_to_an_ancestor(self):
        from dronecan.dsdl import parser
        tmp = tempfile.mkdtemp()
        root = os.path.join(tmp, 'ns')
        os.makedirs(os.path.join(root, 'sub'))
        os.makedirs(os.path.join(tmp, 'elsewhere'))
        for path, body in (('ns/T.uavcan', 'uint8 a\n'), ('ns/sub/S.uavcan', 'uint8 b\n'),
                           ('elsewhere/U.uavcan', 'uint8 c\n')):
            with open(os.path.join(tmp, path), 'w') as f:
                f.write(body)
        os.symlink(root, os.path.join(root, 'sub', 'up'))                 # a cycle
        os.symlink(os.path.join(tmp, 'elsewhere'), os.path.join(root, 'ext'))   # a link out: followed
        names = sorted(t.full_name for t in parser.parse_namespaces([root]))
        self.assertEqual(names, ['ns.T', 'ns.ext.U', 'ns.sub.S'])


class TwentyNinthReview(unittest.TestCase):
    def test_slcan_close_does_not_wait_on_a_full_transmit_queue(self):
        import importlib
        import queue
        import threading
        slcan = importlib.import_module('dronecan.driver.slcan')
        events = []

        class Proc:                                     # an I/O process stuck writing to a lost adapter
            alive, exitcode, pid = True, None, 0
            def is_alive(self): return self.alive
            def join(self, timeout=None): events.append('join')
            def terminate(self):
                events.append('terminate')
                self.alive, self.exitcode = False, -15

        d = slcan.SLCAN.__new__(slcan.SLCAN)
        d._stopping = False
        d._proc = Proc()
        d._tx_queue = queue.Queue(maxsize=1)
        d._tx_queue.put('frame')                        # full
        d._logging_thread = threading.Thread(target=lambda: None)
        d._logging_thread.start()
        with self.assertLogs('dronecan.driver.slcan', 'WARNING'):
            t = threading.Thread(target=d.close, daemon=True)
            t.start()
            t.join(5)
            self.assertFalse(t.is_alive(), 'close() blocked on the full queue')
        self.assertEqual(events, ['terminate'])

    def test_a_zero_phase_error_threshold_is_refused(self):
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        with self.assertRaises(ValueError):
            TimestampEstimator(max_phase_error_to_resync=0)
        self.assertEqual(TimestampEstimator().max_phase_error_to_resync,
                         TimestampEstimator.DEFAULT_MAX_PHASE_ERROR_TO_RESYNC)


class ThirtiethReview(unittest.TestCase):
    def test_network_drivers_check_frame_lengths(self):
        import queue
        import types
        import importlib
        from unittest import mock
        from dronecan.driver.common import AbstractDriver, CANFrame, DriverError
        mcast = importlib.import_module('dronecan.driver.mcast')
        mavutil = types.ModuleType('pymavlink.mavutil')
        fake = types.ModuleType('pymavlink')
        fake.mavutil = mavutil
        with mock.patch.dict(sys.modules, {'pymavlink': fake, 'pymavlink.mavutil': mavutil}):
            sys.modules.pop('dronecan.driver.mavcan', None)
            mavcan = importlib.import_module('dronecan.driver.mavcan')
        sys.modules.pop('dronecan.driver.mavcan', None)
        alive = types.SimpleNamespace(is_alive=lambda: True, exitcode=None)
        for cls in (mcast.mcast, mavcan.MAVCAN):
            name = cls.__name__
            d = cls.__new__(cls)
            AbstractDriver.__init__(d)
            d.proc, d.tx_queue = alive, queue.Queue()
            d._readonly = types.SimpleNamespace(value=0)        # MAVCAN: a live link, not a log
            hooked = []
            d.add_io_hook(lambda direction, frame: hooked.append(bytes(frame.data)))
            with self.assertRaises(DriverError, msg=name):
                d.send_frame(CANFrame(0x1001, bytearray(9), True))                  # classic: 8 at most
            self.assertEqual((d.tx_queue.qsize(), hooked), (0, []), name)
            d.send_frame(CANFrame(0x1001, bytearray(b'\x01' * 9), True, canfd=True))  # no DLC gives 9
            queued = d.tx_queue.get_nowait()
            self.assertEqual((bytes(queued.data), queued.canfd), (b'\x01' * 9 + bytes(3), True), name)
            d.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))
            self.assertEqual(bytes(d.tx_queue.get_nowait().data), b'\xc0', name)
            self.assertEqual(hooked, [b'\x01' * 9, b'\xc0'], name)
            d.proc = None                       # close() and __del__ see no process to stop

    def test_closing_the_transport_from_its_accept_callback_waits_for_rx(self):
        # In a child process: before the fix the node was freed under the C call.
        script = r"""
from sfwa_dronecan.runtime import transport as ct
t = None
seen = []
def accept(tr, dtid, src):
    t.close()
    seen.append(t._node is not None)            # still there: freed once rx() returns
    return 0x1234
t = ct.Transport(accept, node_id=10)
cid = (16 << 24) | (341 << 8) | 20
r, got = t.rx(cid, b'\xc0', 1000)
print(seen, len(got), t._node is None)
try:
    t.rx(cid, b'\xc1', 2000)
except ct.TransportError:
    print('closed')
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True)
        self.assertEqual(out.stdout.split('\n')[:2], ['[True] 1 True', 'closed'], out.stderr[-2000:])

    def test_slcan_discards_input_with_no_record_end(self):
        import queue
        import types
        from dronecan.driver import slcan
        rx = queue.Queue()
        reads = [b'x' * 5000, b'T1E01550A1C0\r']          # a noisy adapter, then a frame
        worker = slcan.RxWorker(types.SimpleNamespace(timeout=None), rx, None, None, lambda: not reads)
        worker._read_port = lambda: (reads.pop(0), 1.0, 2.0)
        with self.assertLogs('dronecan.driver.slcan', 'WARNING'):
            worker.run()
        frames = []
        while not rx.empty():
            frames.append(rx.get_nowait())
        self.assertEqual([bytes(f.data) for f in frames], [b'\xc0'])


class ThirtyFirstReview(unittest.TestCase):
    def test_log_writer_keeps_to_what_its_reader_takes(self):
        import importlib
        from dronecan.driver.common import CANFrame, DriverError
        filedrv = importlib.import_module('dronecan.driver.file')
        path = os.path.join(tempfile.mkdtemp(), 'log.bin')
        w = filedrv.file(path)
        sent = []
        w.add_io_hook(lambda direction, frame: sent.append(len(frame.data)))
        with self.assertRaises(DriverError):
            w.send_frame(CANFrame(0x1001, bytearray(9), True))                       # classic: 8 at most
        w.send_frame(CANFrame(0x1001, bytearray(b'\x01' * 9), True, canfd=True))    # logged as 12
        w.send_frame(CANFrame(0x1002, bytearray(b'\xc0'), True))
        w.close()
        self.assertEqual(sent, [9, 1])
        r = filedrv.file(path, readonly=True, speedup=-1)
        got = []
        for _ in range(10):
            f = r.receive(0)
            if f is not None:
                got.append((f.id, bytes(f.data), f.canfd))
        r.close()
        self.assertEqual(got, [(0x1001, b'\x01' * 9 + bytes(3), True), (0x1002, b'\xc0', False)])

    def test_bus_drivers_refuse_classic_frames_over_8_bytes(self):
        import queue
        import importlib
        from dronecan.driver.common import AbstractDriver, CANFrame, DriverError
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        socketcan = importlib.import_module('dronecan.driver.socketcan')
        python_can = importlib.import_module('dronecan.driver.python_can')
        drivers = [socketcan.SocketCAN]
        if python_can.PythonCAN is not None:
            drivers.append(python_can.PythonCAN)
        for cls in drivers:
            d = cls.__new__(cls)
            AbstractDriver.__init__(d)
            d._write_queue, d._write_feedback_queue = queue.Queue(), queue.Queue()
            d._writer_thread_should_stop = False
            with self.assertRaises(DriverError, msg=cls.__name__):
                d.send_frame(CANFrame(0x1001, bytearray(9), True))
            self.assertEqual(d._write_queue.qsize(), 0, cls.__name__)
            d.send_frame(CANFrame(0x1001, bytearray(8), True))
            self.assertEqual(len(d._write_queue.get_nowait().data), 8, cls.__name__)
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a, b = bus.attach(), bus.attach()
        with self.assertRaises(DriverError):
            a.send_frame(CANFrame(0x1001, bytearray(9), True))
        a.send_frame(CANFrame(0x1001, bytearray(9), True, canfd=True))
        f = b.receive(0)
        self.assertEqual((len(f.data), f.canfd), (12, True))

    def test_firmware_update_ignores_reads_from_other_servers(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        progress = []
        up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image,
                                                          on_progress=lambda o, n: progress.append(o))
        up.state = 'updating'
        for server in (11, 10):                   # another server's read, then ours
            t = transport.Transfer()
            t.payload = dronecan.uavcan.protocol.file.Read.Request(
                path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=100 * server)
            t.source_node_id, t.dest_node_id, t.transfer_id = 42, server, server
            t.service_not_message, t.request_not_response, t.direction = True, True, 'rx'
            up._on_transfer(t)
        self.assertEqual((progress, sorted(up._image_reads)), ([1000], [10]))

    def test_python_can_close_returns_with_a_blocked_backend(self):
        import threading
        from unittest import mock
        from dronecan.driver import python_can
        from dronecan.driver.common import CANFrame
        if python_can.PythonCAN is None:
            self.skipTest('python-can is not installed')
        entered, released, shut = threading.Event(), threading.Event(), []

        class Bus:                                      # an adapter that never makes room
            def __init__(self, **kw): pass
            def send(self, msg):
                entered.set()
                released.wait(30)
            def shutdown(self):
                shut.append(True)
                released.set()
            def recv(self, timeout=None): return None

        with mock.patch.object(python_can.can.interface, 'Bus', Bus):
            d = python_can.PythonCAN('can0', bustype='virtual')
        try:
            d.send_frame(CANFrame(0x100, bytearray(b'\xc0'), True))
            self.assertTrue(entered.wait(5))
            with self.assertLogs('dronecan.driver', 'WARNING'):
                t = threading.Thread(target=d.close, daemon=True)
                t.start()
                t.join(5)
                self.assertFalse(t.is_alive(), 'close() waited on the blocked send')
            self.assertEqual(shut, [True])
        finally:
            released.set()


class ThirtySecondReview(unittest.TestCase):
    def test_drivers_refuse_identifiers_outside_their_format(self):
        from dronecan.driver.common import CANFrame, DriverError, frame_for_wire
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        for can_id, extended in ((0x800, False), (0x20000000, True), (-1, True), (-1, False)):
            with self.assertRaises(DriverError, msg=(can_id, extended)):
                frame_for_wire(CANFrame(can_id, bytearray(b'\xc0'), extended), 'test')
        for can_id, extended in ((0x7FF, False), (0x1FFFFFFF, True), (0, False)):
            frame_for_wire(CANFrame(can_id, bytearray(b'\xc0'), extended), 'test')
        bus = VirtualBus(VirtualClock())
        a, b = bus.attach(), bus.attach()
        with self.assertRaises(DriverError):
            a.send_frame(CANFrame(0x800, bytearray(b'\xc0'), False))   # 12 bits: no standard ID
        self.assertIsNone(b.receive(0))

    def test_a_zero_source_clock_overflow_period_is_refused(self):
        from dronecan.driver.timestamp_estimator import SourceTimeResolver, TimestampEstimator
        with self.assertRaises(ValueError):
            SourceTimeResolver(source_clock_overflow_period=0)
        with self.assertRaises(ValueError):
            TimestampEstimator(source_clock_overflow_period=0)
        self.assertIsNone(SourceTimeResolver().source_clock_overflow_period)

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


class ThirtyThirdReview(unittest.TestCase):
    def test_slcan_zero_cli_timeout_expires_at_once(self):
        from dronecan.driver import slcan
        self.assertTrue(slcan.IPCCommandLineExecutionRequest('stat', timeout=0).expired)
        self.assertFalse(slcan.IPCCommandLineExecutionRequest('stat').expired)       # the 1 s default

    def test_closed_queued_drivers_refuse_sends(self):
        import importlib
        import queue
        from unittest import mock
        from dronecan.driver.common import AbstractDriver, CANFrame, DriverError
        python_can = importlib.import_module('dronecan.driver.python_can')
        socketcan = importlib.import_module('dronecan.driver.socketcan')
        d = socketcan.SocketCAN.__new__(socketcan.SocketCAN)
        AbstractDriver.__init__(d)
        d._write_queue, d._write_feedback_queue = queue.Queue(), queue.Queue()
        d._writer_thread_should_stop = True                 # as close() leaves it
        with self.assertRaises(DriverError):
            d.send_frame(CANFrame(0x100, bytearray(b'\xc0'), True))
        self.assertEqual(d._write_queue.qsize(), 0)
        if python_can.PythonCAN is None:
            return

        class Bus:
            def __init__(self, **kw): pass
            def send(self, msg): pass
            def shutdown(self): pass
            def recv(self, timeout=None): return None

        with mock.patch.object(python_can.can.interface, 'Bus', Bus):
            p = python_can.PythonCAN('can0', bustype='virtual')
        p.close()
        with self.assertRaises(DriverError):
            p.send_frame(CANFrame(0x100, bytearray(b'\xc0'), True))
        self.assertEqual(p._write_queue.qsize(), 0)

    def test_make_node_closes_the_driver_when_the_node_fails(self):
        from unittest import mock
        import dronecan.node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        drv = VirtualBus(VirtualClock()).attach()
        with mock.patch.object(dronecan.node.driver, 'make_driver', lambda name, **kw: drv):
            with self.assertRaises(Exception):
                dronecan.node.make_node('vbus:test', node_id=128)             # out of range
        self.assertTrue(drv._closed)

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


class ThirtyFourthReview(unittest.TestCase):
    def test_slcan_stops_its_worker_when_initialisation_fails(self):
        import threading
        from unittest import mock
        from dronecan.driver import slcan
        from dronecan.driver.common import DriverError
        events = []

        class Proc:                                     # a worker stuck in _init_adapter
            def __init__(self, *a, **kw):
                self.alive, self.exitcode, self.daemon = True, None, False
            def start(self): events.append('start')
            def is_alive(self): return self.alive
            def join(self, timeout=None): pass
            def terminate(self):
                events.append('terminate')
                self.alive, self.exitcode = False, -15

        with mock.patch.object(slcan.multiprocessing, 'Process', Proc), \
                mock.patch.object(slcan, 'IO_PROCESS_INIT_TIMEOUT', 0.2):
            before = set(threading.enumerate())
            with self.assertRaises(DriverError):
                slcan.SLCAN('/dev/ttyACM9')
        self.assertEqual(events, ['start', 'terminate'])
        left = [t for t in threading.enumerate() if t not in before and t.name == 'slcan_log_proxy']
        self.assertEqual(left, [])

    def test_firmware_updater_unregisters_when_its_request_fails(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), clock=clock)                 # anonymous: no requests
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(100))

        def registrations():
            return (len(node._transfer_hook_dispatcher._hooks), len(node._handler_dispatcher._handlers),
                    len(node._scheduler.queue))

        before = registrations()
        with self.assertRaises(Exception):
            dronecan.app.firmware_update.FirmwareUpdater(node, 42, image)
        self.assertEqual(registrations(), before)

    def test_mcast_keeps_retrying_a_failed_reconnect(self):
        import errno
        import queue
        import socket as real
        import threading
        import types
        import importlib
        from unittest import mock
        from dronecan.driver.common import CANFrame
        mcast = importlib.import_module('dronecan.driver.mcast')
        state = {'fail_sends': 1, 'fail_joins': 0, 'connects': 0}
        sent = []
        tx, rx, exit_queue = queue.Queue(), queue.Queue(), queue.Queue()

        class Sock:
            def __init__(self, *a):
                state['connects'] += 1
            def setsockopt(self, level, opt, value):
                if opt == real.IP_ADD_MEMBERSHIP and state['fail_joins']:
                    state['fail_joins'] -= 1
                    raise OSError(errno.ENODEV, 'No such device')          # the interface is down
            def bind(self, addr): pass
            def setblocking(self, flag): pass
            def connect(self, addr): pass
            def getsockname(self): return ('10.0.0.1', 5555)
            def fileno(self): return -1
            def send(self, pkt):
                if state['fail_sends']:
                    state['fail_sends'] -= 1
                    state['fail_joins'] = 2                                 # and stays down a while
                    raise OSError(errno.ENETDOWN, 'Network is down')
                sent.append(pkt)
                exit_queue.put('QUIT')
            def recvfrom(self, n): raise OSError(errno.EAGAIN, 'again')
            def close(self): pass

        fake = types.SimpleNamespace(**{k: getattr(real, k) for k in dir(real) if k.isupper()})
        fake.socket, fake.error, fake.inet_aton = Sock, OSError, real.inet_aton
        tx.put(CANFrame(0x1001, bytearray(b'\xc0'), True))
        failures = []

        def run():
            try:
                mcast.io_process('mcast:0', tx, rx, exit_queue, os.getpid())
            except Exception as ex:
                failures.append(ex)

        with mock.patch.object(mcast, 'socket', fake), mock.patch.object(mcast.signal, 'signal'), \
                mock.patch.object(mcast, 'select', types.SimpleNamespace(select=lambda *a: ([], [], []))), \
                self.assertLogs('dronecan.driver.mcast', 'WARNING'):
            t = threading.Thread(target=run, daemon=True)
            t.start()
            t.join(10)
        self.assertFalse(t.is_alive())
        self.assertEqual((failures, len(sent)), ([], 1))                    # the frame went out after all

    def test_serial_tunnel_takes_only_its_own_protocol(self):
        import types
        import dronecan
        from dronecan.node import Node
        from dronecan.utility import DroneCANSerial
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=100, clock=clock)
        port = DroneCANSerial(None, 10, -1, node=node)
        try:
            for protocol, data in ((0, b'mavlink'), (2, b'serial')):
                m = dronecan.uavcan.tunnel.Targetted()
                m.protocol.protocol = protocol
                m.target_node, m.serial_id, m.buffer = 100, 0, bytearray(data)
                port.handle_Targetted(types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=10),
                                                            message=m))
            self.assertEqual(bytes(port.buf), b'serial')
        finally:
            port.close()


def _fake_pymavlink():
    import importlib
    import types
    from unittest import mock
    mavutil = types.ModuleType('pymavlink.mavutil')
    fake = types.ModuleType('pymavlink')
    fake.mavutil = mavutil
    with mock.patch.dict(sys.modules, {'pymavlink': fake, 'pymavlink.mavutil': mavutil}):
        sys.modules.pop('dronecan.driver.mavcan', None)
        mavcan = importlib.import_module('dronecan.driver.mavcan')
    sys.modules.pop('dronecan.driver.mavcan', None)
    return mavcan, mavutil


class ThirtyFifthReview(unittest.TestCase):
    def test_scheduler_with_no_events_has_no_deadline(self):
        from dronecan.node import Scheduler
        now = [0.0]
        s = Scheduler(clock=lambda: now[0])
        self.assertIsNone(s._poll_scheduler_and_get_next_deadline())         # nothing registered
        calls = []
        s.defer(0.5, lambda: calls.append(now[0]))
        self.assertEqual(s._poll_scheduler_and_get_next_deadline(), 0.5)
        now[0] = 1.0
        self.assertIsNone(s._poll_scheduler_and_get_next_deadline())         # the last event ran
        self.assertEqual(calls, [1.0])

    def test_mavcan_refuses_sends_to_a_read_only_log(self):
        import queue
        import types
        from unittest import mock
        from dronecan.driver.common import AbstractDriver, CANFrame, DriverError
        mavcan, mavutil = _fake_pymavlink()

        class Log:                                      # what mavlink_connection opens for a .tlog
            fd = None
            def close(self): pass

        mavutil.mavlogfile = Log
        mavutil.mavlink_connection = lambda url, **kw: Log()
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        flag = types.SimpleNamespace(value=0)
        exit_queue = queue.Queue()
        exit_queue.put('QUIT')
        with mock.patch.object(mavcan.signal, 'signal'):
            mavcan.io_process('flight.tlog', 0, 0, 115200, queue.Queue(), queue.Queue(), exit_queue,
                              os.getpid(), flag)
        self.assertEqual(flag.value, 1)
        d = mavcan.MAVCAN.__new__(mavcan.MAVCAN)
        AbstractDriver.__init__(d)
        d.proc, d.tx_queue, d.url = types.SimpleNamespace(is_alive=lambda: True), queue.Queue(), 'flight.tlog'
        d._readonly = flag
        hooked = []
        d.add_io_hook(lambda direction, frame: hooked.append(frame))
        with self.assertRaises(DriverError):
            d.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))
        self.assertEqual((d.tx_queue.qsize(), hooked), (0, []))
        d.proc = None

    def test_mavcan_settings_change_only_once_queued(self):
        import queue
        import types
        from dronecan.driver.common import AbstractDriver, TxQueueFullError
        mavcan, _ = _fake_pymavlink()
        d = mavcan.MAVCAN.__new__(mavcan.MAVCAN)
        AbstractDriver.__init__(d)
        d.proc, d.bus, d.filter_list = None, 0, None
        d.tx_queue = queue.Queue(maxsize=1)
        d.tx_queue.put('frame')                         # full
        with self.assertRaises(TxQueueFullError):
            d.set_bus(3)
        with self.assertRaises(TxQueueFullError):
            d.set_filter_list([341])
        self.assertEqual((d.get_bus(), d.filter_list), (1, None))
        d.tx_queue.get_nowait()
        d.set_bus(3)
        self.assertEqual((d.get_bus(), d.tx_queue.get_nowait().data), (3, 2))

    def test_node_monitor_counts_only_queued_info_requests(self):
        import types
        import dronecan
        from dronecan.app.node_monitor import NodeMonitor
        from dronecan.driver.common import TxQueueFullError
        ns = types.SimpleNamespace

        def refuse(*a, **kw):
            raise TxQueueFullError()

        node = ns(add_handler=lambda *a, **kw: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None), _clock=lambda: 0.0,
                  is_anonymous=False, request=refuse)
        mon = NodeMonitor(node)
        for t in range(1, 2 * NodeMonitor.MAX_RETRIES + 2):          # every request refused
            status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=t)
            with self.assertRaises(TxQueueFullError):
                mon._on_node_status(ns(transfer=ns(ts_monotonic=float(t), source_node_id=42),
                                       message=status, node=node))
        self.assertFalse(mon.get(42).discovered)

    def test_serial_tunnel_keepalive_ignores_wall_clock_steps(self):
        import types
        from unittest import mock
        from dronecan import utility
        ns = types.SimpleNamespace
        clock = {'mono': 100.0, 'wall': 1e9}
        fake_time = ns(monotonic=lambda: clock['mono'], time=lambda: clock['wall'],
                       sleep=lambda s: clock.__setitem__('mono', clock['mono'] + s))
        sent = []
        node = ns(add_handler=lambda *a: ns(remove=lambda: None), node_id=100, spin=lambda t: 0,
                  broadcast=lambda m: sent.append(bytes(m.buffer)))
        with mock.patch.object(utility, 'time', fake_time):
            port = utility.DroneCANSerial(None, 10, 0, node=node, timeout=0.1)
            port.write(b'x')
            clock['wall'] -= 3600                       # NTP steps the clock back an hour
            clock['mono'] += 1.0
            port.read(1)                                # idle for a second: keep the port alive
            port.close()
        self.assertEqual(sent, [b'x', b''])

    def test_outgoing_hooks_follow_an_accepted_send(self):
        import dronecan
        from dronecan.node import Node
        from dronecan.driver.common import TxQueueFullError
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        seen = []
        node.add_transfer_hook(lambda t: seen.append(t.direction))
        send = node._can_driver.send

        def full(*a, **kw):
            raise TxQueueFullError()

        node._can_driver.send = full
        with self.assertRaises(TxQueueFullError):
            node.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1.0))
        with self.assertRaises(TxQueueFullError):
            node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None)
        with self.assertRaises(TxQueueFullError):
            node.respond(dronecan.uavcan.protocol.GetNodeInfo.Response(), 20, 3, 16)
        self.assertEqual(seen, [])
        node._can_driver.send = send
        node.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1.0))
        self.assertEqual(seen, ['tx'])


class ThirtySixthReview(unittest.TestCase):
    def test_read_only_file_log_refuses_sends(self):
        import shutil
        import dronecan
        from dronecan.driver import make_driver
        from dronecan.driver.common import CANFrame, DriverError
        from dronecan.node import Node
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, True)
        path = os.path.join(tmp, 'bus.log')
        out = make_driver('fileout:' + path)
        out.send_frame(CANFrame(0x1001, bytearray(b'\x01\xc0'), True))
        out.close()
        log = make_driver('filein:' + path, speedup=-1)
        self.assertTrue(log.readonly)
        with self.assertRaises(DriverError):
            log.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))
        now = [0.0]
        node = Node(log, node_id=10, clock=lambda: now[0])
        seen = []
        node.add_transfer_hook(lambda t: seen.append(t.direction))
        for _ in range(12):                             # three NodeStatus intervals of playback
            now[0] += 0.25
            node.spin(0)
        with self.assertRaises(DriverError):
            node.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1.0))
        with self.assertRaises(DriverError):
            node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None)
        self.assertEqual((node._outstanding_requests, [d for d in seen if d == 'tx']), ({}, []))
        node.close()

    def _stuck_worker_close(self, driver):
        import queue
        import types
        calls = []

        class Proc:
            alive = True
            def is_alive(self): return self.alive
            def join(self, timeout=None): calls.append(('join', timeout))
            def terminate(self):
                calls.append(('terminate',))
                self.alive = False

        driver.proc = Proc()
        driver.exit_queue = queue.Queue()
        driver.tx_queue = types.SimpleNamespace(cancel_join_thread=lambda: calls.append(('cancel',)))
        driver.CLOSE_TIMEOUT = 0.01
        with self.assertLogs(level='WARNING'):
            driver.close()
        driver.proc = None
        self.assertNotIn(('join', None), calls)          # never waits without a bound
        self.assertIn(('terminate',), calls)
        self.assertIn(('cancel',), calls)

    def test_mcast_close_is_bounded(self):
        from dronecan.driver.common import AbstractDriver
        from dronecan.driver.mcast import mcast
        d = mcast.__new__(mcast)
        AbstractDriver.__init__(d)
        self._stuck_worker_close(d)

    def test_mavcan_close_is_bounded(self):
        from dronecan.driver.common import AbstractDriver
        mavcan, _ = _fake_pymavlink()
        d = mavcan.MAVCAN.__new__(mavcan.MAVCAN)
        AbstractDriver.__init__(d)
        self._stuck_worker_close(d)

    def test_refused_sends_keep_their_transfer_id(self):
        import dronecan
        from dronecan.node import Node
        from dronecan.driver.common import TxQueueFullError
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        sent = []
        refuse = [0]

        def send(can_id, data, extended=False, canfd=False):
            if refuse[0]:
                refuse[0] -= 1
                raise TxQueueFullError()
            sent.append(bytes(data))

        node._can_driver.send = send
        request = dronecan.uavcan.protocol.GetNodeInfo.Request
        message = dronecan.uavcan.protocol.debug.KeyValue
        for _ in range(40):                             # more than the 32 transfer IDs
            refuse[0] = 1
            with self.assertRaises(TxQueueFullError):
                node.request(request(), 20, lambda e: None)
            refuse[0] = 1
            with self.assertRaises(TxQueueFullError):
                node.broadcast(message(key='k', value=1.0))
        self.assertEqual(node._outstanding_requests, {})
        node.request(request(), 20, lambda e: None)
        node.broadcast(message(key='k', value=1.0))
        self.assertEqual([d[-1] & 0x1F for d in sent], [0, 0])   # the first IDs, not 40 % 32
        # A transfer cut short after its first frame has used its ID.
        sent[:] = []
        log = dronecan.uavcan.protocol.debug.LogMessage(source='s', text='x' * 60)
        calls = [0]

        def second_frame_refused(can_id, data, extended=False, canfd=False):
            calls[0] += 1
            if calls[0] == 2:
                raise TxQueueFullError()
            sent.append(bytes(data))

        node._can_driver.send = second_frame_refused
        with self.assertRaises(TxQueueFullError):
            node.broadcast(log)
        node._can_driver.send = send
        node.broadcast(log)
        self.assertEqual(sent[0][-1] & 0x1F, 0)
        self.assertEqual(set(d[-1] & 0x1F for d in sent[1:]), {1})

    def test_hook_that_spins_sees_the_response(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=10, clock=clock)
        server = Node(bus.attach(), node_id=20, clock=clock)
        busy = []

        def hook(t):
            if t.direction == 'tx' and t.service_not_message and t.request_not_response and not busy:
                busy.append(1)
                server.spin(0)                          # the server answers at once
                client.spin(0)                          # and the client takes the answer here
                busy.pop()

        client.add_transfer_hook(hook)
        got = []
        client.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, got.append, timeout=0.5)
        bus.run(1.0, nodes=[client, server])
        self.assertEqual(len(got), 1)
        self.assertIsNotNone(got[0])                    # the response, not a timeout
        self.assertEqual(got[0].transfer.source_node_id, 20)
        client.close()
        server.close()


class _ThreadProcess:
    """multiprocessing.Process run as a thread, so a driver's I/O process can use stubbed modules."""

    def __init__(self, target, name=None, args=()):
        import threading
        self.daemon, self.exitcode = True, None
        self._thread = threading.Thread(target=self._run, args=(target, args), daemon=True)

    def _run(self, target, args):
        try:
            target(*args)
            self.exitcode = 0
        except BaseException:
            self.exitcode = 1

    def start(self): self._thread.start()
    def is_alive(self): return self._thread.is_alive()
    def join(self, timeout=None): self._thread.join(timeout)
    def terminate(self): pass


class ThirtySeventhReview(unittest.TestCase):
    def _no_signal(self, module):
        import types
        from unittest import mock
        return mock.patch.object(module, 'signal', types.SimpleNamespace(
            signal=lambda *a: None, SIGINT=None, SIG_IGN=None))

    def test_mcast_constructor_reports_a_link_that_cannot_open(self):
        import importlib
        import multiprocessing
        from unittest import mock
        from dronecan.driver.common import CANFrame, DriverError
        mcast = importlib.import_module('dronecan.driver.mcast')
        with mock.patch.object(multiprocessing, 'Process', _ThreadProcess), self._no_signal(mcast):
            with self.assertRaises(DriverError):
                d = mcast.mcast('not-a-bus')                    # the worker cannot parse the bus
                try:
                    d.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))   # was taken, then lost
                finally:
                    d.close()

    def test_a_worker_that_never_reports_is_stopped(self):
        import queue
        import types
        from dronecan.driver.common import await_io_open, DriverError
        closed = []
        d = types.SimpleNamespace(proc=types.SimpleNamespace(is_alive=lambda: True, exitcode=None),
                                  url='x', close=lambda: closed.append(1))
        with self.assertRaises(DriverError):
            await_io_open(d, 'mcast', queue.Queue(), 0.1)
        self.assertEqual(closed, [1])
        ok = queue.Queue()
        ok.put((True, None))
        await_io_open(d, 'mcast', ok, 0.1)
        self.assertEqual(closed, [1])

    def _mavcan_on(self, opener, url='flight.tlog'):
        import multiprocessing
        import time
        import types
        from unittest import mock
        mavcan, mavutil = _fake_pymavlink()

        class Log:
            fd = None
            def recv_match(self, **kw):
                time.sleep(0.001)
            def packet_loss(self): return 0.0
            def close(self): pass

        mavutil.mavlogfile = Log
        mavutil.mavlink_connection = lambda url, **kw: opener(Log)
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        with mock.patch.object(multiprocessing, 'Process', _ThreadProcess), self._no_signal(mavcan):
            return mavcan.MAVCAN(url)

    def test_mavcan_log_refuses_the_first_send(self):
        import time
        from dronecan.driver.common import CANFrame, DriverError

        def slow_open(Log):
            time.sleep(0.2)                     # the worker is still opening the log
            return Log()

        d = self._mavcan_on(slow_open)
        try:
            self.assertTrue(d.readonly)
            with self.assertRaises(DriverError):
                d.send_frame(CANFrame(0x1001, bytearray(b'\xc0'), True))
            self.assertTrue(d.tx_queue.empty())
        finally:
            d.close()

        def missing(Log):
            raise IOError('no such file')

        with self.assertRaises(DriverError):
            self._mavcan_on(missing).close()

    def test_slcan_cli_command_enqueue_is_bounded(self):
        import queue
        import threading
        import types
        from dronecan.driver.common import TxQueueFullError
        from dronecan.driver.slcan import SLCAN
        d = SLCAN.__new__(SLCAN)
        d._proc = types.SimpleNamespace(is_alive=lambda: True)
        d._tx_queue = queue.Queue(maxsize=1)
        d._tx_queue.put('frame')                        # a stalled worker: the queue stays full
        d._cli_command_requests = []
        d._stopping = True                              # nothing for __del__ to stop
        raised = []

        def run():
            try:
                d.execute_cli_command('stat', lambda r: None)      # default timeout (1 s)
            except TxQueueFullError as ex:
                raised.append(ex)

        t = threading.Thread(target=run, daemon=True)
        t.start()
        t.join(5)
        self.assertFalse(t.is_alive())
        self.assertEqual((len(raised), d._cli_command_requests), (1, []))

    def test_mavcan_takes_only_its_vehicle_and_bus(self):
        import os
        import queue
        import threading
        import time
        import types
        mavcan, mavutil = _fake_pymavlink()
        EXT = 1 << 31

        class Msg:
            def __init__(self, system, bus, can_id):
                self.system, self.bus, self.id, self.data, self.len = system, bus, can_id | EXT, [0xC0], 1
            def get_type(self): return 'CAN_FRAME'
            def get_srcSystem(self): return self.system

        inbox = [Msg(1, 0, 0x1001), Msg(2, 0, 0x1002), Msg(1, 1, 0x1003), Msg(1, 0, 0x1004)]

        class Mav:
            def can_frame_send(self, *a): pass
            def command_long_send(self, *a): pass

        class Conn:
            fd = None
            mav = Mav()
            def recv_match(self, **kw):
                time.sleep(0.001)
                return inbox.pop(0) if inbox else None
            def packet_loss(self): return 0.0
            def close(self): pass

        mavutil.mavlogfile = type('mavlogfile', (), {})
        mavutil.mavlink_connection = lambda url, **kw: Conn()
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
        with self._no_signal(mavcan):
            w = threading.Thread(target=mavcan.io_process, args=('udp:x', 0, 0, 115200, tx, rx, stop, os.getpid()),
                                 daemon=True)
            w.start()
            deadline = time.monotonic() + 10
            while inbox and time.monotonic() < deadline:
                time.sleep(0.01)
            time.sleep(0.1)
            stop.put('QUIT')
            w.join(5)
        got = []
        while not rx.empty():
            got.append(rx.get().id)
        self.assertEqual(got, [0x1001, 0x1004])           # the first sender, on bus 1 (index 0)


class ThirtyEighthReview(unittest.TestCase):
    def test_mavcan_refuses_bus_numbers_it_cannot_carry(self):
        import multiprocessing
        from unittest import mock
        from dronecan.driver.common import DriverError
        mavcan, _ = _fake_pymavlink()
        started = []
        with mock.patch.object(multiprocessing, 'Process', lambda *a, **kw: started.append(1)):
            for bad in (0, -1, 257, 1.0, True, '2'):
                with self.assertRaises(DriverError, msg=repr(bad)):
                    mavcan.MAVCAN('udp:x', bus_number=bad)
        self.assertEqual(started, [])                   # refused before any worker started
        d = mavcan.MAVCAN.__new__(mavcan.MAVCAN)
        self.assertEqual((d._bus_index(1), d._bus_index(256)), (0, 255))

    def test_c_allocator_never_grants_a_restored_maintenance_id(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, ALLOCATOR_BUS_RUN + r"""
int main(void)
{
    static const int seeds[][2] = {{126, 2}};     /* from storage: unique ID 2 holds 126 */
    run(50, seeds, 1);
    printf("occupied 126 %d\n", dc_allocator_is_occupied(&svcs[0], 126));
    return 0;
}
""").splitlines()
        words = out[-2].split()
        self.assertEqual(words[:2] + words[3:5], ['allocated', words[1], '50', 'uid2'], out)
        self.assertTrue(1 <= int(words[1]) <= 125, out)
        self.assertEqual(words[5], words[1], out)          # the binding moved to the granted ID
        self.assertEqual(out[-1], 'occupied 126 1')

    def test_python_allocator_never_grants_a_restored_maintenance_id(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        node = ns(is_anonymous=False, node_id=127, _clock=lambda: 0.0,
                  node_info=ns(hardware_version=ns(unique_id=ns(to_bytes=lambda: bytes([9] * 16)))),
                  add_handler=lambda *a, **k: ns(remove=lambda: None))

        def get(node_id):
            raise KeyError(node_id)                     # offline

        monitor = ns(add_update_handler=lambda h: ns(remove=lambda: None), find_all=lambda f: [],
                     are_all_nodes_discovered=lambda: True, get=get)
        srv = dc.app.dynamic_node_id.CentralizedServer(node, monitor)
        try:
            a = bytes(range(1, 17))
            srv._allocation_table.set(a, 126)           # a stored table binds it to 126
            sent = []
            srv._query = a
            with self.assertLogs('dronecan.app.dynamic_node_id', 'WARNING'):
                srv._allocate(ns(message=ns(node_id=0), node=ns(broadcast=sent.append)))
            self.assertEqual([m.node_id for m in sent], [125])
            self.assertEqual(srv._allocation_table.get_node_id(a), 125)
            self.assertTrue(srv._allocation_table.is_known_node_id(126))         # still occupied
            self.assertIsNone(srv._allocation_table.get_unique_id(126))
        finally:
            srv.close()


class ThirtyNinthReview(unittest.TestCase):
    def test_mavcan_log_playback_takes_bus_changes(self):
        import queue
        import threading
        import time
        import types
        from unittest import mock
        mavcan, mavutil = _fake_pymavlink()
        EXT = 1 << 31

        class Msg:
            def __init__(self, bus, can_id):
                self.bus, self.id, self.data, self.len = bus, can_id | EXT, [0xC0], 1
            def get_type(self): return 'CAN_FRAME'
            def get_srcSystem(self): return 1

        inbox = [Msg(1, 0x1001), Msg(0, 0x1002)]

        class Log:
            fd = None
            def recv_match(self, **kw):
                time.sleep(0.001)
                return inbox.pop(0) if inbox else None
            def packet_loss(self): return 0.0
            def close(self): pass

        mavutil.mavlogfile = Log
        mavutil.mavlink_connection = lambda url, **kw: Log()
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        tx, rx, stop = queue.Queue(), queue.Queue(), queue.Queue()
        tx.put(mavcan.ControlMessage('BusNum', 1))         # set_bus(2) during playback
        with mock.patch.object(mavcan, 'signal', types.SimpleNamespace(signal=lambda *a: None, SIGINT=None,
                                                                       SIG_IGN=None)):
            w = threading.Thread(target=mavcan.io_process, args=('flight.tlog', 0, 1, 115200, tx, rx, stop, os.getpid()),
                                 daemon=True)
            w.start()
            deadline = time.monotonic() + 10
            while inbox and time.monotonic() < deadline:
                time.sleep(0.01)
            time.sleep(0.1)
            stop.put('QUIT')
            w.join(5)
        got = []
        while not rx.empty():
            got.append(rx.get().id)
        self.assertEqual(got, [0x1001])

    def test_mavcan_refuses_a_target_system_mavlink_cannot_carry(self):
        import multiprocessing
        from unittest import mock
        from dronecan.driver.common import DriverError
        mavcan, _ = _fake_pymavlink()
        started = []
        with mock.patch.object(multiprocessing, 'Process', lambda *a, **kw: started.append(1)):
            for bad in (256, -1, True, 1.5, '1'):
                with self.assertRaises(DriverError, msg=repr(bad)):
                    mavcan.MAVCAN('udp:x', mavlink_target_system=bad)
        self.assertEqual(started, [])

    def test_override_signature_is_the_whole_wire_signature(self):
        from dronecan.dsdl import parser
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwaover')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20050.Wrapped.uavcan'), 'w') as f:
            f.write('OVERRIDE_SIGNATURE 0x0123456789abcdef\n\nuavcan.protocol.NodeStatus status\nuint8 x\n')
        t = [t for t in parser.parse_namespaces([ns_dir], [UAVCAN]) if t.full_name == 'sfwaover.Wrapped'][0]
        front = dsdl.load([ns_dir, UAVCAN]).types['sfwaover.Wrapped']
        self.assertEqual((t.get_data_type_signature(), front.data_type_signature()),
                         (0x0123456789ABCDEF, 0x0123456789ABCDEF))

    def test_socketcan_fallback_closes_its_descriptor_once(self):
        if not sys.platform.startswith('linux'):
            self.skipTest('SocketCAN is Linux only')
        script = """
import importlib, socket
if hasattr(socket, 'CAN_RAW'):
    del socket.CAN_RAW
sc = importlib.import_module('dronecan.driver.socketcan')
assert not sc.NATIVE_SOCKETCAN
closed = []
class FakeLibc:
    def close(self, fd):
        closed.append(fd)
        return 0
sc.libc = FakeLibc()
s = sc.CANSocket(5)
s.close()
s.close()                       # 5 may be another socket's by now
print(closed, s.fileno())
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        out = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True)
        self.assertEqual(out.stdout.strip(), '[5] -1', out.stderr[-2000:])

    def test_dsdlc_decoder_stack_is_bounded(self):
        canard = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'libcanard')
        if not os.path.isfile(os.path.join(canard, 'canard.c')):
            self.skipTest('libcanard not fetched')
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwabig')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20041.Big.uavcan'), 'w') as f:
            f.write('uint8[<60000] data\n')
        out = tempfile.mkdtemp()
        generate(out, {'sfwabig.Big': 'both'}, dirs=[ns_dir], dsdlc=True)
        src = os.path.join(out, 't.c')
        with open(src, 'w') as f:
            f.write(r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
static uint8_t wire[1500], scratch[SFWABIG_BIG_MAX_SIZE + 64U];
static struct sfwabig_Big msg;
static int decode(uint16_t len, int with_scratch) {
    CanardRxTransfer t; memset(&t, 0, sizeof t);
    t.payload_head = wire; t.payload_len = len;
    memset(&msg, 0, sizeof msg);
    return with_scratch ? sfwabig_Big_decode_scratch(&t, &msg, scratch, (uint16_t)sizeof scratch)
                        : sfwabig_Big_decode(&t, &msg);
}
int main(void) {
    for (unsigned i = 0; i < sizeof wire; i++) wire[i] = (uint8_t)i;   /* the last array: no length (TAO) */
    const int a = decode(100, 0);
    const unsigned na = msg.data.len;
    const int b = decode(1500, 0);                     /* longer than the stack buffer: refused, not cut */
    const int c = decode(1500, 1);
    printf("%d %u %d %d %u %u\n", a, na, b, c, (unsigned)msg.data.len, (unsigned)msg.data.data[1499]);
    return 0;
}
""")
        exe = os.path.join(out, 't')
        r = subprocess.run([CC, '-std=c11', '-O0', '-Werror=frame-larger-than=4096', '-I' + out, '-I' + canard, src,
                            os.path.join(out, 'dronecan.c'), os.path.join(canard, 'canard.c'), '-o', exe],
                           capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr[-3000:])       # no 60 KB array on the stack
        self.assertIn('sfwabig_Big_decode_scratch() takes longer ones', r.stderr)
        r = subprocess.run([exe], capture_output=True, text=True, check=True)
        self.assertEqual(r.stdout.split(), ['0', '100', '1', '0', '1500', str(1499 & 0xFF)])


class FortiethReview(unittest.TestCase):
    def _close_after_clean_exit(self, driver, alive_at_close):
        import queue
        import types
        calls = []

        class Proc:
            alive = alive_at_close
            def is_alive(self): return self.alive
            def join(self, timeout=None):
                calls.append(('join', timeout))
                self.alive = False                      # took QUIT and exited, frames still queued
            def terminate(self): calls.append(('terminate',))

        driver.proc = Proc()
        driver.exit_queue = queue.Queue()
        driver.tx_queue = types.SimpleNamespace(cancel_join_thread=lambda: calls.append(('cancel',)))
        driver.close()
        driver.proc = None
        self.assertIn(('cancel',), calls)
        self.assertNotIn(('terminate',), calls)

    def test_mcast_and_mavcan_close_detach_queued_frames(self):
        import importlib
        from dronecan.driver.common import AbstractDriver
        mcast = importlib.import_module('dronecan.driver.mcast')
        mavcan, _ = _fake_pymavlink()
        for cls in (mcast.mcast, mavcan.MAVCAN):
            for alive in (True, False):                 # stopping now, or exited before close()
                d = cls.__new__(cls)
                AbstractDriver.__init__(d)
                with self.subTest(cls=cls.__name__, alive=alive):
                    self._close_after_clean_exit(d, alive)

    def test_decode_values_follow_the_payload(self):
        from sfwa_dronecan.runtime import codec
        from sfwa_dronecan.runtime.codec import Codec
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwawide')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20060.Wide.uavcan'), 'w') as f:
            f.write('uint64[<=8000] data\n')                     # 64 KB: half a million values at most
        t = dsdl.load([ns_dir]).types['sfwawide.Wide']
        c = Codec([t])
        caps = []
        real = c._lib

        class Lib:
            def __getattr__(self, name):
                return getattr(real, name)

            def dcpy_decode(self, *a):
                caps.append(a[7])                       # the value array's capacity
                return real.dcpy_decode(*a)

        c._lib = Lib()
        values, _ = c.decode(t, codec.PART_REQUEST, (7).to_bytes(8, 'little'), True)   # one element (TAO)
        self.assertEqual([v for _, v in values], [1, 7])
        self.assertLess(max(caps), 1000)                # not half a million
        # A payload with more values than bits (empty structures) still decodes, by growing.
        with open(os.path.join(ns_dir, 'Empty.uavcan'), 'w') as f:
            f.write('')
        with open(os.path.join(ns_dir, '20061.Many.uavcan'), 'w') as f:
            f.write('Empty[200] e\nuint8 x\n')
        m = dsdl.load([ns_dir]).types['sfwawide.Many']
        values, _ = Codec([m]).decode(m, codec.PART_REQUEST, b'\x05', True)
        self.assertEqual(values[-1][1], 5)

    def test_socketcan_failed_setup_leaves_no_socket_or_writer(self):
        import importlib
        import threading
        sc = importlib.import_module('dronecan.driver.socketcan')
        if not sc.NATIVE_SOCKETCAN:
            self.skipTest('native SocketCAN only')
        closed = []
        r_fd, w_fd = os.pipe()

        class Sock:
            def fileno(self): return r_fd
            def setsockopt(self, level, *a):
                if level == sc.socket.SOL_SOCKET:
                    raise OSError(95, 'timestamping not supported')
            def close(self): closed.append(1)

        def writers():
            return [t for t in threading.enumerate() if t.name == 'socketcan_writer' and t.is_alive()]

        before = len(writers())
        saved = sc.get_socket
        sc.get_socket = lambda name: Sock()
        try:
            with self.assertRaises(OSError):
                sc.SocketCAN('vcan0')
        finally:
            sc.get_socket = saved
            os.close(r_fd)
            os.close(w_fd)
        self.assertEqual((closed, len(writers())), ([1], before))

    def test_python_can_versions_compare_as_numbers(self):
        import queue
        import time
        import types
        from unittest import mock
        from dronecan.driver import python_can
        from dronecan.driver.common import CANFrame
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')

        class Message:                                  # python-can 4 and later: no extended_id
            def __init__(self, arbitration_id, is_extended_id, dlc, data):
                self.arbitration_id, self.is_extended_id, self.data = arbitration_id, is_extended_id, data

        sent = []
        d = python_can.PythonCAN.__new__(python_can.PythonCAN)
        d._bus = types.SimpleNamespace(send=sent.append)
        d._write_queue, d._write_feedback_queue = queue.Queue(), queue.Queue()
        d._writer_thread_should_stop, d._close_deadline = True, time.monotonic() + 5
        d._write_queue.put(CANFrame(0x1001, bytearray(b'\xc0'), True))
        with mock.patch.object(python_can, 'can', types.SimpleNamespace(__version__='10.0.0', Message=Message)):
            d._writer_thread_loop()
        self.assertIsInstance(d._write_feedback_queue.get_nowait(), CANFrame)   # sent, not an error
        self.assertEqual([(m.arbitration_id, m.is_extended_id) for m in sent], [(0x1001, True)])
        self.assertEqual((python_can._version('4.6.1'), python_can._version('10.0.0rc1')), ((4, 6, 1), (10, 0, 0)))


class FortyFirstReview(unittest.TestCase):
    def test_slcan_close_detaches_queued_frames_however_the_worker_stopped(self):
        import types
        from dronecan.driver.slcan import SLCAN
        for alive in (False, True):                     # exited on its own, or stops on IPC_COMMAND_STOP
            calls = []

            class Proc:
                exitcode = None if alive else 1
                def is_alive(self): return self.exitcode is None
                def join(self, timeout=None):
                    calls.append('join')
                    self.exitcode = 0
                def terminate(self): calls.append('terminate')

            d = SLCAN.__new__(SLCAN)
            d._proc = Proc()
            d._tx_queue = types.SimpleNamespace(put=lambda item, timeout=None: calls.append('stop'),
                                                cancel_join_thread=lambda: calls.append('cancel'))
            d._logging_thread = types.SimpleNamespace(join=lambda: None)
            d._stopping = False
            d.close()
            with self.subTest(alive=alive):
                self.assertIn('cancel', calls)
                self.assertNotIn('terminate', calls)


class FortySecondReview(unittest.TestCase):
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

    def test_allocator_ignores_a_late_answer_to_an_earlier_discovery(self):
        tmp = tempfile.mkdtemp()
        generate(tmp, ALLOCATOR_TYPES, services=('node', 'allocation', 'allocator'))
        out = run_c(tmp, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
#define S 1000000ULL
static _Alignas(8) uint8_t arena[1 << 15], arena2[1 << 14];
static dc_services_t s;
static dc_node_t n, m;
static void uid(uint8_t out[16], uint8_t tag) { for (int i = 0; i < 16; i++) out[i] = (uint8_t)(tag + i); }
static int last_tid = -1;
static void drain(uint64_t now) {                  /* the allocator's frames: note a request's TID */
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&n, 0, now)) != NULL) {
        if (f->id & 0x80U) last_tid = f->data[f->len - 1U] & 0x1F;
        dc_tx_pop(&n, 0);
    }
}
static void status(uint8_t src, uint32_t uptime, uint64_t now) {
    struct uavcan_protocol_NodeStatus st; memset(&st, 0, sizeof st);
    st.uptime_sec = uptime;
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_NodeStatus(&st, buf, true);
    dc_transfer_t t; memset(&t, 0, sizeof t);
    t.payload = buf; t.length = (uint16_t)len; t.transfer = DC_TRANSFER_MESSAGE; t.source = src;
    t.data_type_id = UAVCAN_PROTOCOL_NODESTATUS_ID; t.timestamp_us = now;
    dc_services_on_node_status(&n, &t, &s);
}
/* Node 42 answers the request with transfer ID tid, giving unique ID `tag`. */
static void answer(uint8_t tid, uint8_t tag, uint64_t now) {
    static struct uavcan_protocol_GetNodeInfoResponse r; memset(&r, 0, sizeof r);
    uid(r.hardware_version.unique_id, tag);
    static uint8_t buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const int32_t len = dc_encode_uavcan_protocol_GetNodeInfoResponse(&r, buf, false);
    dc_transfer_t req; memset(&req, 0, sizeof req);
    req.transfer = DC_TRANSFER_REQUEST; req.source = 127; req.destination = 42; req.transfer_id = tid;
    req.priority = 30; req.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID;
    if (dc_respond(&m, &req, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, buf, (uint16_t)len, now) < 0) printf("respond failed\n");
    const dc_frame_t* f;
    while ((f = dc_tx_peek(&m, 0, now)) != NULL) {
        dc_frame_t g = *f; g.iface = 0;
        (void)dc_rx_frame(&n, &g, now);
        dc_tx_pop(&m, 0);
    }
}
int main(void) {
    uid(s.info.hardware_version.unique_id, 200);
    s.allocator_enabled = true;
    const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&s) };
    dc_node_config_t c; memset(&c, 0, sizeof c);
    c.subscriptions = subs; c.subscription_count = (uint8_t)(sizeof subs / sizeof subs[0]);
    c.node_id = 127; c.tx_capacity = 64; c.tid_slots = 4; c.pending_requests = 2;
    if (dc_node_init(&n, &c, arena, sizeof arena) != DC_OK) return 2;
    dc_node_config_t c2; memset(&c2, 0, sizeof c2);
    c2.node_id = 42; c2.tx_capacity = 64; c2.tid_slots = 4;
    if (dc_node_init(&m, &c2, arena2, sizeof arena2) != DC_OK) return 3;
    dc_services_init(&s, &n, 1 * S);
    uint64_t now = 2 * S;
    drain(now);
    status(42, 100, now);
    dc_services_tick(&s, now += S / 10);
    drain(now);
    const int first = last_tid;                      /* the first discovery request */
    now += 2 * S;                                     /* no answer in time */
    dc_node_tick(&n, now);
    dc_services_tick(&s, now);
    drain(now);
    const int second = last_tid;                     /* the retry */
    answer((uint8_t)first, 1, now += S / 10);         /* late: from whoever held 42 before */
    uint8_t one[16], two[16]; uid(one, 1); uid(two, 2);
    printf("late %d %u %u\n", second != first, dc_allocator_find_uid(&s, one), s.alloc_discover_node);
    answer((uint8_t)second, 2, now += S / 10);        /* the answer to the retry */
    printf("current %u %u\n", dc_allocator_find_uid(&s, two), s.alloc_discover_node);
    return 0;
}
""")
        self.assertEqual(out.splitlines(), ['late 1 0 42', 'current 42 0'])


if __name__ == '__main__':
    unittest.main()
