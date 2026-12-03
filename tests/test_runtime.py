"""The ctypes runtime (sfwa_dronecan.runtime): its transport, its codec and the native build."""

import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import ROOT  # noqa: E402
from sfwa_dronecan import dsdl  # noqa: E402


class Transport(unittest.TestCase):
    """Reassembly, framing and the checks on what callers pass in."""

    SEED = 0x1234

    def frames(self, payload, tid):
        from sfwa_dronecan.runtime.transport import Transport as T, MESSAGE
        tx = T(lambda *a: None, node_id=10)
        tx.send(MESSAGE, 16383, self.SEED, payload, tid, priority=16)
        return [(f.id, f.data) for f in tx.drain()]

    def receiver(self):
        from sfwa_dronecan.runtime.transport import Transport as T
        return T(lambda t, d, s: self.SEED, node_id=1)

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

    def test_message_id_must_fit(self):
        from sfwa_dronecan.runtime.transport import Transport as T, MESSAGE, TransportError
        tx = T(lambda *a: None, node_id=0)
        self.assertEqual(tx.send(MESSAGE, 1, 0x1234, b'\x01\x02', 0), 1)
        with self.assertRaises(TransportError):
            tx.send(MESSAGE, 4, 0x1234, b'\x01\x02', 0)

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


class Codec(unittest.TestCase):
    """Decoding through the interpreter."""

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


class NativeBuild(unittest.TestCase):
    """Building and caching the native library."""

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


if __name__ == '__main__':
    unittest.main()
