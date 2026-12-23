"""Drivers that run an I/O process: UDP multicast (dronecan.driver.mcast) and MAVLink CAN
forwarding (dronecan.driver.mavcan)."""

import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import ROOT  # noqa: E402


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


class _IOProcessHelpers:
    """Workers on stubbed sockets and links, shared by the classes below."""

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

    def _no_signal(self, module):
        import types
        from unittest import mock
        return mock.patch.object(module, 'signal', types.SimpleNamespace(
            signal=lambda *a: None, SIGINT=None, SIG_IGN=None))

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


class Multicast(_IOProcessHelpers, unittest.TestCase):
    """dronecan.driver.mcast."""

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
        _, rx, finish = self._mcast_worker([], ('10.0.0.1', 5000), on_send=on_send, frames=frames)
        try:
            deadline = time.time() + 10
            while len(sent) < 2 and time.time() < deadline:
                time.sleep(0.02)
        finally:
            finish()
        self.assertEqual(sent, [0x1001, 0x1002])        # the failed frame, again and in order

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
        _, rx, finish = self._mcast_worker(packets, ('10.0.0.1', 5000))
        try:
            got = [(f.id, len(f.data), f.canfd) for f in (rx.get(timeout=10) for _ in range(2))]
            time.sleep(0.1)
            self.assertTrue(rx.empty())
        finally:
            finish()
        self.assertEqual(got, [(2, 8, False), (4, 64, True)])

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
        _, rx, finish = self._mcast_worker(packets, ('10.0.0.1', 5000))
        try:
            got = [(f.id, f.extended) for f in (rx.get(timeout=10) for _ in range(2))]
            time.sleep(0.1)
            self.assertTrue(rx.empty())
        finally:
            finish()
        self.assertEqual(got, [(8, True), (0x123, False)])

    def test_mcast_waits_on_the_transmit_queue_too(self):
        """A frame queued while the worker waits for one to arrive goes out at once, not when the
        wait ends."""
        import multiprocessing
        import queue
        import threading
        import types
        from unittest import mock
        import importlib
        from dronecan.driver.common import CANFrame, tx_wait_fd
        mod = importlib.import_module('dronecan.driver.mcast')
        tx = multiprocessing.Queue()
        fd = tx_wait_fd(tx)
        if fd is None:
            self.skipTest('select() takes only sockets here')
        waits, stop = [], queue.Queue()

        def wait(reads, *_):
            waits.append(list(reads))
            stop.put('QUIT')

        with self._no_signal(mod), mock.patch.object(mod, 'select', types.SimpleNamespace(select=wait)), \
                mock.patch.dict(os.environ, SITL_MULTICAST_IF_ADDR='127.0.0.1'):
            worker = threading.Thread(target=mod.io_process, args=('mcast:9', tx, queue.Queue(), stop, os.getpid()),
                                      daemon=True)
            worker.start()
            worker.join(10)
        self.assertTrue(waits and fd in waits[0], waits)
        tx.put(CANFrame(1, bytearray(1), True))         # and the fd is ready once a frame is queued
        import select
        self.assertEqual(select.select([fd], [], [], 5)[0], [fd])
        tx.get()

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


class MAVCAN(_IOProcessHelpers, unittest.TestCase):
    """dronecan.driver.mavcan, with pymavlink stubbed."""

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

    def test_mavcan_refreshes_forwarding_on_a_busy_link(self):
        """The autopilot stops forwarding CAN when it has not been asked for 5 seconds; it was asked
        again only when the link went quiet or a frame was sent."""
        import queue
        import threading
        import time
        import types
        mavcan, mavutil = _fake_pymavlink()
        asked, clock = [], [0.0]

        class Msg:
            bus, id, data, len = 0, 0x1001 | 1 << 31, [0xC0], 1
            def get_type(self): return 'CAN_FRAME'
            def get_srcSystem(self): return 1

        def recv_match(**kw):
            clock[0] += 0.1                             # a frame every 100 ms, never a quiet moment
            real.sleep(0.0005)
            return Msg()

        real = time
        conn = types.SimpleNamespace(fd=None, close=lambda: None, recv_match=recv_match, packet_loss=lambda: 0.0,
                                     mav=types.SimpleNamespace(command_long_send=lambda *a: asked.append(clock[0])))
        mavutil.mavlogfile = type('mavlogfile', (), {})
        mavutil.mavlink_connection = lambda url, **kw: conn
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        mavcan.time = types.SimpleNamespace(time=lambda: clock[0], sleep=time.sleep, monotonic=time.monotonic)
        stop = queue.Queue()
        with self._no_signal(mavcan):
            w = threading.Thread(target=mavcan.io_process, daemon=True,
                                 args=('udp:x', 0, 1, 115200, queue.Queue(), queue.Queue(), stop, os.getpid()))
            w.start()
            deadline = time.monotonic() + 10
            while clock[0] < 10.0 and time.monotonic() < deadline:
                time.sleep(0.005)
            stop.put('QUIT')
            w.join(5)
        gaps = [b - a for a, b in zip(asked, asked[1:])]
        self.assertGreater(len(asked), 5)
        self.assertLess(max(gaps), 1.5)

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


class IOProcess(_IOProcessHelpers, unittest.TestCase):
    """What both drivers share: opening, sending, a dead worker and closing."""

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

    def test_a_zero_timeout_takes_only_what_is_ready(self):
        """Waiting even 1 ms lets the next frame of a busy bus in, and node.spin(0), which reads
        until there is none, then never returned."""
        import importlib
        import queue
        from dronecan.driver.common import AbstractDriver, CANFrame
        mcast = importlib.import_module('dronecan.driver.mcast')
        slcan = importlib.import_module('dronecan.driver.slcan')
        mavcan, _ = _fake_pymavlink()

        class BusyBus:                                  # a frame arrives whenever one is waited for
            def __init__(self): self.ready = [CANFrame(1, bytearray(1), True), CANFrame(2, bytearray(1), True)]

            def get(self, block=True, timeout=None):
                if self.ready:
                    return self.ready.pop(0)
                if not block:
                    raise queue.Empty
                return CANFrame(3, bytearray(1), True)

            def get_nowait(self): return self.get(False)

        for cls, name in ((mcast.mcast, 'rx_queue'), (mavcan.MAVCAN, 'rx_queue'), (slcan.SLCAN, '_rx_queue')):
            with self.subTest(cls=cls.__name__):
                d = cls.__new__(cls)
                AbstractDriver.__init__(d)
                d._check_alive, d._stopping = lambda: None, True          # SLCAN's: no process here
                setattr(d, name, BusyBus())
                got = [d.receive(0) for _ in range(3)]
                self.assertEqual([f and f.id for f in got], [1, 2, None])
                self.assertEqual(d.receive(0.01).id, 3)

    def test_a_worker_stops_with_unread_frames(self):
        """A process does not exit until its queues' feeder threads have written everything, and
        nobody reads the receive queue once close() is called."""
        import importlib
        import time
        import types
        from unittest import mock
        import queue
        abandoned = []

        class Q(queue.Queue):
            def cancel_join_thread(self): abandoned.append(True)

        mcast = importlib.import_module('dronecan.driver.mcast')
        stop = Q()
        stop.put('QUIT')
        with self._no_signal(mcast):
            mcast.io_process('mcast:0', Q(), Q(), stop, os.getpid())
        self.assertEqual(abandoned, [True])

        mavcan, mavutil = _fake_pymavlink()
        conn = types.SimpleNamespace(fd=None, close=lambda: None, mav=types.SimpleNamespace(
            command_long_send=lambda *a: None))
        mavutil.mavlogfile = type('mavlogfile', (), {})
        mavutil.mavlink_connection = lambda url, **kw: conn
        mavutil.mavlink = types.SimpleNamespace(MAV_COMP_ID_MAVCAN=1, MAV_CMD_CAN_FORWARD=32000)
        stop.put('QUIT')
        abandoned.clear()
        with self._no_signal(mavcan):
            mavcan.io_process('udp:x', 0, 1, 115200, Q(), Q(), stop, os.getpid())
        self.assertEqual(abandoned, [True])

        slcan = importlib.import_module('dronecan.driver.slcan')
        port = types.SimpleNamespace(close=lambda: None, write=lambda b: None, flush=lambda: None)
        for rx_fails, want in ((False, [True]), (True, [])):     # an RX failure's exception is waited for
            abandoned.clear()
            rx, log = Q(), Q()
            ended = []

            def receive(worker, fails=rx_fails):
                if fails:
                    raise OSError('port lost')
                while not worker._termination_condition():
                    time.sleep(0.001)

            def transmit(worker, fails=rx_fails):
                while fails and not worker._termination_condition():
                    time.sleep(0.001)
                ended.append(True)

            with mock.patch.object(slcan, 'RetrySerial', lambda *a: port), \
                    mock.patch.object(slcan, '_init_adapter', lambda *a: None), \
                    mock.patch.object(slcan, '_raise_self_process_priority', lambda: None), \
                    mock.patch.object(slcan, 'getLogger', lambda *a: mock.Mock()), \
                    mock.patch.object(slcan, 'logger', mock.Mock()), \
                    mock.patch.object(slcan.sys, 'stdin', None), \
                    mock.patch.object(slcan.RxWorker, 'run', receive), \
                    mock.patch.object(slcan.RxWorker, '__init__', lambda w, **kw: setattr(
                        w, '_termination_condition', kw['termination_condition'])), \
                    mock.patch.object(slcan.TxWorker, 'run', transmit):
                slcan._io_process('port', Q(), rx, log, os.getpid())
            self.assertEqual((ended, abandoned), ([True], want))
            queued = [type(rx.get_nowait()) for _ in range(rx.qsize())]        # in either order
            self.assertEqual(set(queued), {str, OSError} if rx_fails else {str})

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


if __name__ == '__main__':
    unittest.main()
