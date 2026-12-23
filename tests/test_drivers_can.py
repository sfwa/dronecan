"""CAN interfaces on the host: SocketCAN (dronecan.driver.socketcan, native sockets and the
ctypes fallback) and python-can (dronecan.driver.python_can)."""

import os
import subprocess
import sys
import unittest
import unittest.mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import ROOT  # noqa: E402


class SocketCAN(unittest.TestCase):
    """dronecan.driver.socketcan."""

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


class SystemClock(unittest.TestCase):
    """Drivers whose receive timestamps come from the system clock (socketcan and python-can)."""

    def test_a_frame_stamped_before_the_clock_was_set_back_is_not_in_the_future(self):
        """Its sender's later frames looked older than it, and were dropped until time caught up."""
        import time
        from dronecan.driver import python_can, socketcan
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        for name, cls in (('socketcan', getattr(socketcan, 'SocketCAN', None)), ('python_can', python_can.PythonCAN)):
            if cls is None:
                continue
            with self.subTest(driver=name):
                d = cls.__new__(cls)
                d._mono_to_real_estimator = TimestampEstimator(max_rate_error=1e-4, fixed_delay=1e-6,
                                                               max_phase_error_to_resync=0.05)
                now = time.time()
                usual = d._convert_real_to_monotonic(now - 0.25)
                self.assertAlmostEqual(usual, time.monotonic() - 0.25, delta=0.1)
                self.assertLessEqual(d._convert_real_to_monotonic(now + 3600), time.monotonic())


class PythonCAN(unittest.TestCase):
    """dronecan.driver.python_can."""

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

    def test_transmit_hooks_run_for_every_send_and_on_close(self):
        import queue
        import threading
        from dronecan.driver import python_can
        from dronecan.driver.common import AbstractDriver, CANFrame
        if python_can.PythonCAN is None:
            self.skipTest('python-can not installed')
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

    def test_python_can_waits_for_room_whatever_the_error_class(self):
        """python-can 4 raises CanOperationError when the kernel's transmit queue is full: no OSError,
        with the number in error_code."""
        import errno
        import time
        from dronecan.driver import python_can
        from dronecan.driver.common import CANFrame
        if python_can.PythonCAN is None:
            self.skipTest('python-can is not installed')
        import can

        class Full(can.CanError):
            def __init__(self, code):
                super().__init__('Failed to transmit')
                self.error_code = code

        for full in (Full(errno.ENOBUFS), OSError(errno.ENOBUFS, 'No buffer space available')):
            sent, refusals = [], [3]

            class Bus:
                def send(self, m, timeout=None):
                    if refusals[0]:
                        refusals[0] -= 1
                        raise full
                    sent.append(m.arbitration_id)

                def recv(self, timeout=None): return None
                def shutdown(self): pass

            with unittest.mock.patch.object(can.interface, 'Bus', lambda **kw: Bus()):
                d = python_can.PythonCAN('can0')
            try:
                for i in (1, 2, 3):
                    d.send_frame(CANFrame(i, bytearray(1), True))
                deadline = time.monotonic() + 5
                while len(sent) < 3 and time.monotonic() < deadline:
                    time.sleep(0.005)
                d.receive(0)                             # raises what the writer could not send
            finally:
                d.close()
            self.assertEqual(sent, [1, 2, 3])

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


class QueuedDrivers(unittest.TestCase):
    """What both share: a transmit queue and writer thread, and the frames they refuse."""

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


if __name__ == '__main__':
    unittest.main()
