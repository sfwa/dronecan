"""The SLCAN driver (dronecan.driver.slcan) and the POSIX serial port under it."""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import support  # noqa: E402,F401  (puts python/ on sys.path)


class SLCAN(unittest.TestCase):
    """Records, queues, the CLI and closing."""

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

    def test_slcan_standard_fd_record(self):
        import queue
        from dronecan.driver import slcan
        w = slcan.RxWorker(type('Conn', (), {'timeout': None})(), queue.Queue(), None, None, lambda: False)
        w._process_slcan_line(b'd1239' + b'00' * 12, 1.0, 2.0)
        f = w._output_queue.get_nowait()
        self.assertEqual((f.id, f.extended, f.canfd, len(f.data)), (0x123, False, True, 12))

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

            def retry(failed):
                reopened.append(failed is port)
                r.conn = type('Port', (), {'read': lambda self, n: b'x', 'timeout': 0})()

            r.retry = retry
            r.select_read(0.5)
            self.assertEqual((r.read(10), reopened), (b'x', [True]))
            port.close()
        finally:
            if master is not None:
                os.close(master)
            os.close(slave)

    def test_slcan_reopens_a_lost_adapter_once_for_both_threads(self):
        """The receive and transmit threads fail together when an adapter goes away.  Each used to
        reopen it, the second closing the connection the first had made, or reading its answers."""
        import importlib
        import threading
        import time
        from unittest import mock
        slcan = importlib.import_module('dronecan.driver.slcan')
        opened, busy, clashes = [], [], []

        class Port:
            def __init__(self, *_):
                self.lost, self.closed, self.ready, self.timeout = False, False, False, 0
                opened.append(self)

            def _use(self):
                if self.lost or self.closed:
                    raise IOError('gone')
                if not self.ready:
                    clashes.append(threading.current_thread().name)     # used before it was initialised

            def read(self, n):
                self._use()
                return b'x'

            def write(self, b):
                self._use()
                return len(b)

            def close(self): self.closed = True

        def init(conn, bitrate):
            busy.append(conn)
            real_sleep(0.05)                              # the adapter answers; the other thread runs
            if len(opened) == 2:
                raise IOError('not back yet')             # a port that opens but does not answer
            conn.ready = True

        real_sleep = time.sleep
        fake_serial = type('serial', (), {'Serial': Port})
        fake_time = type('time', (), {'sleep': staticmethod(lambda s: real_sleep(0.01))})
        with mock.patch.object(slcan, 'serial', fake_serial), mock.patch.object(slcan, '_init_adapter', init), \
                mock.patch.object(slcan, 'time', fake_time):
            r = slcan.RetrySerial('port', 115200, None)
            opened[0].ready = opened[0].lost = True
            got = []
            threads = [threading.Thread(target=lambda: got.append(r.read(1)), name='rx'),
                       threading.Thread(target=lambda: got.append(r.write(b'abc')), name='tx')]
            for t in threads:
                t.start()
            for t in threads:
                t.join(10)
        self.assertEqual(sorted(map(str, got)), ["3", "b'x'"])
        self.assertEqual((len(opened), clashes), (3, []))         # the first, a failed attempt, one more
        self.assertEqual([p.closed for p in opened], [True, True, False])
        self.assertIs(r.conn, opened[2])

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

    def test_slcan_zero_cli_timeout_expires_at_once(self):
        from dronecan.driver import slcan
        self.assertTrue(slcan.IPCCommandLineExecutionRequest('stat', timeout=0).expired)
        self.assertFalse(slcan.IPCCommandLineExecutionRequest('stat').expired)       # the 1 s default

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


class PosixSerial(unittest.TestCase):
    """dronecan.driver.posix_serial."""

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


if __name__ == '__main__':
    unittest.main()
