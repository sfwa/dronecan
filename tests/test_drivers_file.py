"""Log files (dronecan.driver.file): playback and recording."""

import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import support  # noqa: E402,F401  (puts python/ on sys.path)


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


class LogFile(unittest.TestCase):
    """Headers, timing, hooks and what a read-only log refuses."""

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


if __name__ == '__main__':
    unittest.main()
