"""What every driver shares (dronecan.driver.common), make_driver, and the timestamp estimator
(dronecan.driver.timestamp_estimator)."""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import support  # noqa: E402,F401  (puts python/ on sys.path)


class Common(unittest.TestCase):
    """CAN frames and I/O hooks."""

    def test_zero_timestamps_kept(self):
        from dronecan.driver.common import CANFrame
        f = CANFrame(0x123, bytearray([1]), False, ts_monotonic=0.0, ts_real=0.0)
        self.assertEqual((f.ts_monotonic, f.ts_real), (0.0, 0.0))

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


class MakeDriver(unittest.TestCase):
    """Choosing a driver from an interface name."""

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


class TimestampEstimator(unittest.TestCase):
    """dronecan.driver.timestamp_estimator."""

    def test_zero_clock_rate_error_is_kept(self):
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        self.assertEqual(TimestampEstimator(max_rate_error=0).max_rate_error, 0.0)
        self.assertEqual(TimestampEstimator().max_rate_error, TimestampEstimator.DEFAULT_MAX_DRIFT_PPM / 1e6)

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

    def test_a_zero_phase_error_threshold_is_refused(self):
        from dronecan.driver.timestamp_estimator import TimestampEstimator
        with self.assertRaises(ValueError):
            TimestampEstimator(max_phase_error_to_resync=0)
        self.assertEqual(TimestampEstimator().max_phase_error_to_resync,
                         TimestampEstimator.DEFAULT_MAX_PHASE_ERROR_TO_RESYNC)

    def test_a_zero_source_clock_overflow_period_is_refused(self):
        from dronecan.driver.timestamp_estimator import SourceTimeResolver, TimestampEstimator
        with self.assertRaises(ValueError):
            SourceTimeResolver(source_clock_overflow_period=0)
        with self.assertRaises(ValueError):
            TimestampEstimator(source_clock_overflow_period=0)
        self.assertIsNone(SourceTimeResolver().source_clock_overflow_period)


if __name__ == '__main__':
    unittest.main()
