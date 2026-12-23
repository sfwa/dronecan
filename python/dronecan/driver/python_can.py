#
# Copyright (C) 2019 UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Jos Vos <jos.vos@demcon.nl>
#

from __future__ import division, absolute_import, print_function, unicode_literals
import os
import errno
import time
import threading
import functools
import re
from logging import getLogger

from .common import DriverError, TxQueueFullError, CANFrame, AbstractDriver, frame_for_wire
from .timestamp_estimator import TimestampEstimator

try:
    import queue
except ImportError:
    # noinspection PyPep8Naming,PyUnresolvedReferences
    import Queue as queue

logger = getLogger(__name__)


@functools.lru_cache(maxsize=8)
def _version(text):
    '''(major, minor, patch) of a version string: compared as numbers, so 10.0 is after 4.0'''
    parts = []
    for piece in str(text).split('.')[:3]:
        m = re.match(r'\d+', piece)
        parts.append(int(m.group()) if m else 0)
    return tuple(parts + [0] * (3 - len(parts)))

try:
    import can
except ImportError:
    PythonCAN = None
else:
    class PythonCAN(AbstractDriver):
        TX_QUEUE_SIZE = 1000
        CLOSE_TIMEOUT = 1.0             # s close() waits for queued frames to go out
        CLOSE_JOIN_MARGIN = 0.5         # s more for the writer to notice the deadline
        MAX_BACKEND_STAMP_AGE = 10.0    # s; an older (or later) backend stamp is not on the system clock

        def __init__(self, channel, **_extras):
            super(PythonCAN, self).__init__()

            try:
                if channel is None:
                    self._bus = can.interface.Bus() # get bus from environment's config file
                else:
                    if not 'bustype' in _extras:
                        _extras['bustype'] = 'socketcan'
                    kwargs = {'channel': channel, 'bustype': _extras['bustype']}
                    if _extras.get('bitrate') is not None:
                        # Optional: SocketCAN takes the rate from the interface's own configuration.
                        kwargs['bitrate'] = _extras['bitrate']
                    self._bus = can.interface.Bus(**kwargs)
            except Exception as ex:
                logger.exception("Could not instantiate a python-can driver")
                raise

            self._writer_thread_should_stop = False
            self._close_deadline = None
            self._write_queue = queue.Queue(self.TX_QUEUE_SIZE)
            self._write_feedback_queue = queue.Queue()

            self._writer_thread = threading.Thread(
                target=self._writer_thread_loop, name="pythoncan_writer"
            )
            self._writer_thread.daemon = True
            self._writer_thread.start()

            ppm = lambda x: x / 1e6
            milliseconds = lambda x: x * 1e-3

            # We're using this thing to estimate the difference between monotonic and real clocks
            # See http://stackoverflow.com/questions/35426864 (at the time of writing the question was unanswered)
            self._mono_to_real_estimator = TimestampEstimator(
                max_rate_error=ppm(100),
                fixed_delay=milliseconds(0.001),
                max_phase_error_to_resync=milliseconds(50),
            )

        def _convert_real_to_monotonic(self, value):
            mono = time.monotonic()  # est_real is the best guess about real timestamp here
            real = time.time()
            est_real = self._mono_to_real_estimator.update(mono, real)
            mono_to_real_offset = est_real - mono
            # A frame cannot arrive after it is read.  One stamped before the system clock was set back,
            # and read after, would be: its sender's later frames then looked older than it, and were
            # dropped until real time caught up (sfwa-dronecan).
            return min(value - mono_to_real_offset, mono)

        def _past_close_deadline(self):
            return self._writer_thread_should_stop and time.monotonic() > self._close_deadline

        def _writer_thread_loop(self):
            # close() stops the writer once the frames queued before it have gone out, or after
            # CLOSE_TIMEOUT on a bus that takes none: stopping at once lost the end of a transfer.
            while not self._past_close_deadline():
                try:
                    frame = self._write_queue.get(timeout=0.1)
                except queue.Empty:
                    if self._writer_thread_should_stop:
                        return
                    continue

                try:
                    while True:
                        try:
                            # is_extended_id since python-can 3.0; 4.0 removed extended_id. Compared
                            # as numbers: as strings, '10.0.0' sorted before '4.0.0' (sfwa-dronecan).
                            if _version(can.__version__) >= (3, 0, 0):
                                msg = can.Message(
                                    arbitration_id=frame.id,
                                    is_extended_id=frame.extended,
                                    dlc=len(frame.data),
                                    data=list(frame.data),
                                )
                            else:
                                msg = can.Message(
                                    arbitration_id=frame.id,
                                    extended_id=frame.extended,
                                    dlc=len(frame.data),
                                    data=list(frame.data),
                                )
                            # No flush_tx_buffer(): python-can defines it as discarding what is still
                            # queued for transmission, which would drop the frame just sent (sfwa-dronecan).
                            self._bus.send(msg)
                            frame.ts_monotonic = time.monotonic()
                            frame.ts_real = time.time()
                            self._write_feedback_queue.put(frame)
                        except (OSError, can.CanError) as ex:
                            # python-can 4 raises CanOperationError, which is no OSError and has the
                            # number as error_code (sfwa-dronecan).
                            full = errno.ENOBUFS in (getattr(ex, 'errno', None), getattr(ex, 'error_code', None))
                            if full and not self._past_close_deadline():
                                time.sleep(0.0002)
                            else:
                                raise
                        else:
                            break
                except Exception as ex:
                    self._write_feedback_queue.put(ex)

        def _check_write_feedback(self):
            # Every completed send, not one per call: a burst of sends must not leave its outgoing
            # hooks behind (sfwa-dronecan).
            while True:
                try:
                    item = self._write_feedback_queue.get_nowait()
                except queue.Empty:
                    return

                if isinstance(item, Exception):
                    raise item

                if isinstance(item, CANFrame):
                    self._tx_hook(item)
                else:
                    raise DriverError("Unexpected item in write feedback queue: %r" % item)

        def close(self):
            self._close_deadline = time.monotonic() + self.CLOSE_TIMEOUT
            self._writer_thread_should_stop = True
            # Sends what send_frame() queued first. A backend blocked in send() (waiting for room on
            # a stalled adapter) cannot see the deadline: it is left to shutdown() rather than
            # waited for (sfwa-dronecan).
            self._writer_thread.join(self.CLOSE_TIMEOUT + self.CLOSE_JOIN_MARGIN)
            if self._writer_thread.is_alive():
                logger.warning('python-can: the backend did not finish a send by close')
            unsent = self._write_queue.qsize()
            self._bus.shutdown()
            try:
                self._check_write_feedback()      # the last sends' outgoing hooks run before close returns
            except Exception:
                logger.warning('python-can: a send failed before close', exc_info=True)
            if unsent:
                logger.warning('python-can: %d queued frames were not sent before close', unsent)

        def receive(self, timeout=None):
            self._check_write_feedback()

            try:
                msg = self._bus.recv(timeout=timeout)
            except Exception as ex:
                # The backend failed (adapter unplugged, bus shut down): report it as the other
                # drivers do, instead of returning None, which Node.spin() takes for a timeout.
                raise DriverError('python-can receive failed: %s' % (ex,))
            try:
                if msg is not None and (getattr(msg, 'is_remote_frame', False)
                                        or getattr(msg, 'is_error_frame', False)):
                    return None     # a remote or error frame carries no DroneCAN data (sfwa-dronecan)
                if msg is not None:
                    ts_real = time.time()
                    ts_mono = time.monotonic()
                    stamp = getattr(msg, 'timestamp', None)
                    # Keep the backend's receive stamp when it is on the system clock (SocketCAN and
                    # most others): queueing in python-can or here must not move the frame later.
                    # Some backends count from device start instead; those keep the read time.
                    if stamp and -0.5 < ts_real - stamp < self.MAX_BACKEND_STAMP_AGE:
                        ts_real = stamp
                        ts_mono = self._convert_real_to_monotonic(stamp)

                    # timestamps are ugly still
                    frame = CANFrame(
                        msg.arbitration_id,
                        msg.data,
                        bool(msg.is_extended_id),
                        ts_monotonic=ts_mono,
                        ts_real=ts_real,
                        canfd=bool(getattr(msg, 'is_fd', False)),
                    )
                    self._rx_hook(frame)
                    return frame
            except Exception as ex:
                logger.error("Receive exception", exc_info=True)

        def send_frame(self, frame):
            if self._writer_thread_should_stop:
                # No writer is left to send it: refused rather than queued and lost (sfwa-dronecan).
                raise DriverError('python-can: the driver is closed')
            if frame.canfd:
                raise DriverError('CANFD not supported by PythonCAN')
            frame = frame_for_wire(frame, 'python-can')     # 8 bytes at most
            self._check_write_feedback()
            try:
                self._write_queue.put_nowait(frame)
            except queue.Full:
                raise TxQueueFullError()
