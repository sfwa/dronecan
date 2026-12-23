#
# Copyright (C) 2014-2016  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

import time
import sys
from logging import getLogger
try:
    import queue
except ImportError:
    import Queue as queue  # noqa: N813 (Python 2)
from .. import UAVCANException


logger = getLogger(__name__)


class DriverError(UAVCANException):
    pass


class TxQueueFullError(DriverError):
    pass


class RxOverflow:
    """What a driver's I/O process does when its bounded receive queue is full because nobody
    drains it: the newest frame is dropped and counted (logged on the first drop and every 1000th),
    and the process keeps running, so frames flow again once the consumer catches up."""

    LOG_EVERY = 1000

    def __init__(self, name):
        self.name = name
        self.dropped = 0

    def put(self, rx_queue, item):
        try:
            rx_queue.put_nowait(item)
            return True
        except queue.Full:
            self.dropped += 1
            if self.dropped == 1 or self.dropped % self.LOG_EVERY == 0:
                logger.warning('%s: receive queue full, %d frame(s) dropped so far', self.name, self.dropped)
            return False


class CANFrame:

    def __init__(self, can_id, data, extended, ts_monotonic=None, ts_real=None, canfd=False):
        self.id = can_id
        self.data = data
        self.extended = extended
        # None means "now"; 0.0 is a valid stamp (a simulated clock starting at zero).
        self.ts_monotonic = time.monotonic() if ts_monotonic is None else ts_monotonic
        self.ts_real = time.time() if ts_real is None else ts_real
        self.canfd = canfd
        if self.canfd:
            self.MAX_DATA_LENGTH = 64
        else:
            self.MAX_DATA_LENGTH = 8
        if isinstance(self.data, list):
            self.data = bytearray(self.data)

    def __str__(self):
        if sys.version_info[0] > 2:
            b2int = lambda x: x
        else:
            b2int = ord

        id_str = ('%s %0*x' % ('FD' if self.canfd else '',8 if self.extended else 3, self.id)).rjust(11)
        hex_data = ' '.join(['%02x' % b2int(x) for x in self.data]).ljust(3 * self.MAX_DATA_LENGTH)
        ascii_data = ''.join([(chr(x) if 32 <= x <= 126 else '.') for x in self.data])

        return "%12.6f %12.6f  %s  %s  '%s'" % \
               (self.ts_monotonic, self.ts_real, id_str, hex_data, ascii_data)

    def dlc_to_datalength(dlc):
        # Data Length Code      9  10  11  12  13  14  15
        # Number of data bytes 12  16  20  24  32  48  64
        if (dlc <= 8):
            return dlc
        elif (dlc == 9):
            return 12
        elif (dlc == 10):
            return 16
        elif (dlc == 11):
            return 20
        elif (dlc == 12):
            return 24
        elif (dlc == 13):
            return 32
        elif (dlc == 14):
            return 48
        return 64

    def datalength_to_dlc(data_length):
        if (data_length <= 8):
            return data_length
        elif (data_length <= 12):
            return 9
        elif (data_length <= 16):
            return 10
        elif (data_length <= 20):
            return 11
        elif (data_length <= 24):
            return 12
        elif (data_length <= 32):
            return 13
        elif (data_length <= 48):
            return 14
        return 15

    __repr__ = __str__


def frame_for_wire(frame, driver):
    """The frame a driver sends or logs: one longer than its format allows is refused, and a CAN FD
    frame whose length no DLC gives (9 bytes, say) is padded with zeros to the next one, as the
    kernel pads it.  Receivers (and the log reader) refuse both, so either would be lost after
    being reported sent; SocketCAN would send a classic one truncated (sfwa-dronecan).  So is an
    identifier outside its format (11 bits standard, 29 extended), which drivers would mask,
    reinterpret or drop."""
    limit = 0x1FFFFFFF if frame.extended else 0x7FF
    cid = frame.id
    if isinstance(cid, bool) or not isinstance(cid, int) or not 0 <= cid <= limit:
        raise DriverError('%s: CAN ID %r is not a %s identifier'
                          % (driver, cid, '29-bit extended' if frame.extended else '11-bit standard'))
    n = len(frame.data)
    if n > (64 if frame.canfd else 8):
        raise DriverError('%s: %d data bytes do not fit a %s frame' % (driver, n, 'CAN FD' if frame.canfd else 'classic'))
    wire = CANFrame.dlc_to_datalength(CANFrame.datalength_to_dlc(n))
    if wire == n:
        return frame
    return CANFrame(frame.id, bytearray(frame.data) + bytearray(wire - n), frame.extended,
                    ts_monotonic=frame.ts_monotonic, ts_real=frame.ts_real, canfd=frame.canfd)


def abandon(rx_queue):
    """Called in a driver's I/O process as it stops: nobody reads the frames still queued for the
    parent, and waiting for the queue's feeder thread to write them out would hold up the exit until
    close() gave up and killed the process (sfwa-dronecan)."""
    cancel = getattr(rx_queue, 'cancel_join_thread', None)
    if cancel is not None:
        cancel()


def tx_wait_fd(tx_queue):
    '''fd that becomes readable when a frame is queued for transmit.

    Returns None where it cannot be used, in which case the IO loop
    falls back to waiting on the link alone. select() on Windows only
    accepts sockets, so the link and the queue cannot be waited on
    together there.'''
    if sys.platform.startswith('win'):
        return None
    try:
        return tx_queue._reader.fileno()
    except Exception:
        return None


def report_io_open(status, error=None):
    """Called in a driver's I/O process once its first connection is made (error None) or has
    failed (error: the reason): the parent's constructor waits for it (await_io_open)."""
    if status is not None:
        try:
            status.put_nowait((error is None, None if error is None else str(error)))
        except queue.Full:
            pass                        # reported already


def await_io_open(driver, name, status, timeout):
    """Waits in the parent for an I/O process's report_io_open(), so that a driver is returned only
    once its link is open (and, for MAVCAN, known to be a live link or a log): a frame sent before
    then could be queued and reported sent, then lost when the first connection fails or turns out
    to be a log (sfwa-dronecan). Raises DriverError, after stopping the process, when it fails,
    exits without reporting, or does not report within `timeout` seconds."""
    deadline = time.monotonic() + timeout
    while True:
        try:
            ok, reason = status.get(timeout=0.05)
            break
        except queue.Empty:
            pass
        if not driver.proc.is_alive():
            try:
                ok, reason = status.get(timeout=0.2)        # reported just before it exited
            except queue.Empty:
                ok, reason = False, 'the I/O process exited (exit code %s)' % driver.proc.exitcode
            break
        if time.monotonic() >= deadline:
            ok, reason = False, 'not open after %g s' % timeout
            break
    if not ok:
        driver.close()
        raise DriverError('%s: cannot open %s: %s' % (name, driver.url, reason))


class AbstractDriver(object):
    FRAME_DIRECTION_INCOMING = 'rx'
    FRAME_DIRECTION_OUTGOING = 'tx'
    readonly = False        # a log played back: sends raise DriverError, and Node sends no NodeStatus

    class HookRemover:
        def __init__(self, remover):
            self.remove = remover

    def __init__(self):
        self._io_hooks = []

    def add_io_hook(self, hook):
        """
        Args:
            hook:   This hook will be invoked for every incoming and outgoing CAN frame.
                    Hook arguments: (direction, frame)
                    See FRAME_DIRECTION_*, CANFrame.
        """
        def proxy(*args):
            hook(*args)

        self._io_hooks.append(proxy)

        return self.HookRemover(lambda: self._io_hooks.remove(proxy))

    def _call_io_hooks(self, direction, frame):
        for h in list(self._io_hooks):      # a snapshot: a hook removing itself does not hide the next
            try:
                h(direction, frame)
            except Exception as ex:
                logger.error('Uncaught exception from CAN IO hook: %r', ex, exc_info=True)

    def _tx_hook(self, frame):
        self._call_io_hooks(self.FRAME_DIRECTION_OUTGOING, frame)

    def _rx_hook(self, frame):
        self._call_io_hooks(self.FRAME_DIRECTION_INCOMING, frame)

    def set_filter_list(self, ids):
        '''set list of message IDs to accept, sent to the remote capture node with mavcan'''
        pass

    def get_filter_list(self, ids):
        '''get list of message IDs to accept, None means accept all'''
        return None
    
    def set_bus(self, busnum):
        '''set the remote bus number to attach to'''
        pass

    def get_bus(self):
        '''get the remote bus number we are attached to'''
        return None

    def get_filter_list(self):
        '''get the current filter list'''
        return None
    
    def set_bus(self, busnum):
        '''set the remote bus number to attach to'''
        pass

    def set_signing_passphrase(self, passphrase):
        '''set MAVLink2 signing passphrase'''
        pass

    def stream_progress(self):
        '''stream progress of the current stream'''
        pass

    def end_of_stream(self):
        '''end of stream'''
        pass

    def send(self, message_id, message, extended=False, canfd=False):
        self.send_frame(CANFrame(message_id, message, extended, canfd=canfd))
