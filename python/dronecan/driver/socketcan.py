#
# Copyright (C) 2014-2016  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

from __future__ import division, absolute_import, print_function, unicode_literals
import os
import errno
import fcntl
import socket
import struct
import select
import time
import threading
from logging import getLogger

from .common import DriverError, TxQueueFullError, CANFrame, AbstractDriver, frame_for_wire
from .timestamp_estimator import TimestampEstimator

try:
    import queue
except ImportError:
    # noinspection PyPep8Naming,PyUnresolvedReferences
    import Queue as queue

logger = getLogger(__name__)

# from linux/can.h
CAN_RAW = 1

# from linux/socket.h
AF_CAN = 29

from socket import SOL_SOCKET

SOL_CAN_BASE = 100
SOL_CAN_RAW = SOL_CAN_BASE + CAN_RAW
CAN_RAW_FILTER = 1                      # set 0 .. n can_filter(s)
CAN_RAW_ERR_FILTER = 2                  # set filter for error frames
CAN_RAW_LOOPBACK = 3                    # local loopback (default:on)
CAN_RAW_RECV_OWN_MSGS = 4               # receive my own msgs (default:off)
CAN_RAW_FD_FRAMES = 5                   # allow CAN FD frames (default:off)


# Python 3.3+'s socket module has support for SocketCAN when running on Linux. Use that if possible.
# noinspection PyBroadException
try:
    # noinspection PyStatementEffect
    socket.CAN_RAW

    def get_socket(ifname):
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            s.bind((ifname, ))
            s.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
        except BaseException:
            s.close()                         # closed now, not when collected
            raise
        return s

    NATIVE_SOCKETCAN = True
except Exception:
    NATIVE_SOCKETCAN = False

    import ctypes
    import ctypes.util

    libc = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
    libc.if_nametoindex.argtypes = [ctypes.c_char_p]      # a C string, not a Python str
    libc.if_nametoindex.restype = ctypes.c_uint

    # noinspection PyPep8Naming
    class sockaddr_can(ctypes.Structure):
        """
        typedef __u32 canid_t;
        struct sockaddr_can {
            sa_family_t can_family;
            int         can_ifindex;
            union {
                struct { canid_t rx_id, tx_id; } tp;
            } can_addr;
        };
        """
        _fields_ = [
            ("can_family", ctypes.c_uint16),
            ("can_ifindex", ctypes.c_int),
            ("can_addr_tp_rx_id", ctypes.c_uint32),
            ("can_addr_tp_tx_id", ctypes.c_uint32)
        ]

    # noinspection PyPep8Naming
    class can_frame(ctypes.Structure):
        """
        typedef __u32 canid_t;
        struct can_frame {
            canid_t can_id;
            __u8    can_dlc;
            __u8    data[8] __attribute__((aligned(8)));
        };
        """
        _fields_ = [
            ("can_id", ctypes.c_uint32),
            ("can_dlc", ctypes.c_uint8),
            ("_pad", ctypes.c_ubyte * 3),
            ("data", ctypes.c_uint8 * 8)
        ]

    # noinspection PyPep8Naming
    class canfd_frame(ctypes.Structure):
        """
            struct canfd_frame {
            canid_t can_id;  /* 32 bit CAN_ID + EFF/RTR/ERR flags */
            __u8    len;     /* frame payload length in byte (0 .. 64) */
            __u8    flags;   /* additional flags for CAN FD */
            __u8    __res0;  /* reserved / padding */
            __u8    __res1;  /* reserved / padding */
            __u8    data[64] __attribute__((aligned(8)));
        };
        """
        _fields_ = [
            ("can_id", ctypes.c_uint32),
            ("len", ctypes.c_uint8),
            ("flags", ctypes.c_uint8),
            ("__res0", ctypes.c_uint8),
            ("__res1", ctypes.c_uint8),
            ("data", ctypes.c_uint8 * 64)
        ]

    class CANSocket(object):
        def __init__(self, fd):
            if fd < 0:
                raise DriverError('Invalid socket fd')
            self.fd = fd

        @staticmethod
        def _checked(result):
            # libc reports failure as -1 and errno, where socket methods raise OSError.
            if result < 0:
                err = ctypes.get_errno()
                raise OSError(err, os.strerror(err))
            return result

        def recv(self, bufsize):
            buf = ctypes.create_string_buffer(bufsize)
            nbytes = self._checked(libc.read(self.fd, ctypes.byref(buf), bufsize))
            return buf[0:nbytes]

        def send(self, data, canfd=None):
            # Same call as socket.send(data): the packed length says which frame it is.
            if canfd is None:
                canfd = len(data) > ctypes.sizeof(can_frame)
            if canfd:
                frame = canfd_frame()
            else:
                frame = can_frame()
            ctypes.memmove(ctypes.byref(frame), data, min(len(data), ctypes.sizeof(frame)))
            return self._checked(libc.write(self.fd, ctypes.byref(frame), ctypes.sizeof(frame)))

        def fileno(self):
            return self.fd

        def close(self):
            # Once: after the first close the number is free, and may already be another socket's
            # or file's (sfwa-dronecan). Later reads and writes fail with EBADF, as on a closed socket.
            fd, self.fd = self.fd, -1
            if fd >= 0:
                libc.close(fd)

    def get_socket(ifname):
        socket_fd = libc.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW)      # the protocol is CAN_RAW
        if socket_fd < 0:
            raise DriverError('Could not open socket [errno %s]' % ctypes.get_errno())
        # CAN FD frames are a socket option; a kernel without CAN FD keeps classic frames.
        enable = ctypes.c_int(1)
        libc.setsockopt(socket_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, ctypes.byref(enable), ctypes.sizeof(enable))

        try:
            libc.fcntl(socket_fd, fcntl.F_SETFL, os.O_NONBLOCK)

            name = ifname.encode() if isinstance(ifname, str) else bytes(ifname)
            ifidx = libc.if_nametoindex(name)
            if ifidx == 0:                    # 0 is the failure value (errno says why)
                raise DriverError('Could not determine iface index for %r [errno %s]' % (ifname, ctypes.get_errno()))

            addr = sockaddr_can(AF_CAN, ifidx)
            error = libc.bind(socket_fd, ctypes.byref(addr), ctypes.sizeof(addr))
            if error != 0:
                raise DriverError('Could not bind socket [errno %s]' % ctypes.get_errno())
        except BaseException:
            libc.close(socket_fd)             # no descriptor left behind by a failed open
            raise

        return CANSocket(socket_fd)


# from linux/can.h
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CANFD_BRS = 0x01            # bit rate switch: send the data phase at the data bit rate

SO_TIMESTAMP = 29


class SocketCAN(AbstractDriver):
    FRAME_FORMAT = '=IB3x8s'
    FDFRAME_FORMAT = '=IBB2x64s'
    FDFRAME_SIZE = 72
    FRAME_SIZE = 16
    TIMEVAL_FORMAT = '@LL'
    TX_QUEUE_SIZE = 1000
    CLOSE_TIMEOUT = 1.0     # s close() waits for queued frames to go out
    CLOSE_JOIN_MARGIN = 0.5 # s more for the writer to notice the deadline

    def __init__(self, interface, **_extras):
        """bitrate_switch=True sends CAN FD frames with BRS set (the data phase at the data bit
        rate). It is off by default: a frame without BRS works on any CAN FD bus, one with it only
        where a data bit rate is configured, and CANFrame.canfd chooses only the frame format."""
        super(SocketCAN, self).__init__()
        self._fd_flags = CANFD_BRS if _extras.get('bitrate_switch') else 0

        self.socket = get_socket(interface)
        try:
            # Configured before the writer starts: a failure here (timestamping refused, say)
            # closes the socket and leaves no thread behind (sfwa-dronecan).
            if NATIVE_SOCKETCAN:
                self.socket.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMP, 1)
                self.socket.setsockopt(SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
            self._poll_rx = select.poll()
            self._poll_rx.register(self.socket.fileno(), select.POLLIN | select.POLLPRI | select.POLLERR)
        except BaseException:
            self.socket.close()
            raise

        self._writer_thread_should_stop = False
        self._close_deadline = None
        self._write_queue = queue.Queue(self.TX_QUEUE_SIZE)
        self._write_feedback_queue = queue.Queue()

        self._writer_thread = threading.Thread(target=self._writer_thread_loop, name='socketcan_writer')
        self._writer_thread.daemon = True
        self._writer_thread.start()

        ppm = lambda x: x / 1e6
        milliseconds = lambda x: x * 1e-3

        # We're using this thing to estimate the difference between monotonic and real clocks
        # See http://stackoverflow.com/questions/35426864 (at the time of writing the question was unanswered)
        self._mono_to_real_estimator = TimestampEstimator(max_rate_error=ppm(100),
                                                          fixed_delay=milliseconds(0.001),
                                                          max_phase_error_to_resync=milliseconds(50))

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
                        message_id = frame.id | (CAN_EFF_FLAG if frame.extended else 0)
                        if frame.canfd:
                            message_pad = bytes(frame.data) + bytes(b'\x00' * (64 - len(frame.data)))
                            raw_message = struct.pack(self.FDFRAME_FORMAT, message_id, len(frame.data),
                                                      self._fd_flags, message_pad)
                        else:
                            message_pad = bytes(frame.data) + b'\x00' * (8 - len(frame.data))
                            raw_message = struct.pack(self.FRAME_FORMAT, message_id, len(frame.data), message_pad)

                        self.socket.send(raw_message)

                        frame.ts_monotonic = time.monotonic()
                        frame.ts_real = time.time()
                        self._write_feedback_queue.put(frame)
                    except OSError as ex:
                        if ex.errno == errno.ENOBUFS and not self._past_close_deadline():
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
                raise DriverError('Unexpected item in write feedback queue: %r' % item)

    def close(self):
        self._close_deadline = time.monotonic() + self.CLOSE_TIMEOUT
        self._writer_thread_should_stop = True
        # Sends what send_frame() queued first; a send blocked in the kernel is cut short by
        # closing the socket, not waited for (sfwa-dronecan).
        self._writer_thread.join(self.CLOSE_TIMEOUT + self.CLOSE_JOIN_MARGIN)
        if self._writer_thread.is_alive():
            logger.warning('SocketCAN: a send did not complete by close')
        unsent = self._write_queue.qsize()
        self.socket.close()
        try:
            self._check_write_feedback()          # the last sends' outgoing hooks run before close returns
        except Exception:
            logger.warning('socketcan: a send failed before close', exc_info=True)
        if unsent:
            logger.warning('socketcan: %d queued frames were not sent before close', unsent)

    def receive(self, timeout=None):
        self._check_write_feedback()

        timeout = -1 if timeout is None else (timeout * 1000)

        if self._poll_rx.poll(timeout):
            ts_real = None
            ts_mono = None

            if NATIVE_SOCKETCAN:
                # Reading the frame together with timestamps in the ancillary data structures
                ancillary_len = 128   # Arbitrary value, must be large enough to accommodate all ancillary data
                packet_raw, ancdata, _flags, _addr = self.socket.recvmsg(self.FDFRAME_SIZE,
                                                                         socket.CMSG_SPACE(ancillary_len))

                # Parsing the timestamps
                for cmsg_level, cmsg_type, cmsg_data in ancdata:
                        if cmsg_level == socket.SOL_SOCKET and cmsg_type == SO_TIMESTAMP:
                            sec, usec = struct.unpack(self.TIMEVAL_FORMAT, cmsg_data)
                            ts_real = sec + usec * 1e-6
            else:
                packet_raw = self.socket.recv(self.FDFRAME_SIZE)

            # Parsing the frame
            canfd = False
            if len(packet_raw) <= self.FRAME_SIZE:
                can_id, can_len, can_data = struct.unpack(self.FRAME_FORMAT, packet_raw)
            else:
                can_id, can_len, _, can_data = struct.unpack(self.FDFRAME_FORMAT, packet_raw)
                canfd = True

            # TODO: receive timestamps directly from hardware
            # TODO: ...or at least obtain timestamps from the socket layer in local monotonic domain
            if ts_real and not ts_mono:
                ts_mono = self._convert_real_to_monotonic(ts_real)

            if can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG):
                return None         # a remote or error frame carries no DroneCAN data (sfwa-dronecan)
            frame = CANFrame(can_id & CAN_EFF_MASK, can_data[0:can_len], bool(can_id & CAN_EFF_FLAG),
                             ts_monotonic=ts_mono, ts_real=ts_real, canfd=canfd)
            self._rx_hook(frame)
            return frame

    def send_frame(self, frame):
        if self._writer_thread_should_stop:
            # No writer is left to send it: refused rather than queued and lost (sfwa-dronecan).
            raise DriverError('SocketCAN: the driver is closed')
        frame = frame_for_wire(frame, 'socketcan')   # a classic frame over 8 bytes would go out cut short
        self._check_write_feedback()
        try:
            self._write_queue.put_nowait(frame)
        except queue.Full:
            raise TxQueueFullError()
