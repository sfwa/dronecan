#
# Copyright (C) 2023 DroneCAN Development Team  <dronecan.org>
#
# This software is distributed under the terms of the MIT License.
#
'''
 driver for CAN over UDP multicast

 multicast address is 239.65.82.B, last octet is logical bus number
 UDP port number is 57732

 packet format is

   - MAGIC 0x2934 16 bit
   - 16 bit CRC CRC-16-CCITT (over all bytes after CRC)
   - 16 bit flags
   - 32 bit message ID
   - data[]

 all data is little endian

 standard URLs
   mcast:  -> first bus
   mcast:0  -> first bus
   mcast:1  -> 2nd bus
'''

MCAST_ADDRESS_BASE = "239.65.82"
MCAST_PORT = 57732
MCAST_MAGIC = 0x2934
MCAST_FLAG_CANFD = 0x0001
MCAST_MAX_PKT_LEN = 74 # 64 byte data + 10 byte header

import os
import sys
import time
import signal
import multiprocessing
import socket
import struct
import errno
import select
import dronecan.dsdl.common as common
from logging import getLogger
from .common import DriverError, CANFrame, AbstractDriver, RxOverflow, TxQueueFullError, frame_for_wire, \
    report_io_open, await_io_open, tx_wait_fd, abandon

try:
    import queue
except ImportError:
    # noinspection PyPep8Naming,PyUnresolvedReferences
    import Queue as queue

if 'darwin' in sys.platform:
    RX_QUEUE_SIZE = 32767   # http://stackoverflow.com/questions/5900985/multiprocessing-queue-maxsize-limit-is-32767
else:
    RX_QUEUE_SIZE = 1000000
TX_QUEUE_SIZE = 1000

logger = getLogger(__name__)

RUNNING_ON_WINDOWS = False
try:
    # noinspection PyUnresolvedReferences
    sys.getwindowsversion()
    RUNNING_ON_WINDOWS = True
except Exception:
    pass

def parent_process_alive(parent_pid):
    '''check if the process that spawned us is still alive.

    We can't compare os.getppid() to parent_pid: under the 'forkserver'
    start method (the default on Linux from Python 3.14) the IO process is
    forked from the fork-server, so getppid() returns the fork-server's pid,
    not the parent's. Check the recorded parent pid directly instead.'''
    if RUNNING_ON_WINDOWS:
        return True             # os.kill(pid, 0) is unreliable on Windows
    try:
        os.kill(parent_pid, 0)
    except OSError:
        return False
    return True


def io_process(url, tx_queue, rx_queue, exit_queue, parent_pid, opened=None):
    # leave Ctrl-C (SIGINT) handling to the parent process; this daemon
    # child is torn down when the parent exits
    signal.signal(signal.SIGINT, signal.SIG_IGN)

    def should_exit():
        '''return True when the parent has asked us to quit or has died'''
        if not exit_queue.empty() and exit_queue.get() == "QUIT":
            return True
        return not parent_process_alive(parent_pid)

    port = None
    port_out = None
    myself = None          # (address, port) our packets come from: loopback copies are dropped
    need_connect = True
    pending = None         # (packet, attempts): a frame whose send failed, sent again after reconnecting
    connected_once = False # later connection failures are retried; the first is reported
    reconnect_failing = False
    overflow = RxOverflow('mcast')
    tx_fd = tx_wait_fd(tx_queue)

    def connect():
        nonlocal port, port_out, myself
        # A reconnect replaces both sockets: close the old ones, and forget the old sending port
        # so the self-packet filter follows the new one.
        for old in (port, port_out):
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
        port = port_out = None
        myself = None

        a = url.split(':')
        # acceptable URL forms
        # mcast:  -> DEFAULT_MCAST_ADDRESS
        mcast_port = MCAST_PORT
        mcast_bus = 0
        if len(a) == 1 and len(a[0]) > 0:
            mcast_bus = int(a[0])
        mcast_ip = MCAST_ADDRESS_BASE + ".%u" % mcast_bus

        port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        if port is None:
            raise DriverError('unable to connect to %s' % url)
        port.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if RUNNING_ON_WINDOWS:
            port.bind(('0.0.0.0', mcast_port))
        else:
            port.bind((mcast_ip, mcast_port))
        # sfwa-dronecan: like ArduPilot SITL, SITL_MULTICAST_IF_ADDR pins the interface (needed
        # on macOS, where loopback multicast is not on the default interface).
        if_addr = os.environ.get('SITL_MULTICAST_IF_ADDR') or None
        if if_addr:
            mreq = struct.pack("4s4s", socket.inet_aton(mcast_ip), socket.inet_aton(if_addr))
        else:
            mreq = struct.pack("4sl", socket.inet_aton(mcast_ip), socket.INADDR_ANY)
        port.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        port.setblocking(0)

        port_out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if port_out is None:
            raise DriverError('unable to connect to %s' % url)
        port_out.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if if_addr:
            port_out.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(if_addr))
            port_out.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        port_out.setblocking(0)
        port_out.connect((mcast_ip, mcast_port))
        try:
            myself = port_out.getsockname()[:2]   # bound by connect(): filter our own packets now
        except OSError:
            myself = None


    while True:
        if should_exit():
            abandon(rx_queue)
            if port is not None:
                port.close()
            if port_out is not None:
                port_out.close()
            return
        if need_connect:
            if connected_once:
                time.sleep(0.1)     # paces reconnects; the first connection is made at once
            need_connect = False
            try:
                connect()
            except Exception as ex:
                if not connected_once:
                    report_io_open(opened, ex)
                    raise           # the first connection: a bad URL or interface is reported
                # A reconnect while the interface is down: keep trying, and keep the pending
                # frame, rather than end the I/O process for good (sfwa-dronecan).
                if not reconnect_failing:
                    logger.warning('mcast: reconnect failed (%s); retrying', ex)
                reconnect_failing = True
                need_connect = True
                continue
            if not connected_once:
                report_io_open(opened)          # the constructor returns now
            connected_once = True
            reconnect_failing = False
            continue

        while pending is not None or not tx_queue.empty():
            if pending is not None:
                pkt, attempts = pending
                pending = None
            else:
                frame = tx_queue.get()
                message_id = frame.id
                if frame.extended:
                    message_id |= 1<<31
                flags = MCAST_FLAG_CANFD if frame.canfd else 0
                body = struct.pack("<HI", flags, message_id) + frame.data
                hdr = struct.pack("<HH", MCAST_MAGIC, common.crc16_from_bytes(body))
                pkt = hdr + body
                attempts = 0

            try:
                port_out.send(pkt)
            except Exception as ex:
                # The socket or interface failed. The frame is already off the queue and the
                # transmit hook has reported it sent, so keep it and send it again once
                # reconnected rather than lose it (and with it the rest of its transfer). A frame
                # that fails on a fresh connection too is dropped, so one bad packet cannot stall
                # the queue.
                if attempts == 0:
                    logger.warning('mcast: send failed (%s); reconnecting', ex)
                    pending = (pkt, 1)
                else:
                    logger.warning('mcast: frame not sent after reconnecting: %s', ex)
                need_connect = True
                break
        if need_connect:
            continue

        try:
            # The transmit queue too, so a frame queued now goes out now, not when this wait ends
            # (as in the mavcan driver).
            select.select([port.fileno()] if tx_fd is None else [port.fileno(), tx_fd], [], [], 0.01)
        except Exception as ex:
            need_connect = True
            pass

        try:
            data, new_addr = port.recvfrom(MCAST_MAX_PKT_LEN)
            if myself is None:
                try:
                    myself = port_out.getsockname()[:2]
                except Exception:
                    pass
        except socket.error as e:
            if e.errno in [ errno.EAGAIN, errno.EWOULDBLOCK, errno.ECONNREFUSED ]:
                continue
            need_connect = True
            continue
        if myself is not None and tuple(new_addr[:2]) == tuple(myself):
            # data from ourselves, discard (address and port: another host may use the same port)
            continue

        if len(data) < 10:
            continue
        magic, crc16, flags, message_id = struct.unpack("<HHHI", data[:10])
        if magic != MCAST_MAGIC:
            continue
        if crc16 != common.crc16_from_bytes(data[4:]):
            continue

        is_extended = (message_id & (1<<31)) != 0
        is_canfd = flags & MCAST_FLAG_CANFD != 0
        if len(data) - 10 > (64 if is_canfd else 8):
            continue        # more data than the frame format carries: not a frame of that format
        if message_id & 0x60000000 or (not is_extended and (message_id & 0x1FFFFFFF) > 0x7FF):
            continue        # RTR or error flag (bits 30, 29), or a standard ID past 11 bits: not a frame to deliver
        canid = message_id & 0x1FFFFFFF
        frame = CANFrame(canid, data[10:], is_extended, canfd=is_canfd)
        overflow.put(rx_queue, frame)      # a full queue drops the frame; the process keeps running


# UDP multicast CAN driver
#
class mcast(AbstractDriver):
    """
    Driver for multicast UDP CAN
    """

    def __init__(self, url, **kwargs):
        super(mcast, self).__init__()

        self.url = url
        self.rx_queue = multiprocessing.Queue(maxsize=RX_QUEUE_SIZE)
        self.tx_queue = multiprocessing.Queue(maxsize=TX_QUEUE_SIZE)
        self.exit_queue = multiprocessing.Queue(maxsize=1)
        opened = multiprocessing.Queue(maxsize=1)

        self.proc = multiprocessing.Process(target=io_process, name='mcast_io_process',
                                            args=(url, self.tx_queue, self.rx_queue,
                                                  self.exit_queue, os.getpid(), opened))
        self.proc.daemon = True
        self.proc.start()
        # Returned only once the sockets are open: a bad URL or interface raises here, instead of
        # taking frames that are lost when the worker exits (sfwa-dronecan).
        await_io_open(self, 'mcast', opened, self.OPEN_TIMEOUT)

    OPEN_TIMEOUT = 10.0     # s the constructor waits for the I/O process to open the sockets
    proc = None             # until the worker starts: close() (and __del__) after a refused constructor
    CLOSE_TIMEOUT = 2.0     # s close() waits for the I/O process

    def close(self):
        if self.proc is None:
            return
        if self.proc.is_alive():
            try:
                self.exit_queue.put_nowait("QUIT")
            except queue.Full:
                pass                           # asked already
            # Bounded, as for MAVCAN: a worker stuck in a socket call is terminated (sfwa-dronecan).
            self.proc.join(self.CLOSE_TIMEOUT)
            if self.proc.is_alive():
                logger.warning('mcast: the I/O process did not stop; terminating it')
                self.proc.terminate()
                self.proc.join(self.CLOSE_TIMEOUT)
        # The worker is gone, however it stopped (it takes QUIT before draining the queue): frames
        # still queued have no reader, and the queue's feeder thread, blocked on a full pipe, would
        # hold up the interpreter's exit (sfwa-dronecan).
        cancel = getattr(self.tx_queue, 'cancel_join_thread', None)
        if cancel is not None:
            cancel()

    def __del__(self):
        self.close()

    def receive(self, timeout=None):
        # Block on the queue (no timeout: until a frame arrives) rather than poll it.
        while True:
            try:
                if timeout is None:
                    frame = self.rx_queue.get(timeout=1.0)
                elif timeout <= 0:
                    # Only what is ready: a wait of even 1 ms lets the next frame of a busy bus in,
                    # and node.spin(0) then never returns (sfwa-dronecan).
                    frame = self.rx_queue.get_nowait()
                else:
                    frame = self.rx_queue.get(timeout=max(timeout, 0.001))
            except queue.Empty:
                if self.proc is not None and not self.proc.is_alive():
                    # The I/O process has exited (it could not open the link, say): report it
                    # instead of waiting for frames that cannot come.
                    raise DriverError('mcast: the I/O process has exited (exit code %s)' % self.proc.exitcode)
                if timeout is None:
                    continue
                return None
            if frame is not None:
                self._rx_hook(frame)
                return frame

    def send_frame(self, frame):
        if self.proc is not None and not self.proc.is_alive():
            # The I/O process has exited: a frame queued now would never go out, yet be reported sent.
            raise DriverError('mcast: the I/O process has exited (exit code %s)' % self.proc.exitcode)
        wire = frame_for_wire(frame, 'mcast')
        try:
            self.tx_queue.put_nowait(wire)
        except queue.Full:
            raise TxQueueFullError()       # retryable, as with the other drivers; not reported sent
        self._tx_hook(frame)
