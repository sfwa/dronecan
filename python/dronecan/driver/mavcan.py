#
# Copyright (C) 2022 DroneCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
'''
 driver for CAN over MAVLink, using MAV_CMD_CAN_FORWARD and CAN_FRAME messages
'''

import os
import sys
import time
import select
import signal
import multiprocessing
from logging import getLogger
from .common import DriverError, CANFrame, AbstractDriver, RxOverflow, TxQueueFullError, frame_for_wire, \
    report_io_open, await_io_open
from pymavlink import mavutil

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
CAN_TYPES = ['CAN_FRAME', 'CANFD_FRAME']

logger = getLogger(__name__)
kill_process = False


def parent_process_alive(parent_pid):
    '''check if the process that spawned us is still alive.

    We can't compare os.getppid() to parent_pid: under the 'forkserver'
    start method (the default on Linux from Python 3.14) the IO process is
    forked from the fork-server, so getppid() returns the fork-server's pid,
    not the bridge's. Check the recorded parent pid directly instead.'''
    if sys.platform.startswith('win'):
        return True             # os.kill(pid, 0) is unreliable on Windows
    try:
        os.kill(parent_pid, 0)
    except OSError:
        return False
    return True


class ControlMessage(object):
    def __init__(self, command, data):
        self.command = command
        self.data = data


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

def io_process(url, bus, target_system, baudrate, tx_queue, rx_queue, exit_queue, parent_pid, readonly_flag=None,
               opened=None):
    # leave Ctrl-C (SIGINT) handling to the parent process; this daemon
    # child is torn down when the parent exits
    signal.signal(signal.SIGINT, signal.SIG_IGN)

    os.environ['MAVLINK20'] = '1'

    target_component = 0
    last_enable = time.time()
    conn = None
    filter_list = None
    signing_key = None
    last_loss_print_t = time.time()
    exit_proc = False
    readonly = False
    dropped_readonly = False
    overflow = RxOverflow('mavcan')

    def close_quietly(c):
        if c is None:                     # a reconnect that never succeeded
            return
        try:
            c.close()
        except Exception:
            pass

    def connect():
        nonlocal conn, baudrate, readonly
        if conn is not None:              # the failed link's descriptor is not kept (sfwa-dronecan)
            close_quietly(conn)
            conn = None
        new = mavutil.mavlink_connection(url, baud=baudrate, source_system=250,
                                         source_component=mavutil.mavlink.MAV_COMP_ID_MAVCAN,
                                         dialect='ardupilotmega')
        if new is None:
            raise DriverError('unable to connect to %s' % url)
        nonlocal signing_key
        if signing_key is not None:
            try:
                new.setup_signing(signing_key, sign_outgoing=True)
            except BaseException:
                close_quietly(new)        # a half-set-up link is closed, not leaked
                raise
        conn = new
        readonly = isinstance(conn, mavutil.mavlogfile)
        if readonly_flag is not None:
            readonly_flag.value = 1 if readonly else 0   # the parent refuses sends from now on

    def reconnect():
        nonlocal exit_proc
        while True and not exit_proc:
            if (not exit_queue.empty() and exit_queue.get() == "QUIT"):
                exit_proc = True
                return
            if not parent_process_alive(parent_pid):
                # The parent died without asking us to quit: stop rather than reopen the link once a
                # second for ever as an orphan (sfwa-dronecan).
                exit_proc = True
                return
            try:
                time.sleep(1)
                logger.info('reconnecting to %s' % url)
                connect()
                return
            except Exception:
                continue

    def enable_can_forward():
        '''re-enable CAN forwarding. Called at 1Hz'''
        if readonly:
            return
        nonlocal last_enable, bus, target_system
        last_enable = time.time()
        conn.mav.command_long_send(
            target_system,
            target_component,
            mavutil.mavlink.MAV_CMD_CAN_FORWARD,
            0,
            bus+1,
            0,
            0,
            0,
            0,
            0,
            0)
        if filter_list is not None:
            ids = sorted(filter_list[:16])
            num_ids = len(ids)
            if len(ids) < 16:
                ids += [0]*(16-num_ids)
            try:
                conn.mav.can_filter_modify_send(
                    target_system,
                    target_component,
                    bus+1,
                    mavutil.mavlink.CAN_FILTER_REPLACE,
                    num_ids,
                    ids)
            except Exception as ex:
                print(ex)

    def refresh_can_forward():
        '''enable_can_forward(), reconnecting when the link has failed: an idle link that dies
        recovers as a failed send or receive does, instead of ending the I/O process (sfwa-dronecan)'''
        try:
            enable_can_forward()
        except Exception as ex:
            logger.warning('mavcan: CAN forwarding request failed (%s); reconnecting', ex)
            reconnect()

    def handle_control_message(m):
        '''handle a ControlMessage'''
        if m.command == "BusNum":
            nonlocal bus
            bus = int(m.data)
        elif m.command == "FilterList":
            nonlocal filter_list
            filter_list = m.data
        elif m.command == "SigningKey":
            nonlocal signing_key
            signing_key = m.data
            conn.setup_signing(signing_key, sign_outgoing=True)

    try:
        connect()
    except Exception as ex:
        report_io_open(opened, ex)
        raise
    report_io_open(opened)          # the link is open and its kind (log or live) is known
    refresh_can_forward()

    tx_fd = tx_wait_fd(tx_queue)

    def wait_set():
        '''fds to wait on, or None to fall back to a blocking receive.
        Recomputed each pass because reconnect() replaces conn.'''
        if tx_fd is None or conn.fd is None:
            return None
        return [conn.fd, tx_fd]

    while True:
        if (not exit_queue.empty() and exit_queue.get() == "QUIT") or exit_proc:
            close_quietly(conn)
            return
        if not parent_process_alive(parent_pid):
            # ensure we die when parent dies
            close_quietly(conn)
            return
        while not tx_queue.empty():
            if (not exit_queue.empty() and exit_queue.get() == "QUIT") or exit_proc:
                close_quietly(conn)
                return
            frame = tx_queue.get()
            if isinstance(frame, ControlMessage):
                # Settings apply to a log too: its records are filtered by the bus (sfwa-dronecan).
                handle_control_message(frame)
                continue
            if readonly:
                if not dropped_readonly:
                    logger.warning('mavcan: %s is a read-only log; queued frames are dropped', url)
                    dropped_readonly = True
                continue
            message_id = frame.id
            if frame.extended:
                message_id |= 1<<31
            message = frame.data
            mlen = len(message)
            if mlen < frame.MAX_DATA_LENGTH:
                message += bytearray([0]*(frame.MAX_DATA_LENGTH-mlen))
            # A failed send (the serial port or socket went away) reconnects as a failed receive
            # does and sends the frame again, rather than dropping it unnoticed and carrying on
            # with a dead connection.
            for attempt in (1, 2):
                try:
                    send = conn.mav.canfd_frame_send if frame.canfd else conn.mav.can_frame_send
                    send(target_system, target_component, bus, mlen, message_id, message)
                    break
                except Exception as ex:
                    if attempt == 2:
                        logger.warning('mavcan: frame %08X not sent after reconnecting: %s', frame.id, ex)
                        break
                    logger.warning('mavcan: send failed (%s); reconnecting', ex)
                    reconnect()
                    if exit_proc:
                        break
            if exit_proc:                      # asked to quit while reconnecting
                close_quietly(conn)
                return
            if time.time() - last_enable > 1:
                refresh_can_forward()
                if exit_proc:                  # asked to quit while reconnecting
                    close_quietly(conn)
                    return

        wait_fds = wait_set()
        try:
            if wait_fds is None:
                m = conn.recv_match(type=CAN_TYPES, blocking=True, timeout=0.005)
            else:
                # Wait on the link and the transmit queue together. A
                # blocking receive here would hold a frame queued just
                # after the drain above until the receive times out,
                # putting milliseconds of latency on every frame we
                # send. Take anything already parsed first, since the
                # link fd is not readable while a decoded message sits
                # in the connection's own buffer.
                m = conn.recv_match(type=CAN_TYPES, blocking=False)
                if m is None:
                    select.select(wait_fds, [], [], 0.005)
                    m = conn.recv_match(type=CAN_TYPES, blocking=False)
        except Exception as ex:
            reconnect()
            continue
        now = time.time()
        if m is None:
            if now - last_enable > 1:
                refresh_can_forward()
                if exit_proc:                  # asked to quit while reconnecting
                    close_quietly(conn)
                    return
            if now - last_loss_print_t > 5:
                last_loss_print_t = now
                print("MAVLink packet loss %.2f%%" % conn.packet_loss())
            continue
        if target_system == 0:
            target_system = m.get_srcSystem()
        if m.get_srcSystem() != target_system or m.bus != bus:
            # Another vehicle on the link (or in the log), or another of its CAN buses: not this
            # driver's bus (sfwa-dronecan).
            continue
        is_extended = (m.id & (1<<31)) != 0
        is_canfd = m.get_type() == 'CANFD_FRAME'
        if m.id & 0x60000000 or (not is_extended and (m.id & 0x1FFFFFFF) > 0x7FF):
            continue        # RTR or error flag (bits 30, 29), or a standard ID past 11 bits: not a frame to deliver
        if not 0 <= m.len <= (64 if is_canfd else 8):
            continue        # longer than its format: clipping it would deliver another frame
        canid = m.id & 0x1FFFFFFF
        frame = CANFrame(canid, m.data[:m.len], is_extended, canfd=is_canfd)
        overflow.put(rx_queue, frame)      # a full queue drops the frame; the process keeps running


# MAVLink CAN driver
#
class MAVCAN(AbstractDriver):
    """
    Driver for MAVLink CAN bus adapters, using CAN_FRAME MAVLink packets
    """

    OPEN_TIMEOUT = 10.0     # s the constructor waits for the I/O process to open the link
    proc = None             # until the worker starts: close() (and __del__) after a refused constructor
    CLOSE_TIMEOUT = 3.0     # s close() waits for the I/O process (its reconnect sleeps 1 s)

    def __init__(self, url, **kwargs):
        super(MAVCAN, self).__init__()
        # Checked before the worker starts, as set_bus() checks it: bus 0 became index -1, which
        # no CAN_FRAME carries, so nothing was sent or received (sfwa-dronecan).
        self.bus = self._bus_index(kwargs.get('bus_number', 1))
        self.target_system = kwargs.get('mavlink_target_system', 0)
        if isinstance(self.target_system, bool) or not isinstance(self.target_system, int) or \
                not 0 <= self.target_system <= 255:
            # A MAVLink system ID is a uint8 (0: the first vehicle heard); the worker could not
            # send to any other (sfwa-dronecan).
            raise DriverError('invalid mavlink_target_system %r (0 to 255)' % (self.target_system,))
        self.filter_list = None
        baudrate = kwargs.get('baudrate', 115200)

        self.rx_queue = multiprocessing.Queue(maxsize=RX_QUEUE_SIZE)
        self.tx_queue = multiprocessing.Queue(maxsize=TX_QUEUE_SIZE)
        self.exit_queue = multiprocessing.Queue(maxsize=1)
        self.url = url
        self._readonly = multiprocessing.Value('b', 0)   # set by the I/O process: a log file opened
        opened = multiprocessing.Queue(maxsize=1)

        self.proc = multiprocessing.Process(target=io_process, name='mavcan_io_process',
                                            args=(url, self.bus, self.target_system, baudrate,
                                            self.tx_queue, self.rx_queue, self.exit_queue, os.getpid(),
                                            self._readonly, opened))
        self.proc.daemon = True
        self.proc.start()
        # Returned only once the link is open, so a log refuses even the first send and a link
        # that cannot be opened raises here (sfwa-dronecan).
        await_io_open(self, 'mavcan', opened, self.OPEN_TIMEOUT)

        # allow signing pass phrase in environment
        pass_phrase = os.environ.get("DRONECAN_SIGNING_KEY",None)
        if pass_phrase:
            self.set_signing_passphrase(pass_phrase)

    @property
    def readonly(self):
        return bool(self._readonly.value)

    def close(self):
        if self.proc is None:
            return
        if self.proc.is_alive():
            try:
                self.exit_queue.put_nowait("QUIT")
            except queue.Full:
                pass                           # asked already
            # A worker stuck in pymavlink (a send or a connection that blocks) never reads QUIT:
            # it is terminated rather than waited for (sfwa-dronecan).
            self.proc.join(self.CLOSE_TIMEOUT)
            if self.proc.is_alive():
                logger.warning('mavcan: the I/O process did not stop; terminating it')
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
                else:
                    frame = self.rx_queue.get(timeout=max(timeout, 0.001))
            except queue.Empty:
                if self.proc is not None and not self.proc.is_alive():
                    # The I/O process has exited (it could not open the link, say): report it
                    # instead of waiting for frames that cannot come.
                    raise DriverError('mavcan: the I/O process has exited (exit code %s)' % self.proc.exitcode)
                if timeout is None:
                    continue
                return None
            if frame is not None:
                self._rx_hook(frame)
                return frame

    def send_frame(self, frame):
        if self.proc is not None and not self.proc.is_alive():
            # The I/O process has exited: a frame queued now would never go out, yet be reported sent.
            raise DriverError('mavcan: the I/O process has exited (exit code %s)' % self.proc.exitcode)
        if self.readonly:
            # A MAVLink log plays back; nothing sent to it goes anywhere (sfwa-dronecan).
            raise DriverError('mavcan: %s is a read-only log' % self.url)
        wire = frame_for_wire(frame, 'mavcan')
        try:
            self.tx_queue.put_nowait(wire)
        except queue.Full:
            raise TxQueueFullError()       # retryable, as with the other drivers; not reported sent
        self._tx_hook(frame)

    def is_mavlink_port(device_name, baudrate):
        '''check if a device is sending mavlink'''
        os.environ['MAVLINK20'] = '1'
        conn = mavutil.mavlink_connection(device_name, baud=baudrate, source_system=250, source_component=mavutil.mavlink.MAV_COMP_ID_MAVCAN)
        if not conn:
            return False
        m = conn.recv_match(blocking=True, type=['HEARTBEAT','ATTITUDE', 'SYS_STATUS'], timeout=1.1)
        conn.close()
        return m is not None

    def _control(self, message):
        # The command is queued before the parent's state changes: a full queue leaves both as
        # they were, and is retryable as a full queue is for frames (sfwa-dronecan).
        try:
            self.tx_queue.put_nowait(message)
        except queue.Full:
            raise TxQueueFullError()

    def set_filter_list(self, ids):
        '''set list of message IDs to accept, sent to the remote capture node with mavcan'''
        self._control(ControlMessage('FilterList', ids))
        self.filter_list = ids

    def get_filter_list(self, ids):
        '''set list of message IDs to accept, sent to the remote capture node with mavcan'''
        return self.filter_list

    @staticmethod
    def _bus_index(busnum):
        '''the 0-based index MAVLink carries (a uint8) for a bus number from 1'''
        if isinstance(busnum, bool) or not isinstance(busnum, int) or not 1 <= busnum <= 256:
            raise DriverError('invalid bus %r (bus numbers are 1 to 256)' % (busnum,))
        return busnum - 1

    def set_bus(self, busnum):
        '''set the remote bus number to attach to'''
        index = self._bus_index(busnum)
        self._control(ControlMessage('BusNum', index))
        self.bus = index

    def get_bus(self):
        '''get the remote bus number we are attached to'''
        return self.bus+1

    def get_filter_list(self):
        '''get the current filter list'''
        return self.filter_list

    def passphrase_to_key(self, passphrase):
        '''convert a passphrase to a 32 byte key'''
        import hashlib
        h = hashlib.new('sha256')
        if sys.version_info[0] >= 3:
            passphrase = passphrase.encode('ascii')
        h.update(passphrase)
        return h.digest()

    def set_signing_passphrase(self, passphrase):
        '''set MAVLink2 signing passphrase'''
        signing_key = self.passphrase_to_key(passphrase)
        self._control(ControlMessage('SigningKey', signing_key))
