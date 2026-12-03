"""The C transport (chapter 4.1) driven from Python.

A Transport wraps one dc_node_t that receives every transfer its `accept` callback takes, through
the transport's shared block pool, optionally including service transfers addressed to other
nodes (`promiscuous`, for monitors).  Completed transfers are returned from rx(); frames to send
are taken with pop().
"""
import collections
import ctypes
import logging
import operator
import threading

from . import native

logger = logging.getLogger(__name__)

MESSAGE, REQUEST, RESPONSE = 2, 1, 0       # DC_TRANSFER_*
IFACE_ALL = 0xFF
FLAG_FD = 0x01

RX_RESULTS = {
    1: 'delivered', 0: 'accepted', -20: 'not wanted', -21: 'wrong address', -22: 'bad frame',
    -23: 'missed start', -24: 'wrong toggle', -25: 'unexpected transfer ID', -26: 'bad CRC',
    -27: 'no memory', -28: 'too long', -29: 'other interface',
}

ReceivedTransfer = collections.namedtuple(
    'ReceivedTransfer',
    'payload data_type_id transfer source destination transfer_id priority iface canfd timestamp_us mixed_formats')
# mixed_formats: the transfer had CAN FD and classic frames, so its payload may be encoded with TAO
# on or off.
TxFrame = collections.namedtuple('TxFrame', 'id data fd iface_mask')
Stats = collections.namedtuple(
    'Stats', 'rx_frames rx_transfers rx_errors rx_no_memory rx_too_long tx_frames tx_full tx_expired '
             'responses_unmatched request_timeouts pool_blocks pool_free pool_peak')


# The reassembly buffer is 16 bits wide and also holds the CAN FD padding of a transfer's last
# frame (up to 63 bytes), so this is the longest payload a Transport can be asked to receive.
MAX_BUFFER_SIZE = 0xFFFF - 63
FD_PADDING = 63


class TransportError(RuntimeError):
    pass


MAX_TIME_US = (1 << 64) - 1


def _time(value):
    """A timestamp for the c_uint64 binding: -1 would become UINT64_MAX and expire every deadline."""
    return _check('time', int(value), 0, MAX_TIME_US)


def _check(name, value, lo, hi):
    """The C binding narrows integers to 8, 16 or 32 bits: check the Python value first, or
    destination 257 would become node 1."""
    if isinstance(value, bool) or not isinstance(value, int) or not lo <= value <= hi:
        raise TransportError('%s %r out of range %d..%d' % (name, value, lo, hi))
    return value


class Transport:
    def __init__(self, accept, node_id=0, fd=False, interfaces=1, tx_capacity=1024, blocks=4096,
                 buffer_size=8192, promiscuous=True):
        """accept(transfer, data_type_id, source) returns the type's CRC seed, or None to decline.

        buffer_size is the longest payload to receive, at most MAX_BUFFER_SIZE: the transport adds
        room for the CAN FD padding, since it takes CAN FD frames whichever format it sends."""
        _check('node ID', node_id or 0, 0, 127)
        _check('interface count', interfaces, 0, 8)
        _check('transmit capacity', tx_capacity, 0, 0xFFFF)
        _check('block count', blocks, 0, 0xFFFE)
        _check('buffer size', buffer_size, 0, MAX_BUFFER_SIZE)
        self._node = None
        self._in_rx = 0                  # rx() calls in progress on this thread (accept can re-enter)
        self._close_deferred = False
        self._lib = native.lib()
        self._accept_py = accept
        self._delivered = []
        self._lock = threading.RLock()
        self._accept_cb = native.ACCEPT_FN(self._on_accept)
        self._deliver_cb = native.DELIVER_FN(self._on_deliver)
        self._node = self._lib.dcpy_node_new(node_id or 0, 1 if fd else 0, interfaces, tx_capacity, blocks,
                                             buffer_size + FD_PADDING, 1 if promiscuous else 0, self._accept_cb,
                                             self._deliver_cb, None)
        if not self._node:
            raise TransportError('could not create the transport (out of memory or bad configuration)')
        self._buf_id = ctypes.c_uint32()
        self._buf_data = (ctypes.c_uint8 * 64)()
        self._buf_flags = ctypes.c_uint8()
        self._buf_mask = ctypes.c_uint8()
        self.node_id = node_id or 0

    def close(self):
        """Free the native node.  This takes the lock every call into the node holds (ctypes lets
        other threads run during a call), so it waits for an rx() or send() in progress on another
        thread, and calls after it raise TransportError instead of using freed memory."""
        lock = getattr(self, '_lock', None)
        if lock is None:                 # the constructor failed before there was a node
            return
        with lock:
            if self._in_rx:
                # Called from the accept callback, inside the node's own rx call (the lock is
                # re-entrant): the node is freed once that call returns, not under it.
                self._close_deferred = True
                return
            self._free()

    def _free(self):
        if self._node:
            self._lib.dcpy_node_free(self._node)
            self._node = None

    def _live(self):
        """The native node; call with the lock held."""
        if not self._node or self._close_deferred:
            raise TransportError('the transport is closed')
        return self._node

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    # Callbacks run inside the C call; they never raise into C.
    def _on_accept(self, _user, transfer, data_type_id, source):
        try:
            seed = self._accept_py(transfer, data_type_id, source)
            if seed is None:
                return -1
            if isinstance(seed, bool):
                raise TypeError('a CRC seed, not a bool')
            seed = operator.index(seed)
        except Exception:
            logger.warning('accept callback failed for data type %d', data_type_id, exc_info=True)
            return -1
        if not 0 <= seed <= 0xFFFF:
            # Not narrowed to another 16-bit seed (whose transfers would then fail their CRC):
            # the transfer is declined and the bad value reported.
            logger.warning('accept callback returned CRC seed %r for data type %d: not 0..65535; declined',
                           seed, data_type_id)
            return -1
        return seed

    def _on_deliver(self, _user, payload, length, dtid, transfer, source, dest, tid, prio, iface, formats, ts):
        self._delivered.append(ReceivedTransfer(ctypes.string_at(payload, length), dtid, transfer, source, dest, tid,
                                                prio, iface, bool(formats & 1), ts, bool(formats & 2)))

    def set_node_id(self, node_id):
        _check('node ID', node_id, 0, 127)
        with self._lock:
            self._lib.dcpy_node_set_id(self._live(), node_id)
            self.node_id = node_id

    def rx(self, can_id, data, now_us, iface=0, fd=False):
        """Feed one frame.  Returns (result code, list of completed transfers)."""
        data = bytes(data)
        _check('CAN ID', can_id, 0, 0x1FFFFFFF)         # 29 bits: not masked into another identifier
        _check('interface', iface, 0, 7)
        now_us = _time(now_us)
        with self._lock:
            node = self._live()
            self._in_rx += 1
            try:
                r = self._lib.dcpy_rx(node, can_id, data, len(data), iface, 1 if fd else 0, now_us)
            finally:
                self._in_rx -= 1
                out, self._delivered = self._delivered, []
                if self._close_deferred and not self._in_rx:
                    self._free()
        return r, out

    def send(self, transfer, data_type_id, crc_seed, payload, transfer_id, priority=16, destination=0, fd=False,
             iface_mask=0, deadline_us=0, now_us=0):
        """Queue a transfer.  Returns the number of frames queued.  transfer_id is taken modulo 32."""
        payload = bytes(payload)
        _check('transfer kind', transfer, RESPONSE, MESSAGE)
        _check('data type ID', data_type_id, 0, 0xFFFF)
        _check('CRC seed', crc_seed, 0, 0xFFFF)
        if transfer == MESSAGE:
            _check('destination', destination, 0, 127)          # not sent: messages are broadcast
        else:
            _check('destination node ID', destination, 1, 127)
        _check('priority', priority, 0, 31)
        _check('transfer ID', transfer_id, 0, (1 << 64) - 1)
        _check('interface mask', iface_mask, 0, 0xFF)
        _check('deadline', int(deadline_us), 0, MAX_TIME_US)
        _time(now_us)
        if len(payload) > 0xFFFF:
            raise TransportError('payload of %d bytes is longer than 65535' % len(payload))
        with self._lock:
            r = self._lib.dcpy_send(self._live(), transfer, data_type_id, crc_seed, destination, priority,
                                    transfer_id & 0x1F, 1 if fd else 0, iface_mask, payload, len(payload),
                                    int(deadline_us), int(now_us))
        if r < 0:
            raise TransportError({-1: 'bad argument', -10: 'transmit queue full',
                                  -11: 'not allowed while anonymous'}.get(r, 'send failed (%d)' % r))
        return r

    def pop(self, iface=IFACE_ALL, now_us=0):
        """Next frame to transmit, or None."""
        if iface != IFACE_ALL:
            _check('interface', iface, 0, 7)
        now_us = _time(now_us)
        with self._lock:
            n = self._lib.dcpy_tx_pop(self._live(), iface, now_us, ctypes.byref(self._buf_id), self._buf_data,
                                      ctypes.byref(self._buf_flags), ctypes.byref(self._buf_mask))
            if n <= 0:
                return None
            return TxFrame(self._buf_id.value, bytes(self._buf_data[:n]), bool(self._buf_flags.value & FLAG_FD),
                           self._buf_mask.value)

    def drain(self, iface=IFACE_ALL, now_us=0):
        out = []
        while True:
            f = self.pop(iface, now_us)
            if f is None:
                return out
            out.append(f)

    def tick(self, now_us):
        now_us = _time(now_us)
        with self._lock:
            self._lib.dcpy_node_tick(self._live(), now_us)

    def stats(self):
        arr = (ctypes.c_uint32 * 13)()
        with self._lock:
            self._lib.dcpy_node_stats(self._live(), arr)
        return Stats(*arr)
