#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

#
# sfwa-dronecan: pydronecan's Node, receiving through the C transport (chapter 4.1 reassembly,
# CRC and transfer ID checks) instead of Python frame handling.  MIT licence.
#
from __future__ import division, absolute_import, print_function, unicode_literals
import time
import collections
import sched
import sys
import inspect
from logging import getLogger

import dronecan
import dronecan.driver as driver
import dronecan.transport as transport
from dronecan.transport import get_dronecan_data_type
from dronecan import UAVCANException
from sfwa_dronecan.runtime import transport as ctransport


DEFAULT_NODE_STATUS_INTERVAL = 1.0
DEFAULT_SERVICE_TIMEOUT = 1.0
DEFAULT_TRANSFER_PRIORITY = 20


logger = getLogger(__name__)


class Scheduler(object):
    """This class implements a simple non-blocking event scheduler.
    It supports one-shot and periodic events.  `clock` (default time.monotonic) lets a virtual
    bus run nodes on simulated time.
    """

    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self._scheduler = sched.scheduler(self._clock)

        def run_scheduler():
            # The next deadline, or None when no event is left (sched returns None then).
            delay = self._scheduler.run(blocking=False)
            return None if delay is None else delay + self._scheduler.timefunc()

        self._run_scheduler = run_scheduler

    def _make_sched_handle(self, get_event):
        class EventHandle(object):
            @staticmethod
            def remove():
                self._scheduler.cancel(get_event())

            @staticmethod
            def try_remove():
                try:
                    self._scheduler.cancel(get_event())
                    return True
                except ValueError:
                    return False

        return EventHandle()

    def _poll_scheduler_and_get_next_deadline(self):
        return self._run_scheduler()

    def defer(self, timeout_seconds, callback):
        """This method allows to invoke the callback with specified arguments once the specified amount of time.
        :returns: EventHandle object. Call .remove() on it to cancel the event.
        """
        priority = 1
        event = self._scheduler.enter(timeout_seconds, priority, callback, ())
        return self._make_sched_handle(lambda: event)

    def periodic(self, period_seconds, callback):
        """This method allows to invoke the callback periodically, with specified time intervals.
        Note that the scheduler features zero phase drift.
        :returns: EventHandle object. Call .remove() on it to cancel the event.
        """
        if not period_seconds > 0:
            # A zero or negative period would re-register the event as already due, and the
            # scheduler would run it forever without returning.
            raise ValueError('periodic() needs a positive period, got %r' % (period_seconds,))
        priority = 0

        def caller(scheduled_deadline):
            # Event MUST be re-registered first in order to ensure that it can be cancelled from the callback
            scheduled_deadline += period_seconds
            now = self._scheduler.timefunc()
            if scheduled_deadline <= now:
                # Periods missed while the process was suspended or the clock jumped are skipped,
                # not replayed one after another: the next deadline is the first one ahead, on the
                # same phase (sfwa-dronecan).
                scheduled_deadline += ((now - scheduled_deadline) // period_seconds + 1) * period_seconds
                while scheduled_deadline <= now:            # rounding
                    scheduled_deadline += period_seconds
            event_holder[0] = self._scheduler.enterabs(scheduled_deadline, priority, caller, (scheduled_deadline,))
            callback()

        first_deadline = self._scheduler.timefunc() + period_seconds
        event_holder = [self._scheduler.enterabs(first_deadline, priority, caller, (first_deadline,))]
        return self._make_sched_handle(lambda: event_holder[0])

    def has_pending_events(self):
        """Returns true if there is at least one pending event in the queue.
        """
        return not self._scheduler.empty()


class TransferEvent(object):
    def __init__(self, transfer, node, payload_attr_name):
        setattr(self, payload_attr_name, transfer.payload)
        self.transfer = transfer
        self.node = node

    def __str__(self):
        return str(self.transfer)

    def __repr__(self):
        return repr(self.transfer)


class HandleRemover:
    def __init__(self, remover):
        self._remover = remover

    def remove(self):
        self._remover()

    def try_remove(self):
        try:
            self._remover()
            return True
        except ValueError:
            return False


class HandlerDispatcher(object):
    def __init__(self, node, catch_exceptions):
        self._handlers = []  # type, callable
        self._node = node
        self._catch_exceptions = catch_exceptions

    def add_handler(self, dronecan_type, handler, sniff_response=False, **kwargs):
        service = False
        if dronecan_type is not None and dronecan_type.kind == dronecan_type.KIND_SERVICE:
            service = True
        sniff_response = sniff_response and service
        logger.info('Adding handler for %s %s', 'service' if service else 'message', dronecan_type)
        # If handler is a class, create a wrapper function and register it as a regular callback
        if inspect.isclass(handler):
            def class_handler_adapter(event):
                h = handler(event, **kwargs)
                if service and not sniff_response:
                    h.on_request()
                    return h.response
                else:
                    h.on_message()

            return self.add_handler(dronecan_type, class_handler_adapter, sniff_response)

        # At this point process the handler as a regular callback
        def call(transfer):
            # A service handler sees requests; a response sniffer sees responses (sfwa-dronecan:
            # filter before calling, so neither gets the other's payload).
            if service and transfer.request_not_response == sniff_response:
                return
            msgtype = 'response' if sniff_response else 'request'
            event = TransferEvent(transfer, self._node, msgtype if service else 'message')
            result = handler(event, **kwargs)
            if service and not sniff_response:
                if result is None:
                    raise UAVCANException('Service request handler did not return a response [%r, %r]' %
                                          (dronecan_type, handler))
                # Reply in the request's frame format: a classic-only requester of a node that
                # sends CAN FD by default (or the reverse) must still receive the response.
                self._node.respond(result,
                                   transfer.source_node_id,
                                   transfer.transfer_id,
                                   transfer.transfer_priority,
                                   canfd=transfer.canfd)
            else:
                if result is not None:
                    raise UAVCANException('Message request handler did not return None [%r, %r]' %
                                          (dronecan_type, handler))

        entry = dronecan_type, call, sniff_response
        self._handlers.append(entry)
        return HandleRemover(lambda: self._handlers.remove(entry))

    @staticmethod
    def _same_type(a, b):
        # By name: load_dsdl() parses the standard types again, and a handler added before it must go
        # on seeing them (sfwa-dronecan).
        if a is None or b is None:
            return a is b
        return a.full_name == b.full_name

    def remove_handlers(self, dronecan_type):
        self._handlers = [x for x in self._handlers if not self._same_type(x[0], dronecan_type)]

    def call_handlers(self, transfer):
        # A snapshot: a handler may remove itself (or add one) while the transfer is dispatched,
        # and that must not make the next handler miss it.
        for dronecan_type, wrapper, _ in list(self._handlers):
            if dronecan_type is None or self._same_type(dronecan_type, get_dronecan_data_type(transfer.payload)):
                try:
                    wrapper(transfer)
                # noinspection PyBroadException
                except Exception as e:
                    logger.error('Transfer handler exception', exc_info=True)
                    if not self._catch_exceptions:
                        raise e

    def is_response_sniffing_enabled(self, transfer):
        if not transfer.service_not_message:
            return False
        if transfer.request_not_response:
            return False
        dronecan_type = get_dronecan_data_type(transfer.payload)
        for t, _, sniff_response in self._handlers:
            if self._same_type(t, dronecan_type) and sniff_response:
                return True
        return False

class TransferHookDispatcher(object):
    TRANSFER_DIRECTION_INCOMING = 'rx'
    TRANSFER_DIRECTION_OUTGOING = 'tx'

    def __init__(self):
        self._hooks = []

    def add_hook(self, hook, **kwargs):
        def proxy(transfer):
            hook(transfer, **kwargs)
        self._hooks.append(proxy)
        return HandleRemover(lambda: self._hooks.remove(proxy))

    def call_hooks(self, direction, transfer):
        setattr(transfer, 'direction', direction)
        for hook in list(self._hooks):          # a snapshot: a hook may remove itself
            # noinspection PyBroadException
            try:
                hook(transfer)
            except Exception:
                logger.error('Transfer hook exception', exc_info=True)


class Node(Scheduler):
    def __init__(self, can_driver, node_id=None, node_status_interval=None,
                 mode=None, node_info=None, catch_handler_exceptions=True,
                 send_canfd=False, clock=None,
                 **_extras):
        """
        It is recommended to use make_node() rather than instantiating this type directly.

        :param can_driver: CAN bus driver object. Calling close() on a node object closes its driver instance.

        :param node_id: Node ID of the current instance. Defaults to None, which enables passive mode.

        :param node_status_interval: NodeStatus broadcasting interval. Defaults to DEFAULT_NODE_STATUS_INTERVAL.

        :param mode: Initial operating mode (INITIALIZATION, OPERATIONAL, etc.); defaults to INITIALIZATION.

        :param node_info: Structure of type uavcan.protocol.GetNodeInfo.Response, responded with when the local
                          node is queried for its node info.
        :param catch_handler_exceptions: If true, exceptions raised from message
                                         handlers will be caught and logged. If
                                         False, spin() will raise exceptions
                                         raised from callbacks.
        """
        super(Node, self).__init__(clock)

        self._handler_dispatcher = HandlerDispatcher(self, catch_handler_exceptions)

        self._can_driver = can_driver
        self._node_id = node_id
        self._send_canfd = send_canfd

        # Receive buffer: the longest payload the transport takes, so any loaded type (vendor types
        # loaded later too) is delivered, not refused as too long. It is one delivery buffer;
        # reassembly is in shared blocks, so the size costs only that buffer.
        self._transport = ctransport.Transport(self._accept_transfer, node_id=node_id or 0, fd=send_canfd,
                                               buffer_size=ctransport.MAX_BUFFER_SIZE, promiscuous=True)
        self._last_tick = 0
        self._outstanding_requests = {}
        self._outstanding_request_callbacks = {}
        self._next_transfer_ids = collections.defaultdict(int)

        self.start_time_monotonic = self._clock()

        # Hooks
        self._transfer_hook_dispatcher = TransferHookDispatcher()

        # NodeStatus publisher
        self.health = dronecan.uavcan.protocol.NodeStatus().HEALTH_OK                                    # @UndefinedVariable
        self.mode = dronecan.uavcan.protocol.NodeStatus().MODE_INITIALIZATION if mode is None else mode  # @UndefinedVariable
        self.vendor_specific_status_code = 0

        node_status_interval = node_status_interval or DEFAULT_NODE_STATUS_INTERVAL
        self.periodic(node_status_interval, self._send_node_status)

        # GetNodeInfo server
        def on_get_node_info(e):
            logger.debug('GetNodeInfo request from %r', e.transfer.source_node_id)
            self._fill_node_status(self.node_info.status)
            return self.node_info
        self.node_info = node_info or dronecan.uavcan.protocol.GetNodeInfo.Response()     # @UndefinedVariable
        self.add_handler(dronecan.uavcan.protocol.GetNodeInfo, on_get_node_info)          # @UndefinedVariable

    def set_canfd(self, send_canfd):
        '''change default send of CANFD'''
        self._send_canfd = send_canfd

    @property
    def is_anonymous(self):
        return (self._node_id or 0) == 0

    @property
    def node_id(self):
        return self._node_id

    @node_id.setter
    def node_id(self, value):
        if self.is_anonymous:
            value = int(value)
            if not (1 <= value <= 127):
                raise ValueError('Invalid Node ID [%d]' % value)
            self._node_id = value
            self._transport.set_node_id(value)
        else:
            raise UAVCANException('Node ID can be set only once')

    @property
    def can_driver(self):
        return self._can_driver

    def _accept_transfer(self, kind, data_type_id, source):
        """Called by the C transport at each transfer start: the type's CRC seed, or None."""
        service = kind != ctransport.MESSAGE
        dtype = dronecan.DATATYPES.get((data_type_id, dronecan.dsdl.CompoundType.KIND_SERVICE if service else
                                        dronecan.dsdl.CompoundType.KIND_MESSAGE))
        return None if dtype is None else dtype.base_crc

    def _now_us(self, ts_monotonic=None):
        return int((ts_monotonic if ts_monotonic is not None else self._clock()) * 1e6)

    def _recv_frame(self, raw_frame):
        if not raw_frame.extended or not 0 <= raw_frame.id <= 0x1FFFFFFF:
            return
        ts_mono = getattr(raw_frame, 'ts_monotonic', None)
        _, completed = self._transport.rx(raw_frame.id, bytes(raw_frame.data), self._now_us(ts_mono),
                                          fd=getattr(raw_frame, 'canfd', False))
        for r in completed:
            transfer = self._make_transfer(r, raw_frame)
            if transfer is not None:
                self._handle_transfer(transfer)

    def _make_transfer(self, r, raw_frame):
        service = r.transfer != ctransport.MESSAGE
        kind = dronecan.dsdl.CompoundType.KIND_SERVICE if service else dronecan.dsdl.CompoundType.KIND_MESSAGE
        datatype = dronecan.DATATYPES.get((r.data_type_id, kind))
        if datatype is None:
            return None
        t = transport.Transfer()
        t.transfer_priority = r.priority
        t.transfer_id = r.transfer_id
        t.source_node_id = r.source
        t.service_not_message = service
        t.request_not_response = r.transfer == ctransport.REQUEST
        t.dest_node_id = r.destination if service else None
        t.data_type_id = r.data_type_id
        if not service and r.source == 0:
            t.discriminator = (raw_frame.id >> 10) & 0x3FFF
        t.payload_bytes = r.payload          # as received (CAN FD: with any padding)
        t.ts_monotonic = r.timestamp_us / 1e6
        t.ts_real = time.time() - (self._clock() - t.ts_monotonic)
        try:
            t._decode(datatype, r.payload, r.canfd, r.mixed_formats)
        except ValueError as ex:
            logger.warning('Could not decode %s from node %d: %s', datatype.full_name, r.source, ex)
            return None
        return t

    def _handle_transfer(self, transfer):
        self._transfer_hook_dispatcher.call_hooks(self._transfer_hook_dispatcher.TRANSFER_DIRECTION_INCOMING, transfer)

        if (transfer.service_not_message and not transfer.request_not_response) and \
                transfer.dest_node_id == self._node_id:
            for key in list(self._outstanding_requests.keys()):
                if transfer.is_response_to(self._outstanding_requests[key]):
                    # Retire the request before user code runs: a callback that raises must not
                    # leave its transfer ID marked as outstanding.
                    del self._outstanding_requests[key]
                    callback = self._outstanding_request_callbacks.pop(key)
                    callback(TransferEvent(transfer, self, 'response'))
                    break
        elif not transfer.service_not_message or \
                self._handler_dispatcher.is_response_sniffing_enabled(transfer) or \
                transfer.dest_node_id == self._node_id:
            self._handler_dispatcher.call_handlers(transfer)

    def _tick(self):
        now = self._now_us()
        if now - self._last_tick >= 100000:
            self._last_tick = now
            self._transport.tick(now)

    def _send_frames(self, frames, tid_key, transfer_id, canfd):
        # The transfer ID counter moves on once the driver has taken the first frame: a refused
        # transfer leaves it (32 refusals would otherwise wrap it round onto the last ID sent,
        # which a receiver drops as a repeat), and a partly sent one has used its ID (sfwa-dronecan).
        for i, frame in enumerate(frames):
            self._can_driver.send(frame.message_id, frame.bytes, extended=True, canfd=canfd)
            if i == 0:
                self._next_transfer_ids[tid_key] = (transfer_id + 1) & 0x1F

    def _throw_if_anonymous(self):
        if not self._node_id:
            raise dronecan.UAVCANException('The local node is configured in anonymous mode')

    @staticmethod
    def _check_destination(dest_node_id):
        # Before anything is sent or a transfer ID taken: an ID that only narrows into range
        # (257 to 1) must not reach another node.
        if isinstance(dest_node_id, bool) or not isinstance(dest_node_id, int) or not 1 <= dest_node_id <= 127:
            raise dronecan.UAVCANException('Destination node ID %r out of range 1..127' % (dest_node_id,))

    def _fill_node_status(self, msg):
        msg.uptime_sec = int(self._clock() - self.start_time_monotonic + 0.5)
        msg.health = self.health
        msg.mode = self.mode
        msg.vendor_specific_status_code = self.vendor_specific_status_code

    def _send_node_status(self):
        self._fill_node_status(self.node_info.status)
        if self._node_id:
            # TODO: transmit self.node_info.status instead of creating a new object
            if getattr(self._can_driver, 'readonly', False):
                return          # a log being played back takes no sends (sfwa-dronecan)
            msg = dronecan.uavcan.protocol.NodeStatus()  # @UndefinedVariable
            self._fill_node_status(msg)
            self.broadcast(msg)

    def add_transfer_hook(self, hook, **kwargs):
        """
        :param hook:    Callable hook; expected signature: hook(transfer).
        :param kwargs:  Extra arguments for the hook.
        :return:        A handle object that can be used to unregister the hook by calling remove() on it.
        """
        return self._transfer_hook_dispatcher.add_hook(hook, **kwargs)

    def add_handler(self, dronecan_type, handler, **kwargs):
        """
        Adds a handler for the specified data type.
        :param dronecan_type: DSDL data type. Only transfers of this type will be accepted for this handler.
        :param handler:     The handler. This must be either a callable or a class.
        :param **kwargs:    Extra arguments for the handler.
        :return: A remover object that can be used to unregister the handler as follows:
            x = node.add_handler(...)
            # Remove the handler like this:
            x.remove()
            # Or like this:
            if x.try_remove():
                print('The handler has been removed successfully')
            else:
                print('There is no such handler')
        """
        return self._handler_dispatcher.add_handler(dronecan_type, handler, **kwargs)

    def remove_handlers(self, dronecan_type):
        """Removes all handlers for the specified DSDL data type.
        """
        self._handler_dispatcher.remove_handlers(dronecan_type)

    def spin(self, timeout=None):
        """
        Runs background processes until timeout expires.
        Note that all processing is implemented in one thread.
        :param timeout: The method will return once this amount of time expires.
                        If None, the method will never return.
                        If zero, the method will handle only those events that are ready, then return immediately.
        :returns: number of received frames
        """
        count = 0
        if timeout != 0:
            deadline = (self._clock() + timeout) if timeout is not None else sys.float_info.max

            def execute_once():
                self._tick()
                next_event_at = self._poll_scheduler_and_get_next_deadline()
                if next_event_at is None:
                    next_event_at = sys.float_info.max

                read_timeout = min(next_event_at, deadline) - self._clock()
                read_timeout = max(read_timeout, 0)
                read_timeout = min(read_timeout, 1)

                frame = self._can_driver.receive(read_timeout)
                if frame:
                    self._recv_frame(frame)
                    return 1
                return 0

            count += execute_once()
            while self._clock() < deadline:
                count += execute_once()
        else:
            while True:
                frame = self._can_driver.receive(0)
                if frame:
                    self._recv_frame(frame)
                    count += 1
                else:
                    break
            self._tick()
            self._poll_scheduler_and_get_next_deadline()
        return count

    def request(self, payload, dest_node_id, callback, priority=None, timeout=None, canfd=None):
        self._throw_if_anonymous()
        self._check_destination(dest_node_id)

        if canfd is None:
            canfd = self._send_canfd

        # Preparing the transfer. The transfer ID is taken (the counter advanced) only once the request
        # is accepted: a refused one leaves it for the next call, which finds it free when its holder
        # completes (sfwa-dronecan).
        tid_key = (get_dronecan_data_type(payload).default_dtid, dest_node_id)
        transfer_id = self._next_transfer_ids[tid_key]
        transfer = transport.Transfer(payload=payload,
                                      source_node_id=self._node_id,
                                      dest_node_id=dest_node_id,
                                      transfer_id=transfer_id,
                                      transfer_priority=DEFAULT_TRANSFER_PRIORITY if priority is None else priority,   # 0 is the highest
                                      service_not_message=True,
                                      request_not_response=True,
                                      canfd=canfd)

        if any(t.data_type_id == transfer.data_type_id and t.dest_node_id == dest_node_id and
               t.transfer_id == transfer_id for t in self._outstanding_requests.values()):
            # 32 transfer IDs per (service, server): an older request still waits on this one, and
            # responses are matched without the priority.
            raise UAVCANException('Too many outstanding %s requests to node %d (transfer ID %d is still in use)' % (
                get_dronecan_data_type(payload).full_name, dest_node_id, transfer_id))

        # Sending the transfer
        self._send_frames(transfer.to_frames(), tid_key, transfer_id, canfd)

        # Registering a callback that will be invoked if there was no response after 'timeout' seconds
        def on_timeout():
            try:
               del self._outstanding_requests[transfer.key]
            except KeyError:
                pass
            try:
                del self._outstanding_request_callbacks[transfer.key]
            except KeyError:
                pass
            callback(None)

        timeout = DEFAULT_SERVICE_TIMEOUT if timeout is None else timeout   # 0 expires at once
        timeout_caller_handle = self.defer(timeout, on_timeout)

        # This wrapper will automatically cancel the timeout callback if there was a response
        def timeout_cancelling_wrapper(event):
            timeout_caller_handle.try_remove()
            callback(event)

        # Registering the pending request using the wrapper above instead of the callback
        self._outstanding_requests[transfer.key] = transfer
        self._outstanding_request_callbacks[transfer.key] = timeout_cancelling_wrapper

        # Outgoing hooks see the transfer once the driver has taken every frame (a refused one was
        # never sent), and after the request is registered: a hook that spins the node may already
        # handle the response (sfwa-dronecan).
        self._transfer_hook_dispatcher.call_hooks(self._transfer_hook_dispatcher.TRANSFER_DIRECTION_OUTGOING, transfer)

        logger.debug("Node.request(dest_node_id={0:d}): sent {1!r}".format(dest_node_id, payload))

    def respond(self, payload, dest_node_id, transfer_id, priority, canfd=None):
        self._throw_if_anonymous()
        self._check_destination(dest_node_id)

        if canfd is None:
            canfd = self._send_canfd

        transfer = transport.Transfer(
            payload=payload,
            source_node_id=self._node_id,
            dest_node_id=dest_node_id,
            transfer_id=transfer_id,
            transfer_priority=priority,
            service_not_message=True,
            request_not_response=False,
            canfd=canfd
        )

        for frame in transfer.to_frames():
            self._can_driver.send(frame.message_id, frame.bytes, extended=True, canfd=canfd)

        self._transfer_hook_dispatcher.call_hooks(self._transfer_hook_dispatcher.TRANSFER_DIRECTION_OUTGOING, transfer)

        logger.debug("Node.respond(dest_node_id={0:d}, transfer_id={0:d}, priority={0:d}): sent {1!r}"
                     .format(dest_node_id, transfer_id, priority, payload))

    def broadcast(self, payload, priority=None, canfd=None):
        """Publish a message.  An anonymous node (no node ID) may publish single-frame messages
        with data type ID 0..3, such as uavcan.protocol.dynamic_node_id.Allocation (4.1)."""
        if canfd is None:
            canfd = self._send_canfd

        tid_key = get_dronecan_data_type(payload).default_dtid
        transfer_id = self._next_transfer_ids[tid_key]
        transfer = transport.Transfer(payload=payload,
                                      source_node_id=self._node_id or 0,
                                      transfer_id=transfer_id,
                                      transfer_priority=DEFAULT_TRANSFER_PRIORITY if priority is None else priority,   # 0 is the highest
                                      service_not_message=False,
                                      canfd=canfd)
        try:
            frames = transfer.to_frames()     # the C transport checks anonymous limits
        except ctransport.TransportError as ex:
            raise UAVCANException('Cannot broadcast %s%s: %s' % (
                get_dronecan_data_type(payload).full_name, ' anonymously' if self.is_anonymous else '', ex))

        self._send_frames(frames, tid_key, transfer_id, canfd)

        self._transfer_hook_dispatcher.call_hooks(self._transfer_hook_dispatcher.TRANSFER_DIRECTION_OUTGOING, transfer)

    def close(self):
        self._can_driver.close()
        self._transport.close()

    def transport_stats(self):
        """Counters from the C transport (frames, transfers, errors, pool use)."""
        return self._transport.stats()


def make_node(can_device_name, **kwargs):
    """Constructs a node instance with specified CAN device.
    :param can_device_name: CAN device name, e.g. "/dev/ttyACM0", "COM9", "can0".
    :param kwargs: These arguments will be supplied to the CAN driver factory and to the node constructor.
    """
    can = driver.make_driver(can_device_name, **kwargs)
    if kwargs.get('clock') is None and getattr(can, 'clock', None) is not None:
        # sfwa-dronecan: a vbus: node runs on its bus's clock, the time its frames carry, so its
        # NodeStatus, request timeouts and transfer ages follow VirtualBus.run().
        kwargs['clock'] = can.clock
    try:
        return Node(can, **kwargs)
    except BaseException:
        # A bad node argument (node_id=128, say) must not leave the driver open: SocketCAN's and
        # python-can's writer threads keep it alive, socket and all (sfwa-dronecan).
        try:
            can.close()
        except Exception:
            logger.warning('could not close the driver after the node failed', exc_info=True)
        raise


class Monitor(object):
    def __init__(self, event):
        self.message = event.message
        self.transfer = event.transfer
        self.node = event.node

    def on_message(self):
        pass


class Service(object):
    def __init__(self, event):
        self.request = event.request
        self.transfer = event.transfer
        self.node = event.node
        self.response = get_dronecan_data_type(self.request).Response()

    def on_request(self):
        pass
