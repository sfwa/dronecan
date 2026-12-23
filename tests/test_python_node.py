"""The pydronecan-compatible node (dronecan.node) and its transfers (dronecan.transport)."""

import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import VirtualBusMixin  # noqa: E402


class Transfers(unittest.TestCase):
    """Transfers: framing, completeness and frames of mixed formats."""

    def test_empty_payload_transfer_complete(self):
        import dronecan
        from dronecan import transport
        t = transport.Transfer(payload=dronecan.uavcan.protocol.GetNodeInfo.Request(), source_node_id=20,
                               dest_node_id=10, transfer_id=0, service_not_message=True,
                               request_not_response=True)
        self.assertEqual(bytes(t.payload), b'')
        self.assertTrue(t.is_complete)
        self.assertFalse(transport.Transfer().is_complete)
        # A received one too.
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
        seen = []
        b.add_transfer_hook(lambda tr: seen.append(tr.is_complete) if tr.direction == 'rx' else None)
        a.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None)
        bus.run(0.1, nodes=[a, b])
        self.assertEqual(seen[:1], [True])

    def test_from_frames_keeps_payload_bytes(self):
        import dronecan
        from dronecan import transport
        for canfd in (False, True):
            m = dronecan.uavcan.protocol.debug.LogMessage(text='frames ' * 12, source='review')
            t = transport.Transfer(payload=m, source_node_id=20, transfer_id=3, canfd=canfd)
            wire = bytes(t.payload_bytes)
            back = transport.Transfer()
            back.from_frames(t.to_frames())
            self.assertEqual(bytes(back.payload_bytes)[:len(wire)], wire)
            self.assertEqual(back.payload.text.decode() if hasattr(back.payload.text, 'decode') else
                             str(back.payload.text), 'frames ' * 12)

    def test_framing_longest_classic_transfer(self):
        from dronecan import transport
        t = transport.Transfer(source_node_id=20, transfer_id=1, service_not_message=False)
        t.data_type_id, t.data_type_crc, t.transfer_priority, t.canfd = 20000, 0x1234, 16, False
        t.payload = bytes(range(256)) * 255 + bytes(255)          # 65535 bytes
        frames = t.to_frames()
        self.assertEqual(len(frames), -(-(65535 + 2) // 7))
        self.assertTrue(frames[0].bytes[-1] & 0x80 and frames[-1].bytes[-1] & 0x40)

    def test_anonymous_discriminator_kept(self):
        import dronecan as dc
        from dronecan import transport
        m = dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True, unique_id=[1, 2, 3])
        t = transport.Transfer(payload=m, source_node_id=0, discriminator=0x1234)
        frames = t.to_frames()
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].message_id, t.message_id)
        self.assertEqual((frames[0].message_id >> 10) & 0x3FFF, 0x1234)
        t.discriminator = 0x4000
        with self.assertRaises(transport.TransferError):
            t.to_frames()

    def _mixed_log(self, text):
        """A classic (TAO) LogMessage transfer with one continuation sent as a CAN FD frame; the
        texts delivered to a node."""
        import dronecan as dc
        from dronecan import transport
        from dronecan.driver.common import CANFrame
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        msg = dc.uavcan.protocol.debug.LogMessage(source='esc', text=text)
        frames = transport.Transfer(payload=msg, source_node_id=20, transfer_id=3, canfd=False).to_frames()
        self.assertGreater(len(frames), 2)
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        got = []
        node.add_handler(dc.uavcan.protocol.debug.LogMessage, lambda e: got.append(bytes(e.message.text)))
        for i, f in enumerate(frames):
            node._recv_frame(CANFrame(f.message_id, bytearray(f.bytes), True, ts_monotonic=1.0 + i * 1e-4,
                                      canfd=(i == 1)))
        node.close()
        return got

    def test_mixed_format_transfer_ambiguity(self):
        # Read with TAO off, 0x10 is an in-range length (8): both readings decode and disagree.
        self.assertEqual(self._mixed_log(b'\x10' + b'A' * 19), [])
        # Read with TAO off, 0xFE gives a length past the maximum: only the TAO reading decodes.
        self.assertEqual(self._mixed_log(b'\xfe' + b'B' * 19), [b'\xfe' + b'B' * 19])


class Sending(VirtualBusMixin, unittest.TestCase):
    """Broadcasts and the checks a send makes."""

    def test_priority_zero(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        b = Node(bus.attach(), node_id=20, clock=clock)
        seen = []
        b.add_transfer_hook(lambda t: seen.append((t.payload._type.full_name, t.transfer_priority))
                            if t.direction == 'rx' else None)
        a.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1), priority=0)
        a.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None, priority=0)
        bus.run(0.2, nodes=[a, b])
        self.assertIn(('uavcan.protocol.debug.KeyValue', 0), seen)
        self.assertIn(('uavcan.protocol.GetNodeInfo', 0), seen)

    def test_anonymous_broadcast(self):
        dc = self.dronecan
        anon = self.node()
        listener = self.node(50)
        got = []
        listener.add_handler(dc.uavcan.protocol.dynamic_node_id.Allocation,
                             lambda e: got.append(e.transfer.source_node_id))
        anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(first_part_of_unique_id=True,
                                                                     unique_id=[1, 2, 3, 4, 5, 6]))
        self.bus.run(0.1, nodes=[anon, listener])
        self.assertEqual(got, [0])
        with self.assertRaises(dc.UAVCANException):          # ID 341 does not fit an anonymous CAN ID
            anon.broadcast(dc.uavcan.protocol.NodeStatus())
        with self.assertRaises(dc.UAVCANException):          # anonymous transfers are single-frame
            anon.broadcast(dc.uavcan.protocol.dynamic_node_id.Allocation(unique_id=list(range(16))))

    def test_destination_out_of_range_sends_nothing(self):
        dc = self.dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        b = Node(bus.attach(), node_id=1, clock=clock)
        seen = []
        b.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: seen.append(e) or dc.uavcan.protocol.GetNodeInfo.Response())
        for bad in (257, 0, 128, -1):
            with self.assertRaises(dc.UAVCANException):
                a.request(dc.uavcan.protocol.GetNodeInfo.Request(), bad, lambda e: None)
            with self.assertRaises(dc.UAVCANException):
                a.respond(dc.uavcan.protocol.GetNodeInfo.Response(), bad, 0, 16)
        bus.run(0.2, nodes=[a, b])
        self.assertEqual((seen, bus.frames), ([], 0))
        self.assertEqual(a._outstanding_requests, {})

    def test_refused_sends_keep_their_transfer_id(self):
        import dronecan
        from dronecan.node import Node
        from dronecan.driver.common import TxQueueFullError
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        sent = []
        refuse = [0]

        def send(can_id, data, extended=False, canfd=False):
            if refuse[0]:
                refuse[0] -= 1
                raise TxQueueFullError()
            sent.append(bytes(data))

        node._can_driver.send = send
        request = dronecan.uavcan.protocol.GetNodeInfo.Request
        message = dronecan.uavcan.protocol.debug.KeyValue
        for _ in range(40):                             # more than the 32 transfer IDs
            refuse[0] = 1
            with self.assertRaises(TxQueueFullError):
                node.request(request(), 20, lambda e: None)
            refuse[0] = 1
            with self.assertRaises(TxQueueFullError):
                node.broadcast(message(key='k', value=1.0))
        self.assertEqual(node._outstanding_requests, {})
        node.request(request(), 20, lambda e: None)
        node.broadcast(message(key='k', value=1.0))
        self.assertEqual([d[-1] & 0x1F for d in sent], [0, 0])   # the first IDs, not 40 % 32
        # A transfer cut short after its first frame has used its ID.
        sent[:] = []
        log = dronecan.uavcan.protocol.debug.LogMessage(source='s', text='x' * 60)
        calls = [0]

        def second_frame_refused(can_id, data, extended=False, canfd=False):
            calls[0] += 1
            if calls[0] == 2:
                raise TxQueueFullError()
            sent.append(bytes(data))

        node._can_driver.send = second_frame_refused
        with self.assertRaises(TxQueueFullError):
            node.broadcast(log)
        node._can_driver.send = send
        node.broadcast(log)
        self.assertEqual(sent[0][-1] & 0x1F, 0)
        self.assertEqual(set(d[-1] & 0x1F for d in sent[1:]), {1})


class Requests(VirtualBusMixin, unittest.TestCase):
    """Service requests and responses."""

    def test_service_handlers_by_direction(self):
        dc = self.dronecan
        server = self.node(10, catch_handler_exceptions=False)
        client = self.node(20)
        monitor = self.node(30, catch_handler_exceptions=False)
        seen = []
        server.add_handler(dc.uavcan.protocol.GetNodeInfo,
                           lambda e: seen.append(('server sniffer', dc.is_response(e.response))), sniff_response=True)

        def monitor_server(e):
            seen.append(('monitor server', dc.is_request(e.request)))
            return dc.uavcan.protocol.GetNodeInfo.Response()
        monitor.add_handler(dc.uavcan.protocol.GetNodeInfo, monitor_server)
        monitor.add_handler(dc.uavcan.protocol.GetNodeInfo,
                            lambda e: seen.append(('monitor sniffer', dc.is_response(e.response))), sniff_response=True)
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, lambda e: None)
        self.bus.run(0.5, nodes=[server, client, monitor])
        # The server's sniffer never sees the request it serves; the monitor sniffs the response
        # without its own server handler being handed it.
        self.assertEqual(seen, [('monitor sniffer', True)])

    def test_outstanding_request_collision(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=20, clock=clock)
        req = dronecan.uavcan.protocol.param.GetSet.Request(index=0)   # nobody answers
        for _ in range(32):
            client.request(req, 10, lambda e: None, timeout=5.0)
        with self.assertRaises(dronecan.UAVCANException):
            client.request(req, 10, lambda e: None, timeout=5.0)
        with self.assertRaises(dronecan.UAVCANException):             # a different priority too
            client.request(req, 10, lambda e: None, priority=3, timeout=5.0)
        client.request(req, 11, lambda e: None, timeout=5.0)           # another server is fine

    def test_raising_response_callback_retires_request(self):
        dc = self.dronecan
        server, client = self.node(10), self.node(20)
        server.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: dc.uavcan.protocol.GetNodeInfo.Response())

        def boom(e):
            raise RuntimeError('callback failed')
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, boom)
        with self.assertRaises(RuntimeError):
            self.bus.run(0.5, nodes=[server, client])
        self.assertEqual(client._outstanding_requests, {})
        self.assertEqual(client._outstanding_request_callbacks, {})

    def test_python_auto_reply_uses_request_format(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        for server_fd, request_fd in ((True, False), (False, True)):
            clock = VirtualClock()
            bus = VirtualBus(clock)
            server = Node(bus.attach(), node_id=10, clock=clock, send_canfd=server_fd)
            client = Node(bus.attach(), node_id=20, clock=clock)
            got = []
            client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10,
                           lambda e: got.append(e.transfer.canfd if e is not None else None), canfd=request_fd)
            bus.run(0.5, nodes=[server, client])
            self.assertEqual(got, [request_fd], (server_fd, request_fd))

    def test_a_refused_request_leaves_its_transfer_id(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=20, clock=clock)
        req = dronecan.uavcan.protocol.param.GetSet.Request(index=0)   # nobody answers
        client.request(req, 10, lambda e: None, timeout=1.0)            # transfer ID 0, given up first
        for _ in range(31):
            client.request(req, 10, lambda e: None, timeout=30.0)
        with self.assertRaises(dronecan.UAVCANException):
            client.request(req, 10, lambda e: None, timeout=30.0)
        clock.advance(1.5)
        client.spin(0)                                                  # transfer ID 0 is free again
        client.request(req, 10, lambda e: None, timeout=30.0)

    def test_a_zero_service_timeout_expires_at_once(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        client = Node(VirtualBus(clock).attach(), node_id=20, clock=clock)
        calls = []
        client.request(dronecan.uavcan.protocol.param.GetSet.Request(index=0), 10, calls.append, timeout=0)
        clock.advance(0.01)
        client.spin(0)
        self.assertEqual(calls, [None])

    def test_hook_that_spins_sees_the_response(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        client = Node(bus.attach(), node_id=10, clock=clock)
        server = Node(bus.attach(), node_id=20, clock=clock)
        busy = []

        def hook(t):
            if t.direction == 'tx' and t.service_not_message and t.request_not_response and not busy:
                busy.append(1)
                server.spin(0)                          # the server answers at once
                client.spin(0)                          # and the client takes the answer here
                busy.pop()

        client.add_transfer_hook(hook)
        got = []
        client.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, got.append, timeout=0.5)
        bus.run(1.0, nodes=[client, server])
        self.assertEqual(len(got), 1)
        self.assertIsNotNone(got[0])                    # the response, not a timeout
        self.assertEqual(got[0].transfer.source_node_id, 20)
        client.close()
        server.close()


class Hooks(unittest.TestCase):
    """Handlers and hooks: removing one while it runs, and when outgoing hooks run."""

    def test_handler_removing_itself_does_not_hide_the_next(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
        calls = []
        handles = []

        def once(e):
            calls.append('once')
            handles[0].remove()
        handles.append(b.add_handler(dc.uavcan.protocol.debug.KeyValue, once))
        b.add_handler(dc.uavcan.protocol.debug.KeyValue, lambda e: calls.append('next'))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        bus.run(0.2, nodes=[a, b])
        self.assertEqual(calls, ['once', 'next'])

    def test_handlers_outlive_a_later_load_dsdl(self):
        """load_dsdl() parses the standard types again: handlers added before it match by name."""
        script = '''
import os, tempfile
import dronecan
from sfwa_dronecan.vbus import VirtualBus
NodeStatus, GetNodeInfo = dronecan.uavcan.protocol.NodeStatus, dronecan.uavcan.protocol.GetNodeInfo
bus = VirtualBus()
a = dronecan.node.Node(bus.attach(), node_id=10, clock=bus.clock, mode=0)
b = dronecan.node.Node(bus.attach(), node_id=20, clock=bus.clock, mode=0)
seen = []
b.add_handler(NodeStatus, seen.append)
root = os.path.join(tempfile.mkdtemp(), "acme")
os.mkdir(root)
with open(os.path.join(root, "20900.Thing.uavcan"), "w") as f:
    f.write("uint8 x\\n")
dronecan.load_dsdl(root)
assert dronecan.uavcan.protocol.NodeStatus is not NodeStatus, "the types were not loaded again"
info = []
b.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 10, info.append)      # answered by a handler
bus.run(3.0, [a, b], dt=0.01)
assert seen and info and info[0] is not None, (len(seen), info)
b.remove_handlers(dronecan.uavcan.protocol.NodeStatus)
count = len(seen)
bus.run(3.0, [a, b], dt=0.01)
assert len(seen) == count, "remove_handlers() left a handler of the earlier type"
'''
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
        r = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_transfer_hook_removing_itself_does_not_hide_the_next(self):
        import dronecan as dc
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        bus = VirtualBus(clock)
        a = Node(bus.attach(), node_id=10, clock=clock)
        calls, handles = [], []

        def once(t):
            calls.append('once')
            handles[0].remove()
        handles.append(a.add_transfer_hook(once))
        a.add_transfer_hook(lambda t: calls.append('next'))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        self.assertEqual(calls, ['once', 'next'])

    def test_outgoing_hooks_follow_an_accepted_send(self):
        import dronecan
        from dronecan.node import Node
        from dronecan.driver.common import TxQueueFullError
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        seen = []
        node.add_transfer_hook(lambda t: seen.append(t.direction))
        send = node._can_driver.send

        def full(*a, **kw):
            raise TxQueueFullError()

        node._can_driver.send = full
        with self.assertRaises(TxQueueFullError):
            node.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1.0))
        with self.assertRaises(TxQueueFullError):
            node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 20, lambda e: None)
        with self.assertRaises(TxQueueFullError):
            node.respond(dronecan.uavcan.protocol.GetNodeInfo.Response(), 20, 3, 16)
        self.assertEqual(seen, [])
        node._can_driver.send = send
        node.broadcast(dronecan.uavcan.protocol.debug.KeyValue(key='k', value=1.0))
        self.assertEqual(seen, ['tx'])


class Running(VirtualBusMixin, unittest.TestCase):
    """Spinning, periodic calls, the scheduler and make_node."""

    def test_spin_counts_every_frame(self):
        from sfwa_dronecan.vbus import VirtualBus
        dc = self.dronecan
        bus = VirtualBus()                         # nodes on the real clock: spin() waits it out
        a, b = self.Node(bus.attach(), node_id=10), self.Node(bus.attach(), node_id=20)
        for i in range(3):
            a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k%d' % i, value=i))
        # The first read takes one frame; the rest arrive in later iterations of the same spin.
        self.assertEqual(b.spin(0.05), 3)

    def test_periodic_needs_positive_period(self):
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        for bad in (0, -1, 0.0):
            with self.assertRaises(ValueError, msg=bad):
                node.periodic(bad, lambda: None)
        node.periodic(0.5, lambda: None).remove()

    def test_periodic_skips_missed_deadlines(self):
        from dronecan.node import Scheduler
        now = [0.0]
        s = Scheduler(clock=lambda: now[0])
        calls = []
        s.periodic(1.0, lambda: calls.append(now[0]))
        counts = []
        for t in (1.0, 1000.5, 1001.0, 1001.5):        # suspended for 999 s after the first call
            now[0] = t
            s._poll_scheduler_and_get_next_deadline()
            counts.append(len(calls))
        self.assertEqual(counts, [1, 2, 3, 3])          # one call for the gap, then on the old phase

    def test_scheduler_with_no_events_has_no_deadline(self):
        from dronecan.node import Scheduler
        now = [0.0]
        s = Scheduler(clock=lambda: now[0])
        self.assertIsNone(s._poll_scheduler_and_get_next_deadline())         # nothing registered
        calls = []
        s.defer(0.5, lambda: calls.append(now[0]))
        self.assertEqual(s._poll_scheduler_and_get_next_deadline(), 0.5)
        now[0] = 1.0
        self.assertIsNone(s._poll_scheduler_and_get_next_deadline())         # the last event ran
        self.assertEqual(calls, [1.0])

    def test_make_node_closes_the_driver_when_the_node_fails(self):
        from unittest import mock
        import dronecan.node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        drv = VirtualBus(VirtualClock()).attach()
        with mock.patch.object(dronecan.node.driver, 'make_driver', lambda name, **kw: drv):
            with self.assertRaises(Exception):
                dronecan.node.make_node('vbus:test', node_id=128)             # out of range
        self.assertTrue(drv._closed)


if __name__ == '__main__':
    unittest.main()
