"""Applications (dronecan.app) and the serial tunnel (dronecan.utility.DroneCANSerial)."""

import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import VirtualBusMixin  # noqa: E402


class FileServer(VirtualBusMixin, unittest.TestCase):
    """dronecan.app.file_server."""

    def test_confined_to_roots(self):
        from dronecan.app.file_server import _try_resolve_relative_path as resolve
        tmp = tempfile.mkdtemp()
        root = os.path.join(tmp, 'firmware')
        os.makedirs(os.path.join(root, 'sub'))
        for path in (os.path.join(tmp, 'secret'), os.path.join(root, 'fw.bin'), os.path.join(root, 'sub', 'a.bin')):
            with open(path, 'w') as f:
                f.write('x')
        os.symlink(os.path.join(tmp, 'secret'), os.path.join(root, 'link'))
        self.assertEqual(resolve([root], 'fw.bin'), os.path.realpath(os.path.join(root, 'fw.bin')))
        self.assertEqual(resolve([root], 'sub/../sub/a.bin'), os.path.realpath(os.path.join(root, 'sub', 'a.bin')))
        for bad in ('../secret', os.path.join(tmp, 'secret'), 'link', '..', 'sub/../../secret'):
            self.assertIsNone(resolve([root], bad), bad)
        entry = os.path.join(root, 'fw.bin')            # a lookup entry naming a file
        self.assertIsNotNone(resolve([entry], 'fw.bin'))
        self.assertIsNone(resolve([entry], 'w.bin'))

    def test_get_info_size_without_reading(self):
        import builtins
        dc = self.dronecan
        root = tempfile.mkdtemp()
        with open(os.path.join(root, 'fw.bin'), 'wb') as f:
            f.truncate(256 * 1024 * 1024)                  # sparse: nothing to read
        server, client = self.node(10), self.node(20)
        dc.app.file_server.FileServer(server, [root])
        got = []
        client.request(dc.uavcan.protocol.file.GetInfo.Request(path=dc.uavcan.protocol.file.Path(path='fw.bin')),
                       10, lambda e: got.append(e.response))
        real_open = builtins.open
        reads = []

        class Tracking:
            def __init__(self, f):
                self.f = f

            def __enter__(self):
                return self

            def __exit__(self, *a):
                self.f.close()

            def __getattr__(self, name):
                if name == 'read':
                    reads.append(name)
                return getattr(self.f, name)

        builtins.open = lambda *a, **kw: Tracking(real_open(*a, **kw))
        try:
            self.bus.run(0.5, nodes=[server, client])
        finally:
            builtins.open = real_open
        self.assertEqual(got[0].size, 256 * 1024 * 1024)
        self.assertEqual(reads, [])

    def test_file_server_answers_a_path_that_is_not_utf8(self):
        import logging
        import types
        import dronecan
        from dronecan.app import file_server
        node = types.SimpleNamespace(is_anonymous=False,
                                     add_handler=lambda dt, cb: types.SimpleNamespace(remove=lambda: None))
        server = file_server.FileServer(node, [tempfile.mkdtemp()])
        P = dronecan.uavcan.protocol.file
        for call, req in ((server._get_info, P.GetInfo.Request(path=P.Path(path=b'\xff\xfe.bin'))),
                          (server._read, P.Read.Request(offset=0, path=P.Path(path=b'\xff\xfe.bin')))):
            e = types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=5), request=req)
            with self.assertLogs(file_server.logger, logging.DEBUG):
                resp = call(e)
            self.assertEqual(resp.error.value, resp.error.UNKNOWN_ERROR)


class NodeMonitor(VirtualBusMixin, unittest.TestCase):
    """dronecan.app.node_monitor."""

    def _monitor(self, now):
        import types
        import dronecan
        ns = types.SimpleNamespace
        node = ns(_clock=lambda: now[0], add_handler=lambda *a, **k: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None))
        return dronecan.app.node_monitor.NodeMonitor(node)

    def test_node_monitor_close(self):
        dc = self.dronecan
        server, mon_node = self.node(10), self.node(30)
        before = len(mon_node._handler_dispatcher._handlers)
        monitor = dc.app.node_monitor.NodeMonitor(mon_node)
        self.assertEqual(len(mon_node._handler_dispatcher._handlers), before + 2)
        monitor.close()
        # Both handlers go, the GetNodeInfo response sniffer included.
        self.assertEqual(len(mon_node._handler_dispatcher._handlers), before)
        updates = []
        monitor.add_update_handler(updates.append)
        client = self.node(20)
        server.add_handler(dc.uavcan.protocol.GetNodeInfo, lambda e: dc.uavcan.protocol.GetNodeInfo.Response())
        client.request(dc.uavcan.protocol.GetNodeInfo.Request(), 10, lambda e: None)
        self.bus.run(0.5, nodes=[server, client, mon_node])
        self.assertEqual(updates, [])

    def test_node_monitor_callback_removing_itself_does_not_hide_the_next(self):
        import types
        from dronecan.app.node_monitor import NodeMonitor
        handle = types.SimpleNamespace(remove=lambda: None)
        node = types.SimpleNamespace(add_handler=lambda *a, **k: handle, periodic=lambda *a, **k: handle)
        monitor = NodeMonitor(node)
        seen = []

        def first(event):
            seen.append('first')
            remover.remove()
        remover = monitor.add_update_handler(first)
        monitor.add_update_handler(lambda event: seen.append('second'))
        monitor._call_event_handlers(object())
        monitor._call_event_handlers(object())
        self.assertEqual(seen, ['first', 'second', 'second'])

    def test_node_monitor_announces_a_node_first_seen_by_its_info(self):
        import types
        import dronecan
        ns = types.SimpleNamespace
        node = ns(_clock=lambda: 1.0, add_handler=lambda *a, **k: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None))
        monitor = dronecan.app.node_monitor.NodeMonitor(node)
        events = []
        monitor.add_update_handler(lambda ev: events.append((ev.event_id, ev.entry.node_id)))
        resp = dronecan.uavcan.protocol.GetNodeInfo.Response(name='peer')
        monitor._on_info_response(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), response=resp))
        status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=5)
        monitor._on_node_status(ns(transfer=ns(source_node_id=42, ts_monotonic=1.5), message=status,
                                   node=ns(is_anonymous=False)))
        self.assertEqual(events, [('new', 42), ('info_update', 42)])

    def test_node_monitor_offline_callback_may_look_the_node_up(self):
        import types
        import dronecan
        ns = types.SimpleNamespace
        now = [1.0]
        monitor = self._monitor(now)
        status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=5)
        monitor._on_node_status(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), message=status,
                                   node=ns(is_anonymous=True)))
        seen = []

        def on_event(ev):
            if ev.event_id == ev.EVENT_ID_OFFLINE:
                seen.append(monitor.exists(42))
                with self.assertRaises(KeyError):
                    monitor.get(42)

        monitor.add_update_handler(on_event)
        now[0] = 1.0 + monitor.TIMEOUT + 1
        with self.assertRaises(KeyError):
            monitor.get(42)
        self.assertEqual(seen, [False])

    def test_remote_names_that_are_not_utf8(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        ns = types.SimpleNamespace
        monitor = self._monitor([1.0])
        events = []
        monitor.add_update_handler(lambda ev: events.append(ev.event_id))
        resp = dronecan.uavcan.protocol.GetNodeInfo.Response(name=b'node\xff')
        monitor._on_info_response(ns(transfer=ns(source_node_id=42, ts_monotonic=1.0), response=resp))
        self.assertEqual(events, ['new', 'info_update'])
        r = dronecan.uavcan.protocol.param.GetSet.Response(name=b'p\xfe')
        r.value.string_value = b'v\xff'
        p = ParamClient._param(3, r)
        self.assertEqual((p.name, p.value), ('p�', 'v�'))

    def test_node_monitor_counts_only_queued_info_requests(self):
        import types
        import dronecan
        from dronecan.app.node_monitor import NodeMonitor
        from dronecan.driver.common import TxQueueFullError
        ns = types.SimpleNamespace

        def refuse(*a, **kw):
            raise TxQueueFullError()

        node = ns(add_handler=lambda *a, **kw: ns(remove=lambda: None),
                  periodic=lambda *a: ns(remove=lambda: None), _clock=lambda: 0.0,
                  is_anonymous=False, request=refuse)
        mon = NodeMonitor(node)
        for t in range(1, 2 * NodeMonitor.MAX_RETRIES + 2):          # every request refused
            status = dronecan.uavcan.protocol.NodeStatus(uptime_sec=t)
            with self.assertRaises(TxQueueFullError):
                mon._on_node_status(ns(transfer=ns(ts_monotonic=float(t), source_node_id=42),
                                       message=status, node=node))
        self.assertFalse(mon.get(42).discovered)


class FirmwareUpdate(unittest.TestCase):
    """dronecan.app.firmware_update."""

    def test_firmware_progress_only_from_own_image(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        progress = []
        up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image,
                                                          on_progress=lambda o, n: progress.append(o))

        def read(path, offset):
            t = transport.Transfer()           # as received: the payload is the decoded request
            t.payload = dronecan.uavcan.protocol.file.Read.Request(
                path=dronecan.uavcan.protocol.file.Path(path=path), offset=offset)
            t.source_node_id, t.dest_node_id, t.service_not_message, t.request_not_response = 42, 10, True, True
            t.direction = 'rx'
            up._on_transfer(t)

        read('fw.bin', 100)                   # before the node accepted the update
        up.state = 'updating'
        read('other.bin', 200)                # an unrelated file
        self.assertEqual((progress, up.read_offset, up._saw_update_mode), ([], 0, False))
        read('fw.bin', 300)
        self.assertEqual((progress, up.read_offset), ([300], 300))

    def test_firmware_update_needs_a_successful_read(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        import types
        Read = dronecan.uavcan.protocol.file.Read
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        for error, want in ((Read.Response().error.NOT_FOUND, False), (Read.Response().error.OK, True)):
            clock = VirtualClock()
            node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
            done = []
            up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image, on_done=lambda ok, why: done.append(ok))
            up.state = 'updating'
            req = transport.Transfer()
            req.payload = Read.Request(path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=0)
            req.source_node_id, req.dest_node_id, req.transfer_id = 42, 10, 5
            req.service_not_message, req.request_not_response, req.direction = True, True, 'rx'
            up._on_transfer(req)
            answer = Read.Response()
            answer.error.value = error
            resp = transport.Transfer(payload=answer, source_node_id=10, dest_node_id=42, transfer_id=5,
                                      service_not_message=True, request_not_response=False)   # as Node.respond()
            resp.direction = 'tx'
            up._on_transfer(resp)
            status = dronecan.uavcan.protocol.NodeStatus(mode=dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL)
            up._on_status(types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=42), message=status))
            self.assertEqual(done, [want], error)

    def test_firmware_update_goes_by_the_latest_read(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        import types
        Read = dronecan.uavcan.protocol.file.Read
        OK, NOT_FOUND = Read.Response().error.OK, Read.Response().error.NOT_FOUND
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        status = dronecan.uavcan.protocol.NodeStatus
        cases = (((OK, NOT_FOUND), False, False),       # aborted after a good chunk
                 ((OK, NOT_FOUND), True, False),        # even after the node reported update mode
                 ((NOT_FOUND, OK), False, True))        # the node retried and read on
        for answers, update_mode, want in cases:
            clock = VirtualClock()
            node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
            done = []
            up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image, on_done=lambda ok, why: done.append(ok))
            up.state = 'updating'
            for tid, error in enumerate(answers):
                req = transport.Transfer()
                req.payload = Read.Request(path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=0)
                req.source_node_id, req.dest_node_id, req.transfer_id = 42, 10, tid
                req.service_not_message, req.request_not_response, req.direction = True, True, 'rx'
                up._on_transfer(req)
                answer = Read.Response()
                answer.error.value = error
                resp = transport.Transfer(payload=answer, source_node_id=10, dest_node_id=42, transfer_id=tid,
                                          service_not_message=True, request_not_response=False)
                resp.direction = 'tx'
                up._on_transfer(resp)
            source = types.SimpleNamespace(source_node_id=42)
            if update_mode:
                up._on_status(types.SimpleNamespace(transfer=source,
                                                    message=status(mode=status().MODE_SOFTWARE_UPDATE)))
            up._on_status(types.SimpleNamespace(transfer=source, message=status(mode=status().MODE_OPERATIONAL)))
            self.assertEqual(done, [want], (answers, update_mode))

    def test_firmware_update_needs_the_whole_image(self):
        """A node that reads part of the image and comes back runs what it had before."""
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        import types
        Read = dronecan.uavcan.protocol.file.Read
        folder = tempfile.mkdtemp()
        status = dronecan.uavcan.protocol.NodeStatus(mode=dronecan.uavcan.protocol.NodeStatus().MODE_OPERATIONAL)
        cases = ((600, (0,), False),                    # one read of three
                 (600, (0, 256), False),
                 (600, (0, 256, 512), True),            # the last is short: the end of the file
                 (512, (0, 256), True),                 # a node that knows the size stops here
                 (512, (0, 256, 512), True),            # one that does not reads on, and gets nothing
                 (600, (512, 0, 256), True))            # reads may be answered out of order
        for size, offsets, want in cases:
            image = os.path.join(folder, 'fw.bin')
            with open(image, 'wb') as f:
                f.write(bytes(size))
            clock = VirtualClock()
            node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
            done = []
            up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image,
                                                              on_done=lambda ok, why: done.append((ok, why)))
            up.state = 'updating'
            for tid, offset in enumerate(offsets):
                req = transport.Transfer()
                req.payload = Read.Request(path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=offset)
                req.source_node_id, req.dest_node_id, req.transfer_id = 42, 10, tid
                req.service_not_message, req.request_not_response, req.direction = True, True, 'rx'
                up._on_transfer(req)
                answer = Read.Response(data=bytes(max(0, min(256, size - offset))))
                resp = transport.Transfer(payload=answer, source_node_id=10, dest_node_id=42, transfer_id=tid,
                                          service_not_message=True, request_not_response=False)
                resp.direction = 'tx'
                up._on_transfer(resp)
            up._on_status(types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=42), message=status))
            self.assertEqual([ok for ok, _ in done], [want], (size, offsets, done))
        self.assertEqual(up._image_reads, {})

    def test_firmware_update_ignores_reads_from_other_servers(self):
        import dronecan
        from dronecan import transport
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=10, clock=clock)
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(1000))
        progress = []
        up = dronecan.app.firmware_update.FirmwareUpdater(node, 42, image,
                                                          on_progress=lambda o, n: progress.append(o))
        up.state = 'updating'
        for server in (11, 10):                   # another server's read, then ours
            t = transport.Transfer()
            t.payload = dronecan.uavcan.protocol.file.Read.Request(
                path=dronecan.uavcan.protocol.file.Path(path='fw.bin'), offset=100 * server)
            t.source_node_id, t.dest_node_id, t.transfer_id = 42, server, server
            t.service_not_message, t.request_not_response, t.direction = True, True, 'rx'
            up._on_transfer(t)
        self.assertEqual((progress, sorted(up._image_reads)), ([1000], [10]))

    def test_firmware_updater_unregisters_when_its_request_fails(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), clock=clock)                 # anonymous: no requests
        image = os.path.join(tempfile.mkdtemp(), 'fw.bin')
        with open(image, 'wb') as f:
            f.write(bytes(100))

        def registrations():
            return (len(node._transfer_hook_dispatcher._hooks), len(node._handler_dispatcher._handlers),
                    len(node._scheduler.queue))

        before = registrations()
        with self.assertRaises(Exception):
            dronecan.app.firmware_update.FirmwareUpdater(node, 42, image)
        self.assertEqual(registrations(), before)


class ParamClient(unittest.TestCase):
    """dronecan.app.param_client."""

    def test_param_get_by_name_has_no_index(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        GetSet = dronecan.uavcan.protocol.param.GetSet

        class FakeNode:
            def request(self, payload, target, callback, priority=None, timeout=None):
                r = GetSet.Response(name='speed')
                r.value.integer_value = 3
                callback(types.SimpleNamespace(response=r))

        got = []
        client = ParamClient(FakeNode(), 20)
        client.get('speed', got.append)
        client.get(0, got.append)
        self.assertEqual([(p.index, p.name, p.value) for p in got], [(None, 'speed', 3), (0, 'speed', 3)])

    def test_parameter_enumeration_stops_at_the_last_index(self):
        import types
        import dronecan
        from dronecan.app.param_client import ParamClient
        GetSet = dronecan.uavcan.protocol.param.GetSet
        r = GetSet.Response(name='p')
        r.value.integer_value = 1
        pending, asked = [], []

        class FakeNode:                                # a node with 8192 parameters, answering later
            def request(self, payload, target, callback, priority=None, timeout=None):
                asked.append(payload.index)
                pending.append(lambda: callback(types.SimpleNamespace(response=r)))

        done = []
        client = ParamClient(FakeNode(), 20)
        client.fetch_all(done.append)
        while pending and len(asked) <= 8200:
            pending.pop(0)()
        self.assertEqual([len(p) for p in done], [8192])
        self.assertEqual(asked[-1], 8191)
        for bad in (8192, -1):
            with self.assertRaises(ValueError, msg=bad):
                client.get(bad, done.append)


class Monitors(VirtualBusMixin, unittest.TestCase):
    """The log message monitor and the message collector."""

    def test_log_monitor_reserved_levels(self):
        import types
        import dronecan as dc
        ns = types.SimpleNamespace
        mon = dc.app.log_message_monitor.LogMessageMonitor(ns(add_handler=lambda *a: ns(remove=lambda: None)))
        for level, want, text in ((5, 'ERROR', b'hot'), (2, 'WARNING', b'\xffhot')):   # also not UTF-8
            with self.assertLogs('dronecan.app.log_message_monitor', 'DEBUG') as logs:
                mon._on_message(ns(transfer=ns(source_node_id=3),
                                   message=ns(level=ns(value=level), source=b'esc', text=text)))
            self.assertEqual([r.levelname for r in logs.records], [want], level)
            self.assertIn('hot', logs.output[0])

    def test_collector_length_expires(self):
        dc = self.dronecan
        sender = self.node(10)
        collector_node = self.node(20)
        col = dc.app.message_collector.MessageCollector(collector_node, dc.uavcan.protocol.debug.KeyValue, timeout=1.0)
        sender.broadcast(dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        self.bus.run(0.1, nodes=[sender, collector_node])
        self.assertEqual(len(col), 1)
        self.bus.run(2.0, nodes=[sender, collector_node])
        self.assertEqual(len(col), 0)
        self.assertEqual(list(col), [])


class SerialTunnel(unittest.TestCase):
    """dronecan.utility.DroneCANSerial."""

    def test_serial_closes_its_node(self):
        from dronecan.utility import DroneCANSerial
        s = DroneCANSerial('vbus:review-serial', 5, 0, node_id=100)
        driver = s.node.can_driver
        s.close()
        self.assertIsNone(s.node)
        self.assertTrue(driver._closed)
        s.close()                                            # again: no error

    def test_serial_read_waits_for_timeout(self):
        import time
        from dronecan.utility import DroneCANSerial
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus
        bus = VirtualBus(name=None)
        node = Node(bus.attach(), node_id=100)
        s = DroneCANSerial('unused', 5, 0, node=node, timeout=0.2)
        t0 = time.monotonic()
        self.assertEqual(bytes(s.read(10)), b'')
        self.assertGreaterEqual(time.monotonic() - t0, 0.19)
        s.close()

    def test_serial_tunnel_filters_device(self):
        import types
        from dronecan.utility import DroneCANSerial
        ns = types.SimpleNamespace
        node = ns(add_handler=lambda *a: ns(remove=lambda: None), node_id=100)

        def packet(serial_id, data):
            return ns(transfer=ns(source_node_id=7), message=ns(target_node=100, serial_id=serial_id, buffer=data,
                                                                protocol=ns(protocol=2)))

        for dev, want in ((1, b'one'), (-1, b'onetwo')):
            s = DroneCANSerial(None, 7, dev, node=node)
            s.handle_Targetted(packet(1, b'one'))
            s.handle_Targetted(packet(2, b'two'))
            self.assertEqual(bytes(s.buf), want, dev)
            s.close()

    def test_serial_tunnel_takes_only_its_own_protocol(self):
        import types
        import dronecan
        from dronecan.node import Node
        from dronecan.utility import DroneCANSerial
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        clock = VirtualClock()
        node = Node(VirtualBus(clock).attach(), node_id=100, clock=clock)
        port = DroneCANSerial(None, 10, -1, node=node)
        try:
            for protocol, data in ((0, b'mavlink'), (2, b'serial')):
                m = dronecan.uavcan.tunnel.Targetted()
                m.protocol.protocol = protocol
                m.target_node, m.serial_id, m.buffer = 100, 0, bytearray(data)
                port.handle_Targetted(types.SimpleNamespace(transfer=types.SimpleNamespace(source_node_id=10),
                                                            message=m))
            self.assertEqual(bytes(port.buf), b'serial')
        finally:
            port.close()

    def test_serial_tunnel_keepalive_ignores_wall_clock_steps(self):
        import types
        from unittest import mock
        from dronecan import utility
        ns = types.SimpleNamespace
        clock = {'mono': 100.0, 'wall': 1e9}
        fake_time = ns(monotonic=lambda: clock['mono'], time=lambda: clock['wall'],
                       sleep=lambda s: clock.__setitem__('mono', clock['mono'] + s))
        sent = []
        node = ns(add_handler=lambda *a: ns(remove=lambda: None), node_id=100, spin=lambda t: 0,
                  broadcast=lambda m: sent.append(bytes(m.buffer)))
        with mock.patch.object(utility, 'time', fake_time):
            port = utility.DroneCANSerial(None, 10, 0, node=node, timeout=0.1)
            port.write(b'x')
            clock['wall'] -= 3600                       # NTP steps the clock back an hour
            clock['mono'] += 1.0
            port.read(1)                                # idle for a second: keep the port alive
            port.close()
        self.assertEqual(sent, [b'x', b''])


if __name__ == '__main__':
    unittest.main()
