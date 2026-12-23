"""Phase 4: the Python package (ctypes binding, pydronecan-compatible API, drivers, virtual bus).

- pydronecan's own test suite runs against the compatibility package;
- the conformance vectors (serialization and transport) run through it;
- nodes on the virtual bus: requests, faults, CAN FD, a C node (generated code and the C node
  services, built as a shared library) getting its ID from the Python allocator, the parameter
  and firmware update clients, strict encoding and the asyncio adapter;
- message objects: arrays, compounds, unions, hashing and JSON.

The other test_python_*, test_apps and test_drivers_* modules cover the package part by part.
"""
import asyncio
import collections
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = os.path.join(ROOT, 'python')
UP = os.path.join(ROOT, 'conformance', 'build', 'upstream')
CONF = os.path.join(ROOT, 'conformance')
sys.path.insert(0, PY)
os.environ.setdefault('SFWA_DRONECAN_CACHE', os.path.join(tempfile.gettempdir(), 'sfwa_dronecan_test_cache'))
os.environ.setdefault('SFWA_DRONECAN_DSDL', os.path.join(UP, 'DSDL'))

import dronecan  # noqa: E402
from dronecan.node import Node  # noqa: E402
from sfwa_dronecan import cgen, config, dsdl as frontend  # noqa: E402
from sfwa_dronecan.vbus import VirtualBus, VirtualClock, Faults, CNodeLibrary  # noqa: E402
import sfwa_dronecan.aio as aio  # noqa: E402

CC = os.environ.get('CC', 'cc')
ENV = dict(os.environ, PYTHONPATH=PY)

# pydronecan's test asserts its own int64 saturation bug (2**63, which int64 cannot hold).
PYDRONECAN_EXPECTED_FAILURES = {'test_signed_saturated_64bit (test_transport.TestCast)'}


def _old_test_name(name):
    """'name (module.Class)': Python 3.11 and later print 'name (module.Class.name)'."""
    test, _, where = name.partition(' ')
    if where.endswith('.' + test + ')'):
        where = where[:-len(test) - 2] + ')'
    return test + ' ' + where


class PydronecanSuite(unittest.TestCase):
    def test_pydronecan_tests(self):
        src = os.path.join(UP, 'pydronecan', 'test')
        if not os.path.isdir(src):
            self.skipTest('pydronecan sources not fetched (conformance/run.py)')
        tmp = tempfile.mkdtemp()
        shutil.copytree(src, os.path.join(tmp, 'pydronecan', 'test'))
        os.symlink(os.path.join(UP, 'DSDL'), os.path.join(tmp, 'DSDL'))
        r = subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-v', '-s', 'test'],
                           cwd=os.path.join(tmp, 'pydronecan'), env=ENV, capture_output=True, text=True)
        out = r.stderr
        failed = {_old_test_name(line.split(':', 1)[1].strip()) for line in out.splitlines()
                  if line.startswith(('FAIL:', 'ERROR:'))}
        ran = [line for line in out.splitlines() if line.startswith('Ran ')]
        self.assertTrue(ran, out[-2000:])
        self.assertEqual(failed, PYDRONECAN_EXPECTED_FAILURES, out[-4000:])


class ConformanceVectors(unittest.TestCase):
    def _lib(self):
        sys.path.insert(0, os.path.join(CONF, 'lib'))
        import compare
        import report
        return compare, report

    def test_serialization(self):
        compare, _ = self._lib()
        out = os.path.join(tempfile.mkdtemp(), 'ser.json')
        subprocess.run([sys.executable, os.path.join(CONF, 'harness', 'pydronecan_harness.py'), PY,
                        os.path.join(CONF, 'vectors', 'serialization.json'), out,
                        os.path.join(CONF, 'dsdl', 'root'), os.path.join(CONF, 'dsdl', 'conformance')],
                       env=ENV, check=True, capture_output=True)
        with open(os.path.join(CONF, 'vectors', 'serialization.json')) as f:
            cases = json.load(f)['cases']
        with open(out) as f:
            res = json.load(f)['cases']
        outcomes = collections.Counter()
        fails = []
        for c in cases:
            o, d = compare.check_case(c, res[c['id']])
            outcomes[o] += 1
            if o == 'fail':
                fails.append((c['id'], d))
        self.assertEqual(fails, [])
        self.assertGreater(outcomes['pass'], 100)

    def test_transport(self):
        _, report = self._lib()
        out = os.path.join(tempfile.mkdtemp(), 'tra.json')
        subprocess.run([sys.executable, os.path.join(CONF, 'harness', 'compat_transport.py'), PY,
                        os.path.join(CONF, 'vectors', 'transport.json'), out], env=ENV, check=True,
                       capture_output=True)
        with open(os.path.join(CONF, 'vectors', 'transport.json')) as f:
            cases = json.load(f)['cases']
        with open(out) as f:
            res = json.load(f)['cases']
        fails = []
        for case in cases:
            o, d = (report.outcome_tx if case['kind'] == 'tx' else report.outcome_rx)(case, res.get(case['id']))
            if o != 'pass':
                fails.append((case['id'], o, d))
        self.assertEqual(fails, [])


def sim_node_library(tmp):
    """tests/sim_node.c with generated code and the node services, as a shared library."""
    ns = frontend.load([os.path.join(UP, 'DSDL', 'uavcan')])
    types = {n: config.parse_spec('both') for n in ('uavcan.protocol.NodeStatus', 'uavcan.protocol.GetNodeInfo',
                                                    'uavcan.protocol.dynamic_node_id.Allocation')}
    cfg = config.Config('full', 'classic', False, types, services=('node', 'allocation'))
    header, source = cgen.generate(ns, config.Plan(ns, cfg))
    cgen.write(tmp, header, source)
    ext = '.dylib' if sys.platform == 'darwin' else '.so'
    lib = os.path.join(tmp, 'libsimnode' + ext)
    subprocess.check_call([CC, '-std=c11', '-O1', '-shared', '-fPIC', '-I' + tmp,
                           os.path.join(ROOT, 'tests', 'sim_node.c'), os.path.join(tmp, 'dronecan.c'), '-o', lib])
    return lib


class VirtualBusNodes(unittest.TestCase):
    def setUp(self):
        self.clock = VirtualClock()

    def bus(self, **kw):
        return VirtualBus(self.clock, **kw)

    def node(self, bus, node_id=None, **kw):
        return Node(bus.attach(), node_id=node_id, clock=self.clock, **kw)

    def test_request_and_monitoring(self):
        bus = self.bus()
        info = dronecan.uavcan.protocol.GetNodeInfo.Response(name='org.sfwa.server')
        a = self.node(bus, 10, node_info=info)
        b = self.node(bus, 20)
        mon = self.node(bus)
        seen = []
        mon.add_transfer_hook(lambda t: seen.append((t.source_node_id, t.dest_node_id,
                                                     t.payload._type.full_name, t.request_not_response)))
        got = []
        b.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 10, got.append)
        bus.run(1.5, nodes=[a, b, mon])
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0].response.name, 'org.sfwa.server')
        self.assertEqual(got[0].transfer.source_node_id, 10)
        # The passive monitor sees both halves of the service exchange between two other nodes.
        self.assertIn((20, 10, 'uavcan.protocol.GetNodeInfo', True), seen)
        self.assertIn((10, 20, 'uavcan.protocol.GetNodeInfo', False), seen)
        self.assertIn((10, None, 'uavcan.protocol.NodeStatus', False), seen)

    def test_faults(self):
        bus = self.bus(faults=Faults(duplicate=0.2, reorder=0.0, loss=0.0), seed=3)
        a = self.node(bus, 10, node_info=dronecan.uavcan.protocol.GetNodeInfo.Response(name='x' * 80))
        b = self.node(bus, 20)
        ok = []
        b.periodic(0.1, lambda: b.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 10,
                                          lambda e: ok.append(e is not None and e.response.name == 'x' * 80)))
        bus.run(3.0, nodes=[a, b])
        self.assertTrue(ok and all(ok), ok)          # duplicated frames never corrupt or repeat a transfer
        self.assertGreater(b.transport_stats().rx_errors, 0)

    def test_loss_times_out(self):
        bus = self.bus(faults=Faults(loss=1.0))
        a = self.node(bus, 10)
        b = self.node(bus, 20)
        got = []
        b.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 10, got.append, timeout=0.5)
        bus.run(1.0, nodes=[a, b])
        self.assertEqual(got, [None])

    def test_canfd(self):
        bus = self.bus()
        a = self.node(bus, 10, send_canfd=True)
        b = self.node(bus, 20)
        got = []
        b.add_handler(dronecan.uavcan.protocol.debug.LogMessage, lambda e: got.append(e))
        a.broadcast(dronecan.uavcan.protocol.debug.LogMessage(source='sfwa', text='t' * 90))
        bus.run(0.1, nodes=[a, b])
        self.assertEqual(len(got), 1)
        self.assertTrue(got[0].transfer.canfd)
        self.assertEqual(got[0].message.text, 't' * 90)
        self.assertEqual(got[0].message.source, 'sfwa')

    def test_c_node_allocation_and_info(self):
        tmp = tempfile.mkdtemp()
        lib = sim_node_library(tmp)
        bus = self.bus()
        server = self.node(bus, 127)
        monitor = dronecan.app.node_monitor.NodeMonitor(server)
        allocator = dronecan.app.dynamic_node_id.CentralizedServer(server, monitor)
        c = CNodeLibrary(bus, lib)
        bus.run(6.0, nodes=[server])
        c.lib.sim_node_id.restype = __import__('ctypes').c_uint8
        nid = c.lib.sim_node_id()
        self.assertTrue(1 <= nid <= 125, nid)
        bus.run(3.0, nodes=[server])
        self.assertTrue(monitor.exists(nid))
        entry = monitor.get(nid)
        self.assertIsNotNone(entry.info)
        self.assertEqual(entry.info.name, 'org.sfwa.simc01')
        self.assertEqual(entry.info.software_version.major, 3)
        self.assertIn(nid, [n for _, n in allocator.get_allocation_table()])
        allocator.close()
        monitor.close()

    def test_param_client(self):
        bus = self.bus()
        server = self.node(bus, 42)
        client_node = self.node(bus, 100)
        params = collections.OrderedDict([('ESC_INDEX', 1), ('GAIN', 0.5), ('NAME', 'motor')])
        saved = []

        def getset(e):
            req = e.request
            r = dronecan.uavcan.protocol.param.GetSet.Response()
            names = list(params)
            name = req.name.decode() if len(req.name) else (names[req.index] if req.index < len(names) else None)
            if name is None:
                return r
            if dronecan.get_active_union_field(req.value) not in (None, 'empty') and len(req.name):
                params[name] = getattr(req.value, dronecan.get_active_union_field(req.value))
                if hasattr(params[name], 'decode'):
                    params[name] = params[name].decode()
            r.name = name
            v = params[name]
            if isinstance(v, int):
                r.value.integer_value = v
            elif isinstance(v, float):
                r.value.real_value = v
            else:
                r.value.string_value = v
            return r

        def opcode(e):
            saved.append(e.request.opcode)
            return dronecan.uavcan.protocol.param.ExecuteOpcode.Response(ok=True)

        server.add_handler(dronecan.uavcan.protocol.param.GetSet, getset)
        server.add_handler(dronecan.uavcan.protocol.param.ExecuteOpcode, opcode)
        client = dronecan.app.param_client.ParamClient(client_node, 42)
        result = []
        client.fetch_all(result.append)
        bus.run(1.0, nodes=[server, client_node])
        self.assertEqual([(p.name, p.value) for p in result[0]], [('ESC_INDEX', 1), ('GAIN', 0.5), ('NAME', 'motor')])
        after = []
        client.set('ESC_INDEX', 7, after.append)
        ok = []
        client.save(ok.append)
        bus.run(1.0, nodes=[server, client_node])
        self.assertEqual(after[0].value, 7)
        self.assertEqual(params['ESC_INDEX'], 7)
        self.assertEqual(ok, [True])
        self.assertEqual(saved, [0])

    def test_firmware_update(self):
        tmp = tempfile.mkdtemp()
        image = os.path.join(tmp, 'fw.bin')
        data = bytes((i * 7) & 0xFF for i in range(1000))
        with open(image, 'wb') as f:
            f.write(data)
        bus = self.bus()
        host = self.node(bus, 100)
        dronecan.app.file_server.FileServer(host, [tmp])
        target = self.node(bus, 42, mode=0)
        received = bytearray()
        state = {'path': None, 'server': None}

        def begin(e):
            state['path'] = e.request.image_file_remote_path.path.decode()
            state['server'] = e.request.source_node_id
            target.mode = 3                                          # MODE_SOFTWARE_UPDATE
            read_next()
            return dronecan.uavcan.protocol.file.BeginFirmwareUpdate.Response(error=0)

        def read_next():
            def got(e):
                if e is None:
                    return
                received.extend(e.response.data.to_bytes())
                if len(e.response.data) == 256:
                    read_next()
                else:
                    target.mode = 0                                  # back to operational
            target.request(dronecan.uavcan.protocol.file.Read.Request(
                offset=len(received), path=dronecan.uavcan.protocol.file.Path(path=state['path'])),
                state['server'], got)

        target.add_handler(dronecan.uavcan.protocol.file.BeginFirmwareUpdate, begin)
        done, progress = [], []
        dronecan.app.firmware_update.FirmwareUpdater(host, 42, image, on_done=lambda ok, why: done.append(ok),
                                                     on_progress=lambda off, size: progress.append(off))
        bus.run(6.0, nodes=[host, target])
        self.assertEqual(bytes(received), data)
        self.assertEqual(done, [True])
        self.assertEqual(max(progress), 768)

    def test_asyncio(self):
        clock = self.clock
        bus = self.bus()
        a = self.node(bus, 10, node_info=dronecan.uavcan.protocol.GetNodeInfo.Response(name='async'))
        b = self.node(bus, 20)

        async def main():
            async def run_bus():
                while True:
                    bus.step(0.001, nodes=[a, b])
                    await asyncio.sleep(0)
            runner = asyncio.ensure_future(run_bus())
            try:
                e = await aio.request(b, dronecan.uavcan.protocol.GetNodeInfo.Request(), 10)
                status = await aio.wait_for(b, dronecan.uavcan.protocol.NodeStatus, timeout=5)
                return e.response.name, status.transfer.source_node_id
            finally:
                runner.cancel()
        loop = asyncio.new_event_loop()
        try:
            name, src = loop.run_until_complete(main())
        finally:
            loop.close()
        self.assertEqual((name, src), ('async', 10))
        self.assertGreater(clock(), 1000.0)


class Values(unittest.TestCase):
    def test_cast_modes_in_c(self):
        m = dronecan.uavcan.equipment.esc.RawCommand(cmd=[9000, -9000, 100])
        self.assertEqual(list(m.cmd), [8191, -8192, 100])            # saturated int14
        s = dronecan.uavcan.protocol.NodeStatus(vendor_specific_status_code=0x12345)
        self.assertEqual(s.vendor_specific_status_code, 0xFFFF)      # saturated uint16

    def test_strict(self):
        from dronecan.transport import StrictEncodeError
        m = dronecan.uavcan.equipment.esc.RawCommand(cmd=[9000])
        with self.assertRaises(StrictEncodeError):
            m._payload(True, strict=True)
        ok = dronecan.uavcan.equipment.esc.RawCommand(cmd=[100, -100])
        self.assertEqual(ok._payload(True, strict=True), ok._payload(True))

    def test_equality_and_copy(self):
        import copy
        a = dronecan.uavcan.protocol.NodeStatus(mode=2, uptime_sec=5)
        b = copy.deepcopy(a)
        self.assertEqual(a, b)
        b.uptime_sec = 6
        self.assertNotEqual(a, b)

    def test_roundtrip_every_type(self):
        import random
        rng = random.Random(1)
        count = 0
        for name, t in sorted(dronecan.TYPENAMES.items()):
            for mode in (['request', 'response'] if t.kind == t.KIND_SERVICE else [None]):
                for tao in (True, False):
                    obj = t(_mode=mode) if mode else t()
                    fill(obj, rng)
                    data = obj._payload(tao)
                    back = t(_mode=mode) if mode else t()
                    back._load(data, tao)
                    self.assertEqual(back._payload(tao), data, name)
                    count += 1
        self.assertGreater(count, 200)


def fill(obj, rng):
    """Random in-range values for every field of a CompoundValue."""
    from dronecan.transport import PrimitiveValue, ArrayValue, CompoundValue
    fields = dronecan.get_fields(obj)
    names = [n for n in fields if not n.startswith('_void_')]
    if obj._is_union:
        names = [rng.choice(names)]
    for n in names:
        v = fields[n]
        if isinstance(v, PrimitiveValue):
            setattr(obj, n, rand_scalar(v._type, rng))
        elif isinstance(v, ArrayValue):
            at = v._type
            k = at.max_size if at.mode == at.MODE_STATIC else rng.randint(0, min(at.max_size, 12))
            if isinstance(at.value_type, dronecan.dsdl.CompoundType):
                items = []
                for _ in range(k):
                    item = v.new_item()
                    fill(item, rng)
                    items.append(item)
                v.clear()
                v.extend(items)
            else:
                setattr(obj, n, [rand_scalar(at.value_type, rng) for _ in range(k)])
        elif isinstance(v, CompoundValue):
            fill(v, rng)
            if obj._is_union:
                obj._union_field = n


def rand_scalar(pt, rng):
    if pt.kind == pt.KIND_BOOLEAN:
        return rng.random() < 0.5
    if pt.kind == pt.KIND_FLOAT:
        return rng.choice([0.0, 1.5, -2.25, 1000.0])
    lo, hi = pt.value_range
    if pt.kind == pt.KIND_SIGNED_INT:
        lo, hi = -(1 << (pt.bitlen - 1)), (1 << (pt.bitlen - 1)) - 1
    return rng.randint(lo, hi)


class Messages(unittest.TestCase):
    """Message objects: arrays, compounds, unions, hashing and JSON."""

    def setUp(self):
        self.dronecan = dronecan

    def test_slice_assignment_capacity(self):
        dc = self.dronecan
        m = dc.uavcan.equipment.esc.RawCommand(cmd=[1, 2])
        limit = dc.get_dronecan_data_type(m.cmd).max_size
        with self.assertRaises(IndexError):
            m.cmd[:] = list(range(limit + 1))
        self.assertEqual(list(m.cmd), [1, 2])
        m.cmd[:] = list(range(limit))
        self.assertEqual(len(m.cmd), limit)

    def test_json_string_like_arrays(self):
        from dronecan.introspect import to_json_compatible_object
        dc = self.dronecan
        r = dc.uavcan.protocol.GetNodeInfo.Response(name='org.sfwa.test')
        self.assertEqual(to_json_compatible_object(r)['name'], 'org.sfwa.test')
        r.name = [0x6f, 0x6b, 0x01]                       # not printable: stays a list
        self.assertEqual(to_json_compatible_object(r)['name'], [0x6f, 0x6b, 0x01])

    def test_signed_byte_arrays_print(self):
        """An int8[] is string-like to pydronecan, and a negative element is no character."""
        script = '''
import os, tempfile, dronecan
from dronecan.introspect import to_json_compatible_object
root = os.path.join(tempfile.mkdtemp(), "acme")
os.mkdir(root)
with open(os.path.join(root, "20900.Trim.uavcan"), "w") as f:
    f.write("int8[<=8] trim\\n")
dronecan.load_dsdl(root, exclude_dist=True)
Trim = dronecan.thirdparty.acme.Trim
print(to_json_compatible_object(Trim(trim=[65, -5]))["trim"])
print(dronecan.to_yaml(Trim(trim=[65, -5])).strip().splitlines()[-1])
'''
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script], env=env, capture_output=True, text=True)
        self.assertEqual(r.stdout.splitlines(), ['[65, -5]', 'trim: [65, -5]'], r.stderr)

    def test_messages_unhashable(self):
        dc = self.dronecan
        a = dc.uavcan.protocol.debug.KeyValue(key='k', value=1)
        self.assertEqual(a, dc.uavcan.protocol.debug.KeyValue(key='k', value=1))
        with self.assertRaises(TypeError):
            hash(a)

    def test_static_arrays_keep_their_size(self):
        dc = self.dronecan
        m = dc.uavcan.equipment.ahrs.Solution()
        q = m.orientation_xyzw                          # float16[4]
        del q[0]
        with self.assertRaises(ValueError):             # sent with 4 items: not silently padded
            m._payload(True)
        q.append(0.0)                                   # rebuilt in place (pydronecan's idiom): fine
        m._payload(True)
        q.clear()
        with self.assertRaises(ValueError):
            m._payload(True)
        m.orientation_xyzw = [1.0, 2.0]                 # field assignment pads, visibly
        self.assertEqual(list(m.orientation_xyzw), [1.0, 2.0, 0.0, 0.0])
        m._payload(True)
        with self.assertRaises(AttributeError):
            m.orientation_xyzw = [0.0] * 5
        q = m.orientation_xyzw
        q.from_bytes(b'')                               # from_bytes() pads as well
        self.assertEqual(len(q), 4)

    def test_compound_elements_are_copied(self):
        dc = self.dronecan
        m = dc.uavcan.protocol.param.GetSet.Response()
        cmd = dc.uavcan.equipment.actuator.ArrayCommand()
        item = dc.uavcan.equipment.actuator.Command(actuator_id=1, command_value=0.5)
        cmd.commands.append(item)
        item.actuator_id = 2
        cmd.commands.append(item)
        item.actuator_id = 3
        self.assertEqual([c.actuator_id for c in cmd.commands], [1, 2])
        with self.assertRaises(ValueError):
            cmd.commands.append(m)                      # not an actuator.Command

    def test_strict_union_checks_active_field(self):
        import dronecan
        from dronecan import transport
        v = dronecan.uavcan.protocol.param.Value()
        v.real_value = 1e40                              # not representable in float32
        with self.assertRaises(transport.StrictEncodeError):
            v._payload(True, strict=True)
        transport.switch_union_field(v, 'integer_value')
        v.integer_value = 5
        self.assertEqual(v._payload(True, strict=True), v._payload(True))     # the stale field is not sent
        req = dronecan.uavcan.protocol.param.GetSet.Request(name='x')
        req.value.real_value = 1e40
        transport.switch_union_field(req.value, 'integer_value')
        req.value.integer_value = 7
        req._payload(True, strict=True)
        req.value.integer_value = 1 << 70                # the active field is still checked
        with self.assertRaises(transport.StrictEncodeError):
            req._payload(True, strict=True)

    def test_compound_field_assignment_is_a_copy(self):
        import dronecan as dc
        status = dc.uavcan.protocol.NodeStatus(uptime_sec=5)
        info = dc.uavcan.protocol.GetNodeInfo.Response()
        info.status = status
        status.uptime_sec = 9
        self.assertEqual(info.status.uptime_sec, 5)
        version = dc.uavcan.protocol.SoftwareVersion(major=1)
        hw = dc.uavcan.protocol.HardwareVersion(major=2)
        info.software_version = version
        info.hardware_version = hw
        hw.unique_id[0] = 7                      # a nested array of the assigned value
        self.assertEqual(info.hardware_version.unique_id[0], 0)
        # The copy keeps the type itself (handlers and introspection compare types).
        self.assertIs(dc.get_dronecan_data_type(info.status), dc.get_dronecan_data_type(status))

    def test_a_fresh_union_shows_its_first_field(self):
        import dronecan
        v = dronecan.uavcan.protocol.param.Value()
        from dronecan.introspect import to_json_compatible_object
        self.assertEqual(to_json_compatible_object(v), {'empty': {}})
        self.assertIn('empty', dronecan.to_yaml(v))
        v.integer_value = 7
        self.assertEqual(to_json_compatible_object(v), {'integer_value': 7})


if __name__ == '__main__':
    unittest.main()
