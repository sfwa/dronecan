"""DSDL in the Python package: loading types into dronecan, and its parser (dronecan.dsdl)."""

import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import ROOT, UAVCAN, VirtualBusMixin  # noqa: E402
from sfwa_dronecan import dsdl  # noqa: E402


class Loading(VirtualBusMixin, unittest.TestCase):
    """Standard, vendor and reloaded types."""

    VENDOR = 'uint8[10000] data\n'

    def _vendor_dir(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwavendor')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20120.Big.uavcan'), 'w') as f:
            f.write(self.VENDOR)
        return ns_dir

    def _python(self, script, *args):
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script] + list(args), env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        return r.stdout.split()

    def test_mppt_loaded_by_default(self):
        dc = self.dronecan
        self.assertTrue(any(n.startswith('mppt.') for n in dc.TYPENAMES))
        self.assertTrue(hasattr(dc, 'mppt'))

    def test_root_namespace_types_exported(self):
        import dronecan
        self.assertEqual(dronecan.uavcan.Timestamp(usec=5).usec, 5)
        self.assertIsNotNone(dronecan.uavcan.CoarseOrientation)
        self.assertIsNotNone(dronecan.uavcan.protocol.NodeStatus)

    def test_python_node_receives_long_vendor_types(self):
        out = self._python("""
import sys
import dronecan
from dronecan.node import Node
from sfwa_dronecan.vbus import VirtualBus, VirtualClock
dronecan.load_dsdl(sys.argv[1])
Big = dronecan.thirdparty.sfwavendor.Big
clock = VirtualClock()
bus = VirtualBus(clock)
a, b = Node(bus.attach(), node_id=10, clock=clock), Node(bus.attach(), node_id=20, clock=clock)
got = []
b.add_handler(Big, lambda e: got.append(len(e.message.data)))
a.broadcast(Big(data=[i & 0xFF for i in range(10000)]), canfd=True)
bus.run(1.0, nodes=[a, b])
print(got)
""", self._vendor_dir())
        self.assertEqual(out, ['[10000]'])

    def test_vendor_only_load_keeps_standard_namespaces(self):
        out = self._python("""
import sys
import dronecan
dronecan.load_dsdl(sys.argv[1], exclude_dist=True)
print(dronecan.uavcan.protocol.NodeStatus().health, dronecan.uavcan.Timestamp().usec,
      'equipment' in dronecan.uavcan.__dict__, dronecan.thirdparty.sfwavendor.Big.full_name,
      dronecan.thirdparty.dronecan is not None and 'protocol' in dronecan.thirdparty.dronecan.__dict__,
      'protocol' in dronecan.dronecan.__dict__)
""", self._vendor_dir())
        self.assertEqual(out, ['0', '0', 'True', 'sfwavendor.Big', 'True', 'True'])

    def test_additive_load_reports_taken_ids(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwaclash')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '341.Fake.uavcan'), 'w') as f:      # NodeStatus's ID
            f.write('uint8 x\n')
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', """
import sys
import dronecan
kind = dronecan.dsdl.CompoundType.KIND_MESSAGE
dronecan.load_dsdl(sys.argv[1], exclude_dist=True)
print(dronecan.DATATYPES[(341, kind)].full_name)
""", ns_dir], env=env, capture_output=True, text=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        # Taken over as pydronecan does (its own tests rely on it), but reported, naming both types.
        self.assertEqual(r.stdout.split(), ['sfwaclash.Fake'])
        self.assertIn('sfwaclash.Fake takes data type ID 341 from uavcan.protocol.NodeStatus', r.stderr)

    def test_large_primitive_arrays_stay_usable(self):
        ns_dir = os.path.join(tempfile.mkdtemp(), 'sfwavendor')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20121.Bits.uavcan'), 'w') as f:
            f.write('bool[<=65535] bits\n')
        script = """
import sys
import dronecan
dronecan.load_dsdl(sys.argv[1])
Bits = dronecan.thirdparty.sfwavendor.Bits
m = Bits()
m.bits = [True] * 40000
m2 = Bits(bits=[1, 0] * 30000)
print(len(m.bits), sum(m.bits), len(m2.bits), sum(m2.bits))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script, ns_dir], env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.stdout.split(), ['40000', '40000', '60000', '30000'], r.stderr[-2000:])

    def test_reloaded_type_leaves_its_old_data_type_id(self):
        first, second = tempfile.mkdtemp(), tempfile.mkdtemp()
        for root, name in ((first, '20121.Foo.uavcan'), (second, '20122.Foo.uavcan')):
            os.makedirs(os.path.join(root, 'sfwavendor'))
            with open(os.path.join(root, 'sfwavendor', name), 'w') as f:
                f.write('uint8 x\n')
        script = """
import os, sys
import dronecan
dronecan.load_dsdl(os.path.join(sys.argv[1], 'sfwavendor'))
dronecan.load_dsdl(os.path.join(sys.argv[2], 'sfwavendor'), exclude_dist=True)
print(sorted(k[0] for k, v in dronecan.DATATYPES.items() if v.full_name == 'sfwavendor.Foo'))
"""
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
        r = subprocess.run([sys.executable, '-c', script, first, second], env=env, capture_output=True, text=True,
                           timeout=120)
        self.assertEqual(r.stdout.split(), ['[20122]'], r.stderr[-2000:])


class Parser(unittest.TestCase):
    """dronecan.dsdl.parser."""

    def test_dsdl_walk_stops_at_a_link_back_to_an_ancestor(self):
        from dronecan.dsdl import parser
        tmp = tempfile.mkdtemp()
        root = os.path.join(tmp, 'ns')
        os.makedirs(os.path.join(root, 'sub'))
        os.makedirs(os.path.join(tmp, 'elsewhere'))
        for path, body in (('ns/T.uavcan', 'uint8 a\n'), ('ns/sub/S.uavcan', 'uint8 b\n'),
                           ('elsewhere/U.uavcan', 'uint8 c\n')):
            with open(os.path.join(tmp, path), 'w') as f:
                f.write(body)
        os.symlink(root, os.path.join(root, 'sub', 'up'))                 # a cycle
        os.symlink(os.path.join(tmp, 'elsewhere'), os.path.join(root, 'ext'))   # a link out: followed
        names = sorted(t.full_name for t in parser.parse_namespaces([root]))
        self.assertEqual(names, ['ns.T', 'ns.ext.U', 'ns.sub.S'])

    def test_override_signature_is_the_whole_wire_signature(self):
        from dronecan.dsdl import parser
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwaover')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20050.Wrapped.uavcan'), 'w') as f:
            f.write('OVERRIDE_SIGNATURE 0x0123456789abcdef\n\nuavcan.protocol.NodeStatus status\nuint8 x\n')
        t = [t for t in parser.parse_namespaces([ns_dir], [UAVCAN]) if t.full_name == 'sfwaover.Wrapped'][0]
        front = dsdl.load([ns_dir, UAVCAN]).types['sfwaover.Wrapped']
        self.assertEqual((t.get_data_type_signature(), front.data_type_signature()),
                         (0x0123456789ABCDEF, 0x0123456789ABCDEF))


if __name__ == '__main__':
    unittest.main()
