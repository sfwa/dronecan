"""Compiler frontend and generator tests.  Run: python3 -m unittest discover -s tests"""

import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, dsdl, schema  # noqa: E402

STANDARD = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL')


def tree(files):
    """Write {relative path: text} under a temporary directory; return the root namespace path."""
    base = tempfile.mkdtemp()
    for rel, text in files.items():
        path = os.path.join(base, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(textwrap.dedent(text))
    return base


class Errors(unittest.TestCase):
    def expect_error(self, files, fragment):
        base = tree(files)
        roots = sorted({os.path.join(base, p.split('/')[0]) for p in files})
        try:
            with self.assertRaises(dsdl.DsdlError) as cm:
                dsdl.load(roots)
            self.assertIn(fragment, str(cm.exception))
        finally:
            shutil.rmtree(base)

    def test_bad_field_name(self):
        self.expect_error({'ns/A.uavcan': 'uint8 1abc\n'}, 'invalid field name')

    def test_bad_type_name(self):
        self.expect_error({'ns/1bad.uavcan': 'uint8 a\n'}, 'invalid type name')

    def test_constant_overflow(self):
        self.expect_error({'ns/A.uavcan': 'uint8 X = 256\n'}, 'does not fit')

    def test_constant_expression_rejected(self):
        self.expect_error({'ns/A.uavcan': 'uint8 X = 1 + 2\n'}, 'not a literal')

    def test_float16_constant_overflow(self):
        self.expect_error({'ns/A.uavcan': 'float16 X = 70000.0\n'}, 'overflows')

    def test_union_needs_two_fields(self):
        self.expect_error({'ns/A.uavcan': '@union\nuint8 a\n'}, 'at least two')

    def test_union_after_fields(self):
        self.expect_error({'ns/A.uavcan': 'uint8 a\n@union\nuint8 b\n'}, '@union must come before')

    def test_duplicate_name(self):
        self.expect_error({'ns/A.uavcan': 'uint8 a\nuint16 a\n'}, 'duplicate attribute')

    def test_duplicate_id(self):
        self.expect_error({'ns/100.A.uavcan': 'uint8 a\n', 'ns/100.B.uavcan': 'uint8 b\n'}, 'also used by')

    def test_service_id_range(self):
        self.expect_error({'ns/300.S.uavcan': 'uint8 a\n---\nuint8 b\n'}, 'out of range')

    def test_nested_service(self):
        self.expect_error({'ns/200.S.uavcan': 'uint8 a\n---\n', 'ns/A.uavcan': 'S s\n'}, 'cannot be nested')

    def test_recursion(self):
        self.expect_error({'ns/A.uavcan': 'B b\n', 'ns/B.uavcan': 'A a\n'}, 'recursive')

    def test_unknown_type(self):
        self.expect_error({'ns/A.uavcan': 'Missing m\n'}, 'unknown type')

    def test_zero_array(self):
        self.expect_error({'ns/A.uavcan': 'uint8[<1] a\n'}, 'at least 1')

    def test_cast_on_void(self):
        self.expect_error({'ns/A.uavcan': 'saturated void3\n'}, 'void fields cannot')

    def test_bad_bit_length(self):
        self.expect_error({'ns/A.uavcan': 'uint65 a\n'}, '2 to 64')

    def test_unknown_directive(self):
        self.expect_error({'ns/A.uavcan': '@deprecated\nuint8 a\n'}, 'unknown directive')


class Semantics(unittest.TestCase):
    def test_known_signatures(self):
        ns = dsdl.load([os.path.join(STANDARD, 'uavcan')])
        expected = {'uavcan.protocol.NodeStatus': 0x0F0868D0C1A7C6F1,
                    'uavcan.protocol.GetNodeInfo': 0xEE468A8121C46A9E,
                    'uavcan.protocol.dynamic_node_id.Allocation': 0x0B2A812620A11D40,
                    'uavcan.equipment.esc.RawCommand': 0x217F5C87D7EC951D,
                    'uavcan.protocol.debug.LogMessage': 0xD654A48E0C049D75}
        for name, sig in expected.items():
            self.assertEqual(ns.types[name].data_type_signature(), sig, name)

    def test_min_bitlen_spec_examples(self):
        base = tree({'root/D.uavcan': 'bool[<=42] array\n', 'root/Q.uavcan': 'int4 fooz\nfloat64[<=64] array\n',
                     'root/X.uavcan': 'root.Q[<=12] array\n', 'root/A.uavcan': 'uint8 foo\nuint8[<9] array\n',
                     'root/Z.uavcan': 'root.A[<=2] array\n'})
        try:
            ns = dsdl.load([os.path.join(base, 'root')])
            self.assertEqual(ns.types['root.D'].min_bitlen(), 0)            # example E's reasoning
            self.assertFalse(ns.types['root.X'].body.fields[0].type.tao_eligible())   # Q counts as 4 bits
            self.assertTrue(ns.types['root.Z'].body.fields[0].type.tao_eligible())    # A counts as 8 bits
        finally:
            shutil.rmtree(base)

    def test_constants_parsed(self):
        base = tree({'ns/A.uavcan': "uint8 H = 0x1F\nint8 N = -0b101\nfloat32 F = 1575e-2\nuint8 C = 'a'\n"
                                    "bool T = true\nuint8 a\n"})
        try:
            part = dsdl.load([os.path.join(base, 'ns')]).types['ns.A'].body
            self.assertEqual([c.value for c in part.constants], [31, -5, 15.75, 97, True])
        finally:
            shutil.rmtree(base)


class Generator(unittest.TestCase):
    def test_core_copied_verbatim(self):
        from sfwa_dronecan import config
        ns = dsdl.load([os.path.join(STANDARD, 'uavcan')])
        seen = set()
        for profile, frame, extra in (('full', 'both', {}), ('bootloader', 'classic', {}),
                                      ('full', 'both', dict(services=('node', 'allocation'), dsdlc=True,
                                                            canard_shim=True))):
            cfg = config.Config(profile, frame, False, {'uavcan.protocol.NodeStatus': {'*': {'encode', 'decode'}},
                                                        'uavcan.equipment.ahrs.Solution': {'*': {'encode'}}}, **extra)
            header, source = cgen.generate(ns, config.Plan(ns, cfg))
            self.assertEqual(cgen.extract_core(header, cgen.CORE_HEADER), cgen.read_core(cgen.CORE_HEADER))
            for name in [cgen.CORE_INTERNAL] + cgen.CORE_SOURCES:
                text = header if name.endswith('.h') and (cgen.BEGIN_CORE % name) in header else source
                if (cgen.BEGIN_CORE % name) not in text:
                    continue
                seen.add(name)
                region = cgen.extract_core(text, name).splitlines()
                original = cgen.read_core(name).splitlines()
                self.assertEqual(len(region), len(original), name)       # same line count keeps #line exact
                for got, want in zip(region, original):
                    if got == '/* (included above) */':
                        self.assertIn(want, ('#include "dronecan_core.h"', '#include "dc_internal.h"'))
                    else:
                        self.assertEqual(got, want, name)
        self.assertEqual(seen, set([cgen.CORE_INTERNAL] + cgen.CORE_SOURCES))

    def test_selection_pulls_in_nested_types(self):
        ns = dsdl.load([os.path.join(STANDARD, 'uavcan')])
        names = [t.full_name for t in schema.select_types(ns, ['uavcan.protocol.GetNodeInfo'])]
        self.assertIn('uavcan.protocol.NodeStatus', names)
        self.assertIn('uavcan.protocol.HardwareVersion', names)

    def test_compat_reports_signature_change(self):
        old = tree({'ns/100.A.uavcan': 'uint8 a\n'})
        new = tree({'ns/100.A.uavcan': 'uint16 a\n'})
        try:
            r = subprocess.run([sys.executable, '-m', 'sfwa_dronecan', 'compat', '--old', os.path.join(old, 'ns'),
                                '--new', os.path.join(new, 'ns')], capture_output=True, text=True,
                               env=dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python')))
            self.assertEqual(r.returncode, 1)
            self.assertIn('signature changed: ns.A', r.stdout)
            self.assertIn('maximum size changed', r.stdout)
        finally:
            shutil.rmtree(old)
            shutil.rmtree(new)


if __name__ == '__main__':
    unittest.main()
