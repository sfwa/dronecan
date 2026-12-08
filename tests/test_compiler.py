"""Compiler frontend and generator tests: parsing, configuration, feature switches, service parts and C
names.  Run: python3 -m unittest discover -s tests"""

import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from sfwa_dronecan import cgen, config, dsdl, schema  # noqa: E402
from support import CC, WARN, generate, run_c  # noqa: E402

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
                        self.assertIn(want, ('#include "dronecan_core.h"', '#include "dc_internal.h"',
                                             '#include "dc_canard.h"', '#include "dc_services.h"'))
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


class Frontend(unittest.TestCase):
    """Parsing DSDL: literals, comments, IDs and signatures."""

    def test_array_size_literals(self):
        tmp = tempfile.mkdtemp()
        os.makedirs(os.path.join(tmp, 'ns'))
        with open(os.path.join(tmp, 'ns', 'T.uavcan'), 'w') as f:
            f.write('uint8[0x10] a\nuint8[0b10] b\nuint8[+2] c\nuint8[<=0o7] d\nuint8[<0x10] e\n')
        with open(os.path.join(tmp, 'ns', 'Bad.uavcan'), 'w') as f:
            f.write('uint8[1.5] a\n')
        ns = dsdl.Namespace()
        ns.add_root(os.path.join(tmp, 'ns'))
        t = ns.get('ns.T')
        self.assertEqual([(f.type.mode, f.type.max_size) for f in t.request.fields],
                         [('static', 16), ('static', 2), ('static', 2), ('dynamic', 7), ('dynamic', 15)])
        with self.assertRaises(dsdl.DsdlError):
            ns.get('ns.Bad')

    def test_hash_inside_character_literal(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwahash')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20000.Hash.uavcan'), 'w') as f:
            f.write("uint8 HASH = '#'   # a comment\nuint8 QUOTE = '\\''  # it's quoted\nuint8 x  # a field\n")
        ns = dsdl.load([ns_dir])
        t = ns.get('sfwahash.Hash')
        self.assertEqual([(c.name, c.value) for c in t.request.constants], [('HASH', 35), ('QUOTE', 39)])
        self.assertEqual([f.name for f in t.request.fields], ['x'])

    def test_override_signature_range(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwasig')
        os.makedirs(ns_dir)
        path = os.path.join(ns_dir, '20020.Sig.uavcan')
        for value, ok in (('0x1FFFFFFFFFFFFFFFF', False), ('-0x1', False), ('0xCE2B6D6B6BDC0AE8', True)):
            with open(path, 'w') as f:
                f.write('OVERRIDE_SIGNATURE %s\nuint8 x\n' % value)
            if ok:
                t = dsdl.load([ns_dir]).get('sfwasig.Sig')
                self.assertEqual(t.data_type_signature(), 0xCE2B6D6B6BDC0AE8)
            else:
                with self.assertRaises(dsdl.DsdlError, msg=value):
                    dsdl.load([ns_dir])

    def test_message_id_65535(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwamax')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '65535.Max.uavcan'), 'w') as f:
            f.write('uint8 x\n')
        with open(os.path.join(ns_dir, 'NoId.uavcan'), 'w') as f:
            f.write('uint8 y\n')
        ns = dsdl.load([ns_dir])
        cfg = config.Config('full', 'classic', False, {'sfwamax.Max': {'*': {'encode', 'decode'}},
                                                       'sfwamax.NoId': {'*': {'encode', 'decode'}}},
                            {'sfwamax.Max': 'interpreter', 'sfwamax.NoId': 'interpreter'})
        header, source = cgen.generate(ns, config.Plan(ns, cfg))
        cgen.write(tmp, header, source)
        out = run_c(tmp, r"""
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    const int32_t t = dc_type_find(&dronecan_schema, DC_KIND_MESSAGE, 65535);
    printf("%d %d %d %d\n", dc_schema_check(dronecan_schema.blob, dronecan_schema.size), (int)(t >= 0 ? dc_type_id(&dronecan_schema, (uint16_t)t) : -2),
           (int)dc_type_id(&dronecan_schema, DC_TYPE_SFWAMAX_NOID), (int)t);
    return 0;
}
""")
        check, found_id, noid, t = out.split()
        self.assertEqual((check, found_id, noid), ('0', '65535', '-1'))


class Configuration(unittest.TestCase):
    """Configuration files."""

    def test_wildcard_with_part_override_round_trips(self):
        import json
        spec = {'uavcan.protocol.file.Read': {'*': {'encode'}, 'response': {'decode'}}}
        cfg = config.Config('full', 'classic', False, spec)
        path = os.path.join(tempfile.mkdtemp(), 'c.json')
        with open(path, 'w') as f:
            json.dump(cfg.to_json(), f)
        back = config.Config.from_json(path)
        self.assertEqual(back.requested, spec)


class Features(unittest.TestCase):
    """Feature switches in the generated build."""

    def test_nonnegative_int_in_narrow_build(self):
        tmp = tempfile.mkdtemp()
        h = generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, codecs={'uavcan.protocol.NodeStatus': 'interpreter'})
        self.assertIn('#define DC_FEATURE_WIDE 0', h)
        out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    dc_value_t v[5] = {{DC_VALUE_INT, {.i = 3000000000LL}}, {DC_VALUE_UINT, {.u = 0}}, {DC_VALUE_UINT, {.u = 0}},
                       {DC_VALUE_UINT, {.u = 0}}, {DC_VALUE_UINT, {.u = 0}}};
    uint8_t out[16];
    dc_encode_values(&dronecan_schema, 0, DC_PART_MESSAGE, v, 5, out, sizeof out, true);
    printf("%u\n", (unsigned)(out[0] | (out[1] << 8) | (out[2] << 16) | ((uint32_t)out[3] << 24)));
    return 0;
}
''')
        self.assertEqual(out.strip(), '3000000000')

    def test_value_api_per_direction(self):
        for direction, present, absent in (('encode', 'dc_encode_values', 'dc_decode_values'),
                                           ('decode', 'dc_decode_values', 'dc_encode_values')):
            tmp = tempfile.mkdtemp()
            h = generate(tmp, {'uavcan.protocol.NodeStatus': direction},
                         codecs={'uavcan.protocol.NodeStatus': 'interpreter'})
            body = h[h.index('#if DC_FEATURE_VALUES'):]
            subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o',
                                                 os.path.join(tmp, 'x.o')])
            nm = subprocess.run(['nm', os.path.join(tmp, 'x.o')], capture_output=True, text=True).stdout
            self.assertIn(present, nm, direction)
            self.assertNotIn(absent + '\n', nm.replace('_bits', ''), direction)
            self.assertIn(absent, body)                  # declared, but only under its direction's switch

    def test_reflective_switch(self):
        tmp = tempfile.mkdtemp()
        h = generate(tmp, {'uavcan.protocol.NodeStatus': 'both'}, codecs={'uavcan.protocol.NodeStatus': 'interpreter'},
                     reflective=False)
        self.assertIn('#define DC_FEATURE_VALUES 0', h)
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o', os.path.join(tmp, 'x.o')])


class ServiceParts(unittest.TestCase):
    """Generating one part of a service type."""

    def test_service_parts(self):
        for spec in ('request:encode', 'response:decode', 'request:decode+view'):
            for codecs in (None, {'uavcan.protocol.file.Read': 'interpreter'}):
                tmp = tempfile.mkdtemp()
                generate(tmp, {'uavcan.protocol.file.Read': spec}, codecs=codecs)
                subprocess.check_call([CC] + WARN + ['-c', os.path.join(tmp, 'dronecan.c'), '-o',
                                                     os.path.join(tmp, 'x.o')])

    def test_service_part_schema_passes_check(self):
        for spec in ('request:encode', 'response:decode'):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.protocol.file.Read': spec}, codecs={'uavcan.protocol.file.Read': 'interpreter'})
            out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) { printf("%d\n", dc_schema_check(dronecan_schema.blob, dronecan_schema.size)); return 0; }
''')
            self.assertEqual(out.strip(), '0', spec)


class CNames(unittest.TestCase):
    """DSDL names that are C keywords or collide once generated."""

    def test_c_keyword_field_names(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwakw')
        os.makedirs(ns_dir)
        with open(os.path.join(ns_dir, '20001.Keywords.uavcan'), 'w') as f:
            f.write('uint8 switch\nfloat32 class\nuint8[<4] default\nuint16 x\n')
        with open(os.path.join(ns_dir, 'Choice.uavcan'), 'w') as f:
            f.write('@union\nuint8 int\nuint16 new\n')
        with open(os.path.join(ns_dir, '20002.Holder.uavcan'), 'w') as f:
            f.write('Choice choice\nuint8 delete\n')
        for codecs in (None, {'sfwakw.Keywords': 'fast', 'sfwakw.Holder': 'fast'}):
            out = tempfile.mkdtemp()
            generate(out, {'sfwakw.Keywords': 'both', 'sfwakw.Holder': 'both'}, dirs=[ns_dir], codecs=codecs)
            got = run_c(out, r"""
#include <stdio.h>
#include <string.h>
#include "dronecan.h"
int main(void) {
    struct sfwakw_Keywords k, back; memset(&k, 0, sizeof k); memset(&back, 0, sizeof back);
    k.switch_ = 7; k.class_ = 1.5f; k.default_.len = 2; k.default_.data[1] = 9; k.x = 300;
    uint8_t buf[SFWAKW_KEYWORDS_MAX_SIZE];
    int32_t n = dc_encode_sfwakw_Keywords(&k, buf, 1);
    if (n < 0 || dc_decode_sfwakw_Keywords(buf, (size_t)n, &back, 1) < 0) return 2;
    struct sfwakw_Holder h, hb; memset(&h, 0, sizeof h); memset(&hb, 0, sizeof hb);
    h.choice.union_tag = SFWAKW_CHOICE_NEW; h.choice.new_ = 513; h.delete_ = 4;
    uint8_t hbuf[SFWAKW_HOLDER_MAX_SIZE];
    n = dc_encode_sfwakw_Holder(&h, hbuf, 1);
    if (n < 0 || dc_decode_sfwakw_Holder(hbuf, (size_t)n, &hb, 1) < 0) return 3;
    printf("%d %.1f %d %d %d %d %d\n", back.switch_, (double)back.class_, back.default_.len, back.default_.data[1],
           back.x, hb.choice.new_, hb.delete_);
    return 0;
}
""")
            self.assertEqual(got.strip(), '7 1.5 2 9 300 513 4', codecs)
        # Escaping must not make two members collide.
        with open(os.path.join(ns_dir, '20003.Clash.uavcan'), 'w') as f:
            f.write('uint8 switch\nuint8 switch_\n')
        with self.assertRaises(ValueError):
            generate(tempfile.mkdtemp(), {'sfwakw.Clash': 'both'}, dirs=[ns_dir])

    def test_union_and_constant_names_that_collide_in_c(self):
        tmp = tempfile.mkdtemp()
        ns_dir = os.path.join(tmp, 'sfwacase')
        os.makedirs(ns_dir)
        sources = {'Case': '@union\nuint8 x\nuint16 X\n', 'Macro': '@union\nuint8 max_size\nuint16 b\n',
                   'Const': '@union\nuint8 A = 1\nuint8 a\nuint16 b\n', 'Twice': 'uint8 K = 1\nuint8 k = 2\nuint8 v\n',
                   'Fine': '@union\nuint8 x\nuint16 y\n'}
        for i, (name, text) in enumerate(sorted(sources.items())):
            with open(os.path.join(ns_dir, '%d.%s.uavcan' % (20010 + i, name)), 'w') as f:
                f.write(text)
        for name in ('Case', 'Macro', 'Const', 'Twice'):
            with self.assertRaises(ValueError, msg=name):
                generate(tempfile.mkdtemp(), {'sfwacase.' + name: 'both'}, dirs=[ns_dir])
        out = tempfile.mkdtemp()
        generate(out, {'sfwacase.Fine': 'both'}, dirs=[ns_dir])
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(out, 'dronecan.c'), '-o', os.path.join(out, 'x.o')])

    def test_type_names_that_collide_in_c(self):
        tmp = tempfile.mkdtemp()
        for rel, text in (('sfwacol/b_c/20030.D.uavcan', 'uint8 x\n'), ('sfwacol/b/20031.c_D.uavcan', 'uint8 y\n'),
                          ('sfwacol/20032.Foo.uavcan', 'uint8 x\n'), ('sfwacol/20033.FOO.uavcan', 'uint8 y\n'),
                          ('sfwacol/240.Svc.uavcan', 'uint8 x\n---\nuint8 y\n'),
                          ('sfwacol/20034.SvcRequest.uavcan', 'uint8 z\n'),
                          ('sfwacol/20035.Fine.uavcan', 'uint8 z\n')):
            path = os.path.join(tmp, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                f.write(text)
        ns_dir = os.path.join(tmp, 'sfwacol')
        for pair in (('sfwacol.b_c.D', 'sfwacol.b.c_D'), ('sfwacol.Foo', 'sfwacol.FOO'),
                     ('sfwacol.Svc', 'sfwacol.SvcRequest')):
            with self.assertRaises(ValueError, msg=pair):
                generate(tempfile.mkdtemp(), {n: 'both' for n in pair}, dirs=[ns_dir])
        out = tempfile.mkdtemp()
        generate(out, {'sfwacol.b_c.D': 'both', 'sfwacol.Foo': 'both', 'sfwacol.Svc': 'both', 'sfwacol.Fine': 'both'},
                 dirs=[ns_dir])
        subprocess.check_call([CC] + WARN + ['-c', os.path.join(out, 'dronecan.c'), '-o', os.path.join(out, 'x.o')])


class Compat(unittest.TestCase):
    """The compatibility check (python3 -m sfwa_dronecan compat)."""

    def test_compat_sees_changes_under_override_signature(self):
        tmp = tempfile.mkdtemp()
        trees = {'old': 'OVERRIDE_SIGNATURE 0x1234\nuint8 a\nint8 b\n',
                 'new': 'OVERRIDE_SIGNATURE 0x1234\nint8 b\nuint8 a\n',
                 'same': 'OVERRIDE_SIGNATURE 0x1234\nuint8 a\nint8 b\n'}
        for name, text in trees.items():
            d = os.path.join(tmp, name, 'sfwaover')
            os.makedirs(d)
            with open(os.path.join(d, '20050.Pinned.uavcan'), 'w') as f:
                f.write(text)
        env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))

        def compat(a, b):
            return subprocess.run([sys.executable, '-m', 'sfwa_dronecan', 'compat', '--old', os.path.join(tmp, a, 'sfwaover'),
                                   '--new', os.path.join(tmp, b, 'sfwaover')], env=env, capture_output=True, text=True)
        r = compat('old', 'new')
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn('structure changed under OVERRIDE_SIGNATURE: sfwaover.Pinned', r.stdout)
        r = compat('old', 'same')
        self.assertEqual((r.returncode, r.stdout.strip()), (0, '0 incompatible change(s)'), r.stderr)


if __name__ == '__main__':
    unittest.main()
