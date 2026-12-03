"""Fast path: configuration, pruning, and a differential test against the interpreter.

The differential test decodes the same payloads with the interpreter (struct tier), the
generated decoder and the generated view decoder for every part of every type.  All three must
return the same result, and whatever decoded must re-encode to identical bytes through both the
interpreter and the generated encoder.  Payloads are valid encodings of random values (TAO on
and off), the same with trailing bytes or truncated, and random bytes.  TAO arrays ending in
part of an item go through each codec too.
"""

import ctypes
import os
import random
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, HERE)

from sfwa_dronecan import cgen, config, dsdl, fastpath, values as V  # noqa: E402
from sfwa_dronecan.cgen import prefix  # noqa: E402
from test_roundtrip import DIRS, STANDARD_DIRS, Schema, Value, random_part  # noqa: E402
from support import UAVCAN, generate, run_c  # noqa: E402

ITERATIONS = int(os.environ.get('DC_DIFF_ITERATIONS', '12'))
PART_C = {'message': 'DC_PART_MESSAGE', 'request': 'DC_PART_REQUEST', 'response': 'DC_PART_RESPONSE'}


class Configuration(unittest.TestCase):
    def setUp(self):
        self.ns = dsdl.load(STANDARD_DIRS)

    def test_bootloader_pruning(self):
        cfg = config.Config('bootloader', 'classic', False, {
            'uavcan.protocol.file.Read': config.parse_spec('request:encode,response:view')})
        plan = config.Plan(self.ns, cfg)
        names = [t.full_name for t in plan.types]
        self.assertEqual(names, ['uavcan.protocol.file.Error', 'uavcan.protocol.file.Path', 'uavcan.protocol.file.Read'])
        self.assertEqual(plan.part_modes(self.ns.types['uavcan.protocol.file.Path'], 'message'), {'encode'})
        self.assertEqual(plan.part_modes(self.ns.types['uavcan.protocol.file.Error'], 'message'), {'view'})
        f = plan.features
        self.assertTrue(f['wide'])                     # uint40 offset
        self.assertFalse(f['float16'] or f['union'] or f['struct_arrays'])

    def test_view_pointer_only_where_aligned(self):
        spec = {'uavcan.protocol.file.Read': config.parse_spec('response:view')}
        for frame, expect in (('classic', 'ptr'), ('fd', 'plain'), ('both', 'plain')):
            plan = config.Plan(self.ns, config.Config('full', frame, False, spec))
            fp = fastpath.FastPath(plan)
            reps = fp._decide(('uavcan.protocol.file.Read', 'response'))
            self.assertEqual(reps[1], expect, frame)     # data: TAO on classic keeps it byte-aligned

    def test_bad_config(self):
        with self.assertRaises(config.ConfigError):
            config.Config('bootloader', 'both')
        with self.assertRaises(config.ConfigError):
            config.parse_dirs('send')
        with self.assertRaises(config.ConfigError):
            config.Plan(self.ns, config.Config('full', None, False, {'uavcan.protocol.NodeStatus': {'request': {'encode'}}}))


def harness_source(plan, fp):
    out = ['#include <stdio.h>', '#include <stdlib.h>', '#include <string.h>', '#include "dronecan.h"', '',
           'static uint8_t e1[16384], e2[16384], e3[16384];',
           'static int fail(int line, const char* what, long a, long b) {',
           '    printf("line %d: %s: %ld %ld\\n", line, what, a, b); return 1; }', '']
    cases = []
    for i, t in enumerate(plan.types):
        for pname, part in t.parts():
            p = prefix(t, pname)
            vt = fp.view_type(t, pname)
            fn = 'chk_%d_%s' % (i, pname)
            cases.append((i, pname, fn))
            out += ['static int %s(int line, const uint8_t* in, size_t len, bool tao) {' % fn,
                    '    static struct %s a, b; static %s v;' % (p, vt),
                    '    memset(&a, 0, sizeof a); memset(&b, 0, sizeof b); memset(&v, 0, sizeof v);',
                    '    const int32_t ri = dc_decode(&dronecan_schema, %d, %s, in, len, &a, tao);' % (i, PART_C[pname]),
                    '    const int32_t rf = dc_decode_%s(in, len, &b, tao);' % p,
                    '    const int32_t rv = dc_view_%s(in, len, &v, tao);' % p,
                    '    if (ri != rf) return fail(line, "decode", ri, rf);',
                    '    if (ri != rv) return fail(line, "view", ri, rv);',
                    '    if (ri < 0) return 0;',
                    '    const int32_t ni = dc_encode(&dronecan_schema, %d, %s, &a, e1, sizeof e1, tao);' % (i, PART_C[pname]),
                    '    const int32_t nf = dc_encode_%s(&b, e2, tao);' % p,
                    '    const int32_t nx = dc_encode_%s(&a, e3, tao);' % p,
                    '    if (ni != nf || ni != nx) return fail(line, "encode length", ni, nf);',
                    '    if (ni > 0 && (memcmp(e1, e2, (size_t)ni) != 0 || memcmp(e1, e3, (size_t)ni) != 0))',
                    '        return fail(line, "encode bytes", ni, 0);',
                    '    return 0;', '}', '']
    out += ['int main(void) {', '    static char text[40000]; static uint8_t in[16384]; int line = 0, bad = 0;',
            '    while (fgets(text, sizeof text, stdin) != NULL) {',
            '        unsigned type, part, tao; int pos = 0; line++;',
            '        if (sscanf(text, "%u %u %u %n", &type, &part, &tao, &pos) != 3) continue;',
            '        size_t n = 0; for (const char* c = text + pos; c[0] && c[1] && c[0] != \'\\n\'; c += 2) {',
            '            unsigned x; sscanf(c, "%2x", &x); in[n++] = (uint8_t)x; }',
            '        switch (type * 2U + part) {']
    for i, pname, fn in cases:
        out.append('        case %dU: bad += %s(line, in, n, tao != 0U); break;' % (i * 2 + (1 if pname == 'response' else 0), fn))
    out += ['        default: break;', '        }', '    }', '    printf("%d payloads, %d mismatches\\n", line, bad);',
            '    return bad != 0;', '}']
    return '\n'.join(out) + '\n'


class Differential(unittest.TestCase):
    def test_fast_path_matches_interpreter(self):
        tmp = tempfile.mkdtemp()
        ns = dsdl.load(DIRS)
        plan = config.Plan(ns, config.Config('full', 'both', True, None))
        header, source = cgen.generate(ns, plan)
        cgen.write(tmp, header, source)
        cc = os.environ.get('CC', 'cc')
        ext = '.dylib' if sys.platform == 'darwin' else '.so'
        lib_path = os.path.join(tmp, 'libdronecan' + ext)
        subprocess.check_call([cc, '-std=c11', '-O1', '-shared', '-fPIC', os.path.join(tmp, 'dronecan.c'), '-o', lib_path])
        lib = ctypes.CDLL(lib_path)
        lib.dc_encode_values.restype = ctypes.c_int32
        schema = Schema.in_dll(lib, 'dronecan_schema')
        fp = fastpath.FastPath(plan)
        with open(os.path.join(tmp, 'diff.c'), 'w') as f:
            f.write(harness_source(plan, fp))
        exe = os.path.join(tmp, 'diff')
        subprocess.check_call([cc, '-std=c11', '-O1', '-g', '-w', '-fsanitize=address,undefined',
                               '-fno-sanitize-recover=all', '-I' + tmp, os.path.join(tmp, 'diff.c'),
                               os.path.join(tmp, 'dronecan.c'), '-o', exe])
        rng = random.Random(99)
        lines = []
        out = (ctypes.c_uint8 * 16384)()
        for i, t in enumerate(plan.types):
            for slot, (pname, part) in enumerate(t.parts()):
                for tao in (1, 0):
                    for _ in range(ITERATIONS):
                        vals = V.to_values(t, pname, random_part(rng, part))
                        arr = (Value * max(len(vals), 1))()
                        for k, (kind, v) in enumerate(vals):
                            arr[k].kind = kind
                            if kind == V.FLOAT:
                                arr[k].v.f = v
                            elif kind == V.INT:
                                arr[k].v.i = v
                            else:
                                arr[k].v.u = v
                        n = lib.dc_encode_values(ctypes.byref(schema), ctypes.c_uint16(i), slot, arr,
                                                 ctypes.c_size_t(len(vals)), out, ctypes.c_size_t(16384), ctypes.c_bool(tao))
                        self.assertGreaterEqual(n, 0)
                        good = bytes(out[:n])
                        variants = [good, good + bytes(rng.randrange(256) for _ in range(rng.randint(1, 4))),
                                    good[:rng.randint(0, max(n - 1, 0))],
                                    bytes(rng.randrange(256) for _ in range(rng.randint(0, 80)))]
                        for payload in variants:
                            lines.append('%d %d %d %s' % (i, slot, tao, payload.hex()))
        r = subprocess.run([exe], input='\n'.join(lines) + '\n', capture_output=True, text=True)
        print('\n' + r.stdout.strip().splitlines()[-1], file=sys.stderr)
        self.assertEqual(r.returncode, 0, r.stdout[-3000:] + r.stderr[-3000:])

    # Unions inside TAO items: equal-width arms with an invalid tag value (3 arms), with none
    # (4 arms, 2 arms), at odd bit offsets, and as the item itself.
    UNION_DSDL = {
        'U3.uavcan': '@union\nuint6 a\nuint6 b\nuint6 c\n',
        'U4.uavcan': '@union\nuint6 a\nuint6 b\nuint6 c\nuint6 d\n',
        'U2.uavcan': '@union\nuint7 a\nint7 b\n',
        'Holder.uavcan': 'uint3 k\nU3 u\nU4 v\nU2 w\n',
        'Top.uavcan': 'uint8 y\nHolder[<=2] items\n',
        'Top3.uavcan': 'U3[<=1] items\n',
    }

    def test_full_tao_array_trial_item_differential(self):
        """Every type ending in a TAO array of structures, filled to its maximum and followed by
        each prefix of one more valid item, and by random bytes: the fast path's skip worker and
        the interpreter's trial decode must reach the same result (keep the items, too many, or
        a malformed item)."""
        import random
        from tao_cases import tao_struct_tails
        from test_roundtrip import DIRS, random_value
        from sfwa_dronecan import values as V
        from sfwa_dronecan.runtime.codec import Codec, CodecError
        custom = os.path.join(tempfile.mkdtemp(), 'sfwatest')
        os.makedirs(custom)
        for name, text in self.UNION_DSDL.items():
            with open(os.path.join(custom, name), 'w') as f:
                f.write(text)
        dirs = DIRS + [custom]
        ns = dsdl.load(dirs)
        cases = tao_struct_tails(ns)
        self.assertGreater(len(cases), 5)
        rng = random.Random(7)
        payloads = []                                   # (case index, payload)
        for ci, (t, pname, arr) in enumerate(cases):
            part = t.response if pname == 'response' else t.request
            for _ in range(4):
                value = {f.name: random_value(rng, f.type) for f in part.fields if f.name is not None}
                value[part.fields[-1].name] = [random_value(rng, arr.element) for _ in range(arr.max_size)]
                c = Codec([t])
                base, _ = c.encode(t, 1 if pname == 'response' else 0, V.to_values(t, pname, value), True)
                el = arr.element
                item, _ = Codec([el]).encode(el, 0, V.to_values(el, 'message', random_value(rng, el)), False)
                for k in range(len(item) + 1):
                    payloads.append((ci, base + item[:k]))
                payloads.append((ci, base + item + bytes([rng.randrange(256)])))
                for _ in range(8):                      # malformed suffixes
                    payloads.append((ci, base + bytes(rng.randrange(256) for _ in range(rng.randint(1, len(item) + 2)))))
        tmp = tempfile.mkdtemp()
        generate(tmp, {t.full_name: '%s:decode' % pname if t.kind == 'service' else 'decode'
                       for t, pname, _ in cases}, dirs=dirs)
        prog = ['#include <stdio.h>', '#include "dronecan.h"', 'int main(void) {']
        for ci, p in payloads:
            t, pname, _ = cases[ci]
            pre = cgen.prefix(t, pname)
            prog.append('  { static const uint8_t b[] = {%s}; static struct %s m;' % (', '.join(map(str, p)) or '0', pre))
            prog.append('    printf("%%d\\n", (int)dc_decode_%s(b, %d, &m, true)); }' % (pre, len(p)))
        prog += ['  return 0;', '}']
        fast = [int(x) for x in run_c(tmp, '\n'.join(prog) + '\n').split()]
        interp = []
        for ci, p in payloads:
            t, pname, _ = cases[ci]
            try:
                _, bits = Codec([t]).decode(t, 1 if pname == 'response' else 0, p, True)
                interp.append((bits + 7) // 8)
            except CodecError as ex:
                interp.append(ex.code)
        self.assertEqual(fast, interp)
        self.assertIn(-5, fast)                         # some trial items were complete
        self.assertIn(-4, fast)                         # some had a union tag naming no arm


class PartialTaoItems(unittest.TestCase):
    """A TAO array ending in part of an item, through each codec."""

    def test_tao_variable_partial_item(self):
        """Fix2 with one ECEF item (maximum 1) and most of a second, variable-length one."""
        from sfwa_dronecan import values as V
        from sfwa_dronecan.runtime.codec import Codec, CodecError
        ns = dsdl.load([UAVCAN])
        fix2, ecef = ns.types['uavcan.equipment.gnss.Fix2'], ns.types['uavcan.equipment.gnss.ECEFPositionVelocity']

        def zero(part):
            out = {}
            for f in part.fields:
                t = f.type
                if f.name is None:
                    continue
                if t.category == 'compound':
                    out[f.name] = zero(t.request)
                elif t.category == 'array':
                    el = 0.0 if t.element.category == 'primitive' and t.element.kind == 'float' else 0
                    out[f.name] = [] if t.mode == 'dynamic' else [el] * t.max_size
                else:
                    out[f.name] = 0.0 if t.kind == 'float' else (False if t.kind == 'bool' else 0)
            return out

        m, e = zero(fix2.request), zero(ecef.request)
        e['covariance'] = [1.0, 2.0, 3.0]
        m['ecef_position_velocity'] = [e]
        c = Codec([fix2])
        base, _ = c.encode(fix2, 0, V.to_values(fix2, 'message', m), True)
        item, _ = Codec([ecef]).encode(ecef, 0, V.to_values(ecef, 'message', e), False)
        partial, extra = base + item[:-2], base + item     # partial: longer than the item's minimum size
        got = V.from_values(fix2, 'message', c.decode(fix2, 0, partial, True)[0])
        self.assertEqual(len(got['ecef_position_velocity']), 1)
        with self.assertRaises(CodecError):
            c.decode(fix2, 0, extra, True)
        tmp = tempfile.mkdtemp()
        generate(tmp, {'uavcan.equipment.gnss.Fix2': 'decode'})
        prog = ['#include <stdio.h>', '#include "dronecan.h"', 'int main(void) {']
        for name, p in (('partial', partial), ('extra', extra)):
            prog.append('  { static const uint8_t b[] = {%s}; struct uavcan_equipment_gnss_Fix2 m;' % ', '.join(map(str, p)))
            prog.append('    int32_t r = dc_decode_uavcan_equipment_gnss_Fix2(b, sizeof b, &m, true);')
            prog.append('    printf("%d ", r >= 0 ? (int)m.ecef_position_velocity.len : (int)r); }')
        prog += ['  return 0;', '}']
        self.assertEqual(run_c(tmp, '\n'.join(prog) + '\n').split(), ['1', '-5'])

    def test_tao_partial_item_at_maximum(self):
        for codecs in (None, {'uavcan.equipment.actuator.ArrayCommand': 'interpreter'}):
            tmp = tempfile.mkdtemp()
            generate(tmp, {'uavcan.equipment.actuator.ArrayCommand': 'both'}, codecs=codecs)
            out = run_c(tmp, r'''
#include <stdio.h>
#include "dronecan.h"
int main(void) {
    uint8_t b[64];
    for (int i = 0; i < 64; i++) b[i] = (uint8_t)i;
    const int lens[] = {60, 61, 63, 64};
    for (int k = 0; k < 4; k++) {
        struct uavcan_equipment_actuator_ArrayCommand m;
        int32_t r = dc_decode_uavcan_equipment_actuator_ArrayCommand(b, (size_t)lens[k], &m, true);
        printf("%d ", r >= 0 ? (int)m.commands.len : (int)r);
    }
    return 0;
}
''')
            self.assertEqual(out.split(), ['15', '15', '15', '-5'], codecs)


if __name__ == '__main__':
    unittest.main()
