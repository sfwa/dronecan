"""Fast path: configuration, pruning, and a differential test against the interpreter.

The differential test decodes the same payloads with the interpreter (struct tier), the
generated decoder and the generated view decoder for every part of every type.  All three must
return the same result, and whatever decoded must re-encode to identical bytes through both the
interpreter and the generated encoder.  Payloads are valid encodings of random values (TAO on
and off), the same with trailing bytes or truncated, and random bytes.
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


if __name__ == '__main__':
    unittest.main()
