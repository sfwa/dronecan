"""Randomised round trips through the C value-list tier for every type in the DSDL set.

Builds the amalgamation as a shared library and drives it with ctypes.  For each type,
part and TAO mode, random in-range values must decode back exactly, re-encode to the same
bytes, and never exceed the type's declared maximum size.
"""

import ctypes
import math
import os
import random
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, dsdl, schema, values as V  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL')
STANDARD_DIRS = [os.path.join(UP, n) for n in ('uavcan', 'dronecan', 'ardupilot', 'com', 'cuav', 'mppt')]
DIRS = STANDARD_DIRS + \
       [os.path.join(ROOT, 'conformance', 'dsdl', 'root'), os.path.join(ROOT, 'conformance', 'dsdl', 'conformance')]
ITERATIONS = int(os.environ.get('DC_ROUNDTRIP_ITERATIONS', '25'))


class Value(ctypes.Structure):
    class _V(ctypes.Union):
        _fields_ = [('u', ctypes.c_uint64), ('i', ctypes.c_int64), ('f', ctypes.c_double)]
    _fields_ = [('kind', ctypes.c_uint8), ('v', _V)]


class Schema(ctypes.Structure):
    _fields_ = [('blob', ctypes.c_void_p), ('size', ctypes.c_uint32), ('fields', ctypes.c_void_p),
                ('tag_size', ctypes.c_uint8)]


def build_library(tmp):
    ns = dsdl.load(DIRS)
    types = schema.select_types(ns)
    header, source = cgen.generate(ns, types, names=True)
    cgen.write(tmp, header, source)
    ext = '.dylib' if sys.platform == 'darwin' else '.so'
    lib = os.path.join(tmp, 'libdronecan' + ext)
    subprocess.check_call([os.environ.get('CC', 'cc'), '-std=c11', '-O1', '-shared', '-fPIC',
                           os.path.join(tmp, 'dronecan.c'), '-o', lib])
    return ns, types, ctypes.CDLL(lib)


def random_value(rng, ftype):
    if ftype.category == 'compound':
        return random_part(rng, ftype.request)
    if ftype.category == 'array':
        n = ftype.max_size if ftype.mode == 'static' else rng.randint(0, min(ftype.max_size, rng.choice([3, 16, 300])))
        return [random_value(rng, ftype.element) for _ in range(n)]
    if ftype.kind == 'bool':
        return rng.random() < 0.5
    if ftype.kind in ('uint', 'int'):
        lo, hi = ftype.value_range()
        return rng.choice([lo, hi, rng.randint(lo, hi)])
    while True:
        if ftype.bitlen == 16:
            x = struct.unpack('<e', struct.pack('<H', rng.getrandbits(16)))[0]
        elif ftype.bitlen == 32:
            x = struct.unpack('<f', struct.pack('<I', rng.getrandbits(32)))[0]
        else:
            x = struct.unpack('<d', struct.pack('<Q', rng.getrandbits(64)))[0]
        if not math.isnan(x):
            return x


def random_part(rng, part):
    if part.union:
        f = rng.choice(part.fields)
        return {f.name: random_value(rng, f.type)}
    return {f.name: random_value(rng, f.type) for f in part.fields if f.name is not None}


def same(a, b):
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return a == b and math.copysign(1, a) == math.copysign(1, b)
    return a == b


class RoundTrip(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.ns, cls.types, cls.lib = build_library(cls.tmp)
        cls.schema = Schema.in_dll(cls.lib, 'dronecan_schema')
        for fn in ('dc_encode_values', 'dc_decode_values'):
            getattr(cls.lib, fn).restype = ctypes.c_int32
        cls.lib.dc_type_max_size.restype = ctypes.c_uint32

    def encode(self, idx, part, vals, tao):
        arr = (Value * max(len(vals), 1))()
        for i, (k, v) in enumerate(vals):
            arr[i].kind = k
            if k == V.FLOAT:
                arr[i].v.f = v
            elif k == V.INT:
                arr[i].v.i = v
            else:
                arr[i].v.u = v
        out = (ctypes.c_uint8 * 16384)()
        n = self.lib.dc_encode_values(ctypes.byref(self.schema), ctypes.c_uint16(idx), part, arr,
                                      ctypes.c_size_t(len(vals)), out, ctypes.c_size_t(16384), ctypes.c_bool(tao))
        self.assertGreaterEqual(n, 0, 'encode failed with %d' % n)
        return bytes(out[:n])

    def decode(self, idx, part, payload, tao):
        buf = (ctypes.c_uint8 * max(len(payload), 1)).from_buffer_copy(payload or b'\0')
        arr = (Value * 8192)()
        count = ctypes.c_size_t(0)
        n = self.lib.dc_decode_values(ctypes.byref(self.schema), ctypes.c_uint16(idx), part, buf,
                                      ctypes.c_size_t(len(payload)), arr, ctypes.c_size_t(8192),
                                      ctypes.byref(count), ctypes.c_bool(tao))
        self.assertGreaterEqual(n, 0, 'decode failed with %d' % n)
        out = []
        for i in range(count.value):
            k = arr[i].kind
            out.append((k, arr[i].v.f if k == V.FLOAT else arr[i].v.i if k == V.INT else arr[i].v.u))
        return n, out

    def test_every_type(self):
        rng = random.Random(1234)
        checked = 0
        for idx, t in enumerate(self.types):
            for slot, (pname, part) in enumerate(t.parts()):
                for tao in (True, False):
                    for _ in range(ITERATIONS):
                        value = random_part(rng, part)
                        vals = V.to_values(t, pname, value)
                        payload = self.encode(idx, slot, vals, tao)
                        self.assertLessEqual(len(payload), self.lib.dc_type_max_size(ctypes.byref(self.schema), idx, slot))
                        used, back = self.decode(idx, slot, payload, tao)
                        self.assertEqual(used, len(payload))
                        decoded = V.from_values(t, pname, back)
                        self.assertTrue(same(value, decoded), '%s %s tao=%s' % (t.full_name, pname, tao))
                        self.assertEqual(self.encode(idx, slot, back, tao), payload)
                        checked += 1
        print('\n%d round trips over %d types' % (checked, len(self.types)), file=sys.stderr)


if __name__ == '__main__':
    unittest.main()
