"""Schema format 4: interned field descriptors with 1- or 2-byte field indices.

The standard set needs only 1-byte indices.  A synthetic set with more than 256 distinct
descriptors switches to 2-byte indices; values round-trip through the C core either way, and
the checker rejects an index past the descriptor table.
"""
import os
import random
import struct
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))
os.environ.setdefault('SFWA_DRONECAN_CACHE', os.path.join(tempfile.gettempdir(), 'sfwa_dronecan_test_cache'))

from sfwa_dronecan import dsdl, schema  # noqa: E402
from sfwa_dronecan.dsdl import crc64we  # noqa: E402
from sfwa_dronecan.runtime import codec  # noqa: E402

UP = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL')


def header(blob):
    return struct.unpack_from('<4sHHIHHQIIIIIIIIII', blob)


def synthetic():
    """A message whose parts hold more than 256 distinct field shapes."""
    shapes = []
    for bits in range(2, 65):
        for cast in ('saturated', 'truncated'):
            shapes.append(dsdl.Primitive('uint', bits, cast))
            shapes.append(dsdl.Primitive('int', bits, cast))
    for n in range(1, 41):
        shapes.append(dsdl.Array(dsdl.Primitive('uint', 8, 'saturated'), 'static', n))
    parts = []
    for k in range(0, len(shapes), 200):
        parts.append(codec.make_compound('syn.Part%d' % k, 'message', None,
                                         [('f%d' % i, s) for i, s in enumerate(shapes[k:k + 200])]))
    root = codec.make_compound('syn.Root', 'message', None, [('p%d' % i, p) for i, p in enumerate(parts)])
    return root, len(shapes)


def random_values(t, rng, out):
    for f in t.request.fields:
        ft = f.type
        if ft.category == 'compound':
            random_values(ft, rng, out)
        elif ft.category == 'array':
            for _ in range(ft.max_size):
                out.append((codec.UINT, rng.randint(0, 255)))
        else:
            lo, hi = ft.value_range()
            v = rng.randint(lo, hi)
            out.append((codec.INT if v < 0 else codec.UINT, v))
    return out


class SchemaFormat(unittest.TestCase):
    def test_standard_set_uses_byte_indices(self):
        ns = dsdl.load([os.path.join(UP, n) for n in ('uavcan', 'dronecan', 'ardupilot', 'com', 'cuav')])
        types = schema.select_types(ns)
        blob = schema.build(types, names=False)
        h = header(blob)
        flags, field_count, desc_count = h[2], h[12], h[16]
        self.assertEqual(h[1], 4)
        self.assertFalse(flags & schema.FLAG_WIDE_INDEX)
        self.assertLess(desc_count, field_count // 4)
        codec.Codec(types)                                   # passes the C checker

    def test_wide_indices_round_trip(self):
        root, shapes = synthetic()
        self.assertGreater(shapes, 256)
        c = codec.Codec([root])
        h = header(c.blob)
        self.assertTrue(h[2] & schema.FLAG_WIDE_INDEX)
        self.assertEqual(h[16], shapes + len(root.request.fields))   # every shape, plus one per nested part
        rng = random.Random(4)
        for tao in (True, False):
            values = random_values(root, rng, [])
            data, _ = c.encode(root, 0, values, tao)
            back, _ = c.decode(root, 0, data, tao)
            self.assertEqual([v for _, v in back], [v for _, v in values])

    def test_checker_rejects_bad_index(self):
        from sfwa_dronecan.runtime import native
        for root in (synthetic()[0], None):
            if root is None:
                ns = dsdl.load([os.path.join(UP, 'uavcan')])
                types = schema.select_types(ns, ['uavcan.protocol.GetNodeInfo'])
            else:
                types = codec.closure([root])
            blob = bytearray(schema.build(types, names=False))
            h = header(blob)
            wide, off_fields, desc_count = h[2] & schema.FLAG_WIDE_INDEX, h[11], h[16]
            self.assertEqual(native.lib().dcpy_schema_check(bytes(blob), len(blob)), 0)
            if wide:
                struct.pack_into('<H', blob, off_fields, desc_count)
            else:
                blob[off_fields] = desc_count
            struct.pack_into('<Q', blob, 16, crc64we(bytes(blob[schema.HEADER_SIZE:])))
            self.assertEqual(native.lib().dcpy_schema_check(bytes(blob), len(blob)), -2)


if __name__ == '__main__':
    unittest.main()
