"""Serialization through the C core: a schema blob for a set of types, and value-list calls.

There is no Python serializer.  Python values become the C API's flat value list (one value per
primitive, a COUNT before each dynamic array's items, a TAG before a union's field) and the C
interpreter does the layout, cast modes, TAO and float16.
"""
import ctypes
import threading

from .. import dsdl, schema
from . import native

BOOL, UINT, INT, FLOAT, COUNT, TAG = 1, 2, 3, 4, 5, 6
PART_REQUEST, PART_RESPONSE = 0, 1

ERRORS = {
    -1: 'bad argument', -2: 'schema rejected', -3: 'payload too short', -4: 'union tag out of range',
    -5: 'array longer than its maximum', -6: 'buffer too small', -7: 'values do not match the type',
    -8: 'nesting too deep', -9: 'no layout',
}


class CodecError(ValueError):
    def __init__(self, code, what=''):
        self.code = code
        ValueError.__init__(self, '%s%s (%d)' % (what + ': ' if what else '', ERRORS.get(code, 'error'), code))


def closure(types):
    """The types plus every type they contain, in a stable order."""
    chosen = {}

    def visit(t):
        if t.full_name in chosen:
            return
        chosen[t.full_name] = t
        for n in t.nested():
            visit(n)

    for t in types:
        visit(t)
    return [chosen[n] for n in sorted(chosen)]


class Codec:
    """A schema blob for a closed set of dsdl.Compound types."""

    def __init__(self, types):
        self.types = closure(types)
        self.blob = schema.build(self.types, names=True, ids=False)
        self.index = {t.full_name: i for i, t in enumerate(self.types)}
        self._limits = {}       # (type name, part): (maximum bytes, maximum bits), worked out once
        self._lib = native.lib()
        r = self._lib.dcpy_schema_check(self.blob, len(self.blob))
        if r != 0:
            raise CodecError(r, 'schema')

    def _limit(self, t, part):
        key = t.full_name, part
        limit = self._limits.get(key)
        if limit is None:
            p = t.response if part == PART_RESPONSE else t.request
            limit = self._limits[key] = p.max_bytes(tao=False), p.max_bitlen(tao=False)
        return limit

    def type_index(self, t):
        return self.index[t.full_name]

    def encode(self, t, part, values, tao):
        """Encode a value list.  Returns (payload bytes, exact bit length)."""
        lib = self._lib
        n = len(values)
        arr = (native.Value * max(n, 1))()
        for i, (kind, v) in enumerate(values):
            arr[i].kind = kind
            if kind == FLOAT:
                arr[i].v.f = v
            elif kind == INT:
                arr[i].v.i = v
            else:
                arr[i].v.u = v
        cap = self._limit(t, part)[0] + 16
        out = (ctypes.c_uint8 * cap)()
        bits = ctypes.c_uint32()
        r = lib.dcpy_encode(self.blob, len(self.blob), self.index[t.full_name], part, arr, n, out, cap,
                            1 if tao else 0, ctypes.byref(bits))
        if r < 0:
            raise CodecError(r, 'encoding %s' % t.full_name)
        return bytes(out[:r]), bits.value

    def decode(self, t, part, data, tao):
        """Decode a payload.  Returns (value list, bits read)."""
        lib = self._lib
        data = bytes(data)
        # Values for the payload at hand, not for the type's largest instance (a uint64[<=65535]
        # would take millions of them for one element): one per payload bit covers every
        # primitive, and a payload that needs more (counts, tags, empty structures) grows it on
        # "buffer too small" (sfwa-dronecan).
        cap = min(self._limit(t, part)[1], 8 * len(data)) + 16
        while True:
            arr = (native.Value * cap)()
            count, bits = ctypes.c_uint32(), ctypes.c_uint32()
            r = lib.dcpy_decode(self.blob, len(self.blob), self.index[t.full_name], part, data, len(data), arr, cap,
                                ctypes.byref(count), 1 if tao else 0, ctypes.byref(bits))
            if r == -6 and cap < (1 << 24):
                cap *= 4
                continue
            if r < 0:
                raise CodecError(r, 'decoding %s' % t.full_name)
            out = []
            for i in range(count.value):
                k = arr[i].kind
                out.append((k, arr[i].v.f if k == FLOAT else arr[i].v.i if k == INT else arr[i].v.u))
            return out, bits.value


class CodecCache:
    """One Codec per distinct set of types, built on demand (thread-safe)."""

    def __init__(self):
        self._lock = threading.Lock()
        self._by_type = {}

    def for_type(self, t):
        key = id(t)
        c = self._by_type.get(key)
        if c is None or c[0] is not t:
            with self._lock:
                codec = Codec([t])
                self._by_type[key] = (t, codec)
                return codec
        return c[1]

    def clear(self):
        with self._lock:
            self._by_type.clear()


def crc16(data, crc=0xFFFF):
    data = bytes(data)
    return native.lib().dcpy_crc16(crc, data, len(data))


# ---- Frontend types for ad-hoc definitions (types built in code rather than parsed) ----------

def make_compound(full_name, kind, default_id, request_fields, response_fields=None, request_union=False,
                  response_union=False):
    """A dsdl.Compound from (type, name) pairs whose types are already frontend types."""
    t = dsdl.Compound(full_name, kind, default_id, None)
    for name, ftype in request_fields:
        t.request.fields.append(dsdl.Field(ftype, name, 0))
    t.request.union = request_union
    if kind == 'service':
        for name, ftype in response_fields or []:
            t.response.fields.append(dsdl.Field(ftype, name, 0))
        t.response.union = response_union
    return t
