#
# pydronecan-compatible values and transfers on sfwa-dronecan's C core.  MIT licence.
#
# The classes and helpers keep pydronecan's names and behaviour.  What changed is underneath:
# there is no Python serializer.  Packing, unpacking and cast modes run in the C interpreter
# (through the value-list API), and transfers are split into frames and reassembled by the C
# transport, so Python and firmware share one implementation of the wire format.
#
import collections
import copy
import functools
import math
import struct
import threading
import time

try:
    MutableSequence = collections.abc.MutableSequence
except AttributeError:      # pragma: no cover
    import collections.abc
    MutableSequence = collections.abc.MutableSequence

import dronecan
import dronecan.dsdl as dsdl
import dronecan.dsdl.common as common

from sfwa_dronecan import dsdl as frontend
from sfwa_dronecan.runtime import codec as _codec
from sfwa_dronecan.runtime import transport as _ctransport

BOOL, UINT, INT, FLOAT, COUNT, TAG = _codec.BOOL, _codec.UINT, _codec.INT, _codec.FLOAT, _codec.COUNT, _codec.TAG
U64 = (1 << 64) - 1
I64_MIN, I64_MAX = -(1 << 63), (1 << 63) - 1

long = int


def bchr(x):
    return bytes([x])


# ---- Introspection helpers (pydronecan API) ---------------------------------------------------

def get_dronecan_data_type(obj):
    return obj._type


def is_union(obj):
    if not isinstance(obj, CompoundValue):
        raise ValueError('Only CompoundValue can be union')
    return obj._is_union


def get_active_union_field(obj):
    if not is_union(obj):
        raise ValueError('Object is not a union')
    return obj._union_field


def switch_union_field(obj, value):
    if not is_union(obj):
        raise ValueError('Object is not a union')
    obj._union_field = value


def get_fields(obj):
    if not isinstance(obj, CompoundValue):
        raise ValueError('Only CompoundValue can have fields')
    return obj._fields


def get_constants(obj):
    if not isinstance(obj, CompoundValue):
        raise ValueError('Only CompoundValue can have constants')
    return obj._constants


def is_request(obj):
    return obj._mode == 'request'


def is_response(obj):
    return obj._mode == 'response'


# ---- Bit-string helpers (pydronecan API; formatting only, not serialization) -----------------

def bits_from_bytes(s):
    return "".join(format(c, "08b") for c in s)


def bytes_from_bits(s):
    if len(s) % 8 != 0:
        s += '0' * (8 - len(s) % 8)
    return bytearray(int(s[i:i + 8], 2) for i in range(0, len(s), 8))


def be_from_le_bits(s, bitlen):
    if len(s) < bitlen:
        raise ValueError("Not enough bits; need {0} but got {1}".format(bitlen, len(s)))
    elif len(s) > bitlen:
        s = s[0:bitlen]
    return "".join([s[i:i + 8] for i in range(0, len(s), 8)][::-1])


def le_from_be_bits(s, bitlen):
    if len(s) < bitlen:
        raise ValueError("Not enough bits; need {0} but got {1}".format(bitlen, len(s)))
    elif len(s) > bitlen:
        s = s[len(s) - bitlen:]
    return "".join([s[max(0, i - 8):i] for i in range(len(s), 0, -8)])


def format_bits(s):
    return " ".join(s[i:i + 8] for i in range(0, len(s), 8))


def union_tag_bits_from_num_elements(num_elements):
    return int(math.ceil(math.log(num_elements, 2)))


def array_len_bits_from_max_size(max_size):
    return int(math.ceil(math.log(max_size + 1, 2)))


def enum_mark_last(iterable, start=0):
    it = iter(iterable)
    count = start
    try:
        last = next(it)
    except StopIteration:
        return
    for val in it:
        yield count, False, last
        last = val
        count += 1
    yield count, True, last


def f16_from_f32(float32):
    """float32 -> float16 bits, through the C core's conversion (ties away from zero)."""
    t = dsdl.PrimitiveType(dsdl.PrimitiveType.KIND_FLOAT, 16, dsdl.PrimitiveType.CAST_MODE_TRUNCATED)
    data, _ = _scalar_codec(t).encode(_scalar_frontend(t), 0, [(FLOAT, float(float32))], False)
    return data[0] | (data[1] << 8)


def f32_from_f16(float16):
    t = dsdl.PrimitiveType(dsdl.PrimitiveType.KIND_FLOAT, 16, dsdl.PrimitiveType.CAST_MODE_TRUNCATED)
    values, _ = _scalar_codec(t).decode(_scalar_frontend(t), 0, bytes([float16 & 0xFF, (float16 >> 8) & 0xFF]), False)
    return values[0][1]


# ---- From pydronecan's type model to the frontend's, and codecs for it -----------------------

_FKIND = {dsdl.PrimitiveType.KIND_BOOLEAN: 'bool', dsdl.PrimitiveType.KIND_UNSIGNED_INT: 'uint',
          dsdl.PrimitiveType.KIND_SIGNED_INT: 'int', dsdl.PrimitiveType.KIND_FLOAT: 'float'}
_lock = threading.RLock()
_frontend_cache = {}       # id(compat compound) -> (compat, fingerprint, frontend)
_wrapper_cache = {}        # fingerprint -> frontend wrapper compound
_codecs = _codec.CodecCache()
_shared = {'codec': None, 'types': set()}


def _fingerprint(t, seen=None):
    """A structural key for a compat type (types built in code can change after creation)."""
    if t.category == t.CATEGORY_PRIMITIVE:
        return 'p%d.%d.%d' % (t.kind, t.bitlen, t.cast_mode)
    if t.category == t.CATEGORY_VOID:
        return 'v%d' % t.bitlen
    if t.category == t.CATEGORY_ARRAY:
        return 'a%d.%d(%s)' % (t.mode, t.max_size, _fingerprint(t.value_type, seen))
    if t._frontend is not None:
        return 'c#%d' % id(t)
    seen = seen or set()
    if id(t) in seen:
        raise ValueError('recursive type %s' % t.full_name)
    seen = seen | {id(t)}
    parts = []
    for fields, union in _compat_parts(t):
        parts.append('%s[%s]' % ('u' if union else 's', ','.join('%s:%s' % (f.name, _fingerprint(f.type, seen))
                                                                 for f in fields)))
    return 'c%d:%s:%s' % (id(t), t.full_name, '|'.join(parts))


def _compat_parts(t):
    if t.kind == t.KIND_SERVICE:
        return [(t.request_fields, t.request_union), (t.response_fields, t.response_union)]
    return [(t.fields, t.union)]


def _to_frontend_type(t):
    if t.category == t.CATEGORY_PRIMITIVE:
        cast = 'saturated' if t.cast_mode == t.CAST_MODE_SATURATED else 'truncated'
        return frontend.Primitive(_FKIND[t.kind], t.bitlen, cast)
    if t.category == t.CATEGORY_VOID:
        return frontend.Void(t.bitlen)
    if t.category == t.CATEGORY_ARRAY:
        return frontend.Array(_to_frontend_type(t.value_type), 'dynamic' if t.mode == t.MODE_DYNAMIC else 'static',
                              t.max_size)
    return to_frontend(t)


def to_frontend(t):
    """The frontend Compound for a compat CompoundType (parsed types keep their own)."""
    if t._frontend is not None:
        return t._frontend
    fp = _fingerprint(t)
    with _lock:
        got = _frontend_cache.get(id(t))
        if got is not None and got[0] is t and got[1] == fp:
            return got[2]
        kind = 'service' if t.kind == t.KIND_SERVICE else 'message'
        parts = _compat_parts(t)
        fe = _codec.make_compound(
            t.full_name, kind, t.default_dtid,
            [(f.name, _to_frontend_type(f.type)) for f in parts[0][0]],
            [(f.name, _to_frontend_type(f.type)) for f in parts[1][0]] if kind == 'service' else None,
            parts[0][1], parts[1][1] if kind == 'service' else False)
        fe.override_signature = t.get_data_type_signature()
        _frontend_cache[id(t)] = (t, fp, fe)
        return fe


def _wrapper(ftype):
    """A one-field frontend message carrying `ftype` (for packing a lone array or primitive)."""
    fp = _fingerprint(ftype)
    with _lock:
        w = _wrapper_cache.get(fp)
        if w is None:
            w = _codec.make_compound('sfwa.value.V%d' % len(_wrapper_cache), 'message', None,
                                     [('v', _to_frontend_type(ftype))])
            _wrapper_cache[fp] = w
        return w


def _codec_for(fe):
    shared = _shared['codec']
    if shared is not None and fe.full_name in shared.index and shared.types[shared.index[fe.full_name]] is fe:
        return shared
    return _codecs.for_type(fe)


def set_shared_types(types):
    """Build one schema for every loaded type (called by dronecan.load_dsdl)."""
    fe = [t._frontend for t in types if t._frontend is not None]
    _shared['codec'] = _codec.Codec(fe) if fe else None


def _scalar_frontend(ptype):
    return _wrapper(ptype)


def _scalar_codec(ptype):
    return _codec_for(_wrapper(ptype))


# ---- Python values <-> value lists -----------------------------------------------------------

def _scalar_value(ptype, v, out):
    if v is None:
        raise ValueError("Can't serialize a None value")
    if ptype.kind == dsdl.PrimitiveType.KIND_FLOAT:
        out.append((FLOAT, float(v)))
        return
    if ptype.kind == dsdl.PrimitiveType.KIND_BOOLEAN:
        out.append((BOOL, 1 if v else 0))
        return
    if isinstance(v, float):
        if not v.is_integer():
            raise ValueError('%r is not an integer (field %s)' % (v, ptype))
        v = int(v)
    v = int(v)
    if ptype.cast_mode == dsdl.PrimitiveType.CAST_MODE_TRUNCATED:
        out.append((UINT, v & U64))
    elif v < 0:
        out.append((INT, max(v, I64_MIN)))
    else:
        out.append((UINT, min(v, U64)))


def _scalar_from(ptype, kind, v):
    if ptype.kind == dsdl.PrimitiveType.KIND_BOOLEAN:
        return bool(v)
    if ptype.kind == dsdl.PrimitiveType.KIND_FLOAT:
        return v
    if kind == INT:
        return int(v)
    if ptype.kind == dsdl.PrimitiveType.KIND_SIGNED_INT and v > I64_MAX:
        return v - (1 << 64)
    return int(v)


def cast(value, dtype):
    """Apply the type's cast mode, in the C core (pydronecan API)."""
    out = []
    _scalar_value(dtype, value, out)
    w = _wrapper(dtype)
    c = _codec_for(w)
    data, _ = c.encode(w, 0, out, False)
    values, _ = c.decode(w, 0, data, False)
    return _scalar_from(dtype, values[0][0], values[0][1])


def _canonical_many(ptype, values):
    """Cast many primitives of one type in one C round trip."""
    if not values:
        return []
    if len(values) > 0xFFFF:              # array sizes are 16 bits in the schema
        return _canonical_many(ptype, values[:0xFFFF]) + _canonical_many(ptype, values[0xFFFF:])
    size = 1
    while size < len(values):
        size <<= 1
    size = min(size, 0xFFFF)              # past 32768 values the next power of two does not fit
    at = dsdl.ArrayType(ptype, dsdl.ArrayType.MODE_DYNAMIC, size)
    w = _wrapper(at)
    c = _codec_for(w)
    out = [(COUNT, len(values))]
    for v in values:
        _scalar_value(ptype, v, out)
    data, _ = c.encode(w, 0, out, False)
    decoded, _ = c.decode(w, 0, data, False)
    return [_scalar_from(ptype, k, v) for k, v in decoded[1:]]


class BaseValue(object):
    def __init__(self, _dronecan_type, *_args, **_kwargs):
        self._type = _dronecan_type

    # Packing a value on its own: the value is wrapped as the only field of a message.
    def _values(self, out):
        raise NotImplementedError

    def _set_from(self, it):
        raise NotImplementedError

    def _pack(self, tao):
        w = _wrapper(self._type)
        out = []
        self._values(out)
        data, bits = _codec_for(w).encode(w, 0, out, tao)
        return bits_from_bytes(data)[:bits]

    def _unpack(self, stream, tao):
        w = _wrapper(self._type)
        values, bits = _codec_for(w).decode(w, 0, bytes(bytes_from_bits(stream)), tao)
        self._set_from(iter(values))
        return stream[bits:]


class VoidValue(BaseValue):
    def _values(self, out):
        pass

    def _set_from(self, it):
        pass

    def _pack(self, tao):
        return "0" * self._type.bitlen

    def _unpack(self, stream, tao):
        return stream[self._type.bitlen:]


class PrimitiveValue(BaseValue):
    """A primitive.  Assignments are cast by the C core when the value is next read or sent."""

    def __init__(self, _dronecan_type, *args, **kwargs):
        super(PrimitiveValue, self).__init__(_dronecan_type, *args, **kwargs)
        self._raw = 0
        self._canon = False

    def __repr__(self):
        return repr(self.value)

    @property
    def value(self):
        if not self._canon:
            self._raw = cast(self._raw, self._type)
            self._canon = True
        return self._raw

    @value.setter
    def value(self, new_value):
        if new_value is None:
            raise ValueError("Can't serialize a None value")
        _scalar_value(self._type, new_value, [])        # type check now; cast when read or sent
        self._raw = new_value
        self._canon = False

    def _set_canonical(self, v):
        self._raw = v
        self._canon = True

    @property
    def _bits(self):
        return True

    def _values(self, out):
        _scalar_value(self._type, self._raw, out)

    def _set_from(self, it):
        k, v = next(it)
        self._set_canonical(_scalar_from(self._type, k, v))


def _make_item(value_type):
    if isinstance(value_type, dsdl.PrimitiveType):
        return PrimitiveValue(value_type)
    if isinstance(value_type, dsdl.ArrayType):
        return ArrayValue(value_type)
    return CompoundValue(value_type)


class ArrayValue(BaseValue, MutableSequence):
    def __init__(self, _dronecan_type, *args, **kwargs):
        super(ArrayValue, self).__init__(_dronecan_type, *args, **kwargs)
        self.__primitive = isinstance(self._type.value_type, dsdl.PrimitiveType)
        self.__item_ctor = functools.partial(_make_item, self._type.value_type)
        # Primitive items are plain Python values (cast lazily, all at once); others are values.
        self.__dirty = False
        if self._type.mode == dsdl.ArrayType.MODE_STATIC:
            if self.__primitive:
                self.__items = [self._zero()] * self._type.max_size
            else:
                self.__items = [self.__item_ctor() for _ in range(self._type.max_size)]
        else:
            self.__items = []

    def _zero(self):
        vt = self._type.value_type
        if vt.kind == dsdl.PrimitiveType.KIND_FLOAT:
            return 0.0
        if vt.kind == dsdl.PrimitiveType.KIND_BOOLEAN:
            return False
        return 0

    def __canon(self):
        if self.__dirty:
            self.__items = _canonical_many(self._type.value_type, self.__items)
            self.__dirty = False

    def __repr__(self):
        self.__canon()
        return "ArrayValue(type={0!r}, items={1!r})".format(self._type, self.__items)

    def __str__(self):
        if self._type.is_string_like:
            try:
                return self.decode()
            except Exception:
                pass
        return self.__repr__()

    def __getitem__(self, idx):
        if self.__primitive:
            self.__canon()
        return self.__items[idx]

    @property
    def __static(self):
        return self._type.mode == dsdl.ArrayType.MODE_STATIC

    def __item(self, value):
        """Check an element and return what to store: compound elements are copied, so later
        changes to the caller's object (or a second insertion of it) do not alias this one."""
        if self.__primitive:
            _scalar_value(self._type.value_type, value, [])
            return value
        if not isinstance(value, CompoundValue) or \
                get_dronecan_data_type(value).full_name != self._type.value_type.full_name:
            raise ValueError("Expected a {0} element, got {1!r}".format(self._type.value_type.full_name, value))
        return copy.deepcopy(value)

    def _assign(self, values):
        """Replace every element (field assignment, from_bytes(), encode()).  A static array takes
        at most its size and is padded with zero/default elements, as it is sent (pydronecan)."""
        items = [self.__item(v) for v in values]
        if len(items) > self._type.max_size:
            raise IndexError("{0} items (max size {1})".format(len(items), self._type.max_size))
        if self.__static:
            while len(items) < self._type.max_size:
                items.append(self._zero() if self.__primitive else self.__item_ctor())
        self.__items = items
        self.__dirty = self.__primitive

    def __setitem__(self, idx, value):
        if isinstance(idx, slice):
            values = [self.__item(v) for v in value]
            items = list(self.__items)
            items[idx] = values
            if len(items) > self._type.max_size:
                raise IndexError("Slice assignment makes {0} items (max size {1})".format(len(items), self._type.max_size))
            self.__items = items
            if self.__primitive:
                self.__dirty = True
            return
        if idx >= self._type.max_size:
            raise IndexError("Index {0} too large (max size {1})".format(idx, self._type.max_size))
        self.__items[idx] = self.__item(value)
        if self.__primitive:
            self.__dirty = True

    def __delitem__(self, idx):
        del self.__items[idx]

    def __len__(self):
        return len(self.__items)

    def __eq__(self, other):
        if isinstance(other, str):
            return self.decode() == other
        return list(self) == other

    def __ne__(self, other):
        return not self.__eq__(other)

    __hash__ = None

    def __copy__(self):
        cls = self.__class__
        result = cls.__new__(cls)
        result.__dict__.update(self.__dict__)
        result.__dict__['_ArrayValue__items'] = list(self.__items)
        return result

    def clear(self):
        del self.__items[:]
        self.__dirty = False

    def new_item(self):
        return self.__item_ctor()

    def insert(self, idx, value):
        if idx >= self._type.max_size:
            raise IndexError("Index {0} too large (max size {1})".format(idx, self._type.max_size))
        elif len(self) == self._type.max_size:
            raise IndexError("Array already full (max size {0})".format(self._type.max_size))
        self.__items.insert(idx, self.__item(value))
        if self.__primitive:
            self.__dirty = True

    def extend(self, values):
        values = [self.__item(v) for v in values]
        if len(self) + len(values) > self._type.max_size:
            raise IndexError("Array already full (max size {0})".format(self._type.max_size))
        if self.__primitive:
            self.__dirty = True
        self.__items.extend(values)

    def _values(self, out):
        items = self.__items[:self._type.max_size]
        if self.__static:
            # A static array may be rebuilt in place (del a[:], then append), but it is sent with
            # exactly its size: a short one is an encode error, not silently padded (pydronecan
            # pads).  Field assignment pads it visibly instead (_assign).
            if len(items) != self._type.max_size:
                raise ValueError("Static array {0} has {1} items, its type needs {2}".format(
                    self._type, len(items), self._type.max_size))
        else:
            out.append((COUNT, len(items)))
        if self.__primitive:
            vt = self._type.value_type
            for v in items:
                _scalar_value(vt, v, out)
        else:
            for item in items:
                item._values(out)

    def _set_from(self, it):
        vt = self._type.value_type
        n = it.__next__()[1] if self._type.mode == dsdl.ArrayType.MODE_DYNAMIC else self._type.max_size
        if self.__primitive:
            items = []
            for _ in range(n):
                k, v = next(it)
                items.append(_scalar_from(vt, k, v))
            self.__items = items
        else:
            items = []
            for _ in range(n):
                item = self.__item_ctor()
                item._set_from(it)
                items.append(item)
            self.__items = items
        self.__dirty = False

    def from_bytes(self, value):
        self._assign(bytearray(value))

    def to_bytes(self):
        self.__canon()
        return bytes(bytearray(int(v) & 0xFF for v in self.__items))

    def encode(self, value, errors='strict'):
        if not self._type.is_string_like:
            raise ValueError('encode() can be used only with string-like arrays')
        self._assign(bytearray(value, encoding="utf-8", errors=errors))

    def decode(self, encoding="utf-8", errors="strict"):
        if not self._type.is_string_like:
            raise ValueError('decode() can be used only with string-like arrays')
        self.__canon()
        return bytearray(int(v) & 0xFF for v in self.__items).decode(encoding, errors)


class CompoundValue(BaseValue):
    def __init__(self, _dronecan_type, _mode=None, *args, **kwargs):
        self.__dict__["_fields"] = collections.OrderedDict()
        self.__dict__["_constants"] = {}
        super(CompoundValue, self).__init__(_dronecan_type, *args, **kwargs)

        if self._type.kind == dsdl.CompoundType.KIND_SERVICE:
            if _mode == "request":
                source_fields = self._type.request_fields
                source_constants = self._type.request_constants
                self._is_union = self._type.request_union
            elif _mode == "response":
                source_fields = self._type.response_fields
                source_constants = self._type.response_constants
                self._is_union = self._type.response_union
            else:
                raise ValueError("mode must be either 'request' or 'response' for service types")
        else:
            if _mode is not None:
                raise ValueError("mode is not applicable for message types")
            source_fields = self._type.fields
            source_constants = self._type.constants
            self._is_union = self._type.union

        self._mode = _mode
        self._union_field = None

        for constant in source_constants:
            self._constants[constant.name] = constant.value

        for idx, field in enumerate(source_fields):
            if isinstance(field.type, dsdl.VoidType):
                self._fields["_void_{0}".format(idx)] = VoidValue(field.type)
            elif isinstance(field.type, dsdl.PrimitiveType):
                self._fields[field.name] = PrimitiveValue(field.type)
            elif isinstance(field.type, dsdl.ArrayType):
                self._fields[field.name] = ArrayValue(field.type)
            elif isinstance(field.type, dsdl.CompoundType):
                self._fields[field.name] = CompoundValue(field.type)

        for name, value in kwargs.items():
            if name.startswith('_'):
                raise NameError('%r is not a valid field name' % name)
            setattr(self, name, value)

    def __repr__(self):
        if self._is_union:
            field = self._union_field or list(self._fields.keys())[0]
            fields = "{0}={1!r}".format(field, self._fields[field])
        else:
            fields = ", ".join("{0}={1!r}".format(f, v) for f, v in self._fields.items() if not f.startswith("_void_"))
        return "{0}({1})".format(self._type.full_name, fields)

    def __eq__(self, other):
        if not isinstance(other, CompoundValue):
            return NotImplemented
        if self._type is not other._type and self._type.full_name != other._type.full_name:
            return False
        if self._mode != other._mode:
            return False
        try:
            return self._payload(True) == other._payload(True)
        except ValueError:
            return False

    def __ne__(self, other):
        r = self.__eq__(other)
        return r if r is NotImplemented else not r

    # Equality is by content and the value is mutable, so it has no hash (like ArrayValue).
    __hash__ = None

    def __copy__(self):
        cls = self.__class__
        result = cls.__new__(cls)
        result.__dict__.update(self.__dict__)
        return result

    def __deepcopy__(self, memo):
        cls = self.__class__
        result = cls.__new__(cls)
        memo[id(self)] = result
        for k, v in self.__dict__.items():
            result.__dict__[k] = copy.deepcopy(v, memo)
        return result

    def __getattr__(self, attr):
        if attr.startswith('__'):
            raise AttributeError(attr)
        if attr in self._constants:
            return self._constants[attr]
        elif attr in self._fields:
            if self._is_union:
                if self._union_field and self._union_field != attr:
                    raise AttributeError(attr)
                else:
                    self._union_field = attr
            if isinstance(self._fields[attr], PrimitiveValue):
                return self._fields[attr].value
            return self._fields[attr]
        raise AttributeError(attr)

    def __setattr__(self, attr, value):
        if attr in self._constants:
            raise AttributeError(attr + " is read-only")
        elif attr in self._fields:
            if self._is_union:
                if self._union_field and self._union_field != attr:
                    raise AttributeError(attr)
                else:
                    self._union_field = attr

            attr_type = self._fields[attr]._type

            if isinstance(attr_type, dsdl.PrimitiveType):
                self._fields[attr].value = value

            elif isinstance(attr_type, dsdl.CompoundType):
                if not isinstance(value, CompoundValue):
                    raise AttributeError('Invalid type of the value, expected CompoundValue, got %r' % type(value))
                if attr_type.full_name != get_dronecan_data_type(value).full_name:
                    raise AttributeError('Incompatible type of the value, expected %r, got %r' %
                                         (attr_type.full_name, get_dronecan_data_type(value).full_name))
                # A deep copy, as array elements get: later changes to the caller's object (or
                # to its nested values) must not change this message.
                self._fields[attr] = copy.deepcopy(value)

            elif isinstance(attr_type, dsdl.ArrayType):
                try:
                    if isinstance(value, str):
                        self._fields[attr].encode(value)
                    else:
                        self._fields[attr]._assign(value)
                except Exception as ex:
                    raise AttributeError('Array field could not be constructed from the provided value', ex)
            else:
                raise AttributeError(attr + " cannot be set directly")
        else:
            super(CompoundValue, self).__setattr__(attr, value)

    # Value lists in schema order (voids give nothing; unions give TAG then the field).
    def _values(self, out):
        if self._is_union:
            keys = list(self._fields.keys())
            field = self._union_field or keys[0]
            out.append((TAG, keys.index(field)))
            self._fields[field]._values(out)
        else:
            for name, value in self._fields.items():
                value._values(out)

    def _set_from(self, it):
        if self._is_union:
            keys = list(self._fields.keys())
            tag = next(it)[1]
            self._union_field = keys[tag]
            self._fields[keys[tag]]._set_from(it)
        else:
            for value in self._fields.values():
                value._set_from(it)

    def _frontend_and_part(self):
        fe = to_frontend(self._type)
        return fe, (_codec.PART_RESPONSE if self._mode == 'response' else _codec.PART_REQUEST)

    def _payload(self, tao, strict=False):
        """Encode to payload bytes (TAO on for classic CAN, off for CAN FD)."""
        fe, part = self._frontend_and_part()
        out = []
        self._values(out)
        data, _ = _codec_for(fe).encode(fe, part, out, tao)
        if strict:
            check = self.__class__(self._type, _mode=self._mode)
            check._load(data, tao)
            _strict_compare(self, check, self._type.full_name)
        return data

    def _load(self, data, tao):
        """Decode payload bytes into this value."""
        fe, part = self._frontend_and_part()
        values, bits = _codec_for(fe).decode(fe, part, bytes(data), tao)
        self._set_from(iter(values))
        return bits

    def _pack(self, tao=True):
        fe, part = self._frontend_and_part()
        out = []
        self._values(out)
        data, bits = _codec_for(fe).encode(fe, part, out, tao)
        return bits_from_bytes(data)[:bits]

    def _unpack(self, stream, tao=True):
        bits = self._load(bytes(bytes_from_bits(stream)), tao)
        return stream[bits:]


class StrictEncodeError(ValueError):
    pass


def _strict_compare(a, b, path):
    """Raise if encoding changed a value by saturating or truncating (float rounding is fine).
    Only a union's active field is encoded, so only it is compared."""
    if a._is_union:
        active = a._union_field or next(iter(a._fields))
        items = [(active, a._fields[active])]
    else:
        items = a._fields.items()
    for name, va in items:
        vb = b._fields[name]
        where = '%s.%s' % (path, name)
        if isinstance(va, PrimitiveValue):
            _strict_scalar(va._type, va._raw, vb.value, where)
        elif isinstance(va, ArrayValue):
            if len(va) > va._type.max_size:
                raise StrictEncodeError('%s: %d items, maximum %d' % (where, len(va), va._type.max_size))
            if isinstance(va._type.value_type, dsdl.PrimitiveType):
                for i, (x, y) in enumerate(zip(va._ArrayValue__items, vb._ArrayValue__items)):
                    _strict_scalar(va._type.value_type, x, y, '%s[%d]' % (where, i))
            else:
                for i, (x, y) in enumerate(zip(va, vb)):
                    if isinstance(x, CompoundValue):
                        _strict_compare(x, y, '%s[%d]' % (where, i))
        elif isinstance(va, CompoundValue):
            _strict_compare(va, vb, where)


def _strict_scalar(ptype, raw, got, where):
    if ptype.kind == dsdl.PrimitiveType.KIND_FLOAT:
        raw = float(raw)
        if math.isnan(raw) or math.isinf(raw):
            return
        lo, hi = ptype.value_range
        if raw < lo or raw > hi:
            raise StrictEncodeError('%s: %r is out of range for %s' % (where, raw, ptype))
        return
    if ptype.kind == dsdl.PrimitiveType.KIND_BOOLEAN:
        if raw not in (0, 1, True, False):
            raise StrictEncodeError('%s: %r is not a bool' % (where, raw))
        return
    if int(raw) != got:
        raise StrictEncodeError('%s: %r does not fit %s' % (where, raw, ptype))


# ---- Frames and transfers ---------------------------------------------------------------------

class Frame(object):
    def __init__(self, message_id, data, ts_monotonic=None, ts_real=None, canfd=False):
        self.message_id = message_id
        self.bytes = bytearray(data)
        self.ts_monotonic = ts_monotonic
        self.ts_real = ts_real
        self.canfd = canfd

    @property
    def transfer_key(self):
        return self.message_id, (self.bytes[-1] & 0x1F) if self.bytes else None

    @property
    def toggle(self):
        return bool(self.bytes[-1] & 0x20) if self.bytes else False

    @property
    def end_of_transfer(self):
        return bool(self.bytes[-1] & 0x40) if self.bytes else False

    @property
    def start_of_transfer(self):
        return bool(self.bytes[-1] & 0x80) if self.bytes else False


class TransferError(dronecan.UAVCANException):
    pass


def datalength_roundup(data_length):
    for n in (8, 12, 16, 20, 24, 32, 48):
        if data_length <= n:
            return n if data_length > 8 else data_length
    return 64


_tx_lock = threading.Lock()
_tx_transports = {}
# Frames of the longest transfer: 65535 payload bytes and the CRC at 7 bytes a classic frame.
# The whole transfer is queued before it is drained, so the queue holds this many.
_MAX_TRANSFER_FRAMES = -(-(0xFFFF + 2) // 7)


def _tx_transport(source_node_id):
    """A C transport used only to split transfers into frames (no receive state)."""
    with _tx_lock:
        t = _tx_transports.get(source_node_id)
        if t is None:
            t = _ctransport.Transport(lambda *a: None, node_id=source_node_id, tx_capacity=_MAX_TRANSFER_FRAMES,
                                      blocks=8, buffer_size=64, promiscuous=False)
            _tx_transports[source_node_id] = t
        return t


def _monotonic_us():
    return int(time.monotonic() * 1e6)


class Transfer(object):
    DEFAULT_TRANSFER_PRIORITY = 31

    def __init__(self, transfer_id=0, source_node_id=0, dest_node_id=None, payload=None, transfer_priority=None,
                 request_not_response=False, service_not_message=False, discriminator=None, canfd=False):
        self.transfer_priority = transfer_priority if transfer_priority is not None else self.DEFAULT_TRANSFER_PRIORITY
        self.transfer_id = transfer_id
        self.source_node_id = source_node_id
        self.dest_node_id = dest_node_id
        self.data_type_signature = 0
        self.request_not_response = request_not_response
        self.service_not_message = service_not_message
        self.discriminator = discriminator
        self.ts_monotonic = None
        self.ts_real = None
        self.canfd = canfd

        if payload:
            dtype = get_dronecan_data_type(payload)
            self.payload_bytes = payload._payload(tao=not canfd)
            self.payload = bytearray(self.payload_bytes)
            self.data_type_id = dtype.default_dtid
            self.data_type_signature = dtype.get_data_type_signature()
            self.data_type_crc = getattr(dtype, 'base_crc', None)
            if self.data_type_crc is None:
                self.data_type_crc = common.crc16_from_bytes(struct.pack("<Q", self.data_type_signature))
            if self.discriminator is None and not service_not_message and not source_node_id:
                self.discriminator = common.crc16_from_bytes(self.payload) & 0x3FFF
        else:
            self.payload = None
            self.data_type_id = None
            self.data_type_signature = None
            self.data_type_crc = None

        # A payload was given (an empty encoding, e.g. GetNodeInfo.Request, is still complete).
        self.is_complete = self.payload is not None

    def __repr__(self):
        return "Transfer(id={0}, source_node_id={1}, dest_node_id={2}, transfer_priority={3}, payload={4!r})"\
            .format(self.transfer_id, self.source_node_id, self.dest_node_id, self.transfer_priority, self.payload)

    @property
    def message_id(self):
        id_ = (((self.transfer_priority & 0x1F) << 24) |
               (int(self.service_not_message) << 7) |
               (self.source_node_id or 0))
        if self.service_not_message:
            assert 0 <= self.data_type_id <= 0xFF
            assert 1 <= self.dest_node_id <= 0x7F
            id_ |= self.data_type_id << 16
            id_ |= int(self.request_not_response) << 15
            id_ |= self.dest_node_id << 8
        elif self.source_node_id == 0:
            assert self.dest_node_id is None
            assert self.discriminator is not None
            id_ |= self.discriminator << 10
            id_ |= (self.data_type_id & 0x3) << 8
        else:
            assert 0 <= self.data_type_id <= 0xFFFF
            id_ |= self.data_type_id << 8
        return id_

    @message_id.setter
    def message_id(self, value):
        self.transfer_priority = (value >> 24) & 0x1F
        self.service_not_message = bool(value & 0x80)
        self.source_node_id = value & 0x7F
        if self.service_not_message:
            self.data_type_id = (value >> 16) & 0xFF
            self.request_not_response = bool(value & 0x8000)
            self.dest_node_id = (value >> 8) & 0x7F
        elif self.source_node_id == 0:
            self.discriminator = (value >> 10) & 0x3FFF
            self.data_type_id = (value >> 8) & 0x3
        else:
            self.data_type_id = (value >> 8) & 0xFFFF

    def to_frames(self):
        """Split into frames with the C transport (CRC, toggles, CAN FD padding)."""
        if self.service_not_message:
            kind = _ctransport.REQUEST if self.request_not_response else _ctransport.RESPONSE
        else:
            kind = _ctransport.MESSAGE
        # The C transport takes 8-bit IDs: check the ranges here, or 257 would go to node 1.
        if not 0 <= (self.source_node_id or 0) <= 127:
            raise TransferError('Source node ID %r out of range' % (self.source_node_id,))
        if self.service_not_message and not (isinstance(self.dest_node_id, int) and 1 <= self.dest_node_id <= 127):
            raise TransferError('Destination node ID %r out of range 1..127' % (self.dest_node_id,))
        if not 0 <= self.transfer_priority <= 31:
            raise TransferError('Priority %r out of range 0..31' % (self.transfer_priority,))
        t = _tx_transport(self.source_node_id or 0)
        with _tx_lock:
            t.send(kind, self.data_type_id, self.data_type_crc, bytes(self.payload or b''), self.transfer_id,
                   self.transfer_priority, self.dest_node_id or 0, fd=self.canfd)
            frames = t.drain()
        out = []
        for f in frames:
            out.append(Frame(message_id=f.id, data=f.data, canfd=self.canfd or f.fd))
        if kind == _ctransport.MESSAGE and not self.source_node_id and self.discriminator is not None:
            # The C transport derives an anonymous transfer's discriminator from the payload CRC
            # (as Transfer does by default); one the caller chose is kept. Anonymous transfers
            # are single-frame.
            if not 0 <= self.discriminator <= 0x3FFF:
                raise TransferError('Discriminator %r out of range 0..16383' % (self.discriminator,))
            for f in out:
                f.message_id = (f.message_id & ~(0x3FFF << 10)) | (self.discriminator << 10)
        return out

    def from_frames(self, frames):
        """Reassemble and decode with the C transport and interpreter."""
        self.ts_monotonic = frames[0].ts_monotonic
        self.ts_real = frames[0].ts_real
        self.message_id = frames[0].message_id
        self.transfer_id = frames[0].bytes[-1] & 0x1F if frames[0].bytes else 0
        kind = dsdl.CompoundType.KIND_SERVICE if self.service_not_message else dsdl.CompoundType.KIND_MESSAGE
        datatype = dronecan.DATATYPES.get((self.data_type_id, kind))
        if not datatype:
            raise TransferError("Unrecognised {0} type ID {1}"
                                .format("service" if self.service_not_message else "message", self.data_type_id))
        n = sum(len(f.bytes) for f in frames)
        rx = _ctransport.Transport(lambda tr, dtid, src: datatype.base_crc, node_id=0, tx_capacity=1,
                                   blocks=max(8, len(frames) * 2 + 8), buffer_size=min(n, _ctransport.MAX_BUFFER_SIZE),
                                   promiscuous=True)
        try:
            delivered, last = [], 0
            for i, f in enumerate(frames):
                ts = f.ts_monotonic if f.ts_monotonic is not None else 0
                last, got = rx.rx(f.message_id, bytes(f.bytes), int(ts * 1e6) + i + 1, fd=f.canfd)
                delivered += got
        finally:
            rx.close()
        if not delivered:
            raise TransferError('Transfer could not be reassembled: %s' % _ctransport.RX_RESULTS.get(last, last))
        r = delivered[0]
        self.payload_bytes = r.payload          # the reassembled wire payload, as received transfers carry
        fd_frames = [bool(f.canfd) for f in frames]
        self._decode(datatype, r.payload, r.canfd or any(fd_frames),
                     r.mixed_formats or (any(fd_frames) and not all(fd_frames)))

    def _decode(self, datatype, payload, canfd, mixed_formats=False):
        self.data_type_id = datatype.default_dtid
        self.data_type_signature = datatype.get_data_type_signature()
        self.data_type_crc = datatype.base_crc
        self.canfd = bool(canfd)

        def fresh():
            if self.service_not_message:
                return datatype(_mode="request" if self.request_not_response else "response")
            return datatype()

        if mixed_formats:
            # CAN FD and classic frames both: the sender may have encoded with TAO on or off, and
            # a tail array can read validly either way. Take the reading that decodes; when both
            # do and they disagree the transfer is ambiguous, and it is refused rather than
            # guessed (receive policy: accept it only when the message is stored faithfully).
            readings = []
            for tao in (False, True):
                value = fresh()
                try:
                    value._load(payload, tao)
                except ValueError:
                    continue
                readings.append(value)
            if not readings:
                raise ValueError('%s does not decode with TAO on or off' % datatype.full_name)
            if len(readings) == 2 and readings[0] != readings[1]:
                raise ValueError('%s mixes CAN FD and classic frames and decodes differently with TAO on and '
                                 'off: ambiguous' % datatype.full_name)
            self.payload = readings[0]
        else:
            self.payload = fresh()
            try:
                self.payload._load(payload, not self.canfd)
            except ValueError:
                if not self.canfd:
                    raise
                # A CAN FD transfer encoded with TAO on: accepted when that reading decodes.
                self.payload = fresh()
                self.payload._load(payload, True)
        self.is_complete = True          # a received transfer is complete once decoded

    @property
    def key(self):
        return self.message_id, self.transfer_id

    def is_response_to(self, transfer):
        return bool(transfer.service_not_message and self.service_not_message and
                    transfer.request_not_response and
                    not self.request_not_response and
                    transfer.dest_node_id == self.source_node_id and
                    transfer.source_node_id == self.dest_node_id and
                    transfer.data_type_id == self.data_type_id and
                    transfer.transfer_id == self.transfer_id)


class TransferManager(object):
    """Groups frames by transfer key (pydronecan API, used by tools that look at raw frames)."""

    def __init__(self):
        self.active_transfers = {}
        self.active_transfer_timestamps = {}

    def receive_frame(self, frame):
        result = None
        key = frame.transfer_key
        if key in self.active_transfers or frame.start_of_transfer:
            if frame.start_of_transfer:
                self.active_transfers[key] = []
            self.active_transfers[key].append(frame)
            self.active_transfer_timestamps[key] = time.monotonic()
            if frame.end_of_transfer:
                result = self.active_transfers[key]
                del self.active_transfers[key]
                del self.active_transfer_timestamps[key]
        return result

    def remove_inactive_transfers(self, timeout=1.0):
        t = time.monotonic()
        for key in list(self.active_transfers.keys()):
            if t - self.active_transfer_timestamps[key] > timeout:
                del self.active_transfers[key]
                del self.active_transfer_timestamps[key]
