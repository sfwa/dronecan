"""Minimal DSDL v0 model written from the DroneCAN specification, chapter 3.

This module exists so the conformance suite does not depend on any implementation
under test for type structure or data type signatures.  It parses DSDL files,
computes bit lengths, normalized definitions and signatures exactly as the spec
text describes, and exposes enough structure for the harness generators.

Standard library only.
"""

import os
import re

CRC64_POLY = 0x42F0E1EBA9EA3693
MASK64 = 0xFFFFFFFFFFFFFFFF


class Signature:
    """CRC-64-WE as specified in chapter 3, "Signature hash function"."""

    def __init__(self, extend_from=None):
        if extend_from is not None:
            self._crc = (int(extend_from) & MASK64) ^ MASK64
        else:
            self._crc = MASK64

    def add(self, data):
        for b in data:
            self._crc ^= (b << 56) & MASK64
            for _ in range(8):
                if self._crc & (1 << 63):
                    self._crc = ((self._crc << 1) & MASK64) ^ CRC64_POLY
                else:
                    self._crc = (self._crc << 1) & MASK64

    def value(self):
        return (self._crc & MASK64) ^ MASK64


def extend_signature(current, value):
    """Hash extension algorithm from chapter 3, "Data type signature"."""
    sig = Signature(extend_from=current)
    sig.add(value.to_bytes(8, 'little'))
    sig.add(current.to_bytes(8, 'little'))
    return sig.value()


class DsdlError(Exception):
    pass


# ---------------------------------------------------------------------------
# Types

class Primitive:
    def __init__(self, kind, bitlen, cast):
        self.kind = kind          # 'bool', 'uint', 'int', 'float'
        self.bitlen = bitlen
        self.cast = cast          # 'saturated' or 'truncated'

    category = 'primitive'

    def normalized(self):
        name = 'bool' if self.kind == 'bool' else '%s%d' % (self.kind, self.bitlen)
        return '%s %s' % (self.cast, name)

    def min_bitlen(self):
        return self.bitlen

    def max_bitlen(self, tao=False):
        return self.bitlen

    def value_range(self):
        if self.kind == 'bool':
            return (0, 1)
        if self.kind == 'uint':
            return (0, (1 << self.bitlen) - 1)
        if self.kind == 'int':
            return (-(1 << (self.bitlen - 1)), (1 << (self.bitlen - 1)) - 1)
        return {16: (-65504.0, 65504.0),
                32: (-3.4028234663852886e38, 3.4028234663852886e38),
                64: (float('-inf'), float('inf'))}[self.bitlen]


class Void:
    category = 'void'

    def __init__(self, bitlen):
        self.bitlen = bitlen

    def normalized(self):
        return 'void%d' % self.bitlen

    def min_bitlen(self):
        return self.bitlen

    def max_bitlen(self, tao=False):
        return self.bitlen


def bits_for(n):
    """Smallest b with 2**b >= n (exact integer arithmetic)."""
    b = 0
    while (1 << b) < n:
        b += 1
    return b


class Array:
    category = 'array'

    def __init__(self, element, mode, max_size):
        self.element = element    # Primitive or Compound
        self.mode = mode          # 'static' or 'dynamic'
        self.max_size = max_size

    def normalized(self):
        el = self.element.normalized() if self.element.category == 'primitive' else self.element.full_name
        if self.mode == 'dynamic':
            return '%s[<=%d]' % (el, self.max_size)
        return '%s[%d]' % (el, self.max_size)

    def length_bits(self):
        return bits_for(self.max_size + 1)

    def tao_eligible(self):
        return self.mode == 'dynamic' and self.element.min_bitlen() >= 8

    def min_bitlen(self):
        """Minimum bit length in the sense chapter 3 uses for the TAO test.

        A dynamic array counts as zero bits (its length field is not counted).
        Spec examples E and X are only consistent with this definition, and
        pydronecan, dsdlc and libuavcan all use it.
        """
        if self.mode == 'static':
            return self.max_size * self.element.min_bitlen()
        return 0

    def max_bitlen(self, tao=False):
        el = self.element.max_bitlen(False)
        if self.mode == 'dynamic' and tao and self.tao_eligible():
            return self.max_size * el
        prefix = self.length_bits() if self.mode == 'dynamic' else 0
        return prefix + self.max_size * el


class Field:
    def __init__(self, type_, name):
        self.type = type_
        self.name = name


class Part:
    """A message body or one half of a service."""

    def __init__(self):
        self.fields = []
        self.union = False

    def data_fields(self):
        return [f for f in self.fields if f.type.category != 'void']

    def tag_bits(self):
        return bits_for(len(self.fields))

    def min_bitlen(self):
        if self.union:
            return self.tag_bits() + min(f.type.min_bitlen() for f in self.fields)
        return sum(f.type.min_bitlen() for f in self.fields)

    def max_bitlen(self, tao=False):
        if self.union:
            return self.tag_bits() + max(f.type.max_bitlen(tao) for f in self.fields)
        total = 0
        for i, f in enumerate(self.fields):
            last = i == len(self.fields) - 1
            total += f.type.max_bitlen(tao and last)
        return total


class Compound:
    category = 'compound'

    def __init__(self, full_name, kind, default_id, source_path):
        self.full_name = full_name
        self.kind = kind          # 'message' or 'service'
        self.default_id = default_id
        self.source_path = source_path
        self.request = Part()     # message body lives in request
        self.response = Part()
        self.override_signature = None   # non-spec OVERRIDE_SIGNATURE directive

    # message helpers ---------------------------------------------------
    @property
    def body(self):
        assert self.kind == 'message'
        return self.request

    def min_bitlen(self):
        return self.body.min_bitlen()

    def max_bitlen(self, tao=False):
        return self.body.max_bitlen(tao)

    # signatures ----------------------------------------------------------
    def normalized_definition(self):
        lines = [self.full_name]
        parts = [self.request] if self.kind == 'message' else [self.request, self.response]
        for idx, part in enumerate(parts):
            if idx == 1:
                lines.append('---')
            if part.union:
                lines.append('@union')
            for f in part.fields:
                if f.type.category == 'void':
                    lines.append(f.type.normalized())
                elif f.type.category == 'compound':
                    lines.append('%s %s' % (f.type.full_name, f.name))
                else:
                    lines.append('%s %s' % (f.type.normalized(), f.name))
        return '\n'.join(lines)

    def dsdl_signature(self):
        sig = Signature()
        sig.add(self.normalized_definition().encode('ascii'))
        return sig.value()

    def nested_types(self):
        parts = [self.request] if self.kind == 'message' else [self.request, self.response]
        out = []
        for part in parts:
            for f in part.fields:
                t = f.type
                if t.category == 'array':
                    t = t.element
                if t.category == 'compound':
                    out.append(t)
        return out

    def data_type_signature(self):
        if self.override_signature is not None:
            return self.override_signature
        value = self.dsdl_signature()
        for nested in self.nested_types():
            value = extend_signature(value, nested.data_type_signature())
        return value


# ---------------------------------------------------------------------------
# Parser

NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
PRIM_RE = re.compile(r'^(bool|uint(\d+)|int(\d+)|float(16|32|64)|void(\d+))$')
ARRAY_RE = re.compile(r'^(.+?)\[(<=|<)?(\d+)\]$')


class Namespace:
    def __init__(self, roots):
        self.files = {}           # full name -> path
        self.types = {}           # full name -> Compound (parsed lazily)
        for root in roots:
            root = os.path.abspath(root)
            base = os.path.dirname(root)
            for dirpath, _dirs, files in os.walk(root):
                for fn in files:
                    if not fn.endswith('.uavcan'):
                        continue
                    rel = os.path.relpath(dirpath, base)
                    ns = rel.replace(os.sep, '.')
                    parts = fn[:-len('.uavcan')].split('.')
                    if len(parts) == 2:
                        dtid, short = int(parts[0]), parts[1]
                    else:
                        dtid, short = None, parts[0]
                    full = ns + '.' + short
                    if full in self.files:
                        raise DsdlError('duplicate type %s' % full)
                    self.files[full] = (os.path.join(dirpath, fn), dtid)

    def all_types(self):
        return [self.get(name) for name in sorted(self.files)]

    def get(self, full_name):
        if full_name in self.types:
            t = self.types[full_name]
            if t is None:
                raise DsdlError('recursive definition of %s' % full_name)
            return t
        if full_name not in self.files:
            raise DsdlError('unknown type %s' % full_name)
        self.types[full_name] = None
        path, dtid = self.files[full_name]
        t = self._parse(full_name, path, dtid)
        self.types[full_name] = t
        return t

    def _resolve(self, name, ns):
        if '.' in name:
            return self.get(name)
        return self.get(ns + '.' + name)

    def _parse_type(self, token, cast, ns):
        m = ARRAY_RE.match(token)
        if m:
            base, op, n = m.group(1), m.group(2), int(m.group(3))
            el = self._parse_type(base, cast, ns)
            if el.category in ('void', 'array'):
                raise DsdlError('invalid array element %s' % token)
            if op == '<':
                return Array(el, 'dynamic', n - 1)
            if op == '<=':
                return Array(el, 'dynamic', n)
            return Array(el, 'static', n)
        m = PRIM_RE.match(token)
        if m:
            if token == 'bool':
                return Primitive('bool', 1, cast or 'saturated')
            if token.startswith('uint'):
                return Primitive('uint', int(m.group(2)), cast or 'saturated')
            if token.startswith('int'):
                return Primitive('int', int(m.group(3)), cast or 'saturated')
            if token.startswith('float'):
                return Primitive('float', int(m.group(4)), cast or 'saturated')
            if cast:
                raise DsdlError('void cannot have a cast mode')
            return Void(int(m.group(5)))
        if cast:
            raise DsdlError('compound type %s cannot have a cast mode' % token)
        return self._resolve(token, ns)

    def _parse(self, full_name, path, dtid):
        ns = full_name.rsplit('.', 1)[0]
        with open(path, 'r', encoding='ascii') as f:
            text = f.read()
        kind = 'message'
        t = Compound(full_name, kind, dtid, path)
        part = t.request
        for raw in text.splitlines():
            line = raw.split('#', 1)[0].strip()
            if not line:
                continue
            if line == '---':
                t.kind = 'service'
                part = t.response
                continue
            if line.startswith('@'):
                if line == '@union':
                    if part.fields:
                        raise DsdlError('%s: @union after fields' % full_name)
                    part.union = True
                    continue
                raise DsdlError('%s: unknown directive %s' % (full_name, line))
            if line.startswith('OVERRIDE_SIGNATURE'):
                # Not in the spec; used by some vendor types in the DSDL repository.
                t.override_signature = int(line.split()[1], 16)
                continue
            if '=' in re.sub(r'\[[^\]]*\]', '', line):
                continue          # constant: not part of the layout or signature
            tokens = line.split()
            cast = None
            if tokens[0] in ('saturated', 'truncated'):
                cast, tokens = tokens[0], tokens[1:]
            ftype = self._parse_type(tokens[0], cast, ns)
            if ftype.category == 'void':
                if len(tokens) != 1:
                    raise DsdlError('%s: void field with a name' % full_name)
                part.fields.append(Field(ftype, None))
                continue
            if len(tokens) != 2 or not NAME_RE.match(tokens[1]):
                raise DsdlError('%s: bad field line %r' % (full_name, raw))
            part.fields.append(Field(ftype, tokens[1]))
        return t
