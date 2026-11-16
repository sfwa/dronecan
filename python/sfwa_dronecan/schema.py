"""Binary schema blob, format version 2.  The layout is documented in c/core/dc_schema.c."""

import struct

from .dsdl import crc64we

HEADER_SIZE = 56
TYPE_SIZE = 44
FORMAT_VERSION = 2
FIELD_SIZE = 12
INDEX_SIZE = 6

CODE = {'bool': 1, 'uint': 2, 'int': 3, 'float': 4}
CODE_VOID, CODE_STRUCT = 5, 6
FF_TRUNCATED, FF_STATIC, FF_DYNAMIC, FF_TAO_ELIGIBLE = 0x01, 0x02, 0x04, 0x08
NO_NAME = 0xFFFFFFFF


def select_types(ns, names=None):
    """The requested types plus everything they contain, in a stable order."""
    if names is None:
        return [ns.types[n] for n in sorted(ns.types)]
    chosen = {}

    def visit(t):
        if t.full_name in chosen:
            return
        chosen[t.full_name] = t
        for n in t.nested():
            visit(n)

    for n in names:
        if n not in ns.types:
            raise KeyError('unknown type %s' % n)
        visit(ns.types[n])
    return [chosen[n] for n in sorted(chosen)]


def field_entry(f, type_index, name_off):
    t = f.type
    flags, lbits, amax = 0, 0, 0
    if t.category == 'array':
        flags |= FF_STATIC if t.mode == 'static' else FF_DYNAMIC
        if t.mode == 'dynamic':
            lbits = t.length_bits()
            if t.tao_eligible():
                flags |= FF_TAO_ELIGIBLE
        amax = t.max_size
        t = t.element
    nested = 0
    if t.category == 'void':
        code, bits = CODE_VOID, t.bitlen
    elif t.category == 'compound':
        code, bits, nested = CODE_STRUCT, 0, type_index[t.full_name]
    else:
        code, bits = CODE[t.kind], t.bitlen
        if t.cast == 'truncated':
            flags |= FF_TRUNCATED
    return struct.pack('<BBBBHHI', code, bits, flags, lbits, amax, nested, name_off)


def build(types, names=True):
    """Return the blob for `types` (an ordered list of dsdl.Compound)."""
    index_of = {t.full_name: i for i, t in enumerate(types)}
    strings = bytearray()
    string_at = {}

    def name(s):
        if not names or s is None:
            return NO_NAME
        if s not in string_at:
            string_at[s] = len(strings)
            strings.extend(s.encode('ascii') + b'\0')
        return string_at[s]

    type_bytes, field_bytes = bytearray(), bytearray()
    field_count = 0
    max_payload = 0
    for t in types:
        parts = dict(t.parts())
        req = parts.get('message') or parts.get('request')
        resp = parts.get('response')
        firsts, counts, maxes, tags = [], [], [], []
        flags = 0
        for p_index, part in enumerate([req, resp]):
            firsts.append(field_count)
            if part is None:
                counts.append(0)
                maxes.append(0)
                tags.append(0)
                continue
            for f in part.fields:
                field_bytes += field_entry(f, index_of, name(f.name))
                field_count += 1
            counts.append(len(part.fields))
            maxes.append(part.max_bytes(tao=False))
            tags.append(part.tag_bits())
            if part.union:
                flags |= 1 << p_index
            max_payload = max(max_payload, maxes[-1])
        dtid = 0xFFFF if t.default_id is None else t.default_id
        type_bytes += struct.pack('<QHBBIHHIIIIBBHHH', t.data_type_signature(), dtid,
                                  0 if t.kind == 'message' else 1, flags,
                                  firsts[0], counts[0], counts[1], firsts[1], maxes[0], maxes[1],
                                  name(t.full_name), tags[0], tags[1], t.depth(), t.crc_seed(), 0)

    index = sorted(((0 if t.kind == 'message' else 1, t.default_id, i) for i, t in enumerate(types)
                    if t.default_id is not None))
    index_bytes = b''.join(struct.pack('<BBHH', k, 0, d, i) for k, d, i in index)

    off_types = HEADER_SIZE
    off_index = off_types + len(type_bytes)
    off_fields = off_index + len(index_bytes)
    off_names = off_fields + len(field_bytes)
    body = bytes(type_bytes) + index_bytes + bytes(field_bytes) + (bytes(strings) if names else b'')
    size = HEADER_SIZE + len(body)
    max_depth = max((t.depth() for t in types), default=1)
    header = struct.pack('<4sHHIHHQIIIIIIII', b'DCSB', FORMAT_VERSION, 1 if names else 0, size, len(types), max_depth,
                         crc64we(body), max_payload, off_types, off_index, len(index), off_fields, field_count,
                         off_names if names else 0, len(strings) if names else 0)
    assert len(header) == HEADER_SIZE
    return header + body
