"""Emit the amalgamated dronecan.h and dronecan.c.

dronecan.h = the core header (verbatim) + generated structs, constants and type indices.
dronecan.c = the core sources (verbatim, with #line directives) + schema blob + layout tables.
"""

import os
import re
import struct

from . import schema as schema_mod
from .dsdl import crc64we

GENERATOR_VERSION = '0.1.0'
HERE = os.path.dirname(os.path.abspath(__file__))
CORE_DIRS = [os.path.join(HERE, 'core'), os.path.join(HERE, '..', '..', 'c', 'core')]
CORE_HEADER = 'dronecan_core.h'
CORE_INTERNAL = 'dc_internal.h'
CORE_SOURCES = ['dc_bits.c', 'dc_schema.c', 'dc_float16.c', 'dc_interp.c', 'dc_tiny.c', 'dc_node.c',
                'dc_services.h', 'dc_services.c', 'dc_canard.h', 'dc_canard.c']
BEGIN_CORE = '/* ==== sfwa-dronecan core: begin verbatim %s ==== */'
END_CORE = '/* ==== sfwa-dronecan core: end verbatim %s ==== */'


def core_dir():
    for d in CORE_DIRS:
        if os.path.isfile(os.path.join(d, CORE_HEADER)):
            return os.path.abspath(d)
    raise FileNotFoundError('core sources not found in %s' % ', '.join(CORE_DIRS))


def read_core(name):
    with open(os.path.join(core_dir(), name), encoding='ascii') as f:
        return f.read()


def core_hash():
    data = ''.join(read_core(n) for n in [CORE_HEADER, CORE_INTERNAL] + CORE_SOURCES).encode('ascii')
    return crc64we(data)


def verbatim(name, text):
    """Wrap a core file between markers with #line so diagnostics point at the original."""
    stripped = re.sub(r'^#include "(dronecan_core|dc_internal|dc_canard|dc_services)\.h"$',
                      r'/* (included above) */', text, flags=re.M)
    return '%s\n#line 1 "%s"\n%s%s\n' % (BEGIN_CORE % name, name, stripped if stripped.endswith('\n') else stripped + '\n',
                                         END_CORE % name)


def underscored(name):
    return name.replace('.', '_')


def prefix(t, part):
    return underscored(t.full_name) + {'message': '', 'request': 'Request', 'response': 'Response'}[part]


def define(t, part):
    return underscored(t.full_name).upper() + {'message': '', 'request': '_REQUEST', 'response': '_RESPONSE'}[part]


def storage_bits(bits):
    for b in (8, 16, 32, 64):
        if bits <= b:
            return b


def c_type(t):
    if t.category == 'compound':
        return 'struct ' + underscored(t.full_name)
    if t.kind == 'bool':
        return 'bool'
    if t.kind == 'float':
        return 'double' if t.bitlen == 64 else 'float'
    return '%s%d_t' % ('uint' if t.kind == 'uint' else 'int', storage_bits(t.bitlen))


def c_literal(ptype, value):
    if ptype.kind == 'bool':
        return '1' if value else '0'
    if ptype.kind == 'float':
        text = repr(float(value))
        return '(%s)' % text if text.startswith('-') else text
    if value < 0:
        return '(%dLL)' % value if value != -(1 << 63) else '(-9223372036854775807LL - 1)'
    return '%dULL' % value if value > 0x7FFFFFFF else '%d' % value


# C and C++ reserved words (and the alternative operator spellings, which C++ reserves too).  A
# DSDL field may use one (`uint8 switch`); in C it gets a trailing underscore (`switch_`).
C_RESERVED = frozenset("""
    auto break case char const continue default do double else enum extern float for goto if
    inline int long register restrict return short signed sizeof static struct switch typedef
    union unsigned void volatile while _Alignas _Alignof _Atomic _Bool _Complex _Generic
    _Imaginary _Noreturn _Static_assert _Thread_local alignas alignof bool static_assert
    thread_local true false nullptr typeof typeof_unqual constexpr
    and and_eq asm bitand bitor catch char8_t char16_t char32_t class co_await co_return
    co_yield compl concept const_cast consteval constinit decltype delete dynamic_cast explicit
    export friend mutable namespace new noexcept not not_eq operator or or_eq private protected
    public reinterpret_cast requires static_cast template this throw try typeid typename using
    virtual wchar_t xor xor_eq
""".split())


def cname(name):
    """A DSDL field name as a C/C++ member name."""
    return name + '_' if name in C_RESERVED else name


def check_member_names(t, part):
    """Escaping must not make two members of one struct collide (`switch` next to `switch_`)."""
    seen = set()
    for f in part.fields:
        if f.name is None:
            continue
        n = cname(f.name)
        if n in seen:
            raise ValueError('%s: field %s collides with another field once escaped for C' % (t.full_name, f.name))
        seen.add(n)


def part_macros(t, part_name, part):
    """The part's macro names (ID, SIGNATURE, CRC_SEED, MAX_SIZE, constants in upper case) and what
    each names.  Upper case can make two constants one name (`a` and `A`), or a constant one of the
    fixed macros (`max_size`): refuse those rather than emit a header that does not compile."""
    d = define(t, part_name)
    taken = {d + s: 'a macro' for s in ('_ID', '_SIGNATURE', '_CRC_SEED', '_MAX_SIZE')}
    for c in part.constants:
        m = d + '_' + c.name.upper()
        if m in taken:
            raise ValueError('%s: constant %s gives the C name %s, which %s already has'
                             % (t.full_name, c.name, m, taken[m]))
        taken[m] = 'constant ' + c.name
    return taken


def union_enumerators(t, part_name, part):
    """dsdlc's names, NAME_FIELD in upper case.  Upper case can make two fields one name (`x` and
    `X`), or a field the name of one of the part's macros (`max_size`, a constant): refuse those."""
    taken = part_macros(t, part_name, part)
    out = []
    for f in part.fields:
        e = '%s_%s' % (prefix(t, part_name).upper(), f.name.upper())
        if e in taken:
            raise ValueError('%s: union field %s gives the C name %s, which %s already has'
                             % (t.full_name, f.name, e, taken[e]))
        taken[e] = 'field ' + f.name
        out.append(e)
    return out


def check_type_names(types):
    """C names come from DSDL names with dots made underscores and macros in upper case, so two
    valid names can give one C name: `a.b_c.D` and `a.b.c_D` are both a_b_c_D, `a.Foo` and `a.FOO`
    share their macros, and service a.B's a_BRequest is message a.BRequest's struct.  Refuse a
    selection with such a pair rather than emit a dronecan.c that does not compile."""
    owner = {}

    def claim(ident, what):
        other = owner.setdefault(ident, what)
        if other != what:
            raise ValueError('%s and %s both give the C name %s' % (other, what, ident))

    for t in types:
        base = underscored(t.full_name)
        claim(base, t.full_name)                                   # struct (messages), C++ interface
        claim('DC_TYPE_' + base.upper(), t.full_name)
        if t.kind == 'service':
            claim(base.upper() + '_ID', t.full_name)              # dsdlc's service-level macros
            claim(base.upper() + '_SIGNATURE', t.full_name)
        for part_name, part in t.parts():
            what = t.full_name if part_name == 'message' else '%s (%s)' % (t.full_name, part_name)
            claim(prefix(t, part_name), what)
            for m in part_macros(t, part_name, part):
                claim(m, what)
            if part.union:
                for e in union_enumerators(t, part_name, part):
                    claim(e, what)


def field_decl(f):
    t = f.type
    n = cname(f.name)
    if t.category == 'array':
        el = c_type(t.element)
        if t.mode == 'static':
            return '%s %s[%d];' % (el, n, t.max_size)
        return 'struct { uint%d_t len; %s data[%d]; } %s;' % (storage_bits(max(t.length_bits(), 1)), el, t.max_size, n)
    return '%s %s;' % (c_type(t), n)


def struct_decl(t, part_name, part, cxx_iface=False):
    name = prefix(t, part_name)
    out = []
    check_member_names(t, part)
    fields = [f for f in part.fields if f.name is not None]
    if part.union:
        out.append('enum %s_type_t {' % name)
        out += ['    %s,' % e for e in union_enumerators(t, part_name, part)]
        out.append('};')
    if cxx_iface:
        out += ['#if defined(__cplusplus) && defined(DRONECAN_CXX_WRAPPERS)',
                'class %s_cxx_iface;' % underscored(t.full_name), '#endif']
    out.append('struct %s {' % name)
    if cxx_iface:
        out += ['#if defined(__cplusplus) && defined(DRONECAN_CXX_WRAPPERS)',
                '    using cxx_iface = %s_cxx_iface;' % underscored(t.full_name), '#endif']
    if part.union:
        out.append('    enum %s_type_t union_tag;' % name)
        out.append('    union {')
        out += ['        ' + field_decl(f) for f in fields]
        out.append('    };')
    elif fields:
        out += ['    ' + field_decl(f) for f in fields]
    else:
        out.append('    uint8_t dc_empty_;   /* the type has no fields; C needs at least one member */')
    out.append('};')
    return out


def dependency_order(types):
    done, order = set(), []

    def visit(t):
        if t.full_name in done:
            return
        done.add(t.full_name)
        for n in t.nested():
            visit(n)
        order.append(t)

    for t in types:
        visit(t)
    return order


def layout_entries(t, part_name, part):
    st = 'struct ' + prefix(t, part_name)
    rows = []
    for f in part.fields:
        if f.name is None:
            rows.append('    {0, 0, 0},')
            continue
        tt = f.type
        n = cname(f.name)
        if tt.category == 'array' and tt.mode == 'dynamic':
            rows.append('    {offsetof(%s, %s), offsetof(%s, %s.data) - offsetof(%s, %s), sizeof(((%s*)0)->%s.data[0])},'
                        % (st, n, st, n, st, n, st, n))
        elif tt.category == 'array':
            rows.append('    {offsetof(%s, %s), 0, sizeof(((%s*)0)->%s[0])},' % (st, n, st, n))
        else:
            rows.append('    {offsetof(%s, %s), 0, 0},' % (st, n))
    return rows


def as_plan(ns, plan_or_types, names=False):
    """Accept a config.Plan, or a list of types meaning "full profile, every direction"."""
    from . import config as config_mod
    if isinstance(plan_or_types, config_mod.Plan):
        return plan_or_types
    requested = {t.full_name: {'*': set(config_mod.MODES)} for t in plan_or_types}
    return config_mod.Plan(ns, config_mod.Config('full', None, names, requested))


def feature_defines(plan):
    cfg, f = plan.config, plan.features
    boot = cfg.profile == 'bootloader'
    interp = not boot and bool(plan.types)      # a transport-only build has no types to interpret
    flags = [
        ('DC_PROFILE_BOOTLOADER', boot),
        ('DC_FRAME_CLASSIC', cfg.frame in ('classic', 'both')),
        ('DC_FRAME_FD', cfg.frame in ('fd', 'both')),
        ('DC_FEATURE_INTERPRETER', interp),
        ('DC_FEATURE_VALUES', interp and cfg.reflective),
        ('DC_FEATURE_ENCODE', f['encode']),
        ('DC_FEATURE_DECODE', f['decode']),
        ('DC_FEATURE_WIDE', f['wide']),
        ('DC_FEATURE_FLOAT16', f['float16']),
        ('DC_FEATURE_UNION', f['union']),
        ('DC_FEATURE_STRUCT_ARRAYS', f['struct_arrays']),
        ('DC_FEATURE_TAO_OPEN', f['tao_open']),
        ('DC_FEATURE_SERVICES', f['services']),
        ('DC_FEATURE_ALLOCATION', f['allocation']),
        ('DC_FEATURE_ALLOCATOR', f['allocator']),
        ('DC_FEATURE_CANARD_SHIM', f['canard_shim']),
    ]
    out = ['/* Build switches derived from the configured types (profile %s, frames %s). */' % (cfg.profile, cfg.frame)]
    out += ['#define %s %d' % (k, 1 if v else 0) for k, v in flags]
    # Dynamic acceptance (the transport's accept hook): on with the libcanard shim; define it as 1
    # before including dronecan.h to use the accept hook directly.
    out += ['#ifndef DC_FEATURE_DYNAMIC', '#define DC_FEATURE_DYNAMIC %d' % (1 if f['canard_shim'] else 0), '#endif']
    if f['canard_shim']:
        if cfg.frame in ('fd', 'both') and f['max_payload'] > 65472:
            raise ValueError('libcanard shim with CAN FD: the largest part (%d bytes) and its padding do not fit '
                             '16 bits; leave it out or build for classic frames' % f['max_payload'])
        out += ['#ifndef DC_CANARD_BUFFER_SIZE',
                '#define DC_CANARD_BUFFER_SIZE %dU   /* largest configured part */' % max(f['max_payload'], 64),
                '#endif']
    return out


def tiny_stored_bytes(length, fd):
    """Bytes dc_tiny_receive stores for the longest transfer of at most `length` payload bytes: the
    payload, plus on CAN FD the padding of the last frame (the 2-byte transfer CRC is not stored)."""
    if not fd:
        return length

    def padded(n):
        last = n + 2                       # the stream: transfer CRC, then the payload
        while last > 63:
            last -= 63
        data = last + 1                    # with the tail byte
        dlc = data if data <= 8 else min(x for x in (12, 16, 20, 24, 32, 48, 64) if x >= data)
        return n + dlc - data

    # The padding is under 16 bytes, so a shorter transfer than length - 15 cannot store more.
    return max(padded(n) for n in range(max(0, length - 15), length + 1))


def accept_entries(plan):
    """(transfer, data type ID, CRC seed, max bytes) for every part the bootloader receives."""
    rows = []
    for t in plan.types:
        if t.default_id is None:
            continue
        for pname, part in t.parts():
            if not plan.part_modes(t, pname) & {'decode', 'view'}:
                continue
            transfer = {'message': 'DC_TRANSFER_MESSAGE', 'request': 'DC_TRANSFER_REQUEST',
                        'response': 'DC_TRANSFER_RESPONSE'}[pname]
            rows.append((transfer, t.default_id, t.crc_seed(), part.max_bytes(tao=False), t.full_name, pname))
    return rows


def generate(ns, plan_or_types, names=False, symbol='dronecan_schema'):
    """Return (header_text, source_text) for a config.Plan (or a list of types, full profile)."""
    from .fastpath import FastPath
    plan = as_plan(ns, plan_or_types, names)
    cfg = plan.config
    boot = cfg.profile == 'bootloader'
    names = cfg.names
    types = plan.types
    check_type_names(types)
    fp = FastPath(plan, symbol)
    pub_decl, pub_defs = fp.public()
    view_decls = fp.view_struct_decls()
    has_interp = not boot and bool(types)      # a transport-only build has no types to interpret
    blob = schema_mod.build(types, names=names, ids=plan.config.reflective) if has_interp else None
    max_depth = max((t.depth() for t in types), default=1)
    selection = ', '.join(t.full_name for t in types) if len(types) <= 12 else '%d types' % len(types)
    interp = sorted(n for n, c in cfg.codecs.items() if c == 'interpreter')
    selection += '.\n * Codecs: %s' % ('generated code for every type' if not interp else
                                          'interpreter for %s; generated code for the rest' % ', '.join(interp))
    if cfg.selection:
        selection += '.\n * Size selection: %s' % cfg.selection
    if cfg.dsdlc:
        selection += '.\n * dsdlc compatibility: on%s' % (', with the libcanard shim' if cfg.canard_shim else '')
    if cfg.services:
        selection += '.\n * Services: %s' % ', '.join(cfg.services)
    blob_text = 'no schema blob' if blob is None else 'schema blob %d bytes (CRC-64 %016X); signatures and names %s' % (
        len(blob), crc64we(blob), 'included' if names else 'stripped')
    banner = ('/*\n * Generated by sfwa-dronecan %s.  Do not edit.\n'
              ' * Profile %s, frames %s.  Core %s (CRC-64 %016X); %s.\n'
              ' * Types: %s.\n */\n' % (GENERATOR_VERSION, cfg.profile, cfg.frame, read_core_version(),
                                        core_hash(), blob_text, selection))

    h = [banner, '#ifndef DRONECAN_H', '#define DRONECAN_H', '']
    h += feature_defines(plan)
    h += ['#ifndef DC_MAX_DEPTH', '#define DC_MAX_DEPTH %d' % max_depth, '#endif', '']
    if blob is not None:      # the blob is known now: fix its field index width at build time
        wide = struct.unpack_from('<H', blob, 6)[0] & schema_mod.FLAG_WIDE_INDEX
        h += ['#define DC_SCHEMA_INDEX_BYTES %d' % (2 if wide else 1), '']
    h.append(verbatim(CORE_HEADER, read_core(CORE_HEADER)))
    if cfg.dsdlc and cfg.canard_shim:
        h += ['', '/* libcanard\'s API on this transport; dsdlc-style decoders take its transfers. */']
        h.append(verbatim('dc_canard.h', read_core('dc_canard.h')))
    elif cfg.dsdlc:
        h += ['', '/* dsdlc compatibility: decoders take libcanard transfers. */', '#include <canard.h>']
    h += ['', '/* ==== generated types ==== */', '', '#ifdef __cplusplus', 'extern "C" {', '#endif', '']
    if has_interp:
        h.append('extern const dc_schema_t %s;' % symbol)
        h.append('')
        for i, t in enumerate(types):
            h.append('#define DC_TYPE_%s %d' % (underscored(t.full_name).upper(), i))
        h.append('')
    for t in dependency_order(types):
        for part_name, part in t.parts():
            d = define(t, part_name)
            h.append('/* %s%s */' % (t.full_name, '' if part_name == 'message' else ' (%s)' % part_name))
            if t.default_id is not None:
                h.append('#define %s_ID %d' % (d, t.default_id))
            h.append('#define %s_SIGNATURE (0x%016XULL)' % (d, t.data_type_signature()))
            h.append('#define %s_CRC_SEED (0x%04XU)' % (d, t.crc_seed()))
            h.append('#define %s_MAX_SIZE %d' % (d, part.max_bytes(tao=False)))
            tr = {'message': 'DC_TRANSFER_MESSAGE', 'request': 'DC_TRANSFER_REQUEST',
                  'response': 'DC_TRANSFER_RESPONSE'}[part_name]
            if t.default_id is not None:
                h.append('#define DC_XFER_%s %s, %s_ID, %s_CRC_SEED, %s_MAX_SIZE' % (d, tr, d, d, d))
            h.append('#define DC_XFER_%s_AT(dtid) %s, (dtid), %s_CRC_SEED, %s_MAX_SIZE' % (d, tr, d, d))
            for c in part.constants:
                h.append('#define %s_%s %s' % (d, c.name.upper(), c_literal(c.type, c.value)))
            h += struct_decl(t, part_name, part, cfg.dsdlc and t.default_id is not None)
            h.append('')
    h += view_decls
    if pub_decl:
        h.append('/* Fast path.  Encoders need a buffer of the part\'s MAX_SIZE bytes; `tao` is true on classic CAN')
        h.append(' * and false on CAN FD (ignored when the build has one frame format).  Results: bytes, or DC_ERR_*. */')
        h += pub_decl
        h.append('')
    if plan.features['services']:
        h.append(verbatim('dc_services.h', read_core('dc_services.h')))
    if cfg.dsdlc:
        h += dsdlc_declarations(plan, fp)
    if boot:
        rows = accept_entries(plan)
        fd = cfg.frame == 'fd'
        for r in rows:
            if tiny_stored_bytes(r[3], fd) > 0xFFFF:
                raise ValueError('bootloader profile: %s %s (%d bytes%s) does not fit the 16-bit reassembly '
                                 'buffer; leave it out%s' % (r[4], r[5], r[3], ' with CAN FD padding' if fd else '',
                                                             ' or build for classic frames' if fd else ''))
        biggest = max([r[3] for r in rows] or [0]) + (16 if fd else 0)
        h.append('/* Reassembly buffer the bootloader transport needs for the accepted types. */')
        h.append('#define DC_TINY_BUFFER_SIZE %d' % min(max(biggest, 1), 0xFFFF))
        h.append('')
    h += ['#ifdef __cplusplus', '}', '#endif', '', '#endif /* DRONECAN_H */', '']

    c = [banner, '#include "dronecan.h"', '']
    core_files = ['dc_bits.c']
    if plan.features['float16']:
        core_files.append('dc_float16.c')
    if boot:
        core_files.append('dc_tiny.c')
    else:
        if has_interp:
            c.append(verbatim(CORE_INTERNAL, read_core(CORE_INTERNAL)))
            core_files += ['dc_schema.c', 'dc_interp.c']
        core_files.append('dc_node.c')
        if plan.features['services']:
            core_files.append('dc_services.c')
        if plan.features['canard_shim']:
            core_files.append('dc_canard.c')
    for name in core_files:
        c.append(verbatim(name, read_core(name)))
    c += ['', '/* ==== generated ==== */', '#line 1 "dronecan.c"', '']
    if has_interp:
        c.append('static const uint8_t dc_schema_blob[%d] = {' % len(blob))
        for i in range(0, len(blob), 16):
            c.append('    ' + ', '.join('0x%02X' % b for b in blob[i:i + 16]) + ',')
        c.append('};')
        c.append('')
        # Struct tier layout: one entry per schema field, in the blob's field order.
        rows, unions = [], []
        for t in types:
            for part_name, part in t.parts():
                st = 'struct ' + prefix(t, part_name)
                c.append('_Static_assert(sizeof(%s) <= 0xFFFFU, "dc_field_layout_t holds 16-bit offsets");' % st)
                rows += layout_entries(t, part_name, part)
                if part.union:
                    unions.append('enum %s_type_t' % prefix(t, part_name))
        for u in unions[1:]:
            c.append('_Static_assert(sizeof(%s) == sizeof(%s), "union tags share one size");' % (u, unions[0]))
        c.append('')
        c.append('static const dc_field_layout_t dc_fields[%d] = {' % max(len(rows), 1))
        c += rows or ['    {0, 0, 0},']
        c.append('};')
        c.append('')
        c.append('const dc_schema_t %s = {dc_schema_blob, %d, dc_fields, %s};'
                 % (symbol, len(blob), 'sizeof(%s)' % unions[0] if unions else '0'))
        c.append('')
    elif boot:
        rows = accept_entries(plan)
        c.append('const dc_accept_t dc_accept_table[%d] = {' % max(len(rows), 1))
        for transfer, dtid, seed, _mx, name, pname in rows:
            c.append('    {%d, 0x%04XU, %s},   /* %s%s */' % (dtid, seed, transfer, name,
                                                             '' if pname == 'message' else ' ' + pname))
        if not rows:
            c.append('    {0, 0, 0},')
        c.append('};')
        c.append('const uint8_t dc_accept_count = %d;' % len(rows))
        c.append('')
    if fp.bodies:
        c.append('/* Fast-path workers, specialised by entry bit alignment and TAO state. */')
        c += fp.protos
        c.append('')
        c += fp.bodies
    c += pub_defs
    if cfg.dsdlc:
        c += dsdlc_definitions(plan, fp)
    text = '\n'.join(c)
    marker = '#line 1 "dronecan.c"'
    line_no = text[:text.index(marker)].count('\n') + 2
    text = text.replace(marker, '#line %d "dronecan.c"' % line_no)
    return '\n'.join(h), text


def read_core_version():
    m = re.search(r'DC_VERSION_MAJOR (\d+)\s+#define DC_VERSION_MINOR (\d+)', read_core(CORE_HEADER))
    return '%s.%s' % m.groups() if m else '?'


def dsdlc_parts(plan, fp):
    """(type, part name, prefix) for every part that has both a generated encoder and decoder."""
    have = {}
    for mode, t, pname, p, _ in fp.functions():
        have.setdefault((t.full_name, pname), set()).add(mode)
    out = []
    for t in plan.types:
        for pname, _ in t.parts():
            if {'encode', 'decode'} <= have.get((t.full_name, pname), set()):
                out.append((t, pname, prefix(t, pname)))
    return out


def dsdlc_declarations(plan, fp):
    """dronecan_dsdlc's API: X_encode/X_decode as static inline wrappers (no code of their own),
    the service-level _ID/_SIGNATURE macros, and libcanard's C++ wrapper classes."""
    shim = plan.config.canard_shim
    out = ['/* dsdlc-compatible API: X_encode(msg, buffer[, tao]) returns the length (0 if the message cannot be',
           ' * encoded); X_decode(transfer, msg) returns true on failure. */',
           '#if CANARD_ENABLE_TAO_OPTION', '#define DC_CANARD_TAO(t) ((t)->tao)', '#else',
           '#define DC_CANARD_TAO(t) true', '#endif']
    if not shim:
        out += ['/* Copy a libcanard transfer (possibly scattered over buffer blocks) into contiguous memory. */',
                'uint16_t dc_canard_gather(const CanardRxTransfer* t, uint8_t* buf, uint16_t cap);',
                '/* X_decode() gathers a transfer on the stack, in at most DC_CANARD_DECODE_STACK bytes (the part plus',
                ' * CAN FD padding when that is less); X_decode_scratch() gathers it in the caller\'s buffer instead.',
                ' * A transfer longer than the buffer, where the part allows it, is refused rather than cut short. */',
                '#ifndef DC_CANARD_DECODE_STACK',
                '#define DC_CANARD_DECODE_STACK 1024U',
                '#endif',
                '#if DC_CANARD_DECODE_STACK > 0xFFFF',
                '#error "DC_CANARD_DECODE_STACK is at most 65535: a libcanard transfer\'s length is 16 bits"',
                '#endif']
    for t, pname, p in dsdlc_parts(plan, fp):
        d = define(t, pname)
        out += ['static inline uint32_t %s_encode(struct %s* msg, uint8_t* buffer' % (p, p),
                '#if CANARD_ENABLE_TAO_OPTION', '    , bool tao', '#endif', ') {',
                '#if !CANARD_ENABLE_TAO_OPTION', '    const bool tao = true;', '#endif']
        if fp.can_fail_encode(t, pname):
            out += ['    const int32_t n = dc_encode_%s(msg, buffer, tao);' % p,
                    '    return n < 0 ? 0U : (uint32_t)n;', '}']
        else:
            out += ['    return (uint32_t)dc_encode_%s(msg, buffer, tao);' % p, '}']
        if fp.fixed_size('d', t, pname) == 0:      # nothing to decode
            if not shim:
                out += ['static inline bool %s_decode_scratch(const CanardRxTransfer* transfer, struct %s* msg,' % (p, p),
                        '                                     uint8_t* scratch, uint16_t cap) {',
                        '    (void)transfer; (void)msg; (void)scratch; (void)cap;', '    return false;', '}']
            out += ['static inline bool %s_decode(const CanardRxTransfer* transfer, struct %s* msg) {' % (p, p),
                    '    (void)transfer;', '    (void)msg;', '    return false;', '}']
        elif shim:      # the shim's payloads are contiguous: decode in place
            out += ['static inline bool %s_decode(const CanardRxTransfer* transfer, struct %s* msg) {' % (p, p),
                    '    return dc_decode_%s(transfer->payload_head, transfer->payload_len, msg, DC_CANARD_TAO(transfer)) < 0;'
                    % p, '}']
        else:
            # Gathered into bounded storage (sfwa-dronecan): the stack buffer is the part plus CAN FD
            # padding, but no more than DC_CANARD_DECODE_STACK (at most 65535, so the capacity cannot
            # wrap); a type with a larger MAX_SIZE would otherwise put it all on a task's stack.
            out += ['static inline bool %s_decode_scratch(const CanardRxTransfer* transfer, struct %s* msg,' % (p, p),
                    '                                     uint8_t* scratch, uint16_t cap) {',
                    '    if (transfer->payload_len > cap && cap < %s_MAX_SIZE + 64U) return true;   /* would be cut short */' % d,
                    '    const uint16_t n = dc_canard_gather(transfer, scratch, cap);',
                    '    return dc_decode_%s(scratch, n, msg, DC_CANARD_TAO(transfer)) < 0;' % p, '}',
                    '#if %s_MAX_SIZE + 64U > DC_CANARD_DECODE_STACK' % d,
                    '#pragma message("%s_decode() takes transfers up to DC_CANARD_DECODE_STACK bytes; '
                    '%s_decode_scratch() takes longer ones")' % (p, p),
                    '#endif',
                    'static inline bool %s_decode(const CanardRxTransfer* transfer, struct %s* msg) {' % (p, p),
                    '    uint8_t buf[%s_MAX_SIZE + 64U < DC_CANARD_DECODE_STACK ? %s_MAX_SIZE + 64U : DC_CANARD_DECODE_STACK];'
                    % (d, d),
                    '    return %s_decode_scratch(transfer, msg, buf, (uint16_t)sizeof buf);' % p, '}']
    services = {}
    for t, pname, p in dsdlc_parts(plan, fp):
        if t.kind == 'service':
            services.setdefault(t.full_name, (t, set()))[1].add(pname)
    for name, (t, parts) in sorted(services.items()):
        if t.default_id is not None:
            d = underscored(name).upper()
            out.append('#define %s_ID %d' % (d, t.default_id))
            out.append('#define %s_SIGNATURE (0x%016XULL)' % (d, t.data_type_signature()))
    out += ['', '#ifdef __cplusplus', '}', '#endif', '',
            '#if defined(__cplusplus) && defined(DRONECAN_CXX_WRAPPERS)', '#include <canard/cxx_wrappers.h>']
    for t, pname, p in dsdlc_parts(plan, fp):
        if t.default_id is None:
            continue
        u = underscored(t.full_name)
        if t.kind == 'message':
            out.append('BROADCAST_MESSAGE_CXX_IFACE(%s, %s_ID, %s_SIGNATURE, %s_MAX_SIZE);' % (u, u.upper(), u.upper(), u.upper()))
        elif pname == 'request' and 'response' in services.get(t.full_name, (None, set()))[1]:
            out.append('SERVICE_MESSAGE_CXX_IFACE(%s, %s_ID, %s_SIGNATURE, %s_REQUEST_MAX_SIZE, %s_RESPONSE_MAX_SIZE);'
                       % (u, u.upper(), u.upper(), u.upper(), u.upper()))
    out += ['#endif', '', '#ifdef __cplusplus', 'extern "C" {', '#endif', '']
    return out


def dsdlc_definitions(plan, fp):
    """The out-of-line part of the dsdlc API: only the libcanard gather helper (the wrappers are inline)."""
    if plan.config.canard_shim:
        return []
    return ['', '/* ==== dsdlc compatibility ==== */',
            'uint16_t dc_canard_gather(const CanardRxTransfer* t, uint8_t* buf, uint16_t cap) {',
            '    const uint16_t n = t->payload_len < cap ? t->payload_len : cap;',
            '    for (uint16_t i = 0; i < n; i++) {',
            '        (void)canardDecodeScalar(t, (uint32_t)i * 8U, 8, false, &buf[i]);',
            '    }',
            '    return n;',
            '}', '']


def dsdlc_headers(plan):
    """dronecan_dsdlc's file names, each including dronecan.h, plus dronecan_msgs.h."""
    files = {}
    stub = '#pragma once\n#include "dronecan.h"\n'
    for t in plan.types:
        files[t.full_name + '.h'] = stub
        if t.kind == 'service':
            files[t.full_name + '_req.h'] = stub
            files[t.full_name + '_res.h'] = stub
    files['dronecan_msgs.h'] = stub
    if plan.config.canard_shim:
        files['canard.h'] = stub
    return files


def node_template(plan):
    """Emit a self-contained single-node starter C file (dronecan_node_template.c) with
    annotated tunable parameters, subscription wiring, arena sizing, and driver hooks."""
    cfg = plan.config
    if cfg.profile == 'bootloader':
        return _bootloader_template(plan)
    return _full_node_template(plan)


def _service_owned_rx(services):
    """(full_name, part_name) pairs already subscribed by DC_SERVICES_SUBSCRIPTIONS()."""
    owned = set()
    if 'node' in services:
        owned.add(('uavcan.protocol.GetNodeInfo', 'request'))
    if 'allocation' in services or 'allocator' in services:
        owned.add(('uavcan.protocol.dynamic_node_id.Allocation', 'message'))
    if 'allocator' in services:
        owned.add(('uavcan.protocol.NodeStatus', 'message'))
        owned.add(('uavcan.protocol.GetNodeInfo', 'response'))
    return owned


def _full_node_template(plan):
    cfg = plan.config
    has_svc = plan.features['services']
    has_alloc = plan.features['allocation']
    has_allocator = plan.features['allocator']
    owned = _service_owned_rx(cfg.services)

    # Collect explicitly configured RX parts (outside built-in services) and TX parts.
    rx_entries = []   # (t, part_name, part, modes)
    tx_msgs = []      # (t, part_name, part)
    tx_reqs = []      # (t, part_name, part)
    max_tx_bytes = 0
    if cfg.requested is not None:
        for name in sorted(cfg.requested):
            t = plan.ns.types[name]
            spec = cfg.requested[name]
            for pname, part in t.parts():
                req_modes = spec.get(pname, spec.get('*', set()))
                if not req_modes:
                    continue
                if (req_modes & {'decode', 'view'}) and (name, pname) not in owned:
                    rx_entries.append((t, pname, part, req_modes))
                if 'encode' in req_modes:
                    max_tx_bytes = max(max_tx_bytes, part.max_bytes(tao=(cfg.frame == 'classic')))
                    if pname == 'message':
                        tx_msgs.append((t, pname, part))
                    elif pname == 'request':
                        tx_reqs.append((t, pname, part))

    # Derive sensible, clearly commented starter capacities for single-node firmware.
    per_frame = 63 if cfg.frame == 'fd' else 7
    longest_frames = 1 if max_tx_bytes <= per_frame else ((max_tx_bytes + 2 + per_frame - 1) // per_frame)
    tx_cap = max(16 if cfg.frame != 'fd' else 8, min(64, longest_frames * 2))
    out_streams = len(tx_msgs) + len(tx_reqs) + (1 if has_svc else 0)
    tid_slots = max(4 if cfg.requested is None else 2, out_streams)
    pending_reqs = max(2 if tx_reqs else 0, 1 if has_allocator else 0)
    default_node_id = 0 if (has_alloc and not has_allocator) else 42
    send_fd_default = 'true' if cfg.frame == 'fd' else 'false'

    out = [
        '/*',
        ' * Single-node firmware starter template generated by sfwa-dronecan %s.' % GENERATOR_VERSION,
        ' * Profile: full, frames: %s%s.' % (cfg.frame, ', services: ' + ', '.join(cfg.services) if cfg.services else ''),
        ' *',
        ' * Copy this file into your application source tree and edit each TODO.',
        ' * Regenerating dronecan.h / dronecan.c will overwrite files in the generator',
        ' * output directory, so keep your edited copy outside that directory.',
        ' */',
        '#include "dronecan.h"',
        '#include <string.h>',
        '',
        '/* ---- Tunable node parameters (adjust for your bus and RAM budget) --------',
        ' * APP_NODE_ID          Static node ID 1..127.  Set to 0U to request a dynamic',
        ' *                      node ID at boot (requires --services node,allocation).',
        ' * APP_CAN_INTERFACES   Redundant CAN buses (1..DC_MAX_IFACES).  Adding a second',
        ' *                      interface costs 0 B of extra arena RAM.',
        ' * APP_TX_CAPACITY      Max CAN frames queued for TX at once.  Every transfer',
        ' *                      queues atomically (all frames or none), so keep this',
        ' *                      >= the longest outgoing transfer frame count plus burst',
        ' *                      headroom.  Cost: 32 B/frame (classic), 88 B/frame (FD).',
        ' * APP_TID_SLOTS        Distinct outbound message/request streams active within',
        ' *                      the 2-second transfer-ID timeout (Chapter 4.1).',
        ' * APP_PENDING_REQUESTS Concurrent in-flight dc_request() service calls (0U if',
        ' *                      this node never initiates service requests). */',
        '#define APP_NODE_ID          %dU  /* TODO: set your node ID (1..127, or 0U with allocation) */' % default_node_id,
        '#define APP_CAN_INTERFACES   1U   /* TODO: set to 2U for dual-redundant CAN */',
        '#define APP_TX_CAPACITY      %dU  /* TODO: tune TX queue depth (frames) */' % tx_cap,
        '#define APP_TID_SLOTS        %dU  /* TODO: >= concurrent outbound streams per 2 s */' % tid_slots,
        '#define APP_PENDING_REQUESTS %dU  /* TODO: >= concurrent dc_request() calls */' % pending_reqs,
        '',
    ]

    # Emit custom DTID placeholders for any explicitly requested decoded type without default_id.
    custom_dtid = 20000
    custom_defs = []
    for t, pname, _part, _modes in rx_entries:
        if t.default_id is None:
            d = define(t, pname)
            if pname == 'message':
                dtid_val = custom_dtid
                custom_dtid += 1
            else:
                dtid_val = 200
            custom_defs.append('#define APP_DTID_%s %dU  /* TODO: assign your vendor DTID (%s) */' % (d, dtid_val, t.full_name))
    if custom_defs:
        out += ['/* ---- Vendor DTID assignments (types with no default DTID in DSDL) ------- */']
        out += custom_defs + ['']

    # Emit receive handler stubs for messages and service requests.
    handlers = []
    for t, pname, part, modes in rx_entries:
        if pname == 'response':
            continue
        p = prefix(t, pname)
        use_view = 'decode' not in modes and 'view' in modes
        st = 'struct %s_view' % p if use_view else 'struct %s' % p
        fn = 'dc_view_%s' % p if use_view else 'dc_decode_%s' % p
        handlers += [
            'static void on_%s(dc_node_t* node, const dc_transfer_t* xfer, void* user)' % p,
            '{',
            '    (void)node;',
            '    (void)user;',
            '    %s msg;' % st,
            '    /* Pass !xfer->canfd so classic frames decode with TAO on and FD frames with TAO off. */',
            '    if (%s(xfer->payload, xfer->length, &msg, !xfer->canfd) < 0) {' % fn,
            '        return;',
            '    }',
            '    /* TODO: handle decoded %s %s in `msg`. */' % (t.full_name, pname),
            '    (void)msg;',
        ]
        # If this is a service request and the response encoder was generated, show dc_respond().
        if pname == 'request' and 'encode' in plan.part_modes(t, 'response'):
            rp = prefix(t, 'response')
            rd = define(t, 'response')
            rsp_part = t.response
            buf_decl = ('uint8_t buf[%s_MAX_SIZE];' % rd) if rsp_part.max_bytes(tao=False) > 0 else 'uint8_t buf[1];'
            handlers += [
                '    struct %s rsp;' % rp,
                '    memset(&rsp, 0, sizeof rsp);',
                '    /* TODO: populate `rsp` fields before responding. */',
                '    %s' % buf_decl,
                '    int32_t n = dc_encode_%s(&rsp, buf, !xfer->canfd);' % rp,
                '    if (n >= 0) {',
                '        (void)dc_respond(node, xfer, %s_CRC_SEED, buf, (uint16_t)n, xfer->timestamp_us);' % rd,
                '    }',
            ]
        handlers += ['}', '']

    if handlers:
        out += ['/* ---- Receive handlers (TODO: implement application logic) ---------------- */']
        out += handlers

    if has_alloc:
        out += [
            '/* TODO: replace with a hardware RNG or UID-seeded PRNG for dynamic node ID allocation. */',
            'static uint32_t app_prng(void* user)',
            '{',
            '    uint32_t* state = (uint32_t*)user;',
            '    *state = (*state * 1664525U) + 1013904223U;',
            '    return *state;',
            '}',
            '',
        ]

    # Single-source-of-truth subscription list and compile-time arena.
    out += [
        '/* ---- Subscriptions and compile-time arena --------------------------------',
        ' * List each application subscription ONCE in APP_SUBS(X):',
        ' *   X(DC_XFER_<TYPE>, senders, handler, user_ctx)',
        ' * `senders` is the max number of distinct peers transmitting that type at the',
        ' * same time (e.g. 1U for a single controller, 4U for four ESCs).  For service',
        ' * responses consumed by dc_request(), pass NULL as the handler.',
        ' * Both g_subs[] and g_arena[] are derived automatically from APP_SUBS. */',
    ]
    if rx_entries:
        lines = ['#define APP_SUBS(X) \\']
        for idx, (t, pname, _part, _modes) in enumerate(rx_entries):
            d = define(t, pname)
            p = prefix(t, pname)
            xfer = ('DC_XFER_%s' % d) if t.default_id is not None else ('DC_XFER_%s_AT(APP_DTID_%s)' % (d, d))
            handler = 'NULL' if pname == 'response' else ('on_%s' % p)
            cont = ' \\' if idx + 1 < len(rx_entries) else ''
            lines.append('    X(%s, 1U, %s, NULL)%s' % (xfer, handler, cont))
        out += lines
    else:
        sample = next((t for t in plan.types if t.kind == 'message' and t.default_id is not None), None)
        hint = ('DC_XFER_%s' % define(sample, 'message')) if sample else 'DC_XFER_<TYPE>'
        out += [
            '/* TODO: add X(%s, 1U, on_handler, NULL) entries for types this node receives. */' % hint,
            '#define APP_SUBS(X)',
        ]
    out += ['']

    out.append('static dc_node_t g_node;')
    if has_svc:
        out.append('static dc_services_t g_svc;')
    if has_alloc:
        out.append('static uint32_t g_prng_state = 0x12345678U;  /* TODO: seed from MCU unique ID */')
    if has_svc or rx_entries:
        out.append('static const dc_subscription_t g_subs[] = {')
        if has_svc:
            out.append('    DC_SERVICES_SUBSCRIPTIONS(&g_svc),')
        out.append('    APP_SUBS(DC_SUB_ENTRY)')
        out.append('};')
    if has_svc:
        out.append('static _Alignas(8) uint8_t g_arena[')
        out.append('    DC_SERVICES_ARENA_SIZE(APP_SUBS, APP_TX_CAPACITY, APP_TID_SLOTS, APP_PENDING_REQUESTS)];')
    else:
        out.append('static _Alignas(8) uint8_t g_arena[')
        out.append('    DC_ARENA_SIZE(APP_SUBS, APP_TX_CAPACITY, APP_TID_SLOTS, APP_PENDING_REQUESTS)];')
    out += [
        '',
        '/* ---- Hardware CAN driver hook (TODO: connect to your CAN peripheral) -----',
        ' * Transmit one frame on interface `iface` (0..APP_CAN_INTERFACES-1).',
        ' * Return true if the frame was accepted into a hardware TX mailbox/FIFO,',
        ' * or false if the mailbox is full (the frame stays queued for the next drain).',
        ' * Honor (frame->flags & DC_FRAME_FLAG_ANONYMOUS) with single-shot TX and',
        ' * configure the hardware TX FIFO in FIFO mode (no priority reordering for equal IDs). */',
        'static bool app_can_hw_send(uint8_t iface, const dc_frame_t* frame)',
        '{',
        '    (void)iface;',
        '    (void)frame;',
        '    /* TODO: write `frame` to your CAN/FDCAN controller and return true on success. */',
        '    return false;',
        '}',
        '',
        '/* Entry points to call from your firmware (move prototypes to a header if desired). */',
        'int app_can_init(uint64_t now_us);',
        'void app_can_drain_tx(uint64_t now_us);',
        'int app_can_rx_frame(const dc_frame_t* frame, uint64_t now_us);',
        'void app_can_tick(uint64_t now_us);',
        '',
        '/* Call once at boot with your monotonic microsecond clock `now_us`. */',
        'int app_can_init(uint64_t now_us)',
        '{',
        '    dc_node_config_t cfg;',
        '    memset(&cfg, 0, sizeof cfg);',
    ]
    if has_svc or rx_entries:
        out.append('    cfg.subscriptions = g_subs;')
        out.append('    cfg.subscription_count = (uint16_t)(sizeof g_subs / sizeof g_subs[0]);')
    out += [
        '    cfg.node_id = APP_NODE_ID;',
        '    cfg.interfaces = APP_CAN_INTERFACES;',
        '    cfg.fd = %s;  /* true: transmit CAN FD (TAO off); false: classic CAN (TAO on) */' % send_fd_default,
        '    cfg.tx_capacity = APP_TX_CAPACITY;',
        '    cfg.tid_slots = APP_TID_SLOTS;',
        '    cfg.pending_requests = APP_PENDING_REQUESTS;',
        '',
        '    int rc = dc_node_init(&g_node, &cfg, g_arena, sizeof g_arena);',
        '    if (rc != DC_OK) {',
        '        return rc;',
        '    }',
    ]
    if has_svc:
        out += [
            '',
            '    /* TODO: populate node identity reported by uavcan.protocol.GetNodeInfo. */',
            '    memset(&g_svc, 0, sizeof g_svc);',
            '    g_svc.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;',
            '    g_svc.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;',
            '    g_svc.info.software_version.major = 1U;',
            '    g_svc.info.software_version.minor = 0U;',
            '    g_svc.info.hardware_version.major = 1U;',
            '    /* TODO: copy your 128-bit MCU factory UID into g_svc.info.hardware_version.unique_id[16]. */',
            '    g_svc.info.name.len = 14U;',
            '    memcpy(g_svc.info.name.data, "com.example.id", 14U);',
        ]
        if has_alloc:
            out += [
                '    g_svc.preferred_node_id = 0U;  /* TODO: optional preferred ID (0 = any) */',
                '    g_svc.random = app_prng;',
                '    g_svc.random_user = &g_prng_state;',
            ]
        if has_allocator:
            out += [
                '    g_svc.allocator_enabled = true;  /* TODO: enable centralized ID allocator */',
            ]
        out.append('    dc_services_init(&g_svc, &g_node, now_us);')
    else:
        out.append('    (void)now_us;')
    out += [
        '    return DC_OK;',
        '}',
        '',
        '/* Drain queued TX frames into each CAN interface\'s hardware TX FIFO. */',
        'void app_can_drain_tx(uint64_t now_us)',
        '{',
        '    for (uint8_t iface = 0U; iface < APP_CAN_INTERFACES; iface++) {',
        '        const dc_frame_t* frame;',
        '        while ((frame = dc_tx_peek(&g_node, iface, now_us)) != NULL) {',
        '            if (!app_can_hw_send(iface, frame)) {',
        '                break;',
        '            }',
        '            dc_tx_pop(&g_node, iface);',
        '        }',
        '    }',
        '}',
        '',
        '/* Feed every received CAN frame (with frame->iface = 0..APP_CAN_INTERFACES-1). */',
        'int app_can_rx_frame(const dc_frame_t* frame, uint64_t now_us)',
        '{',
        '    int rc = dc_rx_frame(&g_node, frame, now_us);',
        '    app_can_drain_tx(now_us);',
        '    return rc;',
        '}',
        '',
        '/* Call periodically (~10 ms) to expire deadlines, run services, and drain TX. */',
        'void app_can_tick(uint64_t now_us)',
        '{',
        '    dc_node_tick(&g_node, now_us);',
    ]
    if has_svc:
        out.append('    dc_services_tick(&g_svc, now_us);')
    out += [
        '    app_can_drain_tx(now_us);',
        '}',
        '',
    ]
    return '\n'.join(out)


def _bootloader_template(plan):
    cfg = plan.config
    fd_flag = 'DC_FRAME_FLAG_FD' if cfg.frame == 'fd' else '0U'
    out = [
        '/*',
        ' * Bootloader starter template generated by sfwa-dronecan %s.' % GENERATOR_VERSION,
        ' * Profile: bootloader (dc_tiny_*), frames: %s, zero libc.' % cfg.frame,
        ' *',
        ' * Copy this file into your bootloader source tree and implement dc_frame_send()',
        ' * plus the transfer dispatch cases below.',
        ' */',
        '#include "dronecan.h"',
        '',
        '#define BOOT_NODE_ID 0U  /* TODO: 0U for dynamic allocation, or 1..127 if known */',
        '',
        'static dc_tiny_t g_tiny;',
        'static uint8_t g_rx_buf[DC_TINY_BUFFER_SIZE];',
        '',
        '/* Required by dc_tiny_send(): block until one CAN frame is queued for transmission.',
        ' * Honor (frame->flags & DC_FRAME_FLAG_ANONYMOUS) with single-shot TX (no retries). */',
        'void dc_frame_send(const dc_frame_t* frame)',
        '{',
        '    (void)frame;',
        '    /* TODO: transmit `frame` via your CAN controller (flags=%s). */' % fd_flag,
        '}',
        '',
        'void app_boot_init(void);',
        'void app_boot_rx_frame(const dc_frame_t* frame, uint32_t now_ms);',
        '',
        'void app_boot_init(void)',
        '{',
        '    dc_tiny_init(&g_tiny, BOOT_NODE_ID, g_rx_buf, (uint16_t)sizeof g_rx_buf);',
        '}',
        '',
        'void app_boot_rx_frame(const dc_frame_t* frame, uint32_t now_ms)',
        '{',
        '    dc_transfer_t xfer;',
        '    if (!dc_tiny_receive(&g_tiny, frame, now_ms, &xfer)) {',
        '        return;',
        '    }',
        '    /* TODO: dispatch completed transfers on (xfer.transfer, xfer.data_type_id). */',
        '    (void)xfer;',
        '}',
        '',
    ]
    return '\n'.join(out)


def write(out_dir, header, source, extra=None):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'dronecan.h'), 'w', encoding='ascii') as f:
        f.write(header)
    with open(os.path.join(out_dir, 'dronecan.c'), 'w', encoding='ascii') as f:
        f.write(source)
    for name, text in (extra or {}).items():
        with open(os.path.join(out_dir, name), 'w', encoding='ascii') as f:
            f.write(text)


def extract_core(text, name):
    """The verbatim region for one core file, for CI to compare against the released core."""
    start = text.index(BEGIN_CORE % name) + len(BEGIN_CORE % name) + 1
    start = text.index('\n', start) + 1            # skip the #line directive
    end = text.index(END_CORE % name)
    return text[start:end]
