"""Emit the amalgamated dronecan.h and dronecan.c.

dronecan.h = the core header (verbatim) + generated structs, constants and type indices.
dronecan.c = the core sources (verbatim, with #line directives) + schema blob + layout tables.
"""

import os
import re

from . import schema as schema_mod
from .dsdl import crc64we

GENERATOR_VERSION = '0.2.0'
HERE = os.path.dirname(os.path.abspath(__file__))
CORE_DIRS = [os.path.join(HERE, 'core'), os.path.join(HERE, '..', '..', 'c', 'core')]
CORE_HEADER = 'dronecan_core.h'
CORE_INTERNAL = 'dc_internal.h'
CORE_SOURCES = ['dc_bits.c', 'dc_schema.c', 'dc_float16.c', 'dc_interp.c', 'dc_tiny.c']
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
    stripped = re.sub(r'^#include "(dronecan_core|dc_internal)\.h"$', r'/* (included above) */', text, flags=re.M)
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


def field_decl(f):
    t = f.type
    if t.category == 'array':
        el = c_type(t.element)
        if t.mode == 'static':
            return '%s %s[%d];' % (el, f.name, t.max_size)
        return 'struct { uint%d_t len; %s data[%d]; } %s;' % (storage_bits(max(t.length_bits(), 1)), el, t.max_size, f.name)
    return '%s %s;' % (c_type(t), f.name)


def struct_decl(t, part_name, part):
    name = prefix(t, part_name)
    out = []
    fields = [f for f in part.fields if f.name is not None]
    if part.union:
        out.append('enum %s_type_t {' % name)
        for f in part.fields:
            out.append('    %s_%s,' % (name.upper(), f.name.upper()))
        out.append('};')
    out.append('struct %s {' % name)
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
        if tt.category == 'array' and tt.mode == 'dynamic':
            rows.append('    {offsetof(%s, %s), offsetof(%s, %s.data) - offsetof(%s, %s), sizeof(((%s*)0)->%s.data[0])},'
                        % (st, f.name, st, f.name, st, f.name, st, f.name))
        elif tt.category == 'array':
            rows.append('    {offsetof(%s, %s), 0, sizeof(((%s*)0)->%s[0])},' % (st, f.name, st, f.name))
        else:
            rows.append('    {offsetof(%s, %s), 0, 0},' % (st, f.name))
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
    flags = [
        ('DC_PROFILE_BOOTLOADER', boot),
        ('DC_FRAME_CLASSIC', cfg.frame in ('classic', 'both')),
        ('DC_FRAME_FD', cfg.frame in ('fd', 'both')),
        ('DC_FEATURE_INTERPRETER', not boot),
        ('DC_FEATURE_VALUES', not boot),
        ('DC_FEATURE_ENCODE', f['encode']),
        ('DC_FEATURE_DECODE', f['decode']),
        ('DC_FEATURE_WIDE', f['wide']),
        ('DC_FEATURE_FLOAT16', f['float16']),
        ('DC_FEATURE_UNION', f['union']),
        ('DC_FEATURE_STRUCT_ARRAYS', f['struct_arrays']),
        ('DC_FEATURE_TAO_OPEN', f['tao_open']),
    ]
    out = ['/* Build switches derived from the configured types (profile %s, frames %s). */' % (cfg.profile, cfg.frame)]
    out += ['#define %s %d' % (k, 1 if v else 0) for k, v in flags]
    return out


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
    fp = FastPath(plan)
    pub_decl, pub_defs = fp.public()
    view_decls = fp.view_struct_decls()
    blob = None if boot else schema_mod.build(types, names=names)
    max_depth = max((t.depth() for t in types), default=1)
    selection = ', '.join(t.full_name for t in types) if len(types) <= 12 else '%d types' % len(types)
    blob_text = 'no schema blob' if blob is None else 'schema blob %d bytes (CRC-64 %016X); names %s' % (
        len(blob), crc64we(blob), 'included' if names else 'stripped')
    banner = ('/*\n * Generated by sfwa-dronecan %s.  Do not edit.\n'
              ' * Profile %s, frames %s.  Core %s (CRC-64 %016X); %s.\n'
              ' * Types: %s.\n */\n' % (GENERATOR_VERSION, cfg.profile, cfg.frame, read_core_version(),
                                        core_hash(), blob_text, selection))

    h = [banner, '#ifndef DRONECAN_H', '#define DRONECAN_H', '']
    h += feature_defines(plan)
    h += ['#ifndef DC_MAX_DEPTH', '#define DC_MAX_DEPTH %d' % max_depth, '#endif', '']
    h.append(verbatim(CORE_HEADER, read_core(CORE_HEADER)))
    h += ['', '/* ==== generated types ==== */', '', '#ifdef __cplusplus', 'extern "C" {', '#endif', '']
    if not boot:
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
            for c in part.constants:
                h.append('#define %s_%s %s' % (d, c.name.upper(), c_literal(c.type, c.value)))
            h += struct_decl(t, part_name, part)
            h.append('')
    h += view_decls
    if pub_decl:
        h.append('/* Fast path.  Encoders need a buffer of the part\'s MAX_SIZE bytes; `tao` is true on classic CAN')
        h.append(' * and false on CAN FD (ignored when the build has one frame format).  Results: bytes, or DC_ERR_*. */')
        h += pub_decl
        h.append('')
    if boot:
        rows = accept_entries(plan)
        biggest = max([r[3] for r in rows] or [0]) + (16 if cfg.frame == 'fd' else 0)
        h.append('/* Reassembly buffer the bootloader transport needs for the accepted types. */')
        h.append('#define DC_TINY_BUFFER_SIZE %d' % max(biggest, 1))
        h.append('')
    h += ['#ifdef __cplusplus', '}', '#endif', '', '#endif /* DRONECAN_H */', '']

    c = [banner, '#include "dronecan.h"', '']
    core_files = ['dc_bits.c']
    if plan.features['float16']:
        core_files.append('dc_float16.c')
    if boot:
        core_files.append('dc_tiny.c')
    else:
        c.append(verbatim(CORE_INTERNAL, read_core(CORE_INTERNAL)))
        core_files += ['dc_schema.c', 'dc_interp.c']
    for name in core_files:
        c.append(verbatim(name, read_core(name)))
    c += ['', '/* ==== generated ==== */', '#line 1 "dronecan.c"', '']
    if not boot:
        c.append('static const uint8_t dc_schema_blob[%d] = {' % len(blob))
        for i in range(0, len(blob), 16):
            c.append('    ' + ', '.join('0x%02X' % b for b in blob[i:i + 16]) + ',')
        c.append('};')
        c.append('')
        for t in types:
            for part_name, part in t.parts():
                if part.fields:
                    c.append('static const dc_field_layout_t dc_fields_%s[] = {' % prefix(t, part_name))
                    c += layout_entries(t, part_name, part)
                    c.append('};')
        c.append('')
        c.append('static const dc_part_layout_t dc_layout[%d] = {' % (2 * len(types)))
        for t in types:
            parts = dict(t.parts())
            for slot, pname in ((0, 'request' if t.kind == 'service' else 'message'), (1, 'response')):
                part = parts.get(pname) if (slot == 0 or t.kind == 'service') else None
                if part is None:
                    c.append('    {NULL, 0, 0, 0},')
                    continue
                st = 'struct ' + prefix(t, pname)
                fields = 'dc_fields_%s' % prefix(t, pname) if part.fields else 'NULL'
                if part.union:
                    c.append('    {%s, sizeof(%s), offsetof(%s, union_tag), sizeof(((%s*)0)->union_tag)},'
                             % (fields, st, st, st))
                else:
                    c.append('    {%s, sizeof(%s), 0, 0},' % (fields, st))
        c.append('};')
        c.append('')
        c.append('const dc_schema_t %s = {dc_schema_blob, %d, dc_layout};' % (symbol, len(blob)))
        c.append('')
    else:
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
    text = '\n'.join(c)
    marker = '#line 1 "dronecan.c"'
    line_no = text[:text.index(marker)].count('\n') + 2
    text = text.replace(marker, '#line %d "dronecan.c"' % line_no)
    return '\n'.join(h), text


def read_core_version():
    m = re.search(r'DC_VERSION_MAJOR (\d+)\s+#define DC_VERSION_MINOR (\d+)', read_core(CORE_HEADER))
    return '%s.%s' % m.groups() if m else '?'


def write(out_dir, header, source):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'dronecan.h'), 'w', encoding='ascii') as f:
        f.write(header)
    with open(os.path.join(out_dir, 'dronecan.c'), 'w', encoding='ascii') as f:
        f.write(source)


def extract_core(text, name):
    """The verbatim region for one core file, for CI to compare against the released core."""
    start = text.index(BEGIN_CORE % name) + len(BEGIN_CORE % name) + 1
    start = text.index('\n', start) + 1            # skip the #line directive
    end = text.index(END_CORE % name)
    return text[start:end]
