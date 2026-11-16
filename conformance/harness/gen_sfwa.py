#!/usr/bin/env python3
"""Generate the serialization harness for the new library (sfwa-dronecan).

Usage: gen_sfwa.py <vectors.json> <out.c> <dsdl dir>...

Each case runs twice: through the struct tier (generated structs, dc_encode/dc_decode)
and through the value-list tier (dc_encode_values/dc_decode_values).  Struct assignment and
dumping reuse gen_native's C target, because the generated structs keep dsdlc's names.
Decoded value lists are printed raw; run.py converts them back with sfwa_dronecan.values.
"""

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))

import gen_native  # noqa: E402
from sfwa_dronecan import config, dsdl, fastpath, values as V  # noqa: E402
from sfwa_dronecan.cgen import prefix  # noqa: E402

PART = {'message': 'DC_PART_MESSAGE', 'request': 'DC_PART_REQUEST', 'response': 'DC_PART_RESPONSE'}
KIND = {V.BOOL: 'DC_VALUE_BOOL', V.UINT: 'DC_VALUE_UINT', V.INT: 'DC_VALUE_INT', V.FLOAT: 'DC_VALUE_FLOAT',
        V.COUNT: 'DC_VALUE_COUNT', V.TAG: 'DC_VALUE_TAG'}


def value_literal(kind, v):
    if kind == V.FLOAT:
        if math.isnan(v):
            text = 'NAN'
        elif math.isinf(v):
            text = 'INFINITY' if v > 0 else '(-INFINITY)'
        elif v == 0 and math.copysign(1, v) < 0:
            text = '(-0.0)'
        else:
            text = repr(v)
        return '{%s, {.f = %s}}' % (KIND[kind], text)
    if kind == V.INT:
        return '{%s, {.i = %s}}' % (KIND[kind], '(-9223372036854775807LL - 1)' if v == -(1 << 63) else '%dLL' % v)
    return '{%s, {.u = %dULL}}' % (KIND[kind], v)


PRELUDE = r'''
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "dronecan.h"
''' + gen_native.COMMON + r'''
static void dump_values(const dc_value_t* v, size_t n) {
    puts_("[");
    for (size_t i = 0; i < n; i++) {
        printf("%s[%u,", i ? "," : "", (unsigned)v[i].kind);
        if (v[i].kind == DC_VALUE_FLOAT) pf(v[i].v.f);
        else if (v[i].kind == DC_VALUE_INT) printf("%lld", (long long)v[i].v.i);
        else printf("%llu", (unsigned long long)v[i].v.u);
        puts_("]");
    }
    puts_("]");
}
static void result_status(const char* id, const char* op, int32_t r) {
    result_begin(id, op); printf("\"status\":\"error\",\"detail\":\"returned %d\"}\n", (int)r);
}
'''


def view_dump_functions(fp, mini, target, needed):
    """Dump functions for view structs, printing the same JSON as the struct dumps."""
    protos, bodies = [], []
    for (name, pname) in sorted(fp.view_usage):
        t = fp.plan.ns.types[name]
        if (name, pname) not in needed or fp.view_type(t, pname) == 'struct ' + prefix(t, pname):
            continue
        reps = fp._decide((name, pname))
        tm = mini.get(name)
        part = tm.response if pname == 'response' else tm.request
        fn = 'dumpv_' + prefix(t, pname)
        sig = 'static void %s(const struct %s_view* x)' % (fn, prefix(t, pname))
        protos.append(sig + ';')
        lines = [sig + ' {', '    puts_("{");']

        def emit_field(i, f, ind, sep):
            pad = '    ' * ind
            rep = reps.get(i, 'plain')
            ft = f.type
            lines.append('%sputs_("%s\\"%s\\":");' % (pad, sep, f.name))
            if rep == 'ptr':
                n = str(ft.max_size) if ft.mode == 'static' else 'x->%s.len' % f.name
                data = 'x->%s' % f.name if ft.mode == 'static' else 'x->%s.data' % f.name
                fmt = 'pi((long long)' if ft.element.kind == 'int' else 'pu((unsigned long long)'
                lines.append('%sputs_("["); for (unsigned k = 0; k < (unsigned)(%s); k++) { if (k) puts_(","); %s%s[k]); } puts_("]");'
                             % (pad, n, fmt, data))
            elif rep == 'view' and ft.category == 'compound':
                lines.append('%sdumpv_%s(&x->%s);' % (pad, prefix(ft, 'message'), f.name))
            elif rep == 'view':
                n = str(ft.max_size) if ft.mode == 'static' else 'x->%s.len' % f.name
                data = 'x->%s' % f.name if ft.mode == 'static' else 'x->%s.data' % f.name
                lines.append('%sputs_("["); for (unsigned k = 0; k < (unsigned)(%s); k++) { if (k) puts_(","); dumpv_%s(&%s[k]); } puts_("]");'
                             % (pad, n, prefix(ft.element, 'message'), data))
            else:
                target.dump_value(lines, 'x->' + f.name, ft, ind)

        if part.union:
            lines.append('    switch ((int)x->union_tag) {')
            for i, f in enumerate(part.fields):
                lines.append('    case %d:' % i)
                emit_field(i, f, 2, '')
                lines.append('        break;')
            lines.append('    default: puts_("\\"?\\":null"); break;')
            lines.append('    }')
        else:
            first = True
            for i, f in enumerate(part.fields):
                if f.name is None:
                    continue
                emit_field(i, f, 1, '' if first else ',')
                first = False
        lines += ['    puts_("}");', '}']
        bodies += lines
    return protos, bodies


def main():
    vectors_path, out_path = sys.argv[1:3]
    ns = dsdl.load(sys.argv[3:])
    with open(vectors_path) as f:
        cases = json.load(f)['cases']
    target = gen_native.Target(cpp=False)
    mini = gen_native.dsdl_mini.Namespace(sys.argv[3:])
    needed = {}
    for c in cases:
        gen_native.collect(mini.get(c['type']), c['part'], needed)
    out = [PRELUDE]
    for (_n, _p), (t, p) in needed.items():
        out.append('static void %s(const %s* x);' % (target.dump_fn(t, p), target.type_name(t, p)))
    for (_n, _p), (t, p) in needed.items():
        out += target.dump_function(t, p)
    fp = fastpath.FastPath(config.Plan(ns, config.Config('full', 'both', True, None)))
    vprotos, vbodies = view_dump_functions(fp, mini, target, needed)
    out += vprotos + vbodies
    out.append('int main(void) {')
    out.append('    static uint8_t b[16384];')
    out.append('    static dc_value_t vals[8192];')
    for c in cases:
        tm = mini.get(c['type'])
        t = ns.types[c['type']]
        tao = 'true' if c['mode'] == 'classic' else 'false'
        tn = target.type_name(tm, c['part'])
        tidx = 'DC_TYPE_' + c['type'].replace('.', '_').upper()
        part = PART[c['part']]
        cid = c['id']
        out.append('    /* %s */' % cid)
        if c['kind'] == 'codec':
            lines = []
            try:
                target.assign_part(lines, 'msg', tm, c['part'], c['value'])
            except gen_native.NotRepresentable as ex:
                out.append('    result_na("%s", "encode", "%s");' % (cid, str(ex)))
            else:
                out.append('    {')
                out.append('        %s msg; memset(&msg, 0, sizeof msg);' % tn)
                out += ['        ' + l for l in lines]
                out.append('        const int32_t n = dc_encode(&dronecan_schema, %s, %s, &msg, b, sizeof b, %s);' % (tidx, part, tao))
                out.append('        if (n < 0) result_status("%s", "encode", n);' % cid)
                out.append('        else { result_begin("%s", "encode"); puts_("\\"status\\":\\"ok\\",\\"bytes\\":\\""); phex(b, (unsigned)n); puts_("\\"}\\n"); }' % cid)
                out.append('        const int32_t nf = dc_encode_%s(&msg, b, %s);' % (prefix(t, c['part']), tao))
                out.append('        if (nf < 0) result_status("%s", "encode_fast", nf);' % cid)
                out.append('        else { result_begin("%s", "encode_fast"); puts_("\\"status\\":\\"ok\\",\\"bytes\\":\\""); phex(b, (unsigned)nf); puts_("\\"}\\n"); }' % cid)
                out.append('    }')
            vl = V.to_values(t, c['part'], c['value'])
            out.append('    {')
            if vl:
                out.append('        static const dc_value_t in[] = {%s};' % ', '.join(value_literal(k, v) for k, v in vl))
                out.append('        const int32_t n = dc_encode_values(&dronecan_schema, %s, %s, in, %d, b, sizeof b, %s);' % (tidx, part, len(vl), tao))
            else:
                out.append('        const int32_t n = dc_encode_values(&dronecan_schema, %s, %s, NULL, 0, b, sizeof b, %s);' % (tidx, part, tao))
            out.append('        if (n < 0) result_status("%s", "encode_values", n);' % cid)
            out.append('        else { result_begin("%s", "encode_values"); puts_("\\"status\\":\\"ok\\",\\"bytes\\":\\""); phex(b, (unsigned)n); puts_("\\"}\\n"); }' % cid)
            out.append('    }')
        payload = c.get('bytes')
        if payload is not None:
            arr, n = gen_native.hexbytes(payload)
            out.append('    {')
            out.append('        static const uint8_t in[] = {%s};' % arr)
            out.append('        %s msg; memset(&msg, 0, sizeof msg);' % tn)
            out.append('        int32_t r = dc_decode(&dronecan_schema, %s, %s, in, %d, &msg, %s);' % (tidx, part, n, tao))
            out.append('        if (r < 0) result_status("%s", "decode", r);' % cid)
            out.append('        else { result_begin("%s", "decode"); puts_("\\"status\\":\\"ok\\",\\"value\\":"); %s(&msg); puts_("}\\n"); }' % (cid, target.dump_fn(tm, c['part'])))
            out.append('        size_t nv = 0;')
            out.append('        r = dc_decode_values(&dronecan_schema, %s, %s, in, %d, vals, 8192, &nv, %s);' % (tidx, part, n, tao))
            out.append('        if (r < 0) result_status("%s", "decode_values", r);' % cid)
            out.append('        else { result_begin("%s", "decode_values"); puts_("\\"status\\":\\"ok\\",\\"values\\":"); dump_values(vals, nv); puts_("}\\n"); }' % cid)
            p = prefix(t, c['part'])
            out.append('        memset(&msg, 0, sizeof msg);')
            out.append('        r = dc_decode_%s(in, %d, &msg, %s);' % (p, n, tao))
            out.append('        if (r < 0) result_status("%s", "decode_fast", r);' % cid)
            out.append('        else { result_begin("%s", "decode_fast"); puts_("\\"status\\":\\"ok\\",\\"value\\":"); %s(&msg); puts_("}\\n"); }' % (cid, target.dump_fn(tm, c['part'])))
            vt = fp.view_type(t, c['part'])
            dump = ('dumpv_' + p) if vt != 'struct ' + p else target.dump_fn(tm, c['part'])
            out.append('        { %s v; memset(&v, 0, sizeof v); r = dc_view_%s(in, %d, &v, %s);' % (vt, p, n, tao))
            out.append('          if (r < 0) result_status("%s", "decode_view", r);' % cid)
            out.append('          else { result_begin("%s", "decode_view"); puts_("\\"status\\":\\"ok\\",\\"value\\":"); %s(&v); puts_("}\\n"); } }' % (cid, dump))
            out.append('    }')
    out.append('    for (uint16_t i = 0; i < dc_type_count(&dronecan_schema); i++) {')
    out.append('        printf("{\\"sig\\":\\"%s\\",\\"value\\":\\"%016llX\\"}\\n", dc_type_name(&dronecan_schema, i),'
               ' (unsigned long long)dc_type_signature(&dronecan_schema, i));')
    out.append('    }')
    out.append('    return 0;')
    out.append('}')
    with open(out_path, 'w') as f:
        f.write('\n'.join(out) + '\n')


if __name__ == '__main__':
    main()
