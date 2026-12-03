#!/usr/bin/env python3
"""Generate the native serialization harnesses from the vectors.

Usage: gen_native.py <vectors.json> <out dir> <dsdl dir>...

Writes:
  <out>/canard_harness.c    libcanard + dronecan_dsdlc output (C)
  <out>/uavcan_harness.cpp  libuavcan with its own generated headers (C++)

Each program prints one JSON object per line: encode and decode results per case,
then the data type signature each library compiled in for every type.  Type
structure comes from lib/dsdl_mini.py, not from any implementation under test.
"""

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'lib'))

import dsdl_mini  # noqa: E402

FLT_MAX = 3.4028234663852886e38


class NotRepresentable(Exception):
    pass


def storage_bits(bitlen):
    for b in (8, 16, 32, 64):
        if bitlen <= b:
            return b
    raise ValueError(bitlen)


def c_type(prim):
    if prim.kind == 'bool':
        return 'bool'
    if prim.kind == 'float':
        return 'double' if prim.bitlen == 64 else 'float'
    return '%s%d_t' % ('uint' if prim.kind == 'uint' else 'int', storage_bits(prim.bitlen))


def literal(prim, v):
    """C/C++ literal for v in the field's native storage, or NotRepresentable."""
    if prim.kind == 'bool':
        if v in (0, 1, True, False):
            return 'true' if v else 'false'
        raise NotRepresentable('C bool cannot hold %r' % (v,))
    if prim.kind == 'float':
        if isinstance(v, str):
            return {'inf': 'INFINITY', '-inf': '(-INFINITY)', 'nan': 'NAN'}[v]
        v = float(v)
        if prim.bitlen != 64 and abs(v) > FLT_MAX:
            raise NotRepresentable('%r does not fit a C float' % v)
        if v == 0 and math.copysign(1, v) < 0:
            return '(-0.0)'
        return repr(v)
    sb = storage_bits(prim.bitlen)
    v = int(v)
    if prim.kind == 'uint':
        if not 0 <= v < (1 << sb):
            raise NotRepresentable('%d does not fit uint%d_t' % (v, sb))
        return '%dULL' % v
    lo, hi = -(1 << (sb - 1)), (1 << (sb - 1)) - 1
    if not lo <= v <= hi:
        raise NotRepresentable('%d does not fit int%d_t' % (v, sb))
    if v == -(1 << 63):
        return '(-9223372036854775807LL - 1)'
    return '%dLL' % v


def underscored(name):
    return name.replace('.', '_')


class Target:
    """Naming conventions of one generated-code flavour."""

    def __init__(self, cpp):
        self.cpp = cpp

    # type names -------------------------------------------------------------
    def type_name(self, t, part):
        if self.cpp:
            n = '::' + '::'.join(t.full_name.split('.'))
            return n + {'message': '', 'request': '::Request', 'response': '::Response'}[part]
        return 'struct ' + self.prefix(t, part)

    def prefix(self, t, part):
        return underscored(t.full_name) + {'message': '', 'request': 'Request', 'response': 'Response'}[part]

    def dump_fn(self, t, part):
        return 'dump_' + self.prefix(t, part)

    # statements ---------------------------------------------------------------
    def assign(self, lines, lv, ftype, v, owner, part):
        if ftype.category == 'primitive':
            lines.append('%s = %s;' % (lv, literal(ftype, v)))
        elif ftype.category == 'compound':
            self.assign_part(lines, lv, ftype, 'message', v)
        elif ftype.category == 'array':
            if ftype.mode == 'dynamic':
                if len(v) > ftype.max_size:
                    raise NotRepresentable('array longer than its maximum')
                if self.cpp:
                    for i, item in enumerate(v):
                        if ftype.element.category == 'compound':
                            lines.append('%s.push_back(%s());' % (lv, self.type_name(ftype.element, 'message')))
                            self.assign(lines, '%s[%d]' % (lv, i), ftype.element, item, owner, part)
                        else:
                            lines.append('%s.push_back(%s);' % (lv, literal(ftype.element, item)))
                    return
                lines.append('%s.len = %d;' % (lv, len(v)))
                for i, item in enumerate(v):
                    self.assign(lines, '%s.data[%d]' % (lv, i), ftype.element, item, owner, part)
            else:
                for i, item in enumerate(v):
                    self.assign(lines, '%s[%d]' % (lv, i), ftype.element, item, owner, part)

    def assign_part(self, lines, lv, t, part, value):
        body = t.response if part == 'response' else t.request
        if body.union:
            (name, v), = value.items()
            if self.cpp:
                lines.append('%s.setTag(%s::Tag::%s);' % (lv, self.type_name(t, part), name))
            else:
                lines.append('%s.union_tag = %s_%s;' % (lv, self.prefix(t, part).upper(), name.upper()))
            f = [f for f in body.fields if f.name == name][0]
            self.assign(lines, '%s.%s' % (lv, name), f.type, v, t, part)
            return
        for f in body.fields:
            if f.name is None or f.name not in value:
                continue
            self.assign(lines, '%s.%s' % (lv, f.name), f.type, value[f.name], t, part)

    # dump functions -------------------------------------------------------------
    def dump_value(self, lines, expr, ftype, ind):
        pad = '    ' * ind
        if ftype.category == 'primitive':
            fn = {'bool': 'pb', 'uint': 'pu', 'int': 'pi', 'float': 'pf'}[ftype.kind]
            cast = {'bool': '(int)', 'uint': '(unsigned long long)', 'int': '(long long)', 'float': '(double)'}[ftype.kind]
            lines.append('%s%s(%s(%s));' % (pad, fn, cast, expr))
        elif ftype.category == 'compound':
            lines.append('%s%s(%s%s);' % (pad, self.dump_fn(ftype, 'message'), '' if self.cpp else '&', expr))
        else:
            if ftype.mode == 'dynamic':
                count = '%s.size()' % expr if self.cpp else '%s.len' % expr
                item = '%s[i%d]' % (expr, ind) if self.cpp else '%s.data[i%d]' % (expr, ind)
            else:
                count = str(ftype.max_size)
                item = '%s[i%d]' % (expr, ind)
            lines.append('%sputs_("[");' % pad)
            lines.append('%sfor (unsigned i%d = 0; i%d < (unsigned)(%s); i%d++) {' % (pad, ind, ind, count, ind))
            lines.append('%s    if (i%d) puts_(",");' % (pad, ind))
            self.dump_value(lines, item, ftype.element, ind + 1)
            lines.append('%s}' % pad)
            lines.append('%sputs_("]");' % pad)

    def dump_function(self, t, part):
        body = t.response if part == 'response' else t.request
        tn = self.type_name(t, part)
        x = 'x.' if self.cpp else 'x->'
        sig = 'const %s& x' % tn if self.cpp else 'const %s* x' % tn
        lines = ['static void %s(%s) {' % (self.dump_fn(t, part), sig)]
        fields = [f for f in body.fields if f.name is not None]
        if body.union:
            tag = 'x.getTag()' if self.cpp else 'x->union_tag'
            lines.append('    puts_("{");')
            lines.append('    switch ((int)%s) {' % tag)
            for idx, f in enumerate(body.fields):
                lines.append('    case %d:' % idx)
                lines.append('        puts_("\\"%s\\":");' % f.name)
                self.dump_value(lines, x + f.name, f.type, 2)
                lines.append('        break;')
            lines.append('    default: puts_("\\"?\\":null"); break;')
            lines.append('    }')
            lines.append('    puts_("}");')
        else:
            lines.append('    puts_("{");')
            for i, f in enumerate(fields):
                lines.append('    puts_("%s\\"%s\\":");' % (',' if i else '', f.name))
                self.dump_value(lines, x + f.name, f.type, 1)
            lines.append('    puts_("}");')
        lines.append('}')
        return lines


def collect(t, part, acc):
    key = (t.full_name, part)
    if key in acc:
        return
    body = t.response if part == 'response' else t.request
    for f in body.fields:
        ft = f.type.element if f.type.category == 'array' else f.type
        if ft.category == 'compound':
            collect(ft, 'message', acc)
    acc[key] = (t, part)


def hexbytes(h):
    """C initialiser and length; an empty payload still needs one element to be valid C."""
    b = bytes.fromhex(h)
    return ', '.join('0x%02X' % x for x in b) or '0', len(b)


COMMON = r'''
static void puts_(const char* s) { fputs(s, stdout); }
static void pu(unsigned long long v) { printf("%llu", v); }
static void pi(long long v) { printf("%lld", v); }
static void pb(int v) { printf("%s", v ? "true" : "false"); }
static void pf(double v) {
    if (isnan(v)) { puts_("\"nan\""); }
    else if (isinf(v)) { puts_(v > 0 ? "\"inf\"" : "\"-inf\""); }
    else if (v == 0 && signbit(v)) { puts_("-0.0"); }
    else { printf("%.17g", v); }
}
static void phex(const uint8_t* b, unsigned n) { for (unsigned i = 0; i < n; i++) printf("%02X", b[i]); }
static void result_begin(const char* id, const char* op) { printf("{\"id\":\"%s\",\"op\":\"%s\",", id, op); }
static void result_na(const char* id, const char* op, const char* why) {
    result_begin(id, op); printf("\"status\":\"n/a\",\"detail\":\"%s\"}\n", why);
}
'''


def generate(vectors, ns, target, header_for, all_types):
    cases = vectors['cases']
    needed = {}
    for c in cases:
        collect(ns.get(c['type']), c['part'], needed)
    out = []
    if target.cpp:
        out += ['#include <cstdio>', '#include <cstdint>', '#include <cstring>', '#include <cmath>',
                '#include <uavcan/marshal/types.hpp>', '#include <uavcan/transport/transfer_buffer.hpp>',
                'using std::isnan; using std::isinf; using std::signbit;']
    else:
        out += ['#include <stdio.h>', '#include <stdint.h>', '#include <stdbool.h>', '#include <string.h>',
                '#include <math.h>', '#include <canard.h>']
    headers = sorted(set(header_for(t, p) for t in all_types for p in parts_of(t)))
    out += ['#include <%s>' % h for h in headers]
    out.append(COMMON)
    for (_name, part), (t, p) in needed.items():
        out.append('static void %s(%s);' % (target.dump_fn(t, p),
                   ('const %s& x' if target.cpp else 'const %s* x') % target.type_name(t, p)))
    for (_name, part), (t, p) in needed.items():
        out += target.dump_function(t, p)
    out.append('int main(void) {')
    for c in cases:
        t = ns.get(c['type'])
        tao = 'true' if c['mode'] == 'classic' else 'false'
        tn = target.type_name(t, c['part'])
        fn = target.prefix(t, c['part'])
        cid = c['id']
        out.append('    /* %s */' % cid)
        if c['kind'] == 'codec':
            lines = []
            try:
                target.assign_part(lines, 'msg', t, c['part'], c['value'])
            except NotRepresentable as ex:
                out.append('    result_na("%s", "encode", "%s");' % (cid, str(ex)))
            else:
                out.append('    {')
                if target.cpp:
                    out.append('        %s msg;' % tn)
                else:
                    out.append('        %s msg; memset(&msg, 0, sizeof msg);' % tn)
                out += ['        ' + l for l in lines]
                if target.cpp:
                    out.append('        uavcan::StaticTransferBuffer<16384> tb; uavcan::BitStream bs(tb); uavcan::ScalarCodec codec(bs);')
                    out.append('        const int r = %s::encode(msg, codec, %s ? uavcan::TailArrayOptEnabled : uavcan::TailArrayOptDisabled);' % (tn, tao))
                    out.append('        result_begin("%s", "encode");' % cid)
                    out.append('        if (r <= 0) { printf("\\"status\\":\\"error\\",\\"detail\\":\\"encode returned %d\\"}\\n", r); }')
                    out.append('        else { static uint8_t b[16384]; const int n = tb.read(0, b, tb.getMaxWritePos());')
                    out.append('               puts_("\\"status\\":\\"ok\\",\\"bytes\\":\\""); phex(b, (unsigned)n); puts_("\\"}\\n"); }')
                else:
                    out.append('        static uint8_t b[16384]; memset(b, 0, sizeof b);')
                    out.append('        const uint32_t n = %s_encode(&msg, b, %s);' % (fn, tao))
                    out.append('        result_begin("%s", "encode");' % cid)
                    out.append('        puts_("\\"status\\":\\"ok\\",\\"bytes\\":\\""); phex(b, n); puts_("\\"}\\n");')
                out.append('    }')
        payload = c.get('bytes')
        if payload is not None:
            arr, n = hexbytes(payload)
            out.append('    {')
            out.append('        static const uint8_t in[] = {%s};' % arr)
            if target.cpp:
                out.append('        uavcan::StaticTransferBuffer<16384> tb; tb.write(0, in, %d);' % n)
                out.append('        uavcan::BitStream bs(tb); uavcan::ScalarCodec codec(bs);')
                out.append('        %s msg;' % tn)
                out.append('        const int r = %s::decode(msg, codec, %s ? uavcan::TailArrayOptEnabled : uavcan::TailArrayOptDisabled);' % (tn, tao))
                out.append('        result_begin("%s", "decode");' % cid)
                out.append('        if (r <= 0) { printf("\\"status\\":\\"error\\",\\"detail\\":\\"decode returned %d\\"}\\n", r); }')
                out.append('        else { puts_("\\"status\\":\\"ok\\",\\"value\\":"); %s(msg); puts_("}\\n"); }' % target.dump_fn(t, c['part']))
            else:
                out.append('        CanardRxTransfer t; memset(&t, 0, sizeof t);')
                out.append('        t.payload_head = in; t.payload_len = %d; t.tao = %s; t.canfd = !%s;' % (n, tao, tao))
                out.append('        %s msg; memset(&msg, 0, sizeof msg);' % tn)
                out.append('        const bool err = %s_decode(&t, &msg);' % fn)
                out.append('        result_begin("%s", "decode");' % cid)
                out.append('        if (err) { puts_("\\"status\\":\\"error\\",\\"detail\\":\\"decode returned true\\"}\\n"); }')
                out.append('        else { puts_("\\"status\\":\\"ok\\",\\"value\\":"); %s(&msg); puts_("}\\n"); }' % target.dump_fn(t, c['part']))
            out.append('    }')
    for t in all_types:
        if target.cpp:
            expr = '%s::getDataTypeSignature().get()' % target.type_name(t, 'message')
        else:
            define = underscored(t.full_name).upper() + ('_REQUEST' if t.kind == 'service' else '')
            expr = '%s_SIGNATURE' % define
        out.append('    printf("{\\"sig\\":\\"%s\\",\\"value\\":\\"%%016llX\\"}\\n", (unsigned long long)(%s));' % (t.full_name, expr))
    out.append('    return 0;')
    out.append('}')
    return '\n'.join(out) + '\n'


def parts_of(t):
    return ['request', 'response'] if t.kind == 'service' else ['message']


def main():
    vectors_path, out_dir = sys.argv[1:3]
    dsdl_dirs = sys.argv[3:]
    with open(vectors_path) as f:
        vectors = json.load(f)
    ns = dsdl_mini.Namespace(dsdl_dirs)
    all_types = ns.all_types()
    os.makedirs(out_dir, exist_ok=True)

    def dsdlc_header(t, part):
        suffix = {'message': '.h', 'request': '_req.h', 'response': '_res.h'}[part]
        return t.full_name + suffix

    def uavcan_header(t, part):
        return t.full_name.replace('.', '/') + '.hpp'

    with open(os.path.join(out_dir, 'canard_harness.c'), 'w') as f:
        f.write(generate(vectors, ns, Target(cpp=False), dsdlc_header, all_types))
    with open(os.path.join(out_dir, 'uavcan_harness.cpp'), 'w') as f:
        f.write(generate(vectors, ns, Target(cpp=True), uavcan_header, all_types))


if __name__ == '__main__':
    main()
