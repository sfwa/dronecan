#!/usr/bin/env python3
"""Author the serialization vectors in vectors/serialization.json.

Every expected payload below is spelled out field by field with BitWriter,
following the rules in the design doc's "Wire semantics and spec issues"
section.  Nothing here calls an implementation under test.

Case kinds:
  codec   encode(value) must give `bytes`; decode(bytes) must give `decoded`
          (which defaults to value).
  decode  decode(bytes) must give `decoded`, or fail when expect == "error".
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'lib'))

from bits import BitWriter as W  # noqa: E402

CASES = []


def codec(cid, type_, value, writer, rule, mode='classic', part='message', decoded=None,
          note=None, nan_width=None):
    c = {'id': cid, 'kind': 'codec', 'type': type_, 'part': part, 'mode': mode,
         'value': value, 'bytes': writer.hex() if writer is not None else None, 'rule': rule}
    if decoded is not None:
        c['decoded'] = decoded
    if note:
        c['note'] = note
    if nan_width:
        c['nan_width'] = nan_width
    CASES.append(c)


def decode(cid, type_, hexbytes, rule, expect='ok', decoded=None, mode='classic', part='message', note=None):
    c = {'id': cid, 'kind': 'decode', 'type': type_, 'part': part, 'mode': mode,
         'bytes': hexbytes, 'expect': expect, 'rule': rule}
    if decoded is not None:
        c['decoded'] = decoded
    if note:
        c['note'] = note
    CASES.append(c)


def both(cid, type_, value, classic, fd, rule, **kw):
    codec(cid + '.classic', type_, value, classic, rule, mode='classic', **kw)
    codec(cid + '.fd', type_, value, fd, rule, mode='fd', **kw)


F16_ONE, F16_M2 = 0x3C00, 0xC000

# ---------------------------------------------------------------------------
# Spec chapter 3 examples

codec('spec.bit_order', 'root.BitOrder',
      {'a': 0xBEDA, 'b': -1, 'c': -5, 'd': -1, 'e': 0x88},
      W().u(12, 0xBEDA).s(3, -1).s(4, -5).s(2, -1).u(4, 0x88),
      'Scalar bit layout (chapter 3 figure)',
      decoded={'a': 0xEDA, 'b': -1, 'c': -5, 'd': -1, 'e': 0x8})

codec('spec.union', 'root.U', {'b': 7}, W().u(2, 1).u(8, 7),
      'Union encoding (chapter 3 example: 01000001 11000000)')
codec('spec.union.a', 'root.U', {'a': 0x1234}, W().u(2, 0).u(16, 0x1234), 'Union encoding')
codec('spec.union.c', 'root.U', {'c': 1.5}, W().u(2, 2).f64(1.5), 'Union encoding')

both('spec.A', 'root.A', {'foo': 1, 'array': [2, 3, 4]},
     W().u(8, 1).u(8, 2).u(8, 3).u(8, 4),
     W().u(8, 1).u(4, 3).u(8, 2).u(8, 3).u(8, 4),
     'TAO rule 3 (example A); CAN FD disables TAO')
both('spec.A.empty', 'root.A', {'foo': 1, 'array': []},
     W().u(8, 1), W().u(8, 1).u(4, 0), 'TAO rule 3 with zero items')
both('spec.B', 'root.B', {'foo': 1.0, 'array': [1, 2]},
     W().f16(F16_ONE).u(4, 2).u(7, 1).u(7, 2),
     W().f16(F16_ONE).u(4, 2).u(7, 1).u(7, 2),
     'Example B: items under 8 bits keep the length field')
both('spec.C', 'root.C', {'array': [5, 6], 'bar': -2.0},
     W().u(4, 2).u(8, 5).u(8, 6).f16(F16_M2),
     W().u(4, 2).u(8, 5).u(8, 6).f16(F16_M2),
     'Example C: array not last keeps the length field')
both('spec.D', 'root.D', {'array': [True, False, True]},
     W().u(6, 3).u(1, 1).u(1, 0).u(1, 1),
     W().u(6, 3).u(1, 1).u(1, 0).u(1, 1),
     'Example D: bool items keep the length field')
both('spec.E', 'root.E', {'array': [{'array': [True]}, {'array': []}]},
     W().u(6, 2).u(6, 1).u(1, 1).u(6, 0),
     W().u(6, 2).u(6, 1).u(1, 1).u(6, 0),
     'Example E: root.D counts as zero bits, so no TAO')
both('spec.Z', 'root.Z', {'array': [{'foo': 1, 'array': [2]}, {'foo': 3, 'array': [4, 5]}]},
     W().u(8, 1).u(4, 1).u(8, 2).u(8, 3).u(4, 2).u(8, 4).u(8, 5),
     W().u(2, 2).u(8, 1).u(4, 1).u(8, 2).u(8, 3).u(4, 2).u(8, 4).u(8, 5),
     'Example Z: outer array TAO, inner arrays keep length fields')
both('spec.Z.empty', 'root.Z', {'array': []}, W(), W().u(2, 0),
     'Example Z with zero items (empty payload under TAO)')
both('spec.Y', 'root.Y', {'array': [{'foo': 1, 'array': [2]}], 'baz': 1.0},
     W().u(2, 1).u(8, 1).u(4, 1).u(8, 2).f16(F16_ONE),
     W().u(2, 1).u(8, 1).u(4, 1).u(8, 2).f16(F16_ONE),
     'Example Y: no TAO anywhere')
both('spec.Q', 'root.Q', {'fooz': -3, 'array': [1.5]},
     W().s(4, -3).f64(1.5),
     W().s(4, -3).u(7, 1).f64(1.5),
     'Example Q: float64 tail array')
both('spec.X', 'root.X',
     {'array': [{'fooz': 1, 'array': [0.5]}, {'fooz': -1, 'array': [2.0, 3.0]}]},
     W().u(4, 2).s(4, 1).u(7, 1).f64(0.5).s(4, -1).f64(2.0).f64(3.0),
     W().u(4, 2).s(4, 1).u(7, 1).f64(0.5).s(4, -1).u(7, 2).f64(2.0).f64(3.0),
     'Example X / TAO rule 4: last item of a length-prefixed array gets TAO')

# ---------------------------------------------------------------------------
# TAO rules beyond the spec examples

both('tao.static_tail', 'conformance.StaticTail',
     {'items': [{'foo': 1, 'array': [2]}, {'foo': 3, 'array': [4, 5]}]},
     W().u(8, 1).u(4, 1).u(8, 2).u(8, 3).u(8, 4).u(8, 5),
     W().u(8, 1).u(4, 1).u(8, 2).u(8, 3).u(4, 2).u(8, 4).u(8, 5),
     'TAO rule 2: last element of a static array gets TAO')
both('tao.nested_tail', 'conformance.NestedTail', {'head': 9, 'inner': {'foo': 1, 'array': [2, 3]}},
     W().u(8, 9).u(8, 1).u(8, 2).u(8, 3),
     W().u(8, 9).u(8, 1).u(4, 2).u(8, 2).u(8, 3),
     'TAO rule 1: last field that is a structure passes TAO in')
both('tao.union_tail', 'conformance.UnionTail', {'bytes': [0xAA, 0xBB, 0xCC]},
     W().u(1, 1).u(8, 0xAA).u(8, 0xBB).u(8, 0xCC),
     W().u(1, 1).u(3, 3).u(8, 0xAA).u(8, 0xBB).u(8, 0xCC),
     'TAO rule 1: union passes TAO to its selected field (spec issue 4)')
both('tao.union_scalar', 'conformance.UnionTail', {'x': 7},
     W().u(1, 0).u(8, 7), W().u(1, 0).u(8, 7), 'Union scalar member')
both('tao.u16', 'conformance.TaoU16', {'items': [0x1234, 0xABCD]},
     W().u(16, 0x1234).u(16, 0xABCD),
     W().u(3, 2).u(16, 0x1234).u(16, 0xABCD),
     'TAO rule 3 with 16-bit items')
both('tao.u16.empty', 'conformance.TaoU16', {'items': []},
     W(), W().u(3, 0),
     'TAO rule 3 with zero items and nothing before the array: an empty payload')
both('tao.service_request', 'conformance.Echo', {'a': 1, 'req': [2, 3]},
     W().u(8, 1).u(8, 2).u(8, 3), W().u(8, 1).u(4, 2).u(8, 2).u(8, 3),
     'TAO in a service request', part='request')
both('tao.service_response', 'conformance.Echo', {'resp': [4, 5]},
     W().u(1, 1).u(8, 4).u(8, 5), W().u(1, 1).u(4, 2).u(8, 4).u(8, 5),
     'TAO in a union service response', part='response')

# ---------------------------------------------------------------------------
# Cast modes (spec chapter 3 "Cast mode"; design doc issue 5)

def scalar_cases(prefix, type_, nbits, signed, rows):
    for label, value, encoded, decoded in rows:
        w = W().s(nbits, encoded) if signed else W().u(nbits, encoded)
        codec('%s.%s' % (prefix, label), type_, {'v': value}, w,
              'Cast mode', decoded={'v': decoded})


scalar_cases('cast.sat_u7', 'conformance.SatU7', 7, False, [
    ('max', 127, 127, 127), ('max_plus_1', 128, 127, 127), ('200', 200, 127, 127),
    ('255', 255, 127, 127), ('neg', -1, 0, 0), ('zero', 0, 0, 0)])
scalar_cases('cast.trunc_u7', 'conformance.TruncU7', 7, False, [
    ('max', 127, 127, 127), ('max_plus_1', 128, 0, 0), ('200', 200, 72, 72), ('255', 255, 127, 127)])
scalar_cases('cast.sat_i5', 'conformance.SatI5', 5, True, [
    ('max', 15, 15, 15), ('max_plus_1', 16, 15, 15), ('100', 100, 15, 15),
    ('min', -16, -16, -16), ('min_minus_1', -17, -16, -16), ('-128', -128, -16, -16)])
scalar_cases('cast.trunc_i5', 'conformance.TruncI5', 5, True, [
    ('max_plus_1', 16, -16, -16), ('100', 100, 4, 4), ('min_minus_1', -17, 15, 15)])
scalar_cases('cast.sat_u12', 'conformance.SatU12', 12, False, [
    ('max', 4095, 4095, 4095), ('max_plus_1', 4096, 4095, 4095), ('65535', 65535, 4095, 4095)])
scalar_cases('cast.sat_i13', 'conformance.SatI13', 13, True, [
    ('max', 4095, 4095, 4095), ('max_plus_1', 4096, 4095, 4095), ('32767', 32767, 4095, 4095),
    ('min', -4096, -4096, -4096), ('min_minus_1', -4097, -4096, -4096), ('-32768', -32768, -4096, -4096)])
scalar_cases('cast.sat_u32', 'conformance.SatU32', 32, False, [
    ('max', 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF), ('max_plus_1', 1 << 32, 0xFFFFFFFF, 0xFFFFFFFF)])
codec('cast.bool.true', 'conformance.SatBool', {'v': True}, W().u(1, 1), 'Cast mode')
codec('cast.bool.two', 'conformance.SatBool', {'v': 2}, W().u(1, 1), 'Cast mode: bool (issue 5)',
      decoded={'v': True})
codec('cast.u64_i64', 'conformance.U64', {'u': (1 << 64) - 1, 'i': -(1 << 63)},
      W().u(64, (1 << 64) - 1).s(64, -(1 << 63)), 'Full-width 64-bit scalars')
codec('cast.f64', 'conformance.F64', {'v': 1.5}, W().f64(1.5), 'float64')

# float16: (label, value, saturated bits, truncated bits, decoded saturated, decoded truncated)
F16 = [
    ('one', 1.0, 0x3C00, 0x3C00, 1.0, 1.0),
    ('max', 65504.0, 0x7BFF, 0x7BFF, 65504.0, 65504.0),
    ('65519', 65519.0, 0x7BFF, 0x7BFF, 65504.0, 65504.0),
    ('65520', 65520.0, 0x7BFF, 0x7C00, 65504.0, 'inf'),
    ('70000', 70000.0, 0x7BFF, 0x7C00, 65504.0, 'inf'),
    ('neg70000', -70000.0, 0xFBFF, 0xFC00, -65504.0, '-inf'),
    ('inf', 'inf', 0x7C00, 0x7C00, 'inf', 'inf'),
    ('neg_inf', '-inf', 0xFC00, 0xFC00, '-inf', '-inf'),
    ('neg_zero', -0.0, 0x8000, 0x8000, -0.0, -0.0),
    ('tenth', 0.1, 0x2E66, 0x2E66, 0.0999755859375, 0.0999755859375),
    ('tie_1', 1.00048828125, 0x3C01, 0x3C01, 1.0009765625, 1.0009765625),
    ('tie_2', 1.00146484375, 0x3C02, 0x3C02, 1.001953125, 1.001953125),
    ('subnormal_min', 5.960464477539063e-08, 0x0001, 0x0001, 5.960464477539063e-08, 5.960464477539063e-08),
    ('subnormal_tie_1', 2.9802322387695312e-08, 0x0001, 0x0001, 5.960464477539063e-08, 5.960464477539063e-08),
    ('subnormal_tie_2', 8.940696716308594e-08, 0x0002, 0x0002, 1.1920928955078125e-07, 1.1920928955078125e-07),
]
for label, value, sat, trunc, dsat, dtrunc in F16:
    codec('cast.sat_f16.' + label, 'conformance.SatF16', {'v': value}, W().f16(sat),
          'Cast mode / float16 rounding: ties away from zero (settled)', decoded={'v': dsat})
    codec('cast.trunc_f16.' + label, 'conformance.TruncF16', {'v': value}, W().f16(trunc),
          'Cast mode / float16 rounding: ties away from zero (settled)', decoded={'v': dtrunc})
codec('cast.sat_f16.nan', 'conformance.SatF16', {'v': 'nan'}, None, 'NaN passes through (issue 5)',
      decoded={'v': 'nan'}, nan_width=16)
codec('cast.trunc_f16.nan', 'conformance.TruncF16', {'v': 'nan'}, None, 'NaN passes through',
      decoded={'v': 'nan'}, nan_width=16)

F32_MAX = 0x7F7FFFFF
for label, value, sat, trunc, dsat, dtrunc in [
        ('one', 1.0, 0x3F800000, 0x3F800000, 1.0, 1.0),
        ('tenth', 0.1, 0x3DCCCCCD, 0x3DCCCCCD, 0.10000000149011612, 0.10000000149011612),
        ('1e39', 1e39, F32_MAX, 0x7F800000, 3.4028234663852886e38, 'inf'),
        ('neg1e39', -1e39, 0x80000000 | F32_MAX, 0xFF800000, -3.4028234663852886e38, '-inf'),
        ('inf', 'inf', 0x7F800000, 0x7F800000, 'inf', 'inf')]:
    codec('cast.sat_f32.' + label, 'conformance.SatF32', {'v': value}, W().f32_raw(sat),
          'Cast mode: float32 (issue 5)', decoded={'v': dsat})
    codec('cast.trunc_f32.' + label, 'conformance.TruncF32', {'v': value}, W().f32_raw(trunc),
          'Cast mode: float32', decoded={'v': dtrunc})

# ---------------------------------------------------------------------------
# Decoding rules (design doc issue 7, as settled: trailing bytes rejected on classic CAN)

decode('dec.short.bit_order', 'root.BitOrder', 'DAEF', 'Short payload is an error', expect='error')
decode('dec.short.f64', 'conformance.F64', '000000000000F8', 'Short payload is an error', expect='error')
decode('dec.union_tag', 'root.U', W().u(2, 3).u(16, 0).hex(), 'Union tag >= N is an error', expect='error')
decode('dec.array_len', 'root.B', W().f16(F16_ONE).u(4, 9).raw_bits('0' * 63).hex(),
       'Array length above maximum is an error', expect='error')
decode('dec.tao_over_max', 'root.A', W().u(8, 1).raw_bits('00000010' * 9).hex(),
       'TAO array with more items than its maximum is an error', expect='error')
decode('dec.tao_partial', 'conformance.TaoU16', '341256',
       'TAO array ending in a partial item: accepted, partial item dropped (receive policy)',
       decoded={'items': [0x1234]})
decode('dec.trailing.bit_order', 'root.BitOrder', 'DAEF7C0000',
       'Trailing bytes on classic CAN are accepted (receive policy)',
       decoded={'a': 0xEDA, 'b': -1, 'c': -5, 'd': -1, 'e': 0x8})
decode('dec.trailing.padded', 'conformance.Padded', 'A000',
       'Trailing bytes on classic CAN are accepted (receive policy)', decoded={'a': 10})
decode('dec.void_bits', 'conformance.Voids', W().u(8, 0x12).u(4, 0xF).u(4, 5).hex(),
       'Void bits are ignored on decode', decoded={'a': 0x12, 'b': 5})
decode('dec.pad_bits', 'conformance.Padded', 'AF', 'Final padding bits are ignored on decode',
       decoded={'a': 10})
decode('dec.fd_padding', 'root.BitOrder', 'DAEF7C00000000', 'CAN FD: trailing DLC padding is ignored',
       mode='fd', decoded={'a': 0xEDA, 'b': -1, 'c': -5, 'd': -1, 'e': 0x8})
decode('dec.fd_tail_array', 'root.A', W().u(8, 1).u(4, 2).u(8, 7).u(8, 8).hex() + '0000',
       'CAN FD: length field used, padding ignored', mode='fd', decoded={'foo': 1, 'array': [7, 8]})
decode('dec.tao_exact', 'root.A', '0102030405060708 09'.replace(' ', ''),
       'TAO array filled to its maximum', decoded={'foo': 1, 'array': [2, 3, 4, 5, 6, 7, 8, 9]})

# ---------------------------------------------------------------------------
# Transport vectors (spec chapters 4.1 and 4.4)

import frames as F  # noqa: E402

SIG = {
    'NodeStatus': 0x0F0868D0C1A7C6F1,
    'LogMessage': 0xD654A48E0C049D75,
    'GetNodeInfo': 0xEE468A8121C46A9E,
    'Allocation': 0x0B2A812620A11D40,
    'RestartNode': 0x569E05394A3017F0,
}
DTID = {'NodeStatus': 341, 'LogMessage': 16383, 'GetNodeInfo': 1, 'Allocation': 1, 'RestartNode': 5}
KIND = {'NodeStatus': 'message', 'LogMessage': 'message', 'Allocation': 'message',
        'GetNodeInfo': 'service', 'RestartNode': 'service'}
TCASES = []
LOCAL_NODE = 42

NODE_STATUS = bytes.fromhex('2A000000000000')              # uptime 42 s, healthy, operational


def log_classic(text):
    return bytes([0x00]) + text                           # level 0, empty source, TAO text


def log_fd(text):
    return W().u(3, 0).u(5, 0).u(7, len(text)).raw_bits(''.join('{:08b}'.format(b) for b in text)).bytes()


def frame_list(name, payload, tid, src, kind='message', dst=None, prio=16, fd=False, t0=0, dt=1000, discriminator=0):
    ident = F.can_id(kind, DTID[name], src, dst, prio, discriminator)
    return [{'id': '%08X' % ident, 'data': d.hex().upper(), 'fd': fd, 't_us': t0 + i * dt}
            for i, d in enumerate(F.frames(payload, SIG[name], tid, fd))]


def accept(*names, service_kinds=('request', 'response')):
    out = []
    for n in names:
        kinds = [KIND[n]] if KIND[n] == 'message' else list(service_kinds)
        for k in kinds:
            out.append({'type': n, 'kind': k, 'dtid': DTID[n], 'signature': '%016X' % SIG[n]})
    return out


def delivered(name, src, tid, payload, kind='message'):
    return {'type': name, 'kind': kind, 'dtid': DTID[name], 'src': src, 'tid': tid,
            'payload': payload.hex().upper()}


def rx(cid, rule, frames_, expect, accepts, note=None):
    c = {'id': cid, 'kind': 'rx', 'rule': rule, 'node_id': LOCAL_NODE, 'accept': accepts,
         'frames': frames_, 'expect': expect}
    if note:
        c['note'] = note
    TCASES.append(c)


def tx(cid, rule, name, payload, tid, src, kind='message', dst=None, prio=16, fd=False, id_mask='1FFFFFFF'):
    TCASES.append({'id': cid, 'kind': 'tx', 'rule': rule,
                   'transfer': {'type': name, 'kind': kind, 'dtid': DTID[name], 'src': src, 'dst': dst,
                                'prio': prio, 'tid': tid, 'payload': payload.hex().upper(),
                                'signature': '%016X' % SIG[name], 'fd': fd},
                   'frames': [{'id': f['id'], 'data': f['data'], 'fd': fd}
                              for f in frame_list(name, payload, tid, src, kind, dst, prio, fd)],
                   'id_mask': id_mask})


LOG15 = log_classic(b'Hello DroneCAN')            # 15 bytes: three classic frames
LOG12 = log_classic(b'Hello Drone')               # 12 bytes: two full classic frames
LOGFD12 = log_fd(b'Hello Drone')                  # 13 bytes: one FD frame with padding
LOGFD81 = log_fd(bytes(range(0x20, 0x70)))       # 81 bytes: two FD frames, last one padded
ALLOC = bytes.fromhex('01') + bytes.fromhex('A1A2A3A4A5A6')   # first stage, no preference

# Transmission
tx('tx.single', 'Single-frame message (4.1)', 'NodeStatus', NODE_STATUS, 5, LOCAL_NODE)
tx('tx.multi', 'Multi-frame message: CRC, toggle, tail bytes (4.1)', 'LogMessage', LOG15, 1, LOCAL_NODE)
tx('tx.multi_exact', 'Multi-frame message filling its last frame (4.1)', 'LogMessage', LOG12, 2, LOCAL_NODE)
tx('tx.request', 'Service request CAN ID (4.1)', 'GetNodeInfo', b'', 7, LOCAL_NODE, 'request', 10, 30)
tx('tx.response', 'Service response CAN ID (4.1)', 'RestartNode', bytes([0x80]), 9, LOCAL_NODE, 'response', 10, 30)
tx('tx.anonymous', 'Anonymous message: zero source, 2 DTID bits (4.1)', 'Allocation', ALLOC, 0, 0,
   id_mask='1F0003FF')
tx('tx.fd.small', 'CAN FD frame up to 8 bytes, no padding (4.4)', 'NodeStatus', NODE_STATUS, 3, LOCAL_NODE, fd=True)
tx('tx.fd.single', 'CAN FD single frame with DLC padding (4.4, issue 15)', 'LogMessage', LOGFD12, 4, LOCAL_NODE, fd=True)
tx('tx.fd.multi', 'CAN FD multi-frame, padding in CRC (4.4, issue 15)', 'LogMessage', LOGFD81, 6, LOCAL_NODE, fd=True)

# Reception
A_STATUS = accept('NodeStatus')
A_LOG = accept('LogMessage')
rx('rx.single', 'Single-frame message (4.1)', frame_list('NodeStatus', NODE_STATUS, 0, 10),
   [delivered('NodeStatus', 10, 0, NODE_STATUS)], A_STATUS)
multi = frame_list('LogMessage', LOG15, 1, 10)
rx('rx.multi', 'Multi-frame reassembly and CRC (4.1)', multi, [delivered('LogMessage', 10, 1, LOG15)], A_LOG)
bad_crc = [dict(f) for f in multi]
bad_crc[0]['data'] = '%02X' % (int(bad_crc[0]['data'][0:2], 16) ^ 0xFF) + bad_crc[0]['data'][2:]
rx('rx.bad_crc', 'Bad transfer CRC is dropped (4.1)', bad_crc, [], A_LOG)
bad_toggle = [dict(f) for f in multi]
tail = int(bad_toggle[1]['data'][-2:], 16) ^ 0x20
bad_toggle[1]['data'] = bad_toggle[1]['data'][:-2] + '%02X' % tail
rx('rx.bad_toggle', 'Wrong toggle bit drops the transfer (4.1)', bad_toggle, [], A_LOG)
rx('rx.missed_start', 'Transfer without its first frame is dropped (4.1)', multi[1:], [], A_LOG)
wrong_tid = [dict(f) for f in multi]
wrong_tid[1]['data'] = wrong_tid[1]['data'][:-2] + '%02X' % ((int(wrong_tid[1]['data'][-2:], 16) & 0xE0) | 2)
rx('rx.wrong_tid_mid', 'Frame with another transfer ID breaks the transfer (4.1)', wrong_tid, [], A_LOG)
dup = frame_list('NodeStatus', NODE_STATUS, 3, 10) + frame_list('NodeStatus', NODE_STATUS, 3, 10, t0=10000)
rx('rx.duplicate', 'Repeated transfer ID within 2 s is dropped (4.1)', dup,
   [delivered('NodeStatus', 10, 3, NODE_STATUS)], A_STATUS)
wrap = frame_list('NodeStatus', NODE_STATUS, 31, 10) + frame_list('NodeStatus', NODE_STATUS, 0, 10, t0=100000)
rx('rx.tid_wrap', 'Transfer ID wraps from 31 to 0 (4.1)', wrap,
   [delivered('NodeStatus', 10, 31, NODE_STATUS), delivered('NodeStatus', 10, 0, NODE_STATUS)], A_STATUS)
again = frame_list('NodeStatus', NODE_STATUS, 3, 10) + frame_list('NodeStatus', NODE_STATUS, 3, 10, t0=2500000)
rx('rx.tid_timeout', 'Same transfer ID after the 2 s timeout is accepted (4.1)', again,
   [delivered('NodeStatus', 10, 3, NODE_STATUS), delivered('NodeStatus', 10, 3, NODE_STATUS)], A_STATUS)
a1 = frame_list('Allocation', ALLOC, 0, 0, discriminator=0x1234)
alloc2 = bytes.fromhex('01B1B2B3B4B5B6')
a2 = frame_list('Allocation', alloc2, 0, 0, discriminator=0x0567, t0=5000)
rx('rx.anon_two_senders', 'Anonymous transfers bypass receiver state (issue 13)', a1 + a2,
   [delivered('Allocation', 0, 0, ALLOC), delivered('Allocation', 0, 0, alloc2)], accept('Allocation'))
rx('rx.service_to_us', 'Service request addressed to this node (4.1)',
   frame_list('GetNodeInfo', b'', 4, 10, 'request', LOCAL_NODE),
   [delivered('GetNodeInfo', 10, 4, b'', 'request')], accept('GetNodeInfo'))
rx('rx.service_not_us', 'Service request for another node is ignored (4.1)',
   frame_list('GetNodeInfo', b'', 4, 10, 'request', LOCAL_NODE + 1), [], accept('GetNodeInfo'))
m10 = frame_list('LogMessage', LOG15, 1, 10, dt=2000)
m11 = frame_list('LogMessage', LOG12, 2, 11, t0=1000, dt=2000)
inter = sorted(m10 + m11, key=lambda f: f['t_us'])
rx('rx.interleaved', 'Concurrent multi-frame transfers from two nodes (4.1)', inter,
   [delivered('LogMessage', 11, 2, LOG12), delivered('LogMessage', 10, 1, LOG15)], A_LOG)
rx('rx.fd.single', 'CAN FD single frame with padding (4.4)', frame_list('LogMessage', LOGFD12, 4, 10, fd=True),
   [delivered('LogMessage', 10, 4, LOGFD12)], A_LOG,
   note='Delivered payload may carry the DLC padding; trailing zeros are allowed on CAN FD.')
rx('rx.fd.multi', 'CAN FD multi-frame, padding in CRC (4.4, issue 15)',
   frame_list('LogMessage', LOGFD81, 6, 10, fd=True), [delivered('LogMessage', 10, 6, LOGFD81)], A_LOG,
   note='Delivered payload may carry the DLC padding; trailing zeros are allowed on CAN FD.')
mixed = [dict(f) for f in multi]
mixed[0]['fd'] = True
rx('rx.fd.mixed', 'Transfer mixing CAN FD and classic frames is accepted (receive policy)', mixed,
   [delivered('LogMessage', 10, 1, LOG15)], A_LOG)


def main():
    out = os.path.join(HERE, 'vectors', 'serialization.json')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    ids = [c['id'] for c in CASES]
    assert len(ids) == len(set(ids)), 'duplicate case ids'
    with open(out, 'w') as f:
        json.dump({'cases': CASES}, f, indent=1)
        f.write('\n')
    print('%d serialization cases -> %s' % (len(CASES), os.path.relpath(out, HERE)))
    out = os.path.join(HERE, 'vectors', 'transport.json')
    ids = [c['id'] for c in TCASES]
    assert len(ids) == len(set(ids)), 'duplicate transport case ids'
    with open(out, 'w') as f:
        json.dump({'local_node_id': LOCAL_NODE, 'cases': TCASES}, f, indent=1)
        f.write('\n')
    print('%d transport cases -> %s' % (len(TCASES), os.path.relpath(out, HERE)))


if __name__ == '__main__':
    main()
