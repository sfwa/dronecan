"""Compare harness results against the vectors."""

import json
import math
import struct


def norm(v):
    """Normalise a decoded value for comparison (bools as ints, float specials)."""
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, str) and v in ('inf', '-inf', 'nan'):
        return float(v)
    if isinstance(v, dict):
        return {k: norm(x) for k, x in v.items()}
    if isinstance(v, list):
        return [norm(x) for x in v]
    return v


def same(a, b):
    a, b = norm(a), norm(b)
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        try:
            a, b = float(a), float(b)
        except (TypeError, ValueError):
            return False
        if math.isnan(a) or math.isnan(b):
            return math.isnan(a) and math.isnan(b)
        return a == b and math.copysign(1, a) == math.copysign(1, b)
    return a == b


def is_nan_bytes(hexstr, width):
    b = bytes.fromhex(hexstr)
    if width == 16 and len(b) == 2:
        h = struct.unpack('<H', b)[0]
        return (h & 0x7C00) == 0x7C00 and (h & 0x03FF) != 0
    if width == 32 and len(b) == 4:
        return math.isnan(struct.unpack('<f', b)[0])
    return False


def load_jsonl(path):
    cases, sigs = {}, {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            if 'sig' in r:
                sigs[r['sig']] = r['value']
            else:
                cases.setdefault(r['id'], {})[r['op']] = r
    return {'cases': cases, 'signatures': sigs}


def check_case(case, result):
    """Return (outcome, detail) where outcome is pass, fail or n/a."""
    if case['kind'] == 'codec':
        enc = result.get('encode')
        dec = result.get('decode')
        problems = []
        if enc is None or enc['status'] == 'n/a':
            enc_outcome = 'n/a'
        elif enc['status'] != 'ok':
            enc_outcome = 'fail'
            problems.append('encode error: %s' % enc.get('detail', ''))
        elif case.get('nan_width'):
            enc_outcome = 'pass' if is_nan_bytes(enc['bytes'], case['nan_width']) else 'fail'
            if enc_outcome == 'fail':
                problems.append('encoded %s, expected a NaN' % enc['bytes'])
        elif enc['bytes'] != case['bytes']:
            enc_outcome = 'fail'
            problems.append('encoded %s, expected %s' % (enc['bytes'], case['bytes']))
        else:
            enc_outcome = 'pass'
        expected = case.get('decoded', case['value'])
        if dec is None:
            dec_outcome = 'n/a'
        elif dec['status'] != 'ok':
            dec_outcome = 'fail'
            problems.append('decode error: %s' % dec.get('detail', ''))
        elif not same(dec['value'], expected):
            dec_outcome = 'fail'
            problems.append('decoded %s, expected %s' % (json.dumps(dec['value']), json.dumps(expected)))
        else:
            dec_outcome = 'pass'
        outcomes = [o for o in (enc_outcome, dec_outcome) if o != 'n/a']
        if not outcomes:
            return 'n/a', (enc or {}).get('detail', 'not representable')
        if 'fail' in outcomes:
            return 'fail', '; '.join(problems)
        if enc_outcome == 'n/a':
            return 'pass', 'decode only (encode input %s)' % (enc or {}).get('detail', 'n/a')
        return 'pass', ''
    dec = result.get('decode')
    if dec is None:
        return 'n/a', 'no result'
    if case['expect'] == 'error':
        if dec['status'] == 'error':
            return 'pass', ''
        return 'fail', 'accepted, decoded %s' % json.dumps(dec.get('value'))
    if dec['status'] != 'ok':
        return 'fail', 'rejected: %s' % dec.get('detail', '')
    if not same(dec['value'], case['decoded']):
        return 'fail', 'decoded %s, expected %s' % (json.dumps(dec['value']), json.dumps(case['decoded']))
    return 'pass', ''
