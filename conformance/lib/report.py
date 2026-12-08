"""Write REPORT.md and results/summary.json from harness results."""

import datetime
import json
import os

import compare
import dsdl_mini
import fetch_upstream

IMPLS = [('pydronecan', 'pydronecan'), ('libcanard', 'libcanard + dsdlc'), ('libuavcan', 'libuavcan'),
         ('sfwa_struct', 'sfwa-dronecan structs'), ('sfwa_values', 'sfwa-dronecan values'),
         ('sfwa_fast', 'sfwa-dronecan fast path'), ('sfwa_view', 'sfwa-dronecan views'),
         ('sfwa_python', 'sfwa-dronecan Python')]

AREAS = [
    ('Spec chapter 3 examples', lambda c: c['id'].startswith('spec.')),
    ('TAO beyond the examples', lambda c: c['id'].startswith('tao.')),
    ('Integer cast modes', lambda c: c['id'].startswith('cast.') and not ('_f16' in c['id'] or '_f32' in c['id'] or 'f64' in c['id'])),
    ('float16 conversion', lambda c: '_f16' in c['id']),
    ('float32 / float64', lambda c: '_f32' in c['id'] or 'cast.f64' in c['id']),
    ('Decode rules', lambda c: c['id'].startswith('dec.')),
    ('Transmission', lambda c: c['id'].startswith('tx.')),
    ('Reception', lambda c: c['id'].startswith('rx.')),
]

# Root causes, matched against failing cases.  Each entry: (key, impls, predicate, title, explanation, spec ref)
FINDINGS = [
    ('int-saturation', {'libcanard'}, lambda c: c['id'].startswith(('cast.sat_u', 'cast.sat_i')),
     'Saturated integers are masked instead of clamped',
     '`dronecan_dsdlc` ignores DSDL cast modes, and `canardEncodeScalar` truncates to the low bits. '
     'Consequently, `200` in a saturated `uint7` encodes as `72`, and `32767` in a saturated `int13` encodes as `-1`.',
     'Ch. 3, Cast mode'),
    ('f16-overflow', {'libcanard'}, lambda c: c['id'].startswith('cast.sat_f16.') and c['id'].split('.')[-1] in ('65520', '70000', 'neg70000'),
     'Saturated float16 overflows to infinity',
     '`canardConvertNativeFloatToFloat16` does not implement saturated mode, so finite values exceeding the '
     'binary16 range encode as ±inf instead of ±65504.',
     'Ch. 3, Cast mode'),
    ('f-inf-clamped', {'pydronecan'}, lambda c: c['id'] in ('cast.sat_f16.inf', 'cast.sat_f16.neg_inf', 'cast.sat_f32.inf'),
     'Saturated floats clamp infinity',
     '`transport.cast()` clamps any value outside the finite range, including ±inf, to ±max. '
     'The specification requires infinities to be preserved.',
     'Ch. 3, Cast mode'),
    ('f16-trunc-early-inf', {'pydronecan', 'libuavcan'}, lambda c: c['id'] == 'cast.trunc_f16.65519',
     'Truncated float16 overflows before rounding',
     'Finite inputs greater than 65504 convert to infinity even when rounding yields 65504 '
     '(for example, `65519` encodes as `+inf`). The upstream specification states only that '
     '"overflow during downcasting" produces infinity without specifying pre- or post-rounding evaluation.',
     'Ch. 3, Cast mode (ambiguous)'),
    ('tao-last-element', {'libcanard'}, lambda c: c['id'] in ('spec.X.classic', 'tao.static_tail.classic'),
     'TAO omitted on the final element of an array of structures',
     '`dronecan_dsdlc` passes `false` (or `tao && i == len`, which is always false inside `0..len-1`) when '
     'processing the final element of a struct array, retaining a length prefix that `pydronecan` and `libuavcan` omit. '
     'Chapter 3 Example X requires TAO on that element. Both encoding and decoding disagree with the other libraries on classic CAN.',
     'Ch. 3, Dynamic arrays (Example X)'),
    ('tao-empty', {'libcanard'}, lambda c: c['id'] == 'spec.Z.empty.classic',
     'Empty payload rejected for a TAO array of structures',
     '`dronecan_dsdlc` bounds its TAO decode loop with `(payload_len * 8) - 7` using unsigned arithmetic. '
     'For a zero-byte payload, this underflows to `UINT32_MAX - 6`, causing out-of-bounds reads and decode failure. '
     'Zero elements is a valid TAO array (for example, an empty `uavcan.equipment.actuator.ArrayCommand` or '
     '`uavcan.equipment.indication.LightsCommand`).',
     'Ch. 3, Dynamic arrays (TAO rule 3)'),
    ('array-over-max', {'pydronecan'}, lambda c: c['id'] in ('dec.array_len', 'dec.tao_over_max'),
     'Dynamic arrays exceeding DSDL max length are accepted',
     '`pydronecan` accepts explicit length prefixes greater than the declared maximum and reads TAO elements past the maximum.',
     'Ch. 3 (unspecified); receive policy'),
    ('strict-trailing', {'libcanard'}, lambda c: c['id'].startswith('dec.trailing.'),
     'Trailing payload bytes on classic CAN are rejected',
     '`dronecan_dsdlc` requires the decoded bit length to match the payload length exactly on classic CAN. '
     'The upstream specification is silent; the receive policy accepts trailing bytes.',
     'Ch. 3 (unspecified); receive policy'),
    ('strict-partial', {'pydronecan', 'libcanard'}, lambda c: c['id'] == 'dec.tao_partial',
     'TAO array with an incomplete trailing element is rejected',
     'Both implementations reject the entire message. The receive policy retains all complete elements '
     'and discards the incomplete trailing bits, matching `libuavcan`.',
     'Ch. 3 (unspecified); receive policy'),
    ('rx-duplicate', {'pydronecan', 'libcanard'}, lambda c: c['id'] == 'rx.duplicate',
     'Duplicate single-frame transfers are delivered twice',
     '`libcanard` delivers single-frame transfers before checking transfer ID deduplication state. '
     '`pydronecan` maintains no per-stream receiver state (`TransferManager` performs reassembly only).',
     'Ch. 4.1, Reception'),
    ('rx-mixed-fd', {'pydronecan', 'libcanard', 'libuavcan'}, lambda c: c['id'] == 'rx.fd.mixed',
     'Multi-frame transfers mixing CAN FD and classic CAN frames are rejected',
     '`pydronecan` disables TAO for the entire transfer whenever any constituent frame uses CAN FD, '
     'causing classic-encoded payloads to fail decoding. The receive policy accepts mixed-format transfers.',
     'Ch. 4.4 (unspecified); receive policy'),
]

NOTES = {
    ('pydronecan', 'rx.missed_start'): 'Dropped because `TransferManager` ignores frames without SOT set; no transfer ID state is tracked.',
}


def outcome_tx(case, res):
    if not res:
        return 'n/a', 'no result'
    if res['status'] != 'ok':
        return 'fail', res.get('detail', 'error')
    mask = int(case['id_mask'], 16)
    exp = [(int(f['id'], 16) & mask, f['data'], f['fd']) for f in case['frames']]
    got = [(int(f['id'], 16) & mask, f['data'], f['fd']) for f in res['frames']]
    if exp == got:
        return 'pass', ''
    return 'fail', 'frames %s, expected %s' % (
        ' '.join('%s:%s' % (f['id'], f['data']) for f in res['frames']),
        ' '.join('%s:%s' % (f['id'], f['data']) for f in case['frames']))


def outcome_rx(case, res):
    if not res:
        return 'n/a', 'no result'
    fd = any(f['fd'] for f in case['frames'])

    def key(d):
        return (d['kind'], d['dtid'], d['src'], d['tid'])

    def payload_ok(exp, got):
        if exp == got:
            return True
        return fd and got.startswith(exp) and set(got[len(exp):]) <= {'0'}

    exp = sorted(case['expect'], key=lambda d: (key(d), d['payload']))
    got = sorted(res['delivered'], key=lambda d: (key(d), d['payload']))
    ok = len(exp) == len(got) and all(key(a) == key(b) and payload_ok(a['payload'], b['payload'])
                                      for a, b in zip(exp, got))
    if ok:
        return 'pass', ''
    return 'fail', 'delivered %d transfer(s) %s, expected %d' % (
        len(got), ', '.join('src %d tid %d' % (d['src'], d['tid']) for d in got), len(exp))


def evaluate(here, results):
    with open(os.path.join(here, 'vectors', 'serialization.json')) as f:
        ser = json.load(f)['cases']
    with open(os.path.join(here, 'vectors', 'transport.json')) as f:
        tra = json.load(f)['cases']
    rows = []
    for case in ser + tra:
        row = {'case': case, 'out': {}}
        for impl, _label in IMPLS:
            if case['kind'] in ('codec', 'decode'):
                o = compare.check_case(case, results[impl]['serialization'].get(case['id'], {}))
            elif case['kind'] == 'tx':
                o = outcome_tx(case, results[impl]['transport'].get(case['id']))
            else:
                o = outcome_rx(case, results[impl]['transport'].get(case['id']))
            row['out'][impl] = o
        rows.append(row)
    return rows


def tao_sensitive_part(part):
    fields = part.fields if part.union else part.fields[-1:]
    return any(tao_sensitive_type(f.type) for f in fields)


def tao_sensitive_type(ft):
    if ft.category == 'array':
        if ft.mode == 'dynamic' and ft.tao_eligible():
            return True
        return ft.element.category == 'compound' and tao_sensitive_part(ft.element.body)
    if ft.category == 'compound':
        return tao_sensitive_part(ft.body)
    return False


def dsdlc_tao_exposed(part):
    fields = part.fields if part.union else part.fields[-1:]
    for f in fields:
        ft = f.type
        if ft.category == 'array' and not (ft.mode == 'dynamic' and ft.tao_eligible()):
            if ft.element.category == 'compound' and tao_sensitive_part(ft.element.body):
                return True
        if ft.category == 'compound' and dsdlc_tao_exposed(ft.body):
            return True
    return False


def walk_prims(part, seen=None):
    seen = seen if seen is not None else set()
    for f in part.fields:
        ft = f.type.element if f.type.category == 'array' else f.type
        if ft.category == 'primitive':
            yield ft
        elif ft.category == 'compound' and ft.full_name not in seen:
            seen.add(ft.full_name)
            yield from walk_prims(ft.body, seen)


def exposure(dsdl_dirs):
    ns = dsdl_mini.Namespace([d for d in dsdl_dirs if '/conformance/dsdl/' not in d.replace(os.sep, '/')])
    standard = [t for t in ns.all_types() if t.default_id is not None]
    tao, sat, f16, overrides = [], [], [], []
    for t in standard:
        parts = [('request', t.request), ('response', t.response)] if t.kind == 'service' else [('message', t.request)]
        for pname, part in parts:
            if not part.fields:
                continue
            label = t.full_name + ('' if pname == 'message' else ' (%s)' % pname)
            if dsdlc_tao_exposed(part):
                tao.append(label)
            prims = list(walk_prims(part))
            if any(p.kind in ('uint', 'int') and p.cast == 'saturated' and p.bitlen not in (8, 16, 32, 64) for p in prims):
                sat.append(label)
            if any(p.kind == 'float' and p.bitlen == 16 for p in prims):
                f16.append(label)
        if t.override_signature is not None:
            overrides.append(t.full_name)
    return {'types': len(standard), 'dsdlc_tao': sorted(set(tao)), 'saturated_narrow_int': sorted(set(sat)),
            'float16': sorted(set(f16)), 'override_signature': sorted(overrides)}


def signature_check(results, dsdl_dirs):
    ns = dsdl_mini.Namespace(dsdl_dirs)
    ref = {t.full_name: '%016X' % t.data_type_signature() for t in ns.all_types()}
    out = {}
    for impl, _ in IMPLS:
        sigs = results[impl]['signatures']
        checked = [n for n in ref if n in sigs]
        out[impl] = {'checked': len(checked), 'mismatch': [n for n in checked if sigs[n] != ref[n]],
                     'missing': [n for n in ref if n not in sigs]}
    return len(ref), out


def cell(o):
    return {'pass': 'pass', 'fail': '**FAIL**', 'n/a': 'n/a'}[o[0]]


def write(here, results, dsdl_dirs):
    rows = evaluate(here, results)
    expo = exposure(dsdl_dirs)
    nsig, sigs = signature_check(results, dsdl_dirs)
    today = datetime.date.today().isoformat()
    L = []
    L.append('# DroneCAN Conformance Report')
    L.append('')
    L.append('Generated %s by `conformance/run.py`. This report evaluates `pydronecan`, `libcanard` with '
             '`dronecan_dsdlc`, `libuavcan`, and `sfwa-dronecan` against the consolidated DroneCAN specification '
             '([SPECIFICATION.md](SPECIFICATION.md)), including the decode and interoperability rules adopted where '
             'the upstream [DroneCAN specification](https://dronecan.github.io/Specification/1._Introduction/) is '
             'silent or ambiguous. Expected wire bytes are constructed directly from those rules in `make_vectors.py`; '
             'no expected output is derived from an implementation under test.' % today)
    L.append('')
    L.append('The final five columns report `sfwa-dronecan`: the interpreter via its C struct API, the interpreter '
             'via its value-list API, the generated fast-path codecs, fast-path view decoding (decode only; encode '
             'halves are marked `n/a`), and the `pydronecan`-compatible Python package. Transport vectors execute the '
             '`libcanard` transport harness unmodified against `sfwa-dronecan`\'s `libcanard` shim (with no `libcanard` '
             'sources linked). Because all four C codec tiers share the same transport implementation, their transport '
             'columns are identical. The bootloader transport profile (`dc_tiny_*`) is verified separately in `tests/`. '
             'The Python column runs `pydronecan`\'s serialization harness unmodified on `sfwa-dronecan`\'s `dronecan` '
             'package and executes transport vectors through `Node` (backed by the C11 transport).')
    L.append('')
    L.append('**Receive policy:** Receivers accept sender deviations whenever the decoded message remains unambiguous '
             '(trailing payload bytes on classic CAN, an incomplete trailing TAO element, or a multi-frame transfer '
             'mixing CAN FD and classic CAN frames). Receivers reject malformed payloads that cannot be represented '
             'within DSDL bounds (out-of-range union tags, out-of-range array lengths, and truncated payloads). '
             'Encoders emit strictly conforming wire representations.')
    L.append('')
    L.append('| Upstream | Commit |')
    L.append('| --- | --- |')
    for repo, commit, dest in fetch_upstream.PINS:
        L.append('| [%s](https://github.com/%s/tree/%s)%s | `%s` |' % (
            repo, repo, commit, ' (libuavcan\'s DSDL parser)' if 'pyuavcan' in dest else '', commit[:12]))
    L.append('')

    # Summary -----------------------------------------------------------
    L.append('## Summary')
    L.append('')
    L.append('| Area | Cases | ' + ' | '.join(label for _, label in IMPLS) + ' |')
    L.append('| --- | --- |' + ' --- |' * len(IMPLS))
    summary = {}
    for area, pred in AREAS:
        sel = [r for r in rows if pred(r['case'])]
        cells = []
        for impl, _ in IMPLS:
            p = sum(1 for r in sel if r['out'][impl][0] == 'pass')
            fl = sum(1 for r in sel if r['out'][impl][0] == 'fail')
            na = sum(1 for r in sel if r['out'][impl][0] == 'n/a')
            summary.setdefault(impl, {})[area] = {'pass': p, 'fail': fl, 'n/a': na}
            cells.append('%d pass, %d fail%s' % (p, fl, (', %d n/a' % na) if na else ''))
        L.append('| %s | %d | %s |' % (area, len(sel), ' | '.join(cells)))
    sig_cells = []
    for impl, _ in IMPLS:
        s = sigs[impl]
        sig_cells.append('%d of %d match%s' % (s['checked'] - len(s['mismatch']), s['checked'],
                                                (', %d not loaded' % len(s['missing'])) if s['missing'] else ''))
    L.append('| Data type signatures | %d | %s |' % (nsig, ' | '.join(sig_cells)))
    L.append('')
    decode_only = {impl: [r['case']['id'] for r in rows if r['out'][impl][1].startswith('decode only')]
                   for impl, _ in IMPLS}
    L.append('In %d cases for `libcanard` and %d cases for `libuavcan`, the test input cannot be represented in the '
             'native C/C++ field type (for example, `-1` in `uint8_t` or `1e39` in `float`), so only the decode half '
             'is executed and scored.'
             % (len(decode_only['libcanard']), len(decode_only['libuavcan'])))
    L.append('')

    # Deviations ----------------------------------------------------------
    L.append('## Deviations')
    L.append('')
    L.append('Each failing test case is categorized by root cause below. Each row lists only the libraries that '
             'failed during this run.')
    L.append('')
    L.append('| Deviation | Spec reference | Libraries | Cases |')
    L.append('| --- | --- | --- | --- |')
    assigned = set()
    detail = []
    for key, impls, pred, title, why, ref in FINDINGS:
        hit = {}
        for r in rows:
            if not pred(r['case']):
                continue
            for impl, _ in IMPLS:
                if r['out'][impl][0] == 'fail':
                    hit.setdefault(impl, []).append(r['case']['id'])
                    assigned.add((impl, r['case']['id']))
        if not hit:
            continue
        libs = ', '.join(label for impl, label in IMPLS if impl in hit)
        ncases = len(set(c for v in hit.values() for c in v))
        L.append('| %s | %s | %s | %d |' % (title, ref, libs, ncases))
        detail.append((title, why, hit))
    L.append('')
    for title, why, hit in detail:
        L.append('**%s.** %s' % (title, why))
        L.append('')
        for impl, label in IMPLS:
            if impl in hit:
                L.append('- %s: %s' % (label, ', '.join('`%s`' % c for c in hit[impl])))
        L.append('')
    unassigned = [(impl, r) for r in rows for impl, _ in IMPLS
                  if r['out'][impl][0] == 'fail' and (impl, r['case']['id']) not in assigned]
    if unassigned:
        L.append('**Unclassified failures.**')
        L.append('')
        for impl, r in unassigned:
            L.append('- %s `%s`: %s' % (impl, r['case']['id'], r['out'][impl][1]))
        L.append('')

    # Spec issues -----------------------------------------------------------
    L.append('## Specification Gaps and Ambiguities')
    L.append('')
    L.append('| Issue | Empirical evidence | Adopted rule |')
    L.append('| --- | --- | --- |')
    L.append('| "Minimum bit length" for TAO eligibility is undefined. Chapter 3 Examples E and X require dynamic arrays to contribute zero bits. | '
             'All three upstream libraries count dynamic arrays as 0 bits; every Chapter 3 example passes under this rule. | '
             'A dynamic array contributes 0 bits to the enclosing type\'s minimum bit length for TAO eligibility. |')
    L.append('| No IEEE 754 binary16 rounding mode is specified. | '
             'All three upstream libraries round halfway cases away from zero (`*.tie_*`). | '
             'Round ties away from zero to match deployed DroneCAN nodes. |')
    L.append('| Overflow evaluation order for truncated floats is ambiguous (before vs. after rounding). | '
             '`pydronecan` and `libuavcan` encode `65519` as `+inf` in truncated `float16`; `libcanard` encodes `65504`. | '
             'Evaluate overflow after rounding, matching IEEE 754 behavior. |')
    L.append('| The `OVERRIDE_SIGNATURE` directive is omitted from the specification despite being used by %d types in `dronecan/DSDL`. | '
             'Published wire signatures for those types differ from their normalized definitions; all three upstream libraries support the directive. | '
             'Document `@override_signature` / `OVERRIDE_SIGNATURE` in Chapter 3 (replaces the base DSDL signature prior to nested-type extension). |' % len(expo['override_signature']))
    L.append('')

    # Exposure ---------------------------------------------------------------
    L.append('## Impact on Published DSDL Types')
    L.append('')
    L.append('Computed across the %d types with default data type IDs in `dronecan/DSDL`.' % expo['types'])
    L.append('')
    tao_list = ', '.join('`%s`' % t for t in expo['dsdlc_tao']) or 'none'
    L.append('- **`dronecan_dsdlc` TAO deviation:** %d type(s) contain a trailing array of structures whose final element encodes differently: %s.' % (len(expo['dsdlc_tao']), tao_list))
    L.append('- **`libcanard` integer masking:** %d type(s) contain a saturated integer narrower than its C storage type; out-of-range inputs wrap modulo 2^N instead of clamping.' % len(expo['saturated_narrow_int']))
    L.append('- **`float16` conversion:** %d type(s) contain `float16` fields.' % len(expo['float16']))
    L.append('- **`OVERRIDE_SIGNATURE`:** %s.' % ', '.join('`%s`' % t for t in expo['override_signature']))
    L.append('')

    # Signatures --------------------------------------------------------------
    L.append('## Data Type Signatures')
    L.append('')
    L.append('Each library\'s compiled data type signatures were verified against an independent implementation of the '
             'Chapter 3 signature algorithm (`lib/dsdl_mini.py`). Because `dronecan_dsdlc` and `libuavcan` reuse '
             '`pydronecan`\'s parser to compute signatures, this reference check provides independent verification.')
    L.append('')
    for impl, label in IMPLS:
        s = sigs[impl]
        extra = ''
        if s['missing']:
            extra = ' Not loaded: %s (`pydronecan`\'s default `load_dsdl` omits the `mppt` namespace).' % ', '.join(
                '`%s`' % m for m in s['missing'])
        L.append('- %s: %d checked, %d mismatches.%s' % (label, s['checked'], len(s['mismatch']), extra))
    L.append('')

    # Case table ----------------------------------------------------------------
    L.append('## Complete Vector Results')
    L.append('')
    L.append('| Case | Rule | ' + ' | '.join(label for _, label in IMPLS) + ' |')
    L.append('| --- | --- |' + ' --- |' * len(IMPLS))
    for r in rows:
        c = r['case']
        L.append('| `%s` | %s | %s |' % (c['id'], c['rule'], ' | '.join(cell(r['out'][impl]) for impl, _ in IMPLS)))
    L.append('')
    L.append('### Failure details')
    L.append('')
    for r in rows:
        for impl, label in IMPLS:
            o = r['out'][impl]
            if o[0] == 'fail':
                L.append('- `%s`, %s: %s' % (r['case']['id'], label, o[1]))
    L.append('')
    notes = [(impl, cid, n) for (impl, cid), n in NOTES.items()]
    if notes:
        L.append('### Notes on passing cases')
        L.append('')
        for impl, cid, n in notes:
            L.append('- `%s`, %s: %s' % (cid, impl, n))
        L.append('')

    # Method ---------------------------------------------------------------------
    L.append('## Methodology and Scope Limits')
    L.append('')
    L.append('- **Serialization.** Each codec vector tests both encoding from structured fields and decoding from expected wire bytes. '
             '`pydronecan` invokes `CompoundValue._pack()` / `_unpack()` with TAO enabled for classic CAN and disabled for CAN FD, '
             'matching `Transfer`. `libcanard` invokes `dronecan_dsdlc` `_encode()` / `_decode()` built with `CANARD_ENABLE_CANFD=1` '
             '(enabling the runtime TAO parameter). `libuavcan` invokes generated `encode()` / `decode()` over `BitStream`, matching `GenericSubscriber`.')
    L.append('- **Transport.** `pydronecan` executes `Node._recv_frame` (`TransferManager`, `Transfer.from_frames`, destination filtering) '
             'and `Transfer.to_frames`. `libcanard` executes `canardHandleRxFrame` and `canardBroadcastObj` / `canardRequestOrRespondObj`. '
             '`libuavcan` executes `Dispatcher`, `TransferListener`, and `TransferSender` over a mock CAN driver and clock with `UAVCAN_SUPPORT_CANFD=1`.')
    L.append('- **CAN FD receive payloads.** Received CAN FD payloads may contain zero-filled DLC padding bytes; trailing zero bytes are permitted during comparison.')
    L.append('- **Anonymous transmission.** Expected CAN IDs mask out the 14-bit discriminator field because discriminator generation is implementation-defined.')
    L.append('- **Current coverage limits.** This vector suite does not yet exercise redundant CAN interfaces, transmit deadlines, '
             'abort-on-error for anonymous frames, transfers exceeding the declared maximum type size, dynamic node ID allocation, or time synchronization.')
    L.append('')

    with open(os.path.join(here, 'REPORT.md'), 'w') as f:
        f.write('\n'.join(L))
    with open(os.path.join(here, 'results', 'summary.json'), 'w') as f:
        json.dump({'generated': today, 'summary': summary, 'signatures': sigs, 'exposure': expo,
                   'cases': {r['case']['id']: {impl: r['out'][impl][0] for impl, _ in IMPLS} for r in rows}},
                  f, indent=1, sort_keys=True)
        f.write('\n')
