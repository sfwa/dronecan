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
     'Saturated integers are masked, not clamped',
     'dsdlc never reads the cast mode; `canardEncodeScalar` keeps the low bits, so 200 in a saturated `uint7` '
     'encodes as 72 and 32767 in a saturated `int13` as -1.',
     'Ch. 3, Cast mode'),
    ('f16-overflow', {'libcanard'}, lambda c: c['id'].startswith('cast.sat_f16.') and c['id'].split('.')[-1] in ('65520', '70000', 'neg70000'),
     'Saturated float16 overflows to infinity',
     '`canardConvertNativeFloatToFloat16` has no saturation, so finite values beyond the float16 range become '
     '±inf instead of ±65504.',
     'Ch. 3, Cast mode'),
    ('f-inf-clamped', {'pydronecan'}, lambda c: c['id'] in ('cast.sat_f16.inf', 'cast.sat_f16.neg_inf', 'cast.sat_f32.inf'),
     'Saturated floats clamp infinity',
     '`transport.cast()` clamps any value above the range, including ±inf, to ±max. The spec says '
     'infinity is preserved.',
     'Ch. 3, Cast mode'),
    ('f16-trunc-early-inf', {'pydronecan', 'libuavcan'}, lambda c: c['id'] == 'cast.trunc_f16.65519',
     'Truncated float16 overflows before rounding',
     'Values above 65504 become infinity even when they round down to 65504 (65519 encodes as +inf). '
     'The spec says only that "overflow during downcasting" gives infinity.',
     'Ch. 3, Cast mode (ambiguous)'),
    ('tao-last-element', {'libcanard'}, lambda c: c['id'] in ('spec.X.classic', 'tao.static_tail.classic'),
     'No TAO for the last element of an array of structures',
     'dsdlc passes `false` (or `tao && i==len`, which is never true inside its loop) to the last element, so the '
     'element keeps a length field that pydronecan and libuavcan omit. Spec example X shows TAO applied. Encoding '
     'and decoding both disagree with the other two libraries on classic CAN.',
     'Ch. 3, Dynamic arrays (example X)'),
    ('tao-empty', {'libcanard'}, lambda c: c['id'] == 'spec.Z.empty.classic',
     'An empty payload is rejected when it is only a TAO array of structures',
     'dsdlc bounds its TAO item loop with `(payload_len*8)-7` in unsigned arithmetic, so a zero-length payload '
     'wraps to about 2^32 bits, the loop reads past the end and the decode fails. Zero items is a valid TAO '
     'array. Seen in the published DSDL as an empty `uavcan.equipment.actuator.ArrayCommand` or '
     '`uavcan.equipment.indication.LightsCommand`.',
     'Ch. 3, Dynamic arrays (TAO rule 3)'),
    ('array-over-max', {'pydronecan'}, lambda c: c['id'] in ('dec.array_len', 'dec.tao_over_max'),
     'Arrays longer than their maximum are accepted',
     'pydronecan decodes a length field above the maximum, and keeps reading TAO items past the maximum.',
     'Ch. 3 (silent); design rule 7'),
    ('strict-trailing', {'libcanard'}, lambda c: c['id'].startswith('dec.trailing.'),
     'Trailing bytes on classic CAN are rejected',
     'dsdlc requires the decoded length to equal the payload length exactly on classic CAN. The spec is silent; '
     'the receive policy accepts the message.',
     'Ch. 3 (silent); receive policy'),
    ('strict-partial', {'pydronecan', 'libcanard'}, lambda c: c['id'] == 'dec.tao_partial',
     'A TAO array ending in a partial item is rejected',
     'Both reject the whole message; the receive policy keeps the complete items and drops the partial one, as '
     'libuavcan does.',
     'Ch. 3 (silent); receive policy'),
    ('rx-duplicate', {'pydronecan', 'libcanard'}, lambda c: c['id'] == 'rx.duplicate',
     'Repeated single-frame transfers are delivered twice',
     'libcanard delivers single-frame transfers before checking the transfer ID against the receiver state. '
     'pydronecan keeps no receiver state at all (its TransferManager only reassembles frames).',
     'Ch. 4.1, Reception'),
    ('rx-mixed-fd', {'pydronecan', 'libcanard', 'libuavcan'}, lambda c: c['id'] == 'rx.fd.mixed',
     'Transfers mixing CAN FD and classic frames are rejected',
     'pydronecan switches TAO off for the whole transfer when any frame is CAN FD, so the classic-encoded payload '
     'fails to decode. The receive policy accepts such transfers.',
     'Ch. 4.4 (silent); receive policy'),
]

NOTES = {
    ('pydronecan', 'rx.missed_start'): 'Dropped because TransferManager ignores frames without a start; it keeps no transfer ID state.',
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
    L.append('# DroneCAN conformance report (Phase 0)')
    L.append('')
    L.append('Generated %s by `conformance/run.py`. It measures pydronecan, libcanard with dronecan_dsdlc output, '
             'and libuavcan against the [DroneCAN specification](https://dronecan.github.io/Specification/1._Introduction/) '
             'and the rules adopted in the design doc where the spec is silent. Vectors are written by hand from those '
             'rules (`make_vectors.py`); no expected value comes from an implementation under test.' % today)
    L.append('')
    L.append('The last five columns are the new library: the interpreter through its struct tier and its value-list '
             'tier, the generated fast path, and fast-path view decoding (decode only, so encode halves show n/a). '
             'Transport cases run the libcanard transport harness unchanged against the new library\'s libcanard '
             'shim (no libcanard sources linked), so they test its transport; every tier shares it, so the four '
             'C columns show the same transport results. The bootloader transport profile is tested separately in '
             'the repository tests. The Python column is the pydronecan-compatible `dronecan` package: '
             'pydronecan\'s own harness run unchanged on it for serialization, and its Node (receiving through the C '
             'transport) for transport.')
    L.append('')
    L.append('Receive policy: a receiver accepts a sender\'s deviation wherever the message can still be stored '
             'faithfully (trailing bytes, a partial TAO item, a transfer mixing CAN FD and classic frames), and rejects '
             'it otherwise (a union tag or array length out of range, a short payload). Senders never deviate.')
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
    L.append('For %d cases in libcanard and %d in libuavcan the input cannot be stored in the native field type '
             '(for example -1 in a `uint8_t`, or 1e39 in a `float`), so only the decode half runs and counts.'
             % (len(decode_only['libcanard']), len(decode_only['libuavcan'])))
    L.append('')

    # Deviations ----------------------------------------------------------
    L.append('## Deviations')
    L.append('')
    L.append('Each failing case is assigned to a root cause below. A root cause lists only the libraries whose cases '
             'actually failed in this run.')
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
    L.append('## Spec issues the suite exposed')
    L.append('')
    L.append('| Issue | Evidence | Proposed rule |')
    L.append('| --- | --- | --- |')
    L.append('| "Minimum bit length" is never defined. Examples E and X only work if a dynamic array counts as zero bits. | '
             'All three libraries count it as zero; every chapter 3 example passes on that basis. | Define it: a dynamic array '
             'counts as zero bits for the TAO test. (Replaces the design doc\'s earlier rule 5 and issue 2.) |')
    L.append('| No float16 rounding mode. | All three libraries round ties away from zero (cases `*.tie_*`). | Settled: '
             'ties away from zero, matching every deployed node. |')
    L.append('| "Overflow" for truncated floats is ambiguous: before or after rounding? | pydronecan and libuavcan give +inf '
             'for 65519 in a truncated float16; libcanard gives 65504. | Overflow means the rounded result exceeds the '
             'range (IEEE behaviour). |')
    L.append('| `OVERRIDE_SIGNATURE` is not in the spec, but %d types in the DSDL repository use it. | Their published '
             'signature differs from the one their definition produces; all three libraries honour the directive. | '
             'Document the directive in chapter 3, or fix the vendor definitions. |' % len(expo['override_signature']))
    L.append('')

    # Exposure ---------------------------------------------------------------
    L.append('## Exposure in the published DSDL')
    L.append('')
    L.append('Computed from the %d types with a default data type ID in the DSDL repository.' % expo['types'])
    L.append('')
    tao_list = ', '.join('`%s`' % t for t in expo['dsdlc_tao']) or 'none'
    L.append('- **dsdlc TAO deviation:** %d type(s) reach an array of structures whose last element is encoded '
             'differently: %s.' % (len(expo['dsdlc_tao']), tao_list))
    L.append('- **libcanard integer masking:** %d type(s) contain a saturated integer narrower than its C type; '
             'out-of-range values in these wrap instead of clamping.' % len(expo['saturated_narrow_int']))
    L.append('- **float16 behaviour:** %d type(s) contain float16 fields.' % len(expo['float16']))
    L.append('- **OVERRIDE_SIGNATURE:** %s.' % ', '.join('`%s`' % t for t in expo['override_signature']))
    L.append('')

    # Signatures --------------------------------------------------------------
    L.append('## Signatures')
    L.append('')
    L.append('Every library\'s compiled-in data type signature was compared with an independent implementation of the '
             'chapter 3 algorithm (`lib/dsdl_mini.py`). dsdlc and libuavcan both use pydronecan\'s parser to compute '
             'signatures, so this independent check is the only one of the three that is not circular.')
    L.append('')
    for impl, label in IMPLS:
        s = sigs[impl]
        extra = ''
        if s['missing']:
            extra = ' Not loaded: %s (pydronecan\'s default `load_dsdl` skips the `mppt` namespace).' % ', '.join(
                '`%s`' % m for m in s['missing'])
        L.append('- %s: %d checked, %d mismatches.%s' % (label, s['checked'], len(s['mismatch']), extra))
    L.append('')

    # Case table ----------------------------------------------------------------
    L.append('## All cases')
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
    L.append('## Method and limits')
    L.append('')
    L.append('- **Serialization.** Each case encodes a value and decodes the expected bytes. pydronecan uses '
             '`CompoundValue._pack/_unpack` with TAO on for classic CAN and off for CAN FD, as its `Transfer` does. '
             'libcanard uses dsdlc\'s `_encode`/`_decode` built with `CANARD_ENABLE_CANFD=1` (which enables the TAO '
             'option). libuavcan uses the generated `encode`/`decode` over a `BitStream`, as `GenericSubscriber` does.')
    L.append('- **Transport.** pydronecan repeats `Node._recv_frame` (TransferManager, `Transfer.from_frames`, '
             'destination filter) and `Transfer.to_frames`. libcanard runs `canardHandleRxFrame` and '
             '`canardBroadcastObj`/`canardRequestOrRespondObj`. libuavcan runs its real `Dispatcher` with '
             '`TransferListener` and `TransferSender` over a mock driver and clock, built with `UAVCAN_SUPPORT_CANFD=1`.')
    L.append('- **CAN FD receive payloads** may include DLC padding; trailing zero bytes are allowed when comparing.')
    L.append('- **Anonymous transmit** compares the CAN ID without the 14 discriminator bits, which each library chooses.')
    L.append('- **Not covered yet:** redundant interfaces, transmit deadlines, abort-on-error for anonymous frames, '
             'transfers longer than their type allows (issue 11), the allocation and time-sync protocols.')
    L.append('')

    with open(os.path.join(here, 'REPORT.md'), 'w') as f:
        f.write('\n'.join(L))
    with open(os.path.join(here, 'results', 'summary.json'), 'w') as f:
        json.dump({'generated': today, 'summary': summary, 'signatures': sigs, 'exposure': expo,
                   'cases': {r['case']['id']: {impl: r['out'][impl][0] for impl, _ in IMPLS} for r in rows}},
                  f, indent=1, sort_keys=True)
        f.write('\n')
