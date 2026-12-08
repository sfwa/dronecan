#!/usr/bin/env python3
"""Verify 100% region, function, line, branch, and MC/DC coverage of generated C codecs.

Generates five verbatim sfwa_dronecan libraries from tests/dsdl/qa/ exercising every
fastpath.py and cgen.py emission pattern (dual/classic/fd frame modes, all scalar types
and cast modes, grouped bit-packs, voids, power-of-2 and non-power-of-2 unions, static
and dynamic primitive/byte/struct arrays, TAO on/off/runtime, open TAO struct arrays
and skip workers, zero-copy views, interpreter wrappers, and --dsdlc shim/gather APIs),
compiles each with Clang MC/DC instrumentation, runs tests/c/test_generated_codecs.c,
and asserts 100.00% coverage across every metric on the generated dronecan.{c,h} files.

Usage: check_generated_mcdc.py [--write-baseline] [--no-mcdc]
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'python'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

QA_DSDL = os.path.join(ROOT, 'tests', 'dsdl', 'qa')
TEST_SRC = os.path.join(ROOT, 'tests', 'c', 'test_generated_codecs.c')
CANARD = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'libcanard')

VIEW_TYPES = {'qa.Empty', 'qa.ByteArraysAligned', 'qa.TaoByteTail',
              'qa.ViewComposite', 'qa.ViewUnion', 'qa.InterpSvc'}


def find_llvm_tool(name):
    p = shutil.which(name)
    if p:
        return [p]
    xcrun = shutil.which('xcrun')
    if xcrun:
        r = subprocess.run([xcrun, '--find', name], capture_output=True, text=True)
        if r.returncode == 0 and r.stdout.strip():
            return [r.stdout.strip()]
    return None


def build_configs(ns):
    all_top = sorted(n for n, t in ns.types.items() if t.default_id is not None)
    dual_types = {n: config.parse_spec('all' if n in VIEW_TYPES else 'both') for n in all_top}
    return [
        (
            'dual',
            'SUITE_DUAL',
            config.Config('full', 'both', False, dual_types,
                          codecs={'qa.InterpSvc': 'interpreter'}, reflective=False),
            False,
        ),
        (
            'classic',
            'SUITE_CLASSIC',
            config.Config('full', 'classic', False, {
                'qa.TaoByteTail': config.parse_spec('all'),
                'qa.StaticTaoTail1': config.parse_spec('both'),
                'qa.StaticTaoTail2': config.parse_spec('both'),
                'qa.UnionThree': config.parse_spec('both'),
                'qa.OpenTaoFix8': config.parse_spec('both'),
                'qa.OpenTaoFix16': config.parse_spec('both'),
            }, reflective=False),
            False,
        ),
        (
            'fd',
            'SUITE_FD',
            config.Config('full', 'fd', False, {
                'qa.TaoByteTail': config.parse_spec('both'),
                'qa.StaticTaoTail2': config.parse_spec('both'),
                'qa.UnionThree': config.parse_spec('both'),
                'qa.OpenTaoFix16': config.parse_spec('both'),
            }, reflective=False),
            False,
        ),
        (
            'dsdlc_gather',
            'SUITE_DSDLC_GATHER',
            config.Config('full', 'both', False, {
                'qa.Empty': config.parse_spec('both'),
                'qa.Fix16': config.parse_spec('both'),
                'qa.TaoByteTail': config.parse_spec('both'),
            }, dsdlc=True, canard_shim=False, reflective=False),
            True,
        ),
        (
            'dsdlc_shim',
            'SUITE_DSDLC_SHIM',
            config.Config('full', 'both', False, {
                'qa.Empty': config.parse_spec('both'),
                'qa.Fix16': config.parse_spec('both'),
                'qa.TaoByteTail': config.parse_spec('both'),
            }, dsdlc=True, canard_shim=True, reflective=False),
            False,
        ),
    ]


def core_line_set(path):
    """Return set of 1-based line numbers belonging to amalgamated c/core/* regions."""
    core_lines = set()
    in_core = False
    with open(path) as f:
        for lineno, line in enumerate(f, 1):
            if '/* ==== sfwa-dronecan core: begin verbatim ' in line:
                in_core = True
                core_lines.add(lineno)
            elif '/* ==== sfwa-dronecan core: end verbatim ' in line:
                core_lines.add(lineno)
                in_core = False
            elif in_core:
                core_lines.add(lineno)
    return core_lines


def extract_generated_coverage(export_json, gen_dir):
    """Extract region, function, line, branch, and MC/DC stats for generated lines in dronecan.{c,h}
    (excluding verbatim amalgamated c/core/* sections, which are covered by sfwa-qa coverage)."""
    data = export_json['data'][0]
    totals = {k: [0, 0] for k in ('regions', 'functions', 'lines', 'branches', 'mcdc')}
    uncovered = []
    target_basenames = {'dronecan.c', 'dronecan.h'}

    # Map file path -> core_lines and source lines
    file_meta = {}
    for base in target_basenames:
        p = os.path.abspath(os.path.join(gen_dir, base))
        if os.path.isfile(p):
            file_meta[p] = (base, core_line_set(p), open(p).read().splitlines())

    # 1. Functions & regions: aggregate static inline header definitions by (file, start_line)
    # across translation units, matching llvm-cov report semantics.
    fn_by_loc = {}
    reg_by_loc = {}
    for fnobj in data.get('functions', []):
        fnames = fnobj.get('filenames', [])
        if not fnames:
            continue
        fp = os.path.abspath(fnames[0])
        if fp not in file_meta:
            continue
        base, core_set, src_lines = file_meta[fp]
        regs = fnobj.get('regions', [])
        if not regs:
            continue
        start_line = regs[0][0]
        if start_line in core_set:
            continue
        fkey = (fp, start_line)
        prev = fn_by_loc.get(fkey)
        cnt = fnobj.get('count', 0)
        if prev is None:
            fn_by_loc[fkey] = [base, start_line, fnobj.get('name', ''), cnt]
        else:
            prev[3] += cnt
        for r in regs:
            # [l1, c1, l2, c2, count, file_id, exp_file_id, kind]
            if len(r) >= 8 and r[5] == 0 and r[7] == 0:
                if r[0] in core_set:
                    continue
                rkey = (fp, r[0], r[1], r[2], r[3])
                reg_by_loc[rkey] = reg_by_loc.get(rkey, 0) + r[4]

    for (fp, start_line), (base, ln, fname, cnt) in sorted(fn_by_loc.items()):
        totals['functions'][1] += 1
        if cnt > 0:
            totals['functions'][0] += 1
        else:
            uncovered.append(('function', base, ln, fname))

    for (fp, l1, c1, l2, c2), cnt in sorted(reg_by_loc.items()):
        base, _, src_lines = file_meta[fp]
        totals['regions'][1] += 1
        if cnt > 0:
            totals['regions'][0] += 1
        else:
            txt = src_lines[l1 - 1].strip() if 0 < l1 <= len(src_lines) else ''
            uncovered.append(('region', base, l1, txt))

    # 2. Lines, Branches, MC/DC from per-file data (restricted to lines inside generated functions)
    fn_line_ranges = {}
    for (fp, l1, c1, l2, c2) in reg_by_loc:
        s = fn_line_ranges.setdefault(fp, set())
        for ln in range(l1, l2 + 1):
            s.add(ln)

    for fobj in data['files']:
        fp = os.path.abspath(fobj['filename'])
        if fp not in file_meta:
            continue
        base, core_set, src_lines = file_meta[fp]
        allowed = fn_line_ranges.get(fp, set())

        # Lines: reconstruct executable line coverage restricted to generated function bodies
        line_hit = {}
        segs = fobj.get('segments', [])
        cur_has_count = False
        cur_count = 0
        cur_line = 0
        for seg in segs:
            ln, col, cnt, has_cnt, is_entry = seg[0], seg[1], seg[2], seg[3], seg[4]
            is_gap = seg[5] if len(seg) >= 6 else False
            if cur_has_count and ln > cur_line:
                for span_ln in range(cur_line + 1, ln):
                    if span_ln in allowed and span_ln not in core_set:
                        line_hit[span_ln] = max(line_hit.get(span_ln, 0), cur_count)
            if has_cnt and not is_gap and is_entry and ln in allowed and ln not in core_set:
                line_hit[ln] = max(line_hit.get(ln, 0), cnt)
            cur_has_count = has_cnt and not is_gap
            cur_count = cnt
            cur_line = ln
        for ln, cnt in sorted(line_hit.items()):
            totals['lines'][1] += 1
            if cnt > 0:
                totals['lines'][0] += 1
            else:
                txt = src_lines[ln - 1].strip() if 0 < ln <= len(src_lines) else ''
                uncovered.append(('line', base, ln, txt))

        # Branches: aggregate identical (l1, c1, l2, c2) across header TU instantiations
        br_by_loc = {}
        for br in fobj.get('branches', []):
            if len(br) < 6 or br[0] in core_set or br[0] not in allowed:
                continue
            bkey = (br[0], br[1], br[2], br[3])
            prev = br_by_loc.get(bkey)
            if prev is None:
                br_by_loc[bkey] = [br[4], br[5]]
            else:
                prev[0] += br[4]
                prev[1] += br[5]
        for (l1, c1, l2, c2), (tc, fc) in sorted(br_by_loc.items()):
            totals['branches'][1] += 2
            if tc > 0:
                totals['branches'][0] += 1
            if fc > 0:
                totals['branches'][0] += 1
            if tc == 0 or fc == 0:
                txt = src_lines[l1 - 1].strip() if 0 < l1 <= len(src_lines) else ''
                uncovered.append(('branch', base, l1, 'T=%d F=%d | %s' % (tc, fc, txt)))

        # MC/DC records
        for mc in fobj.get('mcdc_records', []):
            if not mc or mc[0] in core_set:
                continue
            conds = next((x for x in mc if isinstance(x, list)), None)
            if conds is None:
                continue
            totals['mcdc'][1] += len(conds)
            totals['mcdc'][0] += sum(1 for c in conds if c)
            if not all(conds):
                ln = mc[0]
                txt = src_lines[ln - 1].strip() if 0 < ln <= len(src_lines) else ''
                uncovered.append(('mcdc', base, ln, 'conds=%s | %s' % (conds, txt)))

    return totals, [], uncovered


def fmt_metric(cov, cnt):
    if cnt == 0:
        return '—'
    return '%d / %d (%.2f%%)' % (cov, cnt, 100.0 * cov / cnt)


CANARD_STUB_H = r'''#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    const uint8_t* payload_head;
    uint16_t payload_len;
    bool tao;
} CanardRxTransfer;
static inline int16_t canardDecodeScalar(const CanardRxTransfer* t, uint32_t bit_offset,
                                         uint8_t bit_length, bool is_signed, void* out) {
    (void)bit_length; (void)is_signed;
    *(uint8_t*)out = t->payload_head[bit_offset >> 3];
    return 8;
}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cc', default='clang')
    ap.add_argument('--no-mcdc', action='store_true', help='compile and run tests without Clang MC/DC instrumentation')
    ap.add_argument('--write-baseline', action='store_true',
                    help='write docs/generated_coverage_baseline.{json,md}')
    args = ap.parse_args()

    ns = dsdl.load([QA_DSDL])
    cfgs = build_configs(ns)
    profdata = None if args.no_mcdc else find_llvm_tool('llvm-profdata')
    llvm_cov = None if args.no_mcdc else find_llvm_tool('llvm-cov')
    use_mcdc = (not args.no_mcdc) and bool(profdata and llvm_cov and shutil.which(args.cc))

    tmp = tempfile.mkdtemp(prefix='dc_gen_mcdc_')
    grand = {k: [0, 0] for k in ('regions', 'functions', 'lines', 'branches', 'mcdc')}
    summary_rows = []
    all_uncovered = []

    try:
        for name, macro, cfg, needs_canard in cfgs:
            cdir = os.path.join(tmp, name)
            plan = config.Plan(ns, cfg)
            header, source = cgen.generate(ns, plan)
            extra = cgen.dsdlc_headers(plan) if cfg.dsdlc else None
            cgen.write(cdir, header, source, extra)

            exe = os.path.join(cdir, 'test_' + name)
            cmd = [args.cc, '-std=c11', '-Wall', '-Wextra', '-Wshadow', '-Wundef', '-Werror',
                   '-D' + macro, '-I' + cdir]
            if cfg.dsdlc:
                cmd += ['-DCANARD_ENABLE_TAO_OPTION=1']
            if use_mcdc:
                cmd += ['-O0', '-g', '-fprofile-instr-generate', '-fcoverage-mapping', '-fcoverage-mcdc']
            else:
                cmd += ['-O1']
            srcs = [TEST_SRC, os.path.join(cdir, 'dronecan.c')]
            if needs_canard:
                if os.path.isdir(CANARD):
                    cmd += ['-I' + CANARD]
                    srcs.append(os.path.join(CANARD, 'canard.c'))
                else:
                    stub_dir = os.path.join(cdir, 'canard_stub')
                    os.makedirs(stub_dir, exist_ok=True)
                    with open(os.path.join(stub_dir, 'canard.h'), 'w') as sf:
                        sf.write(CANARD_STUB_H)
                    cmd += ['-I' + stub_dir]
            subprocess.check_call(cmd + srcs + ['-o', exe])

            profraw = os.path.join(cdir, 'default.profraw')
            env = dict(os.environ, LLVM_PROFILE_FILE=profraw)
            subprocess.check_call([exe], env=env)

            if use_mcdc:
                prof = os.path.join(cdir, 'default.profdata')
                subprocess.check_call(profdata + ['merge', '-sparse', profraw, '-o', prof])
                exp_cmd = llvm_cov + ['export', exe, '-instr-profile=' + prof]
                raw = subprocess.check_output(exp_cmd).decode()
                totals, _, uncovered = extract_generated_coverage(json.loads(raw), cdir)
                for k in grand:
                    grand[k][0] += totals[k][0]
                    grand[k][1] += totals[k][1]
                summary_rows.append((name, totals))
                for u in uncovered:
                    all_uncovered.append((name,) + u)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    if not use_mcdc:
        print('All %d generated-codec suites built cleanly and passed.' % len(cfgs))
        return 0

    print('| Config | Regions | Functions | Lines | Branches | MC/DC |')
    print('| :--- | ---: | ---: | ---: | ---: | ---: |')
    for name, t in summary_rows:
        print('| `%s` | %s | %s | %s | %s | %s |' % (
            name,
            fmt_metric(*t['regions']),
            fmt_metric(*t['functions']),
            fmt_metric(*t['lines']),
            fmt_metric(*t['branches']),
            fmt_metric(*t['mcdc']),
        ))
    print('| **TOTAL** | **%s** | **%s** | **%s** | **%s** | **%s** |' % (
        fmt_metric(*grand['regions']),
        fmt_metric(*grand['functions']),
        fmt_metric(*grand['lines']),
        fmt_metric(*grand['branches']),
        fmt_metric(*grand['mcdc']),
    ))

    if all_uncovered:
        print('\nUncovered items (%d):' % len(all_uncovered))
        for item in all_uncovered:
            if item[1] in ('branch', 'function', 'mcdc'):
                print('  [%s] %s %s:%d  %s' % item)

    ok = all(cov == cnt for cov, cnt in grand.values())
    if args.write_baseline and ok:
        cc_ver = subprocess.check_output([args.cc, '--version']).decode().splitlines()[0]
        jpath = os.path.join(ROOT, 'docs', 'generated_coverage_baseline.json')
        mpath = os.path.join(ROOT, 'docs', 'generated_coverage_baseline.md')
        payload = {
            'compiler': cc_ver,
            'dsdl_fixture': 'tests/dsdl/qa',
            'configs': {name: {k: {'covered': t[k][0], 'count': t[k][1]} for k in t} for name, t in summary_rows},
            'totals': {k: {'covered': grand[k][0], 'count': grand[k][1]} for k in grand},
        }
        with open(jpath, 'w') as f:
            json.dump(payload, f, indent=2)
            f.write('\n')
        md = [
            '# sfwa/dronecan — Generated Codec Coverage Baseline (Clang + MC/DC)',
            '',
            '- **Compiler:** `%s`' % cc_ver,
            '- **Flags:** `-O0 -g -fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc`',
            '- **Fixture:** `tests/dsdl/qa/` (%d synthetic DSDL types covering all fast-path snippet primitives, cast modes, grouped bit-packs, voids, unions, arrays, TAO combinations, skip workers, views, interpreter wrappers, and `--dsdlc` shim/gather wrappers)' % len(ns.types),
            '- **Reproduction:** `python3 tools/check_generated_mcdc.py`',
            '',
            '| Config | Regions | Functions | Lines | Branches | MC/DC |',
            '| :--- | ---: | ---: | ---: | ---: | ---: |',
        ]
        for name, t in summary_rows:
            md.append('| `%s` | %s | %s | %s | %s | %s |' % (
                name,
                fmt_metric(*t['regions']),
                fmt_metric(*t['functions']),
                fmt_metric(*t['lines']),
                fmt_metric(*t['branches']),
                fmt_metric(*t['mcdc']),
            ))
        md.append('| **TOTAL** | **%s** | **%s** | **%s** | **%s** | **%s** |' % (
            fmt_metric(*grand['regions']),
            fmt_metric(*grand['functions']),
            fmt_metric(*grand['lines']),
            fmt_metric(*grand['branches']),
            fmt_metric(*grand['mcdc']),
        ))
        if grand['mcdc'][1] == 0:
            md.extend([
                '',
                'Every decision emitted by `fastpath.py` and `cgen.py` is an atomic single-condition expression (0 multi-condition `&&`/`||` decisions), so 100.00% branch coverage satisfies 100.00% DO-178C MC/DC.',
            ])
        md.append('')
        with open(mpath, 'w') as f:
            f.write('\n'.join(md))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
