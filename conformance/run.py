#!/usr/bin/env python3
"""Run the Phase 0 conformance suite end to end.

  python3 run.py            fetch, generate, build, run every harness, write results/ and REPORT.md
  python3 run.py --offline  same, but never touch the network (needs a previous run's build/)

Requirements: Python 3.9+, a C11 compiler (cc) and a C++11 compiler (c++).
The first run downloads the pinned upstream sources and installs empy and pexpect
(needed by dronecan_dsdlc) into build/venv.
"""

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BUILD = os.path.join(HERE, 'build')
UP = os.path.join(BUILD, 'upstream')
NATIVE = os.path.join(BUILD, 'native')
RESULTS = os.path.join(HERE, 'results')
sys.path.insert(0, os.path.join(HERE, 'lib'))

DSDL_NAMESPACES = ['uavcan', 'dronecan', 'ardupilot', 'com', 'cuav', 'mppt']
TEST_DSDL = [os.path.join(HERE, 'dsdl', 'root'), os.path.join(HERE, 'dsdl', 'conformance')]


def log(msg):
    print('==> ' + msg, flush=True)


def run(cmd, **kw):
    subprocess.check_call(cmd, **kw)


def dsdl_dirs():
    return [os.path.join(UP, 'DSDL', n) for n in DSDL_NAMESPACES] + TEST_DSDL


def setup(offline):
    if not offline:
        log('fetching pinned upstream sources')
        import fetch_upstream
        fetch_upstream.main()
    # libuavcan's pinned parser loads <libuavcan>/dsdl when imported; point it at the same DSDL.
    link = os.path.join(UP, 'libuavcan', 'dsdl')
    if os.path.isdir(link) and not os.path.islink(link) and not os.listdir(link):
        os.rmdir(link)
    if not os.path.exists(link):
        os.symlink(os.path.join('..', 'DSDL'), link)
    venv_py = os.path.join(BUILD, 'venv', 'bin', 'python')
    if not os.path.exists(venv_py):
        if offline:
            sys.exit('build/venv is missing; run once without --offline')
        log('creating build/venv with empy and pexpect for dronecan_dsdlc')
        run([sys.executable, '-m', 'venv', os.path.join(BUILD, 'venv')])
        run([venv_py, '-m', 'pip', 'install', '-q', 'empy', 'pexpect'])
    return venv_py


def generate(venv_py):
    log('writing vectors')
    run([sys.executable, os.path.join(HERE, 'make_vectors.py')])
    log('running dronecan_dsdlc')
    run([venv_py, os.path.join(UP, 'dronecan_dsdlc', 'dronecan_dsdlc.py'), '--output',
         os.path.join(BUILD, 'dsdlc_generated')] + dsdl_dirs(), stdout=subprocess.DEVNULL)
    log('running the libuavcan DSDL compiler')
    run([sys.executable, os.path.join(UP, 'libuavcan', 'libuavcan', 'dsdl_compiler', 'libuavcan_dsdlc'),
         '-O', os.path.join(BUILD, 'libuavcan_generated')] + dsdl_dirs())
    log('generating native harnesses')
    run([sys.executable, os.path.join(HERE, 'harness', 'gen_native.py'),
         os.path.join(HERE, 'vectors', 'serialization.json'), NATIVE] + dsdl_dirs())
    run([sys.executable, os.path.join(HERE, 'harness', 'gen_transport.py'),
         os.path.join(HERE, 'vectors', 'transport.json'), NATIVE])


def build_sfwa():
    """Generate the new library's amalgamation and build its harness (sanitizers where available)."""
    out = os.path.join(BUILD, 'sfwa')
    env = dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python'))
    log('generating sfwa-dronecan amalgamation')
    run([sys.executable, '-m', 'sfwa_dronecan', 'generate', '--names', '-o', out] + dsdl_dirs(), env=env)
    run([sys.executable, os.path.join(HERE, 'harness', 'gen_sfwa.py'),
         os.path.join(HERE, 'vectors', 'serialization.json'), os.path.join(out, 'sfwa_harness.c')] + dsdl_dirs())
    cc = os.environ.get('CC', 'cc')
    base = [cc, '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-I' + out, os.path.join(out, 'sfwa_harness.c'),
            os.path.join(out, 'dronecan.c'), '-o', os.path.join(NATIVE, 'sfwa_harness')]
    log('building sfwa-dronecan harness')
    try:
        run(base[:1] + ['-fsanitize=address,undefined'] + base[1:], stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError:
        run(base)
    # The transport, through the libcanard shim: the libcanard transport harness, unchanged,
    # built against the shim's canard.h with no libcanard sources.
    shim = os.path.join(BUILD, 'sfwa_shim')
    log('generating sfwa-dronecan with the libcanard shim')
    types = ['uavcan.protocol.NodeStatus', 'uavcan.protocol.debug.LogMessage', 'uavcan.protocol.GetNodeInfo',
             'uavcan.protocol.dynamic_node_id.Allocation', 'uavcan.protocol.RestartNode']
    run([sys.executable, '-m', 'sfwa_dronecan', 'generate', '--dsdlc', '--canard-shim', '-o', shim] +
        sum((['-t', t] for t in types), []) + [os.path.join(UP, 'DSDL', 'uavcan')], env=env)
    tbase = [cc, '-std=c11', '-O1', '-g', '-w', '-DCANARD_ENABLE_CANFD=1', '-I' + shim,
             os.path.join(NATIVE, 'canard_transport.c'), os.path.join(shim, 'dronecan.c'),
             '-o', os.path.join(NATIVE, 'sfwa_transport')]
    log('building the libcanard transport harness on the shim')
    try:
        run(tbase[:1] + ['-fsanitize=address,undefined'] + tbase[1:], stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError:
        run(tbase)


def build():
    cc = os.environ.get('CC', 'cc')
    cxx = os.environ.get('CXX', 'c++')
    canard = os.path.join(UP, 'libcanard')
    dsdlc = os.path.join(BUILD, 'dsdlc_generated')
    lu = os.path.join(UP, 'libuavcan', 'libuavcan')
    lu_src = sorted(os.path.join(d, f) for d, _, fs in os.walk(os.path.join(lu, 'src')) for f in fs
                    if f.endswith('.cpp'))
    dsdlc_src = sorted(os.path.join(dsdlc, 'src', f) for f in os.listdir(os.path.join(dsdlc, 'src'))
                       if f.endswith('.c'))
    cflags = ['-std=c11', '-O1', '-w', '-DCANARD_ENABLE_CANFD=1']
    cxxflags = ['-std=c++11', '-O1', '-w', '-I' + os.path.join(lu, 'include'),
                '-I' + os.path.join(BUILD, 'libuavcan_generated')]
    log('building libcanard harnesses (CANARD_ENABLE_CANFD=1, which also enables the TAO option)')
    run([cc] + cflags + ['-I' + os.path.join(dsdlc, 'include'), '-I' + canard,
                         os.path.join(NATIVE, 'canard_harness.c'), os.path.join(canard, 'canard.c')] + dsdlc_src
        + ['-o', os.path.join(NATIVE, 'canard_harness')])
    run([cc] + cflags + ['-I' + canard, os.path.join(NATIVE, 'canard_transport.c'), os.path.join(canard, 'canard.c'),
                         '-o', os.path.join(NATIVE, 'canard_transport')])
    log('building libuavcan harnesses (transport with UAVCAN_SUPPORT_CANFD=1)')
    run([cxx] + cxxflags + [os.path.join(NATIVE, 'uavcan_harness.cpp')] + lu_src
        + ['-o', os.path.join(NATIVE, 'uavcan_harness')])
    run([cxx] + cxxflags + ['-DUAVCAN_SUPPORT_CANFD=1', os.path.join(NATIVE, 'uavcan_transport.cpp')] + lu_src
        + ['-o', os.path.join(NATIVE, 'uavcan_transport')])


def jsonl(path):
    out = []
    with open(path) as f:
        for line in f:
            if line.strip():
                out.append(json.loads(line))
    return out


def execute():
    import compare
    os.makedirs(RESULTS, exist_ok=True)
    ser = os.path.join(HERE, 'vectors', 'serialization.json')
    tra = os.path.join(HERE, 'vectors', 'transport.json')
    log('running pydronecan harnesses')
    py_ser = os.path.join(BUILD, 'pydronecan.serialization.json')
    py_tra = os.path.join(BUILD, 'pydronecan.transport.json')
    run([sys.executable, os.path.join(HERE, 'harness', 'pydronecan_harness.py'), os.path.join(UP, 'pydronecan'),
         ser, py_ser] + TEST_DSDL)
    run([sys.executable, os.path.join(HERE, 'harness', 'pydronecan_transport.py'), os.path.join(UP, 'pydronecan'),
         tra, py_tra])
    log('running pydronecan harnesses on sfwa-dronecan\'s Python package')
    sp_ser = os.path.join(BUILD, 'sfwa_python.serialization.json')
    sp_tra = os.path.join(BUILD, 'sfwa_python.transport.json')
    py_env = dict(os.environ, SFWA_DRONECAN_DSDL=os.path.join(UP, 'DSDL'))
    run([sys.executable, os.path.join(HERE, 'harness', 'pydronecan_harness.py'), os.path.join(ROOT, 'python'),
         ser, sp_ser] + TEST_DSDL, env=py_env)
    run([sys.executable, os.path.join(HERE, 'harness', 'compat_transport.py'), os.path.join(ROOT, 'python'),
         tra, sp_tra], env=py_env)
    log('running native harnesses')
    raw = {}
    for name in ('canard_harness', 'uavcan_harness', 'canard_transport', 'uavcan_transport', 'sfwa_harness',
                 'sfwa_transport'):
        path = os.path.join(BUILD, name + '.jsonl')
        with open(path, 'w') as f:
            run([os.path.join(NATIVE, name)], stdout=f)
        raw[name] = path

    def transport_from_jsonl(path):
        return {r['id']: r for r in jsonl(path)}

    with open(py_ser) as f:
        pyser = json.load(f)
    with open(py_tra) as f:
        pytra = json.load(f)['cases']
    results = {
        'pydronecan': {'serialization': pyser['cases'], 'signatures': pyser['signatures'], 'transport': pytra},
        'libcanard': dict(compare.load_jsonl(raw['canard_harness']),
                          transport=transport_from_jsonl(raw['canard_transport'])),
        'libuavcan': dict(compare.load_jsonl(raw['uavcan_harness']),
                          transport=transport_from_jsonl(raw['uavcan_transport'])),
    }
    for impl in ('libcanard', 'libuavcan'):
        results[impl]['serialization'] = results[impl].pop('cases')
    results.update(split_sfwa(compare.load_jsonl(raw['sfwa_harness']), transport_from_jsonl(raw['sfwa_transport'])))
    with open(sp_ser) as f:
        spser = json.load(f)
    with open(sp_tra) as f:
        results['sfwa_python'] = {'serialization': spser['cases'], 'signatures': spser['signatures'],
                                  'transport': json.load(f)['cases']}
    for impl, data in results.items():
        with open(os.path.join(RESULTS, impl + '.json'), 'w') as f:
            json.dump(data, f, indent=1, sort_keys=True)
            f.write('\n')
    return results


def split_sfwa(raw, transport):
    """Separate the struct-tier and value-list-tier results; turn value lists back into values.
    The transport is shared by every tier, so each column gets the same transport results."""
    sys.path.insert(0, os.path.join(ROOT, 'python'))
    from sfwa_dronecan import dsdl, values
    ns = dsdl.load(dsdl_dirs())
    with open(os.path.join(HERE, 'vectors', 'serialization.json')) as f:
        cases = {c['id']: c for c in json.load(f)['cases']}
    struct_res, value_res, fast_res, view_res = {}, {}, {}, {}
    for cid, ops in raw['cases'].items():
        struct_res[cid] = {op: r for op, r in ops.items() if op in ('encode', 'decode')}
        fast_res[cid] = {op.replace('_fast', ''): r for op, r in ops.items() if op in ('encode_fast', 'decode_fast')}
        if 'encode' in ops and ops['encode']['status'] == 'n/a':
            fast_res[cid]['encode'] = ops['encode']
        view_res[cid] = {'decode': ops['decode_view']} if 'decode_view' in ops else {}
        r = {}
        if 'encode_values' in ops:
            r['encode'] = ops['encode_values']
        if 'decode_values' in ops:
            d = dict(ops['decode_values'])
            if d['status'] == 'ok':
                c = cases[cid]
                d['value'] = values.from_values(ns.types[c['type']], c['part'], [tuple(v) for v in d.pop('values')])
            r['decode'] = d
        value_res[cid] = r
    return {'sfwa_struct': {'serialization': struct_res, 'signatures': raw['signatures'], 'transport': transport},
            'sfwa_values': {'serialization': value_res, 'signatures': raw['signatures'], 'transport': transport},
            'sfwa_fast': {'serialization': fast_res, 'signatures': raw['signatures'], 'transport': transport},
            'sfwa_view': {'serialization': view_res, 'signatures': raw['signatures'], 'transport': transport}}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--offline', action='store_true', help='do not fetch sources or install packages')
    args = ap.parse_args()
    os.makedirs(BUILD, exist_ok=True)
    venv_py = setup(args.offline)
    generate(venv_py)
    build()
    build_sfwa()
    results = execute()
    import report
    report.write(HERE, results, dsdl_dirs())
    log('wrote REPORT.md and results/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
