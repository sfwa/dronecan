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
    log('running native harnesses')
    raw = {}
    for name in ('canard_harness', 'uavcan_harness', 'canard_transport', 'uavcan_transport'):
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
    for impl, data in results.items():
        with open(os.path.join(RESULTS, impl + '.json'), 'w') as f:
            json.dump(data, f, indent=1, sort_keys=True)
            f.write('\n')
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--offline', action='store_true', help='do not fetch sources or install packages')
    args = ap.parse_args()
    os.makedirs(BUILD, exist_ok=True)
    venv_py = setup(args.offline)
    generate(venv_py)
    build()
    results = execute()
    import report
    report.write(HERE, results, dsdl_dirs())
    log('wrote REPORT.md and results/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
