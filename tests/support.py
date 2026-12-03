"""Helpers shared by the test modules: paths, generating and compiling C, and Python nodes on a virtual bus."""

import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, HERE)
os.environ.setdefault('SFWA_DRONECAN_CACHE', os.path.join(tempfile.gettempdir(), 'sfwa_dronecan_test_cache'))

from sfwa_dronecan import cgen, config, dsdl  # noqa: E402

UAVCAN = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL', 'uavcan')
CC = os.environ.get('CC', 'cc')
WARN = ['-std=c11', '-Wall', '-Wextra', '-Werror']


def generate(tmp, types, dirs=None, **kw):
    """Generate dronecan.h and dronecan.c into tmp for {type name: spec}; returns the header."""
    ns = dsdl.load(dirs or [UAVCAN])
    cfg = config.Config(kw.pop('profile', 'full'), kw.pop('frame', 'classic'), False,
                        {n: config.parse_spec(s) for n, s in types.items()}, kw.pop('codecs', None), **kw)
    header, source = cgen.generate(ns, config.Plan(ns, cfg))
    cgen.write(tmp, header, source)
    return header


def run_c(tmp, program, extra=()):
    """Compile program with the generated code in tmp, run it and return what it printed."""
    src = os.path.join(tmp, 't.c')
    with open(src, 'w') as f:
        f.write(program)
    exe = os.path.join(tmp, 't')
    subprocess.check_call([CC] + WARN + list(extra) + ['-I' + tmp, src, os.path.join(tmp, 'dronecan.c'), '-o', exe])
    return subprocess.run([exe], capture_output=True, text=True, check=True).stdout


class VirtualBusMixin:
    """A virtual bus on a virtual clock, and node(node_id) for a Python node on it."""

    def setUp(self):
        import dronecan
        from dronecan.node import Node
        from sfwa_dronecan.vbus import VirtualBus, VirtualClock
        self.dronecan, self.Node = dronecan, Node
        self.clock = VirtualClock()
        self.bus = VirtualBus(self.clock)

    def node(self, node_id=None, **kw):
        return self.Node(self.bus.attach(), node_id=node_id, clock=self.clock, **kw)
