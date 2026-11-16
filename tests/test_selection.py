"""Size-based codec selection (python3 -m sfwa_dronecan select).  Needs arm-none-eabi-gcc."""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'python'))
sys.path.insert(0, HERE)

from sfwa_dronecan import config, dsdl, sizing  # noqa: E402
from test_roundtrip import STANDARD_DIRS  # noqa: E402

TOOLCHAIN = os.path.join(ROOT, '..', 'toolchains', 'arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi', 'bin')
GCC = shutil.which('arm-none-eabi-gcc', path=TOOLCHAIN) or shutil.which('arm-none-eabi-gcc')
M0 = '-Os -mcpu=cortex-m0 -mthumb'
SMALL = {'uavcan.protocol.NodeStatus': 'encode', 'uavcan.protocol.GetNodeInfo': 'request:decode,response:encode'}


@unittest.skipUnless(GCC, 'arm-none-eabi-gcc not found')
class Selection(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ns = dsdl.load(STANDARD_DIRS)

    def test_few_types_choose_generated_code(self):
        cfg = config.Config('full', 'classic', False, {k: config.parse_spec(v) for k, v in SMALL.items()})
        codecs, report = sizing.select(self.ns, cfg, GCC, cflags=M0)
        self.assertEqual(codecs, {}, report)

    def test_many_types_choose_the_interpreter(self):
        names = sorted(n for n, t in self.ns.types.items() if t.default_id is not None)
        cfg = config.Config('full', 'both', False, {n: config.parse_spec('both') for n in names})
        codecs, report = sizing.select(self.ns, cfg, GCC, cflags=M0)
        print('\n' + report, file=sys.stderr)
        self.assertEqual(codecs, {n: 'interpreter' for n in names}, report)

    def test_cli_writes_config_and_library(self):
        tmp = tempfile.mkdtemp()
        cfg_path, out = os.path.join(tmp, 'resolved.json'), os.path.join(tmp, 'out')
        args = [sys.executable, '-m', 'sfwa_dronecan', 'select', '--cc', GCC, '--cflags', M0, '-w', cfg_path, '-o', out]
        for k, v in SMALL.items():
            args += ['-t', '%s=%s' % (k, v)]
        subprocess.check_call(args + STANDARD_DIRS, env=dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python')),
                              stdout=subprocess.DEVNULL)
        with open(cfg_path) as f:
            data = json.load(f)
        self.assertIn('generated code', data['selection'])
        self.assertNotIn('codecs', data)
        with open(os.path.join(out, 'dronecan.h')) as f:
            self.assertIn('Size selection: arm-none-eabi-gcc -Os -mcpu=cortex-m0', f.read(1000))
        # The resolved file regenerates the same library.
        again = os.path.join(tmp, 'again')
        subprocess.check_call([sys.executable, '-m', 'sfwa_dronecan', 'generate', '-c', cfg_path, '-o', again]
                              + STANDARD_DIRS, env=dict(os.environ, PYTHONPATH=os.path.join(ROOT, 'python')),
                              stdout=subprocess.DEVNULL)
        for name in ('dronecan.h', 'dronecan.c'):
            with open(os.path.join(out, name)) as a, open(os.path.join(again, name)) as b:
                self.assertEqual(a.read(), b.read(), name)

    def test_bootloader_profile_rejected(self):
        cfg = config.Config('bootloader', 'classic', False, {'uavcan.protocol.NodeStatus': {'*': {'encode'}}})
        with self.assertRaises(sizing.SizingError):
            sizing.select(self.ns, cfg, GCC)


if __name__ == '__main__':
    unittest.main()
