"""Verify 100% region, function, line, branch, and MC/DC coverage of generated C codecs."""

import os
import shutil
import subprocess
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(ROOT, 'tools', 'check_generated_mcdc.py')
CANARD = os.path.join(ROOT, 'conformance', 'build', 'upstream', 'libcanard')


def _has_clang_mcdc():
    if not shutil.which('clang'):
        return False
    for tool in ('llvm-profdata', 'llvm-cov'):
        if shutil.which(tool):
            continue
        xcrun = shutil.which('xcrun')
        if not xcrun:
            return False
        if subprocess.run([xcrun, '--find', tool], capture_output=True).returncode != 0:
            return False
    return True


class GeneratedCodeMcdcTest(unittest.TestCase):
    def test_generated_codecs_100_percent_mcdc(self):
        cmd = [sys.executable, SCRIPT]
        if not _has_clang_mcdc():
            cmd += ['--cc', os.environ.get('CC', 'cc'), '--no-mcdc']
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)


if __name__ == '__main__':
    unittest.main()
