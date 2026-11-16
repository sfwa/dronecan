"""Build tests/robustness.c with sanitizers against the full amalgamation and run it."""

import json
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "python"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from sfwa_dronecan import cgen, dsdl, schema  # noqa: E402
from test_roundtrip import DIRS  # noqa: E402

ITERATIONS = os.environ.get('DC_ROBUSTNESS_ITERATIONS', '200000')


class Robustness(unittest.TestCase):
    def test_random_payloads_and_blobs(self):
        tmp = tempfile.mkdtemp()
        ns = dsdl.load(DIRS)
        header, source = cgen.generate(ns, schema.select_types(ns), names=True)
        cgen.write(tmp, header, source)
        exe = os.path.join(tmp, 'robustness')
        cc = os.environ.get('CC', 'cc')
        cmd = [cc, '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
               '-fno-sanitize-recover=all', '-I' + tmp, os.path.join(ROOT, 'tests', 'robustness.c'),
               os.path.join(tmp, 'dronecan.c'), '-o', exe]
        subprocess.check_call(cmd)
        out = subprocess.run([exe, ITERATIONS], capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr[-2000:])
        stats = json.loads(out.stdout)
        print('\n%s' % stats, file=sys.stderr)
        self.assertGreater(stats['decoded'], 0)
        self.assertGreater(stats['blobs_rejected'], 0)
        # Half the mutated blobs get a recomputed hash; enough must pass the checker to be fuzzed.
        self.assertGreater(stats['blobs_accepted'], int(ITERATIONS) // 10 // 50)


if __name__ == '__main__':
    unittest.main()
