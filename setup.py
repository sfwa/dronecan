"""Build steps pyproject.toml cannot express: bundle the C core and the standard DSDL into the
packages, and compile the native library into the wheel (so it is platform-specific).

The DSDL comes from $SFWA_DRONECAN_DSDL, else conformance/build/upstream/DSDL (fetched by
conformance/run.py).  Set SFWA_DRONECAN_NO_NATIVE=1 for a source-only build that compiles the
library on first use instead.
"""
import os
import shutil
import sys

from setuptools import setup
from setuptools.command.build_py import build_py

ROOT = os.path.dirname(os.path.abspath(__file__))
NAMESPACES = ['uavcan', 'dronecan', 'ardupilot', 'com', 'cuav']


class BuildPy(build_py):
    def run(self):
        build_py.run(self)
        lib_root = self.build_lib
        core_src = os.path.join(ROOT, 'c', 'core')
        core_dst = os.path.join(lib_root, 'sfwa_dronecan', 'core')
        os.makedirs(core_dst, exist_ok=True)
        for name in os.listdir(core_src):
            if name.endswith(('.c', '.h')):
                shutil.copy2(os.path.join(core_src, name), core_dst)

        dsdl = os.environ.get('SFWA_DRONECAN_DSDL') or os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL')
        if os.path.isdir(os.path.join(dsdl, 'uavcan')):
            dst = os.path.join(lib_root, 'dronecan', 'dsdl_specs')
            for ns in NAMESPACES + ['mppt']:
                if os.path.isdir(os.path.join(dsdl, ns)):
                    shutil.copytree(os.path.join(dsdl, ns), os.path.join(dst, ns), dirs_exist_ok=True)
        else:
            print('warning: no DSDL found; set SFWA_DRONECAN_DSDL', file=sys.stderr)

        if not os.environ.get('SFWA_DRONECAN_NO_NATIVE'):
            if sys.platform == 'darwin' and 'ARCHFLAGS' not in os.environ:
                os.environ['ARCHFLAGS'] = '-arch arm64 -arch x86_64'      # matches the universal2 tag
            sys.path.insert(0, lib_root)
            from sfwa_dronecan.runtime import native
            out = os.path.join(lib_root, 'sfwa_dronecan', 'runtime', native.LIB_NAME + native.LIB_SUFFIX)
            native.build(out)


cmdclass = {'build_py': BuildPy}
try:
    from wheel.bdist_wheel import bdist_wheel

    class BdistWheel(bdist_wheel):
        def finalize_options(self):
            bdist_wheel.finalize_options(self)
            self.root_is_pure = bool(os.environ.get('SFWA_DRONECAN_NO_NATIVE'))

        def get_tag(self):
            python, abi, plat = bdist_wheel.get_tag(self)
            if not self.root_is_pure:
                python, abi = 'py3', 'none'      # ctypes: one binary for every Python version
            return python, abi, plat

    cmdclass['bdist_wheel'] = BdistWheel
except ImportError:
    pass

setup(cmdclass=cmdclass)
