"""Build steps pyproject.toml cannot express: bundle the C core and the standard DSDL into the
packages, and compile the native library into the wheel (so it is platform-specific).

The DSDL comes from $SFWA_DRONECAN_DSDL, an sdist's bundled dsdl_specs/, or
conformance/build/upstream/DSDL (fetched by conformance/run.py); without it the build fails
rather than produce a package that cannot import.  An sdist carries the C core and the DSDL.
Set SFWA_DRONECAN_NO_NATIVE=1 for a source-only build that compiles the library on first use.
"""
import os
import shutil
import sys

from setuptools import Distribution, setup
from setuptools.command.build_py import build_py
from setuptools.command.sdist import sdist

ROOT = os.path.dirname(os.path.abspath(__file__))
NAMESPACES = ['uavcan', 'dronecan', 'ardupilot', 'com', 'cuav', 'mppt']
CORE = os.path.join(ROOT, 'c', 'core')


def find_dsdl():
    """The standard DSDL: $SFWA_DRONECAN_DSDL, an sdist's bundled copy, or the conformance fetch."""
    for d in (os.environ.get('SFWA_DRONECAN_DSDL'), os.path.join(ROOT, 'dsdl_specs'),
              os.path.join(ROOT, 'conformance', 'build', 'upstream', 'DSDL')):
        if d and os.path.isdir(os.path.join(d, 'uavcan')):
            return d
    sys.exit('error: the standard DSDL was not found, and the package cannot work without it.\n'
             'Run "python3 conformance/run.py" once (it fetches the pinned DSDL repository), or set\n'
             'SFWA_DRONECAN_DSDL to a checkout of https://github.com/sfwa/DroneCAN-DSDL.')


def copy_dsdl(dst):
    src = find_dsdl()
    for ns in NAMESPACES:
        if os.path.isdir(os.path.join(src, ns)):
            shutil.copytree(os.path.join(src, ns), os.path.join(dst, ns), dirs_exist_ok=True)


class BuildPy(build_py):
    def run(self):
        build_py.run(self)
        lib_root = self.build_lib
        core_dst = os.path.join(lib_root, 'sfwa_dronecan', 'core')
        os.makedirs(core_dst, exist_ok=True)
        for name in os.listdir(CORE):
            if name.endswith(('.c', '.h')):
                shutil.copy2(os.path.join(CORE, name), core_dst)
        copy_dsdl(os.path.join(lib_root, 'dronecan', 'dsdl_specs'))

        if not os.environ.get('SFWA_DRONECAN_NO_NATIVE'):
            if sys.platform == 'darwin' and 'ARCHFLAGS' not in os.environ:
                os.environ['ARCHFLAGS'] = '-arch arm64 -arch x86_64'      # matches the universal2 tag
            prev_dont_write = sys.dont_write_bytecode
            sys.dont_write_bytecode = True
            try:
                sys.path.insert(0, lib_root)
                from sfwa_dronecan.runtime import native
                out = os.path.join(lib_root, 'sfwa_dronecan', 'runtime', native.LIB_NAME + native.LIB_SUFFIX)
                native.build(out)
            finally:
                sys.dont_write_bytecode = prev_dont_write


class Sdist(sdist):
    """The C core and the standard DSDL live outside the Python packages: put both in the
    source archive so a wheel can be built from it."""

    def make_release_tree(self, base_dir, files):
        sdist.make_release_tree(self, base_dir, files)
        shutil.copytree(CORE, os.path.join(base_dir, 'c', 'core'), dirs_exist_ok=True)
        copy_dsdl(os.path.join(base_dir, 'dsdl_specs'))


cmdclass = {'build_py': BuildPy, 'sdist': Sdist}
try:
    from setuptools.command.bdist_wheel import bdist_wheel
except ImportError:
    try:
        from wheel.bdist_wheel import bdist_wheel
    except ImportError:
        bdist_wheel = None

if bdist_wheel is not None:
    class BdistWheel(bdist_wheel):
        def finalize_options(self):
            bdist_wheel.finalize_options(self)
            self.root_is_pure = bool(os.environ.get('SFWA_DRONECAN_NO_NATIVE'))

        def get_tag(self):
            python, abi, plat = bdist_wheel.get_tag(self)
            if not self.root_is_pure:
                python, abi = 'py3', 'none'      # ctypes: one binary for every Python version
                if sys.platform == 'darwin' and not getattr(self, 'plat_name_supplied', False):
                    arch = os.environ.get('ARCHFLAGS', '')
                    if 'arm64' in arch and 'x86_64' in arch:
                        parts = plat.split('_')
                        if len(parts) >= 4 and parts[0] == 'macosx':
                            plat = '_'.join(parts[:3] + ['universal2'])
            return python, abi, plat

    cmdclass['bdist_wheel'] = BdistWheel

class BinaryDistribution(Distribution):
    """Mark wheels bundling the compiled native library as platlib (required by auditwheel)."""

    def has_ext_modules(self):
        return not os.environ.get('SFWA_DRONECAN_NO_NATIVE')


setup(cmdclass=cmdclass, distclass=BinaryDistribution)
