"""Load the C core as a shared library through ctypes.

The library is the full core (interpreter, value-list tier, transport) plus binding.c's small
glue API.  A wheel ships it prebuilt next to this module; otherwise it is compiled once with
the system C compiler ($CC; else on Windows cl.exe, or Visual Studio as setuptools finds it; else
cc/gcc/clang) into a per-user cache keyed by the source hash.
$SFWA_DRONECAN_LIB names a library to load instead.
"""
import ctypes
import hashlib
import os
import platform
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
LIB_NAME = 'sfwa_dronecan_native'
ABI_VERSION = 1

if sys.platform == 'darwin':
    LIB_SUFFIX = '.dylib'
elif sys.platform == 'win32':
    LIB_SUFFIX = '.dll'
else:
    LIB_SUFFIX = '.so'

_lock = threading.Lock()
_lib = None


class NativeError(RuntimeError):
    pass


class Value(ctypes.Structure):
    """dc_value_t"""

    class _V(ctypes.Union):
        _fields_ = [('u', ctypes.c_uint64), ('i', ctypes.c_int64), ('f', ctypes.c_double)]

    _fields_ = [('kind', ctypes.c_uint8), ('v', _V)]


ACCEPT_FN = ctypes.CFUNCTYPE(ctypes.c_int32, ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint8)
DELIVER_FN = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint32, ctypes.c_uint16,
                              ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8,
                              ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint64)


def core_dir():
    """Directory holding dronecan_core.h and the core .c files."""
    from .. import cgen
    return cgen.core_dir()


def _sources():
    core = core_dir()
    names = ['dronecan_core.h', 'dc_internal.h', 'dc_bits.c', 'dc_schema.c', 'dc_float16.c', 'dc_interp.c', 'dc_node.c']
    files = [os.path.join(core, n) for n in names] + [os.path.join(HERE, 'binding.c')]
    return core, files


def _source_hash(files):
    h = hashlib.sha256()
    for f in files:
        with open(f, 'rb') as fh:
            h.update(os.path.basename(f).encode() + b'\0' + fh.read())
    # The target as well as the sources: native and Rosetta Python on one Mac, or machines sharing a
    # home directory, must not load each other's builds.
    target = (sys.platform, platform.machine(), str(struct.calcsize('P') * 8),
              os.environ.get('ARCHFLAGS', ''), os.environ.get('CC', ''))
    h.update('\0'.join(target).encode())
    return h.hexdigest()[:16]


def _cache_dir():
    base = os.environ.get('SFWA_DRONECAN_CACHE')
    if not base:
        if sys.platform == 'win32':
            base = os.path.join(os.environ.get('LOCALAPPDATA', os.path.expanduser('~')), 'sfwa_dronecan', 'cache')
        else:
            base = os.path.join(os.environ.get('XDG_CACHE_HOME', os.path.expanduser('~/.cache')), 'sfwa_dronecan')
    return base


def split_command(text):
    """A command line such as $CC, with shell quoting: a quoted path with spaces is one word.
    On Windows backslashes are path separators, not escapes, and quotes around a word go."""
    if sys.platform != 'win32':
        return shlex.split(text)
    words = shlex.split(text, posix=False)
    return [w[1:-1] if len(w) >= 2 and w[0] == w[-1] and w[0] in '"\'' else w for w in words]


def _is_msvc(cmd):
    """cl.exe, or clang-cl, which takes its options."""
    return os.path.splitext(os.path.basename(cmd[0]).lower())[0] in ('cl', 'clang-cl')


def _setuptools_msvc():
    """An initialised MSVC compiler object from setuptools (which finds Visual Studio the way pip
    builds do, without a developer prompt), or None."""
    try:
        try:
            from setuptools._distutils.ccompiler import new_compiler
        except ImportError:
            from distutils.ccompiler import new_compiler
        c = new_compiler(compiler='msvc')
        c.initialize()
        return c
    except Exception:
        return None


def _compiler():
    """The compiler command, or on Windows a setuptools MSVC compiler object."""
    cc = os.environ.get('CC')
    if cc:
        return split_command(cc)
    if sys.platform == 'win32':
        # The platform compiler first: Python on Windows is built with MSVC (sfwa-dronecan).
        path = shutil.which('cl')
        if path:
            return [path]
        msvc = _setuptools_msvc()
        if msvc is not None:
            return msvc
    for name in ('cc', 'gcc', 'clang'):
        path = shutil.which(name)
        if path:
            return [path]
    raise NativeError('no C compiler found: set $CC, install Visual Studio (Windows) or a C compiler, '
                      'or install a wheel with the prebuilt library')


def build(out_path):
    """Compile the library to out_path."""
    core, _ = _sources()
    src = os.path.join(HERE, 'binding.c')
    cc = _compiler()
    if not isinstance(cc, list):
        return _build_setuptools(cc, core, src, out_path)
    if _is_msvc(cc):
        return _build_msvc(cc, core, src, out_path)
    arch = os.environ.get('ARCHFLAGS', '').split()      # e.g. "-arch arm64 -arch x86_64" for universal2
    cmd = cc + arch + ['-std=c11', '-O2', '-shared', '-fPIC', '-fvisibility=hidden', '-I', core, src, '-o',
                       out_path]
    if sys.platform == 'win32':
        cmd = cc + ['-std=c11', '-O2', '-shared', '-I', core, src, '-o', out_path]
    _run(cmd)
    return out_path


def _run(cmd, cwd=None):
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, cwd=cwd)
    if r.returncode != 0:
        raise NativeError('building the C core failed:\n%s\n%s' % (' '.join(cmd), r.stdout.decode(errors='replace')))


def _build_msvc(cc, core, src, out_path):
    """cl.exe (or clang-cl) from a developer prompt or $CC: a DLL, with the object, import library and
    export file left in a scratch directory."""
    tmp = tempfile.mkdtemp(prefix='dc_native_')
    try:
        dll = os.path.join(tmp, LIB_NAME + '.dll')
        _run(cc + ['/nologo', '/std:c11', '/O2', '/LD', '/I', core, src, '/Fe' + dll], cwd=tmp)
        shutil.copyfile(dll, out_path)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return out_path


def _build_setuptools(compiler, core, src, out_path):
    """Visual Studio found by setuptools (its environment and paths), as a pip build finds it."""
    tmp = tempfile.mkdtemp(prefix='dc_native_')
    try:
        objs = compiler.compile([src], output_dir=tmp, include_dirs=[core], extra_preargs=['/std:c11'])
        dll = os.path.join(tmp, LIB_NAME + '.dll')
        compiler.link_shared_object(objs, dll, build_temp=tmp)
        shutil.copyfile(dll, out_path)
    except Exception as ex:                  # distutils' CompileError, LinkError, ...
        raise NativeError('building the C core with Visual Studio failed: %s' % (ex,))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return out_path


def library_path():
    env = os.environ.get('SFWA_DRONECAN_LIB')
    if env:
        return env
    bundled = os.path.join(HERE, LIB_NAME + LIB_SUFFIX)
    if os.path.isfile(bundled):
        return bundled
    _, files = _sources()
    target = os.path.join(_cache_dir(), '%s-%s%s' % (LIB_NAME, _source_hash(files), LIB_SUFFIX))
    if not os.path.isfile(target):
        os.makedirs(os.path.dirname(target), exist_ok=True)
        fd, tmp = tempfile.mkstemp(suffix=LIB_SUFFIX, dir=os.path.dirname(target))
        os.close(fd)
        try:
            build(tmp)
            os.replace(tmp, target)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)
    return target


def _declare(lib):
    c = ctypes
    u8p = c.POINTER(c.c_uint8)
    sig = {
        'dcpy_abi_version': (c.c_int, []),
        'dcpy_schema_check': (c.c_int, [c.c_char_p, c.c_uint32]),
        'dcpy_encode': (c.c_int32, [c.c_char_p, c.c_uint32, c.c_uint16, c.c_int, c.POINTER(Value), c.c_uint32,
                                    u8p, c.c_uint32, c.c_int, c.POINTER(c.c_uint32)]),
        'dcpy_decode': (c.c_int32, [c.c_char_p, c.c_uint32, c.c_uint16, c.c_int, c.c_char_p, c.c_uint32,
                                    c.POINTER(Value), c.c_uint32, c.POINTER(c.c_uint32), c.c_int,
                                    c.POINTER(c.c_uint32)]),
        'dcpy_crc16': (c.c_uint16, [c.c_uint16, c.c_char_p, c.c_uint32]),
        'dcpy_node_new': (c.c_void_p, [c.c_uint8, c.c_int, c.c_uint8, c.c_uint16, c.c_uint16, c.c_uint16, c.c_int,
                                       ACCEPT_FN, DELIVER_FN, c.c_void_p]),
        'dcpy_node_free': (None, [c.c_void_p]),
        'dcpy_node_set_id': (None, [c.c_void_p, c.c_uint8]),
        'dcpy_node_tick': (None, [c.c_void_p, c.c_uint64]),
        'dcpy_rx': (c.c_int, [c.c_void_p, c.c_uint32, c.c_char_p, c.c_uint32, c.c_uint8, c.c_int, c.c_uint64]),
        'dcpy_send': (c.c_int32, [c.c_void_p, c.c_uint8, c.c_uint16, c.c_uint16, c.c_uint8, c.c_uint8, c.c_uint8,
                                  c.c_int, c.c_uint8, c.c_char_p, c.c_uint32, c.c_uint64, c.c_uint64]),
        'dcpy_tx_pop': (c.c_int, [c.c_void_p, c.c_uint8, c.c_uint64, c.POINTER(c.c_uint32), u8p, u8p, u8p]),
        'dcpy_node_stats': (None, [c.c_void_p, c.POINTER(c.c_uint32)]),
    }
    for name, (res, args) in sig.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args


def lib():
    """The loaded library (built on first use)."""
    global _lib
    if _lib is None:
        with _lock:
            if _lib is None:
                path = library_path()
                loaded = ctypes.CDLL(path)
                _declare(loaded)
                if loaded.dcpy_abi_version() != ABI_VERSION:
                    raise NativeError('%s has binding ABI %d, expected %d' % (path, loaded.dcpy_abi_version(),
                                                                             ABI_VERSION))
                _lib = loaded
    return _lib
