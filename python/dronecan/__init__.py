#
# Python DroneCAN package: pydronecan's API on sfwa-dronecan.  MIT licence.
#
# Original pydronecan: Copyright (C) 2014-2016 UAVCAN Development Team <uavcan.org>,
# authors Ben Dyer and Pavel Kirienko.
#
"""
Python DroneCAN package, compatible with pydronecan.

The API is pydronecan's (make_node, dronecan.uavcan.protocol.NodeStatus(...), add_handler,
request, driver.make_driver, the app modules, to_yaml).  Underneath, DSDL is parsed by
sfwa-dronecan's frontend, every encode and decode runs in its C interpreter, and transfers are
framed and reassembled by its C transport.  Python 3.8 or later.
"""
import os
import struct
import sys
import time
from logging import getLogger


class UAVCANException(Exception):
    pass


from .version import __version__  # noqa: E402
import dronecan.node as node  # noqa: E402
from dronecan.node import make_node  # noqa: E402
from dronecan.driver import make_driver  # noqa: E402
import dronecan.dsdl as dsdl  # noqa: E402
import dronecan.transport as transport  # noqa: E402
from dronecan.transport import get_dronecan_data_type, \
    get_active_union_field, switch_union_field, is_union, \
    get_constants, get_fields, \
    is_request, is_response  # noqa: E402
from dronecan.introspect import value_to_constant_name, to_yaml  # noqa: E402
from dronecan.utility import DroneCANSerial  # noqa: E402


TRANSFER_PRIORITY_LOWEST = 31
TRANSFER_PRIORITY_HIGHEST = 0

DEFAULT_NAMESPACES = ['uavcan', 'dronecan', 'ardupilot', 'com', 'cuav', 'mppt']

logger = getLogger(__name__)


class Module(object):
    pass


class Namespace(object):
    """Provides a nice object-based way to look up DroneCAN data types."""

    def __init__(self):
        self.__namespaces = set()

    def _path(self, attrpath):
        attr, _, subpath = attrpath.partition(".")
        if attr not in self.__dict__:
            self.__dict__[attr] = Namespace()
            self.__namespaces.add(attr)
        if subpath:
            return self.__dict__[attr]._path(subpath)
        return self.__dict__[attr]

    def _namespaces(self):
        return set(self.__namespaces)

    def _merge(self, other):
        """Add another namespace's types and namespaces, keeping those already here (sfwa-dronecan:
        a later load, of vendor types only say, adds to the exported namespaces)."""
        for name in other._namespaces():
            mine = self.__dict__.get(name)
            if isinstance(mine, Namespace):
                mine._merge(other.__dict__[name])
            else:
                self.__dict__[name] = other.__dict__[name]
                self.__namespaces.add(name)
        for name, value in other.__dict__.items():
            if not name.startswith('_') and name not in other._namespaces():
                self.__dict__[name] = value


MODULE = Module()
DATATYPES = {}
TYPENAMES = {}


def find_dsdl():
    """Directory holding the standard DSDL namespaces, or None."""
    env = os.environ.get('SFWA_DRONECAN_DSDL')
    if env and os.path.isdir(env):
        return env
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, 'dsdl_specs'),
        os.path.join(here, '..', '..', 'DSDL'),                    # an ArduPilot modules/DroneCAN checkout
        os.path.join(here, '..', '..', '..', '..', '..', 'DroneCAN', 'DSDL'),
        os.path.join(here, '..', '..', '..', '..', 'dsdl'),
        os.path.join(here, '..', '..', 'conformance', 'build', 'upstream', 'DSDL'),   # this repository
    ]
    for p in candidates:
        if os.path.isdir(os.path.join(p, 'uavcan')):
            return os.path.normpath(p)
    return None


def load_dsdl(*paths, **args):
    """
    Loads the DSDL files under the given directory/directories, and creates types for each of them
    in the current module's namespace.  Unless exclude_dist is true, the standard definitions are
    loaded first, then ~/uavcan_vendor_specific_types and ~/dronecan_vendor_specific_types.
    """
    global DATATYPES, TYPENAMES

    paths = list(paths)
    if not args.get("exclude_dist", None):
        dsdl_path = find_dsdl()
        if dsdl_path is None:
            raise UAVCANException('failed to find DSDL path (set SFWA_DRONECAN_DSDL)')
        paths = [os.path.join(dsdl_path, n) for n in DEFAULT_NAMESPACES
                 if os.path.isdir(os.path.join(dsdl_path, n))] + paths
        for vendor in ("uavcan_vendor_specific_types", "dronecan_vendor_specific_types"):
            custom_path = os.path.join(os.path.expanduser("~"), vendor)
            if os.path.isdir(custom_path):
                paths += [f for f in [os.path.join(custom_path, f) for f in sorted(os.listdir(custom_path))]
                          if os.path.isdir(f)]

    # A namespace also named by the caller (e.g. mppt, loaded by default here but not by
    # pydronecan) is parsed once.
    seen = set()
    paths = [p for p in paths if not (os.path.realpath(p) in seen or seen.add(os.path.realpath(p)))]

    root_namespace = Namespace()
    dtypes = dsdl.parse_namespaces(paths)

    # sfwa-dronecan: a data type ID that an earlier load gave another type is taken over, as
    # pydronecan does (its own tests load a vendor type on 20000, an ardupilot ID, and vendors
    # often pick that range), but no longer silently: an additive load (exclude_dist) parses only
    # its own roots, so the parser cannot see the clash, and from here on that ID's traffic
    # decodes as the new type and the old type's handlers no longer see it.
    for dtype in dtypes:
        if dtype.default_dtid is not None:
            held = DATATYPES.get((dtype.default_dtid, dtype.kind))
            if held is not None and held.full_name != dtype.full_name:
                logger.warning('load_dsdl: %s takes data type ID %d from %s; that ID now decodes as %s',
                               dtype.full_name, dtype.default_dtid, held.full_name, dtype.full_name)

    # A type loaded again replaces its earlier definition, including the data type ID it held:
    # traffic on an ID it no longer has must not decode as the stale type (sfwa-dronecan).
    reloaded = {d.full_name for d in dtypes}
    for key in [k for k, v in DATATYPES.items() if v.full_name in reloaded]:
        del DATATYPES[key]

    for dtype in dtypes:
        namespace, _, typename = dtype.full_name.rpartition(".")
        root_namespace._path(namespace).__dict__[typename] = dtype
        TYPENAMES[dtype.full_name] = dtype

        if dtype.default_dtid is not None:
            DATATYPES[(dtype.default_dtid, dtype.kind)] = dtype
        dtype.base_crc = dsdl.crc16_from_bytes(struct.pack("<Q", dtype.get_data_type_signature()))

        def create_instance_closure(closure_type, _mode=None):
            def create_instance(*args, **kwargs):
                if _mode:
                    assert '_mode' not in kwargs, 'Mode cannot be supplied to service type instantiation helper'
                    kwargs['_mode'] = _mode
                return transport.CompoundValue(closure_type, *args, **kwargs)
            return create_instance

        dtype._instantiate = create_instance_closure(dtype)

        if dtype.kind == dtype.KIND_SERVICE:
            dtype.Request = create_instance_closure(dtype, _mode='request')
            dtype.Response = create_instance_closure(dtype, _mode='response')

    transport.set_shared_types(list(TYPENAMES.values()))

    # Each load adds to what earlier loads exported: a vendor-only load (exclude_dist) keeps the
    # standard namespaces. Types declared directly in a root namespace (uavcan.Timestamp, say)
    # are exported as well.
    for n in DEFAULT_NAMESPACES:
        if not isinstance(MODULE.__dict__.get(n), Namespace):
            MODULE.__dict__[n] = Namespace()
        if n in root_namespace._namespaces():
            MODULE.__dict__[n]._merge(root_namespace.__dict__[n])

    if not isinstance(MODULE.__dict__.get("thirdparty"), Namespace):
        MODULE.__dict__["thirdparty"] = Namespace()
    for ext_namespace in root_namespace._namespaces():
        if str(ext_namespace) != "uavcan":
            MODULE.thirdparty._path(str(ext_namespace))._merge(root_namespace.__dict__[ext_namespace])


__all__ = ["dsdl", "transport", "load_dsdl", "DATATYPES", "TYPENAMES"]


MODULE.__dict__ = globals()
MODULE._module = sys.modules[MODULE.__name__]
MODULE._pmodule = MODULE
sys.modules[MODULE.__name__] = MODULE


load_dsdl()


import dronecan.app as app  # noqa: E402,F401
