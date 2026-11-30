#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

from __future__ import division, absolute_import, print_function, unicode_literals
import os
from collections import defaultdict
from logging import getLogger
import dronecan
from dronecan import uavcan
import errno


logger = getLogger(__name__)


def _path_text(path):
    """A requested path for the log: never raises on bytes that are not UTF-8 (sfwa-dronecan;
    the request still gets its error response)."""
    return path.path.to_bytes().decode('utf-8', 'replace')


def _try_resolve_relative_path(search_in, rel_path):
    """The file a request names, confined to the lookup paths (sfwa-dronecan: requests are
    remote input, so absolute paths, '..' and symlinks out of a root are refused)."""
    rel = os.path.normpath(rel_path)
    if os.path.isabs(rel) or os.path.splitdrive(rel)[0] or rel == os.pardir or \
            rel.startswith(os.pardir + os.sep) or rel == os.curdir:
        return None
    rel_c = os.path.normcase(rel)
    for p in search_in:
        p = os.path.normcase(os.path.abspath(p))
        if os.path.isfile(p):
            # A lookup entry naming a file serves it to a request for its trailing path.
            if p == rel_c or p.endswith(os.sep + rel_c):
                return p
            continue
        root = os.path.realpath(p)
        candidate = os.path.realpath(os.path.join(p, rel))
        if os.path.commonpath([root, candidate]) == root and os.path.isfile(candidate):
            return candidate
    return None


# noinspection PyBroadException
class FileServer(object):
    def __init__(self, node, lookup_paths=None, path_map=None):
        if node.is_anonymous:
            raise dronecan.UAVCANException('File server cannot be launched on an anonymous node')

        self.lookup_paths = lookup_paths or []
        self.path_map = path_map

        self._path_hit_counters = defaultdict(int)
        self._handles = []

        def add_handler(datatype, callback):
            self._handles.append(node.add_handler(datatype, callback))

        add_handler(uavcan.protocol.file.GetInfo, self._get_info)
        add_handler(uavcan.protocol.file.Read, self._read)
        # TODO: support all file services

    def close(self):
        for x in self._handles:
            x.remove()

    @property
    def path_hit_counters(self):
        return dict(self._path_hit_counters)

    def _resolve_path(self, relative):
        rel_decoded = relative.path.decode()
        if self.path_map and rel_decoded in self.path_map:
            return self.path_map[rel_decoded]
        rel = rel_decoded.replace(chr(relative.SEPARATOR), os.path.sep)
        out = _try_resolve_relative_path(self.lookup_paths, rel)
        if not out:
            raise OSError(errno.ENOENT)

        self._path_hit_counters[out] += 1
        return out

    def _get_info(self, e):
        logger.debug("[#{0:03d}:uavcan.protocol.file.GetInfo] {1!r}"
                     .format(e.transfer.source_node_id, _path_text(e.request.path)))
        try:
            with open(self._resolve_path(e.request.path), "rb") as f:
                resp = uavcan.protocol.file.GetInfo.Response()
                resp.error.value = resp.error.OK
                resp.size = os.fstat(f.fileno()).st_size      # the size, without reading the file
                resp.entry_type.flags = resp.entry_type.FLAG_FILE | resp.entry_type.FLAG_READABLE
        except Exception:
            # TODO: Convert OSError codes to the error codes defined in DSDL
            logger.exception("[#{0:03d}:uavcan.protocol.file.GetInfo] error", exc_info=True)
            resp = uavcan.protocol.file.GetInfo.Response()
            resp.error.value = resp.error.UNKNOWN_ERROR

        return resp

    def _read(self, e):
        logger.debug("[#{0:03d}:uavcan.protocol.file.Read] {1!r} @ offset {2:d}"
                     .format(e.transfer.source_node_id, _path_text(e.request.path), e.request.offset))
        try:
            with open(self._resolve_path(e.request.path), "rb") as f:
                f.seek(e.request.offset)
                resp = uavcan.protocol.file.Read.Response()
                read_size = dronecan.get_dronecan_data_type(dronecan.get_fields(resp)['data']).max_size
                resp.data = bytearray(f.read(read_size))
                resp.error.value = resp.error.OK
        except Exception:
            logger.exception("[#{0:03d}:uavcan.protocol.file.Read] error")
            resp = uavcan.protocol.file.Read.Response()
            resp.error.value = resp.error.UNKNOWN_ERROR

        return resp
