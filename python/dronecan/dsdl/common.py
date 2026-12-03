#
# pydronecan-compatible DSDL helpers.  MIT licence.
#
import os
import struct

from dronecan import UAVCANException


class DsdlException(UAVCANException):
    """Raised on a parser failure.  `file` and `line` locate it when known."""

    def __init__(self, text, file=None, line=None):
        Exception.__init__(self, text)
        self.file = file
        self.line = line

    def __str__(self):
        if self.file and self.line:
            return '%s:%d: %s' % (pretty_filename(self.file), self.line, Exception.__str__(self))
        if self.file:
            return '%s: %s' % (pretty_filename(self.file), Exception.__str__(self))
        return Exception.__str__(self)


def pretty_filename(filename):
    """A human readable path to `filename`."""
    try:
        a = os.path.abspath(filename)
        r = os.path.relpath(filename)
    except ValueError:
        a = r = filename
    return a if '..' in r else r


def _as_bytes(data):
    if isinstance(data, str):
        return data.encode('latin-1')
    return bytes(bytearray(data))


def crc16_from_bytes(bytes, initial=0xFFFF):  # noqa: A002 (pydronecan's signature)
    """CRC-16-CCITT-FALSE, computed by the C core."""
    from sfwa_dronecan.runtime.codec import crc16
    return crc16(_as_bytes(bytes), initial & 0xFFFF)


def bytes_from_crc64(crc64):
    return bytes(struct.pack('<Q', crc64))
