#
# pydronecan-compatible DSDL signature (CRC-64-WE).  MIT licence.
#
from sfwa_dronecan.dsdl import crc64we


class Signature:
    """The DSDL signature hash: CRC-64-WE, optionally extending a previous value."""
    MASK64 = 0xFFFFFFFFFFFFFFFF
    POLY = 0x42F0E1EBA9EA3693

    def __init__(self, extend_from=None):
        self._value = None if extend_from is None else int(extend_from) & self.MASK64

    def add(self, data_bytes):
        if isinstance(data_bytes, str):
            data_bytes = data_bytes.encode('latin-1')
        data_bytes = bytes(bytearray(data_bytes))
        self._value = crc64we(data_bytes) if self._value is None else crc64we(data_bytes, self._value)

    def get_value(self):
        return crc64we(b'') if self._value is None else self._value


def compute_signature(data):
    s = Signature()
    s.add(data)
    return s.get_value()
