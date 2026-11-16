"""Expected CAN frames for the transport vectors, built from spec chapters 4.1 and 4.4.

CAN FD padding follows the design doc's adopted rule 15 (zero padding before the
tail byte, padding included in the transfer CRC, non-final frames 64 bytes).
"""

FD_LENGTHS = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]


def crc16_ccitt_false(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


assert crc16_ccitt_false(b'123456789') == 0x29B1  # spec check value


def fd_round(n):
    for length in FD_LENGTHS:
        if length >= n:
            return length
    raise ValueError(n)


def can_id(kind, dtid, src, dst=None, prio=16, discriminator=0):
    if kind == 'message':
        if src == 0:
            return (prio << 24) | (discriminator << 10) | ((dtid & 3) << 8)
        return (prio << 24) | (dtid << 8) | src
    rnr = 1 if kind == 'request' else 0
    return (prio << 24) | (dtid << 16) | (rnr << 15) | (dst << 8) | (1 << 7) | src


def frames(payload, signature, tid, fd=False):
    """Split a transfer payload into (data bytes) per frame, tail bytes included."""
    max_data = 63 if fd else 7
    payload = bytes(payload)
    if len(payload) <= max_data:
        body = payload
        if fd:
            body += bytes(fd_round(len(body) + 1) - 1 - len(body))
        return [body + bytes([0xC0 | tid])]
    total = len(payload) + 2
    last = total % max_data or max_data
    pad = (fd_round(last + 1) - 1 - last) if fd else 0
    padded = payload + bytes(pad)
    crc = crc16_ccitt_false(signature.to_bytes(8, 'little') + padded)
    stream = bytes([crc & 0xFF, crc >> 8]) + padded
    out = []
    toggle = 0
    for i in range(0, len(stream), max_data):
        chunk = stream[i:i + max_data]
        sot = 0x80 if i == 0 else 0
        eot = 0x40 if i + max_data >= len(stream) else 0
        out.append(chunk + bytes([sot | eot | (toggle << 5) | tid]))
        toggle ^= 1
    return out
