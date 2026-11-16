"""Bit-level helpers for authoring expected payloads by hand.

Vectors spell out every field of the expected encoding explicitly (including
whether a length field is present), so the only logic here is the scalar bit
layout from chapter 3, "Byte order and bit order":

  keep the low n bits of the value (two's complement if signed), lay them out
  as ceil(n/8) little-endian bytes, shift the last byte left by 8 - (n mod 8)
  when n is not a multiple of 8, then emit the first n bits of that byte
  sequence, most significant bit of each byte first.

The spec's own figure is checked in self_test().
"""

import struct


class BitWriter:
    def __init__(self):
        self.bits = []

    def scalar(self, n, value):
        """Append the low n bits of an integer using the chapter 3 layout."""
        v = value & ((1 << n) - 1)
        nbytes = (n + 7) // 8
        raw = bytearray(v.to_bytes(nbytes, 'little'))
        rem = n % 8
        if rem:
            raw[-1] = (raw[-1] << (8 - rem)) & 0xFF
        emitted = 0
        for b in raw:
            for i in range(7, -1, -1):
                if emitted == n:
                    break
                self.bits.append((b >> i) & 1)
                emitted += 1
        return self

    u = scalar

    def s(self, n, value):
        return self.scalar(n, value)

    def f16(self, raw_bits):
        return self.scalar(16, raw_bits)

    def f32(self, value):
        return self.scalar(32, struct.unpack('<I', struct.pack('<f', value))[0])

    def f32_raw(self, raw_bits):
        return self.scalar(32, raw_bits)

    def f64(self, value):
        return self.scalar(64, struct.unpack('<Q', struct.pack('<d', value))[0])

    def raw_bits(self, text):
        """Append literal bits such as '1011' (for deliberately malformed payloads)."""
        self.bits.extend(int(c) for c in text if c in '01')
        return self

    def bytes(self, pad_bit=0):
        out = bytearray()
        bits = list(self.bits)
        while len(bits) % 8:
            bits.append(pad_bit)
        for i in range(0, len(bits), 8):
            b = 0
            for bit in bits[i:i + 8]:
                b = (b << 1) | bit
            out.append(b)
        return bytes(out)

    def hex(self, pad_bit=0):
        return self.bytes(pad_bit).hex().upper()


def self_test():
    # Spec chapter 3 figure: 0xBEDA in 12 bits, -1 in 3, -5 in 4, -1 in 2, 0x88 in 4.
    w = BitWriter().u(12, 0xBEDA).s(3, -1).s(4, -5).s(2, -1).u(4, 0x88)
    assert w.hex() == 'DAEF7C00', w.hex()
    # Spec chapter 3 union example: tag 1 in 2 bits, then uint8 7.
    assert BitWriter().u(2, 1).u(8, 7).hex() == '41C0'


self_test()
