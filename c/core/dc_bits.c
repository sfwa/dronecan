/*
 * Bit-level I/O, transfer CRC and byte helpers shared by the interpreter, generated code and
 * the transport.  MIT licence.
 */
#include "dronecan_core.h"

/* Chapter 3 layout: the value's bytes little-endian, the last partial byte holding the
 * remaining high bits, each byte's bits most significant first.  The 32-bit versions do the
 * work; 64-bit values are two 32-bit halves, since the layout goes a byte at a time from the
 * least significant end.  (On a Cortex-M0 every 64-bit shift is a library call.)
 *
 * Both go a value byte at a time through a 16-bit window over two buffer bytes, so an unaligned
 * field costs no more than an aligned one, and neither touches a byte the field does not reach. */
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-001, REQ-BOOT-HLR-001, REQ-BOOT-LLR-002, CON-CORE-001 */
void dc_wr_u32(uint8_t* b, int32_t bit, uint32_t v, unsigned n)
{
    if (n == 0U) {
        return;
    }
    uint8_t* p = &b[(uint32_t)bit >> 3];
    const unsigned off = (unsigned)((uint32_t)bit & 7U);
    uint32_t w = (off != 0U) ? ((uint32_t)*p << 8) : 0U;   /* bits 15..8 go to *p, 7..0 to the next byte */
    uint32_t val = v;
    unsigned rem = n;
    for (;;) {
        if (rem < 8U) {
            val <<= 8U - rem;
        }
        w |= ((val & 0xFFU) << 8) >> off;
        *p = (uint8_t)(w >> 8);
        if ((off + rem) <= 8U) {
            return;
        }
        p++;
        w <<= 8;
        if (rem <= 8U) {
            *p = (uint8_t)(w >> 8);
            return;
        }
        val >>= 8;
        rem -= 8U;
    }
}

/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-002 */
uint32_t dc_rd_u32(const uint8_t* b, int32_t bit, unsigned n)
{
    if (n == 0U) {
        return 0U;
    }
    const uint8_t* p = &b[(uint32_t)bit >> 3];
    const unsigned off = (unsigned)((uint32_t)bit & 7U);
    uint32_t next = *p;
    uint32_t v = 0U;
    unsigned shift = 0U;
    unsigned rem = n;
    for (;;) {
        uint32_t w = next << off;
        if ((off + rem) > 8U) {
            p++;
            next = *p;
            w |= (next << off) >> 8;
        }
        w &= 0xFFU;
        if (rem <= 8U) {
            return v | ((w >> (8U - rem)) << shift);
        }
        v |= w << shift;
        shift += 8U;
        rem -= 8U;
    }
}

/* Runs of whole bytes at any bit offset: arrays of 8-bit integers. */
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-001, CON-CORE-001 */
void dc_wr_bytes(uint8_t* b, int32_t bit, const uint8_t* src, size_t n)
{
    uint8_t* p = &b[(uint32_t)bit >> 3];
    const unsigned off = (unsigned)((uint32_t)bit & 7U);
    if (off == 0U) {
        dc_copy(p, src, n);
        return;
    }
    uint32_t w = (uint32_t)*p << 8;
    for (size_t i = 0U; i < n; i++) {
        w |= ((uint32_t)src[i] << 8) >> off;
        *p = (uint8_t)(w >> 8);
        p++;
        w <<= 8;
        *p = (uint8_t)(w >> 8);
    }
}

/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-002 */
void dc_rd_bytes(const uint8_t* b, int32_t bit, uint8_t* dst, size_t n)
{
    const uint8_t* p = &b[(uint32_t)bit >> 3];
    const unsigned off = (unsigned)((uint32_t)bit & 7U);
    if (off == 0U) {
        dc_copy(dst, p, n);
        return;
    }
    for (size_t i = 0U; i < n; i++) {
        const uint32_t w = (uint32_t)*p << 8;
        p++;
        dst[i] = (uint8_t)(((w | *p) << off) >> 8);
    }
}

#if DC_FEATURE_WIDE
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-003 */
void dc_wr(uint8_t* b, int32_t bit, dc_raw_t v, unsigned n)
{
    if (n <= 32U) {
        dc_wr_u32(b, bit, (uint32_t)v, n);
        return;
    }
    dc_wr_u32(b, bit, (uint32_t)v, 32U);
    dc_wr_u32(b, bit + 32, (uint32_t)(v >> 32), n - 32U);
}

dc_raw_t dc_rd(const uint8_t* b, int32_t bit, unsigned n)
{
    if (n <= 32U) {
        return dc_rd_u32(b, bit, n);
    }
    return (dc_raw_t)dc_rd_u32(b, bit, 32U) | ((dc_raw_t)dc_rd_u32(b, bit + 32, n - 32U) << 32);
}
#endif

/* CRC-16-CCITT-FALSE (0x1021, most significant bit first), a byte per step with no table: the
 * eight shifts of the bitwise loop collapse to these because the polynomial is x^16 + x^12 +
 * x^5 + 1.  Smaller than the bitwise loop and faster than a nibble table. */
static uint32_t crc_step(uint32_t crc, uint8_t byte)
{
    uint32_t x = (crc >> 8) ^ byte;
    x ^= x >> 4;
    return ((crc << 8) ^ (x << 12) ^ (x << 5) ^ x) & 0xFFFFU;
}

/* @implements REQ-CORE-HLR-002, REQ-CORE-LLR-005, REQ-BOOT-HLR-001, REQ-BOOT-LLR-003 */
uint16_t dc_crc16(uint16_t crc, const uint8_t* data, size_t n)
{
    uint32_t c = crc;
    for (size_t i = 0U; i < n; i++) {
        c = crc_step(c, data[i]);
    }
    return (uint16_t)c;
}

/* @implements REQ-CORE-HLR-002, REQ-CORE-LLR-005, REQ-BOOT-HLR-001, REQ-BOOT-LLR-003 */
uint16_t dc_crc16_copy(uint16_t crc, uint8_t* dst, const uint8_t* src, size_t n)
{
    uint32_t c = crc;
    for (size_t i = 0U; i < n; i++) {
        const uint8_t byte = src[i];
        dst[i] = byte;
        c = crc_step(c, byte);
    }
    return (uint16_t)c;
}

#if DC_PROFILE_BOOTLOADER
/* The empty asm stops GCC and Clang recognising these loops and calling memcpy/memset. */
#if defined(__GNUC__)
#define DC_LOOP_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define DC_LOOP_BARRIER() ((void)0)
#endif

/* @implements REQ-BOOT-HLR-001, REQ-BOOT-LLR-001 */
void dc_copy(void* dst, const void* src, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;
    for (size_t i = 0U; i < n; i++) {
        d[i] = s[i];
        DC_LOOP_BARRIER();
    }
}

void dc_zero(void* dst, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    for (size_t i = 0U; i < n; i++) {
        d[i] = 0U;
        DC_LOOP_BARRIER();
    }
}
#endif
