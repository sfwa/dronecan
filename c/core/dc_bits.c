/*
 * Bit-level I/O, transfer CRC and byte helpers shared by the interpreter, generated code and
 * the transport.  MIT licence.
 */
#include "dronecan_core.h"

static void put8(uint8_t* b, uint32_t bit, uint32_t v, unsigned n)
{
    const uint32_t i = bit >> 3;
    const unsigned off = (unsigned)(bit & 7U);
    const uint32_t w = (v & ((1U << n) - 1U)) << (16U - n - off);
    if (off == 0U) {
        b[i] = 0;
    }
    b[i] = (uint8_t)(b[i] | (uint8_t)(w >> 8));
    if (off + n > 8U) {
        b[i + 1U] = (uint8_t)w;
    }
}

static uint32_t get8(const uint8_t* b, uint32_t bit, unsigned n)
{
    const uint32_t i = bit >> 3;
    const unsigned off = (unsigned)(bit & 7U);
    uint32_t w = (uint32_t)b[i] << 8;
    if (off + n > 8U) {
        w |= b[i + 1U];
    }
    return (w >> (16U - off - n)) & ((1U << n) - 1U);
}

/* Chapter 3 layout: the value's bytes little-endian, the last partial byte holding the
 * remaining high bits, each byte's bits most significant first. */
void dc_wr(uint8_t* b, int32_t bit, dc_raw_t v, unsigned n)
{
    uint32_t pos = (uint32_t)bit;
    while (n > 0U) {
        const unsigned chunk = n >= 8U ? 8U : n;
        put8(b, pos, (uint32_t)(v & 0xFFU), chunk);
        v >>= 8;
        pos += chunk;
        n -= chunk;
    }
}

dc_raw_t dc_rd(const uint8_t* b, int32_t bit, unsigned n)
{
    uint32_t pos = (uint32_t)bit;
    dc_raw_t v = 0;
    unsigned shift = 0;
    while (n > 0U) {
        const unsigned chunk = n >= 8U ? 8U : n;
        v |= (dc_raw_t)get8(b, pos, chunk) << shift;
        shift += 8U;
        pos += chunk;
        n -= chunk;
    }
    return v;
}

uint16_t dc_crc16(uint16_t crc, const uint8_t* data, size_t n)
{
    while (n-- > 0U) {
        uint32_t c = (uint32_t)crc ^ ((uint32_t)*data++ << 8);
        for (unsigned k = 0; k < 8U; k++) {
            c = (c & 0x8000U) ? ((c << 1) ^ 0x1021U) : (c << 1);
        }
        crc = (uint16_t)c;
    }
    return crc;
}

#if DC_PROFILE_BOOTLOADER
/* The empty asm stops GCC and Clang recognising these loops and calling memcpy/memset. */
#if defined(__GNUC__)
#define DC_LOOP_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define DC_LOOP_BARRIER() ((void)0)
#endif

void dc_copy(void* dst, const void* src, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;
    while (n-- > 0U) {
        *d++ = *s++;
        DC_LOOP_BARRIER();
    }
}

void dc_zero(void* dst, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    while (n-- > 0U) {
        *d++ = 0;
        DC_LOOP_BARRIER();
    }
}
#endif
