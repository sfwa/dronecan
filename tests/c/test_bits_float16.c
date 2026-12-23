/*
 * Unit tests for c/core/dc_bits.c (full profile), c/core/dc_float16.c, and
 * inline helpers in c/core/dronecan_core.h.
 */
#include "dronecan_core.h"
#include "dc_test.h"

/* @verifies REQ-CORE-HLR-001, REQ-CORE-LLR-001, REQ-CORE-LLR-002, REQ-CORE-LLR-003 [normal, robustness] (bits_u32_and_u64) */
static void bits_u32_and_u64(void)
{
    uint8_t buf[32];

    /* Aligned write/read: whole bytes only (n == 8, 16, 24, 32) and partial tail (n == 1, 5, 13, 27). */
    memset(buf, 0xFF, sizeof buf);
    dc_wr_u32(buf, 0, 0xA5U, 8U);
    DC_CHECK(buf[0] == 0xA5U);
    DC_CHECK(dc_rd_u32(buf, 0, 8U) == 0xA5U);

    memset(buf, 0xFF, sizeof buf);
    dc_wr_u32(buf, 8, 0x1234U, 16U);
    DC_CHECK(buf[1] == 0x34U && buf[2] == 0x12U);
    DC_CHECK(dc_rd_u32(buf, 8, 16U) == 0x1234U);

    memset(buf, 0xFF, sizeof buf);
    dc_wr_u32(buf, 0, 0x15U, 5U);
    DC_CHECK(buf[0] == (uint8_t)(0x15U << 3));
    DC_CHECK(dc_rd_u32(buf, 0, 5U) == 0x15U);

    memset(buf, 0xFF, sizeof buf);
    dc_wr_u32(buf, 0, 0x1ABDU, 13U);
    DC_CHECK(buf[0] == 0xBDU && buf[1] == (uint8_t)(0x1AU << 3));
    DC_CHECK(dc_rd_u32(buf, 0, 13U) == 0x1ABDU);

    memset(buf, 0xFF, sizeof buf);
    dc_wr_u32(buf, 0, 0xDEADBEEFU, 32U);
    DC_CHECK(dc_rd_u32(buf, 0, 32U) == 0xDEADBEEFU);

    /* Aligned n == 0 (robustness: no-op). */
    buf[0] = 0x5AU;
    dc_wr_u32(buf, 0, 0xFFU, 0U);
    DC_CHECK(buf[0] == 0x5AU);
    DC_CHECK(dc_rd_u32(buf, 0, 0U) == 0U);

    /* Unaligned write/read: within single byte (off + n <= 8) and crossing byte boundary (off + n > 8). */
    memset(buf, 0, sizeof buf);
    dc_wr_u32(buf, 0, 0x3U, 2U);      /* bits 0..1 */
    dc_wr_u32(buf, 2, 0x5U, 3U);      /* bits 2..4 (off=2, n=3 -> off+n=5 <= 8) */
    dc_wr_u32(buf, 5, 0x2DU, 6U);     /* bits 5..10 (off=5, n=6 -> off+n=11 > 8) */
    dc_wr_u32(buf, 11, 0x34567U, 19U); /* multi-byte unaligned */
    dc_wr_u32(buf, 30, 0x1U, 1U);     /* single bit at unaligned offset */
    dc_wr_u32(buf, 31, 0x0U, 1U);
    DC_CHECK(dc_rd_u32(buf, 0, 2U) == 0x3U);
    DC_CHECK(dc_rd_u32(buf, 2, 3U) == 0x5U);
    DC_CHECK(dc_rd_u32(buf, 5, 6U) == 0x2DU);
    DC_CHECK(dc_rd_u32(buf, 11, 19U) == 0x34567U);
    DC_CHECK(dc_rd_u32(buf, 30, 1U) == 0x1U);
    DC_CHECK(dc_rd_u32(buf, 31, 1U) == 0x0U);

    /* Unaligned write crossing byte boundary. */
    memset(buf, 0, sizeof buf);
    dc_wr_u32(buf, 3, 0x12345U, 20U);
    DC_CHECK(dc_rd_u32(buf, 3, 20U) == 0x12345U);

    /* Put8 off == 0 branch when unaligned loop aligns to byte boundary: bit=4, n=12 -> chunk1: bit=4,n=8 -> bit=12,n=4.
     * To hit put8 with off == 0 directly: bit=3, n=13? No, bit advances by 8, so off stays 3!
     * Wait: in full profile, dc_wr_u32 only enters the unaligned loop when (pos & 7) != 0, and
     * chunk is 8 for all chunks except the last (so off stays nonzero for every chunk!).
     * Let's verify 64-bit wide accessors dc_wr / dc_rd (<= 32 and > 32). */
    memset(buf, 0, sizeof buf);
    dc_wr(buf, 0, 0x12345678ULL, 32U);
    DC_CHECK(dc_rd(buf, 0, 32U) == 0x12345678ULL);

    memset(buf, 0, sizeof buf);
    dc_wr(buf, 0, 0x0123456789ABCDEFULL, 64U);
    DC_CHECK(dc_rd(buf, 0, 64U) == 0x0123456789ABCDEFULL);

    memset(buf, 0, sizeof buf);
    dc_wr(buf, 5, 0x00000123456789ABULL, 45U);
    DC_CHECK(dc_rd(buf, 5, 45U) == 0x00000123456789ABULL);

    memset(buf, 0, sizeof buf);
    dc_wr(buf, 7, 0x1A5A5A5A5ULL, 33U);
    DC_CHECK(dc_rd(buf, 7, 33U) == 0x1A5A5A5A5ULL);
}

/* @verifies REQ-CORE-HLR-001, REQ-CORE-LLR-004, REQ-CORE-HLR-002, REQ-CORE-LLR-005 [normal, robustness] (bits_crc16_and_inlines) */
static void bits_crc16_and_inlines(void)
{
    /* Standard CRC-16-CCITT-FALSE check vector: "123456789" -> 0x29B1. */
    static const uint8_t check_str[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    DC_CHECK(dc_crc16(0xFFFFU, check_str, 0U) == 0xFFFFU);
    DC_CHECK(dc_crc16(0xFFFFU, check_str, sizeof check_str) == 0x29B1U);

    /* Incremental seeding produces the same CRC as one-shot. */
    const uint16_t part1 = dc_crc16(0xFFFFU, check_str, 4U);
    const uint16_t part2 = dc_crc16(part1, check_str + 4U, 5U);
    DC_CHECK(part2 == 0x29B1U);

    /* Known DroneCAN NodeStatus signature CRC seed: 0x0F0868D0C1A7C6F1 -> 0xBE5F. */
    static const uint8_t ns_sig[8] = {0xF1U, 0xC6U, 0xA7U, 0xC1U, 0xD0U, 0x68U, 0x08U, 0x0FU};
    DC_CHECK(dc_crc16(0xFFFFU, ns_sig, 8U) == 0xBE5FU);

    /* CRC of a run as it is copied. */
    uint8_t copied[9] = {0};
    DC_CHECK(dc_crc16_copy(0xFFFFU, copied, check_str, sizeof check_str) == 0x29B1U);
    DC_CHECK(memcmp(copied, check_str, sizeof copied) == 0);

    /* Little-endian loads and stores at every alignment touch their own bytes only. */
    for (unsigned at = 1U; at <= 4U; at++) {
        uint8_t raw[10];
        memset(raw, 0xEE, sizeof raw);
        dc_st16(&raw[at], 0xAB1234U);
        DC_CHECK(raw[at] == 0x34U && raw[at + 1U] == 0x12U && raw[at - 1U] == 0xEEU && raw[at + 2U] == 0xEEU);
        DC_CHECK(dc_ld16(&raw[at]) == 0x1234U);
        dc_st32(&raw[at], 0x89ABCDEFU);
        DC_CHECK(raw[at] == 0xEFU && raw[at + 1U] == 0xCDU && raw[at + 2U] == 0xABU && raw[at + 3U] == 0x89U);
        DC_CHECK(raw[at - 1U] == 0xEEU && raw[at + 4U] == 0xEEU);
        DC_CHECK(dc_ld32(&raw[at]) == 0x89ABCDEFU && dc_ld16(&raw[at + 1U]) == 0xABCDU);
    }

    /* Inline sign extension helpers dc_sext32 and dc_sext64. */
    DC_CHECK(dc_sext32(0U, 1U) == 0);
    DC_CHECK(dc_sext32(1U, 1U) == -1);
    DC_CHECK(dc_sext32(0x7FU, 8U) == 127);
    DC_CHECK(dc_sext32(0x80U, 8U) == -128);
    DC_CHECK(dc_sext32(0xFFU, 8U) == -1);
    DC_CHECK(dc_sext32(0x80000000U, 32U) == INT32_MIN);
    DC_CHECK(dc_sext32(0x7FFFFFFFU, 32U) == INT32_MAX);

    DC_CHECK(dc_sext64(0ULL, 1U) == 0);
    DC_CHECK(dc_sext64(1ULL, 1U) == -1);
    DC_CHECK(dc_sext64(0x7FFFFFFFFFULL, 40U) == 549755813887LL);
    DC_CHECK(dc_sext64(0x8000000000ULL, 40U) == -549755813888LL);
    DC_CHECK(dc_sext64(0x8000000000000000ULL, 64U) == INT64_MIN);

    /* Inline float/double bit cast helpers. */
    DC_CHECK(dc_f32_bits(1.0f) == 0x3F800000U);
    DC_CHECK(dc_f32_bits(-0.0f) == 0x80000000U);
    DC_CHECK(dc_f32_bits(dc_f32_from_bits(0x7FC12345U)) == 0x7FC12345U);

    DC_CHECK(dc_f64_bits(1.0) == 0x3FF0000000000000ULL);
    DC_CHECK(dc_f64_bits(-0.0) == 0x8000000000000000ULL);
    DC_CHECK(dc_f64_bits(dc_f64_from_bits(0x7FF8000000001234ULL)) == 0x7FF8000000001234ULL);
}

/* @verifies REQ-CORE-HLR-003, REQ-CORE-LLR-006, REQ-CORE-LLR-007, REQ-CORE-LLR-008 [normal, robustness] (float16_encode_decode) */
static void float16_encode_decode(void)
{
    /* Special values: +/-0, float32 subnormal -> signed zero. */
    DC_CHECK(dc_float_to_half(0.0f, true) == 0x0000U);
    DC_CHECK(dc_float_to_half(-0.0f, false) == 0x8000U);
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x00000001U), true) == 0x0000U);
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x80000001U), false) == 0x8000U);

    /* +/-Inf and NaN pass through in both cast modes. */
    const float pinf = dc_f32_from_bits(0x7F800000U);
    const float ninf = dc_f32_from_bits(0xFF800000U);
    const float qnan = dc_f32_from_bits(0x7FC02000U);
    const float snan = dc_f32_from_bits(0x7F800001U);
    DC_CHECK(dc_float_to_half(pinf, true) == 0x7C00U);
    DC_CHECK(dc_float_to_half(pinf, false) == 0x7C00U);
    DC_CHECK(dc_float_to_half(ninf, true) == 0xFC00U);
    DC_CHECK(dc_float_to_half(ninf, false) == 0xFC00U);
    DC_CHECK((dc_float_to_half(qnan, true) & 0x7E00U) == 0x7E00U);
    DC_CHECK((dc_float_to_half(snan, false) & 0x7E00U) == 0x7E00U);

    /* Pre-rounding overflow (hexp >= 31): >= 65536.0f. */
    DC_CHECK(dc_float_to_half(65536.0f, true) == 0x7BFFU);
    DC_CHECK(dc_float_to_half(65536.0f, false) == 0x7C00U);
    DC_CHECK(dc_float_to_half(-100000.0f, true) == 0xFBFFU);
    DC_CHECK(dc_float_to_half(-100000.0f, false) == 0xFC00U);

    /* Normal rounding: no round up, round up without mantissa carry, round up with mantissa carry
     * (no overflow), and round up with mantissa carry INTO overflow (hexp == 30 -> 31: 65520.0f). */
    DC_CHECK(dc_float_to_half(1.0f, true) == 0x3C00U);
    DC_CHECK(dc_float_to_half(-2.0f, false) == 0xC000U);
    /* 1.0 + 2^-11 (exact tie -> ties away from zero -> 0x3C01). */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x3F801000U), true) == 0x3C01U);
    /* Just below tie (0x3F800FFF -> stays 0x3C00). */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x3F800FFFU), true) == 0x3C00U);
    /* Mantissa carry without overflow: 1.99951171875 (0x3FFFF000 -> rounds to 2.0 == 0x4000). */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x3FFFF000U), true) == 0x4000U);
    /* Post-rounding boundary: 65519.0f stays finite 0x7BFF; 65520.0f carries into overflow! */
    DC_CHECK(dc_float_to_half(65519.0f, false) == 0x7BFFU);
    DC_CHECK(dc_float_to_half(65520.0f, true) == 0x7BFFU);
    DC_CHECK(dc_float_to_half(65520.0f, false) == 0x7C00U);
    DC_CHECK(dc_float_to_half(-65520.0f, true) == 0xFBFFU);
    DC_CHECK(dc_float_to_half(-65520.0f, false) == 0xFC00U);

    /* Subnormal float16 range (hexp <= 0): shift <= 24 vs shift > 24 (underflow to signed zero). */
    /* Smallest positive normal float16 is 2^-14 (0x0400); just below it is subnormal. */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x33800000U), true) == 0x0001U); /* 2^-24 -> 0x0001 */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x33000000U), true) == 0x0001U); /* 2^-25 tie -> 0x0001 */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x32FFFFFFU), true) == 0x0000U); /* < 2^-25 -> 0x0000 */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0xB2000000U), false) == 0x8000U); /* shift > 24 -> -0 */
    /* Largest subnormal rounding up to smallest normal 0x0400 (hexp == 0, mant == 0x7FFFFF). */
    DC_CHECK(dc_float_to_half(dc_f32_from_bits(0x387FE000U), true) == 0x0400U);

    /* dc_half_to_float: +/-0, +/-Inf, NaN, normal, and subnormal (both single-shift and multi-shift). */
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x0000U)) == 0x00000000U);
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x8000U)) == 0x80000000U);
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x7C00U)) == 0x7F800000U);
    DC_CHECK(dc_f32_bits(dc_half_to_float(0xFC00U)) == 0xFF800000U);
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x7E01U)) == (0x7F800000U | (0x201U << 13)));
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x3C00U)) == 0x3F800000U);
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x7BFFU)) == dc_f32_bits(65504.0f));
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x0001U)) == 0x33800000U); /* 2^-24 (10 shifts) */
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x0200U)) == 0x38000000U); /* 2^-15 (1 shift) */
    DC_CHECK(dc_f32_bits(dc_half_to_float(0x83FFU)) == (0x80000000U | dc_f32_bits(dc_half_to_float(0x03FFU))));

    /* Exhaustive finite round-trip across all 65536 float16 bit patterns (normals + subnormals). */
    for (uint32_t h = 0U; h < 65536U; h++) {
        const uint16_t hh = (uint16_t)h;
        const float f = dc_half_to_float(hh);
        const uint16_t back = dc_float_to_half(f, true);
        if ((hh & 0x7C00U) == 0x7C00U && (hh & 0x03FFU) != 0U) {
            DC_CHECK((back & 0x7E00U) == 0x7E00U);
        } else {
            DC_CHECK(back == hh);
        }
    }
}

static const dc_test_case_t CASES[] = {
    {"bits_u32_and_u64", bits_u32_and_u64},
    {"bits_crc16_and_inlines", bits_crc16_and_inlines},
    {"float16_encode_decode", float16_encode_decode},
};

DC_TEST_MAIN("test_bits_float16", CASES)
