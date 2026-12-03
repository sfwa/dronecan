/*
 * Robustness test, built with AddressSanitizer and UndefinedBehaviorSanitizer.
 *   1. Random payloads into every type, both tiers, both TAO modes.
 *   2. Corrupted schema blobs: dc_schema_check must reject them or, when it accepts one,
 *      the interpreter must still stay in bounds.
 * Usage: robustness <iterations>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdalign.h>
#include <stddef.h>
#include "dronecan.h"

static uint64_t rng_state = 0x9E3779B97F4A7C15ULL;
static uint64_t rnd(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
}

/* Schema format 4 header size (dc_internal.h's DC_HDR_SIZE): the hash covers what follows. */
#define SCHEMA_HEADER 64U

static uint64_t crc64we(const uint8_t* d, size_t n)
{
    uint64_t c = ~0ULL;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint64_t)d[i] << 56;
        for (int b = 0; b < 8; b++) c = (c >> 63) ? ((c << 1) ^ 0x42F0E1EBA9EA3693ULL) : (c << 1);
    }
    return ~c;
}

static alignas(max_align_t) uint8_t msg[1 << 20];
static dc_value_t values[16384];
static uint8_t payload[1024];

static int valid_result(int32_t r)
{
    return r >= 0 || r == DC_ERR_SHORT || r == DC_ERR_UNION_TAG || r == DC_ERR_ARRAY_LENGTH || r == DC_ERR_BUFFER;
}

static void random_payload(size_t* len)
{
    *len = (size_t)(rnd() % 400);
    for (size_t i = 0; i < *len; i++) payload[i] = (uint8_t)rnd();
    if (rnd() % 4 == 0) memset(payload, 0, *len);           /* exercise zero lengths and tags */
}

int main(int argc, char** argv)
{
    const long iterations = argc > 1 ? atol(argv[1]) : 100000;
    const dc_schema_t* s = &dronecan_schema;
    if (dc_schema_check(s->blob, s->size) != DC_OK) {
        fprintf(stderr, "generated schema failed its own check\n");
        return 1;
    }
    const uint16_t types = dc_type_count(s);
    long decoded = 0;
    for (long it = 0; it < iterations; it++) {
        const uint16_t t = (uint16_t)(rnd() % types);
        const dc_part_t part = (dc_type_kind(s, t) == DC_KIND_SERVICE && (rnd() & 1)) ? DC_PART_RESPONSE : DC_PART_REQUEST;
        const bool tao = (rnd() & 1) != 0;
        size_t len;
        random_payload(&len);
        int32_t r = dc_decode(s, t, part, payload, len, msg, tao);
        if (!valid_result(r) || r > (int32_t)len) { fprintf(stderr, "bad struct result %d\n", (int)r); return 1; }
        decoded += r >= 0;
        if (r >= 0) {
            /* Whatever decoded must re-encode within the declared maximum. */
            uint8_t out[16384];
            const int32_t n = dc_encode(s, t, part, msg, out, sizeof out, tao);
            if (n < 0 || (uint32_t)n > dc_type_max_size(s, t, part)) { fprintf(stderr, "re-encode %d\n", (int)n); return 1; }
        }
        size_t nv = 0;
        r = dc_decode_values(s, t, part, payload, len, values, (size_t)(rnd() % 2 ? 16384 : rnd() % 64), &nv, tao);
        if (!valid_result(r)) { fprintf(stderr, "bad values result %d\n", (int)r); return 1; }
    }

    /* Corrupted blobs. */
    static uint8_t blob[1 << 20];
    long accepted = 0, rejected = 0;
    for (long it = 0; it < iterations / 10; it++) {
        size_t size = s->size;
        memcpy(blob, s->blob, size);
        const int flips = 1 + (int)(rnd() % 4);
        for (int k = 0; k < flips; k++) blob[rnd() % size] ^= (uint8_t)(1U << (rnd() % 8));
        if (rnd() % 8 == 0) size = (size_t)(rnd() % size);                     /* truncation */
        if (size >= SCHEMA_HEADER && (rnd() & 1)) {                            /* defeat the hash */
            const uint64_t h = crc64we(blob + SCHEMA_HEADER, size - SCHEMA_HEADER);
            for (int k = 0; k < 8; k++) blob[16 + k] = (uint8_t)(h >> (8 * k));
            if (rnd() & 1) for (int k = 0; k < 4; k++) blob[8 + k] = (uint8_t)(size >> (8 * k));
        }
        if (dc_schema_check(blob, size) != DC_OK) { rejected++; continue; }
        accepted++;
        const dc_schema_t m = {blob, (uint32_t)size, NULL, 0};
        for (int k = 0; k < 20; k++) {
            const uint16_t t = (uint16_t)(rnd() % dc_type_count(&m));
            size_t len;
            random_payload(&len);
            size_t nv = 0;
            (void)dc_decode_values(&m, t, (rnd() & 1) ? DC_PART_RESPONSE : DC_PART_REQUEST, payload, len,
                                   values, 16384, &nv, (rnd() & 1) != 0);
        }
    }
    printf("{\"payloads\": %ld, \"decoded\": %ld, \"blobs_rejected\": %ld, \"blobs_accepted\": %ld}\n",
           iterations, decoded, rejected, accepted);
    return 0;
}
