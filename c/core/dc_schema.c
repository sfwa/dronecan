/*
 * Schema blob access and validation.  MIT licence.
 *
 * Blob format version 2 (all integers little-endian, read through byte accessors so the
 * blob can sit anywhere in flash with no alignment):
 *
 *   header (56 bytes)
 *     0  "DCSB"            4  u16 version = 2    6  u16 flags (bit 0: names present)
 *     8  u32 size          12 u16 type count     14 u16 max depth
 *     16 u64 CRC-64-WE of bytes [56, size)
 *     24 u32 max payload   28 u32 types offset   32 u32 index offset   36 u32 index count
 *     40 u32 fields offset 44 u32 field count    48 u32 names offset   52 u32 names size
 *   type entry (44 bytes)
 *     0  u64 signature     8  u16 data type ID (0xFFFF: none)   10 u8 kind   11 u8 flags (union bits)
 *     12 u32 first request field   16 u16 request field count   18 u16 response field count
 *     20 u32 first response field  24 u32 request max bytes      28 u32 response max bytes
 *     32 u32 name offset (0xFFFFFFFF: none)  36 u8 request tag bits  37 u8 response tag bits
 *     38 u16 depth (interpreter frames needed)
 *     40 u16 transfer CRC seed (CRC-16-CCITT-FALSE state after the signature)   42 u16 reserved
 *   field entry (12 bytes)
 *     0 u8 code   1 u8 bit length   2 u8 flags   3 u8 length-field bits
 *     4 u16 array maximum   6 u16 nested type   8 u32 name offset
 *   index entry (6 bytes): u8 kind, u8 0, u16 data type ID, u16 type; sorted by (kind, ID)
 */
#include "dronecan_core.h"
#include "dc_internal.h"

#include <string.h>

uint16_t dc_rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t dc_rd32(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
uint64_t dc_rd64(const uint8_t* p) { return (uint64_t)dc_rd32(p) | ((uint64_t)dc_rd32(p + 4) << 32); }

const uint8_t* dc_type_entry(const dc_schema_t* s, uint16_t type)
{
    return s->blob + dc_rd32(s->blob + DC_HDR_TYPES) + (uint32_t)type * DC_TYPE_SIZE;
}

const uint8_t* dc_field_entry(const dc_schema_t* s, uint32_t index)
{
    return s->blob + dc_rd32(s->blob + DC_HDR_FIELDS) + index * DC_FIELD_SIZE;
}

static uint64_t crc64we(const uint8_t* data, size_t len)
{
    uint64_t crc = 0xFFFFFFFFFFFFFFFFULL;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint64_t)data[i] << 56;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000000000000000ULL) ? ((crc << 1) ^ 0x42F0E1EBA9EA3693ULL) : (crc << 1);
        }
    }
    return crc ^ 0xFFFFFFFFFFFFFFFFULL;
}

static unsigned bits_for(uint32_t n)
{
    unsigned b = 0;
    while (b < 32 && ((uint64_t)1 << b) < n) {
        b++;
    }
    return b;
}

static bool range_ok(uint64_t offset, uint64_t length, uint64_t size) { return offset <= size && length <= size - offset; }

static bool field_ok(const uint8_t* f, uint16_t type_count)
{
    const uint8_t code = f[0], bits = f[1], flags = f[2], lbits = f[3];
    const uint16_t max = dc_rd16(f + 4);
    const bool is_static = (flags & DC_FF_STATIC) != 0, is_dynamic = (flags & DC_FF_DYNAMIC) != 0;
    switch (code) {
    case DC_CODE_BOOL: if (bits != 1) return false; break;
    case DC_CODE_UINT:
    case DC_CODE_INT: if (bits < 2 || bits > 64) return false; break;
    case DC_CODE_FLOAT: if (bits != 16 && bits != 32 && bits != 64) return false; break;
    case DC_CODE_VOID: if (bits < 1 || bits > 64 || is_static || is_dynamic) return false; break;
    case DC_CODE_STRUCT: if (dc_rd16(f + 6) >= type_count) return false; break;
    default: return false;
    }
    if (is_static && is_dynamic) return false;
    /* Reject what this build's feature switches compiled out. */
#if !DC_FEATURE_WIDE
    if (bits > 32U) return false;
#endif
#if !DC_FEATURE_FLOAT16
    if (code == DC_CODE_FLOAT && bits == 16U) return false;
#endif
#if !DC_FEATURE_STRUCT_ARRAYS
    if (code == DC_CODE_STRUCT && (is_static || is_dynamic)) return false;
#endif
    if ((is_static || is_dynamic) && max == 0) return false;
    if (is_dynamic && lbits != bits_for((uint32_t)max + 1U)) return false;
    return true;
}

int dc_schema_check(const uint8_t* blob, size_t size)
{
    if (blob == NULL || size < DC_HDR_SIZE || memcmp(blob, "DCSB", 4) != 0) return DC_ERR_SCHEMA;
    if (dc_rd16(blob + DC_HDR_VERSION) != DC_FORMAT_VERSION || dc_rd32(blob + DC_HDR_TOTAL) != size) return DC_ERR_SCHEMA;
    if (dc_rd64(blob + DC_HDR_HASH) != crc64we(blob + DC_HDR_SIZE, size - DC_HDR_SIZE)) return DC_ERR_SCHEMA;
    const uint16_t types = dc_rd16(blob + DC_HDR_TYPE_COUNT);
    const uint16_t max_depth = dc_rd16(blob + DC_HDR_MAX_DEPTH);
    const uint32_t off_types = dc_rd32(blob + DC_HDR_TYPES), off_index = dc_rd32(blob + DC_HDR_INDEX);
    const uint32_t index_count = dc_rd32(blob + DC_HDR_INDEX_COUNT);
    const uint32_t off_fields = dc_rd32(blob + DC_HDR_FIELDS), field_count = dc_rd32(blob + DC_HDR_FIELD_COUNT);
    const uint32_t off_names = dc_rd32(blob + DC_HDR_NAMES), names_size = dc_rd32(blob + DC_HDR_NAMES_SIZE);
    const bool has_names = (dc_rd16(blob + DC_HDR_FLAGS) & 1U) != 0;
    if (max_depth > DC_MAX_DEPTH) return DC_ERR_DEPTH;
    if (!range_ok(off_types, (uint64_t)types * DC_TYPE_SIZE, size)) return DC_ERR_SCHEMA;
    if (!range_ok(off_index, (uint64_t)index_count * DC_INDEX_SIZE, size)) return DC_ERR_SCHEMA;
    if (!range_ok(off_fields, (uint64_t)field_count * DC_FIELD_SIZE, size)) return DC_ERR_SCHEMA;
    if (has_names && (!range_ok(off_names, names_size, size) || names_size == 0 || blob[off_names + names_size - 1] != 0)) {
        return DC_ERR_SCHEMA;
    }
    for (uint32_t i = 0; i < field_count; i++) {
        const uint8_t* f = blob + off_fields + i * DC_FIELD_SIZE;
        if (!field_ok(f, types)) return DC_ERR_SCHEMA;
        const uint32_t name = dc_rd32(f + 8);
        if (has_names && name != 0xFFFFFFFFU && name >= names_size) return DC_ERR_SCHEMA;
    }
    for (uint32_t t = 0; t < types; t++) {
        const uint8_t* e = blob + off_types + t * DC_TYPE_SIZE;
        const uint8_t kind = e[10], flags = e[11];
        const uint16_t depth = dc_rd16(e + 38);
        if (kind > 1 || depth == 0 || depth > max_depth) return DC_ERR_SCHEMA;
        for (unsigned p = 0; p < 2; p++) {
            const uint32_t first = dc_rd32(e + (p ? 20 : 12));
            const uint16_t count = dc_rd16(e + (p ? 18 : 16));
            const bool is_union = (flags & (1U << p)) != 0;
            if (kind == DC_KIND_MESSAGE && p == 1 && (count != 0 || is_union)) return DC_ERR_SCHEMA;
            if (!range_ok(first, count, field_count)) return DC_ERR_SCHEMA;
            if (is_union && (count < 2 || e[36 + p] != bits_for(count))) return DC_ERR_SCHEMA;
#if !DC_FEATURE_UNION
            if (is_union) return DC_ERR_SCHEMA;
#endif
            if (!is_union && e[36 + p] != 0) return DC_ERR_SCHEMA;
            /* Nesting must strictly reduce depth, which rules out cycles and bounds the stack. */
            for (uint32_t i = first; i < first + count; i++) {
                const uint8_t* f = blob + off_fields + i * DC_FIELD_SIZE;
                if (f[0] != DC_CODE_STRUCT) continue;
                const uint8_t* child = blob + off_types + (uint32_t)dc_rd16(f + 6) * DC_TYPE_SIZE;
                if (child[10] != DC_KIND_MESSAGE) return DC_ERR_SCHEMA;
                const unsigned need = dc_rd16(child + 38) + ((f[2] & (DC_FF_STATIC | DC_FF_DYNAMIC)) ? 2U : 1U);
                if (need > depth) return DC_ERR_SCHEMA;
            }
        }
        const uint32_t name = dc_rd32(e + 32);
        if (has_names && name != 0xFFFFFFFFU && name >= names_size) return DC_ERR_SCHEMA;
    }
    for (uint32_t i = 0; i < index_count; i++) {
        const uint8_t* x = blob + off_index + i * DC_INDEX_SIZE;
        const uint16_t t = dc_rd16(x + 4);
        if (t >= types) return DC_ERR_SCHEMA;
        const uint8_t* e = blob + off_types + (uint32_t)t * DC_TYPE_SIZE;
        if (e[10] != x[0] || dc_rd16(e + 8) != dc_rd16(x + 2)) return DC_ERR_SCHEMA;
        if (i > 0) {
            const uint8_t* prev = x - DC_INDEX_SIZE;
            const uint32_t a = ((uint32_t)prev[0] << 16) | dc_rd16(prev + 2), b = ((uint32_t)x[0] << 16) | dc_rd16(x + 2);
            if (a >= b) return DC_ERR_SCHEMA;
        }
    }
    return DC_OK;
}

uint16_t dc_type_count(const dc_schema_t* s) { return dc_rd16(s->blob + DC_HDR_TYPE_COUNT); }

int32_t dc_type_find(const dc_schema_t* s, dc_kind_t kind, uint16_t data_type_id)
{
    const uint8_t* index = s->blob + dc_rd32(s->blob + DC_HDR_INDEX);
    const uint32_t key = ((uint32_t)kind << 16) | data_type_id;
    uint32_t lo = 0, hi = dc_rd32(s->blob + DC_HDR_INDEX_COUNT);
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2;
        const uint8_t* x = index + mid * DC_INDEX_SIZE;
        const uint32_t k = ((uint32_t)x[0] << 16) | dc_rd16(x + 2);
        if (k == key) return dc_rd16(x + 4);
        if (k < key) lo = mid + 1; else hi = mid;
    }
    return DC_ERR_ARGUMENT;
}

uint64_t dc_type_signature(const dc_schema_t* s, uint16_t type) { return dc_rd64(dc_type_entry(s, type)); }

uint16_t dc_type_crc_seed(const dc_schema_t* s, uint16_t type) { return dc_rd16(dc_type_entry(s, type) + 40); }

int32_t dc_type_id(const dc_schema_t* s, uint16_t type)
{
    const uint16_t id = dc_rd16(dc_type_entry(s, type) + 8);
    return id == 0xFFFFU ? -1 : (int32_t)id;
}

dc_kind_t dc_type_kind(const dc_schema_t* s, uint16_t type) { return (dc_kind_t)dc_type_entry(s, type)[10]; }

uint32_t dc_type_max_size(const dc_schema_t* s, uint16_t type, dc_part_t part)
{
    return dc_rd32(dc_type_entry(s, type) + (part == DC_PART_RESPONSE ? 28 : 24));
}

const char* dc_type_name(const dc_schema_t* s, uint16_t type)
{
    if ((dc_rd16(s->blob + DC_HDR_FLAGS) & 1U) == 0) return NULL;
    const uint32_t name = dc_rd32(dc_type_entry(s, type) + 32);
    if (name == 0xFFFFFFFFU) return NULL;
    return (const char*)(s->blob + dc_rd32(s->blob + DC_HDR_NAMES) + name);
}
