/*
 * Schema blob access and validation.  MIT licence.
 *
 * Blob format version 4 (all integers little-endian, read through byte accessors so the
 * blob can sit anywhere in flash with no alignment):
 *
 *   header (64 bytes)
 *     0  "DCSB"            4  u16 version = 4
 *     6  u16 flags (bit 0: metadata present; bit 1: field indices are u16)
 *     8  u32 size          12 u16 type count     14 u16 max depth
 *     16 u64 CRC-64-WE of bytes [64, size)
 *     24 u32 max payload   28 u32 types offset   32 u32 index offset   36 u32 index count
 *     40 u32 fields offset 44 u32 field count    48 u32 metadata offset 52 u32 strings size
 *     56 u32 descriptors offset                  60 u32 descriptor count
 *   fields: one u8 (u16 with flag bit 1) per field, in type order: the field's descriptor.
 *     Fields repeat a few shapes (uint8, float16, a given nested type...), so each distinct
 *     descriptor is stored once: 116 descriptors serve the 719 fields of the standard set.
 *   type entry (16 bytes)
 *     0  u16 data type ID                  2 u16 transfer CRC seed (CRC-16-CCITT-FALSE state
 *        after the signature)              4 u16 first field (the response's follow the request's)
 *     6  u8 request field count   7 u8 response field count
 *     8  u16 request max bytes    10 u16 response max bytes
 *     12 u8 kind   13 u8 flags (bit 0 request union, bit 1 response union, bit 2 no data type ID)
 *     14 u8 tag bits (low nibble request, high nibble response)   15 u8 depth (frames needed)
 *   field descriptor (8 bytes)
 *     0 u8 code   1 u8 bit length   2 u8 flags   3 u8 length-field bits
 *     4 u16 array maximum   6 u16 nested type
 *   index entry (6 bytes): u8 kind, u8 0, u16 data type ID, u16 type; sorted by (kind, ID)
 *   metadata (optional, for tools; firmware has the signatures as generated macros)
 *     type count x (u64 signature, u32 name offset), field count x u32 name offset,
 *     then NUL-terminated strings; name offset 0xFFFFFFFF means none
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

/* Descriptor number of field `index`. */
static uint32_t desc_of(const uint8_t* b, uint32_t index)
{
    const uint8_t* f = b + dc_rd32(b + DC_HDR_FIELDS);
#if DC_SCHEMA_INDEX_BYTES == 1
    return f[index];
#elif DC_SCHEMA_INDEX_BYTES == 2
    return dc_rd16(f + 2U * index);
#else
    return (dc_rd16(b + DC_HDR_FLAGS) & DC_FLAG_WIDE_INDEX) ? dc_rd16(f + 2U * index) : f[index];
#endif
}

const uint8_t* dc_field_entry(const dc_schema_t* s, uint32_t index)
{
    const uint8_t* b = s->blob;
    return b + dc_rd32(b + DC_HDR_DESCS) + desc_of(b, index) * DC_FIELD_SIZE;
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

/* Minimum bit width to represent values 0 .. n-1; all callers pass n <= 65536. */
static unsigned bits_for(uint32_t n)
{
    unsigned b = 0;
    while (((uint32_t)1U << b) < n) {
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
    case DC_CODE_UINT: if (bits < 1 || bits > 64) return false; break;   /* uint1: built in code, not DSDL */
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

static bool name_ok(uint32_t name, uint32_t strings_size) { return name == 0xFFFFFFFFU || name < strings_size; }

/* @implements REQ-CODEC-HLR-001, REQ-CODEC-LLR-001, REQ-CODEC-LLR-002, REQ-CODEC-LLR-003, REQ-CODEC-LLR-004, CON-CORE-001 */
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
    const uint32_t off_meta = dc_rd32(blob + DC_HDR_META), strings_size = dc_rd32(blob + DC_HDR_STRINGS_SIZE);
    const uint16_t flags = dc_rd16(blob + DC_HDR_FLAGS);
    const bool has_meta = (flags & DC_FLAG_METADATA) != 0;
    const uint32_t width = (flags & DC_FLAG_WIDE_INDEX) ? 2U : 1U;
    const uint32_t off_descs = dc_rd32(blob + DC_HDR_DESCS), desc_count = dc_rd32(blob + DC_HDR_DESC_COUNT);
    if ((flags & ~(uint32_t)(DC_FLAG_METADATA | DC_FLAG_WIDE_INDEX)) != 0U) return DC_ERR_SCHEMA;
#if DC_SCHEMA_INDEX_BYTES != 0
    if (width != DC_SCHEMA_INDEX_BYTES) return DC_ERR_SCHEMA;     /* built for the other width */
#endif
    if (max_depth > DC_MAX_DEPTH) return DC_ERR_DEPTH;
    if (!range_ok(off_types, (uint64_t)types * DC_TYPE_SIZE, size)) return DC_ERR_SCHEMA;
    if (!range_ok(off_index, (uint64_t)index_count * DC_INDEX_SIZE, size)) return DC_ERR_SCHEMA;
    if (!range_ok(off_fields, (uint64_t)field_count * width, size)) return DC_ERR_SCHEMA;
    if (desc_count > ((uint32_t)1U << (8U * width)) ||
        !range_ok(off_descs, (uint64_t)desc_count * DC_FIELD_SIZE, size)) {
        return DC_ERR_SCHEMA;
    }
    for (uint32_t i = 0; i < desc_count; i++) {
        if (!field_ok(blob + off_descs + i * DC_FIELD_SIZE, types)) return DC_ERR_SCHEMA;
    }
    const uint64_t meta_size = (uint64_t)types * DC_TYPE_META_SIZE + (uint64_t)field_count * DC_FIELD_META_SIZE;
    const uint32_t off_strings = (uint32_t)(off_meta + meta_size);
    if (has_meta && (!range_ok(off_meta, meta_size + strings_size, size) || strings_size == 0 ||
                     blob[off_strings + strings_size - 1U] != 0)) {
        return DC_ERR_SCHEMA;
    }
    for (uint32_t i = 0; i < field_count; i++) {
        if (desc_of(blob, i) >= desc_count) return DC_ERR_SCHEMA;
        if (has_meta && !name_ok(dc_rd32(blob + off_meta + (uint32_t)types * DC_TYPE_META_SIZE + i * DC_FIELD_META_SIZE),
                                 strings_size)) {
            return DC_ERR_SCHEMA;
        }
    }
    for (uint32_t t = 0; t < types; t++) {
        const uint8_t* e = blob + off_types + t * DC_TYPE_SIZE;
        const uint8_t kind = e[DC_T_KIND], tflags = e[DC_T_UNION], depth = e[DC_T_DEPTH];
        if (kind > 1 || (tflags & ~(3U | DC_TF_NO_ID)) != 0 || depth == 0 || depth > max_depth) return DC_ERR_SCHEMA;
        uint32_t first = dc_rd16(e + DC_T_FIRST);
        for (unsigned p = 0; p < 2; p++) {
            const uint8_t count = e[DC_T_COUNT + p];
            const unsigned tag_bits = (e[DC_T_TAGS] >> (4U * p)) & 0xFU;
            const bool is_union = (tflags & (1U << p)) != 0;
            if (kind == DC_KIND_MESSAGE && p == 1 && (count != 0 || is_union)) return DC_ERR_SCHEMA;
            if (!range_ok(first, count, field_count)) return DC_ERR_SCHEMA;
            if (is_union && (count < 2 || tag_bits != bits_for(count))) return DC_ERR_SCHEMA;
#if !DC_FEATURE_UNION
            if (is_union) return DC_ERR_SCHEMA;
#endif
            if (!is_union && tag_bits != 0) return DC_ERR_SCHEMA;
            /* Nesting must strictly reduce depth, which rules out cycles and bounds the stack. */
            for (uint32_t i = first; i < first + count; i++) {
                const uint8_t* f = blob + off_descs + desc_of(blob, i) * DC_FIELD_SIZE;
                if (f[0] != DC_CODE_STRUCT) continue;
                const uint8_t* child = blob + off_types + (uint32_t)dc_rd16(f + 6) * DC_TYPE_SIZE;
                if (child[DC_T_KIND] != DC_KIND_MESSAGE) return DC_ERR_SCHEMA;
                const unsigned need = child[DC_T_DEPTH] + ((f[2] & (DC_FF_STATIC | DC_FF_DYNAMIC)) ? 2U : 1U);
                if (need > depth) return DC_ERR_SCHEMA;
            }
            first += count;
        }
        if (has_meta && !name_ok(dc_rd32(blob + off_meta + t * DC_TYPE_META_SIZE + 8U), strings_size)) return DC_ERR_SCHEMA;
    }
    for (uint32_t i = 0; i < index_count; i++) {
        const uint8_t* x = blob + off_index + i * DC_INDEX_SIZE;
        const uint16_t t = dc_rd16(x + 4);
        if (t >= types) return DC_ERR_SCHEMA;
        const uint8_t* e = blob + off_types + (uint32_t)t * DC_TYPE_SIZE;
        if (e[DC_T_KIND] != x[0] || (e[DC_T_UNION] & DC_TF_NO_ID) || dc_rd16(e + DC_T_ID) != dc_rd16(x + 2)) {
            return DC_ERR_SCHEMA;
        }
        if (i > 0) {
            const uint8_t* prev = x - DC_INDEX_SIZE;
            const uint32_t a = ((uint32_t)prev[0] << 16) | dc_rd16(prev + 2), b = ((uint32_t)x[0] << 16) | dc_rd16(x + 2);
            if (a >= b) return DC_ERR_SCHEMA;
        }
    }
    return DC_OK;
}

/* @implements REQ-CODEC-HLR-001, REQ-CODEC-LLR-005 */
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

static const uint8_t* type_meta(const dc_schema_t* s, uint16_t type)
{
    if ((dc_rd16(s->blob + DC_HDR_FLAGS) & DC_FLAG_METADATA) == 0U) return NULL;
    return s->blob + dc_rd32(s->blob + DC_HDR_META) + (uint32_t)type * DC_TYPE_META_SIZE;
}

uint64_t dc_type_signature(const dc_schema_t* s, uint16_t type)
{
    const uint8_t* m = type_meta(s, type);
    return m == NULL ? 0U : dc_rd64(m);
}

uint16_t dc_type_crc_seed(const dc_schema_t* s, uint16_t type) { return dc_rd16(dc_type_entry(s, type) + DC_T_SEED); }

int32_t dc_type_id(const dc_schema_t* s, uint16_t type)
{
    const uint8_t* e = dc_type_entry(s, type);
    return (e[DC_T_UNION] & DC_TF_NO_ID) ? -1 : (int32_t)dc_rd16(e + DC_T_ID);
}

dc_kind_t dc_type_kind(const dc_schema_t* s, uint16_t type) { return (dc_kind_t)dc_type_entry(s, type)[DC_T_KIND]; }

uint32_t dc_type_max_size(const dc_schema_t* s, uint16_t type, dc_part_t part)
{
    return dc_rd16(dc_type_entry(s, type) + DC_T_MAX + (part == DC_PART_RESPONSE ? 2U : 0U));
}

const char* dc_type_name(const dc_schema_t* s, uint16_t type)
{
    const uint8_t* m = type_meta(s, type);
    if (m == NULL) return NULL;
    const uint32_t name = dc_rd32(m + 8);
    if (name == 0xFFFFFFFFU) return NULL;
    const uint32_t types = dc_rd16(s->blob + DC_HDR_TYPE_COUNT), fields = dc_rd32(s->blob + DC_HDR_FIELD_COUNT);
    return (const char*)(s->blob + dc_rd32(s->blob + DC_HDR_META) + types * DC_TYPE_META_SIZE +
                         fields * DC_FIELD_META_SIZE + name);
}
