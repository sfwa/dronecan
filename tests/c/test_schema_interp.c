/*
 * Unit tests for c/core/dc_schema.c and c/core/dc_interp.c.
 */
#include "dronecan_core.h"
#include "dc_internal.h"
#include "dc_test.h"
#include <stddef.h>

/* ---- Programmatic DCSB v4 schema builder (supports 1-byte and 2-byte field indices) ---- */

static void wr16(uint8_t* p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void wr32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void wr64(uint8_t* p, uint64_t v)
{
    wr32(p, (uint32_t)v);
    wr32(p + 4, (uint32_t)(v >> 32));
}

static uint64_t test_crc64we(const uint8_t* d, size_t n)
{
    uint64_t c = 0xFFFFFFFFFFFFFFFFULL;
    for (size_t i = 0U; i < n; i++) {
        c ^= (uint64_t)d[i] << 56;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000000000000000ULL) ? ((c << 1) ^ 0x42F0E1EBA9EA3693ULL) : (c << 1);
        }
    }
    return c ^ 0xFFFFFFFFFFFFFFFFULL;
}

typedef struct {
    uint8_t code, bits, flags, lbits;
    uint16_t max, nested;
} sb_desc_t;

typedef struct {
    uint16_t dtid, seed, first, req_max, resp_max;
    uint8_t req_cnt, resp_cnt, kind, flags, tags, depth;
    uint64_t sig;
    const char* name;
} sb_type_t;

typedef struct {
    uint8_t kind;
    uint16_t dtid, type;
} sb_index_t;

typedef struct {
    sb_type_t types[16];
    uint16_t type_count;
    sb_desc_t descs[64];
    uint16_t desc_count;
    uint16_t fields[128];
    const char* field_names[128];
    uint16_t field_count;
    sb_index_t index[16];
    uint16_t index_count;
    uint16_t max_depth;
    bool has_meta;
} sb_t;

static uint16_t sb_add_desc(sb_t* b, uint8_t code, uint8_t bits, uint8_t flags, uint8_t lbits,
                            uint16_t max, uint16_t nested)
{
    const uint16_t id = b->desc_count++;
    b->descs[id].code = code;
    b->descs[id].bits = bits;
    b->descs[id].flags = flags;
    b->descs[id].lbits = lbits;
    b->descs[id].max = max;
    b->descs[id].nested = nested;
    return id;
}

static uint16_t sb_add_field(sb_t* b, uint16_t desc, const char* name)
{
    const uint16_t id = b->field_count++;
    b->fields[id] = desc;
    b->field_names[id] = name;
    return id;
}

static void sb_rehash(uint8_t* blob, size_t size)
{
    wr32(blob + DC_HDR_TOTAL, (uint32_t)size);
    wr64(blob + DC_HDR_HASH, test_crc64we(blob + DC_HDR_SIZE, size - DC_HDR_SIZE));
}

static size_t sb_build(const sb_t* b, uint8_t* out, size_t cap)
{
    const uint32_t idx_w = (DC_SCHEMA_INDEX_BYTES == 2) ? 2U : 1U;
    const uint16_t flags = (uint16_t)((b->has_meta ? DC_FLAG_METADATA : 0U) |
                                      (idx_w == 2U ? DC_FLAG_WIDE_INDEX : 0U));
    size_t pos = DC_HDR_SIZE;
    const uint32_t off_types = (uint32_t)pos;
    pos += (size_t)b->type_count * DC_TYPE_SIZE;
    const uint32_t off_index = (uint32_t)pos;
    pos += (size_t)b->index_count * DC_INDEX_SIZE;
    const uint32_t off_descs = (uint32_t)pos;
    pos += (size_t)b->desc_count * DC_FIELD_SIZE;
    const uint32_t off_fields = (uint32_t)pos;
    pos += (size_t)b->field_count * idx_w;

    uint32_t off_meta = 0U;
    uint32_t str_size = 0U;
    if (b->has_meta) {
        off_meta = (uint32_t)pos;
        pos += (size_t)b->type_count * DC_TYPE_META_SIZE + (size_t)b->field_count * DC_FIELD_META_SIZE;
        const size_t str_start = pos;
        for (uint16_t t = 0U; t < b->type_count; t++) {
            if (b->types[t].name != NULL) {
                pos += strlen(b->types[t].name) + 1U;
            }
        }
        for (uint16_t f = 0U; f < b->field_count; f++) {
            if (b->field_names[f] != NULL) {
                pos += strlen(b->field_names[f]) + 1U;
            }
        }
        if (pos == str_start) {
            pos += 1U; /* at least one NUL byte for empty string table */
        }
        str_size = (uint32_t)(pos - str_start);
    }
    if (pos > cap) return 0U;
    memset(out, 0, pos);
    memcpy(out, "DCSB", 4U);
    wr16(out + DC_HDR_VERSION, DC_FORMAT_VERSION);
    wr16(out + DC_HDR_FLAGS, flags);
    wr32(out + DC_HDR_TOTAL, (uint32_t)pos);
    wr16(out + DC_HDR_TYPE_COUNT, b->type_count);
    wr16(out + DC_HDR_MAX_DEPTH, b->max_depth);
    wr32(out + DC_HDR_MAX_PAYLOAD, 1024U);
    wr32(out + DC_HDR_TYPES, off_types);
    wr32(out + DC_HDR_INDEX, off_index);
    wr32(out + DC_HDR_INDEX_COUNT, b->index_count);
    wr32(out + DC_HDR_FIELDS, off_fields);
    wr32(out + DC_HDR_FIELD_COUNT, b->field_count);
    wr32(out + DC_HDR_META, off_meta);
    wr32(out + DC_HDR_STRINGS_SIZE, str_size);
    wr32(out + DC_HDR_DESCS, off_descs);
    wr32(out + DC_HDR_DESC_COUNT, b->desc_count);

    for (uint16_t t = 0U; t < b->type_count; t++) {
        uint8_t* e = out + off_types + (size_t)t * DC_TYPE_SIZE;
        wr16(e + DC_T_ID, b->types[t].dtid);
        wr16(e + DC_T_SEED, b->types[t].seed);
        wr16(e + DC_T_FIRST, b->types[t].first);
        e[DC_T_COUNT] = b->types[t].req_cnt;
        e[DC_T_COUNT + 1U] = b->types[t].resp_cnt;
        wr16(e + DC_T_MAX, b->types[t].req_max);
        wr16(e + DC_T_MAX + 2U, b->types[t].resp_max);
        e[DC_T_KIND] = b->types[t].kind;
        e[DC_T_UNION] = b->types[t].flags;
        e[DC_T_TAGS] = b->types[t].tags;
        e[DC_T_DEPTH] = b->types[t].depth;
    }
    for (uint16_t i = 0U; i < b->index_count; i++) {
        uint8_t* x = out + off_index + (size_t)i * DC_INDEX_SIZE;
        x[0] = b->index[i].kind;
        x[1] = 0U;
        wr16(x + 2, b->index[i].dtid);
        wr16(x + 4, b->index[i].type);
    }
    for (uint16_t d = 0U; d < b->desc_count; d++) {
        uint8_t* f = out + off_descs + (size_t)d * DC_FIELD_SIZE;
        f[0] = b->descs[d].code;
        f[1] = b->descs[d].bits;
        f[2] = b->descs[d].flags;
        f[3] = b->descs[d].lbits;
        wr16(f + 4, b->descs[d].max);
        wr16(f + 6, b->descs[d].nested);
    }
    for (uint16_t f = 0U; f < b->field_count; f++) {
        uint8_t* fp = out + off_fields + (size_t)f * idx_w;
        if (idx_w == 2U) wr16(fp, b->fields[f]);
        else fp[0] = (uint8_t)b->fields[f];
    }
    if (b->has_meta) {
        const size_t str_base = (size_t)off_meta + (size_t)b->type_count * DC_TYPE_META_SIZE +
                                (size_t)b->field_count * DC_FIELD_META_SIZE;
        uint32_t soff = 0U;
        for (uint16_t t = 0U; t < b->type_count; t++) {
            uint8_t* m = out + off_meta + (size_t)t * DC_TYPE_META_SIZE;
            wr64(m, b->types[t].sig);
            if (b->types[t].name != NULL) {
                const size_t n = strlen(b->types[t].name) + 1U;
                wr32(m + 8, soff);
                memcpy(out + str_base + soff, b->types[t].name, n);
                soff += (uint32_t)n;
            } else {
                wr32(m + 8, 0xFFFFFFFFU);
            }
        }
        for (uint16_t f = 0U; f < b->field_count; f++) {
            uint8_t* fm = out + off_meta + (size_t)b->type_count * DC_TYPE_META_SIZE +
                          (size_t)f * DC_FIELD_META_SIZE;
            if (b->field_names[f] != NULL) {
                const size_t n = strlen(b->field_names[f]) + 1U;
                wr32(fm, soff);
                memcpy(out + str_base + soff, b->field_names[f], n);
                soff += (uint32_t)n;
            } else {
                wr32(fm, 0xFFFFFFFFU);
            }
        }
    }
    sb_rehash(out, pos);
    return pos;
}

static uint8_t g_blob[4096];
static uint8_t g_mut[4096];

/* Build a valid 3-type schema with metadata for schema_validation & schema_accessors. */
static size_t build_check_schema(bool with_meta)
{
    static sb_t b;
    memset(&b, 0, sizeof b);
    b.max_depth = 3U;
    b.has_meta = with_meta;

    const uint16_t d_bool = sb_add_desc(&b, DC_CODE_BOOL, 1, 0, 0, 0, 0);
    const uint16_t d_u8 = sb_add_desc(&b, DC_CODE_UINT, 8, 0, 0, 0, 0);
    const uint16_t d_i16 = sb_add_desc(&b, DC_CODE_INT, 16, 0, 0, 0, 0);
    const uint16_t d_f16 = sb_add_desc(&b, DC_CODE_FLOAT, 16, 0, 0, 0, 0);
    const uint16_t d_f32 = sb_add_desc(&b, DC_CODE_FLOAT, 32, 0, 0, 0, 0);
    const uint16_t d_f64 = sb_add_desc(&b, DC_CODE_FLOAT, 64, 0, 0, 0, 0);
    const uint16_t d_void = sb_add_desc(&b, DC_CODE_VOID, 4, 0, 0, 0, 0);
    const uint16_t d_stat = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_STATIC, 0, 3, 0);
    const uint16_t d_dyn = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC, 3, 4, 0);
    const uint16_t d_sub = sb_add_desc(&b, DC_CODE_STRUCT, 0, 0, 0, 0, 0);
    const uint16_t d_sub_arr = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_STATIC, 0, 2, 0);

    /* Type 0: message, depth 1, 9 fields (covers all valid primitive codes). */
    b.types[0].dtid = 100U; b.types[0].seed = 0x1111U; b.types[0].first = 0U;
    b.types[0].req_cnt = 9U; b.types[0].resp_cnt = 0U;
    b.types[0].req_max = 32U; b.types[0].kind = DC_KIND_MESSAGE; b.types[0].depth = 1U;
    b.types[0].sig = 0x0102030405060708ULL; b.types[0].name = "t.Leaf";
    sb_add_field(&b, d_bool, "b");
    sb_add_field(&b, d_u8, "u");
    sb_add_field(&b, d_i16, "i");
    sb_add_field(&b, d_f16, "f16");
    sb_add_field(&b, d_f32, "f32");
    sb_add_field(&b, d_f64, "f64");
    sb_add_field(&b, d_void, NULL);
    sb_add_field(&b, d_stat, "sa");
    sb_add_field(&b, d_dyn, "da");

    /* Type 1: message, depth 3, nested struct + struct array, NO_ID, unnamed. */
    b.types[1].dtid = 0U; b.types[1].seed = 0x2222U; b.types[1].first = b.field_count;
    b.types[1].req_cnt = 2U; b.types[1].resp_cnt = 0U;
    b.types[1].req_max = 100U; b.types[1].kind = DC_KIND_MESSAGE;
    b.types[1].flags = DC_TF_NO_ID; b.types[1].depth = 3U;
    b.types[1].sig = 0x1122334455667788ULL; b.types[1].name = NULL;
    sb_add_field(&b, d_sub, "s");
    sb_add_field(&b, d_sub_arr, "arr");

    /* Type 2: service, depth 1, req=2 (union, tag_bits=1), resp=2 (non-union). */
    b.types[2].dtid = 50U; b.types[2].seed = 0x3333U; b.types[2].first = b.field_count;
    b.types[2].req_cnt = 2U; b.types[2].resp_cnt = 2U;
    b.types[2].req_max = 4U; b.types[2].resp_max = 8U;
    b.types[2].kind = DC_KIND_SERVICE; b.types[2].flags = 0x01U; b.types[2].tags = 0x01U;
    b.types[2].depth = 1U; b.types[2].sig = 0xAABBCCDDEEFF0011ULL; b.types[2].name = "t.Svc";
    sb_add_field(&b, d_u8, "a");
    sb_add_field(&b, d_i16, "b");
    sb_add_field(&b, d_u8, "x");
    sb_add_field(&b, d_u8, "y");

    b.type_count = 3U;
    b.index[0].kind = DC_KIND_MESSAGE; b.index[0].dtid = 100U; b.index[0].type = 0U;
    b.index[1].kind = DC_KIND_SERVICE; b.index[1].dtid = 50U; b.index[1].type = 2U;
    b.index_count = 2U;
    return sb_build(&b, g_blob, sizeof g_blob);
}

/* @verifies REQ-CODEC-HLR-001, REQ-CODEC-LLR-001, REQ-CODEC-LLR-002, REQ-CODEC-LLR-003, REQ-CODEC-LLR-004 [normal, robustness] (schema_validation) */
static void schema_validation(void)
{
    const size_t sz = build_check_schema(true);
    DC_CHECK(sz > DC_HDR_SIZE);
    DC_CHECK(dc_schema_check(g_blob, sz) == DC_OK);

    /* Header basics: NULL, short, bad magic, bad version, size mismatch, bad hash. */
    DC_CHECK(dc_schema_check(NULL, sz) == DC_ERR_SCHEMA);
    DC_CHECK(dc_schema_check(g_blob, DC_HDR_SIZE - 1U) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[0] = 'X';
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + DC_HDR_VERSION, 3U);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr32(g_mut + DC_HDR_TOTAL, (uint32_t)(sz - 1U));
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[DC_HDR_SIZE] ^= 0x01U;
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Flags: unknown bit, wrong index width. */
    memcpy(g_mut, g_blob, sz); wr16(g_mut + DC_HDR_FLAGS, dc_rd16(g_mut + DC_HDR_FLAGS) | 0x0004U);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + DC_HDR_FLAGS, dc_rd16(g_mut + DC_HDR_FLAGS) ^ DC_FLAG_WIDE_INDEX);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* max_depth > DC_MAX_DEPTH. */
    memcpy(g_mut, g_blob, sz); wr16(g_mut + DC_HDR_MAX_DEPTH, DC_MAX_DEPTH + 1U);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_DEPTH);

    /* Section range checks (offset > size and offset + len > size for types, index, fields, descs, desc_count). */
    const uint32_t range_hdrs[4] = {DC_HDR_TYPES, DC_HDR_INDEX, DC_HDR_FIELDS, DC_HDR_DESCS};
    for (unsigned i = 0U; i < 4U; i++) {
        memcpy(g_mut, g_blob, sz); wr32(g_mut + range_hdrs[i], (uint32_t)(sz + 1U));
        DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
        memcpy(g_mut, g_blob, sz); wr32(g_mut + range_hdrs[i], (uint32_t)(sz - 1U));
        DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    }
    memcpy(g_mut, g_blob, sz);
    wr32(g_mut + DC_HDR_DESC_COUNT, (DC_SCHEMA_INDEX_BYTES == 2) ? 0x10001U : 0x101U);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Every field_ok() failure path on descriptor 0 (at off_descs). */
    const uint32_t off_descs = dc_rd32(g_blob + DC_HDR_DESCS);
    static const uint8_t bad_descs[][8] = {
        {DC_CODE_BOOL, 2, 0, 0, 0, 0, 0, 0},                     /* bool bits != 1 */
        {DC_CODE_UINT, 0, 0, 0, 0, 0, 0, 0},                     /* uint bits < 1 */
        {DC_CODE_UINT, 65, 0, 0, 0, 0, 0, 0},                    /* uint bits > 64 */
        {DC_CODE_INT, 1, 0, 0, 0, 0, 0, 0},                      /* int bits < 2 */
        {DC_CODE_INT, 65, 0, 0, 0, 0, 0, 0},                     /* int bits > 64 */
        {DC_CODE_FLOAT, 8, 0, 0, 0, 0, 0, 0},                    /* float bits != 16/32/64 */
        {DC_CODE_VOID, 0, 0, 0, 0, 0, 0, 0},                     /* void bits < 1 */
        {DC_CODE_VOID, 65, 0, 0, 0, 0, 0, 0},                    /* void bits > 64 */
        {DC_CODE_VOID, 4, DC_FF_STATIC, 0, 1, 0, 0, 0},          /* void static */
        {DC_CODE_VOID, 4, DC_FF_DYNAMIC, 1, 1, 0, 0, 0},         /* void dynamic */
        {DC_CODE_STRUCT, 0, 0, 0, 0, 0, 99, 0},                  /* struct target >= types */
        {99, 8, 0, 0, 0, 0, 0, 0},                               /* unknown code */
        {DC_CODE_UINT, 8, DC_FF_STATIC | DC_FF_DYNAMIC, 2, 2, 0, 0, 0}, /* both static & dynamic */
        {DC_CODE_UINT, 8, DC_FF_STATIC, 0, 0, 0, 0, 0},          /* static max == 0 */
        {DC_CODE_UINT, 8, DC_FF_DYNAMIC, 1, 0, 0, 0, 0},         /* dynamic max == 0 */
        {DC_CODE_UINT, 8, DC_FF_DYNAMIC, 2, 4, 0, 0, 0},         /* dynamic wrong lbits */
    };
    for (unsigned i = 0U; i < sizeof bad_descs / sizeof bad_descs[0]; i++) {
        memcpy(g_mut, g_blob, sz);
        memcpy(g_mut + off_descs, bad_descs[i], 8U);
        sb_rehash(g_mut, sz);
        DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    }

    /* Metadata range / strings_size == 0 / non-NUL terminator / bad field name / bad type name. */
    const uint32_t off_meta = dc_rd32(g_blob + DC_HDR_META);
    const uint32_t str_sz = dc_rd32(g_blob + DC_HDR_STRINGS_SIZE);
    const uint32_t types_cnt = dc_rd16(g_blob + DC_HDR_TYPE_COUNT);
    const uint32_t f_cnt = dc_rd32(g_blob + DC_HDR_FIELD_COUNT);
    const uint32_t off_strings = off_meta + types_cnt * DC_TYPE_META_SIZE + f_cnt * DC_FIELD_META_SIZE;
    memcpy(g_mut, g_blob, sz); wr32(g_mut + DC_HDR_META, (uint32_t)(sz + 1U));
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr32(g_mut + DC_HDR_STRINGS_SIZE, 0U);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_strings + str_sz - 1U] = 'Z'; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr32(g_mut + off_meta + types_cnt * DC_TYPE_META_SIZE, str_sz); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr32(g_mut + off_meta + 8U, str_sz); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Field descriptor index >= desc_count. */
    const uint32_t off_fields = dc_rd32(g_blob + DC_HDR_FIELDS);
    memcpy(g_mut, g_blob, sz);
    if (DC_SCHEMA_INDEX_BYTES == 2) wr16(g_mut + off_fields, 99U);
    else g_mut[off_fields] = 99U;
    sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Type entry checks: kind>1, bad flags, depth==0, depth>max_depth, msg with resp count / resp union,
     * field range OOB, union count<2, union wrong tag_bits, non-union tag_bits!=0,
     * nested service, nested depth too small (scalar + array). */
    const uint32_t off_types = dc_rd32(g_blob + DC_HDR_TYPES);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_KIND] = 2U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_UNION] = 0x80U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_DEPTH] = 0U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_DEPTH] = 9U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_COUNT + 1U] = 1U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_types + DC_T_UNION] = 0x02U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + off_types + DC_T_FIRST, 99U); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    /* Service type 2 req union: count=1 (<2), wrong tag_bits=2, non-union resp with tag_bits!=0. */
    const uint32_t t2 = off_types + 2U * DC_TYPE_SIZE;
    memcpy(g_mut, g_blob, sz); g_mut[t2 + DC_T_COUNT] = 1U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[t2 + DC_T_TAGS] = 0x02U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[t2 + DC_T_TAGS] = 0x11U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    /* Nested struct checks on type 1 (which has d_sub at desc 9 and d_sub_arr at desc 10). */
    const uint32_t t1 = off_types + 1U * DC_TYPE_SIZE;
    /* Nested struct pointing to service type 2 -> invalid. */
    memcpy(g_mut, g_blob, sz); wr16(g_mut + off_descs + 9U * DC_FIELD_SIZE + 6U, 2U); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    /* Depth violation for scalar struct (depth=1 needs child(1)+1=2) and array struct (depth=2 needs child(1)+2=3). */
    memcpy(g_mut, g_blob, sz); g_mut[t1 + DC_T_DEPTH] = 1U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[t1 + DC_T_DEPTH] = 2U; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Index checks: target >= types, kind mismatch, DC_TF_NO_ID on target, dtid mismatch, unsorted. */
    const uint32_t off_index = dc_rd32(g_blob + DC_HDR_INDEX);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + off_index + 4U, 99U); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); g_mut[off_index] = DC_KIND_SERVICE; sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + off_index + 4U, 1U); wr16(g_mut + off_index + 2U, 0U); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    memcpy(g_mut, g_blob, sz); wr16(g_mut + off_index + 2U, 101U); sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);
    /* Duplicate / unsorted index entries (entry 1 == entry 0). */
    memcpy(g_mut, g_blob, sz);
    memcpy(g_mut + off_index + DC_INDEX_SIZE, g_mut + off_index, DC_INDEX_SIZE);
    sb_rehash(g_mut, sz);
    DC_CHECK(dc_schema_check(g_mut, sz) == DC_ERR_SCHEMA);

    /* Valid schema without metadata. */
    const size_t sz_nometa = build_check_schema(false);
    DC_CHECK(dc_schema_check(g_blob, sz_nometa) == DC_OK);
}

/* @verifies REQ-CODEC-HLR-001, REQ-CODEC-LLR-005 [normal, robustness] (schema_accessors) */
static void schema_accessors(void)
{
    const size_t sz = build_check_schema(true);
    DC_CHECK(dc_schema_check(g_blob, sz) == DC_OK);
    const dc_schema_t s = {g_blob, (uint32_t)sz, NULL, 0U};

    DC_CHECK(dc_type_count(&s) == 3U);
    DC_CHECK(dc_type_find(&s, DC_KIND_MESSAGE, 100U) == 0);
    DC_CHECK(dc_type_find(&s, DC_KIND_SERVICE, 50U) == 2);
    DC_CHECK(dc_type_find(&s, DC_KIND_MESSAGE, 99U) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_type_find(&s, DC_KIND_MESSAGE, 101U) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_type_find(&s, DC_KIND_SERVICE, 99U) == DC_ERR_ARGUMENT);

    DC_CHECK(dc_type_signature(&s, 0U) == 0x0102030405060708ULL);
    DC_CHECK(dc_type_crc_seed(&s, 0U) == 0x1111U);
    DC_CHECK(dc_type_id(&s, 0U) == 100);
    DC_CHECK(dc_type_id(&s, 1U) == -1);
    DC_CHECK(dc_type_kind(&s, 0U) == DC_KIND_MESSAGE);
    DC_CHECK(dc_type_kind(&s, 2U) == DC_KIND_SERVICE);
    DC_CHECK(dc_type_max_size(&s, 2U, DC_PART_REQUEST) == 4U);
    DC_CHECK(dc_type_max_size(&s, 2U, DC_PART_RESPONSE) == 8U);
    DC_CHECK(dc_type_name(&s, 0U) != NULL && strcmp(dc_type_name(&s, 0U), "t.Leaf") == 0);
    DC_CHECK(dc_type_name(&s, 1U) == NULL); /* unnamed 0xFFFFFFFF */

    /* Without metadata: signature == 0, name == NULL. */
    const size_t sz2 = build_check_schema(false);
    const dc_schema_t s2 = {g_blob, (uint32_t)sz2, NULL, 0U};
    DC_CHECK(dc_type_signature(&s2, 0U) == 0ULL);
    DC_CHECK(dc_type_name(&s2, 0U) == NULL);
}

/* ---- Interpreter test structs and schema ---- */

typedef struct {
    bool b;
    uint8_t u5_sat;
    uint8_t u5_tr;
    uint16_t u16;
    uint32_t u32;
    uint64_t u64;
    int8_t i4_sat;
    int8_t i4_tr;
    int16_t i16;
    int32_t i32;
    int64_t i64;
    float f16_sat;
    float f16_tr;
    float f32;
    double f64;
} test_scalars_t;

typedef struct {
    uint8_t a;
    uint8_t b;
} test_pair_t;

typedef struct {
    uint8_t stat_bytes[4];
    struct { uint8_t len; int8_t data[4]; } dyn_i8;
    bool pad1; /* makes next dynamic byte array unaligned! */
    struct { uint8_t len; uint8_t data[4]; } unaligned_u8;
    struct { uint16_t len; uint8_t data[4]; } len16_u8;
    struct { uint16_t len; uint8_t data[4]; } len32_u8;
    struct { uint8_t len; uint16_t data[4]; } tao_u16;
} test_arrays_t;

typedef struct {
    uint8_t tag;
    union {
        uint8_t v0;
        test_pair_t v1;
        int16_t v2;
    } u;
} test_union_t;

typedef struct {
    test_pair_t one;
    test_pair_t fixed[2];
    struct { uint8_t len; test_pair_t data[3]; } dyn_pairs;
} test_comp_req_t;

typedef struct {
    uint8_t hdr;
    struct { uint8_t len; test_pair_t data[2]; } items;
} test_open_tao_t;

typedef struct {
    uint8_t tag;
    union {
        uint8_t a;
        struct { uint8_t len; uint8_t data[4]; } bytes;
    } u;
} test_probe_elem_t;

typedef struct {
    struct { uint8_t len; test_probe_elem_t data[2]; } items;
} test_open_union_t;

static dc_field_layout_t g_layouts[64];
static uint8_t g_codec_blob[4096];

static dc_schema_t build_codec_schema(void)
{
    static sb_t b;
    memset(&b, 0, sizeof b);
    memset(g_layouts, 0, sizeof g_layouts);
    b.max_depth = 6U;
    b.has_meta = false;

    const uint16_t d_bool = sb_add_desc(&b, DC_CODE_BOOL, 1, 0, 0, 0, 0);
    const uint16_t d_u5_s = sb_add_desc(&b, DC_CODE_UINT, 5, 0, 0, 0, 0);
    const uint16_t d_u5_t = sb_add_desc(&b, DC_CODE_UINT, 5, DC_FF_TRUNCATED, 0, 0, 0);
    const uint16_t d_u8 = sb_add_desc(&b, DC_CODE_UINT, 8, 0, 0, 0, 0);
    const uint16_t d_u16 = sb_add_desc(&b, DC_CODE_UINT, 16, 0, 0, 0, 0);
    const uint16_t d_u32 = sb_add_desc(&b, DC_CODE_UINT, 32, 0, 0, 0, 0);
    const uint16_t d_u64 = sb_add_desc(&b, DC_CODE_UINT, 64, 0, 0, 0, 0);
    const uint16_t d_i4_s = sb_add_desc(&b, DC_CODE_INT, 4, 0, 0, 0, 0);
    const uint16_t d_i4_t = sb_add_desc(&b, DC_CODE_INT, 4, DC_FF_TRUNCATED, 0, 0, 0);
    const uint16_t d_i16 = sb_add_desc(&b, DC_CODE_INT, 16, 0, 0, 0, 0);
    const uint16_t d_i32 = sb_add_desc(&b, DC_CODE_INT, 32, 0, 0, 0, 0);
    const uint16_t d_i64 = sb_add_desc(&b, DC_CODE_INT, 64, 0, 0, 0, 0);
    const uint16_t d_f16_s = sb_add_desc(&b, DC_CODE_FLOAT, 16, 0, 0, 0, 0);
    const uint16_t d_f16_t = sb_add_desc(&b, DC_CODE_FLOAT, 16, DC_FF_TRUNCATED, 0, 0, 0);
    const uint16_t d_f32_s = sb_add_desc(&b, DC_CODE_FLOAT, 32, 0, 0, 0, 0);
    const uint16_t d_f32_t = sb_add_desc(&b, DC_CODE_FLOAT, 32, DC_FF_TRUNCATED, 0, 0, 0);
    const uint16_t d_f64 = sb_add_desc(&b, DC_CODE_FLOAT, 64, 0, 0, 0, 0);
    const uint16_t d_void3 = sb_add_desc(&b, DC_CODE_VOID, 3, 0, 0, 0, 0);

    const uint16_t d_stat_u8_4 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_STATIC, 0, 4, 0);
    const uint16_t d_dyn_i8_4 = sb_add_desc(&b, DC_CODE_INT, 8, DC_FF_DYNAMIC, 3, 4, 0);
    const uint16_t d_dyn_u8_4 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC, 3, 4, 0);
    const uint16_t d_dyn_u8_300 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC, 9, 300, 0);
    const uint16_t d_dyn_u8_65535 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC, 16, 65535, 0);
    const uint16_t d_tao_u16_4 = sb_add_desc(&b, DC_CODE_UINT, 16, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 3, 4, 0);

    const uint16_t d_pair = sb_add_desc(&b, DC_CODE_STRUCT, 0, 0, 0, 0, 1);
    const uint16_t d_pair_stat2 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_STATIC, 0, 2, 1);
    const uint16_t d_pair_dyn3 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 2, 3, 1);
    const uint16_t d_pair_open2 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 2, 2, 1);
    const uint16_t d_probe_open2 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 2, 2, 5);
    const uint16_t d_dyn_u8_4_tao = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC, 3, 4, 0);

    uint16_t fi;

    /* Type 0: test_scalars_t (16 fields + 1 void). */
    b.types[0].dtid = 1000U; b.types[0].first = b.field_count; b.types[0].req_cnt = 16U;
    b.types[0].req_max = 64U; b.types[0].kind = DC_KIND_MESSAGE; b.types[0].depth = 1U;
    fi = sb_add_field(&b, d_bool, NULL);  g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, b);
    fi = sb_add_field(&b, d_u5_s, NULL);  g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, u5_sat);
    fi = sb_add_field(&b, d_u5_t, NULL);  g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, u5_tr);
    fi = sb_add_field(&b, d_u16, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, u16);
    fi = sb_add_field(&b, d_u32, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, u32);
    fi = sb_add_field(&b, d_u64, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, u64);
    fi = sb_add_field(&b, d_i4_s, NULL);  g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, i4_sat);
    fi = sb_add_field(&b, d_i4_t, NULL);  g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, i4_tr);
    fi = sb_add_field(&b, d_i16, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, i16);
    fi = sb_add_field(&b, d_i32, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, i32);
    fi = sb_add_field(&b, d_i64, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, i64);
    fi = sb_add_field(&b, d_f16_s, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, f16_sat);
    fi = sb_add_field(&b, d_f16_t, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, f16_tr);
    fi = sb_add_field(&b, d_f32_s, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, f32);
    fi = sb_add_field(&b, d_f64, NULL);   g_layouts[fi].offset = (uint16_t)offsetof(test_scalars_t, f64);
    fi = sb_add_field(&b, d_void3, NULL); (void)fi;

    /* Type 1: test_pair_t (2 bytes). */
    b.types[1].dtid = 1001U; b.types[1].first = b.field_count; b.types[1].req_cnt = 2U;
    b.types[1].req_max = 2U; b.types[1].kind = DC_KIND_MESSAGE; b.types[1].depth = 1U;
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_pair_t, a);
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_pair_t, b);

    /* Type 2: test_arrays_t (all array kinds + len_size 1/2/4 + aligned/unaligned byte arrays + scalar TAO). */
    b.types[2].dtid = 1002U; b.types[2].first = b.field_count; b.types[2].req_cnt = 7U;
    b.types[2].req_max = 64U; b.types[2].kind = DC_KIND_MESSAGE; b.types[2].depth = 1U;
    fi = sb_add_field(&b, d_stat_u8_4, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, stat_bytes);
    g_layouts[fi].stride = 1U;
    fi = sb_add_field(&b, d_dyn_i8_4, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, dyn_i8);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_arrays_t, dyn_i8.data) - offsetof(test_arrays_t, dyn_i8));
    g_layouts[fi].stride = 1U;
    fi = sb_add_field(&b, d_bool, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, pad1);
    fi = sb_add_field(&b, d_dyn_u8_4, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, unaligned_u8);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_arrays_t, unaligned_u8.data) - offsetof(test_arrays_t, unaligned_u8));
    g_layouts[fi].stride = 1U;
    fi = sb_add_field(&b, d_dyn_u8_300, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, len16_u8);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_arrays_t, len16_u8.data) - offsetof(test_arrays_t, len16_u8));
    g_layouts[fi].stride = 1U;
    fi = sb_add_field(&b, d_dyn_u8_65535, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, len32_u8);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_arrays_t, len32_u8.data) - offsetof(test_arrays_t, len32_u8));
    g_layouts[fi].stride = 1U;
    fi = sb_add_field(&b, d_tao_u16_4, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_arrays_t, tao_u16);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_arrays_t, tao_u16.data) - offsetof(test_arrays_t, tao_u16));
    g_layouts[fi].stride = 2U;

    /* Type 3: Service: req = test_comp_req_t, resp = test_union_t (3-field union, tag_bits=2). */
    b.types[3].dtid = 10U; b.types[3].first = b.field_count;
    b.types[3].req_cnt = 3U; b.types[3].resp_cnt = 3U;
    b.types[3].req_max = 32U; b.types[3].resp_max = 8U;
    b.types[3].kind = DC_KIND_SERVICE; b.types[3].flags = 0x02U; b.types[3].tags = 0x20U;
    b.types[3].depth = 3U;
    fi = sb_add_field(&b, d_pair, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_comp_req_t, one);
    fi = sb_add_field(&b, d_pair_stat2, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_comp_req_t, fixed);
    g_layouts[fi].stride = (uint16_t)sizeof(test_pair_t);
    fi = sb_add_field(&b, d_pair_dyn3, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_comp_req_t, dyn_pairs);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_comp_req_t, dyn_pairs.data) - offsetof(test_comp_req_t, dyn_pairs));
    g_layouts[fi].stride = (uint16_t)sizeof(test_pair_t);
    /* Response union fields. */
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_union_t, u.v0);
    fi = sb_add_field(&b, d_pair, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_union_t, u.v1);
    fi = sb_add_field(&b, d_i16, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_union_t, u.v2);

    /* Type 4: test_open_tao_t (1-byte hdr + open-TAO Pair[<=2]). */
    b.types[4].dtid = 1004U; b.types[4].first = b.field_count; b.types[4].req_cnt = 2U;
    b.types[4].req_max = 16U; b.types[4].kind = DC_KIND_MESSAGE; b.types[4].depth = 3U;
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_open_tao_t, hdr);
    fi = sb_add_field(&b, d_pair_open2, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_open_tao_t, items);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_open_tao_t, items.data) - offsetof(test_open_tao_t, items));
    g_layouts[fi].stride = (uint16_t)sizeof(test_pair_t);

    /* Type 5: test_probe_elem_t (2-field union: uint8 or dyn uint8[<=4] - tests probing inside union + dyn array). */
    b.types[5].dtid = 1005U; b.types[5].first = b.field_count; b.types[5].req_cnt = 2U;
    b.types[5].req_max = 8U; b.types[5].kind = DC_KIND_MESSAGE;
    b.types[5].flags = 0x01U; b.types[5].tags = 0x01U; b.types[5].depth = 1U;
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = (uint16_t)offsetof(test_probe_elem_t, u.a);
    fi = sb_add_field(&b, d_dyn_u8_4_tao, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_probe_elem_t, u.bytes);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_probe_elem_t, u.bytes.data) - offsetof(test_probe_elem_t, u.bytes));
    g_layouts[fi].stride = 1U;

    /* Type 6: test_open_union_t (open-TAO of test_probe_elem_t[<=2] + also covers f32 truncated in type 7). */
    b.types[6].dtid = 1006U; b.types[6].first = b.field_count; b.types[6].req_cnt = 1U;
    b.types[6].req_max = 32U; b.types[6].kind = DC_KIND_MESSAGE; b.types[6].depth = 3U;
    fi = sb_add_field(&b, d_probe_open2, NULL);
    g_layouts[fi].offset = (uint16_t)offsetof(test_open_union_t, items);
    g_layouts[fi].data_offset = (uint16_t)(offsetof(test_open_union_t, items.data) - offsetof(test_open_union_t, items));
    g_layouts[fi].stride = (uint16_t)sizeof(test_probe_elem_t);

    /* Type 7: single float32 truncated + byte-aligned dyn uint8[<=4] (for fast-path aligned dyn copy + f32 trunc). */
    b.types[7].dtid = 1007U; b.types[7].first = b.field_count; b.types[7].req_cnt = 2U;
    b.types[7].req_max = 16U; b.types[7].kind = DC_KIND_MESSAGE; b.types[7].depth = 1U;
    fi = sb_add_field(&b, d_f32_t, NULL); g_layouts[fi].offset = 0U;
    fi = sb_add_field(&b, d_stat_u8_4, NULL); g_layouts[fi].offset = 4U; g_layouts[fi].stride = 1U;

    /* Type 8: single byte-aligned dyn uint8[<=4] at bit 0 (for fast-path aligned TAO byte copy). */
    b.types[8].dtid = 1008U; b.types[8].first = b.field_count; b.types[8].req_cnt = 1U;
    b.types[8].req_max = 8U; b.types[8].kind = DC_KIND_MESSAGE; b.types[8].depth = 1U;
    const uint16_t d_tao_u8_4 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 3, 4, 0);
    fi = sb_add_field(&b, d_tao_u8_4, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].data_offset = 1U; g_layouts[fi].stride = 1U;

    /* Type 9: 2-element open-TAO whose element is Type 8 (for byte-array fast-path under probing!). */
    const uint16_t d_t8_open1 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 1, 1, 8);
    b.types[9].dtid = 1009U; b.types[9].first = b.field_count; b.types[9].req_cnt = 1U;
    b.types[9].req_max = 16U; b.types[9].kind = DC_KIND_MESSAGE; b.types[9].depth = 3U;
    fi = sb_add_field(&b, d_t8_open1, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].data_offset = 1U; g_layouts[fi].stride = 5U;

    /* Type 10: 1-element static array of Type 7 (to hit aligned static byte copy inside probe via Type 11). */
    const uint16_t d_stat_i8_2 = sb_add_desc(&b, DC_CODE_INT, 8, DC_FF_STATIC, 0, 2, 0);
    b.types[10].dtid = 1010U; b.types[10].first = b.field_count; b.types[10].req_cnt = 1U;
    b.types[10].req_max = 4U; b.types[10].kind = DC_KIND_MESSAGE; b.types[10].depth = 1U;
    fi = sb_add_field(&b, d_stat_i8_2, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].stride = 1U;

    const uint16_t d_t10_open1 = sb_add_desc(&b, DC_CODE_STRUCT, 0, DC_FF_DYNAMIC | DC_FF_TAO_ELIGIBLE, 1, 1, 10);
    b.types[11].dtid = 1011U; b.types[11].first = b.field_count; b.types[11].req_cnt = 1U;
    b.types[11].req_max = 8U; b.types[11].kind = DC_KIND_MESSAGE; b.types[11].depth = 3U;
    fi = sb_add_field(&b, d_t10_open1, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].data_offset = 1U; g_layouts[fi].stride = 2U;

    /* Type 12: u8 + void8 (cleanly triggers void short payload on 1-byte input). */
    const uint16_t d_void8 = sb_add_desc(&b, DC_CODE_VOID, 8, 0, 0, 0, 0);
    b.types[12].dtid = 1012U; b.types[12].first = b.field_count; b.types[12].req_cnt = 2U;
    b.types[12].req_max = 4U; b.types[12].kind = DC_KIND_MESSAGE; b.types[12].depth = 1U;
    fi = sb_add_field(&b, d_u8, NULL); g_layouts[fi].offset = 0U;
    fi = sb_add_field(&b, d_void8, NULL); (void)fi;

    /* Type 13: static struct array Pair[2] as last field (a->tao == 1 with count == 2; also closed array recover_short). */
    b.types[13].dtid = 1013U; b.types[13].first = b.field_count; b.types[13].req_cnt = 1U;
    b.types[13].req_max = 8U; b.types[13].kind = DC_KIND_MESSAGE; b.types[13].depth = 3U;
    fi = sb_add_field(&b, d_pair_stat2, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].stride = (uint16_t)sizeof(test_pair_t);

    /* Type 14: 8-bit static array with stride == 2 (non-contiguous storage, bypasses 1-byte bulk copy). */
    const uint16_t d_stat_u8_2 = sb_add_desc(&b, DC_CODE_UINT, 8, DC_FF_STATIC, 0, 2, 0);
    b.types[14].dtid = 1014U; b.types[14].first = b.field_count; b.types[14].req_cnt = 1U;
    b.types[14].req_max = 4U; b.types[14].kind = DC_KIND_MESSAGE; b.types[14].depth = 1U;
    fi = sb_add_field(&b, d_stat_u8_2, NULL);
    g_layouts[fi].offset = 0U; g_layouts[fi].stride = 2U;

    b.type_count = 15U;
    const size_t sz = sb_build(&b, g_codec_blob, sizeof g_codec_blob);
    dc_schema_t s = {g_codec_blob, (uint32_t)sz, g_layouts, 1U};
    return s;
}

/* @verifies REQ-CODEC-HLR-002, REQ-CODEC-LLR-006, REQ-CODEC-LLR-007, REQ-CODEC-LLR-008, REQ-CODEC-LLR-009 [normal, robustness] (interp_struct_codec) */
static void interp_struct_codec(void)
{
    const dc_schema_t s = build_codec_schema();
    DC_CHECK(dc_schema_check(s.blob, s.size) == DC_OK);

    /* 1. Scalars: saturation clamping (below min, above max, in range), truncation, bool, floats, void. */
    uint8_t wire[128];
    test_scalars_t in, out;
    memset(&in, 0, sizeof in);
    in.b = true;
    in.u5_sat = 200U;      /* saturates to 31 */
    in.u5_tr = 0xFFU;      /* truncates to 31 */
    in.u16 = 0xBEEFU;
    in.u32 = 0x12345678U;
    in.u64 = 0x0123456789ABCDEFULL;
    in.i4_sat = -50;       /* saturates to -8 */
    in.i4_tr = 0x15;       /* truncates low 4 bits = 5 */
    in.i16 = -1234;
    in.i32 = -123456;
    in.i64 = -0x0123456789ABCDEFLL;
    in.f16_sat = 100000.0f; /* saturates to 65504 */
    in.f16_tr = 100000.0f;  /* overflows to +Inf */
    in.f32 = -3.25f;
    in.f64 = 1.5;

    int32_t n = dc_encode(&s, 0U, DC_PART_MESSAGE, &in, wire, sizeof wire, true);
    DC_CHECK(n > 0);
    memset(&out, 0, sizeof out);
    DC_CHECK(dc_decode(&s, 0U, DC_PART_MESSAGE, wire, (size_t)n, &out, true) == n);
    DC_CHECK(out.b == true && out.u5_sat == 31U && out.u5_tr == 31U);
    DC_CHECK(out.u16 == 0xBEEFU && out.u32 == 0x12345678U && out.u64 == 0x0123456789ABCDEFULL);
    DC_CHECK(out.i4_sat == -8 && out.i4_tr == 5 && out.i16 == -1234 && out.i32 == -123456 && out.i64 == in.i64);
    DC_CHECK(out.f16_sat == 65504.0f && dc_f32_bits(out.f16_tr) == 0x7F800000U);
    DC_CHECK(out.f32 == -3.25f && out.f64 == 1.5);

    /* Second scalars pass: bool=false, in-range u5, i4 > max saturating to +7, positive i16/i32/i64. */
    memset(&in, 0, sizeof in);
    in.b = false;
    in.u5_sat = 7U;
    in.i4_sat = 50; /* saturates to +7 */
    in.i4_tr = -1;
    in.i16 = 42;
    in.i32 = 42;
    in.i64 = 42;
    n = dc_encode(&s, 0U, DC_PART_MESSAGE, &in, wire, sizeof wire, false);
    DC_CHECK(n > 0);
    DC_CHECK(dc_decode(&s, 0U, DC_PART_MESSAGE, wire, (size_t)n, &out, false) == n);
    DC_CHECK(out.b == false && out.u5_sat == 7U && out.i4_sat == 7 && out.i4_tr == -1 && out.i64 == 42);

    /* Third scalars pass: i4_sat in range (0). */
    in.i4_sat = 0;
    n = dc_encode(&s, 0U, DC_PART_MESSAGE, &in, wire, sizeof wire, true);
    DC_CHECK(n > 0 && dc_decode(&s, 0U, DC_PART_MESSAGE, wire, (size_t)n, &out, true) == n && out.i4_sat == 0);

    /* 2. Arrays: aligned byte bulk copy, unaligned byte loop, len_size 1/2/4, TAO scalar array (both TAO=1 and TAO=0). */
    test_arrays_t ain, aout;
    memset(&ain, 0, sizeof ain);
    ain.stat_bytes[0] = 10U; ain.stat_bytes[1] = 20U; ain.stat_bytes[2] = 30U; ain.stat_bytes[3] = 40U;
    ain.dyn_i8.len = 2U; ain.dyn_i8.data[0] = -5; ain.dyn_i8.data[1] = 7;
    ain.pad1 = true;
    ain.unaligned_u8.len = 2U; ain.unaligned_u8.data[0] = 0xAAU; ain.unaligned_u8.data[1] = 0x55U;
    ain.len16_u8.len = 2U; ain.len16_u8.data[0] = 1U; ain.len16_u8.data[1] = 2U;
    ain.len32_u8.len = 1U; ain.len32_u8.data[0] = 9U;
    ain.tao_u16.len = 3U; ain.tao_u16.data[0] = 0x1111U; ain.tao_u16.data[1] = 0x2222U; ain.tao_u16.data[2] = 0x3333U;
    for (int tao = 0; tao <= 1; tao++) {
        n = dc_encode(&s, 2U, DC_PART_MESSAGE, &ain, wire, sizeof wire, tao != 0);
        DC_CHECK(n > 0);
        memset(&aout, 0, sizeof aout);
        DC_CHECK(dc_decode(&s, 2U, DC_PART_MESSAGE, wire, (size_t)n, &aout, tao != 0) == n);
        DC_CHECK(memcmp(aout.stat_bytes, ain.stat_bytes, 4U) == 0);
        DC_CHECK(aout.dyn_i8.len == 2U && aout.dyn_i8.data[0] == -5 && aout.dyn_i8.data[1] == 7);
        DC_CHECK(aout.unaligned_u8.len == 2U && aout.unaligned_u8.data[1] == 0x55U);
        DC_CHECK(aout.len16_u8.len == 2U && aout.len32_u8.len == 1U);
        DC_CHECK(aout.tao_u16.len == 3U && aout.tao_u16.data[2] == 0x3333U);
    }

    /* 3. Service request (nested struct + static & dynamic struct arrays) and response (tagged union). */
    test_comp_req_t req, req_out;
    memset(&req, 0, sizeof req);
    req.one.a = 1U; req.one.b = 2U;
    req.fixed[0].a = 3U; req.fixed[0].b = 4U;
    req.fixed[1].a = 5U; req.fixed[1].b = 6U;
    req.dyn_pairs.len = 2U;
    req.dyn_pairs.data[0].a = 7U; req.dyn_pairs.data[0].b = 8U;
    req.dyn_pairs.data[1].a = 9U; req.dyn_pairs.data[1].b = 10U;
    for (int tao = 0; tao <= 1; tao++) {
        n = dc_encode(&s, 3U, DC_PART_REQUEST, &req, wire, sizeof wire, tao != 0);
        DC_CHECK(n > 0);
        memset(&req_out, 0, sizeof req_out);
        DC_CHECK(dc_decode(&s, 3U, DC_PART_REQUEST, wire, (size_t)n, &req_out, tao != 0) == n);
        DC_CHECK(req_out.dyn_pairs.len == 2U && req_out.dyn_pairs.data[1].b == 10U);
    }
    test_union_t resp, resp_out;
    memset(&resp, 0, sizeof resp);
    resp.tag = 1U; resp.u.v1.a = 0xABU; resp.u.v1.b = 0xCDU;
    n = dc_encode(&s, 3U, DC_PART_RESPONSE, &resp, wire, sizeof wire, true);
    DC_CHECK(n > 0);
    memset(&resp_out, 0, sizeof resp_out);
    DC_CHECK(dc_decode(&s, 3U, DC_PART_RESPONSE, wire, (size_t)n, &resp_out, true) == n);
    DC_CHECK(resp_out.tag == 1U && resp_out.u.v1.a == 0xABU && resp_out.u.v1.b == 0xCDU);

    /* 4. Open-TAO compound array:
     *    - exact 2 items (max=2) -> normal stop (remaining bits < 8)
     *    - 2 items + 1 trailing partial byte (1 < 2 bytes) -> probe triggers recover_short & keeps 2 items!
     *    - 3 complete items (exceeds max=2) -> probe finishes complete 3rd item -> DC_ERR_ARRAY_LENGTH!
     *    - 1 item + 1 trailing partial byte -> recover_short drops partial 2nd item & keeps 1 item! */
    const uint8_t open_exact[5] = {0x99U, 1U, 2U, 3U, 4U};
    test_open_tao_t ot;
    memset(&ot, 0, sizeof ot);
    DC_CHECK(dc_decode(&s, 4U, DC_PART_MESSAGE, open_exact, sizeof open_exact, &ot, true) == 5);
    DC_CHECK(ot.hdr == 0x99U && ot.items.len == 2U && ot.items.data[1].b == 4U);

    const uint8_t open_probe_partial[6] = {0x99U, 1U, 2U, 3U, 4U, 0xFFU};
    memset(&ot, 0, sizeof ot);
    DC_CHECK(dc_decode(&s, 4U, DC_PART_MESSAGE, open_probe_partial, sizeof open_probe_partial, &ot, true) == 5);
    DC_CHECK(ot.items.len == 2U);

    const uint8_t open_too_many[7] = {0x99U, 1U, 2U, 3U, 4U, 5U, 6U};
    DC_CHECK(dc_decode(&s, 4U, DC_PART_MESSAGE, open_too_many, sizeof open_too_many, &ot, true) == DC_ERR_ARRAY_LENGTH);

    const uint8_t open_partial1[4] = {0x99U, 1U, 2U, 0xEEU};
    memset(&ot, 0, sizeof ot);
    DC_CHECK(dc_decode(&s, 4U, DC_PART_MESSAGE, open_partial1, sizeof open_partial1, &ot, true) == 3);
    DC_CHECK(ot.items.len == 1U && ot.items.data[0].b == 2U);

    /* 5. Probing inside union + dynamic array (Type 6: open-TAO of test_probe_elem_t[<=2])
     *    and probing inside aligned byte-array fast path (Type 11: open-TAO of int8[2][<=1]). */
    test_open_union_t ou;
    memset(&ou, 0, sizeof ou);
    ou.items.len = 2U;
    ou.items.data[0].tag = 0U; ou.items.data[0].u.a = 0x11U;
    ou.items.data[1].tag = 1U; ou.items.data[1].u.bytes.len = 1U; ou.items.data[1].u.bytes.data[0] = 0x22U;
    n = dc_encode(&s, 6U, DC_PART_MESSAGE, &ou, wire, sizeof wire, true);
    DC_CHECK(n > 0);
    /* Write 3rd element starting at bit 21: tag=1 (1 bit) + dyn len=3 (3 bits) -> 0 bytes left -> partial! */
    dc_wr_u32(wire, 21, 0x0BU, 4U); /* bits 21..24: 1 (tag=1), 011 (len=3), missing 3 bytes */
    test_open_union_t ou_out;
    memset(&ou_out, 0, sizeof ou_out);
    DC_CHECK(dc_decode(&s, 6U, DC_PART_MESSAGE, wire, 4U, &ou_out, true) >= 0);
    DC_CHECK(ou_out.items.len == 2U && ou_out.items.data[1].tag == 1U);

    /* Aligned byte-array fast-path decode during probing (Type 11: max 1 of int8[2], feed 3 bytes -> 1 full + 1 partial). */
    const uint8_t aligned_probe[3] = {1U, 2U, 3U};
    uint8_t t11_out[8];
    DC_CHECK(dc_decode(&s, 11U, DC_PART_MESSAGE, aligned_probe, sizeof aligned_probe, t11_out, true) == 2);
    DC_CHECK(t11_out[0] == 1U);
    /* Aligned byte-array fast-path decode during probing when complete 2nd item fits -> DC_ERR_ARRAY_LENGTH! */
    const uint8_t aligned_probe_full[4] = {1U, 2U, 3U, 4U};
    DC_CHECK(dc_decode(&s, 11U, DC_PART_MESSAGE, aligned_probe_full, sizeof aligned_probe_full, t11_out, true) ==
             DC_ERR_ARRAY_LENGTH);

    /* Aligned TAO dynamic byte-array fast path (Type 8): encode + decode. */
    struct { uint8_t len; uint8_t data[4]; } b8 = {3U, {0x11U, 0x22U, 0x33U, 0U}}, b8_out;
    n = dc_encode(&s, 8U, DC_PART_MESSAGE, &b8, wire, sizeof wire, true);
    DC_CHECK(n == 3);
    memset(&b8_out, 0, sizeof b8_out);
    DC_CHECK(dc_decode(&s, 8U, DC_PART_MESSAGE, wire, 3U, &b8_out, true) == 3);
    DC_CHECK(b8_out.len == 3U && b8_out.data[2] == 0x33U);

    /* Type 13: static Pair[2] as last field (a->tao == 1 with count == 2) + short decode (closed FRAME_ARRAY recover_short). */
    test_pair_t p2[2] = {{1U, 2U}, {3U, 4U}}, p2_out[2];
    n = dc_encode(&s, 13U, DC_PART_MESSAGE, p2, wire, sizeof wire, true);
    DC_CHECK(n == 4);
    memset(p2_out, 0, sizeof p2_out);
    DC_CHECK(dc_decode(&s, 13U, DC_PART_MESSAGE, wire, 4U, p2_out, true) == 4 && p2_out[1].b == 4U);
    DC_CHECK(dc_decode(&s, 13U, DC_PART_MESSAGE, wire, 1U, p2_out, true) == DC_ERR_SHORT);

    /* Type 14: 8-bit static array with stride == 2 (non-unit stride bypasses bulk copy). */
    uint8_t s2_in[4] = {0xAAU, 0U, 0x55U, 0U}, s2_out[4] = {0};
    DC_CHECK(dc_encode(&s, 14U, DC_PART_MESSAGE, s2_in, wire, sizeof wire, true) == 2);
    DC_CHECK(dc_decode(&s, 14U, DC_PART_MESSAGE, wire, 2U, s2_out, true) == 2 && s2_out[0] == 0xAAU && s2_out[2] == 0x55U);
}

/* @verifies REQ-CODEC-HLR-003, REQ-CODEC-LLR-011, REQ-CODEC-LLR-012 [normal, robustness] (interp_values_codec) */
static void interp_values_codec(void)
{
#if DC_FEATURE_VALUES
    const dc_schema_t s = build_codec_schema();
    uint8_t wire[128];
    dc_value_t vals[32];
    dc_value_t out[32];
    size_t out_n = 0U, bits = 0U;

    /* 1. Encode/decode Type 0 scalars using value list (mix of BOOL, UINT, INT pos/neg, FLOAT). */
    memset(vals, 0, sizeof vals);
    vals[0].kind = DC_VALUE_INT;   vals[0].v.i = -5;         /* bool from negative INT -> 1 */
    vals[1].kind = DC_VALUE_INT;   vals[1].v.i = -3;         /* uint5 sat from negative INT -> 0 */
    vals[2].kind = DC_VALUE_INT;   vals[2].v.i = -1;         /* uint5 trunc from negative INT -> 31 */
    vals[3].kind = DC_VALUE_INT;   vals[3].v.i = 1234;       /* uint16 from non-negative INT */
    vals[4].kind = DC_VALUE_UINT;  vals[4].v.u = 0x12345678U;
    vals[5].kind = DC_VALUE_UINT;  vals[5].v.u = 0x0123456789ABCDEFULL;
    vals[6].kind = DC_VALUE_UINT;  vals[6].v.u = 99U;        /* int4 sat from UINT > max -> +7 */
    vals[7].kind = DC_VALUE_UINT;  vals[7].v.u = 3U;         /* int4 trunc from UINT -> 3 */
    vals[8].kind = DC_VALUE_UINT;  vals[8].v.u = 4U;         /* int16 sat from UINT <= max -> 4 */
    vals[9].kind = DC_VALUE_INT;   vals[9].v.i = -999;
    vals[10].kind = DC_VALUE_INT;  vals[10].v.i = -42;
    vals[11].kind = DC_VALUE_INT;  vals[11].v.i = 3;         /* float16 from INT */
    vals[12].kind = DC_VALUE_UINT; vals[12].v.u = 4U;        /* float16 from UINT */
    vals[13].kind = DC_VALUE_FLOAT; vals[13].v.f = 1.0e100;  /* float32 sat overflow -> FLT_MAX */
    vals[14].kind = DC_VALUE_FLOAT; vals[14].v.f = 2.5;      /* float64 */

    int32_t n = dc_encode_values_bits(&s, 0U, DC_PART_MESSAGE, vals, 15U, wire, sizeof wire, true, &bits);
    DC_CHECK(n > 0 && bits > 0U);
    DC_CHECK(dc_decode_values_bits(&s, 0U, DC_PART_MESSAGE, wire, (size_t)n, out, 32U, &out_n, true, &bits) == n);
    DC_CHECK(out_n == 15U && out[0].kind == DC_VALUE_BOOL && out[0].v.u == 1U);
    DC_CHECK(out[1].v.u == 0U && out[2].v.u == 31U && out[3].v.u == 1234U);
    DC_CHECK(out[6].v.i == 7 && out[13].v.f == (double)dc_f32_from_bits(0x7F7FFFFFU));

    /* Test f32_from_double edge cases on Type 7 (float32 truncated + uint8[4]) and Type 0 (float32 saturated):
     * NaN, +Inf, -Inf, -overflow sat -> -FLT_MAX, +overflow trunc -> +Inf, -overflow trunc -> -Inf, normal. */
    const double pinf = dc_f64_from_bits(0x7FF0000000000000ULL);
    const double ninf = dc_f64_from_bits(0xFFF0000000000000ULL);
    const double qnan = dc_f64_from_bits(0x7FF8000000000000ULL);
    const double cases_f32[6] = {qnan, pinf, ninf, -1.0e100, 1.0e100, 1.25};
    for (unsigned k = 0U; k < 6U; k++) {
        /* Type 0 (float32 saturated at index 13); alternate bool=0 and bool=1 to cover cast_int(BOOL, u!=0). */
        vals[0].kind = DC_VALUE_BOOL; vals[0].v.u = (k & 1U);
        vals[13].v.f = cases_f32[k];
        n = dc_encode_values(&s, 0U, DC_PART_MESSAGE, vals, 15U, wire, sizeof wire, false);
        DC_CHECK(n > 0);
        DC_CHECK(dc_decode_values(&s, 0U, DC_PART_MESSAGE, wire, (size_t)n, out, 32U, &out_n, false) == n);
        /* Type 7 (float32 truncated + 4 bytes). */
        dc_value_t v7[5];
        memset(v7, 0, sizeof v7);
        v7[0].kind = DC_VALUE_FLOAT; v7[0].v.f = cases_f32[k];
        for (unsigned j = 1U; j < 5U; j++) { v7[j].kind = DC_VALUE_UINT; v7[j].v.u = j; }
        n = dc_encode_values(&s, 7U, DC_PART_MESSAGE, v7, 5U, wire, sizeof wire, true);
        DC_CHECK(n == 8);
    }

    /* 2. Value-list unions (Type 3 response) and dynamic + open-TAO struct arrays (Type 4). */
    dc_value_t uv[3];
    memset(uv, 0, sizeof uv);
    uv[0].kind = DC_VALUE_TAG; uv[0].v.u = 1U;
    uv[1].kind = DC_VALUE_UINT; uv[1].v.u = 0x12U;
    uv[2].kind = DC_VALUE_UINT; uv[2].v.u = 0x34U;
    n = dc_encode_values(&s, 3U, DC_PART_RESPONSE, uv, 3U, wire, sizeof wire, true);
    DC_CHECK(n > 0);
    DC_CHECK(dc_decode_values(&s, 3U, DC_PART_RESPONSE, wire, (size_t)n, out, 32U, &out_n, true) == n);
    DC_CHECK(out_n == 3U && out[0].kind == DC_VALUE_TAG && out[0].v.u == 1U && out[2].v.u == 0x34U);

    dc_value_t ov[6];
    memset(ov, 0, sizeof ov);
    ov[0].kind = DC_VALUE_UINT; ov[0].v.u = 0x77U;
    ov[1].kind = DC_VALUE_COUNT; ov[1].v.u = 2U;
    ov[2].kind = DC_VALUE_UINT; ov[2].v.u = 1U; ov[3].kind = DC_VALUE_UINT; ov[3].v.u = 2U;
    ov[4].kind = DC_VALUE_UINT; ov[4].v.u = 3U; ov[5].kind = DC_VALUE_UINT; ov[5].v.u = 4U;
    n = dc_encode_values(&s, 4U, DC_PART_MESSAGE, ov, 6U, wire, sizeof wire, true);
    DC_CHECK(n == 5);
    /* Decode with out_count == NULL and non-NULL, plus open-TAO with partial item rollback. */
    DC_CHECK(dc_decode_values(&s, 4U, DC_PART_MESSAGE, wire, 5U, out, 32U, NULL, true) == 5);
    wire[5] = 0xFFU;
    DC_CHECK(dc_decode_values(&s, 4U, DC_PART_MESSAGE, wire, 6U, out, 32U, &out_n, true) == 5);
    DC_CHECK(out_n == 6U && out[1].kind == DC_VALUE_COUNT && out[1].v.u == 2U);

    /* Non-TAO dynamic array in value list (Type 8 with tao=false). */
    dc_value_t d8[3];
    memset(d8, 0, sizeof d8);
    d8[0].kind = DC_VALUE_COUNT; d8[0].v.u = 2U;
    d8[1].kind = DC_VALUE_UINT; d8[1].v.u = 0xAAU;
    d8[2].kind = DC_VALUE_UINT; d8[2].v.u = 0xBBU;
    n = dc_encode_values(&s, 8U, DC_PART_MESSAGE, d8, 3U, wire, sizeof wire, false);
    DC_CHECK(n > 0);
    DC_CHECK(dc_decode_values(&s, 8U, DC_PART_MESSAGE, wire, (size_t)n, out, 32U, &out_n, false) == n);
    DC_CHECK(out_n == 3U && out[0].kind == DC_VALUE_COUNT && out[0].v.u == 2U);
#endif
}

/* @verifies REQ-CODEC-HLR-002, REQ-CODEC-LLR-010, REQ-CODEC-HLR-003, REQ-CODEC-LLR-012 [normal, robustness] (interp_robustness_errors) */
static void interp_robustness_errors(void)
{
    const dc_schema_t s = build_codec_schema();
    dc_schema_t no_blob = {NULL, 0U, g_layouts, 1U};
    dc_schema_t no_lay = {s.blob, s.size, NULL, 1U};
    uint8_t wire[64];
    test_pair_t pair = {1U, 2U};

    /* Argument & layout errors (including msg/out/in NULL combinations). */
    DC_CHECK(dc_encode(NULL, 1U, DC_PART_MESSAGE, &pair, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 1U, DC_PART_MESSAGE, NULL, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 1U, DC_PART_MESSAGE, &pair, NULL, 10U, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 1U, DC_PART_MESSAGE, &pair, NULL, 0U, true) == DC_ERR_BUFFER);
    DC_CHECK(dc_decode(&s, 1U, DC_PART_MESSAGE, wire, 2U, NULL, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_decode(&s, 1U, DC_PART_MESSAGE, NULL, 10U, &pair, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_decode(&s, 1U, DC_PART_MESSAGE, NULL, 0U, &pair, true) == DC_ERR_SHORT);
    DC_CHECK(dc_encode(&no_blob, 1U, DC_PART_MESSAGE, &pair, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 99U, DC_PART_MESSAGE, &pair, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 1U, DC_PART_RESPONSE, &pair, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&s, 1U, (dc_part_t)2, &pair, wire, sizeof wire, true) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode(&no_lay, 1U, DC_PART_MESSAGE, &pair, wire, sizeof wire, true) == DC_ERR_NO_LAYOUT);

    /* Buffer too small (scalar put(), dynamic length put(), byte-array fast path). */
    DC_CHECK(dc_encode(&s, 1U, DC_PART_MESSAGE, &pair, wire, 1U, true) == DC_ERR_BUFFER);
    struct { uint8_t len; uint8_t data[4]; } b8 = {3U, {1, 2, 3, 0}};
    DC_CHECK(dc_encode(&s, 8U, DC_PART_MESSAGE, &b8, wire, 0U, false) == DC_ERR_BUFFER); /* len prefix put() */
    DC_CHECK(dc_encode(&s, 8U, DC_PART_MESSAGE, &b8, wire, 2U, true) == DC_ERR_BUFFER);  /* byte-array fast path */

    /* Array length > max on encode (struct tier) and decode (both prefixed and TAO scalar). */
    b8.len = 5U;
    DC_CHECK(dc_encode(&s, 8U, DC_PART_MESSAGE, &b8, wire, sizeof wire, true) == DC_ERR_ARRAY_LENGTH);
    /* Prefixed length = 5 (> max 4) on Type 8 with tao=false (3-bit length = 5 = 0b101 -> byte 0xA0). */
    wire[0] = 0xA0U;
    DC_CHECK(dc_decode(&s, 8U, DC_PART_MESSAGE, wire, 1U, &b8, false) == DC_ERR_ARRAY_LENGTH);
    /* Short payload on prefixed length (0 bytes) and on scalar/void/byte-array fast path. */
    DC_CHECK(dc_decode(&s, 8U, DC_PART_MESSAGE, wire, 0U, &b8, false) == DC_ERR_SHORT);
    DC_CHECK(dc_decode(&s, 8U, DC_PART_MESSAGE, wire, 5U, &b8, true) == DC_ERR_ARRAY_LENGTH); /* TAO > max 4 */
    /* Aligned byte-array fast path short payload (Type 10 expects 2 bytes, given 1). */
    DC_CHECK(dc_decode(&s, 10U, DC_PART_MESSAGE, wire, 1U, &b8, true) == DC_ERR_SHORT);
    /* Scalar short payload (Type 1 expects 2 bytes, given 1) & void short payload (Type 12: u8 + void8, given 1). */
    DC_CHECK(dc_decode(&s, 1U, DC_PART_MESSAGE, wire, 1U, &pair, true) == DC_ERR_SHORT);
    DC_CHECK(dc_decode(&s, 12U, DC_PART_MESSAGE, wire, 1U, &pair, true) == DC_ERR_SHORT);
    test_scalars_t sc;
    memset(&sc, 0, sizeof sc);
    const int32_t sc_len = dc_encode(&s, 0U, DC_PART_MESSAGE, &sc, wire, sizeof wire, true);
    DC_CHECK(sc_len > 2);
    DC_CHECK(dc_decode(&s, 0U, DC_PART_MESSAGE, wire, (size_t)(sc_len - 1), &sc, true) == DC_ERR_SHORT);

    /* Union errors: invalid tag on encode, invalid tag on decode, empty payload on top-level union (hits line 666 recover_short!). */
    test_union_t u;
    memset(&u, 0, sizeof u);
    u.tag = 3U; /* >= 3 */
    DC_CHECK(dc_encode(&s, 3U, DC_PART_RESPONSE, &u, wire, sizeof wire, true) == DC_ERR_UNION_TAG);
    wire[0] = 0xC0U; /* 2-bit tag == 3 (>= 3) */
    DC_CHECK(dc_decode(&s, 3U, DC_PART_RESPONSE, wire, 2U, &u, true) == DC_ERR_UNION_TAG);
    DC_CHECK(dc_decode(&s, 3U, DC_PART_RESPONSE, wire, 0U, &u, true) == DC_ERR_SHORT);

    /* to_bits saturation when capacity/length > (SIZE_MAX >> 3): safe because Type 1 only reads/writes 2 bytes. */
    DC_CHECK(dc_encode(&s, 1U, DC_PART_MESSAGE, &pair, wire, SIZE_MAX, true) == 2);
    DC_CHECK(dc_decode(&s, 1U, DC_PART_MESSAGE, wire, SIZE_MAX, &pair, true) == 2);

    /* Depth overflow in push_part and do_field(FRAME_ARRAY): construct an unchecked cyclic/over-deep blob
     * (1 type referencing itself as a nested struct, and 1 type referencing itself as a struct array) to test DC_ERR_DEPTH! */
    static sb_t deep;
    static uint8_t deep_blob[512];
    memset(&deep, 0, sizeof deep);
    deep.max_depth = 1U;
    const uint16_t d_self = sb_add_desc(&deep, DC_CODE_STRUCT, 0, 0, 0, 0, 0);
    const uint16_t d_self_arr = sb_add_desc(&deep, DC_CODE_STRUCT, 0, DC_FF_STATIC, 0, 1, 1);
    const uint16_t d_wrap1 = sb_add_desc(&deep, DC_CODE_STRUCT, 0, 0, 0, 0, 1);
    deep.types[0].first = 0U; deep.types[0].req_cnt = 1U; deep.types[0].depth = 1U;
    sb_add_field(&deep, d_self, NULL);
    deep.types[1].first = 1U; deep.types[1].req_cnt = 1U; deep.types[1].depth = 1U;
    sb_add_field(&deep, d_self_arr, NULL);
    deep.types[2].first = 2U; deep.types[2].req_cnt = 1U; deep.types[2].depth = 1U;
    sb_add_field(&deep, d_wrap1, NULL);
    deep.type_count = 3U;
    const size_t dsz = sb_build(&deep, deep_blob, sizeof deep_blob);
    static const dc_field_layout_t dlay[3] = {{0, 0, 0}, {0, 0, 1}, {0, 0, 0}};
    const dc_schema_t ds = {deep_blob, (uint32_t)dsz, dlay, 1U};
    uint8_t dummy[8] = {0};
    DC_CHECK(dc_encode(&ds, 0U, DC_PART_MESSAGE, dummy, wire, sizeof wire, true) == DC_ERR_DEPTH);
    DC_CHECK(dc_encode(&ds, 1U, DC_PART_MESSAGE, dummy, wire, sizeof wire, true) == DC_ERR_DEPTH);
    /* Type 2 pushes 1 extra PART first so FRAME_ARRAY hits sp == DC_MAX_DEPTH (16) directly! */
    DC_CHECK(dc_encode(&ds, 2U, DC_PART_MESSAGE, dummy, wire, sizeof wire, true) == DC_ERR_DEPTH);

    /* Byte-array loop error propagation (non-aligned scalar array short payload / buffer too small on Type 2). */
    test_arrays_t arr;
    memset(&arr, 0, sizeof arr);
    arr.unaligned_u8.len = 2U;
    DC_CHECK(dc_encode(&s, 2U, DC_PART_MESSAGE, &arr, wire, 5U, true) == DC_ERR_BUFFER);
    DC_CHECK(dc_decode(&s, 2U, DC_PART_MESSAGE, wire, 5U, &arr, true) == DC_ERR_SHORT);
    /* The same in an array of wider items, coded one at a time. */
    arr.tao_u16.len = 2U;
    const int32_t arr_len = dc_encode(&s, 2U, DC_PART_MESSAGE, &arr, wire, sizeof wire, true);
    DC_CHECK(arr_len > 4);
    DC_CHECK(dc_encode(&s, 2U, DC_PART_MESSAGE, &arr, wire, (size_t)arr_len - 1U, true) == DC_ERR_BUFFER);

#if DC_FEATURE_VALUES
    /* Value-list robustness errors:
     * - missing value (next_value == NULL) on scalar, union tag, dynamic count
     * - wrong value kind on float (BOOL), int (FLOAT), union tag (UINT), dynamic count (UINT)
     * - bad union tag value (>= end), bad dynamic array count (> max)
     * - trailing unconsumed values on encode (c->vpos != c->vin_count)
     * - vout buffer overflow in push_value (scalar, union tag, dynamic count, open-TAO count) and push_float. */
    dc_value_t v[4], outv[4];
    size_t out_n = 0U;
    memset(v, 0, sizeof v);

    /* NULL argument guards and error bits==0 reset for dc_encode_values_bits & dc_decode_values_bits. */
    size_t err_bits = 99U;
    DC_CHECK(dc_encode_values_bits(&s, 1U, DC_PART_MESSAGE, NULL, 1U, wire, sizeof wire, true, &err_bits) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode_values_bits(&s, 1U, DC_PART_MESSAGE, NULL, 0U, wire, sizeof wire, true, &err_bits) == DC_ERR_VALUE && err_bits == 0U);
    DC_CHECK(dc_encode_values_bits(&s, 1U, DC_PART_MESSAGE, v, 0U, NULL, 8U, true, &err_bits) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_encode_values_bits(&s, 1U, DC_PART_MESSAGE, v, 0U, NULL, 0U, true, &err_bits) == DC_ERR_VALUE);
    err_bits = 99U;
    DC_CHECK(dc_decode_values_bits(&s, 1U, DC_PART_MESSAGE, NULL, 4U, outv, 4U, &out_n, true, &err_bits) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_decode_values_bits(&s, 1U, DC_PART_MESSAGE, NULL, 0U, outv, 4U, &out_n, true, &err_bits) == DC_ERR_SHORT && err_bits == 0U);
    DC_CHECK(dc_decode_values_bits(&s, 1U, DC_PART_MESSAGE, wire, 2U, NULL, 4U, &out_n, true, &err_bits) == DC_ERR_ARGUMENT);
    DC_CHECK(dc_decode_values_bits(&s, 1U, DC_PART_MESSAGE, wire, 2U, NULL, 0U, &out_n, true, &err_bits) == DC_ERR_BUFFER);

    /* Missing value on scalar (0 values for Type 1). */
    DC_CHECK(dc_encode_values(&s, 1U, DC_PART_MESSAGE, v, 0U, wire, sizeof wire, true) == DC_ERR_VALUE);
    /* Wrong kind for float (Type 7 field 0 is float32 -> give BOOL). */
    v[0].kind = DC_VALUE_BOOL; v[0].v.u = 1U;
    DC_CHECK(dc_encode_values(&s, 7U, DC_PART_MESSAGE, v, 1U, wire, sizeof wire, true) == DC_ERR_VALUE);
    /* Wrong kind for uint (Type 1 field 0 is uint8 -> give FLOAT). */
    v[0].kind = DC_VALUE_FLOAT; v[0].v.f = 1.0;
    DC_CHECK(dc_encode_values(&s, 1U, DC_PART_MESSAGE, v, 1U, wire, sizeof wire, true) == DC_ERR_VALUE);
    /* Union tag errors in value list: missing tag, wrong kind, tag >= end. */
    DC_CHECK(dc_encode_values(&s, 3U, DC_PART_RESPONSE, v, 0U, wire, sizeof wire, true) == DC_ERR_VALUE);
    v[0].kind = DC_VALUE_UINT; v[0].v.u = 0U;
    DC_CHECK(dc_encode_values(&s, 3U, DC_PART_RESPONSE, v, 1U, wire, sizeof wire, true) == DC_ERR_VALUE);
    v[0].kind = DC_VALUE_TAG; v[0].v.u = 5U;
    DC_CHECK(dc_encode_values(&s, 3U, DC_PART_RESPONSE, v, 1U, wire, sizeof wire, true) == DC_ERR_UNION_TAG);
    /* Dynamic count errors in value list: missing count, wrong kind, count > max. */
    DC_CHECK(dc_encode_values(&s, 8U, DC_PART_MESSAGE, v, 0U, wire, sizeof wire, true) == DC_ERR_VALUE);
    v[0].kind = DC_VALUE_UINT; v[0].v.u = 1U;
    DC_CHECK(dc_encode_values(&s, 8U, DC_PART_MESSAGE, v, 1U, wire, sizeof wire, true) == DC_ERR_VALUE);
    v[0].kind = DC_VALUE_COUNT; v[0].v.u = 99U;
    DC_CHECK(dc_encode_values(&s, 8U, DC_PART_MESSAGE, v, 1U, wire, sizeof wire, true) == DC_ERR_ARRAY_LENGTH);
    /* Trailing unconsumed values on encode (Type 1 needs 2, give 3). */
    v[0].kind = DC_VALUE_UINT; v[1].kind = DC_VALUE_UINT; v[2].kind = DC_VALUE_UINT;
    DC_CHECK(dc_encode_values(&s, 1U, DC_PART_MESSAGE, v, 3U, wire, sizeof wire, true) == DC_ERR_VALUE);

    /* vout buffer overflow on decode: scalar (push_value), float (push_float), union tag, dyn count, open-TAO count. */
    wire[0] = 1U; wire[1] = 2U;
    DC_CHECK(dc_decode_values(&s, 1U, DC_PART_MESSAGE, wire, 2U, outv, 1U, &out_n, true) == DC_ERR_BUFFER);
    memset(wire, 0, 8U);
    DC_CHECK(dc_decode_values(&s, 7U, DC_PART_MESSAGE, wire, 8U, outv, 0U, &out_n, true) == DC_ERR_BUFFER);
    DC_CHECK(dc_decode_values(&s, 3U, DC_PART_RESPONSE, wire, 4U, outv, 0U, &out_n, true) == DC_ERR_BUFFER);
    DC_CHECK(dc_decode_values(&s, 8U, DC_PART_MESSAGE, wire, 2U, outv, 0U, &out_n, true) == DC_ERR_BUFFER);
    DC_CHECK(dc_decode_values(&s, 4U, DC_PART_MESSAGE, wire, 3U, outv, 1U, &out_n, true) == DC_ERR_BUFFER);
#endif
}

static const dc_test_case_t CASES[] = {
    {"schema_validation", schema_validation},
    {"schema_accessors", schema_accessors},
    {"interp_struct_codec", interp_struct_codec},
    {"interp_values_codec", interp_values_codec},
    {"interp_robustness_errors", interp_robustness_errors},
};

DC_TEST_MAIN("test_schema_interp", CASES)
