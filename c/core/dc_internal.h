/* Internal definitions shared by the core's source files.  MIT licence. */
#ifndef DC_INTERNAL_H
#define DC_INTERNAL_H

#include "dronecan_core.h"

#define DC_HDR_SIZE 56U
#define DC_HDR_VERSION 4U
#define DC_HDR_FLAGS 6U
#define DC_HDR_TOTAL 8U
#define DC_HDR_TYPE_COUNT 12U
#define DC_HDR_MAX_DEPTH 14U
#define DC_HDR_HASH 16U
#define DC_HDR_MAX_PAYLOAD 24U
#define DC_HDR_TYPES 28U
#define DC_HDR_INDEX 32U
#define DC_HDR_INDEX_COUNT 36U
#define DC_HDR_FIELDS 40U
#define DC_HDR_FIELD_COUNT 44U
#define DC_HDR_NAMES 48U
#define DC_HDR_NAMES_SIZE 52U

#define DC_TYPE_SIZE 44U
#define DC_FORMAT_VERSION 2U
#define DC_FIELD_SIZE 12U
#define DC_INDEX_SIZE 6U

#define DC_CODE_BOOL 1U
#define DC_CODE_UINT 2U
#define DC_CODE_INT 3U
#define DC_CODE_FLOAT 4U
#define DC_CODE_VOID 5U
#define DC_CODE_STRUCT 6U

#define DC_FF_TRUNCATED 0x01U
#define DC_FF_STATIC 0x02U
#define DC_FF_DYNAMIC 0x04U
#define DC_FF_TAO_ELIGIBLE 0x08U

uint16_t dc_rd16(const uint8_t* p);
uint32_t dc_rd32(const uint8_t* p);
uint64_t dc_rd64(const uint8_t* p);
const uint8_t* dc_type_entry(const dc_schema_t* s, uint16_t type);
const uint8_t* dc_field_entry(const dc_schema_t* s, uint32_t index);

#endif
