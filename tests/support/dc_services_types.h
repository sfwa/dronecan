/*
 * Standalone standard-protocol DSDL type definitions and service header wrapper
 * for compiling c/core/dc_services.c outside cgen.py amalgamation.
 * Struct layouts, constants, CRC seeds, and signatures match sfwa_dronecan/cgen.py.
 */
#ifndef DC_STANDALONE_SERVICES_TYPES_H
#define DC_STANDALONE_SERVICES_TYPES_H

#include "dronecan_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* uavcan.protocol.NodeStatus */
#define UAVCAN_PROTOCOL_NODESTATUS_ID 341
#define UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE (0x0F0868D0C1A7C6F1ULL)
#define UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED (0xBE5FU)
#define UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE 7
#define UAVCAN_PROTOCOL_NODESTATUS_MAX_BROADCASTING_PERIOD_MS 1000
#define UAVCAN_PROTOCOL_NODESTATUS_MIN_BROADCASTING_PERIOD_MS 2
#define UAVCAN_PROTOCOL_NODESTATUS_OFFLINE_TIMEOUT_MS 3000
#define UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK 0
#define UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING 1
#define UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR 2
#define UAVCAN_PROTOCOL_NODESTATUS_HEALTH_CRITICAL 3
#define UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL 0
#define UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION 1
#define UAVCAN_PROTOCOL_NODESTATUS_MODE_MAINTENANCE 2
#define UAVCAN_PROTOCOL_NODESTATUS_MODE_SOFTWARE_UPDATE 3
#define UAVCAN_PROTOCOL_NODESTATUS_MODE_OFFLINE 7
struct uavcan_protocol_NodeStatus {
    uint32_t uptime_sec;
    uint8_t health;
    uint8_t mode;
    uint8_t sub_mode;
    uint16_t vendor_specific_status_code;
};

/* uavcan.protocol.SoftwareVersion */
#define UAVCAN_PROTOCOL_SOFTWAREVERSION_SIGNATURE (0xDD46FD376527FEA1ULL)
#define UAVCAN_PROTOCOL_SOFTWAREVERSION_CRC_SEED (0x4BABU)
#define UAVCAN_PROTOCOL_SOFTWAREVERSION_MAX_SIZE 15
#define UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT 1
#define UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC 2
struct uavcan_protocol_SoftwareVersion {
    uint8_t major;
    uint8_t minor;
    uint8_t optional_field_flags;
    uint32_t vcs_commit;
    uint64_t image_crc;
};

/* uavcan.protocol.HardwareVersion */
#define UAVCAN_PROTOCOL_HARDWAREVERSION_SIGNATURE (0x0AD5C4C933F4A0C4ULL)
#define UAVCAN_PROTOCOL_HARDWAREVERSION_CRC_SEED (0x7450U)
#define UAVCAN_PROTOCOL_HARDWAREVERSION_MAX_SIZE 274
struct uavcan_protocol_HardwareVersion {
    uint8_t major;
    uint8_t minor;
    uint8_t unique_id[16];
    struct { uint8_t len; uint8_t data[255]; } certificate_of_authenticity;
};

/* uavcan.protocol.GetNodeInfo (request) */
#define UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID 1
#define UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_SIGNATURE (0xEE468A8121C46A9EULL)
#define UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED (0xD9A7U)
#define UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE 0
struct uavcan_protocol_GetNodeInfoRequest {
    uint8_t dc_empty_;
};

/* uavcan.protocol.GetNodeInfo (response) */
#define UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID 1
#define UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_SIGNATURE (0xEE468A8121C46A9EULL)
#define UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED (0xD9A7U)
#define UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE 377
struct uavcan_protocol_GetNodeInfoResponse {
    struct uavcan_protocol_NodeStatus status;
    struct uavcan_protocol_SoftwareVersion software_version;
    struct uavcan_protocol_HardwareVersion hardware_version;
    struct { uint8_t len; uint8_t data[80]; } name;
};

/* uavcan.protocol.dynamic_node_id.Allocation */
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID 1
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE (0x0B2A812620A11D40ULL)
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED (0xF258U)
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE 18
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS 1000
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS 600
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS 400
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS 0
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_FOLLOWUP_TIMEOUT_MS 500
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST 6
#define UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ANY_NODE_ID 0
struct uavcan_protocol_dynamic_node_id_Allocation {
    uint8_t node_id;
    bool first_part_of_unique_id;
    struct { uint8_t len; uint8_t data[16]; } unique_id;
};

int32_t dc_encode_uavcan_protocol_GetNodeInfoRequest(const struct uavcan_protocol_GetNodeInfoRequest* msg, uint8_t* buffer, bool tao);
int32_t dc_decode_uavcan_protocol_GetNodeInfoRequest(const uint8_t* payload, size_t length, struct uavcan_protocol_GetNodeInfoRequest* msg, bool tao);
int32_t dc_encode_uavcan_protocol_GetNodeInfoResponse(const struct uavcan_protocol_GetNodeInfoResponse* msg, uint8_t* buffer, bool tao);
int32_t dc_decode_uavcan_protocol_GetNodeInfoResponse(const uint8_t* payload, size_t length, struct uavcan_protocol_GetNodeInfoResponse* msg, bool tao);
int32_t dc_encode_uavcan_protocol_NodeStatus(const struct uavcan_protocol_NodeStatus* msg, uint8_t* buffer, bool tao);
int32_t dc_decode_uavcan_protocol_NodeStatus(const uint8_t* payload, size_t length, struct uavcan_protocol_NodeStatus* msg, bool tao);
int32_t dc_encode_uavcan_protocol_dynamic_node_id_Allocation(const struct uavcan_protocol_dynamic_node_id_Allocation* msg, uint8_t* buffer, bool tao);
int32_t dc_decode_uavcan_protocol_dynamic_node_id_Allocation(const uint8_t* payload, size_t length, struct uavcan_protocol_dynamic_node_id_Allocation* msg, bool tao);

#ifdef __cplusplus
}
#endif

#include "dc_services.h"

#endif /* DC_STANDALONE_SERVICES_TYPES_H */
