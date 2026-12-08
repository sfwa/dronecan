/*
 * Standalone fast-path codecs for the three standard protocol DSDL types used by
 * c/core/dc_services.c in standalone CMake and target-test builds.
 * Derived directly from sfwa_dronecan/cgen.py output.
 */
#include "dc_services_types.h"
#include <string.h>

static int32_t dc__e_NodeStatus(const struct uavcan_protocol_NodeStatus* m, uint8_t* b, int32_t bit)
{
    const uint32_t v1 = m->uptime_sec;
    b[(bit >> 3) + 0] = (uint8_t)(v1 >> 0);
    b[(bit >> 3) + 1] = (uint8_t)(v1 >> 8);
    b[(bit >> 3) + 2] = (uint8_t)(v1 >> 16);
    b[(bit >> 3) + 3] = (uint8_t)(v1 >> 24);
    bit += 32;
    {
        uint32_t g2 = 0U;
        g2 = (g2 << 2) | (m->health > 0x3U ? 0x3U : (uint32_t)m->health);
        g2 = (g2 << 3) | (m->mode > 0x7U ? 0x7U : (uint32_t)m->mode);
        g2 = (g2 << 3) | (m->sub_mode > 0x7U ? 0x7U : (uint32_t)m->sub_mode);
        b[(bit >> 3) + 0] = (uint8_t)g2;
        bit += 8;
    }
    {
        const uint32_t v3 = m->vendor_specific_status_code;
        b[(bit >> 3) + 0] = (uint8_t)(v3 >> 0);
        b[(bit >> 3) + 1] = (uint8_t)(v3 >> 8);
        bit += 16;
    }
    return bit;
}

static int32_t dc__e_SoftwareVersion(const struct uavcan_protocol_SoftwareVersion* m, uint8_t* b, int32_t bit)
{
    b[(bit >> 3) + 0] = m->major;
    b[(bit >> 3) + 1] = m->minor;
    b[(bit >> 3) + 2] = m->optional_field_flags;
    bit += 24;
    {
        const uint32_t v2 = m->vcs_commit;
        b[(bit >> 3) + 0] = (uint8_t)(v2 >> 0);
        b[(bit >> 3) + 1] = (uint8_t)(v2 >> 8);
        b[(bit >> 3) + 2] = (uint8_t)(v2 >> 16);
        b[(bit >> 3) + 3] = (uint8_t)(v2 >> 24);
        bit += 32;
    }
    {
        const uint64_t v3 = m->image_crc;
        b[(bit >> 3) + 0] = (uint8_t)(v3 >> 0);
        b[(bit >> 3) + 1] = (uint8_t)(v3 >> 8);
        b[(bit >> 3) + 2] = (uint8_t)(v3 >> 16);
        b[(bit >> 3) + 3] = (uint8_t)(v3 >> 24);
        b[(bit >> 3) + 4] = (uint8_t)(v3 >> 32);
        b[(bit >> 3) + 5] = (uint8_t)(v3 >> 40);
        b[(bit >> 3) + 6] = (uint8_t)(v3 >> 48);
        b[(bit >> 3) + 7] = (uint8_t)(v3 >> 56);
        bit += 64;
    }
    return bit;
}

static int32_t dc__e_HardwareVersion(const struct uavcan_protocol_HardwareVersion* m, uint8_t* b, int32_t bit)
{
    b[(bit >> 3) + 0] = m->major;
    b[(bit >> 3) + 1] = m->minor;
    bit += 16;
    memcpy(&b[bit >> 3], m->unique_id, 16U);
    bit += 16 * 8;
    {
        const uint32_t n2 = (uint32_t)m->certificate_of_authenticity.len;
        b[(bit >> 3) + 0] = (uint8_t)n2;
        bit += 8;
        if (n2 > 0U) {
            memcpy(&b[bit >> 3], m->certificate_of_authenticity.data, (size_t)n2);
        }
        bit += (int32_t)(n2 * 8U);
    }
    return bit;
}

static int32_t dc__d_NodeStatus(const uint8_t* b, int32_t nbits, int32_t bit, struct uavcan_protocol_NodeStatus* m)
{
    if (nbits - bit < 56) return DC_ERR_SHORT;
    m->uptime_sec = (uint32_t)b[(bit >> 3) + 0] | ((uint32_t)b[(bit >> 3) + 1] << 8) |
                    ((uint32_t)b[(bit >> 3) + 2] << 16) | ((uint32_t)b[(bit >> 3) + 3] << 24);
    bit += 32;
    {
        const uint32_t g1 = (uint32_t)b[(bit >> 3) + 0];
        m->health = (uint8_t)((g1 >> 6) & 0x3U);
        m->mode = (uint8_t)((g1 >> 3) & 0x7U);
        m->sub_mode = (uint8_t)(g1 & 0x7U);
        bit += 8;
    }
    m->vendor_specific_status_code = (uint16_t)((uint32_t)b[(bit >> 3) + 0] | ((uint32_t)b[(bit >> 3) + 1] << 8));
    bit += 16;
    return bit;
}

static int32_t dc__d_SoftwareVersion(const uint8_t* b, int32_t nbits, int32_t bit, struct uavcan_protocol_SoftwareVersion* m)
{
    if (nbits - bit < 120) return DC_ERR_SHORT;
    m->major = b[(bit >> 3) + 0];
    m->minor = b[(bit >> 3) + 1];
    m->optional_field_flags = b[(bit >> 3) + 2];
    bit += 24;
    m->vcs_commit = (uint32_t)b[(bit >> 3) + 0] | ((uint32_t)b[(bit >> 3) + 1] << 8) |
                    ((uint32_t)b[(bit >> 3) + 2] << 16) | ((uint32_t)b[(bit >> 3) + 3] << 24);
    bit += 32;
    m->image_crc = (uint64_t)b[(bit >> 3) + 0] | ((uint64_t)b[(bit >> 3) + 1] << 8) |
                   ((uint64_t)b[(bit >> 3) + 2] << 16) | ((uint64_t)b[(bit >> 3) + 3] << 24) |
                   ((uint64_t)b[(bit >> 3) + 4] << 32) | ((uint64_t)b[(bit >> 3) + 5] << 40) |
                   ((uint64_t)b[(bit >> 3) + 6] << 48) | ((uint64_t)b[(bit >> 3) + 7] << 56);
    bit += 64;
    return bit;
}

static int32_t dc__d_HardwareVersion(const uint8_t* b, int32_t nbits, int32_t bit, struct uavcan_protocol_HardwareVersion* m)
{
    if (nbits - bit < 152) return DC_ERR_SHORT;
    m->major = b[(bit >> 3) + 0];
    m->minor = b[(bit >> 3) + 1];
    bit += 16;
    memcpy(m->unique_id, &b[bit >> 3], 16U);
    bit += 16 * 8;
    {
        const uint32_t n2 = dc_rd_u32(b, bit, 8);
        bit += 8;
        m->certificate_of_authenticity.len = (uint8_t)n2;
        if ((uint32_t)(nbits - bit) < n2 * 8U) return DC_ERR_SHORT;
        if (n2 > 0U) {
            memcpy(m->certificate_of_authenticity.data, &b[bit >> 3], (size_t)n2);
        }
        bit += (int32_t)(n2 * 8U);
    }
    return bit;
}

int32_t dc_encode_uavcan_protocol_GetNodeInfoRequest(const struct uavcan_protocol_GetNodeInfoRequest* msg, uint8_t* buffer, bool tao)
{
    (void)msg; (void)buffer; (void)tao;
    return 0;
}

int32_t dc_decode_uavcan_protocol_GetNodeInfoRequest(const uint8_t* payload, size_t length, struct uavcan_protocol_GetNodeInfoRequest* msg, bool tao)
{
    (void)payload; (void)length; (void)msg; (void)tao;
    return 0;
}

int32_t dc_encode_uavcan_protocol_GetNodeInfoResponse(const struct uavcan_protocol_GetNodeInfoResponse* msg, uint8_t* buffer, bool tao)
{
    int32_t bit = 0;
    bit = dc__e_NodeStatus(&msg->status, buffer, bit);
    bit = dc__e_SoftwareVersion(&msg->software_version, buffer, bit);
    bit = dc__e_HardwareVersion(&msg->hardware_version, buffer, bit);
    {
        const uint32_t n1 = (uint32_t)msg->name.len;
        if (n1 > 80U) return DC_ERR_ARRAY_LENGTH;
        if (tao) {
            if (n1 > 0U) {
                memcpy(&buffer[bit >> 3], msg->name.data, (size_t)n1);
            }
            bit += (int32_t)(n1 * 8U);
        } else {
            dc_wr_u32(buffer, bit, n1, 7);
            bit += 7;
            for (uint32_t i = 0U; i < n1; i++) {
                dc_wr_u32(buffer, bit, (uint32_t)msg->name.data[i], 8);
                bit += 8;
            }
        }
    }
    return (bit + 7) / 8;
}

int32_t dc_decode_uavcan_protocol_GetNodeInfoResponse(const uint8_t* payload, size_t length, struct uavcan_protocol_GetNodeInfoResponse* msg, bool tao)
{
    const int32_t nbits = length > 0x0FFFFFFFU ? 0x7FFFFFF8 : (int32_t)(length * 8U);
    int32_t bit = 0;
    bit = dc__d_NodeStatus(payload, nbits, bit, &msg->status);
    if (bit < 0) return bit;
    bit = dc__d_SoftwareVersion(payload, nbits, bit, &msg->software_version);
    if (bit < 0) return bit;
    bit = dc__d_HardwareVersion(payload, nbits, bit, &msg->hardware_version);
    if (bit < 0) return bit;
    if (tao) {
        const uint32_t n1 = (uint32_t)(nbits - bit) / 8U;
        if (n1 > 80U) return DC_ERR_ARRAY_LENGTH;
        msg->name.len = (uint8_t)n1;
        if (n1 > 0U) {
            memcpy(msg->name.data, &payload[bit >> 3], (size_t)n1);
        }
        bit += (int32_t)(n1 * 8U);
    } else {
        if (nbits - bit < 7) return DC_ERR_SHORT;
        const uint32_t n1 = dc_rd_u32(payload, bit, 7);
        bit += 7;
        if (n1 > 80U) return DC_ERR_ARRAY_LENGTH;
        msg->name.len = (uint8_t)n1;
        for (uint32_t i = 0U; i < n1; i++) {
            if (nbits - bit < 8) return DC_ERR_SHORT;
            msg->name.data[i] = (uint8_t)dc_rd_u32(payload, bit, 8);
            bit += 8;
        }
    }
    return (bit + 7) / 8;
}

int32_t dc_encode_uavcan_protocol_NodeStatus(const struct uavcan_protocol_NodeStatus* msg, uint8_t* buffer, bool tao)
{
    (void)tao;
    const int32_t bit = dc__e_NodeStatus(msg, buffer, 0);
    return (bit + 7) / 8;
}

int32_t dc_decode_uavcan_protocol_NodeStatus(const uint8_t* payload, size_t length, struct uavcan_protocol_NodeStatus* msg, bool tao)
{
    (void)tao;
    const int32_t nbits = length > 0x0FFFFFFFU ? 0x7FFFFFF8 : (int32_t)(length * 8U);
    const int32_t bit = dc__d_NodeStatus(payload, nbits, 0, msg);
    return bit < 0 ? bit : (bit + 7) / 8;
}

int32_t dc_encode_uavcan_protocol_dynamic_node_id_Allocation(const struct uavcan_protocol_dynamic_node_id_Allocation* msg, uint8_t* buffer, bool tao)
{
    int32_t bit = 0;
    {
        uint32_t g1 = 0U;
        g1 = (g1 << 7) | (msg->node_id > 0x7FU ? 0x7FU : (uint32_t)msg->node_id);
        g1 = (g1 << 1) | (msg->first_part_of_unique_id ? 1U : 0U);
        buffer[0] = (uint8_t)g1;
        bit += 8;
    }
    {
        const uint32_t n2 = (uint32_t)msg->unique_id.len;
        if (n2 > 16U) return DC_ERR_ARRAY_LENGTH;
        if (tao) {
            if (n2 > 0U) {
                memcpy(&buffer[bit >> 3], msg->unique_id.data, (size_t)n2);
            }
            bit += (int32_t)(n2 * 8U);
        } else {
            dc_wr_u32(buffer, bit, n2, 5);
            bit += 5;
            for (uint32_t i = 0U; i < n2; i++) {
                dc_wr_u32(buffer, bit, (uint32_t)msg->unique_id.data[i], 8);
                bit += 8;
            }
        }
    }
    return (bit + 7) / 8;
}

int32_t dc_decode_uavcan_protocol_dynamic_node_id_Allocation(const uint8_t* payload, size_t length, struct uavcan_protocol_dynamic_node_id_Allocation* msg, bool tao)
{
    const int32_t nbits = length > 0x0FFFFFFFU ? 0x7FFFFFF8 : (int32_t)(length * 8U);
    int32_t bit = 0;
    if (nbits < 8) return DC_ERR_SHORT;
    {
        const uint32_t g1 = (uint32_t)payload[0];
        msg->node_id = (uint8_t)((g1 >> 1) & 0x7FU);
        msg->first_part_of_unique_id = (g1 & 1U) != 0U;
        bit += 8;
    }
    if (tao) {
        const uint32_t n2 = (uint32_t)(nbits - bit) / 8U;
        if (n2 > 16U) return DC_ERR_ARRAY_LENGTH;
        msg->unique_id.len = (uint8_t)n2;
        if (n2 > 0U) {
            memcpy(msg->unique_id.data, &payload[bit >> 3], (size_t)n2);
        }
        bit += (int32_t)(n2 * 8U);
    } else {
        if (nbits - bit < 5) return DC_ERR_SHORT;
        const uint32_t n2 = dc_rd_u32(payload, bit, 5);
        bit += 5;
        if (n2 > 16U) return DC_ERR_ARRAY_LENGTH;
        msg->unique_id.len = (uint8_t)n2;
        for (uint32_t i = 0U; i < n2; i++) {
            if (nbits - bit < 8) return DC_ERR_SHORT;
            msg->unique_id.data[i] = (uint8_t)dc_rd_u32(payload, bit, 8);
            bit += 8;
        }
    }
    return (bit + 7) / 8;
}
