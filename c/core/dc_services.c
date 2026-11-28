/*
 * Built-in node services (see dc_services.h).  MIT licence.
 *
 * Allocation follows the allocatee rules A to E in uavcan.protocol.dynamic_node_id.Allocation:
 * request period random in 600..1000 ms, follow-up delay random in 0..400 ms, at most 6 bytes of
 * unique ID per request on classic CAN and all 16 in one request on CAN FD.
 */
#include "dronecan_core.h"

#if DC_FEATURE_SERVICES

/* The format dc_publish sends in, so payloads are encoded for the frames that carry them. */
static bool node_fd(const dc_services_t* s) { return dc_node_sends_fd(s->node); }

static void update_status(dc_services_t* s, uint64_t now)
{
    /* Whole seconds since init, counted up so no 64-bit division is linked.  A timestamp from
     * before init (a frame captured earlier and drained late) leaves the uptime as it is. */
    if (now < s->uptime_base_us) return;
    while (now - s->uptime_base_us >= 1000000U) {
        s->uptime_base_us += 1000000U;
        s->info.status.uptime_sec++;
    }
}

static void publish_status(dc_services_t* s, uint64_t now)
{
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    update_status(s, now);
    const int32_t n = dc_encode_uavcan_protocol_NodeStatus(&s->info.status, buf, !node_fd(s));
    if (n >= 0) {
        (void)dc_publish(s->node, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
                         DC_NODE_STATUS_PRIORITY, buf, (uint16_t)n, now);
    }
}

void dc_services_on_get_node_info(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    dc_services_t* s = (dc_services_t*)user;
    if (t->transfer != DC_TRANSFER_REQUEST) return;
    update_status(s, t->timestamp_us);
    const int32_t n = dc_encode_uavcan_protocol_GetNodeInfoResponse(&s->info, s->response, !t->canfd);
    if (n >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, s->response, (uint16_t)n,
                         t->timestamp_us);
    }
}

#if DC_FEATURE_ALLOCATION
#define ALLOC_UID_PER_REQUEST 6U

static uint64_t random_ms(dc_services_t* s, uint32_t lo, uint32_t hi)
{
    const uint32_t r = s->random(s->random_user);
    return (uint64_t)((lo + r % (hi - lo + 1U)) * 1000U);      /* at most 65.5 s: fits 32 bits */
}

static void restart_request_timer(dc_services_t* s, uint64_t now)
{
    s->request_at_us = now + random_ms(s, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS,
                                       UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS);
}

static void send_request(dc_services_t* s, uint8_t offset, uint64_t now)
{
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    dc_zero(&m, sizeof m);
    const bool fd = node_fd(s);
    const uint8_t per = fd ? 16U : ALLOC_UID_PER_REQUEST;
    m.node_id = s->preferred_node_id;
    m.first_part_of_unique_id = offset == 0U;
    m.unique_id.len = (uint8_t)(16U - offset < per ? 16U - offset : per);
    dc_copy(m.unique_id.data, &s->info.hardware_version.unique_id[offset], m.unique_id.len);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, !fd);
    if (n >= 0) {
        (void)dc_publish(s->node, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                         UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, DC_NODE_STATUS_PRIORITY, buf,
                         (uint16_t)n, now);
    }
}

void dc_services_on_allocation(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    dc_services_t* s = (dc_services_t*)user;
    if (node->node_id != 0U || s->random == NULL) return;
    /* Rule C: any Allocation message restarts the request timer and ends a pending follow-up. */
    restart_request_timer(s, t->timestamp_us);
    s->followup_pending = false;
    if (t->source == 0U) return;      /* another allocatee's request */
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    if (dc_decode_uavcan_protocol_dynamic_node_id_Allocation(t->payload, t->length, &m, !t->canfd) < 0) return;
    if (m.unique_id.len == 0U || m.unique_id.len > 16U) return;
    for (uint8_t i = 0; i < m.unique_id.len; i++) {
        if (m.unique_id.data[i] != s->info.hardware_version.unique_id[i]) return;   /* not for us */
    }
    if (m.unique_id.len < 16U) {      /* rule D: send the next part after a random delay */
        s->followup_pending = true;
        s->followup_offset = m.unique_id.len;
        s->followup_at_us = t->timestamp_us +
                            random_ms(s, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS,
                                      UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);
    } else if (m.node_id != 0U) {     /* rule E: allocated */
        dc_node_set_id(node, m.node_id);
        s->next_status_us = t->timestamp_us;
    }
}
#endif

void dc_services_init(dc_services_t* s, dc_node_t* node, uint64_t now)
{
    s->node = node;
    s->uptime_base_us = now;
    s->info.status.uptime_sec = 0;
    s->next_status_us = now;
    if (s->status_period_ms == 0U) s->status_period_ms = 1000U;
#if DC_FEATURE_ALLOCATION
    s->followup_pending = false;
    if (s->random != NULL) restart_request_timer(s, now);     /* rule A */
#endif
}

void dc_services_tick(dc_services_t* s, uint64_t now)
{
#if DC_FEATURE_ALLOCATION
    if (s->node->node_id == 0U && s->random != NULL) {
        /* One stage per tick: a follow-up and a new first part sent together could reach the
         * allocator in either order (their discriminators differ), and the first part would
         * reset it while the follow-up is in flight.  A follow-up restarts the request timer. */
        if (s->followup_pending && now >= s->followup_at_us) {
            s->followup_pending = false;
            restart_request_timer(s, now);
            send_request(s, s->followup_offset, now);
        } else if (now >= s->request_at_us) {     /* rule B */
            restart_request_timer(s, now);
            send_request(s, 0, now);
        }
        return;                            /* anonymous nodes send nothing else */
    }
#endif
    if (s->node->node_id != 0U && now >= s->next_status_us) {
        publish_status(s, now);
        s->next_status_us = now + (uint32_t)(s->status_period_ms * 1000U);
    }
}

#endif /* DC_FEATURE_SERVICES */
