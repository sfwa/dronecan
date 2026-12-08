/*
 * Built-in node services (see dc_services.h).  MIT licence.
 *
 * Allocation client follows allocatee rules A to E in uavcan.protocol.dynamic_node_id.Allocation:
 * request period random in 600..1000 ms, follow-up delay random in 0..400 ms, at most 6 bytes of
 * unique ID per request on classic CAN and all 16 in one request on CAN FD.
 *
 * Allocator server implements the centralized dynamic node ID allocation protocol:
 * multi-stage (6+6+4 on classic CAN) and single-stage (16 on CAN FD) unique ID queries with
 * FOLLOWUP_TIMEOUT_MS (500 ms) expiry, spec-standard findFreeNodeID() selection in [1, 125],
 * passive NodeStatus + GetNodeInfo discovery of pre-existing nodes, and table seed/query APIs
 * for persistent storage.
 */
#include "dronecan_core.h"
#ifdef DC_STANDALONE_SERVICES
#include "dc_services_types.h"
#endif
#include "dc_services.h"

#if DC_FEATURE_SERVICES

/* The format dc_publish sends in, so payloads are encoded for the frames that carry them. */
static bool node_fd(const dc_services_t* s) { return dc_node_sends_fd(s->node); }

/* @implements REQ-SVC-HLR-001, REQ-SVC-LLR-002, CON-CORE-001 */
static void update_status(dc_services_t* s, uint64_t now)
{
    /* Whole seconds since init, counted up so no 64-bit division is linked.  A timestamp from
     * before init (a frame captured earlier and drained late) leaves the uptime as it is. */
    if (now < s->uptime_base_us) {
        return;
    }
    while ((now - s->uptime_base_us) >= 1000000U) {
        s->uptime_base_us += 1000000U;
        s->info.status.uptime_sec++;
    }
}

/* @implements REQ-SVC-HLR-001, REQ-SVC-LLR-003 */
static void publish_status(dc_services_t* s, uint64_t now)
{
    uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    update_status(s, now);
    const int32_t n = dc_encode_uavcan_protocol_NodeStatus(&s->info.status, buf, !node_fd(s));
    (void)dc_publish(s->node, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED,
                     DC_NODE_STATUS_PRIORITY, buf, (uint16_t)n, now);
}

/* @implements REQ-SVC-HLR-002, REQ-SVC-LLR-004, CON-CORE-001 */
void dc_services_on_get_node_info(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    dc_services_t* s = (dc_services_t*)user;
    if (t->transfer != DC_TRANSFER_REQUEST) {
        return;
    }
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
    const uint32_t span = (hi - lo) + 1U;
    const uint32_t us = (lo + (r % span)) * 1000U;      /* at most 65.5 s: fits 32 bits */
    return (uint64_t)us;
}

static void restart_request_timer(dc_services_t* s, uint64_t now)
{
    s->request_at_us = now + random_ms(s, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_REQUEST_PERIOD_MS,
                                       UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_REQUEST_PERIOD_MS);
}

/* @implements REQ-SVC-HLR-003, REQ-SVC-LLR-005 */
static void send_request(dc_services_t* s, uint8_t offset, uint64_t now)
{
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    dc_zero(&m, sizeof m);
#if DC_FRAME_FD
    const bool fd = node_fd(s);
    const uint8_t per = fd ? 16U : ALLOC_UID_PER_REQUEST;
#else
    const bool fd = false;
    const uint8_t per = ALLOC_UID_PER_REQUEST;
#endif
    m.node_id = s->preferred_node_id;
    m.first_part_of_unique_id = offset == 0U;
    const uint8_t rem = (uint8_t)(16U - offset);
    m.unique_id.len = (rem < per) ? rem : per;
    dc_copy(m.unique_id.data, &s->info.hardware_version.unique_id[offset], m.unique_id.len);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&m, buf, !fd);
    (void)dc_publish(s->node, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                     UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, DC_NODE_STATUS_PRIORITY, buf,
                     (uint16_t)n, now);
}

/* @implements REQ-SVC-HLR-003, REQ-SVC-LLR-006, REQ-SVC-LLR-007 */
static void allocation_client_rx(dc_node_t* node, const dc_transfer_t* t, dc_services_t* s)
{
    if (s->random == NULL) {
        return;
    }
    /* Rule C: any Allocation message restarts the request timer and ends a pending follow-up. */
    restart_request_timer(s, t->timestamp_us);
    s->followup_pending = false;
    if (t->source == 0U) {
        return;      /* another allocatee's request */
    }
    struct uavcan_protocol_dynamic_node_id_Allocation m;
    if (dc_decode_uavcan_protocol_dynamic_node_id_Allocation(t->payload, t->length, &m, !t->canfd) < 0) {
        return;
    }
    if (m.unique_id.len == 0U) {
        return;
    }
    for (uint8_t i = 0; i < m.unique_id.len; i++) {
        if (m.unique_id.data[i] != s->info.hardware_version.unique_id[i]) {
            return;   /* not for us */
        }
    }
    if (m.unique_id.len < 16U) {      /* rule D: send the next part after a random delay */
        s->followup_pending = true;
        s->followup_offset = m.unique_id.len;
        s->followup_at_us = t->timestamp_us +
                            random_ms(s, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MIN_FOLLOWUP_DELAY_MS,
                                      UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_FOLLOWUP_DELAY_MS);
    } else if ((m.node_id >= 1U) && (m.node_id <= 125U)) {     /* rule E: allocated (126, 127: tools only) */
        dc_node_set_id(node, m.node_id);
        s->next_status_us = t->timestamp_us;
    } else {
        /* 126 and 127 are reserved for tools */
    }
}
#endif

#if DC_FEATURE_ALLOCATOR
#define ALLOC_DISCOVER_MAX_RETRIES 2U

static bool mask_get(const uint8_t mask[16], uint8_t id)
{
    return (id >= 1U) && (id <= 127U) && ((mask[id >> 3] & (uint8_t)(1U << (id & 7U))) != 0U);
}

static void mask_set(uint8_t mask[16], uint8_t id)
{
    mask[id >> 3] |= (uint8_t)(1U << (id & 7U));
}

static void mask_clear(uint8_t mask[16], uint8_t id)
{
    mask[id >> 3] &= (uint8_t)~(1U << (id & 7U));
}

static bool uid_is_zero(const uint8_t uid[16])
{
    uint8_t acc = 0;
    for (uint8_t i = 0; i < 16U; i++) {
        acc |= uid[i];
    }
    return acc == 0U;
}

static bool uid_equal(const uint8_t a[16], const uint8_t b[16])
{
    for (uint8_t i = 0; i < 16U; i++) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

static bool alloc_has_undiscovered(const dc_services_t* s)
{
    if (s->alloc_discover_node != 0U) {
        return true;
    }
    for (uint8_t i = 0; i < 16U; i++) {
        if (s->alloc_discover[i] != 0U) {
            return true;
        }
    }
    return false;
}

static void alloc_notify(dc_services_t* s, uint8_t node_id, const uint8_t uid[16], bool notify)
{
    if (notify && (s->on_allocated != NULL)) {
        s->on_allocated(node_id, uid, s->on_allocated_user);
    }
}

/* Binds uid to node_id as one operation: any other unique ID bound to node_id loses its binding,
 * and so does the node ID uid was bound to before (which stays occupied until the table is
 * cleared or the allocator restarts).  A NULL or all-zero uid marks node_id occupied by a node
 * whose unique ID is not known, which no binding can claim: an existing binding to it is dropped.
 * A full table stores nothing and changes no occupancy: false. */
static bool alloc_store_entry(dc_services_t* s, uint8_t node_id, const uint8_t uid[16], bool notify)
{
    static const uint8_t none[16] = {0};
    if ((node_id == 0U) || (node_id > 127U)) {
        return false;
    }
    const bool known = (uid != NULL) && (!uid_is_zero(uid));

    uint8_t mine = DC_ALLOCATOR_MAX_ENTRIES;
    uint8_t held = DC_ALLOCATOR_MAX_ENTRIES;
    uint8_t empty = DC_ALLOCATOR_MAX_ENTRIES;
    for (uint8_t i = 0; i < DC_ALLOCATOR_MAX_ENTRIES; i++) {
        const dc_allocation_entry_t* e = &s->alloc_entries[i];
        if (e->node_id == 0U) {
            if (empty == DC_ALLOCATOR_MAX_ENTRIES) {
                empty = i;
            }
        } else if (known && uid_equal(e->unique_id, uid)) {
            mine = i;
        } else if (e->node_id == node_id) {
            held = i;
        } else {
            /* unrelated occupied slot */
        }
    }
    if (!known) {
        mask_set(s->alloc_occupied, node_id);
        if (held != DC_ALLOCATOR_MAX_ENTRIES) {
            dc_zero(&s->alloc_entries[held], sizeof s->alloc_entries[held]);
            alloc_notify(s, node_id, none, notify);
        }
        return true;
    }
    if ((mine != DC_ALLOCATOR_MAX_ENTRIES) && (s->alloc_entries[mine].node_id == node_id)) {   /* unchanged */
        mask_set(s->alloc_occupied, node_id);
        return true;
    }

    const uint8_t slot = (mine != DC_ALLOCATOR_MAX_ENTRIES)
                             ? mine
                             : ((held != DC_ALLOCATOR_MAX_ENTRIES) ? held : empty);
    if (slot == DC_ALLOCATOR_MAX_ENTRIES) {
        return false;
    }
    mask_set(s->alloc_occupied, node_id);
    const uint8_t vacated = (mine != DC_ALLOCATOR_MAX_ENTRIES) ? s->alloc_entries[mine].node_id : 0U;
    if ((held != DC_ALLOCATOR_MAX_ENTRIES) && (held != slot)) {
        dc_zero(&s->alloc_entries[held], sizeof s->alloc_entries[held]);
    }
    s->alloc_entries[slot].node_id = node_id;
    dc_copy(s->alloc_entries[slot].unique_id, uid, 16U);
    alloc_notify(s, node_id, uid, notify);
    if (vacated != 0U) {
        alloc_notify(s, vacated, none, notify);
    }
    return true;
}
static void alloc_register_self(dc_services_t* s)
{
    if ((s->node == NULL) || (s->node->node_id == 0U)) {
        return;
    }
    const uint8_t id = s->node->node_id;
    mask_set(s->alloc_occupied, id);
    mask_set(s->alloc_checked, id);
    mask_clear(s->alloc_discover, id);
    if (!uid_is_zero(s->info.hardware_version.unique_id)) {
        (void)alloc_store_entry(s, id, s->info.hardware_version.unique_id, false);
    }
    s->alloc_self_registered = true;
}

static uint8_t alloc_find_free(const dc_services_t* s, uint8_t preferred)
{
    const uint8_t lo = (s->allocator_min_id != 0U) ? s->allocator_min_id : (uint8_t)DC_ALLOCATOR_MIN_NODE_ID;
    const uint8_t hi = (s->allocator_max_id != 0U) ? s->allocator_max_id : (uint8_t)DC_ALLOCATOR_MAX_NODE_ID;
    if ((hi > 125U) || (lo > hi)) {
        return 0U;
    }
    if ((preferred >= lo) && (preferred <= hi)) {
        for (uint8_t id = preferred; id <= hi; id++) {
            if (!mask_get(s->alloc_occupied, id)) {
                return id;
            }
        }
        for (uint8_t id = preferred; id >= lo; id--) {
            if (!mask_get(s->alloc_occupied, id)) {
                return id;
            }
        }
        return 0U;
    }
    if ((preferred > 0U) && (preferred < lo)) {
        for (uint8_t id = lo; id <= hi; id++) {
            if (!mask_get(s->alloc_occupied, id)) {
                return id;
            }
        }
        return 0U;
    }
    for (uint8_t id = hi; id >= lo; id--) {
        if (!mask_get(s->alloc_occupied, id)) {
            return id;
        }
    }
    return 0U;
}

static void allocator_publish(dc_services_t* s, uint8_t node_id, const uint8_t* uid, uint8_t uid_len, uint64_t now)
{
    struct uavcan_protocol_dynamic_node_id_Allocation r;
    dc_zero(&r, sizeof r);
    r.node_id = node_id;
    r.first_part_of_unique_id = false;
    r.unique_id.len = uid_len;
    dc_copy(r.unique_id.data, uid, uid_len);
    uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_dynamic_node_id_Allocation(&r, buf, !node_fd(s));
    (void)dc_publish(s->node, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
                     UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, DC_NODE_STATUS_PRIORITY, buf,
                     (uint16_t)n, now);
}

/* @implements REQ-SVC-HLR-004, REQ-SVC-LLR-008, REQ-SVC-LLR-009, REQ-SVC-LLR-010 */
static void allocator_server_rx(dc_node_t* node, const dc_transfer_t* t, dc_services_t* s)
{
#if !DC_FEATURE_ALLOCATION
    if (node->node_id == 0U) {
        return;
    }
#else
    (void)node;
#endif
    if (!s->alloc_self_registered) {
        alloc_register_self(s);
    }

    /* Non-anonymous Allocation transfers come from another allocator: reset our in-flight query. */
    if (t->source != 0U) {
        s->alloc_query_len = 0;
        return;
    }

    /* Defer granting while newly-seen nodes on the bus are being discovered via GetNodeInfo. */
    if (alloc_has_undiscovered(s)) {
        return;
    }

    struct uavcan_protocol_dynamic_node_id_Allocation m;
    if (dc_decode_uavcan_protocol_dynamic_node_id_Allocation(t->payload, t->length, &m, !t->canfd) < 0) {
        return;
    }

    const uint8_t max_req = t->canfd ? 16U : (uint8_t)UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST;
    if ((m.unique_id.len == 0U) || (m.unique_id.len > max_req)) {
        return;
    }

    /* Reset stale partial query past FOLLOWUP_TIMEOUT_MS (500 ms). */
    const uint64_t timeout_us = (uint64_t)UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_FOLLOWUP_TIMEOUT_MS * 1000ULL;
    if ((s->alloc_query_len > 0U) && ((t->timestamp_us - s->alloc_query_ts_us) > timeout_us)) {
        s->alloc_query_len = 0;
    }

    if (m.first_part_of_unique_id) {
        dc_copy(s->alloc_query_uid, m.unique_id.data, m.unique_id.len);
        s->alloc_query_len = m.unique_id.len;
        s->alloc_query_ts_us = t->timestamp_us;
    } else {
        if ((s->alloc_query_len == 0U) || (((uint16_t)s->alloc_query_len + m.unique_id.len) > 16U)) {
            return;
        }
        dc_copy(&s->alloc_query_uid[s->alloc_query_len], m.unique_id.data, m.unique_id.len);
        s->alloc_query_len = (uint8_t)(s->alloc_query_len + m.unique_id.len);
        s->alloc_query_ts_us = t->timestamp_us;
    }

    if (s->alloc_query_len < 16U) {
        allocator_publish(s, 0U, s->alloc_query_uid, s->alloc_query_len, t->timestamp_us);
        return;
    }

    /* An all-zero unique ID names no device ("not available"): granting it would record no
     * binding, so every restart of an unprogrammed node would take another ID. */
    if (uid_is_zero(s->alloc_query_uid)) {
        s->alloc_query_len = 0;
        return;
    }

    /* Complete 16-byte unique ID collected: find existing allocation or assign a free node ID. */
    uint8_t allocated = dc_allocator_find_uid(s, s->alloc_query_uid);
    if (allocated > 125U) {
        /* 126 and 127 are never allocated (the allocation client takes 1..125 only): a binding
         * there (a seed, say) keeps the ID occupied, and the unique ID is given an allocatable
         * ID, which moves its binding. */
        allocated = 0U;
    }
    if (allocated == 0U) {
        allocated = alloc_find_free(s, m.node_id);
        if (allocated != 0U) {
            if (alloc_store_entry(s, allocated, s->alloc_query_uid, true)) {
                mask_set(s->alloc_checked, allocated);
                mask_clear(s->alloc_discover, allocated);
            } else {
                allocated = 0U;        /* table full: an ID granted unrecorded could be granted twice */
            }
        }
    }
    if (allocated != 0U) {
        allocator_publish(s, allocated, s->alloc_query_uid, 16U, t->timestamp_us);
    }
    s->alloc_query_len = 0;
}

/* @implements REQ-SVC-HLR-005, REQ-SVC-LLR-012 */
void dc_services_on_node_status(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    dc_services_t* s = (dc_services_t*)user;
    if ((t->transfer != DC_TRANSFER_MESSAGE) || (t->source == 0U) || (t->source > 127U)) {
        return;
    }
    struct uavcan_protocol_NodeStatus m;
    if (dc_decode_uavcan_protocol_NodeStatus(t->payload, t->length, &m, !t->canfd) < 0) {
        return;
    }

    if (s->on_node_status != NULL) {
        s->on_node_status(t->source, &m, s->on_node_status_user);
    }

    if (t->source != node->node_id) {
        mask_set(s->alloc_occupied, t->source);
        /* A node that restarted (its uptime went back) or comes back after OFFLINE_TIMEOUT_MS may be
         * another device that took the ID: what was checked before is checked again, so a binding
         * its former holder's unique ID still has is not granted onto it. */
        const uint32_t seen_ms = (uint32_t)(t->timestamp_us / 1000ULL);
        if (mask_get(s->alloc_status_seen, t->source) &&
            ((m.uptime_sec < s->alloc_last_uptime_s[t->source]) ||
             ((seen_ms - s->alloc_last_seen_ms[t->source]) > (uint32_t)UAVCAN_PROTOCOL_NODESTATUS_OFFLINE_TIMEOUT_MS))) {
            mask_clear(s->alloc_checked, t->source);
        }
        mask_set(s->alloc_status_seen, t->source);
        s->alloc_last_uptime_s[t->source] = m.uptime_sec;
        s->alloc_last_seen_ms[t->source] = seen_ms;
        /* A binding from the table (seeded from storage, say) does not show who holds the ID now:
         * every node seen is asked for its unique ID once, and allocation waits for the answers. */
        if (s->allocator_enabled && (!mask_get(s->alloc_checked, t->source)) && (t->source != s->alloc_discover_node)) {
            mask_set(s->alloc_discover, t->source);
        }
    }
}

/* Only through the allocator's own request (see dc_services.h): the response matched to it, or its
 * timeout.
 * @implements REQ-SVC-HLR-005, REQ-SVC-LLR-014 */
void dc_services_on_get_node_info_response(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    (void)node;
    dc_services_t* s = (dc_services_t*)user;
    if ((t->transfer != DC_TRANSFER_RESPONSE) || (t->source == 0U) || (t->source > 127U)) {
        return;
    }

    /* Decoded into this instance: allocators on separate threads do not share it. */
    struct uavcan_protocol_GetNodeInfoResponse* resp = &s->alloc_peer_info;
    if (t->timed_out || (dc_decode_uavcan_protocol_GetNodeInfoResponse(t->payload, t->length, resp, !t->canfd) < 0)) {
        /* No answer, or one that does not decode (its request is matched and gone either way):
         * ask again, or give up on the node, so discovery and allocation go on. */
        if (s->alloc_discover_node == t->source) {
            if (s->alloc_discover_retries < ALLOC_DISCOVER_MAX_RETRIES) {
                s->alloc_discover_retries++;
                mask_set(s->alloc_discover, t->source);
            } else {
                /* The node holding this ID never said who it is, so a binding to it is not
                 * trusted: the ID stays occupied, bound to no unique ID, and the unique ID it was
                 * bound to is given a free ID when it asks (granting this one could collide). */
                (void)alloc_store_entry(s, t->source, NULL, true);
                mask_set(s->alloc_checked, t->source);
                mask_clear(s->alloc_discover, t->source);
                s->alloc_discover_retries = 0;
            }
            s->alloc_discover_node = 0;
        }
        return;
    }

    (void)alloc_store_entry(s, t->source, resp->hardware_version.unique_id, true);
    mask_set(s->alloc_checked, t->source);
    mask_clear(s->alloc_discover, t->source);
    if (s->alloc_discover_node == t->source) {
        s->alloc_discover_node = 0;
        s->alloc_discover_retries = 0;
    }
}

/* @implements REQ-SVC-HLR-004, REQ-SVC-HLR-005, REQ-SVC-LLR-008, REQ-SVC-LLR-009, REQ-SVC-LLR-013 */
static void allocator_tick(dc_services_t* s, uint64_t now)
{
    if ((!s->allocator_enabled) || (s->node->node_id == 0U)) {
        return;
    }
    if (!s->alloc_self_registered) {
        alloc_register_self(s);
    }

    const uint64_t timeout_us = (uint64_t)UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_FOLLOWUP_TIMEOUT_MS * 1000ULL;
    if ((s->alloc_query_len > 0U) && ((now - s->alloc_query_ts_us) > timeout_us)) {
        s->alloc_query_len = 0;
    }

    if (s->alloc_discover_node != 0U) {
        return;
    }

    for (uint8_t id = 1U; id <= 127U; id++) {
        if (!mask_get(s->alloc_discover, id)) {
            continue;
        }
        if (s->node->cfg.pending_requests == 0U) {
            /* No pending request slots configured: the node cannot be asked who it is, so, as when
             * it never answers, a binding to its ID is not trusted: the ID stays occupied, bound
             * to no unique ID. */
            (void)alloc_store_entry(s, id, NULL, true);
            mask_clear(s->alloc_discover, id);
            mask_set(s->alloc_checked, id);
            continue;
        }
        uint8_t empty[1] = {0};
        const int32_t r = dc_request(s->node, id, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID,
                                     UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, 30U, empty, 0U, now,
                                     dc_services_on_get_node_info_response, s);
        if (r >= 0) {
            mask_clear(s->alloc_discover, id);
            s->alloc_discover_node = id;
        }
        return;
    }
}

/* @implements REQ-SVC-HLR-004, REQ-SVC-LLR-008, REQ-SVC-LLR-011 */
void dc_allocator_enable(dc_services_t* s, bool enabled)
{
    s->allocator_enabled = enabled;
    if (enabled) {
        alloc_register_self(s);
    } else {
        s->alloc_query_len = 0;
        s->alloc_discover_node = 0;
        s->alloc_discover_retries = 0;
        dc_zero(s->alloc_discover, sizeof s->alloc_discover);
    }
}

bool dc_allocator_seed(dc_services_t* s, uint8_t node_id, const uint8_t unique_id[16])
{
    /* A seed reserves its ID for its unique ID but is not checked: when a node announces on that
     * ID, it is asked who it is before the binding is granted again. */
    return alloc_store_entry(s, node_id, unique_id, false);
}

void dc_allocator_clear(dc_services_t* s)
{
    dc_zero(s->alloc_occupied, sizeof s->alloc_occupied);
    dc_zero(s->alloc_discover, sizeof s->alloc_discover);
    dc_zero(s->alloc_checked, sizeof s->alloc_checked);
    dc_zero(s->alloc_status_seen, sizeof s->alloc_status_seen);
    dc_zero(s->alloc_entries, sizeof s->alloc_entries);
    s->alloc_query_len = 0;
    s->alloc_discover_node = 0;
    s->alloc_discover_retries = 0;
    s->alloc_self_registered = false;
    if (s->allocator_enabled) {
        alloc_register_self(s);
    }
}

uint8_t dc_allocator_count(const dc_services_t* s)
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < DC_ALLOCATOR_MAX_ENTRIES; i++) {
        if (s->alloc_entries[i].node_id != 0U) {
            count++;
        }
    }
    return count;
}

const dc_allocation_entry_t* dc_allocator_get(const dc_services_t* s, uint8_t index)
{
    uint8_t seen = 0;
    for (uint8_t i = 0; i < DC_ALLOCATOR_MAX_ENTRIES; i++) {
        if (s->alloc_entries[i].node_id != 0U) {
            if (seen == index) {
                return &s->alloc_entries[i];
            }
            seen++;
        }
    }
    return NULL;
}

uint8_t dc_allocator_find_uid(const dc_services_t* s, const uint8_t unique_id[16])
{
    if ((unique_id == NULL) || uid_is_zero(unique_id)) {
        return 0U;
    }
    for (uint8_t i = 0; i < DC_ALLOCATOR_MAX_ENTRIES; i++) {
        if ((s->alloc_entries[i].node_id != 0U) && uid_equal(s->alloc_entries[i].unique_id, unique_id)) {
            return s->alloc_entries[i].node_id;
        }
    }
    return 0U;
}

bool dc_allocator_is_occupied(const dc_services_t* s, uint8_t node_id)
{
    return mask_get(s->alloc_occupied, node_id);
}
#endif

#if DC_FEATURE_ALLOCATION || DC_FEATURE_ALLOCATOR
/* @implements REQ-SVC-HLR-003, REQ-SVC-LLR-006, REQ-SVC-HLR-004, REQ-SVC-LLR-009 */
void dc_services_on_allocation(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    dc_services_t* s = (dc_services_t*)user;
#if DC_FEATURE_ALLOCATION
    if (node->node_id == 0U) {
        allocation_client_rx(node, t, s);
        return;
    }
#endif
#if DC_FEATURE_ALLOCATOR
    if (s->allocator_enabled) {
        allocator_server_rx(node, t, s);
    }
#endif
}
#endif

/* @implements REQ-SVC-HLR-001, REQ-SVC-LLR-001, REQ-SVC-LLR-003, REQ-SVC-HLR-003, REQ-SVC-LLR-005, REQ-SVC-LLR-007 */
void dc_services_init(dc_services_t* s, dc_node_t* node, uint64_t now)
{
    s->node = node;
    s->uptime_base_us = now;
    s->info.status.uptime_sec = 0;
    s->next_status_us = now;
    if (s->status_period_ms == 0U) {
        s->status_period_ms = 1000U;
    }
#if DC_FEATURE_ALLOCATION
    s->followup_pending = false;
    if (s->random != NULL) {
        restart_request_timer(s, now);     /* rule A */
    }
#endif
#if DC_FEATURE_ALLOCATOR
    s->alloc_query_len = 0;
    s->alloc_discover_node = 0;
    s->alloc_discover_retries = 0;
    s->alloc_self_registered = false;
    dc_zero(s->alloc_discover, sizeof s->alloc_discover);
    if (s->allocator_enabled) {
        alloc_register_self(s);
    }
#endif
}

void dc_services_tick(dc_services_t* s, uint64_t now)
{
#if DC_FEATURE_ALLOCATION
    if ((s->node->node_id == 0U) && (s->random != NULL)) {
        /* One stage per tick: a follow-up and a new first part sent together could reach the
         * allocator in either order (their discriminators differ), and the first part would
         * reset it while the follow-up is in flight.  A follow-up restarts the request timer. */
        if (s->followup_pending && (now >= s->followup_at_us)) {
            s->followup_pending = false;
            restart_request_timer(s, now);
            send_request(s, s->followup_offset, now);
        } else if (now >= s->request_at_us) {     /* rule B */
            restart_request_timer(s, now);
            send_request(s, 0, now);
        } else {
            /* waiting for next allocation timer */
        }
        return;                            /* anonymous nodes send nothing else */
    }
#endif
#if DC_FEATURE_ALLOCATOR
    allocator_tick(s, now);
#endif
    if ((s->node->node_id != 0U) && (now >= s->next_status_us)) {
        publish_status(s, now);
        const uint32_t period_us = (uint32_t)s->status_period_ms * 1000U;
        s->next_status_us = now + period_us;
    }
}

#endif /* DC_FEATURE_SERVICES */
