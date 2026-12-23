/*
 * Built-in node services: NodeStatus, the GetNodeInfo server, the dynamic node ID
 * allocation client, and the centralized dynamic node ID allocator server.  MIT licence.
 * @implements REQ-SVC-HLR-001, REQ-SVC-HLR-002, REQ-SVC-HLR-003, REQ-SVC-HLR-004, REQ-SVC-HLR-005, REQ-SVC-LLR-001, CON-CORE-001, CON-CORE-003
 *
 * Copied into dronecan.h after the generated types it uses.  Usage:
 *
 *     #define APP_SUBS(X) X(DC_XFER_..., 2U, on_msg, NULL)
 *     static dc_services_t svc;          // fill svc.info (name, versions, unique ID) first
 *     static const dc_subscription_t subs[] = {
 *         DC_SERVICES_SUBSCRIPTIONS(&svc),
 *         APP_SUBS(DC_SUB_ENTRY)
 *     };
 *     static _Alignas(8) uint8_t arena[
 *         DC_SERVICES_ARENA_SIZE(APP_SUBS, tx_capacity, tid_slots, pending_requests)];
 *     dc_node_init(&node, &config, arena, sizeof arena);   // config.subscriptions = subs
 *     dc_services_init(&svc, &node, now_us);
 *     ... every ~10 ms: dc_node_tick(&node, now); dc_services_tick(&svc, now);
 *
 * Set svc.info.status.health, .mode and .vendor_specific_status_code at any time; the
 * services keep uptime_sec current, publish NodeStatus while the node has an ID, and answer
 * GetNodeInfo from svc.info.  With allocation, a node that starts with ID 0 requests one.
 * With allocator, set svc.allocator_enabled = true (or call dc_allocator_enable(&svc, true))
 * on a node with a valid ID (and cfg.pending_requests >= 1 for passive GetNodeInfo discovery)
 * to serve uavcan.protocol.dynamic_node_id.Allocation requests.
 */
#ifndef DC_SERVICES_H
#define DC_SERVICES_H

#if DC_FEATURE_SERVICES

#ifndef DC_FEATURE_ALLOCATOR
#define DC_FEATURE_ALLOCATOR 0
#endif

#ifndef DC_NODE_STATUS_PRIORITY
#define DC_NODE_STATUS_PRIORITY 24U      /* "low" */
#endif

#if DC_FEATURE_ALLOCATOR
#ifndef DC_ALLOCATOR_MAX_ENTRIES
#define DC_ALLOCATOR_MAX_ENTRIES 32U
#endif
#ifndef DC_ALLOCATOR_MIN_NODE_ID
#define DC_ALLOCATOR_MIN_NODE_ID 1U
#endif
#ifndef DC_ALLOCATOR_MAX_NODE_ID
#define DC_ALLOCATOR_MAX_NODE_ID 125U
#endif
/* NodeStatus sender sessions: the allocator sees a node only while it holds one, and an ID it
 * does not see can be granted.  Every node publishes at least once a second, so each live node
 * keeps its session: one per node ID (sizeof(dc_session_t) + the 7-byte buffer, plus 63 bytes of
 * CAN FD padding in FD builds, each).  Lower it only on a bus known to hold fewer nodes. */
#ifndef DC_ALLOCATOR_STATUS_SENDERS
#define DC_ALLOCATOR_STATUS_SENDERS 127U
#endif

typedef struct {
    uint8_t node_id;           /* 0 = unused slot; 1..127 = assigned node ID */
    uint8_t unique_id[16];     /* all-zero = occupied node whose unique ID is not known */
} dc_allocation_entry_t;

typedef void (*dc_allocator_change_fn)(uint8_t node_id, const uint8_t unique_id[16], void* user);
typedef void (*dc_node_status_fn)(uint8_t source_node_id, const struct uavcan_protocol_NodeStatus* status, void* user);
#endif

typedef struct {
    /* Application settings. */
    struct uavcan_protocol_GetNodeInfoResponse info;   /* status is kept current here */
    uint16_t status_period_ms;           /* 0 means 1000; the message allows 2 to 1000 */
#if DC_FEATURE_ALLOCATION
    uint8_t preferred_node_id;           /* 0: no preference */
    uint32_t (*random)(void* user);      /* randomises allocation timing; required */
    void* random_user;
#endif
#if DC_FEATURE_ALLOCATOR
    bool allocator_enabled;              /* runtime switch; default false until enabled */
    uint8_t allocator_min_id;            /* 0 -> DC_ALLOCATOR_MIN_NODE_ID (1) */
    uint8_t allocator_max_id;            /* 0 -> DC_ALLOCATOR_MAX_NODE_ID (125) */
    dc_allocator_change_fn on_allocated; /* notified when a peer UID <-> node_id binding changes; an
                                            all-zero unique_id: node_id's binding was removed */
    void* on_allocated_user;
    dc_node_status_fn on_node_status;    /* optional observer for received NodeStatus messages */
    void* on_node_status_user;
#endif
    /* Internal. */
    dc_node_t* node;
    uint64_t uptime_base_us;
    uint64_t next_status_us;
    uint8_t response[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];   /* per instance: nodes may run on separate threads */
#if DC_FEATURE_ALLOCATION
    uint64_t request_at_us;
    uint64_t followup_at_us;
    uint8_t followup_offset;
    bool followup_pending;
#endif
#if DC_FEATURE_ALLOCATOR
    uint8_t alloc_occupied[16];          /* 128-bit mask of occupied node IDs (1..127) */
    uint8_t alloc_discover[16];          /* 128-bit mask of nodes queued for GetNodeInfo discovery */
    uint8_t alloc_checked[16];           /* 128-bit mask of nodes already discovered or timed out */
    uint8_t alloc_status_seen[16];       /* 128-bit mask of nodes whose last NodeStatus is below */
    uint32_t alloc_last_uptime_s[128];   /* per node: uptime and receive time (2^14 us, wrapping) of */
    uint32_t alloc_last_seen[128];       /* its last NodeStatus, to see it restart or come back */
    uint8_t alloc_query_uid[16];
    uint8_t alloc_query_len;
    uint8_t alloc_discover_node;
    uint8_t alloc_discover_retries;
    bool alloc_self_registered;
    uint64_t alloc_query_ts_us;
    dc_allocation_entry_t alloc_entries[DC_ALLOCATOR_MAX_ENTRIES];
    struct uavcan_protocol_GetNodeInfoResponse alloc_peer_info;   /* per instance, as response */
#endif
} dc_services_t;

void dc_services_init(dc_services_t* s, dc_node_t* node, uint64_t now_us);
void dc_services_tick(dc_services_t* s, uint64_t now_us);

#if DC_FEATURE_ALLOCATOR
void dc_allocator_enable(dc_services_t* s, bool enabled);
bool dc_allocator_seed(dc_services_t* s, uint8_t node_id, const uint8_t unique_id[16]);
void dc_allocator_clear(dc_services_t* s);
uint8_t dc_allocator_count(const dc_services_t* s);
const dc_allocation_entry_t* dc_allocator_get(const dc_services_t* s, uint8_t index);
uint8_t dc_allocator_find_uid(const dc_services_t* s, const uint8_t unique_id[16]);
bool dc_allocator_is_occupied(const dc_services_t* s, uint8_t node_id);
#endif

/* Subscription handlers; DC_SERVICES_SUBSCRIPTIONS lists them for the node's table. */
void dc_services_on_get_node_info(dc_node_t* node, const dc_transfer_t* transfer, void* services);
#if DC_FEATURE_ALLOCATION || DC_FEATURE_ALLOCATOR
void dc_services_on_allocation(dc_node_t* node, const dc_transfer_t* transfer, void* services);
#define DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc) , \
    {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, \
     UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 2, dc_services_on_allocation, (svc)}
#define DC_SERVICES_ALLOC_SUB_COUNT 1U
#define DC_SERVICES_ALLOC_SENDERS 2U
#define DC_SERVICES_ALLOC_RX_BUFFERS \
    DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 2U)
#else
#define DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc)
#define DC_SERVICES_ALLOC_SUB_COUNT 0U
#define DC_SERVICES_ALLOC_SENDERS 0U
#define DC_SERVICES_ALLOC_RX_BUFFERS ((size_t)0U)
#endif
#if DC_FEATURE_ALLOCATOR
void dc_services_on_node_status(dc_node_t* node, const dc_transfer_t* transfer, void* services);
/* The handler of the allocator's own GetNodeInfo requests: the node calls it with the response
 * matched to the request (server, transfer ID), or with its timeout. */
void dc_services_on_get_node_info_response(dc_node_t* node, const dc_transfer_t* transfer, void* services);
/* The GetNodeInfo response subscription only reassembles responses, with no handler: one that
 * matches no pending request (a late answer to an earlier, timed-out request, perhaps from the
 * ID's previous holder) is dropped, not taken as the current holder's unique ID. */
#define DC_SERVICES_ALLOCATOR_SUBSCRIPTIONS(svc) , \
    {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_NODESTATUS_ID, UAVCAN_PROTOCOL_NODESTATUS_CRC_SEED, \
     UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, DC_ALLOCATOR_STATUS_SENDERS, dc_services_on_node_status, (svc)}, \
    {DC_TRANSFER_RESPONSE, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_ID, UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_CRC_SEED, \
     UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1, NULL, (svc)}
#if (DC_ALLOCATOR_STATUS_SENDERS != 0U)
#define DC_SERVICES_ALLOCATOR_STATUS_EFF DC_ALLOCATOR_STATUS_SENDERS
#else
#define DC_SERVICES_ALLOCATOR_STATUS_EFF 1U
#endif
#define DC_SERVICES_ALLOCATOR_SUB_COUNT 2U
#define DC_SERVICES_ALLOCATOR_SENDERS (((unsigned)(DC_SERVICES_ALLOCATOR_STATUS_EFF)) + 1U)
#define DC_SERVICES_ALLOCATOR_RX_BUFFERS \
    (DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE, DC_SERVICES_ALLOCATOR_STATUS_EFF) + \
     DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE, 1U))
#else
#define DC_SERVICES_ALLOCATOR_SUBSCRIPTIONS(svc)
#define DC_SERVICES_ALLOCATOR_SUB_COUNT 0U
#define DC_SERVICES_ALLOCATOR_SENDERS 0U
#define DC_SERVICES_ALLOCATOR_RX_BUFFERS ((size_t)0U)
#endif
#define DC_SERVICES_SUBSCRIPTIONS(svc) \
    {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, \
     UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 2, dc_services_on_get_node_info, (svc)} \
    DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc) \
    DC_SERVICES_ALLOCATOR_SUBSCRIPTIONS(svc)
/* Compile-time subscription, sender, and RX buffer contributions of DC_SERVICES_SUBSCRIPTIONS()
 * for sizing a static arena with DC_NODE_ARENA_SIZE() / DC_NODE_ARENA_SIZE_DYNAMIC(). */
#define DC_SERVICES_SUBSCRIPTION_COUNT \
    (1U + DC_SERVICES_ALLOC_SUB_COUNT + DC_SERVICES_ALLOCATOR_SUB_COUNT)
#define DC_SERVICES_SENDER_COUNT \
    (2U + DC_SERVICES_ALLOC_SENDERS + DC_SERVICES_ALLOCATOR_SENDERS)
#define DC_SERVICES_RX_BUFFERS \
    (DC_SUB_BUFFER_SIZE(UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 2U) + \
     DC_SERVICES_ALLOC_RX_BUFFERS + \
     DC_SERVICES_ALLOCATOR_RX_BUFFERS)
/* Single-source-of-truth arena size combining DC_SERVICES_SUBSCRIPTIONS() with an application
 * X-macro subscription list (pass DC_NO_SUBS when no application subscriptions are added). */
#define DC_SERVICES_ARENA_SIZE(sub_list, tx_capacity, tid_slots, pending_requests) \
    DC_NODE_ARENA_SIZE( \
        (((size_t)DC_SERVICES_SUBSCRIPTION_COUNT) DC_SUB_APPLY_(sub_list, DC_SUB_COUNT_ENTRY_)), \
        (((size_t)DC_SERVICES_SENDER_COUNT) DC_SUB_APPLY_(sub_list, DC_SUB_SENDERS_ENTRY_)), \
        (DC_SERVICES_RX_BUFFERS DC_SUB_APPLY_(sub_list, DC_SUB_RX_ENTRY_)), \
        (tx_capacity), (tid_slots), (pending_requests))
#define DC_SERVICES_ARENA_SIZE_DYNAMIC(sub_list, tx_capacity, dynamic_blocks, dynamic_buffer_size, \
                                       tid_slots, pending_requests) \
    DC_NODE_ARENA_SIZE_DYNAMIC( \
        (((size_t)DC_SERVICES_SUBSCRIPTION_COUNT) DC_SUB_APPLY_(sub_list, DC_SUB_COUNT_ENTRY_)), \
        (((size_t)DC_SERVICES_SENDER_COUNT) DC_SUB_APPLY_(sub_list, DC_SUB_SENDERS_ENTRY_)), \
        (DC_SERVICES_RX_BUFFERS DC_SUB_APPLY_(sub_list, DC_SUB_RX_ENTRY_)), \
        (tx_capacity), (dynamic_blocks), (dynamic_buffer_size), (tid_slots), (pending_requests))

#endif /* DC_FEATURE_SERVICES */
#endif /* DC_SERVICES_H */
