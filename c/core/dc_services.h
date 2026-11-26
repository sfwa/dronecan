/*
 * Built-in node services: NodeStatus, the GetNodeInfo server, and the dynamic node ID
 * allocation client.  MIT licence.
 *
 * Copied into dronecan.h after the generated types it uses.  Usage:
 *
 *     static dc_services_t svc;          // fill svc.info (name, versions, unique ID) first
 *     static const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&svc), ... };
 *     dc_node_init(&node, &config, arena, sizeof arena);   // config.subscriptions = subs
 *     dc_services_init(&svc, &node, now_us);
 *     ... every ~10 ms: dc_node_tick(&node, now); dc_services_tick(&svc, now);
 *
 * Set svc.info.status.health, .mode and .vendor_specific_status_code at any time; the
 * services keep uptime_sec current, publish NodeStatus while the node has an ID, and answer
 * GetNodeInfo from svc.info.  With allocation, a node that starts with ID 0 requests one.
 */
#if DC_FEATURE_SERVICES

#ifndef DC_NODE_STATUS_PRIORITY
#define DC_NODE_STATUS_PRIORITY 24U      /* "low" */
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
    /* Internal. */
    dc_node_t* node;
    uint64_t uptime_base_us, next_status_us;
    uint8_t response[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];   /* per instance: nodes may run on separate threads */
#if DC_FEATURE_ALLOCATION
    uint64_t request_at_us, followup_at_us;
    uint8_t followup_offset;
    bool followup_pending;
#endif
} dc_services_t;

void dc_services_init(dc_services_t* s, dc_node_t* node, uint64_t now_us);
void dc_services_tick(dc_services_t* s, uint64_t now_us);

/* Subscription handlers; DC_SERVICES_SUBSCRIPTIONS lists them for the node's table. */
void dc_services_on_get_node_info(dc_node_t* node, const dc_transfer_t* transfer, void* services);
#if DC_FEATURE_ALLOCATION
void dc_services_on_allocation(dc_node_t* node, const dc_transfer_t* transfer, void* services);
#define DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc) , \
    {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_CRC_SEED, \
     UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE, 2, dc_services_on_allocation, (svc)}
#else
#define DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc)
#endif
#define DC_SERVICES_SUBSCRIPTIONS(svc) \
    {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_ID, UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_CRC_SEED, \
     UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE, 2, dc_services_on_get_node_info, (svc)} \
    DC_SERVICES_ALLOCATION_SUBSCRIPTION(svc)

#endif /* DC_FEATURE_SERVICES */
