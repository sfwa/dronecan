/*
 * A firmware-style node (generated code, the C transport and the built-in services, starting
 * anonymous so it asks for a node ID) built as a shared library for sfwa_dronecan.vbus.
 * Exports the CNodeLibrary ABI: sim_rx, sim_tx, sim_tick.
 */
#include <string.h>
#include "dronecan.h"

#define EXPORT __attribute__((visibility("default")))

static dc_services_t svc;
static dc_node_t node;
static uint8_t arena[32768] __attribute__((aligned(8)));
static int started;
static uint8_t preferred;
static uint32_t seed = 0x2545F491U;

static uint32_t rnd(void* user)
{
    (void)user;
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}

static void start(uint64_t now)
{
    static const uint8_t uid[16] = {0x53, 0x46, 0x57, 0x41, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    memset(&svc, 0, sizeof svc);
    memcpy(svc.info.hardware_version.unique_id, uid, 16);
    svc.info.software_version.major = 3;
    svc.info.software_version.minor = 1;
    svc.info.name.len = 15;
    memcpy(svc.info.name.data, "org.sfwa.simc01", 15);
    svc.info.status.mode = 0;     /* operational */
    svc.random = rnd;
    svc.status_period_ms = 500;
    svc.preferred_node_id = preferred;
    static const dc_subscription_t subs[] = { DC_SERVICES_SUBSCRIPTIONS(&svc) };
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.subscriptions = subs;
    c.subscription_count = sizeof subs / sizeof subs[0];
    c.node_id = 0;
    c.tx_capacity = 64;
    c.tid_slots = 4;
    if (dc_node_init(&node, &c, arena, sizeof arena) != DC_OK) return;
    dc_services_init(&svc, &node, now);
    started = 1;
}

EXPORT int sim_rx(uint32_t id, const uint8_t* data, uint8_t len, uint8_t fd, uint64_t now_us)
{
    if (!started) start(now_us);
    if (len == 0 || len > DC_FRAME_MAX) return DC_RX_BAD_FRAME;
    dc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = id;
    f.len = len;
    f.flags = fd ? DC_FRAME_FLAG_FD : 0;
    memcpy(f.data, data, len);
    return dc_rx_frame(&node, &f, now_us);
}

EXPORT int sim_tx(uint32_t* id, uint8_t* data, uint8_t* fd)
{
    if (!started) return 0;
    const dc_frame_t* f = dc_tx_peek(&node, DC_IFACE_ALL, 0);
    if (f == NULL) return 0;
    const int len = f->len;
    *id = f->id;
    memcpy(data, f->data, f->len);
    *fd = (f->flags & DC_FRAME_FLAG_FD) ? 1 : 0;
    dc_tx_pop(&node, DC_IFACE_ALL);
    return len;
}

EXPORT void sim_tick(uint64_t now_us)
{
    if (!started) start(now_us);
    dc_node_tick(&node, now_us);
    dc_services_tick(&svc, now_us);
}

EXPORT uint8_t sim_node_id(void) { return node.node_id; }
EXPORT void sim_set_preferred(uint8_t node_id) { preferred = node_id; }     /* before the first tick */
