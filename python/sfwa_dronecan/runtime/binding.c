/*
 * sfwa-dronecan Python binding: the full C core (interpreter, value-list tier, transport with
 * dynamic acceptance) built as one shared library, plus a small glue API that takes and returns
 * only scalars and byte buffers, so ctypes needs no struct layouts beyond dc_value_t.
 * MIT licence.
 *
 * Built by sfwa_dronecan.runtime.native with -I pointing at the core sources.
 */
#define DC_MAX_DEPTH 32

#include "dronecan_core.h"
#include "dc_bits.c"
#include "dc_schema.c"
#include "dc_float16.c"
#include "dc_interp.c"
#include "dc_node.c"

#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define DCPY_API __declspec(dllexport)
#else
#define DCPY_API __attribute__((visibility("default")))
#endif

DCPY_API int dcpy_abi_version(void) { return 1; }

/* ---- Codec: a schema is a blob pointer the caller keeps alive --------------------------- */

static dc_schema_t make_schema(const uint8_t* blob, uint32_t size)
{
    dc_schema_t s;
    s.blob = blob;
    s.size = size;
    s.fields = NULL;
    s.tag_size = 0;
    return s;
}

DCPY_API int dcpy_schema_check(const uint8_t* blob, uint32_t size) { return dc_schema_check(blob, size); }

DCPY_API int32_t dcpy_encode(const uint8_t* blob, uint32_t size, uint16_t type, int part, const dc_value_t* values,
                             uint32_t count, uint8_t* out, uint32_t capacity, int tao, uint32_t* bits)
{
    const dc_schema_t s = make_schema(blob, size);
    size_t b = 0;
    const int32_t r = dc_encode_values_bits(&s, type, (dc_part_t)part, values, count, out, capacity, tao != 0, &b);
    if (bits != NULL) *bits = (uint32_t)b;
    return r;
}

DCPY_API int32_t dcpy_decode(const uint8_t* blob, uint32_t size, uint16_t type, int part, const uint8_t* in,
                             uint32_t length, dc_value_t* values, uint32_t capacity, uint32_t* count, int tao,
                             uint32_t* bits)
{
    const dc_schema_t s = make_schema(blob, size);
    size_t n = 0, b = 0;
    const int32_t r = dc_decode_values_bits(&s, type, (dc_part_t)part, in, length, values, capacity, &n, tao != 0, &b);
    if (count != NULL) *count = (uint32_t)n;
    if (bits != NULL) *bits = (uint32_t)b;
    return r;
}

DCPY_API uint16_t dcpy_crc16(uint16_t crc, const uint8_t* data, uint32_t length) { return dc_crc16(crc, data, length); }

/* ---- Transport ------------------------------------------------------------------------- */

/* Return the type's CRC seed to receive it, or -1 to decline. */
typedef int32_t (*dcpy_accept_t)(void* user, uint8_t transfer, uint16_t data_type_id, uint8_t source);
/* A completed transfer; the payload is valid only during the call. */
typedef void (*dcpy_deliver_t)(void* user, const uint8_t* payload, uint32_t length, uint16_t data_type_id,
                               uint8_t transfer, uint8_t source, uint8_t destination, uint8_t transfer_id,
                               uint8_t priority, uint8_t iface, uint8_t formats, uint64_t timestamp_us);
/* formats: bit 0 a frame was CAN FD, bit 1 frames of both formats (the encoding is ambiguous). */

typedef struct {
    dc_node_t node;                  /* first, so the transport's callbacks can find the rest */
    dcpy_accept_t accept;
    dcpy_deliver_t deliver;
    void* user;
    void* arena;
} dcpy_node_t;

static bool glue_accept(dc_node_t* n, uint8_t transfer, uint16_t data_type_id, uint8_t source, uint16_t* crc_seed)
{
    dcpy_node_t* p = (dcpy_node_t*)(void*)n;
    const int32_t seed = p->accept(p->user, transfer, data_type_id, source);
    if (seed < 0) return false;
    *crc_seed = (uint16_t)seed;
    return true;
}

static void glue_deliver(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)user;
    dcpy_node_t* p = (dcpy_node_t*)(void*)n;
    if (t->payload == NULL) return;          /* request timeouts: Python tracks its own */
    p->deliver(p->user, t->payload, t->length, t->data_type_id, t->transfer, t->source, t->destination,
               t->transfer_id, t->priority, t->iface,
               (uint8_t)((t->canfd ? 1U : 0U) | (t->mixed_formats ? 2U : 0U)), t->timestamp_us);
}

DCPY_API void dcpy_node_free(dcpy_node_t* p)
{
    if (p == NULL) return;
    free(p->arena);
    free(p);
}

/* A node that receives every transfer `accept` takes, through the shared block pool. */
DCPY_API dcpy_node_t* dcpy_node_new(uint8_t node_id, int fd, uint8_t interfaces, uint16_t tx_capacity,
                                    uint16_t blocks, uint16_t buffer_size, int promiscuous, dcpy_accept_t accept,
                                    dcpy_deliver_t deliver, void* user)
{
    dcpy_node_t* p = (dcpy_node_t*)calloc(1, sizeof *p);
    if (p == NULL) return NULL;
    p->accept = accept;
    p->deliver = deliver;
    p->user = user;
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = node_id;
    c.interfaces = interfaces ? interfaces : 1U;
    c.fd = fd != 0;
    c.tx_capacity = tx_capacity;
    c.tid_slots = 0;
    c.pending_requests = 0;
    c.accept = glue_accept;
    c.accept_handler = glue_deliver;
    c.dynamic_blocks = blocks;
    c.dynamic_buffer_size = buffer_size;
    c.promiscuous = promiscuous != 0;
    const size_t size = dc_node_arena_size(&c);
    p->arena = size < SIZE_MAX - 8U ? calloc(1, size + 8U) : NULL;
    if (p->arena == NULL) {
        free(p);
        return NULL;
    }
    /* calloc's alignment is at least 8 on every supported platform. */
    if (dc_node_init(&p->node, &c, p->arena, size) != DC_OK) {
        dcpy_node_free(p);
        return NULL;
    }
    return p;
}

DCPY_API void dcpy_node_set_id(dcpy_node_t* p, uint8_t node_id) { dc_node_set_id(&p->node, node_id); }
DCPY_API void dcpy_node_tick(dcpy_node_t* p, uint64_t now_us) { dc_node_tick(&p->node, now_us); }

DCPY_API int dcpy_rx(dcpy_node_t* p, uint32_t id, const uint8_t* data, uint32_t length, uint8_t iface, int fd,
                     uint64_t now_us)
{
    if (length == 0U || length > DC_FRAME_MAX) return DC_RX_BAD_FRAME;
    dc_frame_t f;
    memset(&f, 0, sizeof f);
    f.id = id;
    f.len = (uint8_t)length;
    f.iface = iface;
    f.flags = fd ? DC_FRAME_FLAG_FD : 0U;
    memcpy(f.data, data, length);
    return dc_rx_frame(&p->node, &f, now_us);
}

DCPY_API int32_t dcpy_send(dcpy_node_t* p, uint8_t transfer, uint16_t data_type_id, uint16_t crc_seed,
                           uint8_t destination, uint8_t priority, uint8_t transfer_id, int fd, uint8_t iface_mask,
                           const uint8_t* payload, uint32_t length, uint64_t deadline_us, uint64_t now_us)
{
    if (length > 0xFFFFU) return DC_ERR_ARGUMENT;
    dc_tx_t x;
    memset(&x, 0, sizeof x);
    x.transfer = transfer;
    x.data_type_id = data_type_id;
    x.crc_seed = crc_seed;
    x.destination = destination;
    x.priority = priority;
    x.transfer_id = transfer_id;
    x.fd = fd != 0;
    x.iface_mask = iface_mask;
    x.deadline_us = deadline_us;
    x.payload = payload;
    x.length = (uint16_t)length;
    return dc_send(&p->node, &x, now_us);
}

/* Take the next frame for an interface (DC_IFACE_ALL: any).  Returns its data length, or 0
 * when the queue is empty. */
DCPY_API int dcpy_tx_pop(dcpy_node_t* p, uint8_t iface, uint64_t now_us, uint32_t* id, uint8_t* data,
                         uint8_t* flags, uint8_t* iface_mask)
{
    const dc_frame_t* f = dc_tx_peek(&p->node, iface, now_us);
    if (f == NULL) return 0;
    const int len = f->len;
    *id = f->id;
    memcpy(data, f->data, f->len);
    *flags = f->flags;
    *iface_mask = f->iface;
    dc_tx_pop(&p->node, iface);
    return len;
}

/* rx_frames, rx_transfers, rx_errors, rx_no_memory, rx_too_long, tx_frames, tx_full,
 * tx_expired, responses_unmatched, request_timeouts, then pool blocks: total, free, peak. */
DCPY_API void dcpy_node_stats(const dcpy_node_t* p, uint32_t* out)
{
    const dc_node_stats_t* s = &p->node.stats;
    out[0] = s->rx_frames;
    out[1] = s->rx_transfers;
    out[2] = s->rx_errors;
    out[3] = s->rx_no_memory;
    out[4] = s->rx_too_long;
    out[5] = s->tx_frames;
    out[6] = s->tx_full;
    out[7] = s->tx_expired;
    out[8] = s->responses_unmatched;
    out[9] = s->request_timeouts;
    out[10] = p->node.block_count;
    out[11] = p->node.free_count;
    out[12] = p->node.peak_used;
}
