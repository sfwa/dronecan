/*
 * Bootloader transport profile.  MIT licence.
 *
 * Spec chapters 4.1 and 4.4, cut down for a node that talks to one peer at a time:
 *   - one multi-frame transfer is reassembled at a time; a new one starts only when the
 *     current one finishes or times out (DC_TINY_TIMEOUT_MS);
 *   - single-frame transfers are delivered straight from the frame;
 *   - the last completed transfer is remembered so an immediate repeat is dropped;
 *   - frames go straight to dc_frame_send, with no queue, deadlines or redundant interfaces;
 *   - only the generated accept list is received, and each type's CRC starts from its
 *     16-bit seed;
 *   - one frame format, fixed at build time (DC_FRAME_FD), whose TAO rule the codecs follow:
 *     a CAN FD build refuses a transfer with no frame marked DC_FRAME_FLAG_FD (one that mixes
 *     frame types is CAN FD: receive policy), and a frame over 8 bytes must be marked, as in
 *     the full transport; a classic build refuses every frame marked DC_FRAME_FLAG_FD.
 */
#include "dronecan_core.h"

#if DC_PROFILE_BOOTLOADER

#if DC_FRAME_FD
static uint8_t fd_round(uint8_t n)
{
    static const uint8_t lengths[] = {12, 16, 20, 24, 32, 48};
    if (n <= 8U) return n;
    for (unsigned i = 0; i < sizeof lengths; i++) {
        if (lengths[i] >= n) return lengths[i];
    }
    return 64U;
}
#endif

/* @implements REQ-BOOT-HLR-002, REQ-BOOT-LLR-004, CON-CORE-001, CON-CORE-003 */
void dc_tiny_init(dc_tiny_t* t, uint8_t node_id, uint8_t* buffer, uint16_t capacity)
{
    dc_zero(t, sizeof *t);
    t->node_id = (node_id <= 127U) ? node_id : 0U;      /* as dc_node_set_id: past 7 bits is anonymous */
    t->buffer = buffer;
    t->capacity = capacity;
}

static void deliver(dc_tiny_t* t, dc_transfer_t* out, const uint8_t* payload, uint16_t length, uint32_t key,
                    uint8_t tid, uint32_t now)
{
    out->payload = payload;
    out->length = length;
    out->data_type_id = (uint16_t)(key >> 8);
    out->transfer = (uint8_t)(key >> 24);
    out->source = (uint8_t)(key & 0x7FU);
    out->transfer_id = tid;
    if ((key & 0x7FU) != 0U) {          /* anonymous transfers have no state to repeat */
        t->last_key = key;
        t->last_tid = tid;
        t->last_time = now;
        t->last_valid = 1;
    }
}

/* @implements REQ-BOOT-HLR-002, REQ-BOOT-LLR-005, REQ-BOOT-LLR-006, REQ-BOOT-LLR-007, REQ-BOOT-LLR-008 */
bool dc_tiny_receive(dc_tiny_t* t, const dc_frame_t* f, uint32_t now, dc_transfer_t* out)
{
    const uint32_t id = f->id;
    const uint8_t src = (uint8_t)(id & 0x7FU);
    uint8_t transfer;
    uint16_t dtid;
    if ((f->len == 0U) || (f->len > DC_FRAME_MAX)) {
        return false;
    }
    if ((id & ~0x1FFFFFFFUL) != 0U) {
        return false;      /* 29 bits: no flag bits or wider IDs */
    }
#if DC_FRAME_FD
    if (fd_round(f->len) != f->len) {
        return false;      /* no CAN FD DLC gives this length */
    }
    const uint8_t fd = ((f->flags & DC_FRAME_FLAG_FD) != 0U) ? 1U : 0U;
    /* No classic frame is longer than 8 bytes: one marked classic is malformed (a tunnel or
     * driver fault), not a CAN FD frame. */
    if ((f->len > 8U) && (fd == 0U)) {
        return false;
    }
#else
    /* A classic build's codecs follow the classic TAO rule: a CAN FD frame, however short, may
     * have been encoded under the other one. */
    if ((f->flags & DC_FRAME_FLAG_FD) != 0U) {
        return false;
    }
#endif
    out->priority = (uint8_t)((id >> 24) & 0x1FU);     /* only meaningful when true is returned */
    if ((id & 0x80U) != 0U) {
        if (src == 0U) {
            return false;                    /* only messages can be anonymous (4.1) */
        }
        /* An anonymous node takes no services: destination 0 is no endpoint (4.1). */
        if ((t->node_id == 0U) || (((id >> 8) & 0x7FU) != t->node_id)) {
            return false;
        }
        transfer = ((id & 0x8000U) != 0U) ? (uint8_t)DC_TRANSFER_REQUEST : (uint8_t)DC_TRANSFER_RESPONSE;
        dtid = (uint16_t)((id >> 16) & 0xFFU);
    } else {
        transfer = (uint8_t)DC_TRANSFER_MESSAGE;
        dtid = (uint16_t)((id >> 8) & ((src != 0U) ? 0xFFFFU : 0x3U));
    }
    const dc_accept_t* acc = NULL;
    for (uint8_t i = 0U; i < dc_accept_count; i++) {
        const dc_accept_t* a = &dc_accept_table[i];
        /* Anonymous frames carry 2 ID bits; only message IDs 0..3 can be anonymous (chapter 4.1). */
        if ((a->transfer == transfer) && (a->data_type_id == dtid)) {
            acc = a;
            break;
        }
    }
    if (acc == NULL) {
        return false;
    }

    const uint8_t tail = f->data[f->len - 1U];
    const uint8_t tid = tail & 0x1FU;
    const bool sot = (tail & 0x80U) != 0U;
    const bool eot = (tail & 0x40U) != 0U;
    const uint8_t toggle = (uint8_t)((tail >> 5) & 1U);
    const uint32_t key = ((uint32_t)transfer << 24) | ((uint32_t)acc->data_type_id << 8) | (uint32_t)src;

    if ((t->active != 0U) && ((now - t->started) > DC_TINY_TIMEOUT_MS)) {
        t->active = 0U;
    }
    if (sot) {
        if (toggle != 0U) {
            return false;                     /* every start frame has toggle 0 */
        }
        if ((src != 0U) && (t->last_valid != 0U) && (t->last_key == key) && (t->last_tid == tid) &&
            ((now - t->last_time) <= DC_TINY_TIMEOUT_MS)) {
            return false;                                   /* repeat of the last transfer */
        }
        if (eot) {
#if DC_FRAME_FD
            /* A wholly classic transfer was encoded with TAO on, and this build's codecs read
             * TAO off: a payload ending in a dynamic array would take its first data bits as
             * the length (sfwa-dronecan). */
            if (fd == 0U) {
                return false;
            }
#endif
            if ((t->active != 0U) && (t->key == key)) {
                t->active = 0U;   /* a newer transfer: the old one is abandoned */
            }
            deliver(t, out, f->data, (uint16_t)(f->len - 1U), key, tid, now);
            return true;
        }
        if ((src == 0U) || (f->len < 4U)) {
            return false;         /* anonymous transfers are single-frame */
        }
        if ((t->active != 0U) && (t->key != key)) {
            return false;       /* busy with another transfer */
        }
        t->active = 1U;
        t->key = key;
        t->tid = tid;
        t->toggle = 1U;
        t->started = now;
        t->expected = (uint16_t)((uint16_t)f->data[0] | ((uint16_t)f->data[1] << 8));
        t->crc = acc->crc_seed;
        t->length = 0U;
#if DC_FRAME_FD
        t->fd_seen = fd;
#endif
        const uint16_t n = (uint16_t)(f->len - 3U);
        if (n > t->capacity) {
            t->active = 0U;
            return false;
        }
        dc_copy(t->buffer, &f->data[2], n);
        t->crc = dc_crc16(t->crc, &f->data[2], n);
        t->length = n;
        return false;
    }
    if ((t->active == 0U) || (t->key != key) || (t->tid != tid) || (toggle != t->toggle)) {
        return false;
    }
    const uint16_t n = (uint16_t)(f->len - 1U);
    if (((uint32_t)t->length + (uint32_t)n) > (uint32_t)t->capacity) {
        t->active = 0U;
        return false;
    }
    dc_copy(&t->buffer[t->length], f->data, n);
    t->crc = dc_crc16(t->crc, f->data, n);
    t->length = (uint16_t)(t->length + n);
    t->toggle ^= 1U;
#if DC_FRAME_FD
    t->fd_seen = (uint8_t)(t->fd_seen | fd);
#endif
    if (!eot) {
        return false;
    }
    t->active = 0U;
    if (t->crc != t->expected) {
        return false;
    }
#if DC_FRAME_FD
    if (t->fd_seen == 0U) {
        return false;                     /* wholly classic: as for one frame */
    }
#endif
    deliver(t, out, t->buffer, t->length, key, tid, now);
    return true;
}

/* @implements REQ-BOOT-HLR-003, REQ-BOOT-LLR-009, REQ-BOOT-LLR-010, REQ-BOOT-LLR-011 */
void dc_tiny_send(const dc_tiny_t* t, uint8_t transfer, uint16_t dtid, uint16_t seed, uint8_t dst,
                  uint8_t priority, uint8_t tid, const uint8_t* payload, uint16_t length)
{
    dc_frame_t f;
    const uint8_t cap = (uint8_t)(DC_FRAME_MAX - 1U);
    if ((t == NULL) || ((payload == NULL) && (length != 0U))) {
        return;     /* nothing to send from */
    }
    if (transfer > (uint8_t)DC_TRANSFER_MESSAGE) {
        return;      /* not a message, request or response */
    }
    if (priority > 31U) {
        return;                      /* 5 bits: masking would pick another priority */
    }
    if (t->node_id > 127U) {
        return;                   /* set past 7 bits: it would turn into a service bit */
    }
    /* An anonymous node sends only single-frame messages (4.1). */
    if ((t->node_id == 0U) && ((transfer != (uint8_t)DC_TRANSFER_MESSAGE) || (length > cap) || (dtid > 3U))) {
        return;
    }
    f.iface = 1U;                        /* the one interface */
#if DC_FRAME_FD
    f.flags = (uint8_t)(DC_FRAME_FLAG_FD | ((t->node_id == 0U) ? DC_FRAME_FLAG_ANONYMOUS : 0U));
#else
    f.flags = (uint8_t)((t->node_id == 0U) ? DC_FRAME_FLAG_ANONYMOUS : 0U);
#endif
    const uint32_t prio = (uint32_t)priority & 0x1FU;
    uint32_t id = (prio << 24) | (uint32_t)t->node_id;
    if (transfer == (uint8_t)DC_TRANSFER_MESSAGE) {
        if (t->node_id != 0U) {
            id |= (uint32_t)dtid << 8;
        } else {        /* anonymous: discriminator from the payload CRC, as chapter 4.1 suggests */
            const uint32_t disc = (uint32_t)dc_crc16(0xFFFFU, payload, length) & 0x3FFFU;
            const uint32_t anon_dtid = (uint32_t)dtid & 3U;
            id |= (disc << 10) | (anon_dtid << 8);
        }
    } else {
        if ((dtid > 0xFFU) || (dst == 0U) || (dst > 127U)) {
            return;     /* not a service endpoint (4.1) */
        }
        id |= ((uint32_t)dtid << 16) | ((transfer == (uint8_t)DC_TRANSFER_REQUEST) ? 0x8000U : 0U) |
              ((uint32_t)dst << 8) | 0x80U;
    }
    f.id = id;
    const uint8_t tid5 = tid & 0x1FU;
    if (length <= cap) {
        uint8_t n = (uint8_t)length;
        if (n != 0U) {
            dc_copy(f.data, payload, n);      /* an empty transfer may pass payload == NULL */
        }
#if DC_FRAME_FD
        const uint8_t padded = (uint8_t)(fd_round((uint8_t)(n + 1U)) - 1U);
        const uint8_t zpad = (uint8_t)(padded - n);
        dc_zero(&f.data[n], (size_t)zpad);
        n = padded;
#endif
        f.data[n] = (uint8_t)(0xC0U | tid5);
        f.len = (uint8_t)(n + 1U);
        dc_frame_send(&f);
        return;
    }
    /* Multi-frame: stream = CRC (2 bytes) + payload + padding of the last frame (CAN FD). */
    const uint32_t stream = (uint32_t)length + 2U;
    uint16_t crc = dc_crc16(seed, payload, length);
#if DC_FRAME_FD
    uint32_t last = stream;              /* bytes in the last frame; no division on Cortex-M0 */
    while (last > cap) {
        last -= cap;
    }
    const uint32_t pad = ((uint32_t)fd_round((uint8_t)(last + 1U)) - 1U) - last;
    for (uint32_t k = 0U; k < pad; k++) {
        const uint8_t zero = 0U;
        crc = dc_crc16(crc, &zero, 1U);
    }
    const uint32_t total = stream + pad;
#else
    const uint32_t total = stream;
#endif
    uint8_t toggle = 0U;
    uint32_t pos = 0U;
    while (pos < total) {
        const uint32_t rem = total - pos;
        const uint8_t n = (uint8_t)((rem > cap) ? cap : rem);
        for (uint8_t i = 0U; i < n; i++) {
            const uint32_t k = pos;
#if DC_FRAME_FD
            f.data[i] = (k == 0U) ? (uint8_t)crc : ((k == 1U) ? (uint8_t)(crc >> 8) :
                        ((k < stream) ? payload[k - 2U] : 0U));
#else
            f.data[i] = (k == 0U) ? (uint8_t)crc : ((k == 1U) ? (uint8_t)(crc >> 8) : payload[k - 2U]);
#endif
            pos++;
        }
        f.data[n] = (uint8_t)(((pos == n) ? 0x80U : 0U) | ((pos >= total) ? 0x40U : 0U) |
                              ((uint32_t)toggle << 5) | (uint32_t)tid5);
        f.len = (uint8_t)(n + 1U);
        dc_frame_send(&f);
        toggle ^= 1U;
    }
}

#endif /* DC_PROFILE_BOOTLOADER */
