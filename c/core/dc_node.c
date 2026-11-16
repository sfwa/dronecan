/*
 * Transport: frames to transfers and back (spec chapter 4.1; CAN FD per 4.4).  MIT licence.
 *
 * Reception follows the 4.1 state machine (as libuavcan implements it): per sender session,
 * restart on a transfer ID timeout, on a new transfer ID from the same interface, or on a newer
 * one from another interface once the iface-switch delay (an estimate of the transfer interval)
 * has passed; then validate toggle and transfer ID and accumulate.  Single-frame transfers go
 * through the same state, so a repeat is dropped.  Anonymous transfers carry no state.
 *
 * Memory: subscription i owns `senders` sessions and as many reassembly buffers; transfers the
 * accept hook takes share a pool of sessions and a smaller pool of buffers held only while a
 * multi-frame transfer is in progress.  Everything is carved from one arena at initialisation.
 */
#include "dronecan_core.h"

#if !DC_PROFILE_BOOTLOADER

#define ST_INIT 0x01U
#define ST_ACTIVE 0x02U       /* multi-frame transfer in progress */
#define ST_FD 0x04U           /* a frame of the current transfer was CAN FD */
#define NO_BUFFER 0xFFFFU
#define TX_END 0xFFFFU
#define INTERVAL_DEFAULT_US 1000000U   /* libuavcan's defaults: 1 s, clamped to 1 ms .. 10 s */
#define INTERVAL_MIN_US 1000U
#define INTERVAL_MAX_US 10000000U

/* ---- Arena layout ---------------------------------------------------------------------- */

static size_t align8(size_t n) { return (n + 7U) & ~(size_t)7U; }

static uint16_t buffer_size(uint16_t max_payload)
{
    /* CAN FD pads the last frame by up to 63 bytes, and the padding is received too. */
    return (uint16_t)(max_payload + (DC_FRAME_FD ? 63U : 0U));
}

static uint16_t senders(const dc_subscription_t* s) { return s->senders ? s->senders : 1U; }

typedef struct {
    size_t pools, sessions, buffers, dyn_sessions, dyn_used, dyn_buffers, tx, tids, pending, total;
} layout_t;

static layout_t plan(const dc_node_config_t* c)
{
    layout_t l;
    size_t at = 0, sessions = 0, buffers = 0;
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        sessions += senders(&c->subscriptions[i]);
        buffers += (size_t)senders(&c->subscriptions[i]) * buffer_size(c->subscriptions[i].max_payload);
    }
    l.pools = at;        at += align8(sizeof(dc_pool_t) * c->subscription_count);
    l.sessions = at;     at += align8(sizeof(dc_session_t) * sessions);
    l.buffers = at;      at += align8(buffers);
    l.dyn_sessions = at; at += align8(sizeof(dc_session_t) * c->dynamic_sessions);
    l.dyn_used = at;     at += align8(c->dynamic_buffers);
    l.dyn_buffers = at;  at += align8((size_t)c->dynamic_buffers * c->dynamic_buffer_size);
    l.tx = at;           at += align8(sizeof(dc_tx_entry_t) * c->tx_capacity);
    l.tids = at;         at += align8(sizeof(dc_tid_slot_t) * c->tid_slots);
    l.pending = at;      at += align8(sizeof(dc_pending_t) * c->pending_requests);
    l.total = at;
    return l;
}

size_t dc_node_arena_size(const dc_node_config_t* config) { return plan(config).total; }

int dc_node_init(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size)
{
    if (n == NULL || c == NULL || (arena == NULL && arena_size != 0)) return DC_ERR_ARGUMENT;
    if (c->interfaces > DC_MAX_IFACES || c->node_id > 127U || ((uintptr_t)arena & 7U) != 0U) return DC_ERR_ARGUMENT;
    if (c->tx_capacity >= TX_END || c->dynamic_buffers >= NO_BUFFER) return DC_ERR_ARGUMENT;
    const layout_t l = plan(c);
    if (l.total > arena_size) return DC_ERR_ARENA;
    uint8_t* a = (uint8_t*)arena;
    dc_zero(n, sizeof *n);
    if (l.total) dc_zero(a, l.total);
    n->cfg = *c;
    if (n->cfg.interfaces == 0U) n->cfg.interfaces = 1U;
    n->node_id = c->node_id;
    n->pools = (dc_pool_t*)(void*)(a + l.pools);
    dc_session_t* sess = (dc_session_t*)(void*)(a + l.sessions);
    uint8_t* buf = a + l.buffers;
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        dc_pool_t* p = &n->pools[i];
        p->sessions = sess;
        p->buffers = buf;
        p->count = senders(&c->subscriptions[i]);
        p->buffer_size = buffer_size(c->subscriptions[i].max_payload);
        sess += p->count;
        buf += (size_t)p->count * p->buffer_size;
    }
    n->dynamic.sessions = (dc_session_t*)(void*)(a + l.dyn_sessions);
    n->dynamic.count = c->dynamic_sessions;
    for (uint16_t i = 0; i < c->dynamic_sessions; i++) n->dynamic.sessions[i].buffer = NO_BUFFER;
    n->dynamic.buffers = a + l.dyn_buffers;
    n->dynamic.buffer_size = c->dynamic_buffer_size;
    n->dynamic_buffer_used = a + l.dyn_used;
    n->tx = (dc_tx_entry_t*)(void*)(a + l.tx);
    n->tids = (dc_tid_slot_t*)(void*)(a + l.tids);
    n->pending = (dc_pending_t*)(void*)(a + l.pending);
    n->tx_head = TX_END;
    n->tx_free = c->tx_capacity ? 0U : TX_END;
    for (uint16_t i = 0; i < c->tx_capacity; i++) {
        n->tx[i].next = (uint16_t)(i + 1U < c->tx_capacity ? i + 1U : TX_END);
    }
    return DC_OK;
}

void dc_node_set_id(dc_node_t* n, uint8_t node_id) { n->node_id = node_id <= 127U ? node_id : 0U; }

/* ---- Reception ------------------------------------------------------------------------- */

static uint8_t tid_distance(uint8_t from, uint8_t to) { return (uint8_t)((to - from) & 31U); }

static void release_buffer(dc_node_t* n, dc_pool_t* p, dc_session_t* s)
{
    if (p == &n->dynamic && s->buffer != NO_BUFFER) {
        n->dynamic_buffer_used[s->buffer] = 0;
        s->buffer = NO_BUFFER;
    }
    s->state &= (uint8_t)~(ST_ACTIVE | ST_FD);
}

static uint8_t* session_buffer(dc_node_t* n, dc_pool_t* p, dc_session_t* s)
{
    if (p != &n->dynamic) return p->buffers + (size_t)(s - p->sessions) * p->buffer_size;
    if (s->buffer == NO_BUFFER) {
        for (uint16_t i = 0; i < n->cfg.dynamic_buffers; i++) {
            if (!n->dynamic_buffer_used[i]) {
                n->dynamic_buffer_used[i] = 1;
                s->buffer = i;
                break;
            }
        }
        if (s->buffer == NO_BUFFER) return NULL;
    }
    return p->buffers + (size_t)s->buffer * p->buffer_size;
}

static dc_session_t* find_session(dc_node_t* n, dc_pool_t* p, uint32_t key, uint64_t now, bool create)
{
    dc_session_t* spare = NULL;
    for (uint16_t i = 0; i < p->count; i++) {
        dc_session_t* s = &p->sessions[i];
        if (s->key == key) return s;
        if (spare == NULL && (s->key == 0U || now - s->ts_us > DC_TID_TIMEOUT_US)) spare = s;
    }
    if (!create || spare == NULL) return NULL;
    if (spare->key != 0U) release_buffer(n, p, spare);    /* evicting an idle sender */
    dc_zero(spare, sizeof *spare);
    spare->key = key;
    spare->buffer = NO_BUFFER;
    spare->interval_us = INTERVAL_DEFAULT_US;
    return spare;
}

static void update_timings(dc_session_t* s)
{
    /* interval = (7 * interval + latest) / 8, in microseconds: no division, no 64-bit multiply. */
    const uint64_t prev_prev = s->prev_ts_us;
    s->prev_ts_us = s->ts_us;
    if (prev_prev != 0U && s->prev_ts_us >= prev_prev) {
        const uint64_t d = s->prev_ts_us - prev_prev;
        const uint32_t latest = d < INTERVAL_MIN_US ? INTERVAL_MIN_US : d > INTERVAL_MAX_US ? INTERVAL_MAX_US : (uint32_t)d;
        s->interval_us = (s->interval_us - (s->interval_us >> 3)) + (latest >> 3);
    }
}

static void next_transfer(dc_node_t* n, dc_pool_t* p, dc_session_t* s)
{
    s->tid = (uint8_t)((s->tid + 1U) & 31U);
    s->toggle = 0;
    s->length = 0;
    release_buffer(n, p, s);
}

static void match_pending(dc_node_t* n, const dc_transfer_t* t, dc_handler_t* h, void** user)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if (q->used && q->server == t->source && q->data_type_id == t->data_type_id && q->transfer_id == t->transfer_id) {
            q->used = 0;
            *h = q->handler;
            *user = q->user;
            return;
        }
    }
    n->stats.responses_unmatched++;
}

static int deliver(dc_node_t* n, dc_transfer_t* t, dc_handler_t h, void* user)
{
    n->stats.rx_transfers++;
    if (t->transfer == DC_TRANSFER_RESPONSE) {
        dc_handler_t ph = NULL;
        void* pu = NULL;
        match_pending(n, t, &ph, &pu);
        if (ph != NULL) {
            h = ph;
            user = pu;
        }
    }
    if (h != NULL) h(n, t, user);
    return DC_RX_DELIVERED;
}

static int rx_error(dc_node_t* n, int code)
{
    n->stats.rx_errors++;
    return code;
}

int dc_rx_frame(dc_node_t* n, const dc_frame_t* f, uint64_t now)
{
    n->stats.rx_frames++;
    if (f->len == 0U || f->len > DC_FRAME_MAX || (f->id & ~0x1FFFFFFFUL) != 0U) return rx_error(n, DC_RX_BAD_FRAME);
    const uint32_t id = f->id;
    const uint8_t src = (uint8_t)(id & 0x7FU);
    uint8_t transfer, dst = 0;
    uint16_t dtid;
    if (id & 0x80U) {
        dst = (uint8_t)((id >> 8) & 0x7FU);
        if (n->node_id == 0U || dst != n->node_id) return DC_RX_WRONG_ADDRESS;
        if (src == 0U) return rx_error(n, DC_RX_BAD_FRAME);
        transfer = (id & 0x8000U) ? DC_TRANSFER_REQUEST : DC_TRANSFER_RESPONSE;
        dtid = (uint16_t)((id >> 16) & 0xFFU);
    } else {
        transfer = DC_TRANSFER_MESSAGE;
        dtid = (uint16_t)((id >> 8) & (src != 0U ? 0xFFFFU : 0x3U));
    }
    const uint8_t tail = f->data[f->len - 1U];
    const uint8_t tid = tail & 0x1FU;
    const bool sot = (tail & 0x80U) != 0U, eot = (tail & 0x40U) != 0U;
    const uint8_t toggle = (uint8_t)((tail >> 5) & 1U);
    const bool fd_frame = (f->flags & DC_FRAME_FLAG_FD) != 0U || f->len > 8U;

    /* Subscription, or the accept hook. */
    dc_pool_t* p = NULL;
    dc_handler_t h = NULL;
    void* user = NULL;
    uint16_t seed = 0;
    for (uint16_t i = 0; i < n->cfg.subscription_count; i++) {
        const dc_subscription_t* sub = &n->cfg.subscriptions[i];
        if (sub->transfer == transfer && sub->data_type_id == dtid) {
            p = &n->pools[i];
            h = sub->handler;
            user = sub->user;
            seed = sub->crc_seed;
            break;
        }
    }
    const uint32_t key = ((uint32_t)transfer << 24) | ((uint32_t)dtid << 8) | src;
    dc_session_t* s = NULL;
    if (p == NULL) {
        if (n->cfg.accept == NULL) return DC_RX_NOT_WANTED;
        p = &n->dynamic;
        h = n->cfg.accept_handler;
        user = n->cfg.accept_user;
        if (sot || src == 0U) {
            if (!n->cfg.accept(n, transfer, dtid, src, &seed)) return DC_RX_NOT_WANTED;
        } else {
            s = find_session(n, p, key, now, false);
            if (s == NULL) return DC_RX_NOT_WANTED;
            seed = s->seed;
        }
    }

    dc_transfer_t t;
    dc_zero(&t, sizeof t);
    t.data_type_id = dtid;
    t.transfer = transfer;
    t.source = src;
    t.destination = dst;
    t.transfer_id = tid;
    t.priority = (uint8_t)((id >> 24) & 0x1FU);
    t.iface = f->iface;
    t.timestamp_us = now;

    if (src == 0U) {          /* anonymous: single frame only, no state (4.1) */
        if (!sot || !eot || toggle != 0U) return rx_error(n, DC_RX_BAD_FRAME);
        t.payload = f->data;
        t.length = (uint16_t)(f->len - 1U);
        t.canfd = fd_frame;
        return deliver(n, &t, h, user);
    }

    if (s == NULL) {
        s = find_session(n, p, key, now, sot);
        if (s == NULL) {
            if (!sot) return DC_RX_MISSED_START;
            n->stats.rx_no_memory++;
            return DC_RX_NO_MEMORY;
        }
    }
    s->seed = seed;

    /* 4.1 state machine. */
    if ((s->state & ST_INIT) && (now < s->ts_us || now < s->prev_ts_us)) return rx_error(n, DC_RX_BAD_FRAME);
    const bool not_init = (s->state & ST_INIT) == 0U;
    const bool timed_out = now - s->ts_us > DC_TID_TIMEOUT_US;
    const bool same_iface = f->iface == s->iface;
    const bool non_wrapped = tid_distance(s->tid, tid) < 16U;
    const bool not_previous = tid_distance(tid, s->tid) > 1U;
    const bool switch_allowed = now - s->ts_us > s->interval_us;
    if (not_init || timed_out || (same_iface && sot && not_previous) || (switch_allowed && sot && non_wrapped)) {
        release_buffer(n, p, s);
        s->state = ST_INIT;
        s->iface = f->iface;
        s->tid = tid;
        s->toggle = 0;
        s->length = 0;
        if (!sot) {
            s->tid = (uint8_t)((tid + 1U) & 31U);
            return rx_error(n, DC_RX_MISSED_START);
        }
    }
    if (f->iface != s->iface) return DC_RX_OTHER_IFACE;
    if (sot && !eot && f->len < 3U) return rx_error(n, DC_RX_BAD_FRAME);
    if (sot && toggle != 0U) return rx_error(n, DC_RX_WRONG_TOGGLE);
    if (toggle != s->toggle) return rx_error(n, DC_RX_WRONG_TOGGLE);
    if (tid != s->tid) return rx_error(n, DC_RX_UNEXPECTED_TID);

    if (sot) s->ts_us = now;
    if (sot && eot) {
        update_timings(s);
        next_transfer(n, p, s);
        t.payload = f->data;
        t.length = (uint16_t)(f->len - 1U);
        t.canfd = fd_frame;
        return deliver(n, &t, h, user);
    }
    uint8_t* b = session_buffer(n, p, s);
    if (b == NULL) {
        n->stats.rx_no_memory++;
        next_transfer(n, p, s);
        return DC_RX_NO_MEMORY;
    }
    const uint8_t* chunk = sot ? &f->data[2] : f->data;
    const uint16_t len = (uint16_t)(f->len - (sot ? 3U : 1U));
    if (sot) {
        s->expected_crc = (uint16_t)(f->data[0] | (f->data[1] << 8));
        s->crc = seed;
        s->length = 0;
        s->state |= ST_ACTIVE;
    }
    if ((uint32_t)s->length + len > p->buffer_size) {
        n->stats.rx_too_long++;
        next_transfer(n, p, s);
        return rx_error(n, DC_RX_TOO_LONG);
    }
    dc_copy(b + s->length, chunk, len);
    s->crc = dc_crc16(s->crc, chunk, len);
    s->length = (uint16_t)(s->length + len);
    s->toggle ^= 1U;
    if (fd_frame) s->state |= ST_FD;
    if (!eot) return DC_RX_ACCEPTED;
    update_timings(s);
    const bool crc_ok = s->crc == s->expected_crc;
    t.payload = b;
    t.length = s->length;
    t.canfd = (s->state & ST_FD) != 0U;
    t.timestamp_us = s->ts_us;
    /* The buffer stays reserved through the callback; release it afterwards. */
    s->tid = (uint8_t)((s->tid + 1U) & 31U);
    s->toggle = 0;
    s->length = 0;
    s->state &= (uint8_t)~ST_ACTIVE;
    int r;
    if (!crc_ok) {
        r = rx_error(n, DC_RX_BAD_CRC);
    } else {
        r = deliver(n, &t, h, user);
    }
    release_buffer(n, p, s);
    return r;
}

/* ---- Transmission ---------------------------------------------------------------------- */

static uint8_t fd_round(uint8_t len)
{
    static const uint8_t lengths[] = {12, 16, 20, 24, 32, 48, 64};
    if (len <= 8U) return len;
    for (unsigned i = 0; i < sizeof lengths; i++) {
        if (lengths[i] >= len) return lengths[i];
    }
    return 64U;
}

static void tx_insert(dc_node_t* n, uint16_t e)
{
    const uint32_t id = n->tx[e].frame.id;
    uint16_t* link = &n->tx_head;
    while (*link != TX_END && n->tx[*link].frame.id <= id) link = &n->tx[*link].next;
    n->tx[e].next = *link;
    *link = e;
    n->tx_used++;
}

static uint16_t tx_alloc(dc_node_t* n)
{
    const uint16_t e = n->tx_free;
    n->tx_free = n->tx[e].next;
    return e;
}

static void tx_release(dc_node_t* n, uint16_t* link)
{
    const uint16_t e = *link;
    *link = n->tx[e].next;
    n->tx[e].next = n->tx_free;
    n->tx_free = e;
    n->tx_used--;
}

int32_t dc_send(dc_node_t* n, const dc_tx_t* x, uint64_t now)
{
    if (n == NULL || x == NULL || (x->payload == NULL && x->length != 0U) || x->priority > 31U) return DC_ERR_ARGUMENT;
    const bool fd = DC_FRAME_FD && x->fd;
    const uint8_t cap = (uint8_t)((fd ? 64U : 8U) - 1U);
    uint32_t id = ((uint32_t)x->priority << 24) | n->node_id;
    uint8_t flags = fd ? DC_FRAME_FLAG_FD : 0U;
    if (x->transfer == DC_TRANSFER_MESSAGE) {
        if (n->node_id != 0U) {
            id |= (uint32_t)x->data_type_id << 8;
        } else {      /* anonymous: single frame, discriminator from the payload CRC (4.1) */
            if (x->length > cap) return DC_ERR_ANONYMOUS;
            id |= ((uint32_t)(dc_crc16(0xFFFFU, x->payload, x->length) & 0x3FFFU) << 10) |
                  ((uint32_t)(x->data_type_id & 3U) << 8);
            flags |= DC_FRAME_FLAG_ANONYMOUS;
        }
    } else {
        if (n->node_id == 0U) return DC_ERR_ANONYMOUS;
        if (x->data_type_id > 255U || x->destination == 0U || x->destination > 127U) return DC_ERR_ARGUMENT;
        id |= ((uint32_t)x->data_type_id << 16) | (x->transfer == DC_TRANSFER_REQUEST ? 0x8000U : 0U) |
              ((uint32_t)x->destination << 8) | 0x80U;
    }
    const uint8_t all = (uint8_t)((1U << n->cfg.interfaces) - 1U);
    const uint8_t mask = x->iface_mask ? (uint8_t)(x->iface_mask & all) : all;
    const uint64_t deadline = x->deadline_us ? x->deadline_us : (now ? now + DC_TX_TIMEOUT_US : 0U);
    const uint8_t tid = x->transfer_id & 0x1FU;

    /* Frame count: the stream is CRC + payload + last-frame CAN FD padding. */
    uint32_t stream = x->length, pad = 0, frames = 1;
    if (x->length > cap) {
        stream += 2U;
        uint32_t last = stream;
        while (last > cap) last -= cap;
        if (fd) pad = (uint32_t)fd_round((uint8_t)(last + 1U)) - 1U - last;
        frames = (stream + pad + cap - 1U) / cap;
    }
    uint32_t free_count = (uint32_t)n->cfg.tx_capacity - n->tx_used;
    if (frames > free_count) {
        n->stats.tx_full++;
        return DC_ERR_FULL;
    }
    if (x->length <= cap) {
        const uint16_t e = tx_alloc(n);
        dc_frame_t* f = &n->tx[e].frame;
        uint8_t len = (uint8_t)x->length;
        dc_copy(f->data, x->payload, len);
        const uint8_t padded = fd ? (uint8_t)(fd_round((uint8_t)(len + 1U)) - 1U) : len;
        dc_zero(&f->data[len], (size_t)(padded - len));
        f->data[padded] = (uint8_t)(0xC0U | tid);
        f->len = (uint8_t)(padded + 1U);
        f->id = id;
        f->iface = mask;
        f->flags = flags;
        f->deadline_us = deadline;
        tx_insert(n, e);
        n->stats.tx_frames++;
        return 1;
    }
    uint16_t crc = dc_crc16(x->crc_seed, x->payload, x->length);
    for (uint32_t k = 0; k < pad; k++) {
        const uint8_t zero = 0;
        crc = dc_crc16(crc, &zero, 1);
    }
    const uint32_t total = stream + pad;
    uint8_t toggle = 0;
    for (uint32_t pos = 0; pos < total;) {
        const uint16_t e = tx_alloc(n);
        dc_frame_t* f = &n->tx[e].frame;
        const uint8_t cnt = (uint8_t)((total - pos) > cap ? cap : (total - pos));
        const bool first = pos == 0U;
        for (uint8_t i = 0; i < cnt; i++, pos++) {
            f->data[i] = pos == 0U ? (uint8_t)crc : pos == 1U ? (uint8_t)(crc >> 8) :
                         pos < stream ? x->payload[pos - 2U] : 0U;
        }
        f->data[cnt] = (uint8_t)((first ? 0x80U : 0U) | (pos >= total ? 0x40U : 0U) | ((uint32_t)toggle << 5) | tid);
        f->len = (uint8_t)(cnt + 1U);
        f->id = id;
        f->iface = mask;
        f->flags = flags;
        f->deadline_us = deadline;
        tx_insert(n, e);
        toggle ^= 1U;
    }
    n->stats.tx_frames += frames;
    return (int32_t)frames;
}

static uint16_t* tx_find(dc_node_t* n, uint8_t iface, uint64_t now)
{
    uint16_t* link = &n->tx_head;
    while (*link != TX_END) {
        dc_tx_entry_t* e = &n->tx[*link];
        if (now != 0U && e->frame.deadline_us != 0U && now > e->frame.deadline_us) {
            n->stats.tx_expired++;
            tx_release(n, link);
            continue;
        }
        if (iface == DC_IFACE_ALL || (iface < 8U && (e->frame.iface & (1U << iface)))) return link;
        link = &e->next;
    }
    return NULL;
}

const dc_frame_t* dc_tx_peek(dc_node_t* n, uint8_t iface, uint64_t now)
{
    uint16_t* link = tx_find(n, iface, now);
    return link ? &n->tx[*link].frame : NULL;
}

void dc_tx_pop(dc_node_t* n, uint8_t iface)
{
    uint16_t* link = tx_find(n, iface, 0);
    if (link == NULL) return;
    dc_frame_t* f = &n->tx[*link].frame;
    if (iface != DC_IFACE_ALL) f->iface &= (uint8_t)~(1U << iface);
    if (iface == DC_IFACE_ALL || f->iface == 0U) tx_release(n, link);
}

/* ---- Transfer IDs, publish, request, respond ------------------------------------------- */

static uint8_t* next_tid(dc_node_t* n, uint32_t key, uint64_t now)
{
    dc_tid_slot_t* pick = NULL;
    for (uint8_t i = 0; i < n->cfg.tid_slots; i++) {
        dc_tid_slot_t* s = &n->tids[i];
        if (s->key == key) {
            s->used_us = now;
            return &s->tid;
        }
        /* Prefer a free slot, then the least recently used one. */
        if (pick == NULL || (pick->key != 0U && (s->key == 0U || s->used_us < pick->used_us))) pick = s;
    }
    if (pick == NULL) return NULL;
    /* Evicting a descriptor restarts its transfer ID at 0, which receivers accept once the
     * entry has been idle for the 2 s transfer ID timeout (4.1); size tid_slots to avoid it. */
    pick->key = key;
    pick->tid = 0;
    pick->used_us = now;
    return &pick->tid;
}

int32_t dc_publish(dc_node_t* n, uint16_t dtid, uint16_t seed, uint8_t priority, const uint8_t* payload,
                   uint16_t length, uint64_t now)
{
    uint8_t* tid = next_tid(n, ((uint32_t)DC_TRANSFER_MESSAGE << 24) | ((uint32_t)dtid << 8) | 0x80U, now);
    if (tid == NULL) return DC_ERR_FULL;
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE;
    x.data_type_id = dtid;
    x.crc_seed = seed;
    x.priority = priority;
    x.transfer_id = *tid;
    x.fd = n->cfg.fd;
    x.payload = payload;
    x.length = length;
    const int32_t r = dc_send(n, &x, now);
    if (r > 0) *tid = (uint8_t)((*tid + 1U) & 31U);
    return r;
}

int32_t dc_request(dc_node_t* n, uint8_t server, uint16_t dtid, uint16_t seed, uint8_t priority,
                   const uint8_t* payload, uint16_t length, uint64_t now, dc_handler_t handler, void* user)
{
    dc_pending_t* q = NULL;
    for (uint8_t i = 0; i < n->cfg.pending_requests && q == NULL; i++) {
        if (!n->pending[i].used) q = &n->pending[i];
    }
    if (q == NULL) return DC_ERR_FULL;
    uint8_t* tid = next_tid(n, ((uint32_t)DC_TRANSFER_REQUEST << 24) | ((uint32_t)dtid << 8) | server, now);
    if (tid == NULL) return DC_ERR_FULL;
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_REQUEST;
    x.data_type_id = dtid;
    x.crc_seed = seed;
    x.destination = server;
    x.priority = priority;
    x.transfer_id = *tid;
    x.fd = n->cfg.fd;
    x.payload = payload;
    x.length = length;
    const int32_t r = dc_send(n, &x, now);
    if (r < 0) return r;
    q->used = 1;
    q->server = server;
    q->data_type_id = dtid;
    q->transfer_id = *tid;
    q->priority = priority;
    q->handler = handler;
    q->user = user;
    q->deadline_us = now + DC_REQUEST_TIMEOUT_US;
    const int32_t sent = *tid;
    *tid = (uint8_t)((*tid + 1U) & 31U);
    return sent;
}

int32_t dc_respond(dc_node_t* n, const dc_transfer_t* req, uint16_t seed, const uint8_t* payload, uint16_t length,
                   uint64_t now)
{
    if (req == NULL || req->transfer != DC_TRANSFER_REQUEST) return DC_ERR_ARGUMENT;
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_RESPONSE;
    x.data_type_id = req->data_type_id;
    x.crc_seed = seed;
    x.destination = req->source;
    x.priority = req->priority;
    x.transfer_id = req->transfer_id;
    x.fd = req->canfd;
    x.payload = payload;
    x.length = length;
    return dc_send(n, &x, now);
}

void dc_node_tick(dc_node_t* n, uint64_t now)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if (q->used && now > q->deadline_us) {
            q->used = 0;
            n->stats.request_timeouts++;
            dc_transfer_t t;
            dc_zero(&t, sizeof t);
            t.transfer = DC_TRANSFER_RESPONSE;
            t.data_type_id = q->data_type_id;
            t.source = q->server;
            t.destination = n->node_id;
            t.transfer_id = q->transfer_id;
            t.priority = q->priority;
            t.timed_out = true;
            t.timestamp_us = now;
            if (q->handler != NULL) q->handler(n, &t, q->user);
        }
    }
    /* Reassembly that stalled past the transfer ID timeout frees its dynamic buffer. */
    for (uint16_t i = 0; i < n->dynamic.count; i++) {
        dc_session_t* s = &n->dynamic.sessions[i];
        if ((s->state & ST_ACTIVE) && now - s->ts_us > DC_TID_TIMEOUT_US) release_buffer(n, &n->dynamic, s);
    }
    (void)tx_find(n, 0xFEU, now);     /* matches no interface: only drops expired frames */
}

#endif /* !DC_PROFILE_BOOTLOADER */
