/*
 * Transport: frames to transfers and back (spec chapter 4.1; CAN FD per 4.4).  MIT licence.
 *
 * Reception follows the 4.1 state machine (as libuavcan implements it): per sender session,
 * restart on a transfer ID timeout, on a new transfer ID from the same interface, or on a newer
 * one from another interface once the iface-switch delay (an estimate of the transfer interval)
 * has passed; then validate toggle and transfer ID and accumulate.  Single-frame transfers go
 * through the same state, so a repeat is dropped.  Anonymous transfers carry no state.
 *
 * Memory, all carved from one arena at initialisation:
 *   - subscription i owns `senders` sessions and as many contiguous reassembly buffers, so the
 *     configured traffic can never run out of memory;
 *   - a pool of equal blocks holds the transmit queue and, for transfers the accept hook takes
 *     (the libcanard shim), sessions found through a small hash and reassembly chains, which
 *     are gathered into one delivery buffer when a transfer completes.
 */
#include "dronecan_core.h"

#if !DC_PROFILE_BOOTLOADER

#define ST_INIT 0x01U
#define ST_ACTIVE 0x02U       /* multi-frame transfer in progress */
#define ST_FD 0x04U           /* a frame of the current transfer was CAN FD */
#define ST_PREV 0x08U         /* prev_ts holds a previous transfer's start */
#define ST_CLASSIC 0x10U      /* a frame of the current transfer was classic */
#define NONE 0xFFFFU
#define TAIL_START 0x80U      /* tail byte (4.1): start and end of transfer, toggle, transfer ID */
#define TAIL_END 0x40U
#define TAIL_TOGGLE 0x20U
#define TAIL_TID 0x1FU
#define INTERVAL_DEFAULT_US 1000000U   /* libuavcan's defaults: 1 s, clamped to 1 ms .. 10 s */
#define INTERVAL_MIN_US 1000U
#define INTERVAL_MAX_US 10000000U

/* ---- Arena layout ---------------------------------------------------------------------- */

static size_t align8(size_t n) { return (n + 7U) & ~(size_t)7U; }

static uint16_t buffer_size(uint16_t max_payload)
{
    /* CAN FD pads the last frame by up to 63 bytes, and the padding is received too. */
#if DC_FRAME_FD
    return (uint16_t)(max_payload + 63U);
#else
    return max_payload;
#endif
}

static uint16_t senders(const dc_subscription_t* s) { return (s->senders != 0U) ? s->senders : 1U; }

#if DC_FEATURE_DYNAMIC
#define DYN(c) ((c)->accept != NULL)
#else
#define DYN(c) (false)
#endif

enum {
    DC_DYN_BLK_MIN = (sizeof(dc_session_t) > sizeof(dc_tx_entry_t)) ? sizeof(dc_session_t) : sizeof(dc_tx_entry_t)
};

static uint16_t pool_block_size(const dc_node_config_t* c)
{
#if DC_FEATURE_DYNAMIC
    return (uint16_t)align8(DYN(c) ? DC_DYN_BLK_MIN : sizeof(dc_tx_entry_t));
#else
    (void)c;
    return (uint16_t)align8(sizeof(dc_tx_entry_t));
#endif
}

/* The arena's sections, in order. */
enum {
    AT_POOLS = 0,
    AT_SESSIONS,
    AT_BUFFERS,
    AT_BLOCKS,
#if DC_FEATURE_DYNAMIC
    AT_BUCKETS,
    AT_DELIVERY,
#endif
    AT_TIDS,
    AT_PENDING,
    AT_COUNT
};

/* Fill in each section's offset and return the arena's total size: SIZE_MAX when the configuration
 * cannot fit the address space (on a 32-bit target 258 subscriptions of 255 senders with 64 KB
 * buffers need more than 4 GiB, and unchecked sums would wrap to a small arena that the buffers
 * then overrun).  `limit` is SIZE_MAX, except in tests of that check. */
static size_t plan(const dc_node_config_t* c, size_t at[AT_COUNT], size_t limit)
{
    size_t sessions = 0;
    size_t buffers = 0;
    const bool dyn = DYN(c);
    const uint16_t subs = (c->subscriptions != NULL) ? c->subscription_count : 0U;
    for (uint16_t i = 0; i < subs; i++) {
        const size_t k = senders(&c->subscriptions[i]);                       /* at most 255 */
        const size_t b = k * (size_t)buffer_size(c->subscriptions[i].max_payload);   /* below 2^24 */
        sessions += k;                                                        /* below 2^24 */
        if (b > (limit - buffers)) {
            return SIZE_MAX;
        }
        buffers += b;
    }
    const size_t sizes[AT_COUNT] = {
        sizeof(dc_pool_t) * subs,
        sizeof(dc_session_t) * sessions,
        buffers,
        (size_t)pool_block_size(c) * ((size_t)c->tx_capacity + (dyn ? (size_t)c->dynamic_blocks : 0U)),
#if DC_FEATURE_DYNAMIC
        dyn ? (sizeof(uint16_t) * DC_DYNAMIC_BUCKETS) : 0U,
        dyn ? (size_t)c->dynamic_buffer_size : 0U,
#endif
        sizeof(dc_tid_slot_t) * c->tid_slots,
        sizeof(dc_pending_t) * c->pending_requests,
    };
    size_t total = 0;
    for (unsigned i = 0U; i < (unsigned)AT_COUNT; i++) {
        at[i] = total;
        if (sizes[i] > (limit - 7U)) {
            return SIZE_MAX;
        }
        const size_t aligned = align8(sizes[i]);
        if (aligned > (limit - total)) {
            return SIZE_MAX;
        }
        total += aligned;
    }
    return total;
}

#ifndef DC_ENABLE_TEST_HOOKS
#define DC_ENABLE_TEST_HOOKS 0
#endif

static size_t arena_size_with_limit(const dc_node_config_t* c, size_t limit)
{
    size_t at[AT_COUNT];
    return plan(c, at, limit);
}

/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-001, CON-CORE-001 */
size_t dc_node_arena_size(const dc_node_config_t* config)
{
    return (config != NULL) ? arena_size_with_limit(config, SIZE_MAX) : 0U;
}

/* ---- Block pool ------------------------------------------------------------------------ */

/* Blocks are 8-byte aligned (aligned arena, sizes rounded to 8): saying so lets the compiler use
 * word accesses for the free list's links instead of byte copies. */
#if defined(__GNUC__)
#define ALIGNED8(p) ((uint8_t*)__builtin_assume_aligned((p), 8))
#else
#define ALIGNED8(p) (p)
#endif
static uint8_t* block(const dc_node_t* n, uint16_t i)
{
#if DC_FEATURE_DYNAMIC
    const size_t size = n->block_size;
#else
    const size_t size = DC_ALIGN8(sizeof(dc_tx_entry_t));     /* known here: usually a shift */
#endif
    return ALIGNED8(&n->blocks[(size_t)i * size]);
}
static dc_tx_entry_t* tx_entry(const dc_node_t* n, uint16_t i) { return (dc_tx_entry_t*)(void*)block(n, i); }
#if DC_FEATURE_DYNAMIC
static dc_session_t* dyn_session(const dc_node_t* n, uint16_t i) { return (dc_session_t*)(void*)block(n, i); }
#endif

static uint16_t block_next(const dc_node_t* n, uint16_t i)
{
    uint16_t v;
    dc_copy(&v, block(n, i), sizeof v);
    return v;
}

static void block_set_next(dc_node_t* n, uint16_t i, uint16_t v) { dc_copy(block(n, i), &v, sizeof v); }

/* Unlink the first free block (there is one); blocks_taken() then counts what was unlinked. */
static uint16_t block_unlink(dc_node_t* n)
{
    const uint16_t i = n->free_head;
    n->free_head = block_next(n, i);
    return i;
}

static void blocks_taken(dc_node_t* n, uint32_t count)
{
    n->free_count = (uint16_t)(n->free_count - count);
    const uint16_t used = (uint16_t)(n->block_count - n->free_count);
    if (used > n->peak_used) {
        n->peak_used = used;
    }
}

#if DC_FEATURE_DYNAMIC
static uint16_t block_alloc(dc_node_t* n)
{
    if (n->free_head == NONE) {
        return NONE;
    }
    blocks_taken(n, 1U);
    return block_unlink(n);
}
#endif

static void block_free(dc_node_t* n, uint16_t i)
{
    block_set_next(n, i, n->free_head);
    n->free_head = i;
    n->free_count++;
}

/* A region of the arena.  A configuration that needs no arena may pass NULL: every offset is then 0,
 * and NULL + 0 is still undefined in C, so it is not computed. */
static uint8_t* region(uint8_t* a, size_t offset) { return (a != NULL) ? &a[offset] : NULL; }

static int node_init_with_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit)
{
    if ((n == NULL) || (c == NULL) || ((arena == NULL) && (arena_size != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    /* Interface sets are 8-bit masks, whatever DC_MAX_IFACES is set to. */
    enum { NODE_MAX_IFACES = (DC_MAX_IFACES < 8U) ? DC_MAX_IFACES : 8U };
    if ((c->interfaces > NODE_MAX_IFACES) || (c->node_id > 127U) || (((uintptr_t)arena & 7U) != 0U)) {
        return DC_ERR_ARGUMENT;
    }
#if !DC_FEATURE_DYNAMIC
    if (c->accept != NULL) {
        return DC_ERR_ARGUMENT;                            /* built without it */
    }
#endif
    if ((c->subscription_count != 0U) && (c->subscriptions == NULL)) {
        return DC_ERR_ARGUMENT;
    }
    const bool dyn = DYN(c);
    if (((uint32_t)c->tx_capacity + (dyn ? (uint32_t)c->dynamic_blocks : 0U)) >= NONE) {
        return DC_ERR_ARGUMENT;
    }
#if DC_FRAME_FD
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        /* The receive buffer, CAN FD padding included, must fit its 16-bit size. */
        if (c->subscriptions[i].max_payload > (NONE - 63U)) {
            return DC_ERR_ARGUMENT;
        }
    }
#endif
    size_t at[AT_COUNT];
    const size_t total = plan(c, at, limit);
    if ((total == SIZE_MAX) || (total > arena_size)) {
        return DC_ERR_ARENA;
    }
    uint8_t* a = (uint8_t*)arena;
    dc_zero(n, sizeof *n);
    if (total != 0U) {
        dc_zero(a, total);
    }
    n->cfg = *c;
    if (n->cfg.interfaces == 0U) {
        n->cfg.interfaces = 1U;
    }
    n->node_id = c->node_id;
    n->pools = (dc_pool_t*)(void*)region(a, at[AT_POOLS]);
    dc_session_t* sess = (dc_session_t*)(void*)region(a, at[AT_SESSIONS]);
    uint8_t* buf = region(a, at[AT_BUFFERS]);
    size_t sess_idx = 0;
    size_t buf_off = 0;
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        dc_pool_t* p = &n->pools[i];
        p->sessions = &sess[sess_idx];
        p->buffers = &buf[buf_off];
        p->count = senders(&c->subscriptions[i]);
        p->buffer_size = buffer_size(c->subscriptions[i].max_payload);
        sess_idx += p->count;
        buf_off += (size_t)p->count * p->buffer_size;
    }
    n->blocks = region(a, at[AT_BLOCKS]);
    n->block_size = pool_block_size(c);
    n->block_count = (uint16_t)(c->tx_capacity + (dyn ? c->dynamic_blocks : 0U));
    n->free_head = NONE;
    uint16_t blk = n->block_count;
    while (blk > 0U) {
        blk--;
        block_free(n, blk);
    }
    n->peak_used = 0;
#if DC_FEATURE_DYNAMIC
    if (dyn) {
        n->buckets = (uint16_t*)(void*)region(a, at[AT_BUCKETS]);
        for (unsigned i = 0; i < DC_DYNAMIC_BUCKETS; i++) {
            n->buckets[i] = NONE;
        }
        n->delivery = region(a, at[AT_DELIVERY]);
    }
#endif
    n->tids = (dc_tid_slot_t*)(void*)region(a, at[AT_TIDS]);
    n->pending = (dc_pending_t*)(void*)region(a, at[AT_PENDING]);
    n->tx_head = NONE;
    return DC_OK;
}

/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-002, CON-CORE-002, CON-CORE-003 */
int dc_node_init(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size)
{
    return node_init_with_limit(n, c, arena, arena_size, SIZE_MAX);
}

#if DC_ENABLE_TEST_HOOKS
size_t dc_test_node_arena_size_limit(const dc_node_config_t* config, size_t limit);
int dc_test_node_init_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit);
size_t dc_test_node_arena_size_limit(const dc_node_config_t* config, size_t limit)
{
    return arena_size_with_limit(config, limit);
}
int dc_test_node_init_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit)
{
    return node_init_with_limit(n, c, arena, arena_size, limit);
}
#endif

void dc_node_set_id(dc_node_t* n, uint8_t node_id) { n->node_id = (node_id <= 127U) ? node_id : 0U; }

/* ---- Sessions -------------------------------------------------------------------------- */

#if DC_FRAME_FD
/* The frame length CAN FD can carry at or above `len` (0..8, 12, 16, 20, 24, 32, 48, 64). */
static uint8_t fd_round(uint8_t len)
{
    static const uint8_t lengths[] = {12, 16, 20, 24, 32, 48};
    if (len <= 8U) {
        return len;
    }
    for (unsigned i = 0; i < sizeof lengths; i++) {
        if (lengths[i] >= len) {
            return lengths[i];
        }
    }
    return 64U;
}
#endif

static uint8_t tid_distance(uint8_t from, uint8_t to) { return (uint8_t)((to - from) & 31U); }

#if DC_FEATURE_DYNAMIC
static unsigned bucket_of(uint32_t key)
{
    const uint32_t h = key ^ (key >> 8) ^ (key >> 16);
    return (unsigned)((h ^ (h >> 4)) & (DC_DYNAMIC_BUCKETS - 1U));
}

static void free_chain(dc_node_t* n, dc_session_t* s)
{
    uint16_t i = s->head;
    while (i != NONE) {
        const uint16_t next = block_next(n, i);
        block_free(n, i);
        i = next;
    }
    s->head = NONE;
    s->tail = NONE;
    s->room = 0;
}

#else
static void free_chain(dc_node_t* n, dc_session_t* s) { (void)n; (void)s; }
#endif

static void end_reassembly(dc_node_t* n, bool dynamic, dc_session_t* s)
{
    if (dynamic) {
        free_chain(n, s);
    }
    s->state &= (uint8_t)~(ST_ACTIVE | ST_FD | ST_CLASSIC);
}

static void init_session(dc_session_t* s, uint32_t key)
{
    dc_zero(s, sizeof *s);
    s->key = key;
#if DC_FEATURE_DYNAMIC
    s->head = NONE;
    s->tail = NONE;
    s->next = NONE;
#endif
    s->interval_us = INTERVAL_DEFAULT_US;
}

/* The reassembly buffer of a static session: the one with its index in the pool. */
static uint8_t* static_buffer(const dc_pool_t* p, const dc_session_t* s)
{
    const ptrdiff_t slot = s - p->sessions;
    return &p->buffers[(size_t)slot * p->buffer_size];
}

static dc_session_t* static_session(dc_pool_t* p, uint32_t key, uint64_t now, bool create)
{
    dc_session_t* spare = NULL;
    for (uint16_t i = 0; i < p->count; i++) {
        dc_session_t* s = &p->sessions[i];
        if (s->key == key) {
            return s;
        }
        if ((spare == NULL) && ((s->key == 0U) || dc_idle_past(now, s->ts_us, DC_TID_TIMEOUT_US))) {
            spare = s;
        }
    }
    if ((!create) || (spare == NULL)) {
        return NULL;
    }
    init_session(spare, key);         /* an idle sender may be evicted after 2 s (4.1) */
    return spare;
}

/* For a response to one of this node's pending requests when no session is free: the finished
 * session (never one mid-reassembly) idle longest.  Its sender loses only the repeat detection of
 * a transfer already delivered; a late copy of a reply would reach the subscription's handler
 * unmatched, its request being gone.  Without this, the 2 s each sender keeps its session (4.1)
 * held a node asking several servers in turn to one reply per 2 s on a one-session
 * subscription, and replies after the first were lost until retries outlasted it. */
static dc_session_t* finished_session(dc_pool_t* p, uint32_t key)
{
    dc_session_t* oldest = NULL;
    for (uint16_t i = 0; i < p->count; i++) {
        dc_session_t* s = &p->sessions[i];
        if (((s->state & ST_ACTIVE) == 0U) && ((oldest == NULL) || (s->ts_us < oldest->ts_us))) {
            oldest = s;
        }
    }
    if (oldest != NULL) {
        init_session(oldest, key);
    }
    return oldest;
}

#if DC_FEATURE_DYNAMIC
/* Free dynamic sessions idle past the transfer ID timeout; with `one`, stop after the first. */
static unsigned reap_dynamic(dc_node_t* n, uint64_t now, bool one)
{
    unsigned freed = 0;
    for (unsigned b = 0; b < DC_DYNAMIC_BUCKETS; b++) {
        uint16_t* link = &n->buckets[b];
        while (*link != NONE) {
            const uint16_t i = *link;
            dc_session_t* s = dyn_session(n, i);
            if (dc_idle_past(now, s->ts_us, DC_TID_TIMEOUT_US)) {
                *link = s->next;
                free_chain(n, s);
                block_free(n, i);
                freed++;
                if (one) {
                    return freed;
                }
            } else {
                link = &s->next;
            }
        }
    }
    return freed;
}

static dc_session_t* dynamic_session(dc_node_t* n, uint32_t key, uint64_t now, bool create)
{
    uint16_t* bucket = &n->buckets[bucket_of(key)];
    for (uint16_t i = *bucket; i != NONE; i = dyn_session(n, i)->next) {
        if (dyn_session(n, i)->key == key) {
            return dyn_session(n, i);
        }
    }
    if (!create) {
        return NULL;
    }
    uint16_t i = block_alloc(n);
    if ((i == NONE) && (reap_dynamic(n, now, true) > 0U)) {
        i = block_alloc(n);
    }
    if (i == NONE) {
        return NULL;
    }
    dc_session_t* s = dyn_session(n, i);
    init_session(s, key);
    s->next = *bucket;
    *bucket = i;
    return s;
}

#else
static dc_session_t* dynamic_session(dc_node_t* n, uint32_t key, uint64_t now, bool create)
{
    (void)n; (void)key; (void)now; (void)create;
    return NULL;
}
#endif

static void update_timings(dc_session_t* s)
{
    /* interval = (7 * interval + latest) / 8, in microseconds: no division, no 64-bit multiply. */
    const uint32_t start = (uint32_t)s->ts_us;
    if ((s->state & ST_PREV) != 0U) {
        const uint32_t d = start - s->prev_ts;
        const uint32_t latest = (d < INTERVAL_MIN_US)
                                    ? INTERVAL_MIN_US
                                    : ((d > INTERVAL_MAX_US) ? INTERVAL_MAX_US : d);
        s->interval_us = (s->interval_us - (s->interval_us >> 3)) + (latest >> 3);
    }
    s->prev_ts = start;
    s->state |= ST_PREV;
}

static void next_transfer(dc_node_t* n, bool dynamic, dc_session_t* s)
{
    s->tid = (uint8_t)((s->tid + 1U) & 31U);
    s->toggle = 0;
    s->length = 0;
    end_reassembly(n, dynamic, s);
}

/* Append received bytes, and their CRC, to a static session's reassembly: DC_OK or DC_RX_TOO_LONG. */
static int append_static(const dc_pool_t* p, dc_session_t* s, const uint8_t* data, uint16_t len)
{
    if (((uint32_t)s->length + len) > p->buffer_size) {
        return DC_RX_TOO_LONG;
    }
    uint8_t* buffer = static_buffer(p, s);
    s->crc = dc_crc16_copy(s->crc, &buffer[s->length], data, len);
    s->length = (uint16_t)(s->length + len);
    return DC_OK;
}

#if DC_FEATURE_DYNAMIC
/* The same for a dynamic session's chain of blocks; also DC_RX_NO_MEMORY. */
static int append_dynamic(dc_node_t* n, dc_session_t* s, const uint8_t* data, uint16_t len)
{
    if (((uint32_t)s->length + len) > n->cfg.dynamic_buffer_size) {
        return DC_RX_TOO_LONG;
    }
    uint16_t at = 0U;
    while (at < len) {
        if (s->room == 0U) {                             /* the tail block is full, or there is none */
            const uint16_t i = block_alloc(n);
            if (i == NONE) {
                return DC_RX_NO_MEMORY;
            }
            block_set_next(n, i, NONE);
            if (s->tail == NONE) {
                s->head = i;
            } else {
                block_set_next(n, s->tail, i);
            }
            s->tail = i;
            s->room = (uint16_t)(n->block_size - 2U);
        }
        const uint16_t left = (uint16_t)(len - at);
        const uint16_t chunk = (left < s->room) ? left : s->room;
        uint8_t* blk = block(n, s->tail);
        s->crc = dc_crc16_copy(s->crc, &blk[(uint32_t)n->block_size - s->room], &data[at], chunk);
        s->room = (uint16_t)(s->room - chunk);
        at = (uint16_t)(at + chunk);
    }
    s->length = (uint16_t)(s->length + len);
    return DC_OK;
}

static const uint8_t* gather(dc_node_t* n, const dc_session_t* s)
{
    const uint16_t cap = (uint16_t)(n->block_size - 2U);
    uint16_t left = s->length;
    uint16_t at = 0;
    for (uint16_t i = s->head; i != NONE; i = block_next(n, i)) {
        const uint16_t chunk = (left < cap) ? left : cap;
        const uint8_t* blk = block(n, i);
        dc_copy(&n->delivery[at], &blk[2], chunk);
        at = (uint16_t)(at + chunk);
        left = (uint16_t)(left - chunk);
    }
    return n->delivery;
}
#endif

/* ---- Reception ------------------------------------------------------------------------- */

/* The waiting request that a response with these fields answers, or NULL. */
static dc_pending_t* find_pending(const dc_node_t* n, uint8_t server, uint16_t dtid, uint8_t tid)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if ((q->used != 0U) && (q->server == server) && (q->data_type_id == dtid) && (q->transfer_id == tid)) {
            return q;
        }
    }
    return NULL;
}

static int rx_error(dc_node_t* n, int code)
{
    n->stats.rx_errors++;
    return code;
}

/* Whether a start frame begins a new transfer, dropping any in progress (the session is neither new
 * nor timed out).  Chapter 4.1's rule, as written: on the same interface any start frame but a
 * repeat of the previous transfer ID restarts the session, so a sender that restarts its counter is
 * followed at once.  CAN keeps one interface's frames in order; a link that reorders them (UDP
 * multicast) can therefore have a late, older transfer delivered. */
static bool start_restarts(const dc_session_t* s, uint8_t iface, uint8_t tid, uint32_t since)
{
    const bool not_previous = tid_distance(tid, s->tid) > 1U;
    const bool non_wrapped = tid_distance(s->tid, tid) < 16U;
    return ((iface == s->iface) && not_previous) || ((since > s->interval_us) && non_wrapped);
}

/* The 4.1 state machine: take one frame into its session (p NULL: a dynamic one).  Returns DC_RX_DELIVERED
 * when it completes a transfer; a multi-frame one's reassembly is then in `t`. */
/* @implements REQ-XPORT-HLR-003, REQ-XPORT-LLR-008, REQ-XPORT-LLR-009, REQ-XPORT-LLR-010 */
static int session_frame(dc_node_t* n, const dc_pool_t* p, dc_session_t* s, const dc_frame_t* f, uint16_t seed,
                         uint64_t now, dc_transfer_t* t)
{
    const bool dynamic = p == NULL;
    const uint8_t tail = f->data[f->len - 1U];
    const uint8_t tid = tail & TAIL_TID;
    const bool sot = (tail & TAIL_START) != 0U;
    const bool eot = (tail & TAIL_END) != 0U;
    const uint8_t toggle = (uint8_t)((tail >> 5) & 1U);

    const bool known = (s->state & ST_INIT) != 0U;
    if (known && (now < s->ts_us)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    const uint64_t since = now - s->ts_us;
    if ((!known) || (since > DC_TID_TIMEOUT_US) || (sot && start_restarts(s, f->iface, tid, (uint32_t)since))) {
        end_reassembly(n, dynamic, s);
        s->state = (uint8_t)(ST_INIT | (s->state & ST_PREV));
        s->iface = f->iface;
        s->tid = tid;
        s->toggle = 0;
        s->length = 0;
        if (!sot) {
            s->tid = (uint8_t)((tid + 1U) & 31U);
            return rx_error(n, DC_RX_MISSED_START);
        }
    }
    if (f->iface != s->iface) {
        return DC_RX_OTHER_IFACE;
    }
    if (sot && (!eot) && (f->len < 3U)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    /* Every frame carries the expected toggle (4.1), so a delayed copy of a start frame cannot
     * reset a transfer in progress; a start frame also has toggle 0.  A start frame that does
     * line up restarts the transfer from scratch (below). */
    if ((toggle != s->toggle) || (sot && (toggle != 0U))) {
        return rx_error(n, DC_RX_WRONG_TOGGLE);
    }
    if (tid != s->tid) {
        return rx_error(n, DC_RX_UNEXPECTED_TID);
    }
    if ((!sot) && ((s->state & ST_ACTIVE) == 0U)) {
        return rx_error(n, DC_RX_MISSED_START);
    }

    const uint8_t* chunk = f->data;
    uint16_t len = (uint16_t)(f->len - 1U);
    if (sot) {
        s->ts_us = now;
        if (eot) {
            update_timings(s);
            next_transfer(n, dynamic, s);
            return DC_RX_DELIVERED;
        }
        end_reassembly(n, dynamic, s);      /* a restart drops everything received so far */
        s->expected_crc = (uint16_t)(f->data[0] | ((uint16_t)f->data[1] << 8U));
        s->crc = seed;
        s->length = 0;
        s->state |= ST_ACTIVE;
        chunk = &f->data[2];
        len = (uint16_t)(len - 2U);
    }
#if DC_FEATURE_DYNAMIC
    const int r = dynamic ? append_dynamic(n, s, chunk, len) : append_static(p, s, chunk, len);
#else
    const int r = append_static(p, s, chunk, len);
#endif
    if (r != DC_OK) {
        next_transfer(n, dynamic, s);
        if (r == DC_RX_NO_MEMORY) {
            n->stats.rx_no_memory++;
            return r;
        }
        n->stats.rx_too_long++;
        return rx_error(n, r);
    }
    s->toggle ^= 1U;
#if DC_FRAME_FD
    s->state |= ((f->flags & DC_FRAME_FLAG_FD) != 0U) ? ST_FD : ST_CLASSIC;
#endif
    if (!eot) {
        return DC_RX_ACCEPTED;
    }

    update_timings(s);
    const bool crc_ok = s->crc == s->expected_crc;
    if (crc_ok) {
#if DC_FEATURE_DYNAMIC
        t->payload = dynamic ? gather(n, s) : static_buffer(p, s);
#else
        t->payload = static_buffer(p, s);
#endif
        t->length = s->length;
        t->timestamp_us = s->ts_us;
#if DC_FRAME_FD
        t->canfd = (s->state & ST_FD) != 0U;
        t->mixed_formats = t->canfd && ((s->state & ST_CLASSIC) != 0U);
#else
        t->canfd = false;
        t->mixed_formats = false;
#endif
    }
    /* A dynamic transfer's blocks go back to the pool before the callback, which may send. */
    next_transfer(n, dynamic, s);
    return crc_ok ? DC_RX_DELIVERED : rx_error(n, DC_RX_BAD_CRC);
}

/* @implements REQ-XPORT-HLR-003, REQ-XPORT-LLR-007 */
int dc_rx_frame(dc_node_t* n, const dc_frame_t* f, uint64_t now)
{
    n->stats.rx_frames++;
    const uint32_t id = f->id;
    const bool fd = (f->flags & DC_FRAME_FLAG_FD) != 0U;
    /* An interface the node does not have, recorded in a session, would make the transfer's real
     * continuation look like another interface's. */
    if ((f->len == 0U) || (f->len > DC_FRAME_MAX) || (id > 0x1FFFFFFFU) || (f->iface >= n->cfg.interfaces)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#if DC_FRAME_FD
    /* No classic frame carries more than 8 bytes: one marked classic is malformed, and taking it
     * as CAN FD would decode it under the TAO rule its caller said it does not have.  A length no
     * CAN FD DLC gives (9..11, 13..15, ...) never came off a bus: drivers that carry frames over UDP
     * or MAVLink could pass one, and its padding would not be the wire's. */
    if ((f->len > 8U) && ((!fd) || (fd_round(f->len) != f->len))) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif
    const uint8_t source = (uint8_t)(id & 0x7FU);
    uint8_t destination = 0U;
    uint8_t transfer = DC_TRANSFER_MESSAGE;
    uint16_t dtid = (uint16_t)((id >> 8) & ((source != 0U) ? 0xFFFFU : 0x3U));
    uint16_t subs = n->cfg.subscription_count;
    bool own_response = false;
    if ((id & 0x80U) != 0U) {
        destination = (uint8_t)((id >> 8) & 0x7FU);
        transfer = ((id & 0x8000U) != 0U) ? DC_TRANSFER_REQUEST : DC_TRANSFER_RESPONSE;
        dtid = (uint16_t)((id >> 16) & 0xFFU);
        own_response = transfer == DC_TRANSFER_RESPONSE;
        if ((n->node_id == 0U) || (destination != n->node_id)) {
            const bool dyn = DYN(&n->cfg);
            if ((!n->cfg.promiscuous) || (!dyn)) {
                return DC_RX_WRONG_ADDRESS;
            }
            /* Node 0 is no service endpoint: no call produced a frame addressed to it. */
            if (destination == 0U) {
                return rx_error(n, DC_RX_BAD_FRAME);
            }
            subs = 0U;               /* seen promiscuously: for the accept hook only */
            own_response = false;
        }
        if (source == 0U) {
            return rx_error(n, DC_RX_BAD_FRAME);
        }
    }
    /* A build without a frame format has codecs fixed to the other one's TAO rule: a frame in the
     * missing format would be decoded (and answered) with the wrong one. */
#if !DC_FRAME_FD
    if (fd) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif
#if !DC_FRAME_CLASSIC
    if (!fd) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif
    const uint8_t tail = f->data[f->len - 1U];
    const bool sot = (tail & TAIL_START) != 0U;

    /* Subscription, or the accept hook.  Most frames on a bus are for neither: keep this short. */
    const dc_subscription_t* sub = n->cfg.subscriptions;
    uint16_t i = 0U;
    while ((i < subs) && ((sub[i].data_type_id != dtid) || (sub[i].transfer != transfer))) {
        i++;
    }
    const bool dynamic = i >= subs;
    /* All of the ID but the priority names the stream: the kind, type, sender and (services)
     * destination, so promiscuous sessions for different servers stay apart.  Never 0: a message
     * with a session has a sender, and a service's bit 7 is set. */
    const uint32_t key = id & 0x00FFFFFFU;
    dc_pool_t* p = NULL;
    dc_session_t* s = NULL;
    uint16_t seed = 0;
    if (!dynamic) {
        p = &n->pools[i];
        seed = sub[i].crc_seed;
    } else if (!DYN(&n->cfg)) {
        return DC_RX_NOT_WANTED;
    } else if ((!sot) && (source != 0U)) {
        s = dynamic_session(n, key, now, false);
        if (s == NULL) {
            return DC_RX_NOT_WANTED;
        }
    } else if (!n->cfg.accept(n, transfer, dtid, source, &seed)) {
        return DC_RX_NOT_WANTED;
    } else {
        /* accepted by dynamic hook */
    }

    dc_transfer_t t;
    t.payload = NULL;
    t.transfer_id = tail & TAIL_TID;
    if (source == 0U) {       /* anonymous: single frame only, no state (4.1) */
        if ((tail & (TAIL_START | TAIL_END | TAIL_TOGGLE)) != (TAIL_START | TAIL_END)) {
            return rx_error(n, DC_RX_BAD_FRAME);
        }
    } else {
        if (s == NULL) {
            s = dynamic ? dynamic_session(n, key, now, sot) : static_session(p, key, now, sot);
            /* With every session of the subscription in use, a reply to a request still waiting takes
             * over a finished one. */
            if ((s == NULL) && (!dynamic) && sot && own_response &&
                (find_pending(n, source, dtid, t.transfer_id) != NULL)) {
                s = finished_session(p, key);
            }
            if (s == NULL) {
                if (!sot) {
                    return DC_RX_MISSED_START;
                }
                n->stats.rx_no_memory++;
                return DC_RX_NO_MEMORY;
            }
        }
        const int r = session_frame(n, p, s, f, seed, now, &t);
        if (r != DC_RX_DELIVERED) {
            return r;
        }
    }

    if (t.payload == NULL) {  /* a single-frame transfer: its payload is the frame's */
        t.payload = f->data;
        t.length = (uint16_t)(f->len - 1U);
        t.canfd = fd;
        t.mixed_formats = false;
        t.timestamp_us = now;
    }
    t.data_type_id = dtid;
    t.transfer = transfer;
    t.source = source;
    t.priority = (uint8_t)(id >> 24);
    t.destination = destination;
    t.iface = f->iface;
    t.timed_out = false;
    n->stats.rx_transfers++;
    dc_handler_t h = dynamic ? n->cfg.accept_handler : sub[i].handler;
    void* user = dynamic ? n->cfg.accept_user : sub[i].user;
    if (own_response) {       /* to a request still waiting, if there is one: its handler comes first */
        dc_pending_t* q = find_pending(n, source, dtid, t.transfer_id);
        if (q == NULL) {
            n->stats.responses_unmatched++;
        } else {
            q->used = 0;
            if (q->handler != NULL) {
                h = q->handler;
                user = q->user;
            }
        }
    }
    if (h != NULL) {
        h(n, &t, user);
    }
    return DC_RX_DELIVERED;
}

/* ---- Transmission ---------------------------------------------------------------------- */


/* Where a frame with this ID goes: after every queued frame with an ID no greater. */
static uint16_t* tx_insert_point(dc_node_t* n, uint32_t id)
{
    uint16_t* link = &n->tx_head;
    while ((*link != NONE) && (tx_entry(n, *link)->frame.id <= id)) {
        link = &tx_entry(n, *link)->next;
    }
    return link;
}

static void tx_release(dc_node_t* n, uint16_t* link)
{
    const uint16_t e = *link;
    *link = tx_entry(n, e)->next;
    block_free(n, e);
    n->tx_used--;
    n->tx_seq++;
}

/* The node's choice when the build has both formats, else the build's only one (its codecs encode
 * for that one whatever `fd` says). */
/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-002 */
bool dc_node_sends_fd(const dc_node_t* n)
{
#if DC_FRAME_CLASSIC && DC_FRAME_FD
    return n->cfg.fd;
#elif DC_FRAME_FD
    (void)n;
    return true;
#else
    (void)n;
    return false;
#endif
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-003, REQ-XPORT-LLR-004 */
int32_t dc_send(dc_node_t* n, const dc_tx_t* x, uint64_t now)
{
    if ((n == NULL) || (x == NULL) || ((x->payload == NULL) && (x->length != 0U)) || (x->priority > 31U)) {
        return DC_ERR_ARGUMENT;
    }
    if (x->transfer > DC_TRANSFER_MESSAGE) {
        return DC_ERR_ARGUMENT;      /* not message, request or response */
    }
    /* A frame format the build leaves out: its codecs encoded the payload for the other one (TAO
     * on classic CAN only), so frames in the requested format would be misread. */
#if !DC_FRAME_FD
    if (x->fd) {
        return DC_ERR_ARGUMENT;
    }
#endif
#if !DC_FRAME_CLASSIC
    if (!x->fd) {
        return DC_ERR_ARGUMENT;
    }
#endif
#if DC_FRAME_FD
    const bool fd = x->fd;
    const uint8_t cap = (uint8_t)((fd ? 64U : 8U) - 1U);
    uint8_t flags = fd ? DC_FRAME_FLAG_FD : 0U;
#else
    const uint8_t cap = 7U;
    uint8_t flags = 0U;
#endif
    uint32_t id = ((uint32_t)x->priority << 24) | n->node_id;
    if (x->transfer == DC_TRANSFER_MESSAGE) {
        if (n->node_id != 0U) {
            id |= (uint32_t)x->data_type_id << 8;
        } else {      /* anonymous: single frame, discriminator from the payload CRC (4.1) */
            if (x->length > cap) {
                return DC_ERR_ANONYMOUS;
            }
            if (x->data_type_id > 3U) {
                return DC_ERR_ARGUMENT;   /* the ID carries only 2 type bits */
            }
            id |= ((uint32_t)(dc_crc16(0xFFFFU, x->payload, x->length) & 0x3FFFU) << 10) |
                  ((uint32_t)(x->data_type_id & 3U) << 8);
            flags |= DC_FRAME_FLAG_ANONYMOUS;
        }
    } else {
        if (n->node_id == 0U) {
            return DC_ERR_ANONYMOUS;
        }
        if ((x->data_type_id > 255U) || (x->destination == 0U) || (x->destination > 127U)) {
            return DC_ERR_ARGUMENT;
        }
        id |= ((uint32_t)x->data_type_id << 16) | ((x->transfer == DC_TRANSFER_REQUEST) ? 0x8000U : 0U) |
              ((uint32_t)x->destination << 8) | 0x80U;
    }
    const uint8_t all = (uint8_t)((1U << n->cfg.interfaces) - 1U);
    const uint8_t mask = (x->iface_mask != 0U) ? (uint8_t)(x->iface_mask & all) : all;
    if (mask == 0U) {
        return DC_ERR_ARGUMENT;      /* names only interfaces the node does not have */
    }
    /* The default deadline is relative to now, time zero included (a deadline of 0 never expires);
     * a caller with no clock passes now = 0 throughout, and frames expire only when peeked with a
     * time past their deadline. */
    const uint64_t deadline = (x->deadline_us != 0U)
                                  ? x->deadline_us
                                  : ((now <= (UINT64_MAX - DC_TX_TIMEOUT_US)) ? (now + DC_TX_TIMEOUT_US) : UINT64_MAX);

    /* The frames carry a stream: CRC (multi-frame only), payload, last-frame CAN FD padding. */
    const bool multi = x->length > cap;
    uint32_t last = (uint32_t)x->length + (multi ? 2U : 0U);
    uint32_t frames = 1;
    while (last > cap) {          /* no division: Cortex-M0 */
        last -= cap;
        frames++;
    }
    if (frames > n->free_count) {
        n->stats.tx_full++;
        return DC_ERR_FULL;
    }
#if DC_FRAME_FD
    const uint32_t pad = fd ? (((uint32_t)fd_round((uint8_t)(last + 1U)) - 1U) - last) : 0U;
#endif
    /* One walk finds the place; the transfer's frames then follow each other in order. */
    uint16_t* link = tx_insert_point(n, id);
    uint8_t* const first = tx_entry(n, n->free_head)->frame.data;   /* the CRC goes here, once known */
    uint32_t at = multi ? (uint32_t)2U : (uint32_t)0U;               /* data bytes in this frame so far */
    uint16_t crc = x->crc_seed;
    uint32_t sent = 0U;                          /* payload bytes placed */
    uint8_t tail = (uint8_t)(0x80U | (x->transfer_id & 0x1FU));
    for (uint32_t k = frames; k > 0U; k--) {
        const uint16_t e = block_unlink(n);
        dc_tx_entry_t* te = tx_entry(n, e);
        dc_frame_t* f = &te->frame;
        const uint32_t left = (uint32_t)x->length - sent;
        const uint32_t room = (uint32_t)cap - at;
        const uint32_t take = (left < room) ? left : room;
        if (multi) {
            crc = dc_crc16_copy(crc, &f->data[at], &x->payload[sent], take);
        } else if (take != 0U) {                 /* an empty transfer may pass payload == NULL */
            dc_copy(f->data, x->payload, take);
        } else {
            /* nothing to copy */
        }
        sent += take;
        at += take;
        if (k == 1U) {
#if DC_FRAME_FD
            dc_zero(&f->data[at], pad);          /* CAN FD: pad the last frame to a valid length */
            crc = dc_crc16(crc, &f->data[at], pad);
            at += pad;
#endif
            tail |= 0x40U;
        }
        f->data[at] = tail;
        tail = (uint8_t)((tail & 0x7FU) ^ 0x20U);
        f->id = id;
        f->len = (uint8_t)(at + 1U);
        f->iface = mask;
        f->flags = flags;
        f->deadline_us = deadline;
        te->next = *link;
        *link = e;
        link = &te->next;
        at = 0U;
    }
    if (multi) {
        first[0] = (uint8_t)crc;
        first[1] = (uint8_t)(crc >> 8);
    }
    blocks_taken(n, frames);
    n->tx_used = (uint16_t)(n->tx_used + frames);
    n->stats.tx_frames += frames;
    n->tx_seq++;
    return (int32_t)frames;
}

/* The mask bits that name an interface index: all of them for DC_IFACE_ALL, none for an index no
 * mask can hold. */
static uint8_t iface_bits(uint8_t iface)
{
    if (iface == DC_IFACE_ALL) {
        return 0xFFU;
    }
    const uint32_t bit = (iface < 8U) ? ((uint32_t)1U << iface) : (uint32_t)0U;
    return (uint8_t)bit;
}

/* The first queued frame for any of these interfaces, dropping expired frames on the way. */
static uint16_t* tx_find(dc_node_t* n, uint8_t bits, uint64_t now)
{
    uint16_t* link = &n->tx_head;
    while (*link != NONE) {
        dc_tx_entry_t* e = tx_entry(n, *link);
        if ((now != 0U) && (now > e->frame.deadline_us)) {
            n->stats.tx_expired++;
            tx_release(n, link);
            continue;
        }
        if ((e->frame.iface & bits) != 0U) {
            return link;
        }
        link = &e->next;
    }
    return NULL;
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-005 */
const dc_frame_t* dc_tx_peek(dc_node_t* n, uint8_t iface, uint64_t now)
{
    const uint16_t* link = tx_find(n, iface_bits(iface), now);
    return (link != NULL) ? &tx_entry(n, *link)->frame : NULL;
}

void dc_tx_pop(dc_node_t* n, uint8_t iface)
{
    const uint8_t bits = iface_bits(iface);
    uint16_t* link = tx_find(n, bits, 0);
    if (link == NULL) {
        return;
    }
    dc_frame_t* f = &tx_entry(n, *link)->frame;
    f->iface &= (uint8_t)~bits;
    if (f->iface == 0U) {
        tx_release(n, link);
    }
}

/* ---- Transfer IDs, publish, request, respond ------------------------------------------- */

/* The slot for an outgoing stream: its own, a free one, or the least recently used one if that has
 * been idle for the transfer ID timeout; NULL if none.  Evicting a stream restarts its transfer ID at
 * 0, which receivers accept only after that long (4.1), so a busier one is never evicted and the
 * caller gets DC_ERR_FULL (size tid_slots for the streams the node sends).  The slot changes only
 * once something is sent (tid_sent): a transfer that never left must neither take a slot from
 * another stream nor make a new one look busy. */
static dc_tid_slot_t* tid_slot(dc_node_t* n, uint32_t key, uint64_t now)
{
    dc_tid_slot_t* pick = NULL;
    for (uint8_t i = 0; i < n->cfg.tid_slots; i++) {
        dc_tid_slot_t* s = &n->tids[i];
        if (s->key == key) {
            return s;
        }
        if ((pick == NULL) || ((pick->key != 0U) && ((s->key == 0U) || (s->used_us < pick->used_us)))) {
            pick = s;
        }
    }
    if ((pick != NULL) && (pick->key != 0U) &&
        ((now < pick->used_us) || ((now - pick->used_us) < DC_TID_TIMEOUT_US))) {
        return NULL;
    }
    return pick;
}

/* The transfer ID a stream sends next. */
static uint8_t tid_next(const dc_tid_slot_t* s, uint32_t key) { return (s->key == key) ? s->tid : 0U; }

static void tid_sent(dc_tid_slot_t* s, uint32_t key, uint8_t tid, uint64_t now)
{
    s->key = key;
    s->tid = (uint8_t)((tid + 1U) & 31U);
    s->used_us = now;
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-006 */
int32_t dc_publish(dc_node_t* n, uint16_t dtid, uint16_t seed, uint8_t priority, const uint8_t* payload,
                   uint16_t length, uint64_t now)
{
    const uint32_t key = ((uint32_t)DC_TRANSFER_MESSAGE << 24) | ((uint32_t)dtid << 8) | 0x80U;
    dc_tid_slot_t* slot = tid_slot(n, key, now);
    if (slot == NULL) {
        return DC_ERR_FULL;
    }
    const uint8_t tid = tid_next(slot, key);
    const dc_tx_t x = {
        .transfer = DC_TRANSFER_MESSAGE,
        .data_type_id = dtid,
        .crc_seed = seed,
        .priority = priority,
        .transfer_id = tid,
        .fd = dc_node_sends_fd(n),
        .payload = payload,
        .length = length,
    };
    const int32_t r = dc_send(n, &x, now);
    if (r > 0) {
        tid_sent(slot, key, tid, now);
    }
    return r;
}

/* @implements REQ-XPORT-HLR-004, REQ-XPORT-LLR-011, REQ-XPORT-LLR-012 */
int32_t dc_request(dc_node_t* n, uint8_t server, uint16_t dtid, uint16_t seed, uint8_t priority,
                   const uint8_t* payload, uint16_t length, uint64_t now, dc_handler_t handler, void* user)
{
    dc_pending_t* q = NULL;
    for (uint8_t i = 0; (i < n->cfg.pending_requests) && (q == NULL); i++) {
        if (n->pending[i].used == 0U) {
            q = &n->pending[i];
        }
    }
    const uint32_t key = ((uint32_t)DC_TRANSFER_REQUEST << 24) | ((uint32_t)dtid << 8) | server;
    dc_tid_slot_t* slot = tid_slot(n, key, now);
    if ((q == NULL) || (slot == NULL)) {
        return DC_ERR_FULL;
    }
    /* 32 transfer IDs per (service, server): once they wrap, a request still waiting on this ID
     * would share its response with the new one, so the new one is refused until it completes. */
    const uint8_t tid = tid_next(slot, key);
    if (find_pending(n, server, dtid, tid) != NULL) {
        return DC_ERR_FULL;
    }
    const dc_tx_t x = {
        .transfer = DC_TRANSFER_REQUEST,
        .data_type_id = dtid,
        .crc_seed = seed,
        .destination = server,
        .priority = priority,
        .transfer_id = tid,
        .fd = dc_node_sends_fd(n),
        .payload = payload,
        .length = length,
    };
    const int32_t r = dc_send(n, &x, now);
    if (r < 0) {
        return r;
    }
    tid_sent(slot, key, tid, now);
    q->used = 1;
    q->server = server;
    q->data_type_id = dtid;
    q->transfer_id = tid;
    q->priority = priority;
    q->handler = handler;
    q->user = user;
    q->deadline_us = now + DC_REQUEST_TIMEOUT_US;
    return tid;
}

/* @implements REQ-XPORT-HLR-004, REQ-XPORT-LLR-013 */
int32_t dc_respond(dc_node_t* n, const dc_transfer_t* req, uint16_t seed, const uint8_t* payload, uint16_t length,
                   uint64_t now)
{
    if ((req == NULL) || (req->transfer != DC_TRANSFER_REQUEST)) {
        return DC_ERR_ARGUMENT;
    }
    const dc_tx_t x = {
        .transfer = DC_TRANSFER_RESPONSE,
        .data_type_id = req->data_type_id,
        .crc_seed = seed,
        .destination = req->source,
        .priority = req->priority,
        .transfer_id = req->transfer_id,
        .fd = req->canfd,
        .payload = payload,
        .length = length,
    };
    return dc_send(n, &x, now);
}

void dc_node_tick(dc_node_t* n, uint64_t now)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if ((q->used != 0U) && (now > q->deadline_us)) {
            q->used = 0;
            n->stats.request_timeouts++;
            const dc_transfer_t t = {
                .data_type_id = q->data_type_id,
                .transfer = DC_TRANSFER_RESPONSE,
                .source = q->server,
                .transfer_id = q->transfer_id,
                .priority = q->priority,
                .destination = n->node_id,
                .timed_out = true,
                .timestamp_us = now,
            };
            if (q->handler != NULL) {
                q->handler(n, &t, q->user);
            }
        }
    }
    /* Dynamic sessions idle past the transfer ID timeout give their blocks back. */
#if DC_FEATURE_DYNAMIC
    if (n->buckets != NULL) {
        (void)reap_dynamic(n, now, false);
    }
#endif
    (void)tx_find(n, 0U, now);        /* matches no interface: only drops expired frames */
}

#endif /* !DC_PROFILE_BOOTLOADER */
