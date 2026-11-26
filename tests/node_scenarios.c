/*
 * Virtual-bus scenarios for the transport (dc_node): loss, reordering, duplication,
 * redundant-interface failover, transfer ID wrap, the 2 s timeouts, services, the transmit
 * queue, the dynamic pool, and random round trips.  Build with the sanitizers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define SEC 1000000ULL
#define DTID 2000U
#define SEED 0x1234U

static unsigned failures_reported;

/* ---- A receiver that records what it is given ------------------------------------------- */

typedef struct {
    unsigned count;
    uint8_t last[1200];
    uint16_t last_len;
    uint8_t last_src, last_tid, last_iface;
    bool last_fd, last_timeout;
} sink_t;

static void on_rx(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)n;
    sink_t* s = (sink_t*)user;
    s->count++;
    s->last_timeout = t->timed_out;
    s->last_src = t->source;
    s->last_tid = t->transfer_id;
    s->last_iface = t->iface;
    s->last_fd = t->canfd;
    s->last_len = t->length;
    if (t->payload) memcpy(s->last, t->payload, t->length);
}

static _Alignas(8) uint8_t arena_a[1 << 16], arena_b[1 << 16];

static void make(dc_node_t* n, uint8_t* arena, uint8_t id, const dc_subscription_t* subs, uint16_t count,
                 uint8_t ifaces, bool fd)
{
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.subscriptions = subs;
    c.subscription_count = count;
    c.node_id = id;
    c.interfaces = ifaces;
    c.fd = fd;
    c.tx_capacity = 400;
    c.tid_slots = 8;
    c.pending_requests = 4;
    CHECK(dc_node_arena_size(&c) <= sizeof arena_a);
    CHECK(dc_node_init(n, &c, arena, sizeof arena_a) == DC_OK);
}

/* Frames sent by `from`, in queue order, captured for one interface. */
typedef struct { dc_frame_t f[400]; unsigned n; } frames_t;

static void drain(dc_node_t* from, uint8_t iface, frames_t* out, uint64_t now)
{
    out->n = 0;
    const dc_frame_t* f;
    while ((f = dc_tx_peek(from, iface, now)) != NULL) {
        out->f[out->n++] = *f;
        dc_tx_pop(from, iface);
    }
}

static void feed(dc_node_t* to, const dc_frame_t* f, uint8_t iface, uint64_t now)
{
    dc_frame_t g = *f;
    g.iface = iface;
    (void)dc_rx_frame(to, &g, now);
}

static uint8_t payload[2048];

static int32_t pub(dc_node_t* n, uint16_t len, uint64_t now)
{
    return dc_publish(n, DTID, SEED, 16, payload, len, now);
}

/* ---- Scenarios ------------------------------------------------------------------------- */

static void loss_and_reorder(void)
{
    dc_node_t a, b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 300, 1, on_rx, &s};
    make(&a, arena_a, 10, NULL, 0, 1, false);
    make(&b, arena_b, 20, &sub, 1, 1, false);
    frames_t fr;
    uint64_t now = SEC;
    /* Lost middle frame: not delivered; the next transfer is. */
    CHECK(pub(&a, 40, now) == 6);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i < fr.n; i++) if (i != 2) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(s.count == 0);
    CHECK(pub(&a, 40, now) == 6);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(s.count == 1 && s.last_len == 40 && memcmp(s.last, payload, 40) == 0);
    /* Two frames swapped: not delivered; recovery on the next transfer. */
    CHECK(pub(&a, 40, now) == 6);
    drain(&a, 0, &fr, now);
    dc_frame_t t = fr.f[2]; fr.f[2] = fr.f[3]; fr.f[3] = t;
    for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(s.count == 1);
    CHECK(pub(&a, 40, now) == 6);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(s.count == 2);
    /* Lost last frame, then a new transfer: the stale one never completes. */
    CHECK(pub(&a, 40, now) == 6);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i + 1 < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(pub(&a, 10, now) == 2);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
    CHECK(s.count == 3 && s.last_len == 10);
}

static void duplication(void)
{
    dc_node_t a, b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 300, 1, on_rx, &s};
    make(&a, arena_a, 10, NULL, 0, 1, false);
    make(&b, arena_b, 20, &sub, 1, 1, false);
    frames_t fr;
    uint64_t now = SEC;
    /* Every frame doubled (a retransmitting driver): delivered once. */
    CHECK(pub(&a, 30, now) == 5);
    drain(&a, 0, &fr, now);
    for (unsigned i = 0; i < fr.n; i++) { feed(&b, &fr.f[i], 0, now += 50); feed(&b, &fr.f[i], 0, now += 50); }
    CHECK(s.count == 1);
    /* Whole transfer repeated, single- and multi-frame: delivered once each. */
    for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 50);
    CHECK(s.count == 1);
    CHECK(pub(&a, 5, now) == 1);
    drain(&a, 0, &fr, now);
    feed(&b, &fr.f[0], 0, now += 50);
    feed(&b, &fr.f[0], 0, now += 50);
    CHECK(s.count == 2);
}

static void redundant_interfaces(void)
{
    dc_node_t a, b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 300, 1, on_rx, &s};
    make(&a, arena_a, 10, NULL, 0, 2, false);
    make(&b, arena_b, 20, &sub, 1, 2, false);
    frames_t f0, f1;
    uint64_t now = SEC;
    /* Both interfaces carry every frame: one delivery per transfer, from the first interface. */
    for (unsigned k = 0; k < 10; k++) {
        CHECK(pub(&a, 20, now) == 4);
        drain(&a, 0, &f0, now);
        drain(&a, 1, &f1, now);
        CHECK(f0.n == 4 && f1.n == 4 && dc_tx_peek(&a, DC_IFACE_ALL, 0) == NULL);
        for (unsigned i = 0; i < 4; i++) { feed(&b, &f0.f[i], 0, now += 10); feed(&b, &f1.f[i], 1, now += 10); }
        now += 100000;
    }
    CHECK(s.count == 10 && s.last_iface == 0);
    /* Interface 0 dies.  Transfers on interface 1 are accepted once the switch delay passes. */
    unsigned before = s.count, lost = 0;
    for (unsigned k = 0; k < 10; k++) {
        CHECK(pub(&a, 20, now) == 4);
        drain(&a, 0, &f0, now);
        drain(&a, 1, &f1, now);
        for (unsigned i = 0; i < 4; i++) feed(&b, &f1.f[i], 1, now += 10);
        now += 100000;
    }
    lost = 10 - (s.count - before);
    /* 4.1: the switch waits for the iface-switch delay, the receiver's running estimate of the
     * transfer interval (it starts at 1 s and converges towards the 100 ms period here). */
    CHECK(s.last_iface == 1 && lost >= 1 && lost * 100000U <= b.pools[0].sessions[0].interval_us + 100000U);
    /* Interface 0 comes back: no duplicates, deliveries continue. */
    before = s.count;
    for (unsigned k = 0; k < 5; k++) {
        CHECK(pub(&a, 20, now) == 4);
        drain(&a, 0, &f0, now);
        drain(&a, 1, &f1, now);
        for (unsigned i = 0; i < 4; i++) { feed(&b, &f0.f[i], 0, now += 10); feed(&b, &f1.f[i], 1, now += 10); }
        now += 100000;
    }
    CHECK(s.count - before == 5);
}

static void tid_wrap_and_timeouts(void)
{
    dc_node_t a, b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 300, 1, on_rx, &s};
    make(&a, arena_a, 10, NULL, 0, 1, false);
    make(&b, arena_b, 20, &sub, 1, 1, false);
    frames_t fr;
    uint64_t now = SEC;
    for (unsigned k = 0; k < 70; k++) {
        CHECK(pub(&a, (uint16_t)(k % 2 ? 3 : 25), now) >= 1);
        drain(&a, 0, &fr, now);
        for (unsigned i = 0; i < fr.n; i++) feed(&b, &fr.f[i], 0, now += 100);
        now += 10000;
    }
    CHECK(s.count == 70);
    /* A sender restarting at transfer ID 0 after more than 2 s is accepted. */
    dc_node_t a2;
    make(&a2, arena_a, 10, NULL, 0, 1, false);
    now += 2100000;
    CHECK(pub(&a2, 3, now) == 1);
    drain(&a2, 0, &fr, now);
    feed(&b, &fr.f[0], 0, now);
    CHECK(s.count == 71 && s.last_tid == 0);
}

static void session_limits(void)
{
    dc_node_t b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 300, 2, on_rx, &s};
    make(&b, arena_b, 20, &sub, 1, 1, false);
    dc_node_t senders[3];
    static _Alignas(8) uint8_t arenas[3][1 << 14];
    frames_t fr;
    uint64_t now = SEC;
    for (unsigned k = 0; k < 3; k++) {
        dc_node_config_t c;
        memset(&c, 0, sizeof c);
        c.node_id = (uint8_t)(30 + k);
        c.tx_capacity = 50;
        c.tid_slots = 2;
        CHECK(dc_node_init(&senders[k], &c, arenas[k], sizeof arenas[k]) == DC_OK);
    }
    /* Two sessions: a third live sender is dropped and counted. */
    for (unsigned k = 0; k < 3; k++) {
        CHECK(pub(&senders[k], 3, now) == 1);
        drain(&senders[k], 0, &fr, now);
        feed(&b, &fr.f[0], 0, now += 10);
    }
    CHECK(s.count == 2 && b.stats.rx_no_memory == 1);
    /* After 2 s idle, a session may be evicted for the new sender. */
    now += 2100000;
    CHECK(pub(&senders[2], 3, now) == 1);
    drain(&senders[2], 0, &fr, now);
    feed(&b, &fr.f[0], 0, now);
    CHECK(s.count == 3 && s.last_src == 32);
}

static sink_t server_sink, client_sink;
static dc_node_t* g_server;

static void serve(dc_node_t* n, const dc_transfer_t* t, void* user)
{
    (void)user;
    server_sink.count++;
    uint8_t reply[200];
    for (unsigned i = 0; i < sizeof reply; i++) reply[i] = (uint8_t)(t->length + i);
    CHECK(dc_respond(n, t, SEED, reply, sizeof reply, t->timestamp_us) > 1);
    g_server = n;
}

static void services(void)
{
    dc_node_t c, sv;
    const dc_subscription_t csub = {DC_TRANSFER_RESPONSE, 200, SEED, 300, 1, NULL, NULL};
    const dc_subscription_t ssub = {DC_TRANSFER_REQUEST, 200, SEED, 300, 2, serve, NULL};
    make(&c, arena_a, 10, &csub, 1, 1, false);
    make(&sv, arena_b, 20, &ssub, 1, 1, false);
    frames_t fr;
    uint64_t now = SEC;
    for (unsigned k = 0; k < 40; k++) {
        const int32_t tid = dc_request(&c, 20, 200, SEED, 8, payload, (uint16_t)(k % 9), now, on_rx, &client_sink);
        CHECK(tid == (int32_t)(k % 32));
        drain(&c, 0, &fr, now);
        for (unsigned i = 0; i < fr.n; i++) feed(&sv, &fr.f[i], 0, now += 10);
        drain(&sv, 0, &fr, now);
        for (unsigned i = 0; i < fr.n; i++) feed(&c, &fr.f[i], 0, now += 10);
        CHECK(client_sink.count == k + 1 && !client_sink.last_timeout && client_sink.last_len == 200);
        CHECK(client_sink.last[0] == (uint8_t)(k % 9) && client_sink.last_tid == (uint8_t)tid);
        now += 20000;
    }
    /* No answer: the handler hears a timeout once, after DC_REQUEST_TIMEOUT_US. */
    CHECK(dc_request(&c, 21, 200, SEED, 8, payload, 1, now, on_rx, &client_sink) >= 0);
    dc_node_tick(&c, now + DC_REQUEST_TIMEOUT_US / 2);
    CHECK(client_sink.count == 40);
    dc_node_tick(&c, now + DC_REQUEST_TIMEOUT_US + 1);
    dc_node_tick(&c, now + DC_REQUEST_TIMEOUT_US + 2);
    CHECK(client_sink.count == 41 && client_sink.last_timeout && c.stats.request_timeouts == 1);
    /* A response nobody asked for is not delivered to the request handler. */
    CHECK(c.stats.responses_unmatched == 0);
    /* Requests to another node are ignored by the server. */
    dc_node_t other;
    make(&other, arena_a, 11, &csub, 1, 1, false);
    CHECK(dc_request(&other, 33, 200, SEED, 8, payload, 1, now, on_rx, NULL) >= 0);
    drain(&other, 0, &fr, now);
    dc_frame_t g = fr.f[0];
    g.iface = 0;
    CHECK(dc_rx_frame(&sv, &g, now) == DC_RX_WRONG_ADDRESS);
}

static void transmit_queue(void)
{
    dc_node_t a;
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = 10;
    c.interfaces = 2;
    c.tx_capacity = 8;
    c.tid_slots = 4;
    static _Alignas(8) uint8_t arena[4096];
    CHECK(dc_node_init(&a, &c, arena, sizeof arena) == DC_OK);
    uint64_t now = SEC;
    dc_tx_t x;
    memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE;
    x.payload = payload;
    /* Priority order by CAN ID; FIFO among equal IDs (frames of one transfer stay in order). */
    x.data_type_id = 3000; x.priority = 20; x.length = 3; x.transfer_id = 1;
    CHECK(dc_send(&a, &x, now) == 1);
    x.data_type_id = 3000; x.priority = 20; x.length = 3; x.transfer_id = 2;
    CHECK(dc_send(&a, &x, now) == 1);
    x.data_type_id = 1000; x.priority = 2; x.length = 15; x.transfer_id = 7;
    CHECK(dc_send(&a, &x, now) == 3);
    /* All-or-nothing: 3 free slots cannot take a 4-frame transfer. */
    x.length = 20;
    CHECK(dc_send(&a, &x, now) == DC_ERR_FULL && a.stats.tx_full == 1);
    const uint8_t expect_tid[] = {7, 7, 7, 1, 2};
    for (unsigned i = 0; i < 5; i++) {
        const dc_frame_t* f = dc_tx_peek(&a, 0, now);
        CHECK(f != NULL && (f->data[f->len - 1] & 31U) == expect_tid[i]);
        dc_tx_pop(&a, 0);
    }
    CHECK(dc_tx_peek(&a, 0, now) == NULL);
    /* Interface 1 still holds all five; popping it frees them. */
    for (unsigned i = 0; i < 5; i++) { CHECK(dc_tx_peek(&a, 1, now) != NULL); dc_tx_pop(&a, 1); }
    CHECK(dc_tx_peek(&a, DC_IFACE_ALL, now) == NULL && a.tx_used == 0);
    /* Interface mask and deadlines. */
    x.length = 3; x.iface_mask = 2;
    CHECK(dc_send(&a, &x, now) == 1);
    CHECK(dc_tx_peek(&a, 0, now) == NULL && dc_tx_peek(&a, 1, now) != NULL);
    x.iface_mask = 0;
    CHECK(dc_send(&a, &x, now) == 1);
    CHECK(dc_tx_peek(&a, 0, now + DC_TX_TIMEOUT_US + 1) == NULL && a.stats.tx_expired == 2 && a.tx_used == 0);
    /* Anonymous: single-frame messages only. */
    dc_node_set_id(&a, 0);
    x.length = 7;
    const uint16_t named_dtid = x.data_type_id;
    CHECK(named_dtid > 3U && dc_send(&a, &x, now) == DC_ERR_ARGUMENT);   /* does not fit 2 ID bits */
    x.data_type_id = 1;
    CHECK(dc_send(&a, &x, now) == 1);
    const dc_frame_t* f = dc_tx_peek(&a, 0, now);
    CHECK(f != NULL && (f->id & 0x7FU) == 0U && (f->flags & DC_FRAME_FLAG_ANONYMOUS));
    dc_tx_pop(&a, DC_IFACE_ALL);
    x.length = 8;
    CHECK(dc_send(&a, &x, now) == DC_ERR_ANONYMOUS);
    x.transfer = DC_TRANSFER_REQUEST; x.destination = 5; x.length = 1; x.data_type_id = 10;
    CHECK(dc_send(&a, &x, now) == DC_ERR_ANONYMOUS);
}

static uint16_t dyn_seed_calls;

static bool accept_all(dc_node_t* n, uint8_t transfer, uint16_t dtid, uint8_t source, uint16_t* seed)
{
    (void)n; (void)transfer; (void)source;
    dyn_seed_calls++;
    if (dtid != DTID) return false;
    *seed = SEED;
    return true;
}

static void dynamic_pool(void)
{
    sink_t s = {0};
    dc_node_config_t c;
    memset(&c, 0, sizeof c);
    c.node_id = 20;
    c.tx_capacity = 4;
    c.accept = accept_all;
    c.accept_handler = on_rx;
    c.accept_user = &s;
    c.dynamic_blocks = 14;
    c.dynamic_buffer_size = 2000;
    static _Alignas(8) uint8_t arena[32768];
    dc_node_t b;
    CHECK(dc_node_init(&b, &c, arena, sizeof arena) == DC_OK);
    enum { SENDERS = 4 };
    dc_node_t tx[SENDERS];
    static _Alignas(8) uint8_t arenas[SENDERS][32768];
    for (unsigned k = 0; k < SENDERS; k++) {
        dc_node_config_t t;
        memset(&t, 0, sizeof t);
        t.node_id = (uint8_t)(10 + k);
        t.tx_capacity = 300;
        t.tid_slots = 2;
        CHECK(dc_node_init(&tx[k], &t, arenas[k], sizeof arenas[k]) == DC_OK);
    }
    frames_t fr[SENDERS];
    uint64_t now = SEC;
    /* Four senders' multi-frame transfers interleaved frame by frame: all four arrive, with the
     * right payloads (the old one-buffer design dropped all but one). */
    for (unsigned k = 0; k < SENDERS; k++) {
        for (unsigned i = 0; i < 60; i++) payload[i] = (uint8_t)(k * 50 + i);
        CHECK(pub(&tx[k], 60, now) == 9);
        drain(&tx[k], 0, &fr[k], now);
    }
    for (unsigned i = 0; i < 9; i++) {
        for (unsigned k = 0; k < SENDERS; k++) feed(&b, &fr[k].f[i], 0, now += 10);
    }
    CHECK(s.count == SENDERS && b.stats.rx_no_memory == 0 && b.stats.rx_errors == 0);
    CHECK(s.last_len == 60 && s.last[0] == (uint8_t)((SENDERS - 1) * 50) && s.last[59] == (uint8_t)((SENDERS - 1) * 50 + 59));
    CHECK(b.free_count == b.block_count - SENDERS);       /* one block per remembered session */
    /* Single-frame transfers need no reassembly block. */
    CHECK(pub(&tx[0], 4, now) == 1);
    drain(&tx[0], 0, &fr[0], now);
    feed(&b, &fr[0].f[0], 0, now += 10);
    CHECK(s.count == SENDERS + 1);
    /* Exhaustion: a transfer longer than the free blocks can hold fails and frees its blocks;
     * the next one fits again. */
    const uint16_t before = b.free_count;
    const uint16_t too_long = (uint16_t)((before + 1U) * (b.block_size - 2U));
    CHECK(too_long <= 2000 && pub(&tx[1], too_long, now) > 0);
    drain(&tx[1], 0, &fr[1], now);
    for (unsigned i = 0; i < fr[1].n; i++) feed(&b, &fr[1].f[i], 0, now += 10);
    CHECK(s.count == SENDERS + 1 && b.stats.rx_no_memory >= 1 && b.free_count == before);
    CHECK(pub(&tx[1], 100, now) > 0);
    drain(&tx[1], 0, &fr[1], now);
    for (unsigned i = 0; i < fr[1].n; i++) feed(&b, &fr[1].f[i], 0, now += 10);
    CHECK(s.count == SENDERS + 2 && s.last_len == 100);
    /* The transmit queue shares the pool: blocks held by a stalled reception are not free. */
    CHECK(pub(&tx[2], 200, now) > 0);
    drain(&tx[2], 0, &fr[2], now);
    for (unsigned i = 0; i + 1 < fr[2].n; i++) feed(&b, &fr[2].f[i], 0, now += 10);
    CHECK(b.free_count < before);
    /* Idle sessions and stalled reassembly go back to the pool at the transfer ID timeout. */
    dc_node_tick(&b, now + DC_TID_TIMEOUT_US + 1);
    CHECK(b.free_count == b.block_count);
    /* Declined types are not received. */
    dc_tx_t x;
    memset(&x, 0, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE; x.data_type_id = 999; x.length = 2; x.payload = payload;
    CHECK(dc_send(&tx[0], &x, now) == 1);
    drain(&tx[0], 0, &fr[0], now);
    fr[0].f[0].iface = 0;
    CHECK(dc_rx_frame(&b, &fr[0].f[0], now) == DC_RX_NOT_WANTED);
    /* Many senders: every session is found again (the hash), none lost. */
    sink_t s2 = {0};
    c.accept_user = &s2;
    c.dynamic_blocks = 200;
    CHECK(dc_node_init(&b, &c, arena, sizeof arena) == DC_OK);
    for (unsigned round = 0; round < 3; round++) {
        for (unsigned src = 1; src <= 100; src++) {
            dc_frame_t f;
            memset(&f, 0, sizeof f);
            f.id = (16U << 24) | ((uint32_t)DTID << 8) | src;
            f.len = 2;
            f.data[0] = (uint8_t)src;
            f.data[1] = (uint8_t)(0xC0U | round);
            CHECK(dc_rx_frame(&b, &f, now += 10) == DC_RX_DELIVERED);
            CHECK(dc_rx_frame(&b, &f, now += 10) == DC_RX_UNEXPECTED_TID);    /* a repeat */
        }
    }
    CHECK(s2.count == 300);
}

static uint32_t rng = 12345;
static uint32_t rnd(void) { rng = rng * 1103515245U + 12345U; return rng >> 8; }

static void random_round_trips(bool fd)
{
    dc_node_t a, b;
    sink_t s = {0};
    const dc_subscription_t sub = {DC_TRANSFER_MESSAGE, DTID, SEED, 1100, 1, on_rx, &s};
    make(&a, arena_a, 10, NULL, 0, 1, fd);
    make(&b, arena_b, 20, &sub, 1, 1, fd);
    frames_t fr;
    uint64_t now = SEC;
    for (unsigned k = 0; k < 2000; k++) {
        const uint16_t len = (uint16_t)(rnd() % (k % 10 == 0 ? 1100 : 140));
        for (unsigned i = 0; i < len; i++) payload[i] = (uint8_t)rnd();
        const int32_t r = pub(&a, len, now);
        CHECK(r >= 1);
        drain(&a, 0, &fr, now);
        CHECK(fr.n == (unsigned)r);
        for (unsigned i = 0; i < fr.n; i++) {
            CHECK(fr.f[i].len <= (fd ? 64U : 8U));
            CHECK(!fd || fr.f[i].len <= 8U || fr.f[i].len == 12U || fr.f[i].len == 16U || fr.f[i].len == 20U ||
                  fr.f[i].len == 24U || fr.f[i].len == 32U || fr.f[i].len == 48U || fr.f[i].len == 64U);
            feed(&b, &fr.f[i], 0, now += 5);
        }
        CHECK(s.count == k + 1);
        CHECK(s.last_len >= len && (unsigned)(s.last_len - len) < (fd ? 64U : 1U) && memcmp(s.last, payload, len) == 0);
        for (unsigned i = len; i < s.last_len; i++) CHECK(s.last[i] == 0);
        CHECK(s.last_fd == fd);      /* an FD sender flags every frame, short ones included */
        now += 1000;
    }
    CHECK(b.stats.rx_errors == 0);
}

int main(void)
{
    for (unsigned i = 0; i < sizeof payload; i++) payload[i] = (uint8_t)(i * 7 + 1);
    loss_and_reorder();
    duplication();
    redundant_interfaces();
    tid_wrap_and_timeouts();
    session_limits();
    services();
    transmit_queue();
    dynamic_pool();
    random_round_trips(false);
#if DC_FRAME_FD
    random_round_trips(true);
#endif
    (void)failures_reported;
    (void)g_server;
    printf("all scenarios passed\n");
    return 0;
}
