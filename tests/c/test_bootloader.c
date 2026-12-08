/*
 * Unit tests for bootloader profile: c/core/dc_bits.c (DC_PROFILE_BOOTLOADER=1)
 * and c/core/dc_tiny.c.
 */
#include "dronecan_core.h"
#include "dc_test.h"

/* Capture frames emitted by dc_tiny_send via the integrator dc_frame_send hook. */
typedef struct {
    dc_frame_t frames[32];
    unsigned count;
} tiny_tx_capture_t;

static tiny_tx_capture_t g_tx_cap;

void dc_frame_send(const dc_frame_t* frame)
{
    if (g_tx_cap.count < 32U) {
        g_tx_cap.frames[g_tx_cap.count++] = *frame;
    }
}

/* @verifies REQ-BOOT-HLR-001, REQ-BOOT-LLR-001, REQ-BOOT-LLR-002, REQ-BOOT-LLR-003, REQ-CORE-HLR-002 [normal, robustness] (bootloader_bits_and_crc) */
static void bootloader_bits_and_crc(void)
{
    /* dc_copy and dc_zero (n == 0 and n > 0). */
    uint8_t src[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint8_t dst[8] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
    dc_copy(dst, src, 0U);
    DC_CHECK(dst[0] == 0xAAU);
    dc_copy(dst, src, sizeof src);
    DC_CHECK(memcmp(dst, src, sizeof src) == 0);
    dc_zero(dst, 0U);
    DC_CHECK(dst[0] == 1U);
    dc_zero(dst, sizeof dst);
    for (unsigned i = 0U; i < sizeof dst; i++) {
        DC_CHECK(dst[i] == 0U);
    }

    /* Bootloader dc_wr_u32 (aligned + unaligned through put8, hitting put8 off==0 and off!=0,
     * off+n <= 8 and off+n > 8) and dc_rd_u32 / dc_wr / dc_rd. */
    uint8_t buf[16];
    dc_zero(buf, sizeof buf);
    dc_wr_u32(buf, 0, 0xA5U, 8U);     /* off == 0, off+n == 8 */
    dc_wr_u32(buf, 8, 0x15U, 5U);     /* off == 0, off+n == 5 */
    dc_wr_u32(buf, 13, 0x2DU, 6U);    /* off == 5, off+n == 11 > 8 */
    dc_wr_u32(buf, 19, 0x5U, 3U);     /* off == 3, off+n == 6 <= 8 */
    dc_wr_u32(buf, 22, 0x12345U, 17U);
    DC_CHECK(dc_rd_u32(buf, 0, 8U) == 0xA5U);
    DC_CHECK(dc_rd_u32(buf, 8, 5U) == 0x15U);
    DC_CHECK(dc_rd_u32(buf, 13, 6U) == 0x2DU);
    DC_CHECK(dc_rd_u32(buf, 19, 3U) == 0x5U);
    DC_CHECK(dc_rd_u32(buf, 22, 17U) == 0x12345U);

    dc_zero(buf, sizeof buf);
    dc_wr(buf, 0, 0x12345678ULL, 32U);
    DC_CHECK(dc_rd(buf, 0, 32U) == 0x12345678ULL);
    dc_wr(buf, 0, 0x0123456789ABCDEFULL, 64U);
    DC_CHECK(dc_rd(buf, 0, 64U) == 0x0123456789ABCDEFULL);

    /* Bitwise CRC-16-CCITT-FALSE check vector ("123456789" -> 0x29B1) and zero-length no-op. */
    static const uint8_t check_str[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    DC_CHECK(dc_crc16(0xFFFFU, check_str, 0U) == 0xFFFFU);
    DC_CHECK(dc_crc16(0xFFFFU, check_str, sizeof check_str) == 0x29B1U);
}

const dc_accept_t dc_accept_table[] = {
    {1U, 0xF258U, DC_TRANSFER_MESSAGE},
    {341U, 0xBE5FU, DC_TRANSFER_MESSAGE},
    {40U, 0x1234U, DC_TRANSFER_REQUEST},
    {40U, 0x1234U, DC_TRANSFER_RESPONSE},
};
const uint8_t dc_accept_count = (uint8_t)(sizeof dc_accept_table / sizeof dc_accept_table[0]);

/* @verifies REQ-BOOT-HLR-002, REQ-BOOT-LLR-004, REQ-BOOT-LLR-005, REQ-BOOT-LLR-006, REQ-BOOT-LLR-007, REQ-BOOT-LLR-008, REQ-BOOT-HLR-003, REQ-BOOT-LLR-009, REQ-BOOT-LLR-010, REQ-BOOT-LLR-011 [normal, robustness] (bootloader_tiny_rx_tx) */
static void bootloader_tiny_rx_tx(void)
{
    static uint8_t rx_buf[256];
    dc_tiny_t tx, rx;
    dc_transfer_t xfer;

    /* dc_tiny_init stores node_id, buffer, and capacity cleanly. */
    dc_tiny_init(&rx, 20U, rx_buf, sizeof rx_buf);
    DC_CHECK(rx.node_id == 20U && rx.buffer == rx_buf && rx.capacity == sizeof rx_buf);

    /* Invalid / ignored dc_tiny_send arguments. */
    dc_tiny_init(&tx, 10U, rx_buf, sizeof rx_buf);
    g_tx_cap.count = 0U;
    uint8_t payload[160];
    for (unsigned i = 0U; i < sizeof payload; i++) {
        payload[i] = (uint8_t)(i * 3U + 7U);
    }
    /* Unknown transfer kind (> DC_TRANSFER_MESSAGE) and invalid service endpoints (dtid>255, dst==0, dst>127). */
    dc_tiny_send(&tx, 99U, 341U, 0xBE5FU, 0U, 16U, 0U, payload, 4U);
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 256U, 0x1234U, 20U, 16U, 0U, payload, 2U);
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 0U, 16U, 0U, payload, 2U);
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 128U, 16U, 0U, payload, 2U);
    DC_CHECK(g_tx_cap.count == 0U);
    /* Anonymous node_id == 0: rejects service transfers, rejects dtid > 3, rejects multi-frame. */
    dc_tiny_init(&tx, 0U, rx_buf, sizeof rx_buf);
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 20U, 16U, 0U, payload, 2U);
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 4U, 0xFFFFU, 0U, 16U, 0U, payload, 2U);
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 1U, 0xF258U, 0U, 16U, 0U, payload, 80U);
    DC_CHECK(g_tx_cap.count == 0U);

    /* Anonymous single-frame message TX & RX (node_id == 0 -> broadcast); verify iface, flags, and no duplicate suppression. */
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 1U, 0xF258U, 0U, 16U, 5U, payload, 5U);
    DC_CHECK(g_tx_cap.count == 1U && g_tx_cap.frames[0].iface == 1U);
    DC_CHECK((g_tx_cap.frames[0].flags & DC_FRAME_FLAG_ANONYMOUS) != 0U);
#if DC_FRAME_FD
    DC_CHECK((g_tx_cap.frames[0].flags & DC_FRAME_FLAG_FD) != 0U);
#else
    DC_CHECK((g_tx_cap.frames[0].flags & DC_FRAME_FLAG_FD) == 0U);
#endif
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 100U, &xfer));
    DC_CHECK(xfer.source == 0U && xfer.data_type_id == 1U && xfer.length == 5U);
    /* Consecutive identical anonymous frame within DC_TINY_TIMEOUT_MS is NOT suppressed as a duplicate. */
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 105U, &xfer));
    /* Anonymous multi-frame (not SOT+EOT) rejected on RX. */
    dc_frame_t bad_anon = g_tx_cap.frames[0];
    bad_anon.data[bad_anon.len - 1U] = 0x80U;
    DC_CHECK(!dc_tiny_receive(&rx, &bad_anon, 101U, &xfer));

    /* Switch tx to node_id = 10. */
    dc_tiny_init(&tx, 10U, rx_buf, sizeof rx_buf);

    /* Single-frame message (including empty payload length == 0) + duplicate suppression + timeout acceptance. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 1U, payload, 0U);
    DC_CHECK(g_tx_cap.count == 1U && g_tx_cap.frames[0].len == 1U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 200U, &xfer));
    DC_CHECK(xfer.length == 0U && xfer.transfer == DC_TRANSFER_MESSAGE && xfer.data_type_id == 341U);
    /* Immediate duplicate within DC_TINY_TIMEOUT_MS is dropped. */
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], 300U, &xfer));
    /* Same TID after DC_TINY_TIMEOUT_MS is accepted again. */
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 200U + DC_TINY_TIMEOUT_MS + 10U, &xfer));
    /* Different TID within timeout is accepted. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 2U, payload, 6U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2500U, &xfer));
    DC_CHECK(xfer.length == 6U && memcmp(xfer.payload, payload, 6U) == 0);

    /* Service request and response TX & RX (and wrong destination rejection). */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 20U, 8U, 3U, payload, 4U);
    DC_CHECK(g_tx_cap.count == 1U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2600U, &xfer));
    DC_CHECK(xfer.transfer == DC_TRANSFER_REQUEST && xfer.data_type_id == 40U && xfer.source == 10U);

    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_RESPONSE, 40U, 0x1234U, 20U, 8U, 3U, payload, 4U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2610U, &xfer));
    DC_CHECK(xfer.transfer == DC_TRANSFER_RESPONSE && xfer.data_type_id == 40U);

    /* Service addressed to another node (dst=99) rejected; service with src==0 rejected; SOT with toggle=1 rejected. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 99U, 8U, 4U, payload, 4U);
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2620U, &xfer));
    dc_frame_t anon_svc = g_tx_cap.frames[0];
    anon_svc.id = (anon_svc.id & ~0x7FU); /* src == 0 on service frame */
    DC_CHECK(!dc_tiny_receive(&rx, &anon_svc, 2621U, &xfer));
    dc_frame_t bad_sot_tog = g_tx_cap.frames[0];
    bad_sot_tog.id = (bad_sot_tog.id & ~(0x7FU << 8)) | (20U << 8);
    bad_sot_tog.data[bad_sot_tog.len - 1U] = (uint8_t)(0xE0U | 5U); /* SOT=1, EOT=1, toggle=1 */
    DC_CHECK(!dc_tiny_receive(&rx, &bad_sot_tog, 2622U, &xfer));

    /* Unaccepted data type rejected when accept list is present; accepted when accept list is NULL. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 999U, 0xABCDU, 0U, 16U, 5U, payload, 3U);
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2630U, &xfer));

    /* Malformed frames: empty (len == 0) and oversized (len > DC_FRAME_MAX). */
    dc_frame_t bad = g_tx_cap.frames[0];
    bad.len = 0U;
    DC_CHECK(!dc_tiny_receive(&rx, &bad, 2640U, &xfer));
    bad.len = (uint8_t)(DC_FRAME_MAX + 1U);
    DC_CHECK(!dc_tiny_receive(&rx, &bad, 2641U, &xfer));

    /* Multi-frame TX and RX (covering fd_round for both <= 8, 12..48, and 49..64 -> 64 under CAN FD,
     * and classic multi-frame under !DC_FRAME_FD). */
#if DC_FRAME_FD
    /* Single-frame FD lengths covering fd_round branches: 5 (<=8), 10 (->12), 50 (->64). */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 6U, payload, 10U);
    DC_CHECK(g_tx_cap.count == 1U && g_tx_cap.frames[0].len == 12U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2700U, &xfer));
    DC_CHECK(xfer.length == 11U && memcmp(xfer.payload, payload, 10U) == 0 && xfer.payload[10] == 0U);

    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 7U, payload, 50U);
    DC_CHECK(g_tx_cap.count == 1U && g_tx_cap.frames[0].len == 64U);
    DC_CHECK(dc_tiny_receive(&rx, &g_tx_cap.frames[0], 2710U, &xfer));
    DC_CHECK(xfer.length == 63U);

    /* Multi-frame FD transfers: 70 B (2 frames, pad=2), 124 B (2 frames, pad=0), 135 B (3 frames -> mid !eot). */
    const uint16_t mf_lens[3] = {70U, 124U, 135U};
    const unsigned mf_cnt = 3U;
#else
    const uint16_t mf_lens[2] = {20U, 26U};
    const unsigned mf_cnt = 2U;
#endif
    uint32_t now = 3000U;
    for (unsigned m = 0U; m < mf_cnt; m++) {
        g_tx_cap.count = 0U;
        dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, (uint8_t)(8U + m), payload, mf_lens[m]);
        DC_CHECK(g_tx_cap.count >= 2U);
        bool delivered = false;
        for (unsigned i = 0U; i < g_tx_cap.count; i++) {
            bool r = dc_tiny_receive(&rx, &g_tx_cap.frames[i], now += 5U, &xfer);
            if (i + 1U < g_tx_cap.count) {
                DC_CHECK(!r);
            } else {
                delivered = r;
            }
        }
        DC_CHECK(delivered && xfer.length >= mf_lens[m] && memcmp(xfer.payload, payload, mf_lens[m]) == 0);
    }

    /* Multi-frame robustness cases:
     * 1. Mid-transfer frame with no active transfer (SOT==0) -> ignored.
     * 2. Active transfer: SOT from another sender within timeout -> ignored (busy); after timeout -> preempts!
     * 3. Same sender wrong toggle / wrong TID / bad SOT mid-transfer -> ignored / restarts.
     * 4. First frame with len < 3 (too short for CRC+tail) -> ignored.
     * 5. Bad CRC -> rejected.
     * 6. Payload exceeding rx.capacity -> aborted cleanly.
     * 7. Repeat of last completed multi-frame transfer -> rejected as duplicate. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 12U, payload, mf_lens[0]);
    DC_CHECK(g_tx_cap.count >= 2U);
    /* Non-SOT while idle. */
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[1], now += 10U, &xfer));

    /* First frame len < 3 (too short to hold 2-byte CRC + tail). */
    dc_frame_t short_sot = g_tx_cap.frames[0];
    short_sot.len = 2U;
    short_sot.data[1] = (uint8_t)(0x80U | 13U);
    DC_CHECK(!dc_tiny_receive(&rx, &short_sot, now += 10U, &xfer));

    /* Start multi-frame from src=10, tid=12; restart from same key (src=10, tid=13) while active is allowed! */
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], now += 10U, &xfer));
    dc_frame_t same_sot = g_tx_cap.frames[0];
    same_sot.data[same_sot.len - 1U] = (uint8_t)(0x80U | 13U);
    DC_CHECK(!dc_tiny_receive(&rx, &same_sot, now += 5U, &xfer));
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], now += 5U, &xfer));
    /* Second frame from a different source (src=11) while active within timeout -> ignored (busy). */
    dc_frame_t other_sot = g_tx_cap.frames[0];
    other_sot.id = (other_sot.id & ~0x7FU) | 11U;
    DC_CHECK(!dc_tiny_receive(&rx, &other_sot, now += 10U, &xfer));
    /* Non-matching continuation frame (wrong src or wrong tid or wrong toggle). */
    dc_frame_t bad_cont = g_tx_cap.frames[1];
    bad_cont.id = (bad_cont.id & ~0x7FU) | 11U;
    DC_CHECK(!dc_tiny_receive(&rx, &bad_cont, now += 5U, &xfer));
    bad_cont = g_tx_cap.frames[1];
    bad_cont.data[bad_cont.len - 1U] ^= 0x01U; /* wrong TID */
    DC_CHECK(!dc_tiny_receive(&rx, &bad_cont, now += 5U, &xfer));
    bad_cont = g_tx_cap.frames[1];
    bad_cont.data[bad_cont.len - 1U] ^= 0x20U; /* wrong toggle */
    DC_CHECK(!dc_tiny_receive(&rx, &bad_cont, now += 5U, &xfer));
    /* Preempt stalled multi-frame after DC_TINY_TIMEOUT_MS with a new SOT from src=11. */
    now += DC_TINY_TIMEOUT_MS + 50U;
    DC_CHECK(!dc_tiny_receive(&rx, &other_sot, now, &xfer));

    /* Corrupt CRC on complete multi-frame -> rejected. */
    dc_frame_t bad_crc = g_tx_cap.frames[0];
    bad_crc.data[0] ^= 0xFFU;
    now += DC_TINY_TIMEOUT_MS + 50U;
    DC_CHECK(!dc_tiny_receive(&rx, &bad_crc, now, &xfer));
    for (unsigned i = 1U; i < g_tx_cap.count; i++) {
        DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[i], now += 5U, &xfer));
    }

    /* Duplicate multi-frame delivery check: complete TID=15 once, then repeat SOT of TID=15. */
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 15U, payload, mf_lens[0]);
    for (unsigned i = 0U; i < g_tx_cap.count; i++) {
        bool r = dc_tiny_receive(&rx, &g_tx_cap.frames[i], now += 5U, &xfer);
        DC_CHECK(r == (i + 1U == g_tx_cap.count));
    }
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], now += 5U, &xfer));

    /* Capacity overflow on both first frame and continuation frame. */
    dc_tiny_t small_rx;
    uint8_t small_buf[4];
    dc_tiny_init(&small_rx, 20U, small_buf, 2U); /* too small even for first multi-frame payload */
    DC_CHECK(!dc_tiny_receive(&small_rx, &g_tx_cap.frames[0], now += 5U, &xfer));

    /* Capacity fits first frame, overflows on second frame. */
    uint8_t med_buf[64];
#if DC_FRAME_FD
    dc_tiny_init(&small_rx, 20U, med_buf, 62U);
#else
    dc_tiny_init(&small_rx, 20U, med_buf, 6U);
#endif
    DC_CHECK(!dc_tiny_receive(&small_rx, &g_tx_cap.frames[0], now += 5U, &xfer));
    DC_CHECK(!dc_tiny_receive(&small_rx, &g_tx_cap.frames[1], now += 5U, &xfer));

    /* Continuation frame with SOT=0 on active transfer AFTER timeout drops the stale transfer. */
    dc_tiny_init(&rx, 20U, rx_buf, sizeof rx_buf);
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], 100U, &xfer));
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[1], 100U + DC_TINY_TIMEOUT_MS + 10U, &xfer));

    /* Additional robustness & format-enforcement cases from main:
     * 1. dc_tiny_init clamps node_id > 127 to 0; anonymous receiver rejects service frames.
     * 2. dc_tiny_receive rejects >29-bit IDs, format mismatches, non-DLC lengths (FD), and wholly classic transfers (FD).
     * 3. Single-frame SOT+EOT while active: different key leaves active intact; same key abandons active.
     * 4. dc_tiny_send guards: t==NULL, payload==NULL with len==0 vs len>0, priority>31, node_id>127. */
    dc_tiny_t anon_rx;
    dc_tiny_init(&anon_rx, 200U, rx_buf, sizeof rx_buf);
    DC_CHECK(anon_rx.node_id == 0U);
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_REQUEST, 40U, 0x1234U, 20U, 8U, 2U, payload, 4U);
    DC_CHECK(!dc_tiny_receive(&anon_rx, &g_tx_cap.frames[0], 200U, &xfer)); /* anonymous node rejects service */

    dc_frame_t bad_id = g_tx_cap.frames[0];
    bad_id.id |= 0x20000000U;
    DC_CHECK(!dc_tiny_receive(&rx, &bad_id, 201U, &xfer));

#if DC_FRAME_FD
    /* Non-DLC length (9), classic >8B (len=12, flags=0), wholly classic single-frame, wholly classic multi-frame. */
    dc_frame_t fdf;
    memset(&fdf, 0, sizeof fdf);
    fdf.id = ((uint32_t)16U << 24) | (341U << 8) | 10U;
    fdf.len = 9U; fdf.flags = DC_FRAME_FLAG_FD; fdf.data[8] = 0xC0U;
    DC_CHECK(!dc_tiny_receive(&rx, &fdf, 202U, &xfer));
    fdf.len = 12U; fdf.flags = 0U; fdf.data[11] = 0xC0U;
    DC_CHECK(!dc_tiny_receive(&rx, &fdf, 203U, &xfer));
    fdf.len = 5U; fdf.flags = 0U; fdf.data[4] = 0xC0U | 21U;
    DC_CHECK(!dc_tiny_receive(&rx, &fdf, 204U, &xfer)); /* wholly classic single-frame rejected in FD build */
    {
        const uint8_t cp[4] = {1U, 2U, 3U, 4U};
        const uint16_t cc = dc_crc16(0xBE5FU, cp, 4U);
        dc_frame_t c0, c1;
        memset(&c0, 0, sizeof c0); memset(&c1, 0, sizeof c1);
        c0.id = fdf.id; c0.flags = 0U; c0.len = 5U;
        c0.data[0] = (uint8_t)cc; c0.data[1] = (uint8_t)(cc >> 8);
        c0.data[2] = cp[0]; c0.data[3] = cp[1]; c0.data[4] = 0x80U | 22U;
        c1.id = fdf.id; c1.flags = 0U; c1.len = 3U;
        c1.data[0] = cp[2]; c1.data[1] = cp[3]; c1.data[2] = 0x60U | 22U;
        DC_CHECK(!dc_tiny_receive(&rx, &c0, 205U, &xfer));
        DC_CHECK(!dc_tiny_receive(&rx, &c1, 206U, &xfer)); /* wholly classic multi-frame rejected in FD build */
    }
#else
    dc_frame_t fd_in_classic = g_tx_cap.frames[0];
    fd_in_classic.flags = DC_FRAME_FLAG_FD;
    DC_CHECK(!dc_tiny_receive(&rx, &fd_in_classic, 202U, &xfer));
#endif

    /* Active multi-frame + single-frame SOT+EOT from different key (stays active) vs same key (abandons active). */
    dc_tiny_init(&rx, 20U, rx_buf, sizeof rx_buf);
    g_tx_cap.count = 0U;
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 25U, payload, mf_lens[0]);
    DC_CHECK(!dc_tiny_receive(&rx, &g_tx_cap.frames[0], 500U, &xfer));
    DC_CHECK(rx.active == 1U);
    /* Single-frame from different key (src=11): delivered, active remains set. */
    dc_frame_t sf_other = {.id = ((uint32_t)16U << 24) | (341U << 8) | 11U, .len = 4U,
                           .flags = DC_FRAME_FD ? DC_FRAME_FLAG_FD : 0U, .data = {1U, 2U, 3U, 0xC0U | 1U}};
    DC_CHECK(dc_tiny_receive(&rx, &sf_other, 505U, &xfer));
    DC_CHECK(rx.active == 1U);
    /* Single-frame from same key (src=10, tid=26): delivered and abandons active multi-frame! */
    dc_frame_t sf_same = sf_other;
    sf_same.id = ((uint32_t)16U << 24) | (341U << 8) | 10U;
    sf_same.data[3] = 0xC0U | 26U;
    DC_CHECK(dc_tiny_receive(&rx, &sf_same, 510U, &xfer));
    DC_CHECK(rx.active == 0U);

    /* dc_tiny_send argument guards. */
    g_tx_cap.count = 0U;
    dc_tiny_send(NULL, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 0U, payload, 1U);
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 0U, NULL, 4U);
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 32U, 0U, payload, 1U);
    dc_tiny_t bad_tx = tx;
    bad_tx.node_id = 200U;
    dc_tiny_send(&bad_tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 0U, payload, 1U);
    DC_CHECK(g_tx_cap.count == 0U);
    /* payload == NULL with length == 0 succeeds (empty transfer). */
    dc_tiny_send(&tx, DC_TRANSFER_MESSAGE, 341U, 0xBE5FU, 0U, 16U, 0U, NULL, 0U);
    DC_CHECK(g_tx_cap.count == 1U);
}

static const dc_test_case_t CASES[] = {
    {"bootloader_bits_and_crc", bootloader_bits_and_crc},
    {"bootloader_tiny_rx_tx", bootloader_tiny_rx_tx},
};

DC_TEST_MAIN("test_bootloader", CASES)
