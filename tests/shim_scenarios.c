/*
 * The libcanard shim under AP_Periph-like conditions: its pool size, several senders'
 * multi-frame transfers interleaved frame by frame, more types than the seed cache holds,
 * the peek cache, and pool statistics.  Build with the sanitizers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dronecan.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

enum { SENDERS = 6, TYPES = 6 };
static const uint64_t SIG[TYPES] = {0x0F0868D0C1A7C6F1ULL, 0x217F5C87D7EC951DULL, 0xCA41E7000F37435FULL,
                                    0xD654A48E0C049D75ULL, 0x1234567890ABCDEFULL, 0x0FEDCBA987654321ULL};
static unsigned got[SENDERS], bad;

static bool accept(const CanardInstance* ins, uint64_t* sig, uint16_t id, CanardTransferType type, uint8_t src)
{
    (void)ins; (void)type; (void)src;
    if (id < 2000 || id >= 2000 + TYPES) return false;
    *sig = SIG[id - 2000];
    return true;
}

static void on_rx(CanardInstance* ins, CanardRxTransfer* t)
{
    (void)ins;
    const unsigned k = (unsigned)(t->source_node_id - 10U);
    CHECK(k < SENDERS && t->payload_middle == NULL && t->payload_tail == NULL);
    CHECK(t->payload_len == 150);
    for (unsigned i = 0; i < 150; i++) if (t->payload_head[i] != (uint8_t)(k * 31 + i)) bad++;
    /* canardDecodeScalar reads the contiguous payload the same way */
    uint8_t b = 0;
    CHECK(canardDecodeScalar(t, 8 * 77, 8, false, &b) == 8 && b == (uint8_t)(k * 31 + 77));
    got[k]++;
}

/* AP_Periph's pool sizes: 4000 bytes on classic CAN, 16000 with CAN FD (HAL_CAN_POOL_SIZE). */
#if CANARD_ENABLE_CANFD
#define POOL 16000
#else
#define POOL 4000
#endif
static uint32_t rx_pool[POOL / 4];
static uint8_t tx_pools[SENDERS][POOL];

int main(void)
{
    static CanardInstance rx, tx[SENDERS];
    canardInit(&rx, rx_pool, sizeof rx_pool, on_rx, accept, NULL);
    canardSetLocalNodeID(&rx, 100);
    const CanardPoolAllocatorStatistics st0 = canardGetPoolAllocatorStatistics(&rx);
    printf("%d-byte pool: %u blocks of the shared pool\n", POOL, st0.capacity_blocks);
    CHECK(st0.capacity_blocks > 40 && st0.current_usage_blocks == 0);
    static uint8_t tids[SENDERS];
    static CanardCANFrame frames[SENDERS][40];
    unsigned nframes[SENDERS];
    uint64_t now = 1000000;
    for (unsigned round = 0; round < 4; round++) {
        for (unsigned k = 0; k < SENDERS; k++) {
            if (round == 0) {
                canardInit(&tx[k], tx_pools[k], sizeof tx_pools[k], NULL, NULL, NULL);
                canardSetLocalNodeID(&tx[k], (uint8_t)(10 + k));
            }
            uint8_t payload[150];
            for (unsigned i = 0; i < 150; i++) payload[i] = (uint8_t)(k * 31 + i);
            const uint16_t type = (uint16_t)(2000 + (k + round) % TYPES);     /* rotate through 6 signatures */
            CHECK(canardBroadcast(&tx[k], SIG[type - 2000], type, &tids[k], 16, payload, 150
#if CANARD_ENABLE_CANFD
                                  , false          /* classic frames: 22 of them */
#endif
                                  ) > 1);
            nframes[k] = 0;
            for (CanardCANFrame* f = canardPeekTxQueue(&tx[k]); f != NULL; f = canardPeekTxQueue(&tx[k])) {
                /* the peek cache: a second peek without a pop is the same frame, unchanged */
                CanardCANFrame* again = canardPeekTxQueue(&tx[k]);
                CHECK(again == f && memcmp(again, f, sizeof *f) == 0);
                frames[k][nframes[k]++] = *f;
                canardPopTxQueue(&tx[k]);
            }
            CHECK(nframes[k] == 22);
        }
        /* All six transfers interleaved: the receiver reassembles them concurrently. */
        for (unsigned i = 0; i < 22; i++) {
            for (unsigned k = 0; k < SENDERS; k++) {
                CHECK(canardHandleRxFrame(&rx, &frames[k][i], now += 50) == CANARD_OK);
            }
        }
        for (unsigned k = 0; k < SENDERS; k++) CHECK(got[k] == round + 1);
    }
    CHECK(bad == 0);
    const CanardPoolAllocatorStatistics st = canardGetPoolAllocatorStatistics(&rx);
    printf("peak %u of %u blocks with %d concurrent 150-byte transfers\n", st.peak_usage_blocks, st.capacity_blocks, SENDERS);
    /* After the transfer ID timeout the idle sessions give everything back. */
    canardCleanupStaleTransfers(&rx, now + 3000000);
    CHECK(canardGetPoolAllocatorStatistics(&rx).current_usage_blocks == 0);
    printf("shim scenarios passed\n");
    return 0;
}
