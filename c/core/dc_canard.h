/*
 * libcanard compatibility shim: libcanard's API (version 0.2, as ArduPilot uses it) on top of
 * the sfwa-dronecan transport.  MIT licence.
 * @implements REQ-CANARD-HLR-001, REQ-CANARD-HLR-002, REQ-CANARD-HLR-003, CON-CORE-001, CON-CORE-003
 *
 * Copied into dronecan.h when the build is generated with the shim; the generated canard.h
 * includes dronecan.h, so code written for libcanard compiles unchanged, as do libcanard's
 * C++ wrappers (canard/publisher.h and friends).  Differences from libcanard:
 *   - received payloads are contiguous: payload_head holds the whole transfer and
 *     payload_middle and payload_tail are NULL (canardDecodeScalar works either way);
 *   - the memory arena becomes a pool of blocks shared by the transmit queue, receive sessions
 *     and reassembly, as libcanard's is, plus one DC_CANARD_BUFFER_SIZE delivery buffer that a
 *     completed transfer is gathered into; pool statistics count those blocks;
 *   - reception follows chapter 4.1 (repeats of a single-frame transfer are dropped, redundant
 *     interfaces fail over), and saturation and TAO follow the spec as in the rest of the library.
 */
#if DC_FEATURE_CANARD_SHIM
#ifndef CANARD_H
#define CANARD_H

#ifdef __cplusplus
extern "C" {
#endif

#define CANARD_VERSION_MAJOR 0
#define CANARD_VERSION_MINOR 2

#ifndef CANARD_ENABLE_CANFD
#define CANARD_ENABLE_CANFD 0
#endif
#ifndef CANARD_MULTI_IFACE
#define CANARD_MULTI_IFACE 0
#endif
#ifndef CANARD_ENABLE_DEADLINE
#define CANARD_ENABLE_DEADLINE 0
#endif
#ifndef CANARD_ENABLE_TAO_OPTION
#if CANARD_ENABLE_CANFD
#define CANARD_ENABLE_TAO_OPTION 1
#else
#define CANARD_ENABLE_TAO_OPTION 0
#endif
#endif
#if CANARD_ENABLE_CANFD && !DC_FRAME_FD
#error "CANARD_ENABLE_CANFD needs a library generated with CAN FD frames (--frame fd or both)"
#endif

#ifdef __cplusplus
#define CANARD_STATIC_ASSERT(c, m) static_assert(c, m)
#else
#define CANARD_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif
#ifndef CANARD_ASSERT                /* libcanard's drivers use it */
#include <assert.h>
#define CANARD_ASSERT(x) assert(x)
#endif
#define CANARD_GLUE(a, b) CANARD_GLUE_IMPL_(a, b)
#define CANARD_GLUE_IMPL_(a, b) a##b

#define CANARD_OK 0
#define CANARD_ERROR_INVALID_ARGUMENT 2
#define CANARD_ERROR_OUT_OF_MEMORY 3
#define CANARD_ERROR_NODE_ID_NOT_SET 4
#define CANARD_ERROR_INTERNAL 9
#define CANARD_ERROR_RX_INCOMPATIBLE_PACKET 10
#define CANARD_ERROR_RX_WRONG_ADDRESS 11
#define CANARD_ERROR_RX_NOT_WANTED 12
#define CANARD_ERROR_RX_MISSED_START 13
#define CANARD_ERROR_RX_WRONG_TOGGLE 14
#define CANARD_ERROR_RX_UNEXPECTED_TID 15
#define CANARD_ERROR_RX_SHORT_FRAME 16
#define CANARD_ERROR_RX_BAD_CRC 17

#if CANARD_ENABLE_CANFD
#define CANARD_MEM_BLOCK_SIZE 128U
#else
#define CANARD_MEM_BLOCK_SIZE 32U
#endif
#define CANARD_CAN_FRAME_MAX_DATA_LEN 8U
#define CANARD_CANFD_FRAME_MAX_DATA_LEN 64U
#define CANARD_BROADCAST_NODE_ID 0
#define CANARD_MIN_NODE_ID 1
#define CANARD_MAX_NODE_ID 127
#define CANARD_RECOMMENDED_STALE_TRANSFER_CLEANUP_INTERVAL_USEC 1000000U
#define CANARD_TRANSFER_PRIORITY_HIGHEST 0
#define CANARD_TRANSFER_PRIORITY_HIGH 8
#define CANARD_TRANSFER_PRIORITY_MEDIUM 16
#define CANARD_TRANSFER_PRIORITY_LOW 24
#define CANARD_TRANSFER_PRIORITY_LOWEST 31
#define CANARD_CAN_EXT_ID_MASK 0x1FFFFFFFU
#define CANARD_CAN_STD_ID_MASK 0x000007FFU
#define CANARD_CAN_FRAME_EFF (1UL << 31U)
#define CANARD_CAN_FRAME_RTR (1UL << 30U)
#define CANARD_CAN_FRAME_ERR (1UL << 29U)
#define CANARD_TRANSFER_PAYLOAD_LEN_BITS 10U
#define CANARD_MAX_TRANSFER_PAYLOAD_LEN ((1U << CANARD_TRANSFER_PAYLOAD_LEN_BITS) - 1U)

typedef struct {
    uint32_t id;                     /* with CANARD_CAN_FRAME_EFF */
#if CANARD_ENABLE_DEADLINE
    uint64_t deadline_usec;
#endif
#if CANARD_ENABLE_CANFD
    uint8_t data[CANARD_CANFD_FRAME_MAX_DATA_LEN];
#else
    uint8_t data[CANARD_CAN_FRAME_MAX_DATA_LEN];
#endif
    uint8_t data_len;
    uint8_t iface_id;
#if CANARD_MULTI_IFACE
    uint8_t iface_mask;
#endif
#if CANARD_ENABLE_CANFD
    bool canfd;
#endif
} CanardCANFrame;

typedef enum {
    CanardTransferTypeResponse = 0,
    CanardTransferTypeRequest = 1,
    CanardTransferTypeBroadcast = 2
} CanardTransferType;

typedef enum { CanardResponse, CanardRequest } CanardRequestResponse;

typedef struct CanardInstance CanardInstance;
typedef struct CanardRxTransfer CanardRxTransfer;

typedef struct {
    CanardTransferType transfer_type;
    uint64_t data_type_signature;
    uint16_t data_type_id;
    uint8_t* inout_transfer_id;
    uint8_t priority;
    const uint8_t* payload;
    uint16_t payload_len;
#if CANARD_ENABLE_CANFD
    bool canfd;
#endif
#if CANARD_ENABLE_DEADLINE
    uint64_t deadline_usec;
#endif
#if CANARD_MULTI_IFACE
    uint8_t iface_mask;
#endif
#if CANARD_ENABLE_TAO_OPTION
    bool tao;
#endif
} CanardTxTransfer;

typedef bool (*CanardShouldAcceptTransfer)(const CanardInstance* ins, uint64_t* out_data_type_signature,
                                           uint16_t data_type_id, CanardTransferType transfer_type,
                                           uint8_t source_node_id);
typedef void (*CanardOnTransferReception)(CanardInstance* ins, CanardRxTransfer* transfer);

typedef struct {
    uint16_t capacity_blocks;
    uint16_t current_usage_blocks;
    uint16_t peak_usage_blocks;
} CanardPoolAllocatorStatistics;

#ifndef DC_CANARD_SEED_CACHE
#define DC_CANARD_SEED_CACHE 4U          /* recent signature -> CRC seed pairs */
#endif

typedef struct CanardBufferBlock {
    struct CanardBufferBlock* next;
    uint8_t data[1];
} CanardBufferBlock;

struct CanardInstance {
    union {                          /* first, so the transport's callbacks find the instance */
        dc_node_t node;
        uint8_t node_id;             /* libcanard's field, which some code reads directly */
    };
    CanardShouldAcceptTransfer should_accept;
    CanardOnTransferReception on_reception;
    void* user_reference;
    CanardCANFrame tx_frame;         /* what canardPeekTxQueue returns */
    uint16_t tx_seq_seen;            /* the queue's change counter when tx_frame was filled */
    bool tx_frame_valid;
    uint8_t seed_next;
    struct { uint64_t signature; uint16_t seed; bool used; } seed_cache[DC_CANARD_SEED_CACHE];
#if CANARD_ENABLE_TAO_OPTION
    bool tao_disabled;
#endif
};

struct CanardRxTransfer {
    uint64_t timestamp_usec;
    const uint8_t* payload_head;     /* the whole payload, contiguous */
    CanardBufferBlock* payload_middle;   /* always NULL */
    const uint8_t* payload_tail;     /* always NULL */
    uint16_t payload_len;
    uint16_t data_type_id;
    uint8_t transfer_type;
    uint8_t transfer_id;
    uint8_t priority;
    uint8_t source_node_id;
#if CANARD_ENABLE_TAO_OPTION
    bool tao;
#endif
#if CANARD_ENABLE_CANFD
    bool canfd;
#endif
};

void canardInit(CanardInstance* out_ins, void* mem_arena, size_t mem_arena_size,
                CanardOnTransferReception on_reception, CanardShouldAcceptTransfer should_accept,
                void* user_reference);
void* canardGetUserReference(const CanardInstance* ins);
void canardSetLocalNodeID(CanardInstance* ins, uint8_t self_node_id);
uint8_t canardGetLocalNodeID(const CanardInstance* ins);
void canardForgetLocalNodeID(CanardInstance* ins);
void canardInitTxTransfer(CanardTxTransfer* transfer);
int16_t canardBroadcastObj(CanardInstance* ins, CanardTxTransfer* transfer);
int16_t canardBroadcast(CanardInstance* ins, uint64_t data_type_signature, uint16_t data_type_id,
                        uint8_t* inout_transfer_id, uint8_t priority, const void* payload, uint16_t payload_len
#if CANARD_ENABLE_DEADLINE
                        , uint64_t tx_deadline
#endif
#if CANARD_MULTI_IFACE
                        , uint8_t iface_mask
#endif
#if CANARD_ENABLE_CANFD
                        , bool canfd
#endif
                        );
int16_t canardRequestOrRespondObj(CanardInstance* ins, uint8_t destination_node_id, CanardTxTransfer* transfer);
int16_t canardRequestOrRespond(CanardInstance* ins, uint8_t destination_node_id, uint64_t data_type_signature,
                               uint8_t data_type_id, uint8_t* inout_transfer_id, uint8_t priority,
                               CanardRequestResponse kind, const void* payload, uint16_t payload_len
#if CANARD_ENABLE_DEADLINE
                               , uint64_t tx_deadline
#endif
#if CANARD_MULTI_IFACE
                               , uint8_t iface_mask
#endif
#if CANARD_ENABLE_CANFD
                               , bool canfd
#endif
                               );
CanardCANFrame* canardPeekTxQueue(const CanardInstance* ins);
#if CANARD_ENABLE_DEADLINE
uint64_t canardPeekTxQueueDeadline(const CanardInstance* ins);
#endif
void canardPopTxQueue(CanardInstance* ins);
int16_t canardHandleRxFrame(CanardInstance* ins, const CanardCANFrame* frame, uint64_t timestamp_usec);
void canardCleanupStaleTransfers(CanardInstance* ins, uint64_t current_time_usec);
int16_t canardDecodeScalar(const CanardRxTransfer* transfer, uint32_t bit_offset, uint8_t bit_length,
                           bool value_is_signed, void* out_value);
void canardEncodeScalar(void* destination, uint32_t bit_offset, uint8_t bit_length, const void* value);
void canardReleaseRxTransferPayload(CanardInstance* ins, CanardRxTransfer* transfer);
CanardPoolAllocatorStatistics canardGetPoolAllocatorStatistics(CanardInstance* ins);
uint16_t canardConvertNativeFloatToFloat16(float value);
float canardConvertFloat16ToNativeFloat(uint16_t value);
uint16_t extractDataType(uint32_t id);
CanardTransferType extractTransferType(uint32_t id);

#ifdef __cplusplus
}
#endif

#endif /* CANARD_H */
#endif /* DC_FEATURE_CANARD_SHIM */
