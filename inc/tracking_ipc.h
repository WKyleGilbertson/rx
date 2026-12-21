#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
#include <atomic>
#include <array>

constexpr uint8_t  NUM_CHANNELS     = 8;
constexpr uint32_t RING_BUFFER_SIZE = 1024;
constexpr uint32_t CMD_RING_SIZE    = 32;

enum class TrackingState : uint8_t {
    IDLE = 0,
    SEARCHING,
    PULL_IN,
    WIDE_TRACKING,
    NARROW_TRACKING,
    LOSS_OF_LOCK
};

enum class IpcStatus : uint8_t {
    IPC_OK = 0,
    IPC_TIMEOUT,
    IPC_ERROR
};
#else
#include <stdatomic.h>

#define NUM_CHANNELS     8
#define RING_BUFFER_SIZE 1024
#define CMD_RING_SIZE    32

typedef enum {
    TRACKING_STATE_IDLE = 0,
    TRACKING_STATE_SEARCHING,
    TRACKING_STATE_PULL_IN,
    TRACKING_STATE_WIDE_TRACKING,
    TRACKING_STATE_NARROW_TRACKING,
    LOSS_OF_LOCK
} tracking_state_t;

typedef enum {
    IPC_OK = 0,
    IPC_TIMEOUT,
    IPC_ERROR
} ipc_status_t;

#define TrackingState uint8_t
#define IpcStatus int
#endif

// ============================================================================
// COMMON IPC COMMAND STRUCT
// ============================================================================

#define CH_CTRL_FLAG_SET_SPACING   (1U << 0)
#define CH_CTRL_FLAG_SET_MAX_NMS   (1U << 1)
#define CH_CTRL_FLAG_RECONFIG_ONLY (1U << 2)

struct ChannelControlCommand {
    uint8_t  channel_idx;
    uint8_t  target_prn;
    bool     enable;
    double   seed_doppler_hz;
    double   seed_code_phase_chips;
    bool     force_reacquire;
    uint8_t  correlator_spacing; /* 1..8 clocks (0 = daemon default unless FLAG_SET_SPACING) */
    uint8_t  max_pdi_nms;        /* 0=1ms, 1=2ms, 2=5ms, 3=10ms (FLAG_SET_MAX_NMS for explicit 0) */
    uint8_t  cmd_flags;          /* CH_CTRL_FLAG_* bitmask */
    uint8_t  reserved;
};

// ============================================================================
// 1. FAST PATH: Lockless Telemetry (Tracking Daemon -> Nav Shell)
// ============================================================================

struct ChannelObservables {
    uint8_t       prn;
#ifdef __cplusplus
    TrackingState state;
#else
    uint8_t       state;
#endif
    uint8_t       spacing;       /* Active E-L half-spacing in clocks (1..8, 0=legacy/idle) */
    uint8_t       nms;           /* Active coherent PDI selector (0=1ms, 1=2ms, 2=5ms, 3=10ms) */

    int32_t       i_prompt;
    int32_t       q_prompt;
    int32_t       i_early;
    int32_t       q_early;
    int32_t       i_late;
    int32_t       q_late;
    int32_t       i_noise;
    int32_t       q_noise;

    uint32_t      carrier_phase;
    uint16_t      epoch_idx;
    uint8_t       epoch_cnt;
    uint8_t       data_ready;    /* 1 = Coherent PDI complete on this 1 ms snapshot */

    float         c_n0_db_hz;
    float         pli;
    float         doppler_hz;
    uint32_t      tracked_ms;
    uint32_t      assign_seq;
    uint32_t      carr_dphase;
    uint32_t      code_dphase;
};

struct TrackingEpochSnapshot {
    uint64_t           epoch_counter_ms;
    uint32_t           raw_timestamp;
#ifdef __cplusplus
    std::array<ChannelObservables, NUM_CHANNELS> channels;
#else
    struct ChannelObservables channels[NUM_CHANNELS];
#endif
};

#ifdef __cplusplus
static_assert(sizeof(ChannelControlCommand) == 32U, "ChannelControlCommand ABI size must remain 32 B");
static_assert(sizeof(ChannelObservables) == 72U, "ChannelObservables ABI size must remain 72 B");
static_assert(sizeof(TrackingEpochSnapshot) == 592U, "TrackingEpochSnapshot ABI size must remain 592 B");

// DO-178C Verifiable Single-Producer Single-Consumer Ring Buffer
template<typename T, size_t Capacity>
class SpscRingBuffer {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of 2");
public:
    SpscRingBuffer() : head_(0), tail_(0) {}

    void init() {
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    bool push(const T& item) {
        const size_t current_head = head_.load(std::memory_order_relaxed);
        if ((current_head - tail_.load(std::memory_order_acquire)) == Capacity) {
            return false;
        }
        buffer_[current_head & (Capacity - 1)] = item;
        head_.store(current_head + 1, std::memory_order_release);
        return true;
    }

    bool pop(T& item) {
        const size_t current_tail = tail_.load(std::memory_order_relaxed);
        if (current_tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        item = buffer_[current_tail & (Capacity - 1)];
        tail_.store(current_tail + 1, std::memory_order_release);
        return true;
    }

private:
    std::array<T, Capacity> buffer_;
    alignas(64) std::atomic<size_t> head_;
    alignas(64) std::atomic<size_t> tail_;
};

using c_spsc_ring_buffer_t = SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>;
using c_spsc_cmd_ring_t    = SpscRingBuffer<ChannelControlCommand, CMD_RING_SIZE>;

#else
_Static_assert(sizeof(struct ChannelControlCommand) == 32U, "ChannelControlCommand ABI size must remain 32 B");
_Static_assert(sizeof(struct ChannelObservables) == 72U, "ChannelObservables ABI size must remain 72 B");
_Static_assert(sizeof(struct TrackingEpochSnapshot) == 592U, "TrackingEpochSnapshot ABI size must remain 592 B");

// Pure C11 Lockless SPSC Telemetry & Command Rings (100% OS-Agnostic)
typedef struct {
    struct TrackingEpochSnapshot buffer[RING_BUFFER_SIZE];
    _Alignas(64) _Atomic size_t head;
    _Alignas(64) _Atomic size_t tail;
} c_spsc_ring_buffer_t;

typedef struct {
    struct ChannelControlCommand buffer[CMD_RING_SIZE];
    _Alignas(64) _Atomic size_t head;
    _Alignas(64) _Atomic size_t tail;
} c_spsc_cmd_ring_t;

static inline bool c_spsc_push(c_spsc_ring_buffer_t *rb, const struct TrackingEpochSnapshot *item) {
    size_t current_head = atomic_load_explicit(&rb->head, memory_order_relaxed);
    size_t current_tail = atomic_load_explicit(&rb->tail, memory_order_acquire);
    if ((current_head - current_tail) == RING_BUFFER_SIZE) {
        return false;
    }
    rb->buffer[current_head & (RING_BUFFER_SIZE - 1)] = *item;
    atomic_store_explicit(&rb->head, current_head + 1, memory_order_release);
    return true;
}

static inline bool c_spsc_cmd_push(c_spsc_cmd_ring_t *rb, const struct ChannelControlCommand *cmd) {
    size_t current_head = atomic_load_explicit(&rb->head, memory_order_relaxed);
    size_t current_tail = atomic_load_explicit(&rb->tail, memory_order_acquire);
    if ((current_head - current_tail) == CMD_RING_SIZE) {
        return false;
    }
    rb->buffer[current_head & (CMD_RING_SIZE - 1)] = *cmd;
    atomic_store_explicit(&rb->head, current_head + 1, memory_order_release);
    return true;
}

static inline bool c_spsc_cmd_pop(c_spsc_cmd_ring_t *rb, struct ChannelControlCommand *cmd) {
    size_t current_tail = atomic_load_explicit(&rb->tail, memory_order_relaxed);
    size_t current_head = atomic_load_explicit(&rb->head, memory_order_acquire);
    if (current_tail == current_head) {
        return false;
    }
    *cmd = rb->buffer[current_tail & (CMD_RING_SIZE - 1)];
    atomic_store_explicit(&rb->tail, current_tail + 1, memory_order_release);
    return true;
}
#endif

// ============================================================================
// 2. UNIFIED SHARED MEMORY BLOCK (Telemetry + Command Rings in 1 SHM Segment)
// ============================================================================

typedef struct {
    c_spsc_ring_buffer_t telemetry;
    c_spsc_cmd_ring_t    cmd_ring;
    char                 trkd_git_ci[48];
    char                 trkd_build_date[20];
} l1if_shm_block_t;

// Alias ipc_queue_t to c_spsc_cmd_ring_t so existing C/C++ callers work unchanged
typedef c_spsc_cmd_ring_t ipc_queue_t;

static inline IpcStatus ipc_queue_send(ipc_queue_t *q, const void *msg, uint32_t timeout_ms) {
    (void)timeout_ms;
#ifdef __cplusplus
    if (!q || !msg) return IpcStatus::IPC_ERROR;
    return q->push(*static_cast<const ChannelControlCommand*>(msg))
               ? IpcStatus::IPC_OK : IpcStatus::IPC_TIMEOUT;
#else
    if (!q || !msg) return IPC_ERROR;
    return c_spsc_cmd_push(q, (const struct ChannelControlCommand *)msg)
               ? IPC_OK : IPC_TIMEOUT;
#endif
}

static inline IpcStatus ipc_queue_recv(ipc_queue_t *q, void *msg, uint32_t timeout_ms) {
    (void)timeout_ms;
#ifdef __cplusplus
    if (!q || !msg) return IpcStatus::IPC_ERROR;
    return q->pop(*static_cast<ChannelControlCommand*>(msg))
               ? IpcStatus::IPC_OK : IpcStatus::IPC_TIMEOUT;
#else
    if (!q || !msg) return IPC_ERROR;
    return c_spsc_cmd_pop(q, (struct ChannelControlCommand *)msg)
               ? IPC_OK : IPC_TIMEOUT;
#endif
}
