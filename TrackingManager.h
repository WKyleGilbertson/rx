#pragma once
#include <array>
#include <atomic>
#include <thread>
#include "spc.h"
#include "TrkChan.h"
#include "tracking_ipc.h"

enum class ChannelMode : uint8_t {
    DISABLED = 0,
    INITIALIZING,
    TRACKING
};

struct ActiveChannelConfig {
    ChannelMode mode = ChannelMode::DISABLED;
    uint8_t     prn = 0;
    ChannelTracker* tracker = nullptr;
    int         pipeline_flush_count = 0;
};

class TrackingManager {
public:
    TrackingManager(const char* spc_device = "/dev/spc");
    ~TrackingManager();

    bool start();
    void stop();

    // Channel Seed & Assignment API
    void assign_channel(uint8_t ch_idx, uint8_t prn, double est_doppler_hz, uint16_t chip_phase);
    void release_channel(uint8_t ch_idx);

    // Lockless reader interface for Nav / UI
    bool pop_snapshot(TrackingEpochSnapshot &out);

private:
    void daemon_loop();

    int spc_fd_;
    std::atomic<bool> running_{false};
    std::thread worker_;

    std::array<ActiveChannelConfig, SPC_NUM_CHANNELS> channels_;
    SpscRingBuffer<TrackingEpochSnapshot, 64> ring_buffer_;
};