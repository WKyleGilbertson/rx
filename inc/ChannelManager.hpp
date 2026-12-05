#pragma once
#include <array>
#include <vector>
#include <set>
#include <map>
#include <mutex>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <functional>
#include <string>
#include "tracking_ipc.h"
#include "NavDecoder.h"
#include "WaasDecoder.hpp"
#include "PvtSolver.hpp"
#include "ConstellationManager.hpp"

struct ChannelUiSnapshot {
    int ch_idx = 0;
    uint8_t prn = 0;
    std::string state_str = "IDLE  ";
    float cn0 = 0.0f;
    float pli = 0.0f;
    float doppler = 0.0f;
    double code_phase = 0.0;
    int32_t i_prompt = 0;
    int32_t q_prompt = 0;
    float smooth_mag = 0.0f;
    float smooth_angle_deg = 0.0f;
    std::string sf_str = "---";
    int parity_pass = 0;
    int parity_fail = 0;
    bool eph_locked = false;
    bool bit_synced = false;
};

class ChannelManager {
public:
    ChannelManager();
    ~ChannelManager();

    void sync_on_startup(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE> *rb,
                         TrackingEpochSnapshot &latest_snap);

    void process_1ms_epoch(const TrackingEpochSnapshot &s,
                           std::function<void(const std::string &)> debug_log_cb);

    std::array<ChannelUiSnapshot, NUM_CHANNELS> update_and_get_ui(
        const TrackingEpochSnapshot &snap,
        const std::set<uint8_t> &masked_prns,
        std::map<uint8_t, std::chrono::steady_clock::time_point> &prn_cooldowns,
        ipc_queue_t *cmd_queue,
        int &active_count,
        int &free_channel,
        uint32_t &latest_gps_week,
        std::function<void(const std::string &)> ui_log_cb,
        std::function<void(const std::string &)> debug_log_cb);

    std::vector<SatObservation> collect_pvt_observations(
        const TrackingEpochSnapshot &snap,
        std::function<void(const std::string &)> debug_log_cb);

    using RawNavFrameCb = std::function<void(uint8_t prn, uint8_t frame_len, double rx_tow_sec, const uint8_t* data)>;
    void set_raw_nav_frame_callback(RawNavFrameCb cb) { raw_nav_cb_ = std::move(cb); }

    void soft_resync_all();

private:
    void soft_resync_channel_locked(int c);
    void reset_channel_locked(int c, uint8_t old_prn);

    std::mutex mtx_;
    uint8_t last_prn_[NUM_CHANNELS] = {0};
    uint32_t last_assign_seq_[NUM_CHANNELS] = {0};
    uint64_t first_seen_tracked_ms_[NUM_CHANNELS] = {0};
    float ema_doppler_[NUM_CHANNELS] = {0.0f};
    float chan_pli_[NUM_CHANNELS] = {0.0f};
    int chan_fault_count_[NUM_CHANNELS] = {0};
    bool eph_logged_[NUM_CHANNELS] = {false};
    bool eviction_pending_[NUM_CHANNELS] = {false};

    double last_seen_bit_tx_[NUM_CHANNELS] = {0.0};
    int stale_decoder_count_[NUM_CHANNELS] = {0};

    NavDecoder *decoders_[NUM_CHANNELS] = {nullptr};
    WaasDecoder *waas_decoders_[NUM_CHANNELS] = {nullptr};
    int bit_sync_hist_[NUM_CHANNELS][20] = {{0}};
    int bit_sync_idx_[NUM_CHANNELS] = {0};
    int bit_epochs_[NUM_CHANNELS] = {0};
    int ms_in_current_bit_[NUM_CHANNELS] = {0};
    int pending_rollover_[NUM_CHANNELS] = {0};
    bool bit_sync_done_[NUM_CHANNELS] = {false};
    int bit_boundary_offset_[NUM_CHANNELS] = {0};
    int32_t bit_accumulator_[NUM_CHANNELS] = {0};
    int32_t prev_ip_[NUM_CHANNELS] = {0};
    uint16_t prev_epoch_idx_[NUM_CHANNELS] = {0};
    bool has_prev_epoch_[NUM_CHANNELS] = {false};
    uint64_t prev_sys_epoch_ms_ = 0;
    int sbas_sym_count_[NUM_CHANNELS] = {0};

    float ema_i_[NUM_CHANNELS] = {0.0f};
    float ema_q_[NUM_CHANNELS] = {0.0f};
    float ema_cn0_[NUM_CHANNELS] = {0.0f};
    double smooth_code_phase_[NUM_CHANNELS] = {0.0};
    double hatch_sub_ms_[NUM_CHANNELS] = {0.0};
    int hatch_count_[NUM_CHANNELS] = {0};
    double adr_cycles_[NUM_CHANNELS] = {0.0};
    uint32_t adr_lock_ms_[NUM_CHANNELS] = {0};
    bool adr_valid_[NUM_CHANNELS] = {false};
    bool adr_cycle_slip_[NUM_CHANNELS] = {false};
    int ui_update_counter_[NUM_CHANNELS] = {0};
    float display_mag_[NUM_CHANNELS] = {0.0f};
    float display_angle_[NUM_CHANNELS] = {0.0f};
    RawNavFrameCb raw_nav_cb_;
};