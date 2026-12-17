#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "l1if_hal.h"
#include "tracking_ipc.h"
#include "NavTypes.hpp"
#include "NavPvtLoop.hpp"
#include "NavReplay.hpp"
#include "PvtSolver.hpp"
#include "SearchManager.hpp"
#include "ChannelManager.hpp"
#include "NetworkInterface.hpp"
#include "BinaryLogger.hpp"

class NavEngine {
public:
    NavEngine() = default;
    ~NavEngine();

    bool init(std::function<void(const std::string&)> ui_log_cb,
              std::function<void(const std::string&)> debug_log_cb);
    bool init_replay(std::function<void(const std::string&)> ui_log_cb,
                     std::function<void(const std::string&)> debug_log_cb);
    int replay_file(const std::string& path, NavReplayStats* out_stats = nullptr);
    void shutdown();

    // Runs one 50 Hz executive tick (NTRIP, C2, 1 kHz ring drain, 5 Hz PVT, handoffs).
    // Returns true if new tracking telemetry was processed.
    bool step();

    // Control actions (invoked by UI keys or C2)
    void trigger_scan();
    void cycle_search_ms();
    bool toggle_raw_stream();
    void trigger_csv_dump();
    void purge_level(int level); // 1=WARM, 2=MILD, 3=COLD
    void set_bin_log_enabled(bool en);
    bool is_bin_log_enabled() const { return bin_log_.is_open(); }
    void set_debug_log_toggle_cb(std::function<void(bool)> cb) { dbg_log_toggle_cb_ = std::move(cb); }

    // Read-only state for UI / telemetry consumers
    const TrackingEpochSnapshot& snapshot() const { return snap_; }
    const std::array<ChannelUiSnapshot, NUM_CHANNELS>& ui_channels() const { return ui_chans_; }
    const PvtSolution& last_pvt() const { return last_pvt_; }
    StartMode start_mode() const { return start_mode_; }
    uint32_t latest_gps_week() const { return latest_gps_week_; }
    SearchParadigm paradigm() const { return search_mgr_.get_paradigm(); }
    bool is_scanning() const { return search_mgr_.is_scanning(); }
    int search_ms() const { return search_mgr_.get_search_ms(); }
    std::vector<SeedTarget> targets() { return search_mgr_.get_targets(); }

private:
    void process_5hz_pvt(const std::vector<SatObservation>& pvt_obs,
                         uint64_t latched_epoch_ms,
                         int active_channels);
    std::string format_stack_revisions() const;
    std::string handle_c2_command(const std::string& cmd);
    void publish_sensor_status(int active_channels);
    void emit_debug_msg(uint8_t level, uint8_t subsys, const std::string& msg);
    void broadcast_sky_map();

    int spc_fd_ = -1;
    int shm_fd_ = -1;
    l1if_shm_block_t* shm_block_ = nullptr;
    SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>* ring_buffer_ = nullptr;
    ipc_queue_t* cmd_queue_ = nullptr;

    SearchManager search_mgr_;
    ChannelManager chan_mgr_;
    NetworkInterface net_if_;
    BinaryLogger bin_log_;
    uint32_t ui_bcast_div_ = 0;
    uint64_t last_status_sec_ = 0;

    TrackingEpochSnapshot snap_{};
    std::array<ChannelUiSnapshot, NUM_CHANNELS> ui_chans_{};
    StartMode start_mode_ = StartMode::COLD;
    uint32_t latest_gps_week_ = 0;
    PvtSolution last_pvt_{};
    uint64_t target_epoch_mod200_ = 0;
    uint64_t pvt_fix_counter_ = 0;
    int consecutive_pvt_rejections_ = 0;
    LpvHysteresisFilter lpv_hyst_{};
    hal_pps_discipliner_t pps_disc_{};

    bool bin_log_enabled_ = false;
    bool replay_mode_ = false;
    std::function<void(const std::string&)> ui_log_cb_;
    std::function<void(const std::string&)> debug_log_cb_;
    std::function<void(bool)> dbg_log_toggle_cb_;
};
