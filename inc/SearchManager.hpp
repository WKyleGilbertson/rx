#pragma once
#include <vector>
#include <set>
#include <map>
#include <string>
#include <chrono>
#include <mutex>
#include <atomic>
#include <functional>
#include "NavTypes.hpp"
#include "AcqEng.h"
#include "PvtSolver.hpp"
#include "ConstellationManager.hpp"
#include "tracking_ipc.h"

class SearchManager {
public:
    static constexpr int SCAN_INTERVAL_SEC = 120;
    static constexpr double L1_WAVELENGTH_M = 299792458.0 / 1575420000.0; // ~0.19029367 m

    SearchManager();

    void set_receiver_state(const PvtSolution& pvt, const std::set<uint8_t>& tracked_prns = {});

    static bool predict_az_el_doppler(uint8_t prn, double eval_tow, const PvtSolution& rx_pvt,
                                      double& az_deg, double& el_deg, double& doppler_hz, bool& from_eph);

    void update_paradigm(bool has_almanac_or_fix,
                         std::function<void(const std::string&)> ui_log_cb,
                         std::function<void(const std::string&)> debug_log_cb);

    void trigger_open_sky_scan(std::function<void(const std::string&)> ui_log_cb,
                               std::function<void(const std::string&)> debug_log_cb);

    void manage_channel_handoffs(const TrackingEpochSnapshot& snap,
                                 int active_channels,
                                 int free_channel,
                                 ipc_queue_t* cmd_queue,
                                 std::function<void(const std::string&)> ui_log_cb);

    void set_waas_mode(WaasMode mode) { waas_mode_.store(mode); }
    WaasMode get_waas_mode() const { return waas_mode_.load(); }

    void set_prn_cooldown(uint8_t prn);
    bool is_prn_masked(uint8_t prn) const;
    const std::set<uint8_t>& get_masked_prns() const { return masked_prns_; }
    std::map<uint8_t, std::chrono::steady_clock::time_point>& get_cooldowns() { return prn_cooldowns_; }
    std::mutex& get_cooldown_mutex() { return cooldown_mtx_; }

    static std::mutex& get_hw_mutex();

    void cycle_search_ms();
    int get_search_ms() const { return search_ms_; }

    std::vector<SeedTarget> get_targets();
    size_t get_target_count();

    SearchParadigm get_paradigm() const { return paradigm_; }
    bool is_scanning() const { return scan_in_progress_.load(); }

private:
    static double resolve_eval_tow(const PvtSolution& pvt);

    void evict_degraded_channels(const TrackingEpochSnapshot& snap,
                                 ipc_queue_t* cmd_queue,
                                 std::function<void(const std::string&)> ui_log_cb);

    std::mutex mtx_;
    std::vector<SeedTarget> targets_;
    std::set<uint8_t> tracked_prns_;
    PvtSolution rx_pvt_{};
    bool has_rx_pos_ = false;
    SearchParadigm paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
    std::chrono::steady_clock::time_point last_scan_time_;
    std::atomic<bool> scan_in_progress_{false};
    int search_ms_ = 3;

    std::atomic<WaasMode> waas_mode_{WaasMode::BETA0};
    std::atomic<bool> handoff_in_progress_{false};
    std::chrono::steady_clock::time_point ch_assign_holdoff_[NUM_CHANNELS]{};
    std::mutex cooldown_mtx_;
    std::set<uint8_t> masked_prns_;
    std::map<uint8_t, std::chrono::steady_clock::time_point> prn_cooldowns_;
    AcquisitionEngine handoff_acq_eng_;
};
