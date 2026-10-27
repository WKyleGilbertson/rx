#pragma once
#include <vector>
#include <set>
#include <string>
#include <chrono>
#include <mutex>
#include <atomic>
#include <functional>
#include "NavTypes.hpp"
#include "AcqEng.h"
#include "PvtSolver.hpp"
#include "ConstellationManager.hpp"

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

    static std::mutex& get_hw_mutex();

    void cycle_search_ms();
    int get_search_ms() const { return search_ms_; }

    std::vector<SeedTarget> get_targets();
    size_t get_target_count();

    SearchParadigm get_paradigm() const { return paradigm_; }
    bool is_scanning() const { return scan_in_progress_.load(); }

private:
    std::mutex mtx_;
    std::vector<SeedTarget> targets_;
    std::set<uint8_t> tracked_prns_;
    PvtSolution rx_pvt_{};
    bool has_rx_pos_ = false;
    SearchParadigm paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
    std::chrono::steady_clock::time_point last_scan_time_;
    std::atomic<bool> scan_in_progress_{false};
    int search_ms_ = 3;
};