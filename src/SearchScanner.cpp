#include "SearchManager.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <pthread.h>
#include <thread>

void SearchManager::trigger_open_sky_scan(std::function<void(const std::string&)> ui_log_cb,
                                          std::function<void(const std::string&)> debug_log_cb) {
    if (scan_in_progress_.load()) return;
    scan_in_progress_.store(true);

    bool use_targeted = (paradigm_ == SearchParadigm::ALMANAC_TARGETED && has_rx_pos_);
    std::string scan_title = use_targeted ? "Almanac-Targeted Scan" : "Open-Sky Scan";
    ui_log_cb("[*] Starting Native C++ " + scan_title + " (" + std::to_string(search_ms_) + " ms window)...");
    debug_log_cb("[*] Starting Native C++ " + scan_title + " (" + std::to_string(search_ms_) + " ms window)...");

    std::thread([this, ui_log_cb, debug_log_cb, use_targeted]() {
        pthread_setname_np(pthread_self(), "PCS");

        AcquisitionEngine acq_eng;
        std::vector<ComplexSample> baseband;
        {
            std::lock_guard<std::mutex> hw_lock(get_hw_mutex());
            baseband = acq_eng.capture_baseband(search_ms_);
        }

        if (baseband.empty()) {
            ui_log_cb("[-] Native Scan failed: Baseband capture returned empty buffer");
            debug_log_cb("[-] Native Scan failed: Baseband capture returned empty buffer");
            last_scan_time_ = std::chrono::steady_clock::now();
            scan_in_progress_.store(false);
            return;
        }

        const char* tbl_hdr = "PRN | Dop(Hz) | Bin  | Idx   | Phase   | Code NCO    | Chip | SNR";
        const char* tbl_div = "----+---------+------+-------+---------+-------------+------+------";
        ui_log_cb(tbl_hdr);
        ui_log_cb(tbl_div);
        debug_log_cb(tbl_hdr);
        debug_log_cb(tbl_div);

        PvtSolution local_pvt;
        std::set<uint8_t> currently_tracked;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            local_pvt = rx_pvt_;
            currently_tracked = tracked_prns_;
            targets_.erase(
                std::remove_if(targets_.begin(), targets_.end(),
                               [&currently_tracked](const SeedTarget& st) {
                                   return currently_tracked.count(st.prn) == 0;
                               }),
                targets_.end());
        }

        int leap_secs = 18;
        auto utc = ConstellationManager::getInstance().getUtc();
        if (utc.isValid) leap_secs = utc.dt_ls;
        double eval_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + leap_secs, 604800.0);

        int valid_count = 0;

        struct ScanCandidate {
            int prn;
            int min_b;
            int max_b;
            double score;
        };
        std::vector<ScanCandidate> scan_list;
        double scan_tcxo_hz = local_pvt.clock_drift_ppb * 1.57542;

        for (int prn = 1; prn <= 32; ++prn) {
            if (currently_tracked.count((uint8_t)prn)) continue;

            int min_b = -20, max_b = 20;
            double score = 90.0;
            if (use_targeted) {
                double az = 0.0, pred_el = 0.0, pred_dop = 0.0;
                bool from_eph = false;
                if (predict_az_el_doppler((uint8_t)prn, eval_tow, local_pvt, az, pred_el, pred_dop, from_eph)) {
                    if (pred_el < 5.0) continue;
                    double radial_dop = pred_dop + scan_tcxo_hz;
                    score = pred_el + ((radial_dop > 150.0) ? 18.0 : 0.0);
                    int center_bin = (int)std::round(pred_dop / 500.0);
                    int half_span = (local_pvt.valid && local_pvt.rx_tow_sec > 0.0) ? 0 : 1;
                    min_b = std::max(-20, center_bin - half_span);
                    max_b = std::min( 20, center_bin + half_span);
                }
            }
            scan_list.push_back({prn, min_b, max_b, score});
        }

        if (use_targeted) {
            std::sort(scan_list.begin(), scan_list.end(), [](const ScanCandidate& a, const ScanCandidate& b) {
                return a.score > b.score;
            });
        }

        if (waas_mode_.load() != WaasMode::OFF) {
            for (int w_prn : {131, 133, 135, 138}) {
                if (!currently_tracked.count((uint8_t)w_prn)) {
                    scan_list.push_back({w_prn, -3, 3, 45.0});
                }
            }
        }

        for (const auto& item : scan_list) {
            int prn = item.prn;
            AcquisitionResult res;
            {
                std::lock_guard<std::mutex> hw_lock(get_hw_mutex());
                res = acq_eng.acquire_target(prn, item.min_b, item.max_b, baseband, search_ms_);
            }

            if (res.found && res.snr > 11.2f) {
                valid_count++;
                int bin = (int)std::round(res.doppler_hz / 500.0);
                double phase = (double)res.sample_idx / L1IF_SAMPLES_PER_CHIP_D;

                {
                    std::lock_guard<std::mutex> lk(mtx_);
                    SeedTarget nt{};
                    nt.prn = (uint8_t)prn;
                    nt.doppler_hz = res.doppler_hz;
                    nt.chip_phase = res.code_phase;
                    nt.snr = res.snr;

                    auto it = std::find_if(targets_.begin(), targets_.end(), [prn](const SeedTarget& existing) {
                        return existing.prn == (uint8_t)prn;
                    });
                    if (it != targets_.end()) {
                        *it = nt;
                    } else {
                        targets_.push_back(nt);
                    }
                    std::sort(targets_.begin(), targets_.end(), [](const SeedTarget& a, const SeedTarget& b) {
                        return a.snr > b.snr;
                    });
                }

                char line_buf[128];
                std::snprintf(line_buf, sizeof(line_buf), "%3d | %+7.1f | %4d | %5d | %7.2f | %11.2f | %4d | %5.2f",
                              prn, res.doppler_hz, bin, res.sample_idx, phase, res.code_nco, res.optimal_chip, res.snr);

                ui_log_cb(std::string(line_buf));
                debug_log_cb(std::string(line_buf));
            }
        }

        ui_log_cb(tbl_div);
        debug_log_cb(tbl_div);

        if (valid_count > 0) {
            std::string ok_msg = "[+] Native Scan Complete. Streamed " + std::to_string(valid_count) + " high-SNR targets.";
            ui_log_cb(ok_msg);
            debug_log_cb(ok_msg);
        } else {
            std::string fail_msg = "[-] Native Scan produced no new valid targets.";
            ui_log_cb(fail_msg);
            debug_log_cb(fail_msg);
        }

        last_scan_time_ = std::chrono::steady_clock::now();
        scan_in_progress_.store(false);
    }).detach();
}
