#pragma once
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>
#include <pthread.h>
#include <atomic>
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstdlib>
#include <functional>
#include "NavTypes.hpp"
#include "AcqEng.h"

class SearchManager {
public:
    static constexpr const char* ACQ_DIR  = "/tmp/l1if";
    static constexpr const char* ACQ_FILE = "/tmp/l1if/acq_results.txt";
    static constexpr int SCAN_INTERVAL_SEC = 300; // 5 minutes

    SearchManager() {
        mkdir(ACQ_DIR, 0777);
        if (!load_targets()) {
            last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
        } else {
            last_scan_time_ = std::chrono::steady_clock::now();
        }
    }

    bool load_targets() {
        std::vector<std::string> paths = {
            ACQ_FILE,
            "acq_results.txt",
            "/home/beagle/lab/rx/acq_results.txt",
            "/home/beagle/lab/trk/acq_results.txt"
        };

        std::ifstream f;
        for (const auto& p : paths) {
            f.open(p);
            if (f.is_open()) break;
        }

        if (!f.is_open()) return false;

        std::vector<SeedTarget> newly_loaded;
        std::string line;
        std::getline(f, line); // Skip CSV header
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            std::stringstream ss(line);
            std::string token;
            SeedTarget t{};
            try {
                std::getline(ss, token, ','); t.prn = (uint8_t)std::stoi(token);
                std::getline(ss, token, ','); t.doppler_hz = std::stod(token);
                std::getline(ss, token, ','); // Bin
                std::getline(ss, token, ','); // Idx
                std::getline(ss, token, ','); // Phase
                std::getline(ss, token, ','); // CodeNCO
                std::getline(ss, token, ','); t.chip_phase = std::stod(token);
                std::getline(ss, token, ','); t.snr = std::stod(token);

                if (t.snr > 9.0 && t.snr < 105.0) {
                    newly_loaded.push_back(t);
                }
            } catch (...) {
                continue;
            }
        }
        f.close();

        if (newly_loaded.empty()) return false;

        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto& nt : newly_loaded) {
            auto it = std::find_if(targets_.begin(), targets_.end(), [nt](const SeedTarget& existing) {
                return existing.prn == nt.prn;
            });
            if (it != targets_.end()) {
                it->doppler_hz = nt.doppler_hz;
                it->chip_phase = nt.chip_phase;
                it->snr = nt.snr;
            } else {
                targets_.push_back(nt);
            }
        }

        std::sort(targets_.begin(), targets_.end(), [](const SeedTarget& a, const SeedTarget& b) {
            return a.snr > b.snr;
        });

        return !targets_.empty();
    }

    void update_paradigm(bool has_almanac, 
                         std::function<void(const std::string&)> ui_log_cb,
                         std::function<void(const std::string&)> debug_log_cb) {
        if (has_almanac && paradigm_ != SearchParadigm::ALMANAC_TARGETED) {
            paradigm_ = SearchParadigm::ALMANAC_TARGETED;
            ui_log_cb("[+] Almanac available. Maintaining continuous open-sky sweeps.");
            debug_log_cb("[+] Almanac available. Maintaining continuous open-sky sweeps.");
        } else if (!has_almanac) {
            paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
        }

        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_scan_time_).count();

        if (!scan_in_progress_.load() && elapsed >= SCAN_INTERVAL_SEC) {
            last_scan_time_ = now;
            trigger_open_sky_scan(ui_log_cb, debug_log_cb);
        }
    }

    void trigger_open_sky_scan(std::function<void(const std::string&)> ui_log_cb,
                               std::function<void(const std::string&)> debug_log_cb) {
        if (scan_in_progress_.load()) return;
        scan_in_progress_.store(true);
        ui_log_cb("[*] Starting Native C++ Open-Sky Scan (" + std::to_string(search_ms_) + " ms window)...");
        debug_log_cb("[*] Starting Native C++ Open-Sky Scan (" + std::to_string(search_ms_) + " ms window)...");

        std::thread([this, ui_log_cb, debug_log_cb]() {
            pthread_setname_np(pthread_self(), "PCS");
            static std::mutex acq_hardware_mutex;
            std::lock_guard<std::mutex> hw_lock(acq_hardware_mutex);

            int snap_fd = open("/dev/uio_snap", O_RDWR);
            if (snap_fd < 0) {
                ui_log_cb("[-] Native Scan failed: Could not open /dev/uio_snap");
                debug_log_cb("[-] Native Scan failed: Could not open /dev/uio_snap");
                scan_in_progress_.store(false);
                return;
            }

            AcquisitionEngine acq_eng;
            auto baseband = acq_eng.capture_baseband(snap_fd, search_ms_);
            close(snap_fd);

            if (baseband.empty()) {
                ui_log_cb("[-] Native Scan failed: Baseband capture returned empty buffer");
                debug_log_cb("[-] Native Scan failed: Baseband capture returned empty buffer");
                scan_in_progress_.store(false);
                return;
            }

            std::ofstream f(ACQ_FILE);
            if (!f.is_open()) {
                ui_log_cb("[-] Native Scan failed: Could not write to " + std::string(ACQ_FILE));
                debug_log_cb("[-] Native Scan failed: Could not write to " + std::string(ACQ_FILE));
                scan_in_progress_.store(false);
                return;
            }

            f << "PRN,Doppler,Bin,Index,CodePhase,CodeNCO,CAChip,SNR\n";

            const char* tbl_hdr = "PRN | Dop(Hz) | Bin  | Idx   | Phase   | Code NCO    | Chip | SNR";
            const char* tbl_div = "----+---------+------+-------+---------+-------------+------+------";
            ui_log_cb(tbl_hdr);
            ui_log_cb(tbl_div);

            debug_log_cb(tbl_hdr);
            debug_log_cb(tbl_div);

            int valid_count = 0;

            // Scan GPS PRNs 1..32 plus North American WAAS GEOs (131, 133, 135, 138)
            std::vector<int> scan_prns;
            for (int p = 1; p <= 32; ++p) scan_prns.push_back(p);
            scan_prns.push_back(131);
            scan_prns.push_back(133);
            scan_prns.push_back(135);
            scan_prns.push_back(138);

            for (int prn : scan_prns) {
                int min_b = (prn >= 120) ? -4 : -20; // WAAS GEOs have near-zero Doppler
                int max_b = (prn >= 120) ?  4 :  20;
                AcquisitionResult res = acq_eng.acquire_target(prn, min_b, max_b, baseband, search_ms_);
                if (res.found && res.snr > 10.5f) {
                    valid_count++;
                    int bin = (int)std::round(res.doppler_hz / 500.0);
                    double phase = (double)res.sample_idx / 16.0;
                    
                    f << prn << "," << res.doppler_hz << "," << bin << "," 
                      << res.sample_idx << "," << phase << "," 
                      << res.code_nco << "," << res.optimal_chip << "," << res.snr << "\n";

                    char line_buf[128];
                    std::snprintf(line_buf, sizeof(line_buf), "%3d | %7.0f | %4d | %5d | %7.2f | %11.2f | %4d | %5.2f",
                                  prn, res.doppler_hz, bin, res.sample_idx, phase, res.code_nco, res.optimal_chip, res.snr);
                    
                    ui_log_cb(std::string(line_buf));
                    debug_log_cb(std::string(line_buf));
                }
            }
            f.close();

            ui_log_cb(tbl_div);
            debug_log_cb(tbl_div);

            if (load_targets()) {
                std::string ok_msg = "[+] Native Scan Complete. Loaded " + std::to_string(valid_count) + " high-SNR targets.";
                ui_log_cb(ok_msg);
                debug_log_cb(ok_msg);
            } else {
                std::string fail_msg = "[-] Native Scan produced no valid targets.";
                ui_log_cb(fail_msg);
                debug_log_cb(fail_msg);
            }
            scan_in_progress_.store(false);
        }).detach();
    }

    void cycle_search_ms() {
        if (search_ms_ == 2) search_ms_ = 3;
        else if (search_ms_ == 3) search_ms_ = 5;
        else if (search_ms_ == 5) search_ms_ = 10;
        else search_ms_ = 2;
    }

    int get_search_ms() const { return search_ms_; }

    std::vector<SeedTarget> get_targets() {
        std::lock_guard<std::mutex> lk(mtx_);
        return targets_;
    }

    size_t get_target_count() {
        std::lock_guard<std::mutex> lk(mtx_);
        return targets_.size();
    }

    SearchParadigm get_paradigm() const { return paradigm_; }
    bool is_scanning() const { return scan_in_progress_.load(); }

private:
    std::mutex mtx_;
    std::vector<SeedTarget> targets_;
    SearchParadigm paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
    std::chrono::steady_clock::time_point last_scan_time_;
    std::atomic<bool> scan_in_progress_{false};
    int search_ms_ = 3;
};