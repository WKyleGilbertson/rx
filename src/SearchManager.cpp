#include "SearchManager.hpp"
#include <algorithm>
#include <thread>
#include <pthread.h>
#include <cmath>
#include <ctime>
#include <unistd.h>
#include <fcntl.h>
#include <cstdio>
#include <set>

SearchManager::SearchManager() {
    // Initialize in the past so the first scan triggers immediately at startup
    last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
}

void SearchManager::set_receiver_state(const PvtSolution& pvt, const std::set<uint8_t>& tracked_prns) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (pvt.valid || pvt.lat_deg != 0.0) {
        double prev_tow = rx_pvt_.rx_tow_sec;
        rx_pvt_ = pvt;
        if (pvt.rx_tow_sec <= 0.0 && prev_tow > 0.0) {
            rx_pvt_.rx_tow_sec = prev_tow;
        }
        has_rx_pos_ = true;
    }
    tracked_prns_ = tracked_prns;
}

bool SearchManager::predict_az_el_doppler(uint8_t prn, double eval_tow, const PvtSolution& rx_pvt,
                                          double& az_deg, double& el_deg, double& doppler_hz, bool& from_eph)
{
    from_eph = false;
    if (prn > 32) return false;
    auto& cm = ConstellationManager::getInstance();
    Ephemeris eph = {};
    if (cm.hasValidEphemeris(prn)) {
        Ephemeris candidate = cm.getEphemeris(prn);
        double dt_toe = (eval_tow > 0.0)
                            ? std::fabs(PvtSolver::wrap_week_crossover(eval_tow - (double)candidate.toe))
                            : 0.0;
        if (dt_toe <= 10800.0) {
            eph = candidate;
            from_eph = true;
        }
    }
    if (!from_eph && cm.hasValidAlmanac(prn)) {
        AlmanacEntry alm = cm.getAlmanac(prn);
        if (alm.health != 0) return false;
        eph.isValid = true;
        eph.sqrta = alm.sqrta;
        eph.ecc = alm.ecc;
        eph.i0 = alm.i0;
        eph.omega0 = alm.omega0;
        eph.omega = alm.omega;
        eph.m0 = alm.m0;
        eph.omegaDot = alm.omegaDot;
        eph.toe = alm.toa;
        eph.toc = alm.toa;
        eph.af0 = alm.af0;
        eph.af1 = alm.af1;
    } else if (!from_eph) {
        return false;
    }

    double x1, y1, z1, clk1;
    double x2, y2, z2, clk2;
    PvtSolver::compute_sat_pos_clock(eph, eval_tow - 0.5, x1, y1, z1, clk1);
    PvtSolver::compute_sat_pos_clock(eph, eval_tow + 0.5, x2, y2, z2, clk2);

    double sv_x = 0.5 * (x1 + x2);
    double sv_y = 0.5 * (y1 + y2);
    double sv_z = 0.5 * (z1 + z2);

    double vx = x2 - x1;
    double vy = y2 - y1;
    double vz = z2 - z1;

    PvtSolver::compute_az_el(sv_x, sv_y, sv_z,
                             rx_pvt.x_ecef, rx_pvt.y_ecef, rx_pvt.z_ecef,
                             rx_pvt.lat_deg, rx_pvt.lon_deg, az_deg, el_deg);

    double dx = sv_x - rx_pvt.x_ecef;
    double dy = sv_y - rx_pvt.y_ecef;
    double dz = sv_z - rx_pvt.z_ecef;
    double range = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (range < 1.0) return false;

    double v_radial = (vx * dx + vy * dy + vz * dz) / range;
    double tcxo_offset_hz = rx_pvt.clock_drift_ppb * 1.57542; // 1.57542 GHz * 1e-9
    doppler_hz = (-v_radial / L1_WAVELENGTH_M) - tcxo_offset_hz;
    return true;
}

void SearchManager::update_paradigm(bool has_almanac_or_fix,
                                    std::function<void(const std::string&)> ui_log_cb,
                                    std::function<void(const std::string&)> debug_log_cb) {
    bool alm_ready = (ConstellationManager::getInstance().getAlmanacCount() >= 4) || has_almanac_or_fix;
    if (alm_ready && has_rx_pos_ && paradigm_ != SearchParadigm::ALMANAC_TARGETED) {
        paradigm_ = SearchParadigm::ALMANAC_TARGETED;
        ui_log_cb("[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.");
        debug_log_cb("[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.");
        last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
    } else if (!alm_ready) {
        paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
    }

    if (scan_in_progress_.load()) return;

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_scan_time_).count();

    size_t tracked_cnt = 0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        tracked_cnt = tracked_prns_.size();
    }

    // Only run periodic background multi-SV scans in OPEN_SKY_SCAN mode (Cold/Mild start).
    // In ALMANAC_TARGETED mode, manage_channel_handoffs() mines open channels directly on demand!
    if (paradigm_ == SearchParadigm::OPEN_SKY_SCAN) {
        int interval = (tracked_cnt < 4) ? 6 : (tracked_cnt < 6) ? 12 : 30;
        if (elapsed >= interval && tracked_cnt < 8) {
            trigger_open_sky_scan(ui_log_cb, debug_log_cb);
        }
    }
}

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
            // Clear stale untracked targets before populating fresh scan results
            targets_.erase(
                std::remove_if(targets_.begin(), targets_.end(),
                               [&currently_tracked](const SeedTarget& st) {
                                   return currently_tracked.count(st.prn) == 0;
                               }),
                targets_.end());
        }
        double eval_tow = 0.0;
        if (eval_tow <= 0.0) {
            int leap_secs = 18;
            auto utc = ConstellationManager::getInstance().getUtc();
            if (utc.isValid) {
                leap_secs = utc.dt_ls;
            }
            eval_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + leap_secs, 604800.0);
        }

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
                    if (pred_el < 5.0) {
                        continue; // Below 5 deg elevation mask — skip!
                    }
                    double radial_dop = pred_dop + scan_tcxo_hz;
                    score = pred_el + ((radial_dop > 150.0) ? 18.0 : 0.0);
                    int center_bin = (int)std::round(pred_dop / 500.0);
                    // Almanac/Ephemeris + TCXO drift predicts Doppler within +/-200 Hz: mine 1 center bin!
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

        for (int w_prn : {131, 133, 135, 138}) {
            if (!currently_tracked.count((uint8_t)w_prn)) {
                scan_list.push_back({w_prn, -3, 3, 45.0});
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

void SearchManager::manage_channel_handoffs(const TrackingEpochSnapshot& snap,
                                            int active_channels,
                                            int free_channel,
                                            ipc_queue_t* cmd_queue,
                                            std::function<void(const std::string&)> ui_log_cb)
{
    // Proactively evict setting (< 5.0 deg) or unused receding GPS satellites when better SVs are visible
    {
        PvtSolution eval_pvt;
        bool has_pos = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            eval_pvt = rx_pvt_;
            has_pos = has_rx_pos_ && (ConstellationManager::getInstance().getAlmanacCount() >= 4);
        }
        if (has_pos) {
            int leap_secs = 18;
            auto utc = ConstellationManager::getInstance().getUtc();
            if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
            double sys_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
            if (sys_tow < 0.0) sys_tow += 604800.0;
            double eval_tow = sys_tow;
            if (eval_pvt.valid && eval_pvt.rx_tow_sec > 0.0) {
                double dt = std::fabs(sys_tow - eval_pvt.rx_tow_sec);
                if (dt > 302400.0) dt = 604800.0 - dt;
                if (dt < 30.0) eval_tow = eval_pvt.rx_tow_sec;
            }

            // Check if there is at least one untracked high-elevation (>= 20 deg) GPS candidate not on cooldown
            bool high_el_waiting = false;
            {
                std::lock_guard<std::mutex> cd_lk(cooldown_mtx_);
                auto now = std::chrono::steady_clock::now();
                for (uint8_t p = 1; p <= 32; ++p) {
                    if (masked_prns_.count(p)) continue;
                    if (prn_cooldowns_.count(p) &&
                        std::chrono::duration_cast<std::chrono::seconds>(now - prn_cooldowns_[p]).count() < 25) {
                        continue;
                    }
                    bool tracked = false;
                    for (int ch_i = 0; ch_i < NUM_CHANNELS; ++ch_i) {
                        if (snap.channels[ch_i].state != TrackingState::IDLE && snap.channels[ch_i].prn == p) {
                            tracked = true;
                            break;
                        }
                    }
                    if (tracked) continue;
                    double az = 0.0, el = 0.0, pd = 0.0;
                    bool fe = false;
                    if (predict_az_el_doppler(p, eval_tow, eval_pvt, az, el, pd, fe) && el >= 15.0) {
                        high_el_waiting = true;
                        break;
                    }
                }
            }

            bool has_live_pvt = (eval_pvt.valid && !eval_pvt.used_prns.empty());
            int gps_in_pvt = 0, cur_gps = 0, cur_waas = 0;
            for (int p : eval_pvt.used_prns) if (p >= 1 && p <= 32) gps_in_pvt++;
            for (int c = 0; c < NUM_CHANNELS; ++c) {
                if (snap.channels[c].state != TrackingState::IDLE) {
                    if (snap.channels[c].prn >= 120) cur_waas++;
                    else if (snap.channels[c].prn >= 1 && snap.channels[c].prn <= 32) cur_gps++;
                }
            }

            auto now_sc = std::chrono::steady_clock::now();
            static std::chrono::steady_clock::time_point low_gps_since{};
            static std::chrono::steady_clock::time_point unused_since[NUM_CHANNELS]{};
            static uint8_t unused_prn_track[NUM_CHANNELS] = {0};

            bool need_gps_ch = has_live_pvt ? (gps_in_pvt < 5) : (cur_gps < 5);
            if (need_gps_ch && cur_waas >= 2 && high_el_waiting) {
                if (low_gps_since.time_since_epoch().count() == 0) low_gps_since = now_sc;
            } else {
                low_gps_since = std::chrono::steady_clock::time_point{};
            }

            if (low_gps_since.time_since_epoch().count() != 0 &&
                std::chrono::duration_cast<std::chrono::seconds>(now_sc - low_gps_since).count() >= 15 &&
                snap.channels[6].state != TrackingState::IDLE && snap.channels[6].prn >= 120) {
                uint8_t w_prn = snap.channels[6].prn;
                set_prn_cooldown(w_prn);
                ChannelControlCommand dis_cmd = { 6, 0, false, 0.0, 0.0, false };
                ipc_queue_send(cmd_queue, &dis_cmd, 100);
                low_gps_since = std::chrono::steady_clock::time_point{};
                ui_log_cb("[*] Yielded 2nd WAAS PRN " + std::to_string(w_prn) + " on CH 6 (GPS < 5 for 15s)");
            }

            for (int c = 0; c < NUM_CHANNELS; ++c) {
                const auto& ch = snap.channels[c];
                uint8_t prn = ch.prn;
                if (ch.state == TrackingState::IDLE || prn < 1 || prn > 32) {
                    unused_since[c] = std::chrono::steady_clock::time_point{};
                    unused_prn_track[c] = 0;
                    continue;
                }
                if (ch.tracked_ms <= 45000) continue;

                bool in_pvt = std::find(eval_pvt.used_prns.begin(), eval_pvt.used_prns.end(), prn) != eval_pvt.used_prns.end();
                double az = 0.0, el = 90.0, pred_dop = 0.0;
                bool from_eph = false;
                bool has_el = predict_az_el_doppler(prn, eval_tow, eval_pvt, az, el, pred_dop, from_eph);

                if (has_live_pvt && !in_pvt) {
                    if (unused_prn_track[c] != prn || unused_since[c].time_since_epoch().count() == 0) {
                        unused_prn_track[c] = prn;
                        unused_since[c] = now_sc;
                    }
                } else {
                    unused_since[c] = std::chrono::steady_clock::time_point{};
                    unused_prn_track[c] = 0;
                }

                int unused_sec = (unused_since[c].time_since_epoch().count() != 0)
                    ? (int)std::chrono::duration_cast<std::chrono::seconds>(now_sc - unused_since[c]).count()
                    : 0;

                double eval_tcxo_hz = eval_pvt.clock_drift_ppb * 1.57542;
                bool is_receding = has_el && ((pred_dop + eval_tcxo_hz) < -400.0);
                bool below_mask = has_el && (el < 5.0 || (unused_sec >= 15 && el < 8.5) || (el < 9.0 && is_receding && high_el_waiting));
                bool unused_receding = (unused_sec >= 15 && ch.tracked_ms > 60000 && high_el_waiting);

                if (below_mask || unused_receding) {
                    set_prn_cooldown(prn);
                    ChannelControlCommand dis_cmd = { (uint8_t)c, 0, false, 0.0, 0.0, false };
                    ipc_queue_send(cmd_queue, &dis_cmd, 100);
                    unused_since[c] = std::chrono::steady_clock::time_point{};
                    std::string reason = below_mask ? "(El < 5.0 deg / setting)" : "(Unused in PVT 15s)";
                    ui_log_cb("[*] Evicted PRN " + std::to_string(prn) + " on CH " + std::to_string(c) + " " + reason);
                    break;
                }
            }
        }
    }

    if (active_channels >= NUM_CHANNELS || free_channel == -1) return;

    if (!handoff_mtx_.try_lock()) return;

    auto targets = get_targets();

    // Direct Almanac Mining: if we have a valid position & Almanac, synthesize predicted
    // targets for any visible untracked satellites so open channels are mined immediately!
    PvtSolution mine_pvt;
    bool can_mine = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        mine_pvt = rx_pvt_;
        can_mine = has_rx_pos_ && (ConstellationManager::getInstance().getAlmanacCount() >= 4);
    }
    if (can_mine) {
        int leap_secs = 18;
        auto utc = ConstellationManager::getInstance().getUtc();
        if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
        double sys_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
        if (sys_tow < 0.0) sys_tow += 604800.0;
        double eval_tow = sys_tow;
        if (mine_pvt.valid && mine_pvt.rx_tow_sec > 0.0) {
            double dt = std::fabs(sys_tow - mine_pvt.rx_tow_sec);
            if (dt > 302400.0) dt = 604800.0 - dt;
            if (dt < 30.0) eval_tow = mine_pvt.rx_tow_sec;
        }
        struct MinedCand {
            uint8_t prn;
            double doppler_hz;
            double score;
        };
        std::vector<MinedCand> mined;
        double mine_tcxo_hz = mine_pvt.clock_drift_ppb * 1.57542;
        for (uint8_t p = 1; p <= 32; ++p) {
            if (masked_prns_.count(p)) continue;
            bool already_tr = false;
            for (int c = 0; c < NUM_CHANNELS; ++c) {
                if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == p) {
                    already_tr = true;
                    break;
                }
            }
            if (already_tr) continue;
            {
                std::lock_guard<std::mutex> cd_lk(cooldown_mtx_);
                if (prn_cooldowns_.count(p) &&
                    std::chrono::duration_cast<std::chrono::seconds>(
                        std::chrono::steady_clock::now() - prn_cooldowns_[p]).count() < 45) {
                    continue;
                }
            }
            bool in_targets = false;
            for (const auto& existing : targets) {
                if (existing.prn == p) { in_targets = true; break; }
            }
            if (in_targets) continue;
            double az = 0.0, el = 0.0, pred_dop = 0.0;
            bool from_eph = false;
            if (predict_az_el_doppler(p, eval_tow, mine_pvt, az, el, pred_dop, from_eph) && el >= 10.0) {
                double radial_dop = pred_dop + mine_tcxo_hz;
                double score = el + ((radial_dop > 150.0) ? 18.0 : 0.0);
                mined.push_back({p, pred_dop, score});
            }
        }
        std::sort(mined.begin(), mined.end(), [](const MinedCand& a, const MinedCand& b) {
            return a.score > b.score;
        });
        for (const auto& mc : mined) {
            targets.push_back({mc.prn, mc.doppler_hz, 0.0, 12.0});
        }
        double tcxo_dop = -mine_pvt.clock_drift_ppb * 1.57542;
        for (uint8_t w_prn : {131, 133, 135}) {
            bool in_targets = false;
            for (const auto& existing : targets) {
                if (existing.prn == w_prn) { in_targets = true; break; }
            }
            if (!in_targets) {
                targets.push_back({w_prn, tcxo_dop, 0.0, 12.0});
            }
        }
    }

    if (targets.empty()) {
        handoff_mtx_.unlock();
        return;
    }

    int active_gps = 0, active_waas = 0;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (snap.channels[c].state != TrackingState::IDLE) {
            if (snap.channels[c].prn >= 120) active_waas++;
            else if (snap.channels[c].prn > 0) active_gps++;
        }
    }

    SeedTarget t{};
    bool eligible = false;
    int assigned_ch = -1;

    {
        std::lock_guard<std::mutex> cd_lk(cooldown_mtx_);
        for (size_t i = 0; i < targets.size(); i++) {
            t = targets[i];

            if (masked_prns_.count(t.prn)) continue;
            if (prn_cooldowns_.count(t.prn)) {
                auto el = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - prn_cooldowns_[t.prn]).count();
                int cd_sec = 45;
                if (el < cd_sec) continue;
            }

            bool already_tracked = false;
            for (int c = 0; c < NUM_CHANNELS; c++) {
                if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == t.prn) {
                    already_tracked = true;
                    break;
                }
            }
            if (already_tracked) continue;

            if (t.prn >= 120) {
                // Keep WAAS GEOs strictly on CH 7 and CH 6
                if (snap.channels[7].state == TrackingState::IDLE) {
                    assigned_ch = 7;
                    eligible = true;
                    break;
                } else if (snap.channels[6].state == TrackingState::IDLE && active_waas < 2 && active_gps >= 5) {
                    assigned_ch = 6;
                    eligible = true;
                    break;
                }
            } else {
                // Dynamically set max GPS channels based on current WAAS occupancy
                int max_gps_ch = (active_gps < 5 || active_waas == 0) ? 7 : 6;
                for (int c = 0; c < max_gps_ch; c++) {
                    if (snap.channels[c].state == TrackingState::IDLE) {
                        assigned_ch = c;
                        eligible = true;
                        break;
                    }
                }
                if (eligible) break;
            }
        }

        if (eligible && assigned_ch != -1) {
            prn_cooldowns_[t.prn] = std::chrono::steady_clock::now();
        } 
    }

    if (!eligible || assigned_ch == -1) {
        handoff_mtx_.unlock();
        return;
    }

    ui_log_cb("[*] Refining target PRN " + std::to_string(t.prn) + " for CH " + std::to_string(assigned_ch) + "...");

    std::thread([this, t, assigned_ch, cmd_queue, ui_log_cb]() {
        int refine_ms = std::max(3, search_ms_);
        double center_dop = t.doppler_hz;

        // If we have a valid receiver position and almanac/ephemeris, use live predicted Doppler to center the refinement
        PvtSolution local_pvt;
        bool use_pred = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            local_pvt = rx_pvt_;
            use_pred = has_rx_pos_;
        }
        if (use_pred && t.prn <= 32) {
            int leap_secs = 18;
            auto utc = ConstellationManager::getInstance().getUtc();
            if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
            double sys_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
            if (sys_tow < 0.0) sys_tow += 604800.0;
            double eval_tow = sys_tow;
            if (local_pvt.valid && local_pvt.rx_tow_sec > 0.0) {
                double dt = std::fabs(sys_tow - local_pvt.rx_tow_sec);
                if (dt > 302400.0) dt = 604800.0 - dt;
                if (dt < 30.0) eval_tow = local_pvt.rx_tow_sec;
            }
            if (eval_tow > 0.0) {
                double az = 0.0, el = 0.0, pred_dop = 0.0;
                bool from_eph = false;
                if (predict_az_el_doppler(t.prn, eval_tow, local_pvt, az, el, pred_dop, from_eph) && el >= 5.0) {
                    center_dop = pred_dop;
                }
            }
        }

        AcquisitionResult fft_res = {false, t.prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
        {
            std::lock_guard<std::mutex> hw_lock(get_hw_mutex());
            auto bb = handoff_acq_eng_.capture_baseband(refine_ms);
            if (!bb.empty()) {
                int c_bin = (int)std::round(center_dop / 500.0);
                // Direct single-bin Almanac/Ephemeris mining (1 coarse bin + 250 Hz parabolic straddle),
                // fallback to ±1 bin only if single-bin misses
                fft_res = handoff_acq_eng_.acquire_target(t.prn, c_bin, c_bin, bb, refine_ms);
                if (!fft_res.found || fft_res.snr <= 11.2f) {
                    fft_res = handoff_acq_eng_.acquire_target(t.prn, c_bin - 1, c_bin + 1, bb, refine_ms);
                }
            }
        }

        // ONLY hand off if the live baseband capture verified a real correlation peak!
        // Never seed a stale code phase from an old scan, as code phase drifts every millisecond.
        if (fft_res.found && fft_res.snr > 11.2f) {
            ChannelControlCommand cmd = {
                .channel_idx           = (uint8_t)assigned_ch,
                .target_prn            = t.prn,
                .enable                = true,
                .seed_doppler_hz       = fft_res.doppler_hz,
                .seed_code_phase_chips = fft_res.code_phase,
                .force_reacquire       = true
            };
            ipc_queue_send(cmd_queue, &cmd, 100);
            ui_log_cb("[+] Refined Handoff: PRN " + std::to_string(t.prn) +
                      " -> CH " + std::to_string(assigned_ch) +
                      " (SNR " + std::to_string((int)std::round(fft_res.snr)) + " dB)");
        } else {
            // Remove phantom/faded target so we don't keep retrying stale data
            {
                std::lock_guard<std::mutex> lk(mtx_);
                targets_.erase(
                    std::remove_if(targets_.begin(), targets_.end(),
                                   [&t](const SeedTarget& st) { return st.prn == t.prn; }),
                    targets_.end());
            }
            ui_log_cb("[-] Handoff aborted: PRN " + std::to_string(t.prn) + " peak not present in live snapshot");
        }

        handoff_mtx_.unlock();
    }).detach();
}

void SearchManager::set_prn_cooldown(uint8_t prn) {
    std::lock_guard<std::mutex> lk(cooldown_mtx_);
    prn_cooldowns_[prn] = std::chrono::steady_clock::now();
}

bool SearchManager::is_prn_masked(uint8_t prn) const {
    return masked_prns_.count(prn) > 0;
}

std::mutex& SearchManager::get_hw_mutex() {
    static std::mutex m;
    return m;
}

void SearchManager::cycle_search_ms() {
    if (search_ms_ == 2) search_ms_ = 3;
    else if (search_ms_ == 3) search_ms_ = 5;
    else if (search_ms_ == 5) search_ms_ = 10;
    else search_ms_ = 2;
}

std::vector<SeedTarget> SearchManager::get_targets() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_;
}

size_t SearchManager::get_target_count() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_.size();
}