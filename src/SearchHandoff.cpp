#include "SearchManager.hpp"
#include <algorithm>
#include <cmath>
#include <thread>

void SearchManager::manage_channel_handoffs(const TrackingEpochSnapshot& snap,
                                            int active_channels,
                                            int free_channel,
                                            ipc_queue_t* cmd_queue,
                                            std::function<void(const std::string&)> ui_log_cb)
{
    evict_degraded_channels(snap, cmd_queue, ui_log_cb);

    if (active_channels >= NUM_CHANNELS || free_channel == -1) return;
    bool expected = false;
    if (!handoff_in_progress_.compare_exchange_strong(expected, true)) return;

    auto targets = get_targets();

    // Direct Almanac Mining: synthesize predicted targets for visible untracked satellites
    PvtSolution mine_pvt;
    bool can_mine = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        mine_pvt = rx_pvt_;
        can_mine = has_rx_pos_ && (ConstellationManager::getInstance().getAlmanacCount() >= 4);
    }
    if (can_mine) {
        double eval_tow = resolve_eval_tow(mine_pvt);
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
        if (waas_mode_.load() != WaasMode::OFF) {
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
    }

    if (targets.empty()) {
        handoff_in_progress_.store(false);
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
        auto now_tp = std::chrono::steady_clock::now();
        auto ch_is_free = [&](int c) {
            if (snap.channels[c].state != TrackingState::IDLE) return false;
            if (ch_assign_holdoff_[c].time_since_epoch().count() > 0 &&
                std::chrono::duration_cast<std::chrono::milliseconds>(now_tp - ch_assign_holdoff_[c]).count() < 2000) {
                return false;
            }
            return true;
        };
        for (size_t i = 0; i < targets.size(); i++) {
            t = targets[i];

            if (masked_prns_.count(t.prn)) continue;
            if (prn_cooldowns_.count(t.prn)) {
                auto el = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::steady_clock::now() - prn_cooldowns_[t.prn]).count();
                if (el < 45) continue;
            }

            bool already_tracked = false;
            for (int c = 0; c < NUM_CHANNELS; c++) {
                if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == t.prn) {
                    already_tracked = true;
                    break;
                }
            }
            if (already_tracked) continue;

            WaasMode wmode = waas_mode_.load();
            if (t.prn >= 120) {
                if (wmode == WaasMode::OFF) continue;
                if (ch_is_free(7)) {
                    assigned_ch = 7;
                    eligible = true;
                    break;
                } else if (wmode >= WaasMode::BETA1 && ch_is_free(6) && active_waas < 2 && active_gps >= 5) {
                    assigned_ch = 6;
                    eligible = true;
                    break;
                }
            } else {
                int max_gps_ch = NUM_CHANNELS;
                if (wmode == WaasMode::BETA0) {
                    max_gps_ch = 7; // CH 0..6 GPS, CH 7 WAAS
                } else if (wmode >= WaasMode::BETA1) {
                    max_gps_ch = (active_gps < 5) ? 7 : 6;
                }
                for (int c = 0; c < max_gps_ch; c++) {
                    if (ch_is_free(c)) {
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
        handoff_in_progress_.store(false);
        return;
    }

    ui_log_cb("[*] Refining target PRN " + std::to_string(t.prn) + " for CH " + std::to_string(assigned_ch) + "...");

    std::thread([this, t, assigned_ch, cmd_queue, ui_log_cb]() {
        int refine_ms = std::max(3, search_ms_);
        double center_dop = t.doppler_hz;

        PvtSolution local_pvt;
        bool use_pred = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            local_pvt = rx_pvt_;
            use_pred = has_rx_pos_;
        }
        if (use_pred && t.prn <= 32) {
            double eval_tow = resolve_eval_tow(local_pvt);
            if (eval_tow > 0.0) {
                double az = 0.0, el = 0.0, pred_dop = 0.0;
                bool from_eph = false;
                if (predict_az_el_doppler(t.prn, eval_tow, local_pvt, az, el, pred_dop, from_eph) && el >= 5.0) {
                    center_dop = pred_dop;
                }
            }
        }

        AcquisitionResult fft_res = {false, t.prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
        auto cap_time = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> hw_lock(get_hw_mutex());
            auto bb = handoff_acq_eng_.capture_baseband(refine_ms);
            cap_time = std::chrono::steady_clock::now();
            if (!bb.empty()) {
                int c_bin = (int)std::round(center_dop / 500.0);
                fft_res = handoff_acq_eng_.acquire_target(t.prn, c_bin - 1, c_bin + 1, bb, refine_ms);
            }
        }

        if (fft_res.found && fft_res.snr > 11.2f) {
            // Propagate code phase across FFT refinement + IPC latency (~20.81 chips/s on 16.367667 MHz TCXO)
            double dt_sec = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - cap_time).count() + 0.002;
            double code_freq_hz       = (double)RxConf::CODE_FREQ_HZ + (fft_res.doppler_hz / 1540.0);
            double chips_per_hw_epoch = code_freq_hz * L1IF_HW_EPOCH_SEC;
            double chip_drift_per_sec = (chips_per_hw_epoch - (double)RxConf::CA_CHIPS) / L1IF_HW_EPOCH_SEC;
            double chip_shift         = chip_drift_per_sec * dt_sec;
            double prop_chip          = std::fmod(std::round(fft_res.code_phase + chip_shift), (double)RxConf::CA_CHIPS);
            if (prop_chip < 0.0) prop_chip += (double)RxConf::CA_CHIPS;

            ChannelControlCommand cmd = {
                .channel_idx           = (uint8_t)assigned_ch,
                .target_prn            = t.prn,
                .enable                = true,
                .seed_doppler_hz       = fft_res.doppler_hz,
                .seed_code_phase_chips = prop_chip,
                .force_reacquire       = true
            };
            {
                std::lock_guard<std::mutex> cd_lk(cooldown_mtx_);
                ch_assign_holdoff_[assigned_ch] = std::chrono::steady_clock::now();
            }
            ipc_queue_send(cmd_queue, &cmd, 100);
            ui_log_cb("[+] Refined Handoff: PRN " + std::to_string(t.prn) +
                      " -> CH " + std::to_string(assigned_ch) +
                      " (SNR " + std::to_string((int)std::round(fft_res.snr)) +
                      " dB, dt=" + std::to_string((int)std::round(dt_sec * 1000.0)) +
                      " ms, dChip=" + std::to_string((int)std::round(chip_shift)) + ")");
        } else {
            {
                std::lock_guard<std::mutex> lk(mtx_);
                targets_.erase(
                    std::remove_if(targets_.begin(), targets_.end(),
                                   [&t](const SeedTarget& st) { return st.prn == t.prn; }),
                    targets_.end());
            }
            ui_log_cb("[-] Handoff aborted: PRN " + std::to_string(t.prn) + " peak not present in live snapshot");
        }

        handoff_in_progress_.store(false);
    }).detach();
}
