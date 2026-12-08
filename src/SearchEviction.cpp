#include "SearchManager.hpp"
#include <algorithm>
#include <cmath>

void SearchManager::evict_degraded_channels(const TrackingEpochSnapshot& snap,
                                            ipc_queue_t* cmd_queue,
                                            std::function<void(const std::string&)> ui_log_cb)
{
    PvtSolution eval_pvt;
    bool has_pos = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        eval_pvt = rx_pvt_;
        has_pos = has_rx_pos_ && (ConstellationManager::getInstance().getAlmanacCount() >= 4);
    }
    if (!has_pos) return;

    double eval_tow = resolve_eval_tow(eval_pvt);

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

    WaasMode wmode = waas_mode_.load();
    if (wmode == WaasMode::OFF) {
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn >= 120) {
                uint8_t w_prn = snap.channels[c].prn;
                ChannelControlCommand dis_cmd = { (uint8_t)c, 0, false, 0.0, 0.0, false };
                ipc_queue_send(cmd_queue, &dis_cmd, 100);
                ui_log_cb("[*] Freed WAAS PRN " + std::to_string(w_prn) + " on CH " + std::to_string(c) + " (WAAS OFF)");
                return;
            }
        }
    } else if (wmode == WaasMode::BETA0 &&
               snap.channels[6].state != TrackingState::IDLE && snap.channels[6].prn >= 120) {
        uint8_t w_prn = snap.channels[6].prn;
        ChannelControlCommand dis_cmd = { 6, 0, false, 0.0, 0.0, false };
        ipc_queue_send(cmd_queue, &dis_cmd, 100);
        ui_log_cb("[*] Freed 2nd WAAS PRN " + std::to_string(w_prn) + " on CH 6 (WAAS BETA0)");
        return;
    }
    if (wmode != WaasMode::OFF) {
        if (snap.channels[7].state != TrackingState::IDLE &&
            snap.channels[7].prn >= 1 && snap.channels[7].prn <= 32 && cur_gps >= 5) {
            uint8_t g_prn = snap.channels[7].prn;
            ChannelControlCommand dis_cmd = { 7, 0, false, 0.0, 0.0, false };
            ipc_queue_send(cmd_queue, &dis_cmd, 100);
            ui_log_cb("[*] Freed GPS PRN " + std::to_string(g_prn) + " on CH 7 for WAAS");
            return;
        }
        if (wmode >= WaasMode::BETA1 && cur_gps >= 6 &&
            snap.channels[6].state != TrackingState::IDLE &&
            snap.channels[6].prn >= 1 && snap.channels[6].prn <= 32) {
            uint8_t g_prn = snap.channels[6].prn;
            ChannelControlCommand dis_cmd = { 6, 0, false, 0.0, 0.0, false };
            ipc_queue_send(cmd_queue, &dis_cmd, 100);
            ui_log_cb("[*] Freed GPS PRN " + std::to_string(g_prn) + " on CH 6 for 2nd WAAS");
            return;
        }
    }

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
