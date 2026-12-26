#include "SearchManager.hpp"
#include "search_manager_c.h"
#include <algorithm>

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
    int cur_gps = 0;

    uint8_t ch_prn[NUM_CHANNELS]{};
    bool ch_active[NUM_CHANNELS]{};
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        ch_active[c] = (snap.channels[c].state != TrackingState::IDLE);
        ch_prn[c] = snap.channels[c].prn;
        if (ch_active[c] && ch_prn[c] >= 1U && ch_prn[c] <= 32U) cur_gps++;
    }

    int evict_ch = -1;
    uint8_t evict_prn = 0U;
    l1if_c_search_waas_evict_t waas_act = l1if_c_search_check_waas_slot_policy(
        static_cast<uint8_t>(waas_mode_.load()), ch_prn, ch_active, cur_gps, &evict_ch, &evict_prn);
    if (waas_act != L1IF_SEARCH_EVICT_NONE && evict_ch >= 0) {
        ChannelControlCommand dis_cmd = { (uint8_t)evict_ch, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
        ipc_queue_send(cmd_queue, &dis_cmd, 100);
        if (waas_act == L1IF_SEARCH_EVICT_WAAS_OFF)
            ui_log_cb("[*] Freed WAAS PRN " + std::to_string(evict_prn) + " on CH " + std::to_string(evict_ch) + " (WAAS OFF)");
        else if (waas_act == L1IF_SEARCH_EVICT_WAAS_NON_CH7)
            ui_log_cb("[*] Freed WAAS PRN " + std::to_string(evict_prn) + " on CH " + std::to_string(evict_ch) + " (1-GEO cap: CH 7 only)");
        else if (waas_act == L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS)
            ui_log_cb("[*] Freed GPS PRN " + std::to_string(evict_prn) + " on CH 7 for WAAS");
        return;
    }

    auto now_sc = std::chrono::steady_clock::now();
    static std::chrono::steady_clock::time_point unused_since[NUM_CHANNELS]{};
    static uint8_t unused_prn_track[NUM_CHANNELS] = {0};

    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const auto& ch = snap.channels[c];
        uint8_t prn = ch.prn;
        if (ch.state == TrackingState::IDLE || prn < 1U || prn > 32U) {
            unused_since[c] = std::chrono::steady_clock::time_point{};
            unused_prn_track[c] = 0;
            continue;
        }
        if (ch.tracked_ms <= 45000U) continue;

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

        bool below_mask = false;
        if (l1if_c_search_eval_gps_degraded_evict(
                ch.tracked_ms, has_el, el, pred_dop, eval_pvt.clock_drift_ppb,
                high_el_waiting, unused_sec, &below_mask)) {
            set_prn_cooldown(prn);
            ChannelControlCommand dis_cmd = { (uint8_t)c, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
            ipc_queue_send(cmd_queue, &dis_cmd, 100);
            unused_since[c] = std::chrono::steady_clock::time_point{};
            std::string reason = below_mask ? "(El < 5.0 deg / setting)" : "(Unused in PVT 15s)";
            ui_log_cb("[*] Evicted PRN " + std::to_string(prn) + " on CH " + std::to_string(c) + " " + reason);
            break;
        }
    }
}
