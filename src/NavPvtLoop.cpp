#include "NavEngine.hpp"
#include "ObsPreprocessor.hpp"
#include "NvramStorage.h"
#include "ConstellationManager.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>

void NavEngine::process_5hz_pvt(const std::vector<SatObservation>& pvt_obs,
                                uint64_t latched_epoch_ms,
                                int active_channels)
{
    if (pvt_obs.size() < 4) {
        last_pvt_.num_sats = (int)pvt_obs.size();
        static auto last_low_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
        auto now_low = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now_low - last_low_log).count() >= 3) {
            last_low_log = now_low;
            char low_buf[192];
            std::snprintf(low_buf, sizeof(low_buf),
                          "[DBG] No PVT fix: pvt_obs=%zu (<4), active_ch=%d",
                          pvt_obs.size(), active_channels);
            if (debug_log_cb_) debug_log_cb_(low_buf);
        }
        return;
    }

    PvtSolution candidate = PvtSolver::solve(pvt_obs, last_pvt_);
    if (!candidate.valid) {
        int gps_cnt = 0;
        for (const auto& o : pvt_obs) if (!o.is_sbas) gps_cnt++;
        bool pure_pdop_reject = (candidate.pdop >= 10.0 && candidate.pdop < 99.0);
        if (gps_cnt >= 4 && !pure_pdop_reject) consecutive_pvt_rejections_++;

        static auto last_rej_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
        auto now_rej = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now_rej - last_rej_log).count() >= 3) {
            last_rej_log = now_rej;
            char skip_buf[320];
            std::snprintf(skip_buf, sizeof(skip_buf),
                          "[DBG] PVT rejected: obs=%zu, gps=%d, sol_sats=%d (waas=%d), pdop=%.2f, streak=%d%s%s",
                          pvt_obs.size(), gps_cnt, candidate.num_sats, candidate.num_waas,
                          candidate.pdop, consecutive_pvt_rejections_,
                          g_obs_drop_diag.empty() ? "" : " | sat_gate_drops:",
                          g_obs_drop_diag.c_str());
            if (debug_log_cb_) debug_log_cb_(skip_buf);
        }
        if (!last_pvt_.valid) last_pvt_.num_sats = (int)pvt_obs.size();
        if (consecutive_pvt_rejections_ >= 40) {
            last_pvt_.valid = false;
            last_pvt_.vel_valid = false;
            last_pvt_.used_prns.clear();
            last_pvt_.num_sats = (int)pvt_obs.size();
            PvtSolver::reset_ekf();
            consecutive_pvt_rejections_ = 0;
            if (ui_log_cb_) ui_log_cb_("[-] WARNING: PVT Integrity lost. Resetting EKF & re-syncing channels.");
            if (debug_log_cb_) debug_log_cb_("[-] WARNING: PVT Integrity lost. Resetting EKF state.");
        }
        return;
    }

    consecutive_pvt_rejections_ = 0;
    bool first_fix = !(last_pvt_.valid && last_pvt_.rx_tow_sec > 0.0);

    if (std::fabs(candidate.latch_offset_ms) >= 1.5) {
        int64_t shift_ms = std::llround(candidate.latch_offset_ms);
        target_epoch_mod200_ = (uint64_t)(((int64_t)latched_epoch_ms + shift_ms) % 200 + 200) % 200;
    }

    if (candidate.vel_valid && std::fabs(candidate.clock_drift_ppb) < 5000.0) {
        if (!first_fix) {
            candidate.clock_drift_ppb = 0.85 * last_pvt_.clock_drift_ppb + 0.15 * candidate.clock_drift_ppb;
        }
    } else {
        candidate.clock_drift_ppb = last_pvt_.clock_drift_ppb;
    }

    if (latest_gps_week_ > 0 && last_pvt_.valid &&
        last_pvt_.rx_tow_sec > 600000.0 && candidate.rx_tow_sec < 4800.0) {
        latest_gps_week_ = (latest_gps_week_ + 1) & 0x3FF;
    }
    last_pvt_ = candidate;
    pvt_fix_counter_++;

    int leap_secs = 18;
    auto utc_params = ConstellationManager::getInstance().getUtc();
    if (utc_params.isValid && utc_params.dt_ls > 0) leap_secs = utc_params.dt_ls;

    if (latest_gps_week_ > 0 && last_pvt_.rx_tow_sec > 0.0) {
        bool was_jammed = pps_disc_.pps_jammed;
        double step_err_sec = 0.0;
        bool stepped = hal_time_discipline_pps_and_rtc(
            spc_fd_, &pps_disc_, latest_gps_week_,
            last_pvt_.rx_tow_sec, last_pvt_.clock_bias_m,
            last_pvt_.clock_drift_ppb, last_pvt_.pdop,
            leap_secs, snap_.epoch_counter_ms, latched_epoch_ms,
            &step_err_sec);

        if (!was_jammed && pps_disc_.pps_jammed) {
            if (ui_log_cb_) ui_log_cb_("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
            if (debug_log_cb_) debug_log_cb_("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
        }
        if (stepped) {
            char t_msg[128];
            std::snprintf(t_msg, sizeof(t_msg), "[+] Steered System & RTC Clock by %+.3f s to GPS UTC", step_err_sec);
            if (ui_log_cb_) ui_log_cb_(t_msg);
            if (debug_log_cb_) debug_log_cb_(t_msg);
        }
    }

    std::string prn_list;
    for (size_t i = 0; i < last_pvt_.used_prns.size(); ++i) {
        prn_list += (i == 0 ? "" : ",") + std::to_string(last_pvt_.used_prns[i]);
    }
    char pvt_log[320];
    double clk_bias_ms = (last_pvt_.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
    std::string iso_time = SystemUtils::gps_to_iso8601_ms(latest_gps_week_, last_pvt_.rx_tow_sec);
    std::snprintf(pvt_log, sizeof(pvt_log),
                  "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f) [%s]: Lat %.6f, Lon %.6f, Alt %.1f m | Spd: %.2f m/s, Hdg: %.1f°, VUp: %.2f m/s | ClkBias: %+.4f ms | Drift: %+.1f ppb | PRNs:[%s]",
                  last_pvt_.num_sats, last_pvt_.num_waas, last_pvt_.pdop,
                  iso_time.c_str(),
                  last_pvt_.lat_deg, last_pvt_.lon_deg, last_pvt_.alt_m,
                  last_pvt_.speed_mps, last_pvt_.heading_deg, last_pvt_.v_up_mps,
                  clk_bias_ms, last_pvt_.clock_drift_ppb, prn_list.c_str());
    if (debug_log_cb_) debug_log_cb_(pvt_log);

    net_if_.broadcast_pvt(last_pvt_, latest_gps_week_);
    if (first_fix && ui_log_cb_) {
        ui_log_cb_("[+] 3D NAVIGATION FIX LOCKED! (" + std::to_string(last_pvt_.num_sats) + " SVs)");
    }

    if ((first_fix || (pvt_fix_counter_ % 25 == 0)) && last_pvt_.pdop < 6.0) {
        HotStartNavState nvs = {};
        nvs.magic          = 0x484F5453;
        nvs.last_lat_deg   = last_pvt_.lat_deg;
        nvs.last_lon_deg   = last_pvt_.lon_deg;
        nvs.last_alt_m     = (float)last_pvt_.alt_m;
        nvs.tcxo_drift_ppb = (float)last_pvt_.clock_drift_ppb;
        if (latest_gps_week_ > 0) {
            uint32_t full_week = (latest_gps_week_ < 1024) ? (latest_gps_week_ + 2048) : latest_gps_week_;
            nvs.rtc_unix_sec = (uint32_t)(((int64_t)full_week * 604800LL) + (int64_t)last_pvt_.rx_tow_sec + 315964800LL - leap_secs);
        } else {
            nvs.rtc_unix_sec = (uint32_t)std::time(nullptr);
        }
        NvramStorage::save(nvs);
    }
}
