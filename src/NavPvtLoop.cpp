#include "NavEngine.hpp"
#include "ObsPreprocessor.hpp"
#include "NvramStorage.h"
#include "ConstellationManager.hpp"
#include "version.h"

#include <chrono>
#include <cstring>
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

    // 0x12: NAV_PVT_BIN (5 Hz UDP + .bin)
    l1if_nav_pvt_bin_t pvt_bin{};
    pvt_bin.nav_state       = (last_pvt_.num_waas > 0) ? L1IF_NAV_STATE_SBAS : L1IF_NAV_STATE_3D_NOINT;
    pvt_bin.valid_mask      = L1IF_PVT_VALID_TOF | L1IF_PVT_VALID_LLA | L1IF_PVT_VALID_ALT |
                              (last_pvt_.vel_valid ? (L1IF_PVT_VALID_HVEL | L1IF_PVT_VALID_VVEL) : 0U) |
                              (latest_gps_week_ > 0 ? L1IF_PVT_VALID_UTC : 0U);
    pvt_bin.gps_week        = latest_gps_week_;
    pvt_bin.rx_tow_sec      = last_pvt_.rx_tow_sec;
    pvt_bin.x_ecef          = last_pvt_.x_ecef;
    pvt_bin.y_ecef          = last_pvt_.y_ecef;
    pvt_bin.z_ecef          = last_pvt_.z_ecef;
    pvt_bin.lat_deg         = last_pvt_.lat_deg;
    pvt_bin.lon_deg         = last_pvt_.lon_deg;
    pvt_bin.alt_m           = last_pvt_.alt_m;
    pvt_bin.v_east_mps      = (float)last_pvt_.v_east_mps;
    pvt_bin.v_north_mps     = (float)last_pvt_.v_north_mps;
    pvt_bin.v_up_mps        = (float)last_pvt_.v_up_mps;
    pvt_bin.speed_mps       = (float)last_pvt_.speed_mps;
    pvt_bin.heading_deg     = (float)last_pvt_.heading_deg;
    pvt_bin.clock_bias_m    = last_pvt_.clock_bias_m;
    pvt_bin.clock_drift_ppb = (float)last_pvt_.clock_drift_ppb;
    pvt_bin.pdop            = (float)last_pvt_.pdop;
    pvt_bin.num_sats        = (uint8_t)last_pvt_.num_sats;
    pvt_bin.num_waas        = (uint8_t)last_pvt_.num_waas;
    net_if_.broadcast_pvt_bin(pvt_bin, latched_epoch_ms);
    bin_log_.write_record(PKT_TYPE_NAV_PVT_BIN, latched_epoch_ms, &pvt_bin, (uint16_t)sizeof(pvt_bin));

    // 0x14: SYNC_OBS (5 Hz UDP MI + .bin)
    l1if_sync_obs_t obs_pkt{};
    obs_pkt.gps_week     = latest_gps_week_;
    obs_pkt.rx_tow_sec   = last_pvt_.rx_tow_sec;
    obs_pkt.clock_bias_m = last_pvt_.clock_bias_m;
    uint8_t sv_cnt = 0;
    for (const auto& o : pvt_obs) {
        if (sv_cnt >= L1IF_PROTO_MAX_CH) break;
        auto& dst = obs_pkt.svs[sv_cnt++];
        dst.prn                  = (uint8_t)o.prn;
        dst.flags                = (o.adr_valid ? L1IF_OBS_FLAG_ADR_VALID : 0U) |
                                   (o.cycle_slip ? L1IF_OBS_FLAG_CYC_SLIP : 0U) |
                                   (o.is_sbas ? L1IF_OBS_FLAG_IS_SBAS : 0U);
        dst.cn0_dbhz             = (float)o.cn0_dbhz;
        dst.lock_time_ms         = o.lock_time_ms;
        dst.pseudorange_m        = PvtSolver::wrap_week_crossover(last_pvt_.rx_tow_sec - o.tx_time_sec) * PvtSolver::C_MPS;
        dst.carrier_phase_cycles = o.carrier_phase_cycles;
        dst.doppler_hz           = (float)o.doppler_hz;
        double sv_x = 0.0, sv_y = 0.0, sv_z = 0.0, sv_clk = 0.0, az = 0.0, el = 0.0;
        if (o.is_sbas) PvtSolver::compute_waas_pos_clock(o.waas_eph, o.tx_time_sec, sv_x, sv_y, sv_z, sv_clk);
        else           PvtSolver::compute_sat_pos_clock(o.eph, o.tx_time_sec, sv_x, sv_y, sv_z, sv_clk);
        PvtSolver::compute_az_el(sv_x, sv_y, sv_z, last_pvt_.x_ecef, last_pvt_.y_ecef, last_pvt_.z_ecef,
                                 last_pvt_.lat_deg, last_pvt_.lon_deg, az, el);
        dst.el_deg = (float)el;
        dst.az_deg = (float)az;
    }
    obs_pkt.num_svs = sv_cnt;
    net_if_.broadcast_sync_obs(obs_pkt, latched_epoch_ms);
    bin_log_.write_record(PKT_TYPE_SYNC_OBS, latched_epoch_ms, &obs_pkt, (uint16_t)sizeof(obs_pkt));

    // 0x13: SENSOR_STATUS (1 Hz UDP NI + .bin)
    if ((pvt_fix_counter_ % 5U) == 1U) {
        SWV ver = Version::get();
        l1if_sensor_status_t st{};
        st.epoch_counter_ms = latched_epoch_ms;
        st.fault_mask       = (last_pvt_.num_waas == 0 ? L1IF_FAULT_NO_WAAS : 0U) |
                              (last_pvt_.num_sats < 4 ? L1IF_FAULT_LOW_SVS : 0U) |
                              (ConstellationManager::getInstance().getAlmanacCount() < 24 ? L1IF_FAULT_ALM_INCOMP : 0U);
        st.start_mode       = (uint8_t)start_mode_;
        st.search_paradigm  = (uint8_t)search_mgr_.get_paradigm();
        st.is_scanning      = search_mgr_.is_scanning() ? 1U : 0U;
        st.search_ms        = (uint8_t)search_mgr_.get_search_ms();
        st.active_channels  = (uint8_t)active_channels;
        st.almanac_count    = (uint8_t)ConstellationManager::getInstance().getAlmanacCount();
        st.pps_jammed       = pps_disc_.pps_jammed ? 1U : 0U;
        st.rtcm_frames_ok   = net_if_.get_rtcm_frame_count();
        st.last_rtcm_type   = net_if_.get_last_rtcm_type();
        std::snprintf(st.sw_git_ci, sizeof(st.sw_git_ci), "%.11s", ver.GitCI);
        std::snprintf(st.drv_git_ci, sizeof(st.drv_git_ci), "%.11s", ver.DrvGitCI);
        std::snprintf(st.gw_git_ci, sizeof(st.gw_git_ci), "%.15s", ver.GwGitCI);
        net_if_.broadcast_sensor_status(st, latched_epoch_ms);
        bin_log_.write_record(PKT_TYPE_SENSOR_STATUS, latched_epoch_ms, &st, (uint16_t)sizeof(st));
    }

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
