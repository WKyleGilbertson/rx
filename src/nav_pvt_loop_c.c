#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "nav_engine_c.h"
#include "constellation_c.h"
#include "ephemeris_math_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static void format_gps_iso8601_ms(uint32_t gps_week_mod1024, double tow_sec, char *out, size_t cap) {
    if (gps_week_mod1024 == 0U || tow_sec <= 0.0) {
        snprintf(out, cap, "YYYY-MM-DDTHH:MM:SS.sssZ (WAITING FOR TIME LOCK)");
        return;
    }
    uint32_t full_week = (gps_week_mod1024 < 1024U) ? (gps_week_mod1024 + 2048U) : gps_week_mod1024;
    int64_t leap_seconds = 18LL;
    double utc_bias_sec = 0.0;
    l1if_c_utc_page_t utc_p;
    l1if_c_constellation_get_utc(&utc_p);
    if (utc_p.is_valid && utc_p.dt_ls > 0) {
        leap_seconds = (int64_t)utc_p.dt_ls;
        utc_bias_sec = utc_p.a0;
    }
    double corr_tow = tow_sec - utc_bias_sec;
    double int_sec_d = floor(corr_tow);
    int ms = (int)llround((corr_tow - int_sec_d) * 1000.0);
    if (ms >= 1000) { ms -= 1000; int_sec_d += 1.0; }
    time_t utc_sec = (time_t)(315964800LL + ((int64_t)full_week * 604800LL) + (int64_t)int_sec_d - leap_seconds);
    struct tm tm_utc;
    gmtime_r(&utc_sec, &tm_utc);
    char tbuf[32];
    strftime(tbuf, sizeof(tbuf), "%Y-%m-%dT%H:%M:%S", &tm_utc);
    snprintf(out, cap, "%s.%03dZ", tbuf, ms);
}

void l1if_c_nav_engine_process_5hz_pvt(l1if_c_nav_engine_t *eng,
                                       const l1if_c_sat_obs_t *pvt_obs,
                                       size_t n_obs,
                                       uint64_t latched_epoch_ms,
                                       int active_channels) {
    if (!eng) return;
    if (!pvt_obs || n_obs < 4U) {
        l1if_c_lpv_hysteresis_reset_hold(&eng->lpv_hyst);
        eng->last_pvt.num_sats = (int)n_obs;
        int64_t now_s = l1if_c_mono_sec();
        if (now_s - eng->last_low_log_sec >= 3) {
            eng->last_low_log_sec = now_s;
            char low_buf[192];
            snprintf(low_buf, sizeof(low_buf), "[DBG] No PVT fix: pvt_obs=%zu (<4), active_ch=%d",
                     n_obs, active_channels);
            l1if_c_nav_engine_dbg_log(low_buf, eng);
        }
        return;
    }

    l1if_c_pvt_sol_t cand;
    l1if_c_pvt_solve(pvt_obs, n_obs, &eng->last_pvt, &cand);
    if (!cand.valid) {
        l1if_c_lpv_hysteresis_reset_hold(&eng->lpv_hyst);
        int gps_cnt = 0;
        for (size_t i = 0; i < n_obs; ++i) if (!pvt_obs[i].is_sbas) gps_cnt++;
        bool pure_pdop_reject = ((cand.pdop >= 10.0 || (cand.num_sats == 4 && cand.pdop > 8.0)) && cand.pdop < 99.0);
        if (gps_cnt >= 4 && !pure_pdop_reject) eng->consecutive_pvt_rejections++;

        int64_t now_s = l1if_c_mono_sec();
        if (now_s - eng->last_rej_log_sec >= 3) {
            eng->last_rej_log_sec = now_s;
            const char *drop = l1if_c_obs_drop_diag();
            char skip_buf[320];
            snprintf(skip_buf, sizeof(skip_buf),
                     "[DBG] PVT rejected: obs=%zu, gps=%d, sol_sats=%d (waas=%d), pdop=%.2f, streak=%d%s%s",
                     n_obs, gps_cnt, cand.num_sats, cand.num_waas, cand.pdop,
                     eng->consecutive_pvt_rejections,
                     (drop && drop[0]) ? " | sat_gate_drops:" : "",
                     (drop && drop[0]) ? drop : "");
            l1if_c_nav_engine_dbg_log(skip_buf, eng);
            if (!eng->replay_mode) l1if_c_nav_engine_emit_debug_msg(eng, L1IF_DBG_LEVEL_WARN, 1U, skip_buf);
        }
        if (!eng->last_pvt.valid) eng->last_pvt.num_sats = (int)n_obs;
        if (eng->consecutive_pvt_rejections >= 40) {
            eng->last_pvt.valid = false;
            eng->last_pvt.vel_valid = false;
            eng->last_pvt.num_used_prns = 0U;
            eng->last_pvt.num_sats = (int)n_obs;
            l1if_c_pvt_reset_ekf();
            l1if_c_lpv_hysteresis_reset(&eng->lpv_hyst);
            eng->consecutive_pvt_rejections = 0;
            l1if_c_nav_engine_ui_log("[-] WARNING: PVT Integrity lost. Resetting EKF & re-syncing channels.", eng);
            l1if_c_nav_engine_dbg_log("[-] WARNING: PVT Integrity lost. Resetting EKF state.", eng);
        }
        return;
    }

    eng->consecutive_pvt_rejections = 0;
    l1if_c_waas_pl_t pl_in = {
        .valid = true, .hpl_sbas_m = cand.hpl_sbas_m, .vpl_sbas_m = cand.vpl_sbas_m,
        .hpl_sbas_valid = cand.hpl_sbas_valid, .vpl_sbas_valid = cand.vpl_sbas_valid,
        .beta2_valid = cand.beta2_valid, .beta3_valid = cand.beta3_valid,
        .phase_of_flight = cand.phase_of_flight
    };
    l1if_c_lpv_hysteresis_apply(&eng->lpv_hyst, &pl_in, l1if_c_obs_get_waas_mode());
    cand.beta3_valid = pl_in.beta3_valid;
    cand.phase_of_flight = pl_in.phase_of_flight;

    bool first_fix = !(eng->last_pvt.valid && eng->last_pvt.rx_tow_sec > 0.0);
    if (fabs(cand.latch_offset_ms) >= 1.5) {
        int64_t shift_ms = llround(cand.latch_offset_ms);
        eng->target_epoch_mod200 = (uint64_t)((((int64_t)latched_epoch_ms + shift_ms) % 200LL + 200LL) % 200LL);
    }

    if (cand.vel_valid && fabs(cand.clock_drift_ppb) < 5000.0) {
        if (!first_fix) cand.clock_drift_ppb = 0.85 * eng->last_pvt.clock_drift_ppb + 0.15 * cand.clock_drift_ppb;
    } else {
        cand.clock_drift_ppb = eng->last_pvt.clock_drift_ppb;
    }

    if (eng->latest_gps_week > 0U && eng->last_pvt.valid &&
        eng->last_pvt.rx_tow_sec > 600000.0 && cand.rx_tow_sec < 4800.0) {
        eng->latest_gps_week = (eng->latest_gps_week + 1U) & 0x3FFU;
    }
    eng->last_pvt = cand;
    eng->pvt_fix_counter++;

    int leap_secs = 18;
    l1if_c_utc_page_t utc_params;
    l1if_c_constellation_get_utc(&utc_params);
    if (utc_params.is_valid && utc_params.dt_ls > 0) leap_secs = utc_params.dt_ls;

    if (!eng->replay_mode && eng->latest_gps_week > 0U && eng->last_pvt.rx_tow_sec > 0.0) {
        bool was_jammed = eng->pps_disc.pps_jammed;
        double step_err_sec = 0.0;
        bool stepped = hal_time_discipline_pps_and_rtc(
            eng->spc_fd, &eng->pps_disc, eng->latest_gps_week,
            eng->last_pvt.rx_tow_sec, eng->last_pvt.clock_bias_m,
            eng->last_pvt.clock_drift_ppb, eng->last_pvt.pdop,
            leap_secs, eng->snap.epoch_counter_ms, latched_epoch_ms, &step_err_sec);
        if (!was_jammed && eng->pps_disc.pps_jammed) {
            const char *m = "[+] Hardware 1PPS jam-synced to GPS UTC second rollover";
            l1if_c_nav_engine_ui_log(m, eng);
            l1if_c_nav_engine_dbg_log(m, eng);
        }
        if (stepped) {
            char t_msg[128];
            snprintf(t_msg, sizeof(t_msg), "[+] Steered System & RTC Clock by %+.3f s to GPS UTC", step_err_sec);
            l1if_c_nav_engine_ui_log(t_msg, eng);
            l1if_c_nav_engine_dbg_log(t_msg, eng);
        }
    }

    char prn_list[64];
    prn_list[0] = '\0';
    size_t plen = 0U;
    for (size_t i = 0; i < eng->last_pvt.num_used_prns && plen + 5U < sizeof(prn_list); ++i) {
        int wn = snprintf(prn_list + plen, sizeof(prn_list) - plen, "%s%u",
                          i == 0U ? "" : ",", (unsigned)eng->last_pvt.used_prns[i]);
        if (wn > 0) plen += (size_t)wn;
    }
    char iso_time[64], pvt_log[320];
    format_gps_iso8601_ms(eng->latest_gps_week, eng->last_pvt.rx_tow_sec, iso_time, sizeof(iso_time));
    double clk_bias_ms = (eng->last_pvt.clock_bias_m / L1IF_C_MPS) * 1000.0;
    snprintf(pvt_log, sizeof(pvt_log),
             "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f) [%s]: Lat %.6f, Lon %.6f, Alt %.1f m | Spd: %.2f m/s, Hdg: %.1f\xC2\xB0, VUp: %.2f m/s | ClkBias: %+.4f ms | Drift: %+.1f ppb | PRNs:[%s]",
             eng->last_pvt.num_sats, eng->last_pvt.num_waas, eng->last_pvt.pdop, iso_time,
             eng->last_pvt.lat_deg, eng->last_pvt.lon_deg, eng->last_pvt.alt_m,
             eng->last_pvt.speed_mps, eng->last_pvt.heading_deg, eng->last_pvt.v_up_mps,
             clk_bias_ms, eng->last_pvt.clock_drift_ppb, prn_list);
    l1if_c_nav_engine_dbg_log(pvt_log, eng);

    l1if_c_net_broadcast_pvt_json(&eng->net_if, (int)eng->latest_gps_week, eng->last_pvt.rx_tow_sec,
                                  eng->last_pvt.lat_deg, eng->last_pvt.lon_deg, eng->last_pvt.alt_m,
                                  eng->last_pvt.v_north_mps, eng->last_pvt.v_east_mps, eng->last_pvt.v_up_mps,
                                  eng->last_pvt.clock_bias_m, eng->last_pvt.clock_drift_ppb,
                                  eng->last_pvt.num_sats, 0U, 0U);

    l1if_nav_pvt_bin_t pvt_bin;
    memset(&pvt_bin, 0, sizeof(pvt_bin));
    pvt_bin.nav_state = (eng->last_pvt.beta3_valid || eng->last_pvt.beta2_valid || eng->last_pvt.hpl_sbas_valid || eng->last_pvt.num_waas > 0)
                            ? L1IF_NAV_STATE_SBAS
                            : (!eng->last_pvt.provisional ? L1IF_NAV_STATE_RAIM : L1IF_NAV_STATE_3D_NOINT);
    pvt_bin.phase_of_flight = eng->last_pvt.phase_of_flight;
    pvt_bin.valid_mask = L1IF_PVT_VALID_TOF | L1IF_PVT_VALID_LLA | L1IF_PVT_VALID_ALT |
                         (eng->last_pvt.vel_valid ? (L1IF_PVT_VALID_HVEL | L1IF_PVT_VALID_VVEL) : 0U) |
                         (eng->latest_gps_week > 0U ? L1IF_PVT_VALID_UTC : 0U) |
                         (eng->last_pvt.hpl_sbas_valid ? L1IF_PVT_VALID_HPL_SBAS : 0U) |
                         (eng->last_pvt.vpl_sbas_valid ? L1IF_PVT_VALID_VPL_SBAS : 0U);
    pvt_bin.gps_week = eng->latest_gps_week;
    pvt_bin.rx_tow_sec = eng->last_pvt.rx_tow_sec;
    pvt_bin.x_ecef = eng->last_pvt.x_ecef; pvt_bin.y_ecef = eng->last_pvt.y_ecef; pvt_bin.z_ecef = eng->last_pvt.z_ecef;
    pvt_bin.lat_deg = eng->last_pvt.lat_deg; pvt_bin.lon_deg = eng->last_pvt.lon_deg; pvt_bin.alt_m = eng->last_pvt.alt_m;
    pvt_bin.v_east_mps = (float)eng->last_pvt.v_east_mps; pvt_bin.v_north_mps = (float)eng->last_pvt.v_north_mps;
    pvt_bin.v_up_mps = (float)eng->last_pvt.v_up_mps; pvt_bin.speed_mps = (float)eng->last_pvt.speed_mps;
    pvt_bin.heading_deg = (float)eng->last_pvt.heading_deg;
    pvt_bin.clock_bias_m = eng->last_pvt.clock_bias_m;
    pvt_bin.clock_drift_ppb = (float)eng->last_pvt.clock_drift_ppb;
    pvt_bin.hdop = (float)eng->last_pvt.hdop; pvt_bin.vdop = (float)eng->last_pvt.vdop;
    pvt_bin.pdop = (float)eng->last_pvt.pdop; pvt_bin.wsse = (float)eng->last_pvt.wsse;
    pvt_bin.hpl_m = (float)eng->last_pvt.hpl_sbas_m; pvt_bin.vpl_m = (float)eng->last_pvt.vpl_sbas_m;
    pvt_bin.num_sats = (uint8_t)eng->last_pvt.num_sats;
    pvt_bin.num_waas = (uint8_t)eng->last_pvt.num_waas;
    l1if_c_net_broadcast_pvt_bin(&eng->net_if, &pvt_bin, latched_epoch_ms);
    l1if_c_binlog_write_record(&eng->bin_log, PKT_TYPE_NAV_PVT_BIN, latched_epoch_ms, &pvt_bin, (uint16_t)sizeof(pvt_bin));

    l1if_sync_obs_t obs_pkt;
    memset(&obs_pkt, 0, sizeof(obs_pkt));
    obs_pkt.gps_week = eng->latest_gps_week;
    obs_pkt.rx_tow_sec = eng->last_pvt.rx_tow_sec;
    obs_pkt.clock_bias_m = eng->last_pvt.clock_bias_m;
    uint8_t sv_cnt = 0U;
    for (size_t i = 0; i < n_obs && sv_cnt < L1IF_PROTO_MAX_CH; ++i) {
        const l1if_c_sat_obs_t *o = &pvt_obs[i];
        l1if_sync_obs_sv_t *dst = &obs_pkt.svs[sv_cnt++];
        bool used = false;
        for (size_t k = 0; k < eng->last_pvt.num_used_prns; ++k) {
            if ((int)eng->last_pvt.used_prns[k] == o->prn) { used = true; break; }
        }
        dst->prn = (uint8_t)o->prn;
        dst->flags = (uint8_t)((o->adr_valid ? L1IF_OBS_FLAG_ADR_VALID : 0U) |
                               (o->cycle_slip ? L1IF_OBS_FLAG_CYC_SLIP : 0U) |
                               (o->is_sbas ? L1IF_OBS_FLAG_IS_SBAS : 0U) |
                               (used ? L1IF_OBS_FLAG_USED_IN_PVT : 0U));
        dst->cn0_dbhz = (float)o->cn0_dbhz;
        dst->lock_time_ms = o->lock_time_ms;
        dst->pseudorange_m = l1if_c_wrap_week_crossover(eng->last_pvt.rx_tow_sec - o->tx_time_sec) * L1IF_C_MPS;
        dst->carrier_phase_cycles = o->carrier_phase_cycles;
        dst->doppler_hz = (float)o->doppler_hz;
        double sv_x = 0.0, sv_y = 0.0, sv_z = 0.0, sv_clk = 0.0, az = 0.0, el = 0.0;
        if (o->is_sbas) {
            l1if_c_waas_ephem_t mw;
            l1if_c_waas_to_math_ephem(&o->waas_eph, &mw);
            l1if_c_compute_waas_pos_clock(&mw, o->tx_time_sec, &sv_x, &sv_y, &sv_z, &sv_clk);
        } else {
            l1if_c_ephem_t me;
            l1if_c_gps_to_math_ephem(&o->eph, &me);
            l1if_c_compute_sat_pos_clock(&me, o->tx_time_sec, &sv_x, &sv_y, &sv_z, &sv_clk);
        }
        l1if_c_compute_az_el(sv_x, sv_y, sv_z, eng->last_pvt.x_ecef, eng->last_pvt.y_ecef, eng->last_pvt.z_ecef,
                             eng->last_pvt.lat_deg, eng->last_pvt.lon_deg, &az, &el);
        dst->el_deg = (float)el;
        dst->az_deg = (float)az;
    }
    obs_pkt.num_svs = sv_cnt;
    l1if_c_net_broadcast_sync_obs(&eng->net_if, &obs_pkt, latched_epoch_ms);
    l1if_c_binlog_write_record(&eng->bin_log, PKT_TYPE_SYNC_OBS, latched_epoch_ms, &obs_pkt, (uint16_t)sizeof(obs_pkt));

    if (first_fix) {
        char fmsg[96];
        snprintf(fmsg, sizeof(fmsg), "[+] 3D NAVIGATION FIX LOCKED! (%d SVs)", eng->last_pvt.num_sats);
        l1if_c_nav_engine_ui_log(fmsg, eng);
    }

    if (!eng->replay_mode && (first_fix || (eng->pvt_fix_counter % 25ULL == 0ULL)) && eng->last_pvt.pdop < 6.0) {
        struct HotStartNavState nvs;
        memset(&nvs, 0, sizeof(nvs));
        nvs.magic = 0x484F5453U;
        nvs.last_lat_deg = eng->last_pvt.lat_deg;
        nvs.last_lon_deg = eng->last_pvt.lon_deg;
        nvs.last_alt_m = (float)eng->last_pvt.alt_m;
        nvs.tcxo_drift_ppb = (float)eng->last_pvt.clock_drift_ppb;
        if (eng->latest_gps_week > 0U) {
            uint32_t full_week = (eng->latest_gps_week < 1024U) ? (eng->latest_gps_week + 2048U) : eng->latest_gps_week;
            nvs.rtc_unix_sec = (uint32_t)(((int64_t)full_week * 604800LL) + (int64_t)eng->last_pvt.rx_tow_sec + 315964800LL - leap_secs);
        } else {
            nvs.rtc_unix_sec = (uint32_t)time(NULL);
        }
        hal_nvram_save(nvs);
    }
}
