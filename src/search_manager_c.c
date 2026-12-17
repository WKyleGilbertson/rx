#include "search_manager_c.h"
#include "l1ifutil.h"
#include <math.h>

double l1if_c_search_resolve_eval_tow(double unix_now_sec, int leap_secs,
                                      bool pvt_valid, double pvt_tow_sec) {
    double sys_tow = fmod(unix_now_sec - 315964800.0 + (double)leap_secs, 604800.0);
    if (sys_tow < 0.0) sys_tow += 604800.0;
    double eval_tow = sys_tow;
    if (pvt_valid && pvt_tow_sec > 0.0) {
        double dt = fabs(sys_tow - pvt_tow_sec);
        if (dt > 302400.0) dt = 604800.0 - dt;
        if (dt < 30.0) eval_tow = pvt_tow_sec;
    }
    return eval_tow;
}

bool l1if_c_search_eph_is_fresh(uint32_t eph_toe, double eval_tow) {
    if (eval_tow <= 0.0) return true;
    double dt = fabs(l1if_c_wrap_week_crossover(eval_tow - (double)eph_toe));
    return (dt <= 10800.0);
}

bool l1if_c_search_predict_az_el_doppler(const l1if_c_ephem_t *eph, double eval_tow,
                                         double rx_x, double rx_y, double rx_z,
                                         double rx_lat_deg, double rx_lon_deg,
                                         double rx_clk_drift_ppb,
                                         double *out_az_deg, double *out_el_deg,
                                         double *out_doppler_hz) {
    if (!eph || !out_az_deg || !out_el_deg || !out_doppler_hz) return false;

    double x1 = 0.0, y1 = 0.0, z1 = 0.0, clk1 = 0.0;
    double x2 = 0.0, y2 = 0.0, z2 = 0.0, clk2 = 0.0;
    l1if_c_compute_sat_pos_clock(eph, eval_tow - 0.5, &x1, &y1, &z1, &clk1);
    l1if_c_compute_sat_pos_clock(eph, eval_tow + 0.5, &x2, &y2, &z2, &clk2);

    double sv_x = 0.5 * (x1 + x2), sv_y = 0.5 * (y1 + y2), sv_z = 0.5 * (z1 + z2);
    double vx = x2 - x1, vy = y2 - y1, vz = z2 - z1;

    l1if_c_compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z,
                         rx_lat_deg, rx_lon_deg, out_az_deg, out_el_deg);

    double dx = sv_x - rx_x, dy = sv_y - rx_y, dz = sv_z - rx_z;
    double range = sqrt(dx * dx + dy * dy + dz * dz);
    if (range < 1.0) return false;

    double v_radial = (vx * dx + vy * dy + vz * dz) / range;
    double tcxo_offset_hz = rx_clk_drift_ppb * 1.57542;
    *out_doppler_hz = (-v_radial / L1IF_L1_WAVELENGTH_M) - tcxo_offset_hz;
    return true;
}

int l1if_c_search_next_ms_window(int cur_ms) {
    if (cur_ms == 2) return 3;
    if (cur_ms == 3) return 5;
    if (cur_ms == 5) return 10;
    return 2;
}

bool l1if_c_search_should_trigger_scan(bool is_open_sky, bool has_almanac_or_fix,
                                       size_t tracked_cnt, int64_t elapsed_sec) {
    if (is_open_sky) {
        int64_t interval = (tracked_cnt < 4U) ? 6 : ((tracked_cnt < 6U) ? 12 : 30);
        return (elapsed_sec >= interval && tracked_cnt < 8U);
    }
    return (!has_almanac_or_fix && tracked_cnt < 6U && elapsed_sec >= 20);
}

bool l1if_c_search_score_targeted_cand(double pred_el_deg, double pred_dop_hz,
                                       double rx_clk_drift_ppb, bool pvt_has_tow,
                                       double *out_score, int *out_min_b, int *out_max_b) {
    if (pred_el_deg < 5.0) return false;
    double radial_dop = pred_dop_hz + rx_clk_drift_ppb * 1.57542;
    double score = pred_el_deg + ((radial_dop > 150.0) ? 18.0 : 0.0);
    int center_bin = (int)round(pred_dop_hz / 500.0);
    int half_span = pvt_has_tow ? 0 : 1;
    int min_b = center_bin - half_span;
    int max_b = center_bin + half_span;
    if (min_b < -20) min_b = -20;
    if (max_b > 20) max_b = 20;
    if (out_score) *out_score = score;
    if (out_min_b) *out_min_b = min_b;
    if (out_max_b) *out_max_b = max_b;
    return true;
}

void l1if_c_search_sort_scan_cands(l1if_c_scan_candidate_t *cands, size_t n) {
    if (!cands) return;
    for (size_t i = 1; i < n; ++i) {
        l1if_c_scan_candidate_t key = cands[i];
        size_t j = i;
        while (j > 0 && cands[j - 1].score < key.score) {
            cands[j] = cands[j - 1];
            --j;
        }
        cands[j] = key;
    }
}

void l1if_c_search_sort_mined_cands(l1if_c_mined_candidate_t *cands, size_t n) {
    if (!cands) return;
    for (size_t i = 1; i < n; ++i) {
        l1if_c_mined_candidate_t key = cands[i];
        size_t j = i;
        while (j > 0 && cands[j - 1].score < key.score) {
            cands[j] = cands[j - 1];
            --j;
        }
        cands[j] = key;
    }
}

l1if_c_search_waas_evict_t l1if_c_search_check_waas_slot_policy(
    uint8_t waas_mode,
    const uint8_t ch_prn[L1IF_SEARCH_MAX_CH],
    const bool ch_active[L1IF_SEARCH_MAX_CH],
    int cur_gps, int *out_ch, uint8_t *out_prn) {
    if (out_ch) *out_ch = -1;
    if (out_prn) *out_prn = 0U;
    if (!ch_prn || !ch_active) return L1IF_SEARCH_EVICT_NONE;

    if (waas_mode == 0U) {
        for (int c = 0; c < L1IF_SEARCH_MAX_CH; ++c) {
            if (ch_active[c] && ch_prn[c] >= 120U) {
                if (out_ch) *out_ch = c;
                if (out_prn) *out_prn = ch_prn[c];
                return L1IF_SEARCH_EVICT_WAAS_OFF;
            }
        }
        return L1IF_SEARCH_EVICT_NONE;
    }
    if (waas_mode == 1U && ch_active[6] && ch_prn[6] >= 120U) {
        if (out_ch) *out_ch = 6;
        if (out_prn) *out_prn = ch_prn[6];
        return L1IF_SEARCH_EVICT_WAAS_BETA0;
    }
    if (ch_active[7] && ch_prn[7] >= 1U && ch_prn[7] <= 32U && cur_gps >= 5) {
        if (out_ch) *out_ch = 7;
        if (out_prn) *out_prn = ch_prn[7];
        return L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS;
    }
    if (waas_mode >= 2U && cur_gps >= 6 && ch_active[6] && ch_prn[6] >= 1U && ch_prn[6] <= 32U) {
        if (out_ch) *out_ch = 6;
        if (out_prn) *out_prn = ch_prn[6];
        return L1IF_SEARCH_EVICT_GPS_CH6_FOR_WAAS2;
    }
    return L1IF_SEARCH_EVICT_NONE;
}

bool l1if_c_search_should_yield_waas2(bool has_live_pvt, int gps_in_pvt, int cur_gps, int cur_waas,
                                      bool high_el_waiting, bool ch6_is_waas,
                                      int64_t now_sec, int64_t *low_gps_since_sec) {
    if (!low_gps_since_sec) return false;
    bool need_gps_ch = has_live_pvt ? (gps_in_pvt < 5) : (cur_gps < 5);
    if (need_gps_ch && cur_waas >= 2 && high_el_waiting) {
        if (*low_gps_since_sec == 0) *low_gps_since_sec = now_sec;
    } else {
        *low_gps_since_sec = 0;
    }
    if (*low_gps_since_sec != 0 && (now_sec - *low_gps_since_sec) >= 15 && ch6_is_waas) {
        *low_gps_since_sec = 0;
        return true;
    }
    return false;
}

bool l1if_c_search_eval_gps_degraded_evict(uint32_t tracked_ms, bool has_el, double el_deg,
                                           double pred_dop_hz, double rx_clk_drift_ppb,
                                           bool high_el_waiting, int unused_sec,
                                           bool *out_below_mask) {
    if (out_below_mask) *out_below_mask = false;
    if (tracked_ms <= 45000U) return false;
    double eval_tcxo_hz = rx_clk_drift_ppb * 1.57542;
    bool is_receding = has_el && ((pred_dop_hz + eval_tcxo_hz) < -400.0);
    bool below_mask = has_el && (el_deg < 5.0 ||
                                 (unused_sec >= 15 && el_deg < 8.5) ||
                                 (el_deg < 9.0 && is_receding && high_el_waiting));
    bool unused_receding = (unused_sec >= 15 && tracked_ms > 60000U && high_el_waiting);
    if (out_below_mask) *out_below_mask = below_mask;
    return (below_mask || unused_receding);
}

int l1if_c_search_select_handoff_channel(uint8_t prn, uint8_t waas_mode,
                                         const bool ch_free[L1IF_SEARCH_MAX_CH],
                                         int active_gps, int active_waas) {
    if (!ch_free) return -1;
    if (prn >= 120U) {
        if (waas_mode == 0U) return -1;
        if (ch_free[7]) return 7;
        if (waas_mode >= 2U && ch_free[6] && active_waas < 2 && active_gps >= 5) return 6;
        return -1;
    }
    int max_gps_ch = L1IF_SEARCH_MAX_CH;
    if (waas_mode == 1U) max_gps_ch = 7;
    else if (waas_mode >= 2U) max_gps_ch = (active_gps < 5) ? 7 : 6;
    for (int c = 0; c < max_gps_ch; ++c) {
        if (ch_free[c]) return c;
    }
    return -1;
}

double l1if_c_search_propagate_code_phase(double code_phase_chips, double doppler_hz,
                                          double dt_sec, double *out_chip_shift) {
    double code_freq_hz       = L1IF_CODE_HZ + (doppler_hz / 1540.0);
    double chips_per_hw_epoch = code_freq_hz * L1IF_HW_EPOCH_SEC;
    double chip_drift_per_sec = (chips_per_hw_epoch - (double)L1IF_CA_CHIPS) / L1IF_HW_EPOCH_SEC;
    double chip_shift         = chip_drift_per_sec * dt_sec;
    double prop_chip          = fmod(round(code_phase_chips + chip_shift), (double)L1IF_CA_CHIPS);
    if (prop_chip < 0.0) prop_chip += (double)L1IF_CA_CHIPS;
    if (out_chip_shift) *out_chip_shift = chip_shift;
    return prop_chip;
}
