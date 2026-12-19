#include "search_manager_c.h"
#include <math.h>
#include <string.h>

bool l1if_c_search_should_trigger_scan(bool is_open_sky, bool has_almanac_or_fix,
                                       size_t tracked_cnt, int64_t elapsed_sec) {
    if (is_open_sky) {
        int64_t interval = (tracked_cnt < 4U) ? 6 : ((tracked_cnt < 6U) ? 12 : 30);
        return (elapsed_sec >= interval && tracked_cnt < 8U);
    }
    if (tracked_cnt < 7U) {
        int64_t interval = (tracked_cnt < 5U) ? 8 : 15;
        return (elapsed_sec >= interval);
    }
    return (!has_almanac_or_fix && tracked_cnt < 8U && elapsed_sec >= 20);
}

l1if_c_pcs_scope_t l1if_c_search_select_scan_scope(const l1if_c_pcs_sched_in_t *in) {
    if (!in) return L1IF_PCS_SCOPE_NONE;

    int cap = in->gps_slot_cap;
    if (cap < 1) cap = 1;
    if (cap > L1IF_SEARCH_MAX_CH) cap = L1IF_SEARCH_MAX_CH;

    /* Scope 2: Wide fallback when Almanac is absent, stale, or rx position unknown */
    if (!in->has_almanac || !in->has_rx_pos || in->almanac_stale) {
        if (in->tracked_gps >= cap) return L1IF_PCS_SCOPE_NONE;
        int64_t interval = (in->tracked_gps < 4) ? 6 : ((in->tracked_gps < 6) ? 12 : 30);
        return (in->elapsed_sec >= interval) ? L1IF_PCS_SCOPE_WIDE : L1IF_PCS_SCOPE_NONE;
    }

    /* Valid, fresh Almanac & receiver position: prefer tiered Almanac PCS */
    if (in->eligible_alm_cands > 0) {
        bool has_open_slot = (in->tracked_gps < cap);
        bool keep_warm_backup = (in->tracked_gps < 7);
        if (!has_open_slot && !keep_warm_backup && !in->swap_candidate_ready) {
            return L1IF_PCS_SCOPE_NONE;
        }

        int64_t interval = 45;
        if (has_open_slot) interval = (in->tracked_gps < 5) ? 6 : 12;
        else if (in->swap_candidate_ready) interval = 25;

        if (in->elapsed_sec < interval) return L1IF_PCS_SCOPE_NONE;
        if (in->tracked_gps < 7 || in->scope0_miss_cands > 0) {
            return L1IF_PCS_SCOPE_DEEP_ALM;
        }
        return L1IF_PCS_SCOPE_FAST_ALM;
    }

    /* Predicted Almanac candidates exhausted: wide fallback only if short on GPS SVs */
    if (in->tracked_gps < cap && in->tracked_gps < 7) {
        int64_t wide_int = (in->tracked_gps < 4) ? 15 : 60;
        if (in->elapsed_sec >= 15 && in->wide_elapsed_sec >= wide_int) {
            return L1IF_PCS_SCOPE_WIDE;
        }
    }
    return L1IF_PCS_SCOPE_NONE;
}

l1if_c_pcs_scope_t l1if_c_search_cand_scope(l1if_c_pcs_scope_t scan_scope,
                                            int tracked_gps,
                                            uint8_t miss_count) {
    if (scan_scope == L1IF_PCS_SCOPE_WIDE) return L1IF_PCS_SCOPE_WIDE;
    if (tracked_gps < 7 || miss_count >= 1U) return L1IF_PCS_SCOPE_DEEP_ALM;
    return L1IF_PCS_SCOPE_FAST_ALM;
}

l1if_c_pcs_scope_cfg_t l1if_c_search_scope_params(l1if_c_pcs_scope_t scope,
                                                  int base_search_ms,
                                                  int max_ms) {
    if (max_ms < 2) max_ms = 2;
    if (base_search_ms < 2) base_search_ms = 2;
    if (base_search_ms > max_ms) base_search_ms = max_ms;

    l1if_c_pcs_scope_cfg_t cfg;
    cfg.scope = scope;
    if (scope == L1IF_PCS_SCOPE_DEEP_ALM) {
        int deep_ms = (base_search_ms >= 16) ? base_search_ms : 20;
        if (deep_ms > max_ms) deep_ms = max_ms;
        if (deep_ms < 12 && max_ms >= 12) deep_ms = 12;
        cfg.half_span_hz = 250.0;
        cfg.step_hz = 250.0;
        cfg.integration_ms = deep_ms;
        return cfg;
    }
    if (scope == L1IF_PCS_SCOPE_WIDE) {
        int wide_ms = (base_search_ms > 5) ? 5 : base_search_ms;
        cfg.half_span_hz = 10000.0;
        cfg.step_hz = 500.0;
        cfg.integration_ms = wide_ms;
        return cfg;
    }
    /* Default: Scope 0 (Fast Almanac, e.g., 5 ms) */
    int fast_ms = (base_search_ms > 6) ? 6 : base_search_ms;
    cfg.scope = L1IF_PCS_SCOPE_FAST_ALM;
    cfg.half_span_hz = 500.0;
    cfg.step_hz = 250.0;
    cfg.integration_ms = fast_ms;
    return cfg;
}

int64_t l1if_c_search_miss_cooldown_ms(uint8_t miss_count) {
    if (miss_count == 0U) return 0LL;
    if (miss_count == 1U) return 15000LL;
    if (miss_count == 2U) return 30000LL;
    if (miss_count == 3U) return 60000LL;
    if (miss_count == 4U) return 120000LL;
    return 240000LL;
}

bool l1if_c_search_prn_in_cooldown(int64_t last_fail_ms, uint8_t miss_count, int64_t now_ms) {
    if (last_fail_ms <= 0LL) return false;
    int64_t wait_ms = (miss_count == 0U) ? 30000LL : l1if_c_search_miss_cooldown_ms(miss_count);
    int64_t dt = now_ms - last_fail_ms;
    return (dt >= 0LL && dt < wait_ms);
}

bool l1if_c_search_score_candidate_geom(double pred_el_deg, double pred_az_deg,
                                        double el_rate_dps,
                                        const double *tracked_az_deg, size_t n_tracked_az,
                                        double *out_score) {
    if (pred_el_deg < L1IF_PCS_MIN_ALM_EL_DEG) return false;
    double score = pred_el_deg;
    if (el_rate_dps > 0.0) score += 15.0;
    if (tracked_az_deg && n_tracked_az > 0U) {
        double min_sep = 180.0;
        for (size_t i = 0; i < n_tracked_az; ++i) {
            double d = fabs(fmod(pred_az_deg - tracked_az_deg[i], 360.0));
            if (d > 180.0) d = 360.0 - d;
            if (d < min_sep) min_sep = d;
        }
        score += 0.25 * min_sep;
    }
    if (out_score) *out_score = score;
    return true;
}

bool l1if_c_search_score_targeted_cand(double pred_el_deg, double pred_dop_hz,
                                       double rx_clk_drift_ppb, bool pvt_has_tow,
                                       double *out_score, int *out_min_b, int *out_max_b) {
    if (pred_el_deg < L1IF_PCS_MIN_ALM_EL_DEG) return false;
    double radial_dop = pred_dop_hz + rx_clk_drift_ppb * 1.57542;
    double score = pred_el_deg + ((radial_dop > 150.0) ? 18.0 : 0.0);
    int center_bin = (int)round(pred_dop_hz / 500.0);
    int half_span = pvt_has_tow ? 1 : 2;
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
        while (j > 0U && cands[j - 1U].score < key.score) {
            cands[j] = cands[j - 1U];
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
        while (j > 0U && cands[j - 1U].score < key.score) {
            cands[j] = cands[j - 1U];
            --j;
        }
        cands[j] = key;
    }
}

int l1if_c_search_select_swap_victim(const l1if_c_tracked_sv_info_t ch[L1IF_SEARCH_MAX_CH],
                                     int pvt_svs,
                                     int gps_slot_cap,
                                     bool has_free_gps_slot,
                                     bool has_rising_cand,
                                     double best_rising_el_deg,
                                     int64_t now_sec,
                                     int64_t last_swap_sec) {
    if (!ch || has_free_gps_slot || !has_rising_cand) return -1;
    int min_pvt = (gps_slot_cap > L1IF_PCS_SWAP_MIN_PVT) ? gps_slot_cap : L1IF_PCS_SWAP_MIN_PVT;
    if (pvt_svs < min_pvt) return -1;
    if (best_rising_el_deg < L1IF_PCS_SWAP_RISER_EL) return -1;
    if (last_swap_sec > 0 && (now_sec - last_swap_sec) < 30) return -1;

    int victim_ch = -1;
    double lowest_el = 90.0;
    for (int c = 0; c < L1IF_SEARCH_MAX_CH; ++c) {
        if (!ch[c].active || ch[c].prn < 1U || ch[c].prn > 32U) continue;
        if (ch[c].tracked_ms <= 45000U || !ch[c].has_el) continue;
        if (ch[c].el_deg >= L1IF_PCS_SWAP_VICTIM_EL) continue;
        if (ch[c].el_rate_dps >= 0.0) continue;
        if ((best_rising_el_deg - ch[c].el_deg) < L1IF_PCS_SWAP_EL_MARGIN) continue;
        if (ch[c].el_deg < lowest_el) {
            lowest_el = ch[c].el_deg;
            victim_ch = c;
        }
    }
    return victim_ch;
}

void l1if_c_pcs_cache_reset(l1if_c_pcs_cache_t *cache) {
    if (!cache) return;
    memset(cache, 0, sizeof(*cache));
}

void l1if_c_pcs_cache_record_hit(l1if_c_pcs_cache_t *cache, uint8_t prn,
                                 float doppler_hz, float pcs_snr,
                                 uint8_t scope, int64_t now_ms) {
    if (!cache || prn == 0U) return;
    l1if_c_pcs_hit_t *e = &cache->entries[prn];
    e->valid = true;
    e->scope = (scope <= 2U) ? scope : 2U;
    e->doppler_hz = doppler_hz;
    e->pcs_snr = pcs_snr;
    e->detected_ms = now_ms;
}

void l1if_c_pcs_cache_clear_prn(l1if_c_pcs_cache_t *cache, uint8_t prn) {
    if (!cache || prn == 0U) return;
    memset(&cache->entries[prn], 0, sizeof(cache->entries[prn]));
}

bool l1if_c_pcs_cache_get(const l1if_c_pcs_cache_t *cache, uint8_t prn,
                          int64_t now_ms, l1if_c_pcs_hit_t *out_hit) {
    if (!cache || prn == 0U) return false;
    const l1if_c_pcs_hit_t *e = &cache->entries[prn];
    if (!e->valid) return false;
    int64_t age_ms = now_ms - e->detected_ms;
    if (age_ms < 0LL || age_ms >= L1IF_PCS_CACHE_TTL_MS) return false;
    if (out_hit) *out_hit = *e;
    return true;
}

bool l1if_c_sky_sv_apply_pcs(l1if_sky_sv_t *sv,
                             const l1if_c_pcs_cache_t *cache,
                             int64_t now_ms) {
    if (!sv || !cache) return false;
    if ((sv->flags & L1IF_SKY_FLAG_TRACKED) != 0U) return false;
    l1if_c_pcs_hit_t hit;
    if (!l1if_c_pcs_cache_get(cache, sv->prn, now_ms, &hit)) return false;
    sv->flags |= L1IF_SKY_FLAG_HAS_PCS;
    sv->pcs_scope = hit.scope;
    sv->pcs_doppler_hz = hit.doppler_hz;
    sv->pcs_snr = hit.pcs_snr;
    return true;
}
