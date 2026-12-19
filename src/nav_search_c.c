#define _GNU_SOURCE
#include "nav_search_c.h"
#include "constellation_c.h"
#include "l1ifutil.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

int64_t l1if_c_mono_sec(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec; }
int64_t l1if_c_mono_ms(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000L); }

void l1if_c_search_mgr_init(l1if_c_search_mgr_t *sm) {
    if (!sm) return;
    memset(sm, 0, sizeof(*sm));
    pthread_mutex_init(&sm->mtx, NULL);
    pthread_mutex_init(&sm->cooldown_mtx, NULL);
    sm->paradigm = L1IF_SEARCH_PARADIGM_OPEN_SKY;
    int64_t now_s = l1if_c_mono_sec();
    sm->last_scan_sec = now_s - L1IF_SEARCH_SCAN_INTERVAL_SEC;
    sm->last_wide_scan_sec = now_s - L1IF_SEARCH_SCAN_INTERVAL_SEC;
    sm->search_ms = L1IF_ACQ_FAST_MS;
    atomic_store(&sm->scan_in_progress, false);
    atomic_store(&sm->waas_mode, L1IF_WAAS_MODE_BETA0);
    atomic_store(&sm->handoff_in_progress, false);
}

void l1if_c_search_mgr_destroy(l1if_c_search_mgr_t *sm) {
    if (!sm) return;
    pthread_mutex_destroy(&sm->mtx);
    pthread_mutex_destroy(&sm->cooldown_mtx);
}

void l1if_c_search_mgr_set_rx_state(l1if_c_search_mgr_t *sm,
                                    const l1if_c_pvt_sol_t *pvt,
                                    const bool tracked_prns[256]) {
    if (!sm || !pvt) return;
    pthread_mutex_lock(&sm->mtx);
    if (pvt->valid || pvt->lat_deg != 0.0) {
        double prev_tow = sm->rx_pvt.rx_tow_sec;
        sm->rx_pvt = *pvt;
        if (pvt->rx_tow_sec <= 0.0 && prev_tow > 0.0) sm->rx_pvt.rx_tow_sec = prev_tow;
        sm->has_rx_pos = true;
    }
    size_t cnt = 0U;
    int gps_cnt = 0;
    if (tracked_prns) {
        memcpy(sm->tracked_prns, tracked_prns, 256U);
        for (int i = 0; i < 256; ++i) {
            if (tracked_prns[i]) {
                cnt++;
                if (i >= 1 && i <= 32) gps_cnt++;
            }
        }
    } else {
        memset(sm->tracked_prns, 0, 256U);
    }
    sm->tracked_count = cnt;
    sm->tracked_gps_count = gps_cnt;
    pthread_mutex_unlock(&sm->mtx);
}

double l1if_c_search_mgr_resolve_eval_tow(const l1if_c_pvt_sol_t *pvt) {
    int leap_secs = 18;
    l1if_c_utc_page_t utc;
    l1if_c_constellation_get_utc(&utc);
    if (utc.is_valid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
    bool valid = pvt ? pvt->valid : false;
    double tow = pvt ? pvt->rx_tow_sec : 0.0;
    return l1if_c_search_resolve_eval_tow((double)time(NULL), leap_secs, valid, tow);
}

bool l1if_c_search_mgr_almanac_is_stale(double eval_tow) {
    int leap_secs = 18;
    l1if_c_utc_page_t utc;
    l1if_c_constellation_get_utc(&utc);
    if (utc.is_valid && utc.dt_ls > 0) leap_secs = utc.dt_ls;

    uint32_t cur_wk = 0U;
    time_t now_u = time(NULL);
    if (now_u > 1700000000L) {
        int64_t gps_sec = (int64_t)now_u - 315964800LL + (int64_t)leap_secs;
        cur_wk = (uint32_t)((gps_sec / 604800LL) & 0x3FFU);
    }

    int fresh_cnt = 0;
    for (int prn = 1; prn <= 32; ++prn) {
        l1if_c_almanac_t alm;
        if (!l1if_c_constellation_get_almanac(prn, &alm) || alm.health != 0U) continue;
        if (l1if_c_search_alm_is_fresh(alm.week, alm.toa, cur_wk, eval_tow)) fresh_cnt++;
    }
    return (fresh_cnt < 4);
}

bool l1if_c_search_mgr_predict_az_el_rate_doppler(uint8_t prn, double eval_tow,
                                                  const l1if_c_pvt_sol_t *rx_pvt,
                                                  double *az_deg, double *el_deg,
                                                  double *el_rate_dps,
                                                  double *doppler_hz, bool *from_eph) {
    if (from_eph) *from_eph = false;
    if (!rx_pvt || prn < 1U || prn > 32U) return false;

    l1if_c_ephem_t c_eph;
    memset(&c_eph, 0, sizeof(c_eph));
    bool got_eph = false;
    l1if_c_gps_ephem_t cand;
    if (l1if_c_constellation_get_ephem((int)prn, &cand) &&
        l1if_c_search_eph_is_fresh(cand.toe, eval_tow)) {
        l1if_c_gps_to_math_ephem(&cand, &c_eph);
        got_eph = true;
        if (from_eph) *from_eph = true;
    }
    if (!got_eph) {
        l1if_c_almanac_t alm;
        if (!l1if_c_constellation_get_almanac((int)prn, &alm) || alm.health != 0U) return false;
        c_eph.sqrta = alm.sqrta; c_eph.ecc = alm.ecc; c_eph.i0 = alm.i0;
        c_eph.omega0 = alm.omega0; c_eph.omega = alm.omega; c_eph.m0 = alm.m0;
        c_eph.omegaDot = alm.omega_dot; c_eph.toe = alm.toa; c_eph.toc = alm.toa;
        c_eph.af0 = alm.af0; c_eph.af1 = alm.af1;
    }
    return l1if_c_search_predict_az_el_rate_doppler(
        &c_eph, eval_tow, rx_pvt->x_ecef, rx_pvt->y_ecef, rx_pvt->z_ecef,
        rx_pvt->lat_deg, rx_pvt->lon_deg, rx_pvt->clock_drift_ppb,
        az_deg, el_deg, el_rate_dps, doppler_hz);
}

bool l1if_c_search_mgr_predict_az_el_doppler(uint8_t prn, double eval_tow,
                                             const l1if_c_pvt_sol_t *rx_pvt,
                                             double *az_deg, double *el_deg,
                                             double *doppler_hz, bool *from_eph) {
    return l1if_c_search_mgr_predict_az_el_rate_doppler(
        prn, eval_tow, rx_pvt, az_deg, el_deg, NULL, doppler_hz, from_eph);
}

void l1if_c_search_mgr_update_paradigm(l1if_c_search_mgr_t *sm, bool has_almanac_or_fix,
                                       l1if_c_log_fn ui_log_cb, l1if_c_log_fn debug_log_cb,
                                       void *log_ctx) {
    if (!sm) return;
    l1if_c_pvt_sol_t local_pvt;
    bool tracked[256];
    bool has_pos = false;
    int tracked_gps = 0;
    pthread_mutex_lock(&sm->mtx);
    local_pvt = sm->rx_pvt;
    memcpy(tracked, sm->tracked_prns, 256U);
    has_pos = sm->has_rx_pos;
    tracked_gps = sm->tracked_gps_count;
    pthread_mutex_unlock(&sm->mtx);

    double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&local_pvt);
    bool has_alm = (l1if_c_constellation_get_almanac_count() >= 4);
    bool alm_stale = !has_alm || l1if_c_search_mgr_almanac_is_stale(eval_tow);
    bool alm_ready = (has_alm && !alm_stale) || has_almanac_or_fix;
    if (alm_ready && has_pos && sm->paradigm != L1IF_SEARCH_PARADIGM_TARGETED) {
        sm->paradigm = L1IF_SEARCH_PARADIGM_TARGETED;
        const char *m = "[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.";
        if (ui_log_cb) ui_log_cb(m, log_ctx);
        if (debug_log_cb) debug_log_cb(m, log_ctx);
        sm->last_scan_sec = l1if_c_mono_sec() - L1IF_SEARCH_SCAN_INTERVAL_SEC;
    } else if (!alm_ready) {
        sm->paradigm = L1IF_SEARCH_PARADIGM_OPEN_SKY;
    }
    if (atomic_load(&sm->scan_in_progress)) return;

    int64_t now_ms = l1if_c_mono_ms();
    int64_t now_s = now_ms / 1000LL;
    int elig_cnt = 0, miss_cnt = 0;
    bool setting_tracked = false, rising_untracked = false;

    if (has_alm && !alm_stale && has_pos) {
        pthread_mutex_lock(&sm->cooldown_mtx);
        for (int p = 1; p <= 32; ++p) {
            double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0;
            bool fe = false;
            if (!l1if_c_search_mgr_predict_az_el_rate_doppler((uint8_t)p, eval_tow, &local_pvt,
                                                              &az, &el, &rate, &dop, &fe)) {
                continue;
            }
            if (tracked[p]) {
                if (el < L1IF_PCS_SWAP_VICTIM_EL && rate < 0.0) setting_tracked = true;
                continue;
            }
            if (sm->masked_prns[p]) continue;
            if (l1if_c_search_prn_in_cooldown(sm->prn_cooldown_ms[p], sm->prn_miss_count[p], now_ms)) {
                continue;
            }
            if (el >= L1IF_PCS_MIN_ALM_EL_DEG) {
                elig_cnt++;
                if (sm->prn_miss_count[p] >= 1U) miss_cnt++;
                if (el >= L1IF_PCS_SWAP_RISER_EL && rate > 0.0) rising_untracked = true;
            }
        }
        pthread_mutex_unlock(&sm->cooldown_mtx);
    }

    int gps_in_pvt = 0;
    if (local_pvt.valid) {
        for (size_t i = 0; i < local_pvt.num_used_prns; ++i) {
            if (local_pvt.used_prns[i] >= 1U && local_pvt.used_prns[i] <= 32U) gps_in_pvt++;
        }
    }
    int gps_cap = l1if_c_search_gps_slot_cap(atomic_load(&sm->waas_mode), tracked_gps);
    int min_swap_pvt = (gps_cap > L1IF_PCS_SWAP_MIN_PVT) ? gps_cap : L1IF_PCS_SWAP_MIN_PVT;
    l1if_c_pcs_sched_in_t sin = {
        .has_almanac = has_alm,
        .almanac_stale = alm_stale,
        .has_rx_pos = has_pos,
        .tracked_gps = tracked_gps,
        .gps_slot_cap = gps_cap,
        .eligible_alm_cands = elig_cnt,
        .scope0_miss_cands = miss_cnt,
        .swap_candidate_ready = (setting_tracked && rising_untracked && gps_in_pvt >= min_swap_pvt),
        .elapsed_sec = now_s - sm->last_scan_sec,
        .wide_elapsed_sec = now_s - sm->last_wide_scan_sec
    };
    l1if_c_pcs_scope_t scope = l1if_c_search_select_scan_scope(&sin);
    if (scope != L1IF_PCS_SCOPE_NONE) {
        l1if_c_search_mgr_trigger_scan_scope(sm, scope, ui_log_cb, debug_log_cb, log_ctx);
    }
}

void l1if_c_search_mgr_set_waas_mode(l1if_c_search_mgr_t *sm, uint8_t mode) { if (sm) atomic_store(&sm->waas_mode, mode); }
uint8_t l1if_c_search_mgr_get_waas_mode(const l1if_c_search_mgr_t *sm) { return sm ? atomic_load(&sm->waas_mode) : L1IF_WAAS_MODE_BETA0; }
void l1if_c_search_mgr_cycle_search_ms(l1if_c_search_mgr_t *sm) { if (sm) sm->search_ms = l1if_c_search_next_ms_window(sm->search_ms); }

void l1if_c_search_mgr_set_prn_cooldown(l1if_c_search_mgr_t *sm, uint8_t prn) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx);
    sm->prn_cooldown_ms[prn] = l1if_c_mono_ms();
    if (sm->prn_miss_count[prn] < 2U) sm->prn_miss_count[prn] = 2U;
    pthread_mutex_unlock(&sm->cooldown_mtx);
}

void l1if_c_search_mgr_record_prn_miss(l1if_c_search_mgr_t *sm, uint8_t prn) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx);
    sm->prn_cooldown_ms[prn] = l1if_c_mono_ms();
    if (sm->prn_miss_count[prn] < 8U) sm->prn_miss_count[prn]++;
    pthread_mutex_unlock(&sm->cooldown_mtx);
}

void l1if_c_search_mgr_clear_prn_miss(l1if_c_search_mgr_t *sm, uint8_t prn) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx);
    sm->prn_miss_count[prn] = 0U;
    sm->prn_cooldown_ms[prn] = 0LL;
    pthread_mutex_unlock(&sm->cooldown_mtx);
}

void l1if_c_search_mgr_set_prn_mask(l1if_c_search_mgr_t *sm, uint8_t prn, bool masked) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx);
    sm->masked_prns[prn] = masked;
    pthread_mutex_unlock(&sm->cooldown_mtx);
}

void l1if_c_search_mgr_reset_pcs_cache(l1if_c_search_mgr_t *sm) {
    if (!sm) return;
    pthread_mutex_lock(&sm->mtx);
    l1if_c_pcs_cache_reset(&sm->pcs_cache);
    pthread_mutex_unlock(&sm->mtx);
}

void l1if_c_search_mgr_record_pcs_hit(l1if_c_search_mgr_t *sm, uint8_t prn,
                                      float doppler_hz, float pcs_snr,
                                      uint8_t scope, int64_t now_ms) {
    if (!sm) return;
    pthread_mutex_lock(&sm->mtx);
    l1if_c_pcs_cache_record_hit(&sm->pcs_cache, prn, doppler_hz, pcs_snr, scope, now_ms);
    pthread_mutex_unlock(&sm->mtx);
}

void l1if_c_search_mgr_clear_pcs_hit(l1if_c_search_mgr_t *sm, uint8_t prn) {
    if (!sm) return;
    pthread_mutex_lock(&sm->mtx);
    l1if_c_pcs_cache_clear_prn(&sm->pcs_cache, prn);
    pthread_mutex_unlock(&sm->mtx);
}

bool l1if_c_search_mgr_apply_pcs_sky(l1if_c_search_mgr_t *sm, l1if_sky_sv_t *sv, int64_t now_ms) {
    if (!sm || !sv) return false;
    pthread_mutex_lock(&sm->mtx);
    bool ok = l1if_c_sky_sv_apply_pcs(sv, &sm->pcs_cache, now_ms);
    pthread_mutex_unlock(&sm->mtx);
    return ok;
}
