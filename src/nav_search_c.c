#define _GNU_SOURCE
#include "nav_search_c.h"
#include "constellation_c.h"
#include "l1ifutil.h"
#include "search_manager_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

typedef struct {
    l1if_c_search_mgr_t *sm;
    l1if_c_log_fn ui_log_cb;
    l1if_c_log_fn debug_log_cb;
    void *log_ctx;
    bool use_targeted;
    int search_ms;
} scan_thread_args_t;

static scan_thread_args_t g_scan_args;

int64_t l1if_c_mono_sec(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec; }
int64_t l1if_c_mono_ms(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000L); }

void l1if_c_search_mgr_init(l1if_c_search_mgr_t *sm) {
    if (!sm) return;
    memset(sm, 0, sizeof(*sm));
    pthread_mutex_init(&sm->mtx, NULL);
    pthread_mutex_init(&sm->cooldown_mtx, NULL);
    sm->paradigm = L1IF_SEARCH_PARADIGM_OPEN_SKY;
    sm->last_scan_sec = l1if_c_mono_sec() - L1IF_SEARCH_SCAN_INTERVAL_SEC;
    sm->search_ms = 3;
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
    if (tracked_prns) {
        memcpy(sm->tracked_prns, tracked_prns, 256U);
        for (int i = 0; i < 256; ++i) if (tracked_prns[i]) cnt++;
    } else {
        memset(sm->tracked_prns, 0, 256U);
    }
    sm->tracked_count = cnt;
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

bool l1if_c_search_mgr_predict_az_el_doppler(uint8_t prn, double eval_tow,
                                             const l1if_c_pvt_sol_t *rx_pvt,
                                             double *az_deg, double *el_deg,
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
    return l1if_c_search_predict_az_el_doppler(
        &c_eph, eval_tow, rx_pvt->x_ecef, rx_pvt->y_ecef, rx_pvt->z_ecef,
        rx_pvt->lat_deg, rx_pvt->lon_deg, rx_pvt->clock_drift_ppb,
        az_deg, el_deg, doppler_hz);
}

void l1if_c_search_mgr_update_paradigm(l1if_c_search_mgr_t *sm, bool has_almanac_or_fix,
                                       l1if_c_log_fn ui_log_cb, l1if_c_log_fn debug_log_cb,
                                       void *log_ctx) {
    if (!sm) return;
    bool alm_ready = (l1if_c_constellation_get_almanac_count() >= 4) || has_almanac_or_fix;
    if (alm_ready && sm->has_rx_pos && sm->paradigm != L1IF_SEARCH_PARADIGM_TARGETED) {
        sm->paradigm = L1IF_SEARCH_PARADIGM_TARGETED;
        const char *m = "[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.";
        if (ui_log_cb) ui_log_cb(m, log_ctx);
        if (debug_log_cb) debug_log_cb(m, log_ctx);
        sm->last_scan_sec = l1if_c_mono_sec() - L1IF_SEARCH_SCAN_INTERVAL_SEC;
    } else if (!alm_ready) {
        sm->paradigm = L1IF_SEARCH_PARADIGM_OPEN_SKY;
    }
    if (atomic_load(&sm->scan_in_progress)) return;

    int64_t elapsed = l1if_c_mono_sec() - sm->last_scan_sec;
    pthread_mutex_lock(&sm->mtx);
    size_t tracked_cnt = sm->tracked_count;
    pthread_mutex_unlock(&sm->mtx);

    bool is_open_sky = (sm->paradigm == L1IF_SEARCH_PARADIGM_OPEN_SKY);
    if (l1if_c_search_should_trigger_scan(is_open_sky, has_almanac_or_fix, tracked_cnt, elapsed)) {
        l1if_c_search_mgr_trigger_scan(sm, ui_log_cb, debug_log_cb, log_ctx);
    }
}

static void insert_target_locked(l1if_c_search_mgr_t *sm, l1if_c_seed_target_t nt) {
    for (size_t i = 0; i < sm->target_count; ++i) {
        if (sm->targets[i].prn == nt.prn) { sm->targets[i] = nt; goto sort_t; }
    }
    if (sm->target_count < L1IF_SEARCH_MAX_TARGETS) sm->targets[sm->target_count++] = nt;
sort_t:
    for (size_t i = 1; i < sm->target_count; ++i) {
        l1if_c_seed_target_t key = sm->targets[i];
        size_t j = i;
        while (j > 0U && sm->targets[j - 1U].snr < key.snr) {
            sm->targets[j] = sm->targets[j - 1U];
            --j;
        }
        sm->targets[j] = key;
    }
}

static void *scan_thread_main(void *arg) {
    scan_thread_args_t a = *(scan_thread_args_t *)arg;
    pthread_setname_np(pthread_self(), "PCS");
    l1if_c_search_mgr_t *sm = a.sm;

    const struct ComplexSample *baseband = NULL;
    if (!l1if_c_acq_hw_capture(false, a.search_ms, &baseband) || !baseband) {
        const char *m = "[-] Native Scan failed: Baseband capture returned empty buffer";
        if (a.ui_log_cb) a.ui_log_cb(m, a.log_ctx);
        if (a.debug_log_cb) a.debug_log_cb(m, a.log_ctx);
        sm->last_scan_sec = l1if_c_mono_sec();
        atomic_store(&sm->scan_in_progress, false);
        return NULL;
    }

    const char *tbl_hdr = "PRN | Dop(Hz) | Bin  | Idx   | Phase   | Code NCO    | Chip | SNR";
    const char *tbl_div = "----+---------+------+-------+---------+-------------+------+------";
    if (a.ui_log_cb) { a.ui_log_cb(tbl_hdr, a.log_ctx); a.ui_log_cb(tbl_div, a.log_ctx); }
    if (a.debug_log_cb) { a.debug_log_cb(tbl_hdr, a.log_ctx); a.debug_log_cb(tbl_div, a.log_ctx); }

    l1if_c_pvt_sol_t local_pvt;
    bool tracked[256];
    pthread_mutex_lock(&sm->mtx);
    local_pvt = sm->rx_pvt;
    memcpy(tracked, sm->tracked_prns, 256U);
    size_t kept = 0U;
    for (size_t i = 0; i < sm->target_count; ++i) {
        if (tracked[sm->targets[i].prn]) sm->targets[kept++] = sm->targets[i];
    }
    sm->target_count = kept;
    pthread_mutex_unlock(&sm->mtx);

    int leap_secs = 18;
    l1if_c_utc_page_t utc;
    l1if_c_constellation_get_utc(&utc);
    if (utc.is_valid) leap_secs = utc.dt_ls;
    double eval_tow = l1if_c_search_resolve_eval_tow((double)time(NULL), leap_secs, false, 0.0);

    l1if_c_scan_candidate_t scan_list[40];
    size_t scan_cnt = 0U;
    bool pvt_has_tow = (local_pvt.valid && local_pvt.rx_tow_sec > 0.0);

    for (int prn = 1; prn <= 32; ++prn) {
        if (tracked[prn]) continue;
        int min_b = -20, max_b = 20;
        double score = 90.0;
        if (a.use_targeted) {
            double az = 0.0, pred_el = 0.0, pred_dop = 0.0;
            bool from_eph = false;
            if (l1if_c_search_mgr_predict_az_el_doppler((uint8_t)prn, eval_tow, &local_pvt,
                                                        &az, &pred_el, &pred_dop, &from_eph)) {
                if (!l1if_c_search_score_targeted_cand(pred_el, pred_dop, local_pvt.clock_drift_ppb,
                                                       pvt_has_tow, &score, &min_b, &max_b)) {
                    continue;
                }
            }
        }
        scan_list[scan_cnt++] = (l1if_c_scan_candidate_t){ prn, min_b, max_b, score };
    }
    if (a.use_targeted && scan_cnt > 0U) l1if_c_search_sort_scan_cands(scan_list, scan_cnt);

    if (atomic_load(&sm->waas_mode) != L1IF_WAAS_MODE_OFF) {
        const int w_prns[4] = { 131, 133, 135, 138 };
        for (int i = 0; i < 4; ++i) {
            if (!tracked[w_prns[i]] && scan_cnt < 40U) {
                scan_list[scan_cnt++] = (l1if_c_scan_candidate_t){ w_prns[i], -3, 3, 45.0 };
            }
        }
    }

    int valid_count = 0;
    for (size_t i = 0; i < scan_cnt; ++i) {
        l1if_c_acq_result_t res;
        l1if_c_acq_hw_acquire(scan_list[i].prn, scan_list[i].min_b, scan_list[i].max_b,
                              baseband, a.search_ms, &res);
        if (res.found && res.snr > 11.2f) {
            valid_count++;
            int bin = (int)llround(res.doppler_hz / 500.0);
            double phase = (double)res.sample_idx / L1IF_SAMPLES_PER_CHIP_D;
            pthread_mutex_lock(&sm->mtx);
            insert_target_locked(sm, (l1if_c_seed_target_t){ (uint8_t)scan_list[i].prn, res.doppler_hz, res.code_phase, res.snr });
            pthread_mutex_unlock(&sm->mtx);

            char line[128];
            snprintf(line, sizeof(line), "%3d | %+7.1f | %4d | %5d | %7.2f | %11.2f | %4d | %5.2f",
                     scan_list[i].prn, res.doppler_hz, bin, res.sample_idx, phase,
                     res.code_nco, res.optimal_chip, res.snr);
            if (a.ui_log_cb) a.ui_log_cb(line, a.log_ctx);
            if (a.debug_log_cb) a.debug_log_cb(line, a.log_ctx);
        }
    }

    if (a.ui_log_cb) a.ui_log_cb(tbl_div, a.log_ctx);
    if (a.debug_log_cb) a.debug_log_cb(tbl_div, a.log_ctx);
    char done_msg[96];
    if (valid_count > 0) snprintf(done_msg, sizeof(done_msg), "[+] Native Scan Complete. Streamed %d high-SNR targets.", valid_count);
    else snprintf(done_msg, sizeof(done_msg), "[-] Native Scan produced no new valid targets.");
    if (a.ui_log_cb) a.ui_log_cb(done_msg, a.log_ctx);
    if (a.debug_log_cb) a.debug_log_cb(done_msg, a.log_ctx);

    sm->last_scan_sec = l1if_c_mono_sec();
    atomic_store(&sm->scan_in_progress, false);
    return NULL;
}

void l1if_c_search_mgr_trigger_scan(l1if_c_search_mgr_t *sm, l1if_c_log_fn ui_log_cb,
                                    l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!sm) return;
    bool expected = false;
    if (!atomic_compare_exchange_strong(&sm->scan_in_progress, &expected, true)) return;

    bool use_targeted = (sm->paradigm == L1IF_SEARCH_PARADIGM_TARGETED && sm->has_rx_pos);
    char msg[128];
    snprintf(msg, sizeof(msg), "[*] Starting Native C11 %s (%d ms window)...",
             use_targeted ? "Almanac-Targeted Scan" : "Open-Sky Scan", sm->search_ms);
    if (ui_log_cb) ui_log_cb(msg, log_ctx);
    if (debug_log_cb) debug_log_cb(msg, log_ctx);

    g_scan_args = (scan_thread_args_t){ sm, ui_log_cb, debug_log_cb, log_ctx, use_targeted, sm->search_ms };
    pthread_t th;
    if (pthread_create(&th, NULL, scan_thread_main, &g_scan_args) == 0) pthread_detach(th);
    else atomic_store(&sm->scan_in_progress, false);
}

void l1if_c_search_mgr_set_waas_mode(l1if_c_search_mgr_t *sm, uint8_t mode) { if (sm) atomic_store(&sm->waas_mode, mode); }
uint8_t l1if_c_search_mgr_get_waas_mode(const l1if_c_search_mgr_t *sm) { return sm ? atomic_load(&sm->waas_mode) : L1IF_WAAS_MODE_BETA0; }
void l1if_c_search_mgr_cycle_search_ms(l1if_c_search_mgr_t *sm) { if (sm) sm->search_ms = l1if_c_search_next_ms_window(sm->search_ms); }
void l1if_c_search_mgr_set_prn_cooldown(l1if_c_search_mgr_t *sm, uint8_t prn) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx); sm->prn_cooldown_ms[prn] = l1if_c_mono_ms(); pthread_mutex_unlock(&sm->cooldown_mtx);
}
void l1if_c_search_mgr_set_prn_mask(l1if_c_search_mgr_t *sm, uint8_t prn, bool masked) {
    if (!sm) return;
    pthread_mutex_lock(&sm->cooldown_mtx); sm->masked_prns[prn] = masked; pthread_mutex_unlock(&sm->cooldown_mtx);
}
