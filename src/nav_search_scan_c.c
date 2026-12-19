#define _GNU_SOURCE
#include "nav_search_c.h"
#include "l1ifutil.h"
#include <stdio.h>
#include <string.h>

#define L1IF_PCS_MAX_ALM_PER_SCAN 8U

typedef struct {
    l1if_c_search_mgr_t *sm;
    l1if_c_log_fn ui_log_cb;
    l1if_c_log_fn debug_log_cb;
    void *log_ctx;
    l1if_c_pcs_scope_t scope;
    int search_ms;
} scan_thread_args_t;

static scan_thread_args_t g_scan_args;

static void insert_target_locked(l1if_c_search_mgr_t *sm, l1if_c_seed_target_t nt) {
    for (size_t i = 0; i < sm->target_count; ++i) {
        if (sm->targets[i].prn == nt.prn) { sm->targets[i] = nt; goto sort_t; }
    }
    if (sm->target_count < L1IF_SEARCH_MAX_TARGETS) sm->targets[sm->target_count++] = nt;
sort_t:
    for (size_t i = 1U; i < sm->target_count; ++i) {
        l1if_c_seed_target_t key = sm->targets[i];
        size_t j = i;
        while (j > 0U && sm->targets[j - 1U].score < key.score) {
            sm->targets[j] = sm->targets[j - 1U];
            --j;
        }
        sm->targets[j] = key;
    }
}

static size_t build_scan_candidates(l1if_c_search_mgr_t *sm, l1if_c_pcs_scope_t scope,
                                    const l1if_c_pvt_sol_t *local_pvt,
                                    const bool tracked[256], int tracked_gps,
                                    double eval_tow,
                                    l1if_c_scan_candidate_t scan_list[40]) {
    double tracked_az[L1IF_SEARCH_MAX_CH];
    size_t n_tracked_az = 0U;
    if (scope != L1IF_PCS_SCOPE_WIDE) {
        for (int p = 1; p <= 32 && n_tracked_az < L1IF_SEARCH_MAX_CH; ++p) {
            if (!tracked[p]) continue;
            double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0;
            bool fe = false;
            if (l1if_c_search_mgr_predict_az_el_rate_doppler((uint8_t)p, eval_tow, local_pvt,
                                                             &az, &el, &rate, &dop, &fe)) {
                tracked_az[n_tracked_az++] = az;
            }
        }
    }

    size_t scan_cnt = 0U;
    int64_t now_ms = l1if_c_mono_ms();
    pthread_mutex_lock(&sm->cooldown_mtx);
    for (int prn = 1; prn <= 32 && scan_cnt < 36U; ++prn) {
        if (tracked[prn] || sm->masked_prns[prn]) continue;
        uint8_t misses = sm->prn_miss_count[prn];
        if (scope != L1IF_PCS_SCOPE_WIDE &&
            l1if_c_search_prn_in_cooldown(sm->prn_cooldown_ms[prn], misses, now_ms)) {
            continue;
        }
        l1if_c_scan_candidate_t c;
        memset(&c, 0, sizeof(c));
        c.prn = prn; c.min_b = -20; c.max_b = 20; c.score = 90.0; c.miss_count = misses;
        if (scope != L1IF_PCS_SCOPE_WIDE) {
            double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0;
            bool fe = false;
            if (!l1if_c_search_mgr_predict_az_el_rate_doppler((uint8_t)prn, eval_tow, local_pvt,
                                                              &az, &el, &rate, &dop, &fe)) continue;
            if (!l1if_c_search_score_candidate_geom(el, az, rate, tracked_az, n_tracked_az, &c.score)) {
                continue;
            }
            c.center_dop_hz = dop; c.el_deg = el; c.el_rate_dps = rate;
            c.scope = (uint8_t)l1if_c_search_cand_scope(scope, tracked_gps, misses);
        } else {
            c.scope = (uint8_t)L1IF_PCS_SCOPE_WIDE;
        }
        scan_list[scan_cnt++] = c;
    }
    pthread_mutex_unlock(&sm->cooldown_mtx);

    if (scope != L1IF_PCS_SCOPE_WIDE && scan_cnt > 0U) {
        l1if_c_search_sort_scan_cands(scan_list, scan_cnt);
        if (scan_cnt > L1IF_PCS_MAX_ALM_PER_SCAN) scan_cnt = L1IF_PCS_MAX_ALM_PER_SCAN;
    }

    if (atomic_load(&sm->waas_mode) != L1IF_WAAS_MODE_OFF) {
        const int w_prns[4] = { 131, 133, 135, 138 };
        double tcxo_dop = -local_pvt->clock_drift_ppb * 1.57542;
        for (int i = 0; i < 4 && scan_cnt < 40U; ++i) {
            if (!tracked[w_prns[i]]) {
                l1if_c_scan_candidate_t wc;
                memset(&wc, 0, sizeof(wc));
                wc.prn = w_prns[i]; wc.min_b = -3; wc.max_b = 3; wc.score = 45.0;
                wc.center_dop_hz = tcxo_dop; wc.scope = (uint8_t)L1IF_PCS_SCOPE_FAST_ALM;
                scan_list[scan_cnt++] = wc;
            }
        }
    }
    return scan_cnt;
}

static void *scan_thread_main(void *arg) {
    scan_thread_args_t a = *(scan_thread_args_t *)arg;
    pthread_setname_np(pthread_self(), "PCS");
    l1if_c_search_mgr_t *sm = a.sm;

    l1if_c_pcs_scope_cfg_t cfg0 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_FAST_ALM, a.search_ms, L1IF_ACQ_MAX_MS);
    l1if_c_pcs_scope_cfg_t cfg1 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, a.search_ms, L1IF_ACQ_MAX_MS);
    l1if_c_pcs_scope_cfg_t cfg2 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_WIDE, a.search_ms, L1IF_ACQ_MAX_MS);

    l1if_c_pvt_sol_t local_pvt;
    bool tracked[256];
    int tracked_gps = 0;
    pthread_mutex_lock(&sm->mtx);
    local_pvt = sm->rx_pvt;
    memcpy(tracked, sm->tracked_prns, 256U);
    tracked_gps = sm->tracked_gps_count;
    size_t kept = 0U;
    for (size_t i = 0; i < sm->target_count; ++i) {
        if (tracked[sm->targets[i].prn]) sm->targets[kept++] = sm->targets[i];
    }
    sm->target_count = kept;
    pthread_mutex_unlock(&sm->mtx);

    double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&local_pvt);
    l1if_c_scan_candidate_t scan_list[40];
    size_t scan_cnt = build_scan_candidates(sm, a.scope, &local_pvt, tracked,
                                            tracked_gps, eval_tow, scan_list);

    int valid_count = 0;
    bool hw_ok = true;
    for (size_t i = 0; i < scan_cnt && hw_ok; ++i) {
        const l1if_c_scan_candidate_t *it = &scan_list[i];
        l1if_c_acq_result_t res;
        uint8_t used_scope = it->scope;
        int used_ms = cfg0.integration_ms;

        if (it->prn >= 120) {
            hw_ok = l1if_c_acq_hw_acquire_stream(it->prn, it->center_dop_hz, 1500.0, 500.0,
                                                 cfg0.integration_ms, NULL, &res);
        } else if (used_scope == (uint8_t)L1IF_PCS_SCOPE_WIDE) {
            used_ms = cfg2.integration_ms;
            hw_ok = l1if_c_acq_hw_acquire_stream(it->prn, 0.0, cfg2.half_span_hz, cfg2.step_hz,
                                                 cfg2.integration_ms, NULL, &res);
        } else if (used_scope == (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM) {
            used_ms = cfg1.integration_ms;
            hw_ok = l1if_c_acq_hw_acquire_stream(it->prn, it->center_dop_hz, cfg1.half_span_hz,
                                                 cfg1.step_hz, cfg1.integration_ms, NULL, &res);
        } else {
            used_ms = cfg0.integration_ms;
            hw_ok = l1if_c_acq_hw_acquire_stream(it->prn, it->center_dop_hz, cfg0.half_span_hz,
                                                 cfg0.step_hz, cfg0.integration_ms, NULL, &res);
            if (hw_ok && !res.found) {
                used_scope = (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM;
                used_ms = cfg1.integration_ms;
                hw_ok = l1if_c_acq_hw_acquire_stream(it->prn, it->center_dop_hz, cfg1.half_span_hz,
                                                     cfg1.step_hz, cfg1.integration_ms, NULL, &res);
            }
        }
        if (!hw_ok) break;

        if (res.found) {
            valid_count++;
            int64_t det_ms = l1if_c_mono_ms();
            l1if_c_search_mgr_clear_prn_miss(sm, (uint8_t)it->prn);
            pthread_mutex_lock(&sm->mtx);
            insert_target_locked(sm, (l1if_c_seed_target_t){
                (uint8_t)it->prn, res.doppler_hz, res.code_phase, res.snr, it->score, used_scope
            });
            l1if_c_pcs_cache_record_hit(&sm->pcs_cache, (uint8_t)it->prn,
                                        (float)res.doppler_hz, (float)res.snr, used_scope, det_ms);
            pthread_mutex_unlock(&sm->mtx);
            char line[128];
            snprintf(line, sizeof(line), "[+] PCS S%u (%dms) PRN %3d | Dop %+7.1f Hz | Chip %4d | SNR %5.2f | El %.0f",
                     (unsigned)used_scope, used_ms, it->prn, res.doppler_hz, res.optimal_chip, res.snr, it->el_deg);
            if (a.ui_log_cb) a.ui_log_cb(line, a.log_ctx);
            if (a.debug_log_cb) a.debug_log_cb(line, a.log_ctx);
        } else {
            l1if_c_search_mgr_clear_pcs_hit(sm, (uint8_t)it->prn);
            if (it->prn >= 1 && it->prn <= 32) {
                l1if_c_search_mgr_record_prn_miss(sm, (uint8_t)it->prn);
            }
        }
    }

    int64_t done_s = l1if_c_mono_sec();
    sm->last_scan_sec = done_s;
    if (a.scope == L1IF_PCS_SCOPE_WIDE) sm->last_wide_scan_sec = done_s;
    char done_msg[96];
    if (!hw_ok) {
        snprintf(done_msg, sizeof(done_msg), "[-] PCS Scope %d aborted: /dev/uio_snap capture failed.", (int)a.scope);
    } else {
        snprintf(done_msg, sizeof(done_msg), "[+] PCS Scope %d complete: %d targets (%zu cands, %d/%d ms).",
                 (int)a.scope, valid_count, scan_cnt, cfg0.integration_ms, cfg1.integration_ms);
    }
    if (a.ui_log_cb) a.ui_log_cb(done_msg, a.log_ctx);
    if (a.debug_log_cb) a.debug_log_cb(done_msg, a.log_ctx);
    atomic_store(&sm->scan_in_progress, false);
    return NULL;
}

void l1if_c_search_mgr_trigger_scan_scope(l1if_c_search_mgr_t *sm, l1if_c_pcs_scope_t scope,
                                          l1if_c_log_fn ui_log_cb, l1if_c_log_fn debug_log_cb,
                                          void *log_ctx) {
    if (!sm || scope == L1IF_PCS_SCOPE_NONE) return;
    bool expected = false;
    if (!atomic_compare_exchange_strong(&sm->scan_in_progress, &expected, true)) return;

    const char *sname = (scope == L1IF_PCS_SCOPE_DEEP_ALM) ? "Deep Almanac PCS (S1)" :
                        (scope == L1IF_PCS_SCOPE_WIDE)     ? "Wide Fallback PCS (S2)" :
                                                             "Fast Almanac PCS (S0)";
    char msg[128];
    snprintf(msg, sizeof(msg), "[*] Starting %s...", sname);
    if (ui_log_cb) ui_log_cb(msg, log_ctx);
    if (debug_log_cb) debug_log_cb(msg, log_ctx);

    g_scan_args = (scan_thread_args_t){ sm, ui_log_cb, debug_log_cb, log_ctx, scope, sm->search_ms };
    pthread_t th;
    if (pthread_create(&th, NULL, scan_thread_main, &g_scan_args) == 0) pthread_detach(th);
    else atomic_store(&sm->scan_in_progress, false);
}

void l1if_c_search_mgr_trigger_scan(l1if_c_search_mgr_t *sm, l1if_c_log_fn ui_log_cb,
                                    l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!sm) return;
    l1if_c_pcs_scope_t scope = (sm->paradigm == L1IF_SEARCH_PARADIGM_TARGETED && sm->has_rx_pos)
                                   ? L1IF_PCS_SCOPE_DEEP_ALM : L1IF_PCS_SCOPE_WIDE;
    l1if_c_search_mgr_trigger_scan_scope(sm, scope, ui_log_cb, debug_log_cb, log_ctx);
}
