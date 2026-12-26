#include "nav_search_c.h"
#include "constellation_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    l1if_c_search_mgr_t *sm;
    l1if_c_seed_target_t target;
    int assigned_ch;
    int active_gps;
    uint8_t miss_count;
    ipc_queue_t *cmd_queue;
    l1if_c_log_fn ui_log_cb;
    void *log_ctx;
} handoff_thread_args_t;

static handoff_thread_args_t g_handoff_args;

static bool prn_tracked(const struct TrackingEpochSnapshot *snap, uint8_t prn) {
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (snap->channels[c].state != TRACKING_STATE_IDLE && snap->channels[c].prn == prn) {
            return true;
        }
    }
    return false;
}

static void sort_seed_targets(l1if_c_seed_target_t *arr, size_t n) {
    for (size_t i = 1U; i < n; ++i) {
        l1if_c_seed_target_t key = arr[i];
        size_t j = i;
        while (j > 0U && arr[j - 1U].score < key.score) {
            arr[j] = arr[j - 1U];
            --j;
        }
        arr[j] = key;
    }
}

static void *handoff_thread_main(void *arg) {
    handoff_thread_args_t a = *(handoff_thread_args_t *)arg;
    l1if_c_search_mgr_t *sm = a.sm;
    double center_dop = a.target.doppler_hz;
    pthread_mutex_lock(&sm->mtx);
    l1if_c_pvt_sol_t local_pvt = sm->rx_pvt;
    bool use_pred = sm->has_rx_pos;
    pthread_mutex_unlock(&sm->mtx);

    if (use_pred && a.target.prn <= 32U) {
        double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&local_pvt);
        double az = 0.0, el = 0.0, rate = 0.0, pred_dop = 0.0;
        bool fe = false;
        if (eval_tow > 0.0 &&
            l1if_c_search_mgr_predict_az_el_rate_doppler(a.target.prn, eval_tow, &local_pvt,
                                                         &az, &el, &rate, &pred_dop, &fe) &&
            el >= 5.0) {
            center_dop = pred_dop;
        }
    }

    l1if_c_pcs_scope_cfg_t cfg0 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_FAST_ALM, sm->search_ms, L1IF_ACQ_MAX_MS);
    l1if_c_pcs_scope_cfg_t cfg1 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, sm->search_ms, L1IF_ACQ_MAX_MS);

    l1if_c_acq_result_t fft_res;
    memset(&fft_res, 0, sizeof(fft_res));
    int64_t cap_ms = l1if_c_mono_ms();
    uint8_t used_scope = (uint8_t)L1IF_PCS_SCOPE_FAST_ALM;
    int used_ms = cfg0.integration_ms;

    if (a.target.prn >= 120U) {
        bool ok = l1if_c_acq_hw_acquire_stream(a.target.prn, center_dop, 750.0, 250.0,
                                               cfg0.integration_ms, &cap_ms, &fft_res);
        if (ok && !fft_res.found) {
            used_scope = (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM;
            used_ms = 12;
            l1if_c_acq_hw_acquire_stream(a.target.prn, center_dop, 500.0, 250.0,
                                         used_ms, &cap_ms, &fft_res);
        }
    } else {
        l1if_c_pcs_scope_t init_scope = l1if_c_search_cand_scope(
            L1IF_PCS_SCOPE_FAST_ALM, a.active_gps, a.miss_count);
        if (init_scope == L1IF_PCS_SCOPE_DEEP_ALM ||
            a.target.scope == (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM) {
            used_scope = (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM;
            used_ms = cfg1.integration_ms;
            l1if_c_acq_hw_acquire_stream(a.target.prn, center_dop, cfg1.half_span_hz,
                                         cfg1.step_hz, used_ms, &cap_ms, &fft_res);
        } else {
            used_scope = (uint8_t)L1IF_PCS_SCOPE_FAST_ALM;
            used_ms = cfg0.integration_ms;
            bool ok = l1if_c_acq_hw_acquire_stream(a.target.prn, center_dop, cfg0.half_span_hz,
                                                   cfg0.step_hz, used_ms, &cap_ms, &fft_res);
            if (ok && !fft_res.found) {
                used_scope = (uint8_t)L1IF_PCS_SCOPE_DEEP_ALM;
                used_ms = cfg1.integration_ms;
                l1if_c_acq_hw_acquire_stream(a.target.prn, center_dop, cfg1.half_span_hz,
                                             cfg1.step_hz, used_ms, &cap_ms, &fft_res);
            }
        }
    }

    if (fft_res.found) {
        double dt_sec = ((double)(l1if_c_mono_ms() - cap_ms) / 1000.0) + 0.002;
        double chip_shift = 0.0;
        double prop_chip = l1if_c_search_propagate_code_phase(
            fft_res.code_phase, fft_res.doppler_hz, dt_sec, &chip_shift);
        struct ChannelControlCommand cmd = {
            .channel_idx = (uint8_t)a.assigned_ch, .target_prn = a.target.prn, .enable = true,
            .seed_doppler_hz = fft_res.doppler_hz, .seed_code_phase_chips = prop_chip,
            .force_reacquire = true,
            .correlator_spacing = 0, .max_pdi_nms = 0, .cmd_flags = 0, .reserved = 0
        };
        l1if_c_search_mgr_clear_prn_miss(sm, a.target.prn);
        l1if_c_search_mgr_record_pcs_hit(sm, a.target.prn, (float)fft_res.doppler_hz,
                                         (float)fft_res.snr, used_scope, l1if_c_mono_ms());
        pthread_mutex_lock(&sm->cooldown_mtx);
        sm->ch_assign_holdoff_ms[a.assigned_ch] = l1if_c_mono_ms();
        pthread_mutex_unlock(&sm->cooldown_mtx);
        if (a.cmd_queue) ipc_queue_send(a.cmd_queue, &cmd, 100);
        if (a.ui_log_cb) {
            char msg[128];
            snprintf(msg, sizeof(msg), "[+] Refined Handoff (S%u %dms): PRN %u -> CH %d (SNR %.1f, dt=%d ms, dChip=%d)",
                     (unsigned)used_scope, used_ms, (unsigned)a.target.prn, a.assigned_ch,
                     (double)fft_res.snr, (int)llround(dt_sec * 1000.0), (int)llround(chip_shift));
            a.ui_log_cb(msg, a.log_ctx);
        }
    } else {
        pthread_mutex_lock(&sm->mtx);
        size_t kept = 0U;
        for (size_t i = 0; i < sm->target_count; ++i) {
            if (sm->targets[i].prn != a.target.prn) sm->targets[kept++] = sm->targets[i];
        }
        sm->target_count = kept;
        l1if_c_pcs_cache_clear_prn(&sm->pcs_cache, a.target.prn);
        pthread_mutex_unlock(&sm->mtx);
        l1if_c_search_mgr_record_prn_miss(sm, a.target.prn);
        if (a.ui_log_cb) {
            char msg[128];
            snprintf(msg, sizeof(msg), "[-] Handoff aborted (S%u): PRN %u peak not present in live snapshot",
                     (unsigned)used_scope, (unsigned)a.target.prn);
            a.ui_log_cb(msg, a.log_ctx);
        }
    }
    atomic_store(&sm->handoff_in_progress, false);
    return NULL;
}

void l1if_c_search_mgr_manage_handoffs(l1if_c_search_mgr_t *sm,
                                       const struct TrackingEpochSnapshot *snap,
                                       int active_channels, int free_channel,
                                       ipc_queue_t *cmd_queue,
                                       l1if_c_log_fn ui_log_cb, void *log_ctx) {
    if (!sm || !snap) return;
    l1if_c_search_mgr_evict_channels(sm, snap, cmd_queue, ui_log_cb, log_ctx);
    if (active_channels >= NUM_CHANNELS || free_channel == -1) return;
    bool expected = false;
    if (!atomic_compare_exchange_strong(&sm->handoff_in_progress, &expected, true)) return;

    l1if_c_seed_target_t targets[L1IF_SEARCH_MAX_TARGETS];
    size_t n_targets = 0U;
    l1if_c_pvt_sol_t mine_pvt;
    bool can_mine = false;
    pthread_mutex_lock(&sm->mtx);
    n_targets = sm->target_count;
    memcpy(targets, sm->targets, sizeof(l1if_c_seed_target_t) * n_targets);
    mine_pvt = sm->rx_pvt;
    can_mine = sm->has_rx_pos && (l1if_c_constellation_get_almanac_count() >= 4);
    pthread_mutex_unlock(&sm->mtx);

    int active_gps = 0, active_waas = 0;
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (snap->channels[c].state != TRACKING_STATE_IDLE) {
            if (snap->channels[c].prn >= 120U) active_waas++;
            else if (snap->channels[c].prn > 0U) active_gps++;
        }
    }

    int64_t now_ms = l1if_c_mono_ms();
    if (can_mine) {
        double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&mine_pvt);
        double tracked_az[NUM_CHANNELS];
        size_t n_tracked_az = 0U;
        for (int c = 0; c < NUM_CHANNELS && n_tracked_az < NUM_CHANNELS; ++c) {
            uint8_t prn = snap->channels[c].prn;
            if (snap->channels[c].state == TRACKING_STATE_IDLE || prn < 1U || prn > 32U) continue;
            double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0; bool fe = false;
            if (l1if_c_search_mgr_predict_az_el_rate_doppler(prn, eval_tow, &mine_pvt,
                                                             &az, &el, &rate, &dop, &fe)) {
                tracked_az[n_tracked_az++] = az;
            }
        }

        for (size_t i = 0; i < n_targets; ++i) {
            if (targets[i].prn >= 1U && targets[i].prn <= 32U) {
                double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0, sc = 0.0; bool fe = false;
                if (l1if_c_search_mgr_predict_az_el_rate_doppler(targets[i].prn, eval_tow, &mine_pvt,
                                                                 &az, &el, &rate, &dop, &fe) &&
                    l1if_c_search_score_candidate_geom(el, az, rate, tracked_az, n_tracked_az, &sc)) {
                    targets[i].score = sc + 5.0;
                }
            }
        }

        l1if_c_mined_candidate_t mined[32];
        size_t n_mined = 0U;
        for (uint8_t p = 1U; p <= 32U; ++p) {
            bool skip = prn_tracked(snap, p);
            uint8_t misses = 0U;
            if (!skip) {
                pthread_mutex_lock(&sm->cooldown_mtx);
                misses = sm->prn_miss_count[p];
                if (sm->masked_prns[p] ||
                    l1if_c_search_prn_in_cooldown(sm->prn_cooldown_ms[p], misses, now_ms)) {
                    skip = true;
                }
                pthread_mutex_unlock(&sm->cooldown_mtx);
            }
            for (size_t i = 0; !skip && i < n_targets; ++i) if (targets[i].prn == p) skip = true;
            if (skip) continue;
            double az = 0.0, el = 0.0, rate = 0.0, pred_dop = 0.0, sc = 0.0; bool fe = false;
            if (l1if_c_search_mgr_predict_az_el_rate_doppler(p, eval_tow, &mine_pvt,
                                                             &az, &el, &rate, &pred_dop, &fe) &&
                l1if_c_search_score_candidate_geom(el, az, rate, tracked_az, n_tracked_az, &sc)) {
                mined[n_mined++] = (l1if_c_mined_candidate_t){ p, pred_dop, sc, el, rate, misses };
            }
        }
        if (n_mined > 0U) l1if_c_search_sort_mined_cands(mined, n_mined);
        for (size_t i = 0; i < n_mined && n_targets < L1IF_SEARCH_MAX_TARGETS; ++i) {
            uint8_t sc_scope = (uint8_t)l1if_c_search_cand_scope(
                L1IF_PCS_SCOPE_FAST_ALM, active_gps, mined[i].miss_count);
            targets[n_targets++] = (l1if_c_seed_target_t){
                mined[i].prn, mined[i].doppler_hz, 0.0, 12.0, mined[i].score, sc_scope
            };
        }
        if (n_targets > 1U) sort_seed_targets(targets, n_targets);
        if (atomic_load(&sm->waas_mode) != L1IF_WAAS_MODE_OFF && active_waas == 0) {
            double tcxo_dop = -mine_pvt.clock_drift_ppb * 1.57542;
            const uint8_t w_prns[3] = { 131U, 133U, 135U };
            for (int k = 0; k < 3; ++k) {
                bool found = false;
                for (size_t i = 0; i < n_targets; ++i) if (targets[i].prn == w_prns[k]) found = true;
                if (!found && n_targets < L1IF_SEARCH_MAX_TARGETS) {
                    targets[n_targets++] = (l1if_c_seed_target_t){
                        w_prns[k], tcxo_dop, 0.0, 12.0, 1.0, (uint8_t)L1IF_PCS_SCOPE_FAST_ALM
                    };
                }
            }
        }
    }

    if (n_targets == 0U) { atomic_store(&sm->handoff_in_progress, false); return; }

    l1if_c_seed_target_t chosen = {0};
    int assigned_ch = -1;
    uint8_t chosen_misses = 0U;
    pthread_mutex_lock(&sm->cooldown_mtx);
    bool ch_free[NUM_CHANNELS];
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        ch_free[c] = (snap->channels[c].state == TRACKING_STATE_IDLE) &&
                     !(sm->ch_assign_holdoff_ms[c] > 0 && (now_ms - sm->ch_assign_holdoff_ms[c]) < 2000LL);
    }
    uint8_t wmode = atomic_load(&sm->waas_mode);
    for (size_t i = 0; i < n_targets; ++i) {
        l1if_c_seed_target_t t = targets[i];
        if (sm->masked_prns[t.prn] || prn_tracked(snap, t.prn)) continue;
        if (l1if_c_search_prn_in_cooldown(sm->prn_cooldown_ms[t.prn], sm->prn_miss_count[t.prn], now_ms)) {
            continue;
        }
        assigned_ch = l1if_c_search_select_handoff_channel(t.prn, wmode, ch_free, active_gps, active_waas);
        if (assigned_ch >= 0) {
            chosen = t;
            chosen_misses = sm->prn_miss_count[t.prn];
            sm->prn_cooldown_ms[t.prn] = now_ms;
            break;
        }
    }
    pthread_mutex_unlock(&sm->cooldown_mtx);

    if (assigned_ch < 0) { atomic_store(&sm->handoff_in_progress, false); return; }
    if (ui_log_cb) {
        char msg[96];
        snprintf(msg, sizeof(msg), "[*] Refining target PRN %u for CH %d...", (unsigned)chosen.prn, assigned_ch);
        ui_log_cb(msg, log_ctx);
    }
    g_handoff_args = (handoff_thread_args_t){
        sm, chosen, assigned_ch, active_gps, chosen_misses, cmd_queue, ui_log_cb, log_ctx
    };
    pthread_t th;
    if (pthread_create(&th, NULL, handoff_thread_main, &g_handoff_args) == 0) pthread_detach(th);
    else atomic_store(&sm->handoff_in_progress, false);
}
