#include "nav_search_c.h"
#include "constellation_c.h"
#include "search_manager_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    l1if_c_search_mgr_t *sm;
    l1if_c_seed_target_t target;
    int assigned_ch;
    ipc_queue_t *cmd_queue;
    l1if_c_log_fn ui_log_cb;
    void *log_ctx;
} handoff_thread_args_t;

static handoff_thread_args_t g_handoff_args;

static bool prn_in_pvt(const l1if_c_pvt_sol_t *pvt, uint8_t prn) {
    for (size_t i = 0; i < pvt->num_used_prns; ++i) if (pvt->used_prns[i] == prn) return true;
    return false;
}

static bool prn_tracked(const struct TrackingEpochSnapshot *snap, uint8_t prn) {
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (snap->channels[c].state != TRACKING_STATE_IDLE && snap->channels[c].prn == prn) return true;
    }
    return false;
}

static void evict_degraded_channels(l1if_c_search_mgr_t *sm, const struct TrackingEpochSnapshot *snap,
                                    ipc_queue_t *cmd_queue, l1if_c_log_fn ui_log_cb, void *log_ctx) {
    l1if_c_pvt_sol_t eval_pvt;
    pthread_mutex_lock(&sm->mtx);
    eval_pvt = sm->rx_pvt;
    bool has_pos = sm->has_rx_pos && (l1if_c_constellation_get_almanac_count() >= 4);
    pthread_mutex_unlock(&sm->mtx);
    if (!has_pos) return;

    double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&eval_pvt);
    int64_t now_ms = l1if_c_mono_ms(), now_sec = now_ms / 1000LL;

    bool high_el_waiting = false;
    pthread_mutex_lock(&sm->cooldown_mtx);
    for (uint8_t p = 1U; p <= 32U; ++p) {
        if (sm->masked_prns[p] || prn_tracked(snap, p)) continue;
        if (sm->prn_cooldown_ms[p] > 0 && (now_ms - sm->prn_cooldown_ms[p]) < 25000LL) continue;
        double az = 0.0, el = 0.0, pd = 0.0; bool fe = false;
        if (l1if_c_search_mgr_predict_az_el_doppler(p, eval_tow, &eval_pvt, &az, &el, &pd, &fe) && el >= 15.0) {
            high_el_waiting = true; break;
        }
    }
    pthread_mutex_unlock(&sm->cooldown_mtx);

    bool has_live_pvt = (eval_pvt.valid && eval_pvt.num_used_prns > 0U);
    int gps_in_pvt = 0, cur_gps = 0, cur_waas = 0;
    for (size_t i = 0; i < eval_pvt.num_used_prns; ++i) {
        if (eval_pvt.used_prns[i] >= 1U && eval_pvt.used_prns[i] <= 32U) gps_in_pvt++;
    }
    uint8_t ch_prn[NUM_CHANNELS];
    bool ch_active[NUM_CHANNELS];
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        ch_active[c] = (snap->channels[c].state != TRACKING_STATE_IDLE);
        ch_prn[c] = snap->channels[c].prn;
        if (ch_active[c]) {
            if (ch_prn[c] >= 120U) cur_waas++;
            else if (ch_prn[c] >= 1U && ch_prn[c] <= 32U) cur_gps++;
        }
    }

    int evict_ch = -1;
    uint8_t evict_prn = 0U;
    l1if_c_search_waas_evict_t waas_act = l1if_c_search_check_waas_slot_policy(
        atomic_load(&sm->waas_mode), ch_prn, ch_active, cur_gps, &evict_ch, &evict_prn);
    if (waas_act != L1IF_SEARCH_EVICT_NONE && evict_ch >= 0) {
        struct ChannelControlCommand dis = { (uint8_t)evict_ch, 0, false, 0.0, 0.0, false };
        if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
        if (ui_log_cb) {
            char msg[96];
            if (waas_act == L1IF_SEARCH_EVICT_WAAS_OFF) snprintf(msg, sizeof(msg), "[*] Freed WAAS PRN %u on CH %d (WAAS OFF)", (unsigned)evict_prn, evict_ch);
            else if (waas_act == L1IF_SEARCH_EVICT_WAAS_BETA0) snprintf(msg, sizeof(msg), "[*] Freed 2nd WAAS PRN %u on CH 6 (WAAS BETA0)", (unsigned)evict_prn);
            else if (waas_act == L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS) snprintf(msg, sizeof(msg), "[*] Freed GPS PRN %u on CH 7 for WAAS", (unsigned)evict_prn);
            else snprintf(msg, sizeof(msg), "[*] Freed GPS PRN %u on CH 6 for 2nd WAAS", (unsigned)evict_prn);
            ui_log_cb(msg, log_ctx);
        }
        return;
    }

    if (l1if_c_search_should_yield_waas2(has_live_pvt, gps_in_pvt, cur_gps, cur_waas, high_el_waiting,
                                         (ch_active[6] && ch_prn[6] >= 120U), now_sec, &sm->low_gps_since_sec)) {
        uint8_t w_prn = ch_prn[6];
        l1if_c_search_mgr_set_prn_cooldown(sm, w_prn);
        struct ChannelControlCommand dis = { 6, 0, false, 0.0, 0.0, false };
        if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
        if (ui_log_cb) {
            char msg[96]; snprintf(msg, sizeof(msg), "[*] Yielded 2nd WAAS PRN %u on CH 6 (GPS < 5 for 15s)", (unsigned)w_prn);
            ui_log_cb(msg, log_ctx);
        }
    }

    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &snap->channels[c];
        uint8_t prn = ch->prn;
        if (ch->state == TRACKING_STATE_IDLE || prn < 1U || prn > 32U) {
            sm->unused_since_sec[c] = 0; sm->unused_prn_track[c] = 0U; continue;
        }
        if (ch->tracked_ms <= 45000U) continue;
        bool in_pvt = prn_in_pvt(&eval_pvt, prn);
        double az = 0.0, el = 90.0, pred_dop = 0.0; bool fe = false;
        bool has_el = l1if_c_search_mgr_predict_az_el_doppler(prn, eval_tow, &eval_pvt, &az, &el, &pred_dop, &fe);
        if (has_live_pvt && !in_pvt) {
            if (sm->unused_prn_track[c] != prn || sm->unused_since_sec[c] == 0) {
                sm->unused_prn_track[c] = prn; sm->unused_since_sec[c] = now_sec;
            }
        } else { sm->unused_since_sec[c] = 0; sm->unused_prn_track[c] = 0U; }
        int unused_sec = (sm->unused_since_sec[c] != 0) ? (int)(now_sec - sm->unused_since_sec[c]) : 0;
        bool below_mask = false;
        if (l1if_c_search_eval_gps_degraded_evict(ch->tracked_ms, has_el, el, pred_dop, eval_pvt.clock_drift_ppb,
                                                  high_el_waiting, unused_sec, &below_mask)) {
            l1if_c_search_mgr_set_prn_cooldown(sm, prn);
            struct ChannelControlCommand dis = { (uint8_t)c, 0, false, 0.0, 0.0, false };
            if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
            sm->unused_since_sec[c] = 0;
            if (ui_log_cb) {
                char msg[96];
                snprintf(msg, sizeof(msg), "[*] Evicted PRN %u on CH %d %s", (unsigned)prn, c,
                         below_mask ? "(El < 5.0 deg / setting)" : "(Unused in PVT 15s)");
                ui_log_cb(msg, log_ctx);
            }
            break;
        }
    }
}

static void *handoff_thread_main(void *arg) {
    handoff_thread_args_t a = *(handoff_thread_args_t *)arg;
    l1if_c_search_mgr_t *sm = a.sm;
    int refine_ms = (sm->search_ms > 3) ? sm->search_ms : 3;
    double center_dop = a.target.doppler_hz;
    pthread_mutex_lock(&sm->mtx);
    l1if_c_pvt_sol_t local_pvt = sm->rx_pvt;
    bool use_pred = sm->has_rx_pos;
    pthread_mutex_unlock(&sm->mtx);

    if (use_pred && a.target.prn <= 32U) {
        double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&local_pvt);
        double az = 0.0, el = 0.0, pred_dop = 0.0; bool fe = false;
        if (eval_tow > 0.0 && l1if_c_search_mgr_predict_az_el_doppler(a.target.prn, eval_tow, &local_pvt, &az, &el, &pred_dop, &fe) && el >= 5.0) {
            center_dop = pred_dop;
        }
    }

    l1if_c_acq_result_t fft_res;
    memset(&fft_res, 0, sizeof(fft_res));
    const struct ComplexSample *bb = NULL;
    bool cap_ok = l1if_c_acq_hw_capture(true, refine_ms, &bb);
    int64_t cap_ms = l1if_c_mono_ms();
    if (cap_ok && bb) {
        int c_bin = (int)llround(center_dop / 500.0);
        l1if_c_acq_hw_acquire(a.target.prn, c_bin - 1, c_bin + 1, bb, refine_ms, &fft_res);
    }

    if (fft_res.found && fft_res.snr > 11.2f) {
        double dt_sec = ((double)(l1if_c_mono_ms() - cap_ms) / 1000.0) + 0.002;
        double chip_shift = 0.0;
        double prop_chip = l1if_c_search_propagate_code_phase(fft_res.code_phase, fft_res.doppler_hz, dt_sec, &chip_shift);
        struct ChannelControlCommand cmd = {
            .channel_idx = (uint8_t)a.assigned_ch, .target_prn = a.target.prn, .enable = true,
            .seed_doppler_hz = fft_res.doppler_hz, .seed_code_phase_chips = prop_chip, .force_reacquire = true
        };
        pthread_mutex_lock(&sm->cooldown_mtx);
        sm->ch_assign_holdoff_ms[a.assigned_ch] = l1if_c_mono_ms();
        pthread_mutex_unlock(&sm->cooldown_mtx);
        if (a.cmd_queue) ipc_queue_send(a.cmd_queue, &cmd, 100);
        if (a.ui_log_cb) {
            char msg[128];
            snprintf(msg, sizeof(msg), "[+] Refined Handoff: PRN %u -> CH %d (SNR %d dB, dt=%d ms, dChip=%d)",
                     (unsigned)a.target.prn, a.assigned_ch, (int)llround(fft_res.snr),
                     (int)llround(dt_sec * 1000.0), (int)llround(chip_shift));
            a.ui_log_cb(msg, a.log_ctx);
        }
    } else {
        pthread_mutex_lock(&sm->mtx);
        size_t kept = 0U;
        for (size_t i = 0; i < sm->target_count; ++i) {
            if (sm->targets[i].prn != a.target.prn) sm->targets[kept++] = sm->targets[i];
        }
        sm->target_count = kept;
        pthread_mutex_unlock(&sm->mtx);
        if (a.ui_log_cb) {
            char msg[128];
            snprintf(msg, sizeof(msg), "[-] Handoff aborted: PRN %u peak not present in live snapshot",
                     (unsigned)a.target.prn);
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
    evict_degraded_channels(sm, snap, cmd_queue, ui_log_cb, log_ctx);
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

    int64_t now_ms = l1if_c_mono_ms();
    if (can_mine) {
        double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&mine_pvt);
        l1if_c_mined_candidate_t mined[32];
        size_t n_mined = 0U;
        double mine_tcxo_hz = mine_pvt.clock_drift_ppb * 1.57542;
        for (uint8_t p = 1U; p <= 32U; ++p) {
            bool skip = prn_tracked(snap, p);
            if (!skip) {
                pthread_mutex_lock(&sm->cooldown_mtx);
                if (sm->masked_prns[p] || (sm->prn_cooldown_ms[p] > 0 && (now_ms - sm->prn_cooldown_ms[p]) < 45000LL)) skip = true;
                pthread_mutex_unlock(&sm->cooldown_mtx);
            }
            for (size_t i = 0; !skip && i < n_targets; ++i) if (targets[i].prn == p) skip = true;
            if (skip) continue;
            double az = 0.0, el = 0.0, pred_dop = 0.0; bool fe = false;
            if (l1if_c_search_mgr_predict_az_el_doppler(p, eval_tow, &mine_pvt, &az, &el, &pred_dop, &fe) && el >= 10.0) {
                mined[n_mined++] = (l1if_c_mined_candidate_t){ p, pred_dop, el + (((pred_dop + mine_tcxo_hz) > 150.0) ? 18.0 : 0.0) };
            }
        }
        if (n_mined > 0U) l1if_c_search_sort_mined_cands(mined, n_mined);
        for (size_t i = 0; i < n_mined && n_targets < L1IF_SEARCH_MAX_TARGETS; ++i) {
            targets[n_targets++] = (l1if_c_seed_target_t){ mined[i].prn, mined[i].doppler_hz, 0.0, 12.0 };
        }
        if (atomic_load(&sm->waas_mode) != L1IF_WAAS_MODE_OFF) {
            double tcxo_dop = -mine_pvt.clock_drift_ppb * 1.57542;
            const uint8_t w_prns[3] = { 131U, 133U, 135U };
            for (int k = 0; k < 3; ++k) {
                bool found = false;
                for (size_t i = 0; i < n_targets; ++i) if (targets[i].prn == w_prns[k]) found = true;
                if (!found && n_targets < L1IF_SEARCH_MAX_TARGETS) {
                    targets[n_targets++] = (l1if_c_seed_target_t){ w_prns[k], tcxo_dop, 0.0, 12.0 };
                }
            }
        }
    }

    if (n_targets == 0U) { atomic_store(&sm->handoff_in_progress, false); return; }

    int active_gps = 0, active_waas = 0;
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (snap->channels[c].state != TRACKING_STATE_IDLE) {
            if (snap->channels[c].prn >= 120U) active_waas++;
            else if (snap->channels[c].prn > 0U) active_gps++;
        }
    }

    l1if_c_seed_target_t chosen = {0};
    int assigned_ch = -1;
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
        if (sm->prn_cooldown_ms[t.prn] > 0 && (now_ms - sm->prn_cooldown_ms[t.prn]) < 45000LL) continue;
        assigned_ch = l1if_c_search_select_handoff_channel(t.prn, wmode, ch_free, active_gps, active_waas);
        if (assigned_ch >= 0) { chosen = t; sm->prn_cooldown_ms[t.prn] = now_ms; break; }
    }
    pthread_mutex_unlock(&sm->cooldown_mtx);

    if (assigned_ch < 0) { atomic_store(&sm->handoff_in_progress, false); return; }
    if (ui_log_cb) {
        char msg[96]; snprintf(msg, sizeof(msg), "[*] Refining target PRN %u for CH %d...", (unsigned)chosen.prn, assigned_ch);
        ui_log_cb(msg, log_ctx);
    }
    g_handoff_args = (handoff_thread_args_t){ sm, chosen, assigned_ch, cmd_queue, ui_log_cb, log_ctx };
    pthread_t th;
    if (pthread_create(&th, NULL, handoff_thread_main, &g_handoff_args) == 0) pthread_detach(th);
    else atomic_store(&sm->handoff_in_progress, false);
}
