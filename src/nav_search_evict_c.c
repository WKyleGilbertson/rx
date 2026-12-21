#include "nav_search_c.h"
#include "constellation_c.h"
#include <stdio.h>
#include <string.h>

static bool prn_in_pvt(const l1if_c_pvt_sol_t *pvt, uint8_t prn) {
    for (size_t i = 0; i < pvt->num_used_prns; ++i) {
        if (pvt->used_prns[i] == prn) return true;
    }
    return false;
}

static bool prn_tracked(const struct TrackingEpochSnapshot *snap, uint8_t prn) {
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (snap->channels[c].state != TRACKING_STATE_IDLE && snap->channels[c].prn == prn) {
            return true;
        }
    }
    return false;
}

static bool prn_in_targets_locked(const l1if_c_search_mgr_t *sm, uint8_t prn) {
    for (size_t i = 0; i < sm->target_count; ++i) {
        if (sm->targets[i].prn == prn) return true;
    }
    return false;
}

void l1if_c_search_mgr_evict_channels(l1if_c_search_mgr_t *sm,
                                      const struct TrackingEpochSnapshot *snap,
                                      ipc_queue_t *cmd_queue,
                                      l1if_c_log_fn ui_log_cb,
                                      void *log_ctx) {
    if (!sm || !snap) return;
    l1if_c_pvt_sol_t eval_pvt;
    bool has_pos = false;
    bool in_targets[33] = {false};
    pthread_mutex_lock(&sm->mtx);
    eval_pvt = sm->rx_pvt;
    has_pos = sm->has_rx_pos && (l1if_c_constellation_get_almanac_count() >= 4);
    for (uint8_t p = 1U; p <= 32U; ++p) in_targets[p] = prn_in_targets_locked(sm, p);
    pthread_mutex_unlock(&sm->mtx);
    if (!has_pos) return;

    double eval_tow = l1if_c_search_mgr_resolve_eval_tow(&eval_pvt);
    int64_t now_ms = l1if_c_mono_ms();
    int64_t now_sec = now_ms / 1000LL;

    bool high_el_waiting = false;
    bool has_rising_cand = false;
    double best_rising_el = 0.0;
    uint8_t best_rising_prn = 0U;

    pthread_mutex_lock(&sm->cooldown_mtx);
    for (uint8_t p = 1U; p <= 32U; ++p) {
        if (sm->masked_prns[p] || prn_tracked(snap, p)) continue;
        if (l1if_c_search_prn_in_cooldown(sm->prn_cooldown_ms[p], sm->prn_miss_count[p], now_ms)) {
            continue;
        }
        double az = 0.0, el = 0.0, rate = 0.0, pd = 0.0;
        bool fe = false;
        if (!l1if_c_search_mgr_predict_az_el_rate_doppler(p, eval_tow, &eval_pvt,
                                                          &az, &el, &rate, &pd, &fe)) {
            continue;
        }
        if (el >= 15.0) high_el_waiting = true;
        if (el >= L1IF_PCS_SWAP_RISER_EL && rate > 0.0 &&
            (in_targets[p] || sm->prn_miss_count[p] < 2U)) {
            if (!has_rising_cand || el > best_rising_el) {
                has_rising_cand = true;
                best_rising_el = el;
                best_rising_prn = p;
            }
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

    uint8_t wmode = atomic_load(&sm->waas_mode);
    int evict_ch = -1;
    uint8_t evict_prn = 0U;
    l1if_c_search_waas_evict_t waas_act = l1if_c_search_check_waas_slot_policy(
        wmode, ch_prn, ch_active, cur_gps, &evict_ch, &evict_prn);
    if (waas_act != L1IF_SEARCH_EVICT_NONE && evict_ch >= 0) {
        struct ChannelControlCommand dis = { (uint8_t)evict_ch, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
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
        struct ChannelControlCommand dis = { 6, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
        if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
        if (ui_log_cb) {
            char msg[96];
            snprintf(msg, sizeof(msg), "[*] Yielded 2nd WAAS PRN %u on CH 6 (GPS < 5 for 15s)", (unsigned)w_prn);
            ui_log_cb(msg, log_ctx);
        }
        return;
    }

    l1if_c_tracked_sv_info_t sv_info[NUM_CHANNELS];
    memset(sv_info, 0, sizeof(sv_info));
    bool evicted_degraded = false;
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &snap->channels[c];
        uint8_t prn = ch->prn;
        sv_info[c].prn = prn;
        sv_info[c].active = (ch->state != TRACKING_STATE_IDLE);
        sv_info[c].tracked_ms = ch->tracked_ms;
        if (!sv_info[c].active || prn < 1U || prn > 32U) {
            sm->unused_since_sec[c] = 0;
            sm->unused_prn_track[c] = 0U;
            continue;
        }
        double az = 0.0, el = 90.0, el_rate = 0.0, pred_dop = 0.0;
        bool fe = false;
        bool has_el = l1if_c_search_mgr_predict_az_el_rate_doppler(
            prn, eval_tow, &eval_pvt, &az, &el, &el_rate, &pred_dop, &fe);
        sv_info[c].has_el = has_el;
        sv_info[c].el_deg = el;
        sv_info[c].el_rate_dps = el_rate;

        if (ch->tracked_ms <= 45000U) continue;
        bool in_pvt = prn_in_pvt(&eval_pvt, prn);
        if (has_live_pvt && !in_pvt) {
            if (sm->unused_prn_track[c] != prn || sm->unused_since_sec[c] == 0) {
                sm->unused_prn_track[c] = prn;
                sm->unused_since_sec[c] = now_sec;
            }
        } else {
            sm->unused_since_sec[c] = 0;
            sm->unused_prn_track[c] = 0U;
        }
        int unused_sec = (sm->unused_since_sec[c] != 0) ? (int)(now_sec - sm->unused_since_sec[c]) : 0;
        bool below_mask = false;
        if (l1if_c_search_eval_gps_degraded_evict(ch->tracked_ms, has_el, el, pred_dop, eval_pvt.clock_drift_ppb,
                                                  high_el_waiting, unused_sec, &below_mask)) {
            l1if_c_search_mgr_set_prn_cooldown(sm, prn);
            struct ChannelControlCommand dis = { (uint8_t)c, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
            if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
            sm->unused_since_sec[c] = 0;
            if (ui_log_cb) {
                char msg[96];
                snprintf(msg, sizeof(msg), "[*] Evicted PRN %u on CH %d %s", (unsigned)prn, c,
                         below_mask ? "(El < 5.0 deg / setting)" : "(Unused in PVT 15s)");
                ui_log_cb(msg, log_ctx);
            }
            evicted_degraded = true;
            break;
        }
    }
    if (evicted_degraded) return;

    int gps_cap = l1if_c_search_gps_slot_cap(wmode, cur_gps);
    bool has_free_gps = false;
    for (int c = 0; c < gps_cap; ++c) {
        if (!ch_active[c]) { has_free_gps = true; break; }
    }
    int swap_ch = l1if_c_search_select_swap_victim(
        sv_info, has_live_pvt ? gps_in_pvt : 0, gps_cap, has_free_gps,
        has_rising_cand, best_rising_el, now_sec, sm->last_swap_sec);
    if (swap_ch >= 0) {
        uint8_t vic_prn = sv_info[swap_ch].prn;
        l1if_c_search_mgr_set_prn_cooldown(sm, vic_prn);
        struct ChannelControlCommand dis = { (uint8_t)swap_ch, 0, false, 0.0, 0.0, false, 0, 0, 0, 0 };
        if (cmd_queue) ipc_queue_send(cmd_queue, &dis, 100);
        sm->unused_since_sec[swap_ch] = 0;
        sm->last_swap_sec = now_sec;
        if (ui_log_cb) {
            char msg[128];
            snprintf(msg, sizeof(msg),
                     "[*] Proactive Swap: Evicted setting PRN %u on CH %d (El %.1f deg) for rising PRN %u (El %.1f deg)",
                     (unsigned)vic_prn, swap_ch, sv_info[swap_ch].el_deg,
                     (unsigned)best_rising_prn, best_rising_el);
            ui_log_cb(msg, log_ctx);
        }
    }
}
