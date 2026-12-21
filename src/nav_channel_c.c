#include "nav_channel_c.h"
#include "constellation_c.h"
#include "waas_store_c.h"
#include <stdio.h>
#include <string.h>

static bool pop_snap(c_spsc_ring_buffer_t *rb, struct TrackingEpochSnapshot *item) {
    size_t tail = atomic_load_explicit(&rb->tail, memory_order_relaxed);
    size_t head = atomic_load_explicit(&rb->head, memory_order_acquire);
    if (tail == head) return false;
    *item = rb->buffer[tail & (RING_BUFFER_SIZE - 1U)];
    atomic_store_explicit(&rb->tail, tail + 1U, memory_order_release);
    return true;
}

static l1if_c_chan_epoch_in_t to_epoch_in(const struct ChannelObservables *ch) {
    l1if_c_chan_epoch_in_t in;
    memset(&in, 0, sizeof(in));
    in.prn = ch->prn; in.state = ch->state;
    in.spacing = ch->spacing; in.nms = ch->nms; in.data_ready = ch->data_ready;
    in.assign_seq = ch->assign_seq;
    in.tracked_ms = ch->tracked_ms; in.epoch_idx = ch->epoch_idx;
    in.pli = ch->pli; in.c_n0_db_hz = ch->c_n0_db_hz; in.doppler_hz = ch->doppler_hz;
    in.i_prompt = ch->i_prompt; in.q_prompt = ch->q_prompt;
    return in;
}

static void clear_decoders_locked(l1if_c_chan_mgr_t *cm, int c) {
    cm->gps_dec_active[c] = false;
    cm->waas_dec_active[c] = false;
}

static void soft_resync_locked(l1if_c_chan_mgr_t *cm, int c) {
    if (cm->gps_dec_active[c]) l1if_c_nav_decoder_reset_sync(&cm->gps_dec[c]);
    if (cm->waas_dec_active[c]) l1if_c_waas_decoder_reset_sync(&cm->waas_dec[c]);
    l1if_c_chan_soft_resync(&cm->ch[c]);
}

void l1if_c_chan_mgr_init(l1if_c_chan_mgr_t *cm) {
    if (!cm) return;
    memset(cm, 0, sizeof(*cm));
    pthread_mutex_init(&cm->mtx, NULL);
    for (int c = 0; c < NUM_CHANNELS; ++c) l1if_c_chan_init(&cm->ch[c]);
}

void l1if_c_chan_mgr_destroy(l1if_c_chan_mgr_t *cm) {
    if (!cm) return;
    pthread_mutex_destroy(&cm->mtx);
}

void l1if_c_chan_mgr_set_raw_nav_cb(l1if_c_chan_mgr_t *cm, l1if_c_raw_nav_fn cb, void *ctx) {
    if (!cm) return;
    pthread_mutex_lock(&cm->mtx);
    cm->raw_nav_cb = cb;
    cm->raw_nav_ctx = ctx;
    pthread_mutex_unlock(&cm->mtx);
}

void l1if_c_chan_mgr_sync_on_startup(l1if_c_chan_mgr_t *cm, c_spsc_ring_buffer_t *rb,
                                     struct TrackingEpochSnapshot *latest_snap) {
    if (!cm || !rb || !latest_snap) return;
    while (pop_snap(rb, latest_snap)) {}
    pthread_mutex_lock(&cm->mtx);
    for (int c = 0; c < NUM_CHANNELS; ++c) l1if_c_chan_sync_on_startup(&cm->ch[c]);
    pthread_mutex_unlock(&cm->mtx);
}

void l1if_c_chan_mgr_soft_resync_all(l1if_c_chan_mgr_t *cm) {
    if (!cm) return;
    pthread_mutex_lock(&cm->mtx);
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        if (cm->waas_dec_active[c] && cm->waas_dec[c].eph.is_valid && cm->ch[c].chan_pli > 0.70f) continue;
        soft_resync_locked(cm, c);
    }
    pthread_mutex_unlock(&cm->mtx);
}

void l1if_c_chan_mgr_process_1ms(l1if_c_chan_mgr_t *cm, const struct TrackingEpochSnapshot *s,
                                 l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!cm || !s) return;
    pthread_mutex_lock(&cm->mtx);
    uint64_t prev_epoch = cm->prev_sys_epoch_ms;
    uint64_t dropped_ms = 0ULL;
    if (l1if_c_chan_check_telemetry_gap(&cm->prev_sys_epoch_ms, s->epoch_counter_ms, &dropped_ms)) {
        if (debug_log_cb) {
            char msg[160];
            snprintf(msg, sizeof(msg),
                     "[!] TELEMETRY GAP: dropped %llu ms (epoch %llu -> %llu) - resyncing channels & Hatch",
                     (unsigned long long)dropped_ms, (unsigned long long)prev_epoch,
                     (unsigned long long)s->epoch_counter_ms);
            debug_log_cb(msg, log_ctx);
        }
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            if (s->channels[c].state != TRACKING_STATE_IDLE) soft_resync_locked(cm, c);
        }
    }

    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &s->channels[c];
        l1if_c_chan_epoch_in_t in = to_epoch_in(ch);
        l1if_c_chan_sync_events_t ev;
        l1if_c_chan_step_1ms(&cm->ch[c], &in, &ev);
        if (ev.need_decoder_reset) clear_decoders_locked(cm, c);

        if (ev.need_waas_decoder_create) {
            if (!cm->waas_dec_active[c]) {
                l1if_c_waas_decoder_init(&cm->waas_dec[c], (int)ch->prn);
                cm->waas_dec_active[c] = true;
            }
            if (debug_log_cb) {
                char msg[128];
                snprintf(msg, sizeof(msg), "WAAS 500-SPS SYMBOL SYNC LOCKED PRN %u | Bin: %d | Flips: %d/%d",
                         (unsigned)ch->prn, ev.lock_bin, ev.lock_max_flips, ev.lock_min_flips);
                debug_log_cb(msg, log_ctx);
            }
        }
        if (ev.need_gps_decoder_create) {
            if (!cm->gps_dec_active[c]) {
                l1if_c_nav_decoder_init(&cm->gps_dec[c], (int)ch->prn);
                cm->gps_dec_active[c] = true;
            }
            l1if_c_gps_ephem_t stored;
            if (l1if_c_constellation_get_ephem((int)ch->prn, &stored)) {
                l1if_c_nav_decoder_inject_ephemeris(&cm->gps_dec[c], &stored);
                if (debug_log_cb) {
                    char msg[96];
                    snprintf(msg, sizeof(msg), "HOT START: Injected stored ephemeris for PRN %u", (unsigned)ch->prn);
                    debug_log_cb(msg, log_ctx);
                }
            }
            if (debug_log_cb) {
                char msg[96];
                snprintf(msg, sizeof(msg), "BIT SYNC LOCKED PRN %u | Bin: %d | Flips: %d",
                         (unsigned)ch->prn, ev.lock_bin, ev.lock_max_flips);
                debug_log_cb(msg, log_ctx);
            }
        }

        for (int i = 0; i < ev.num_waas_syms; ++i) {
            if (cm->waas_dec_active[c]) {
                l1if_c_waas_frame_event_t wev;
                if (l1if_c_waas_decoder_process_soft_symbol(&cm->waas_dec[c], ev.waas_syms[i], &wev)) {
                    l1if_c_nav_dispatch_waas_event(&cm->waas_dec[c], &wev, false, cm->raw_nav_cb, cm->raw_nav_ctx);
                }
            }
        }
        for (int i = 0; i < ev.num_gps_bits; ++i) {
            if (cm->gps_dec_active[c]) {
                l1if_c_nav_dispatch_gps_bit(&cm->gps_dec[c], ev.gps_bits[i], cm->raw_nav_cb, cm->raw_nav_ctx);
            }
        }
    }
    pthread_mutex_unlock(&cm->mtx);
}

static void fill_sat_obs(const l1if_c_chan_obs_t *src, l1if_c_sat_obs_t *dst) {
    memset(dst, 0, sizeof(*dst));
    dst->prn = src->prn; dst->tx_time_sec = src->tx_time_sec; dst->sub_ms = src->sub_ms;
    dst->doppler_hz = src->doppler_hz; dst->cn0_dbhz = src->cn0_dbhz;
    dst->carrier_phase_cycles = src->carrier_phase_cycles; dst->lock_time_ms = src->lock_time_ms;
    dst->adr_valid = src->adr_valid; dst->cycle_slip = src->cycle_slip; dst->is_sbas = src->is_sbas;
}

size_t l1if_c_chan_mgr_collect_pvt_obs(l1if_c_chan_mgr_t *cm, const struct TrackingEpochSnapshot *snap,
                                       l1if_c_sat_obs_t out_obs[NUM_CHANNELS],
                                       l1if_c_log_fn debug_log_cb, void *log_ctx) {
    if (!cm || !snap || !out_obs) return 0U;
    pthread_mutex_lock(&cm->mtx);
    double ref_cands[NUM_CHANNELS];
    size_t n_ref = 0U;
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &snap->channels[c];
        bool dec_synced = cm->gps_dec_active[c] && cm->gps_dec[c].frame_sync;
        double bit_tx = dec_synced ? l1if_c_nav_decoder_tx_time_sec(&cm->gps_dec[c]) : 0.0;
        double full_tx = 0.0;
        if (l1if_c_chan_ref_gps_candidate(&cm->ch[c], ch->prn, ch->state, ch->epoch_idx,
                                          dec_synced, bit_tx, &full_tx)) {
            ref_cands[n_ref++] = full_tx;
        }
    }
    double ref_gps_tow = 0.0;
    if (n_ref > 0U) {
        ref_gps_tow = l1if_c_chan_compute_median(ref_cands, n_ref);
        if (ref_gps_tow > 0.0) l1if_c_waas_store_set_ref_tow(ref_gps_tow);
    }

    size_t n_obs = 0U;
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &snap->channels[c];
        if (ch->prn >= 120U) {
            if (cm->waas_dec_active[c] && cm->waas_dec[c].eph.is_valid) {
                l1if_c_chan_obs_t c_obs;
                if (l1if_c_chan_build_sbas_obs(&cm->ch[c], ch->prn, ch->state, ch->epoch_idx,
                                               ref_gps_tow, cm->waas_dec[c].eph.toa, &c_obs)) {
                    fill_sat_obs(&c_obs, &out_obs[n_obs]);
                    out_obs[n_obs].waas_eph = cm->waas_dec[c].eph;
                    n_obs++;
                }
            }
        } else if (cm->gps_dec_active[c] && cm->gps_dec[c].frame_sync && cm->gps_dec[c].ephemeris.is_valid) {
            double bit_tx = l1if_c_nav_decoder_tx_time_sec(&cm->gps_dec[c]);
            l1if_c_chan_obs_t c_obs;
            bool need_resync = false, eph_expired = false;
            if (l1if_c_chan_build_gps_obs(&cm->ch[c], ch->prn, ch->state, ch->epoch_idx, bit_tx,
                                          cm->gps_dec[c].ephemeris.toe, &c_obs, &need_resync, &eph_expired)) {
                fill_sat_obs(&c_obs, &out_obs[n_obs]);
                out_obs[n_obs].eph = cm->gps_dec[c].ephemeris;
                n_obs++;
            } else if (need_resync) {
                if (cm->gps_dec_active[c]) l1if_c_nav_decoder_reset_sync(&cm->gps_dec[c]);
                if (cm->waas_dec_active[c]) l1if_c_waas_decoder_reset_sync(&cm->waas_dec[c]);
            } else if (eph_expired) {
                l1if_c_gps_ephem_t exp;
                memset(&exp, 0, sizeof(exp));
                l1if_c_constellation_commit_ephem((int)ch->prn, &exp);
                l1if_c_nav_decoder_clear_ephemeris(&cm->gps_dec[c]);
            }
        }
    }

    if (n_obs >= 4U) {
        double txs[NUM_CHANNELS];
        bool is_sbas[NUM_CHANNELS], keep[NUM_CHANNELS], resync[NUM_CHANNELS];
        for (size_t i = 0; i < n_obs; ++i) { txs[i] = out_obs[i].tx_time_sec; is_sbas[i] = out_obs[i].is_sbas; }
        double med_tx = 0.0;
        l1if_c_chan_filter_obs_outliers(txs, is_sbas, n_obs, keep, resync, &med_tx);
        size_t kept = 0U;
        for (size_t i = 0; i < n_obs; ++i) {
            if (keep[i]) {
                out_obs[i].tx_time_sec = txs[i];
                if (kept != i) out_obs[kept] = out_obs[i];
                kept++;
            } else {
                if (debug_log_cb) {
                    char msg[128];
                    snprintf(msg, sizeof(msg), "[!] Outlier satellite dropped: PRN %d (tx=%.6f vs med=%.6f)",
                             out_obs[i].prn, out_obs[i].tx_time_sec, med_tx);
                    debug_log_cb(msg, log_ctx);
                }
                if (resync[i]) {
                    for (int c = 0; c < NUM_CHANNELS; ++c) {
                        if ((int)snap->channels[c].prn == out_obs[i].prn) soft_resync_locked(cm, c);
                    }
                }
            }
        }
        n_obs = kept;
    }
    pthread_mutex_unlock(&cm->mtx);
    return n_obs;
}
