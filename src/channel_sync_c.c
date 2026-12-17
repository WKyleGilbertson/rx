#include "channel_sync_c.h"
#include "l1ifutil.h"
#include <math.h>
#include <string.h>

#define L1IF_PI_F 3.14159265358979323846f

void l1if_c_chan_init(l1if_c_chan_state_t *st) {
    if (st) memset(st, 0, sizeof(*st));
}

void l1if_c_chan_sync_on_startup(l1if_c_chan_state_t *st) {
    if (!st) return;
    st->chan_pli = 1.0f;
    st->eviction_pending = false;
}

void l1if_c_chan_soft_resync(l1if_c_chan_state_t *st) {
    if (!st) return;
    st->last_seen_bit_tx = 0.0;
    st->stale_decoder_count = 0;
    st->bit_sync_done = false;
    st->bit_epochs = 0;
    st->ms_in_current_bit = 0;
    st->pending_rollover = 0;
    st->bit_accumulator = 0;
    st->has_prev_epoch = false;
    st->sbas_sym_count = 0;
    memset(st->bit_sync_hist, 0, sizeof(st->bit_sync_hist));
}

void l1if_c_chan_reset(l1if_c_chan_state_t *st) {
    if (!st) return;
    st->ema_doppler = 0.0f;      st->ema_cn0 = 0.0f;
    st->smooth_code_phase = 0.0; st->hatch_sub_ms = 0.0;      st->hatch_count = 0;
    st->adr_cycles = 0.0;        st->adr_lock_ms = 0U;
    st->adr_valid = false;       st->adr_cycle_slip = false;
    st->ema_i = 0.0f;            st->ema_q = 0.0f;            st->ui_update_counter = 0;
    st->display_mag = 0.0f;      st->display_angle = 0.0f;
    st->chan_pli = 0.0f;         st->chan_fault_count = 0;
    st->last_seen_bit_tx = 0.0;  st->stale_decoder_count = 0;
    st->bit_sync_done = false;   st->bit_epochs = 0;          st->ms_in_current_bit = 0;
    st->pending_rollover = 0;    st->eph_logged = false;
    st->has_prev_epoch = false;  st->sbas_sym_count = 0;
    memset(st->bit_sync_hist, 0, sizeof(st->bit_sync_hist));
}

bool l1if_c_chan_check_telemetry_gap(uint64_t *prev_sys_epoch_ms, uint64_t cur_epoch_ms, uint64_t *out_dropped_ms) {
    if (out_dropped_ms) *out_dropped_ms = 0ULL;
    if (!prev_sys_epoch_ms) return false;
    bool gap = (*prev_sys_epoch_ms > 0ULL && cur_epoch_ms > *prev_sys_epoch_ms + 1ULL);
    if (gap && out_dropped_ms) *out_dropped_ms = cur_epoch_ms - *prev_sys_epoch_ms - 1ULL;
    *prev_sys_epoch_ms = cur_epoch_ms;
    return gap;
}

static void step_hatch_and_adr_c(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch) {
    double raw_sub_ms = (double)ch->epoch_idx / L1IF_SAMPLES_PER_MS_D;
    float cn0_check = (st->ema_cn0 > 0.0f) ? st->ema_cn0 : ch->c_n0_db_hz;
    bool phase_lock_valid = (st->chan_pli >= 0.55f && cn0_check >= 31.0f);

    if (phase_lock_valid) {
        if (!st->adr_valid) {
            st->adr_cycles = 0.0;
            st->adr_lock_ms = 1U;
            st->adr_valid = true;
        } else {
            st->adr_cycles += (double)ch->doppler_hz * 0.001;
            st->adr_lock_ms++;
        }
    } else {
        if (st->adr_valid) st->adr_cycle_slip = true;
        st->adr_valid = false;
        st->adr_lock_ms = 0U;
    }

    if (!phase_lock_valid || st->hatch_count == 0) {
        st->hatch_sub_ms = raw_sub_ms;
        st->hatch_count = phase_lock_valid ? 1 : 0;
        return;
    }

    double irq_ms = (double)L1IF_HW_EPOCH_TICKS / L1IF_SAMPLES_PER_MS_D;
    double pred_sub_ms = st->hatch_sub_ms - (irq_ms - 1.0) - ((double)ch->doppler_hz / 1575420000.0);
    double diff = raw_sub_ms - pred_sub_ms;
    if (diff > 0.5) pred_sub_ms += 1.0;
    else if (diff < -0.5) pred_sub_ms -= 1.0;

    if (st->hatch_count < 100000) st->hatch_count++;
    double alpha_h = 1.0 / (double)st->hatch_count;

    if (fabs(raw_sub_ms - pred_sub_ms) > 0.05) {
        st->hatch_sub_ms = raw_sub_ms;
        st->hatch_count = 1;
    } else {
        st->hatch_sub_ms = (1.0 - alpha_h) * pred_sub_ms + alpha_h * raw_sub_ms;
    }
}

static void step_sbas_sync_c(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch, l1if_c_chan_sync_events_t *ev) {
    int32_t ip = ch->i_prompt;
    if (!st->bit_sync_done) {
        if (st->chan_pli > 0.30f && ch->c_n0_db_hz > 31.0f) {
            if (((ip > 0) ? 1 : -1) != ((st->prev_ip > 0) ? 1 : -1)) st->bit_sync_hist[st->bit_sync_idx % 2]++;
            st->bit_sync_idx = (st->bit_sync_idx + 1) % 2;
            if (++st->bit_epochs >= 400) {
                int b0 = st->bit_sync_hist[0], b1 = st->bit_sync_hist[1];
                int max_flips = (b0 > b1) ? b0 : b1, min_flips = (b0 < b1) ? b0 : b1;
                if (max_flips >= 40 && max_flips > min_flips * 3) {
                    st->bit_boundary_offset = (b0 > b1) ? 0 : 1;
                    st->bit_sync_done = true;
                    st->sbas_sym_count = 0;
                    ev->need_waas_decoder_create = true;
                    ev->lock_bin = st->bit_boundary_offset;
                    ev->lock_max_flips = max_flips;
                    ev->lock_min_flips = min_flips;
                } else {
                    st->bit_epochs = 0;
                    st->bit_sync_hist[0] = 0;
                    st->bit_sync_hist[1] = 0;
                }
            }
        }
    } else {
        if ((st->bit_sync_idx % 2) == st->bit_boundary_offset) {
            st->sbas_sym_count++;
            if (ev->num_waas_syms < 2) ev->waas_syms[ev->num_waas_syms++] = st->bit_accumulator;
            st->bit_accumulator = 0;
        }
        st->bit_accumulator += ip;
        st->bit_sync_idx = (st->bit_sync_idx + 1) % 2;
    }
}

static void step_gps_sync_c(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch, l1if_c_chan_sync_events_t *ev) {
    int32_t ip = ch->i_prompt;
    if (!st->bit_sync_done) {
        if (st->chan_pli > 0.18f && ch->c_n0_db_hz > 28.5f) {
            if (((ip > 0) ? 1 : -1) != ((st->prev_ip > 0) ? 1 : -1)) st->bit_sync_hist[st->bit_sync_idx]++;
            st->bit_sync_idx = (st->bit_sync_idx + 1) % 20;
            if (++st->bit_epochs >= 1000) {
                int max_flips = 0, total_flips = 0;
                for (int idx = 0; idx < 20; ++idx) {
                    total_flips += st->bit_sync_hist[idx];
                    if (st->bit_sync_hist[idx] > max_flips) {
                        max_flips = st->bit_sync_hist[idx];
                        st->bit_boundary_offset = idx;
                    }
                }
                int other_flips = total_flips - max_flips;
                if (max_flips >= 12 && max_flips <= 40 && max_flips > other_flips) {
                    st->bit_sync_done = true;
                    st->bit_accumulator = 0;
                    st->ms_in_current_bit = (st->bit_sync_idx + 20 - st->bit_boundary_offset) % 20;
                    st->pending_rollover = 0;
                    ev->need_gps_decoder_create = true;
                    ev->lock_bin = st->bit_boundary_offset;
                    ev->lock_max_flips = max_flips;
                } else {
                    st->bit_epochs = 0;
                    memset(st->bit_sync_hist, 0, sizeof(st->bit_sync_hist));
                }
            }
        }
    } else {
        if (st->ms_in_current_bit >= 20) {
            if (ev->num_gps_bits < 2) ev->gps_bits[ev->num_gps_bits++] = (st->bit_accumulator > 0) ? (int8_t)1 : (int8_t)-1;
            st->bit_accumulator = 0;
            st->ms_in_current_bit -= 20;
        }
        st->bit_accumulator += ip;
        st->ms_in_current_bit++;
        st->bit_sync_idx = (st->bit_sync_idx + 1) % 20;
    }
}

void l1if_c_chan_step_1ms(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch, l1if_c_chan_sync_events_t *out_ev) {
    if (out_ev) memset(out_ev, 0, sizeof(*out_ev));
    if (!st || !ch || !out_ev) return;

    if (ch->state == L1IF_CHAN_STATE_IDLE) {
        st->eviction_pending = false;
        st->first_seen_tracked_ms = 0ULL;
        if (st->last_prn != 0U) {
            l1if_c_chan_reset(st);
            st->last_prn = 0U;
            out_ev->need_decoder_reset = true;
        }
        return;
    }

    if (ch->prn != st->last_prn || ch->assign_seq != st->last_assign_seq) {
        st->eviction_pending = false;
        l1if_c_chan_reset(st);
        st->last_prn = ch->prn;
        st->last_assign_seq = ch->assign_seq;
        st->first_seen_tracked_ms = (ch->tracked_ms > 250U) ? (uint64_t)ch->tracked_ms : 250ULL;
        out_ev->need_decoder_reset = true;
    }

    if (ch->state != L1IF_CHAN_STATE_NARROW) return;

    int ca_epochs_this_irq = 1;
    if (st->has_prev_epoch) {
        int32_t ep_diff = (int32_t)ch->epoch_idx - (int32_t)st->prev_epoch_idx;
        if (ep_diff > 8184) ca_epochs_this_irq = 2;
        else if (ep_diff < -8184) ca_epochs_this_irq = 0;
    }
    st->prev_epoch_idx = ch->epoch_idx;
    st->has_prev_epoch = true;

    st->chan_pli = ch->pli;
    step_hatch_and_adr_c(st, ch);

    bool is_sbas = (ch->prn >= 120U);
    for (int e_iter = 0; e_iter < ca_epochs_this_irq; ++e_iter) {
        if (is_sbas) step_sbas_sync_c(st, ch, out_ev);
        else step_gps_sync_c(st, ch, out_ev);
        st->prev_ip = ch->i_prompt;
    }
}

bool l1if_c_chan_handle_ui_lifecycle(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch, bool *out_need_decoder_reset) {
    if (out_need_decoder_reset) *out_need_decoder_reset = false;
    if (!st || !ch) return false;
    if (ch->state == L1IF_CHAN_STATE_IDLE) {
        st->eviction_pending = false;
        st->first_seen_tracked_ms = 0ULL;
        l1if_c_chan_reset(st);
        if (out_need_decoder_reset) *out_need_decoder_reset = true;
        return false;
    }
    if (ch->prn != st->last_prn || ch->assign_seq != st->last_assign_seq) {
        st->eviction_pending = false;
        l1if_c_chan_reset(st);
        st->last_prn = ch->prn;
        st->last_assign_seq = ch->assign_seq;
        st->first_seen_tracked_ms = (ch->tracked_ms > 250U) ? (uint64_t)ch->tracked_ms : 250ULL;
        if (out_need_decoder_reset) *out_need_decoder_reset = true;
    }
    return !st->eviction_pending;
}

void l1if_c_chan_eval_eviction(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch,
                               bool is_masked, bool has_locked_nav, l1if_c_chan_evict_result_t *out_res) {
    if (out_res) memset(out_res, 0, sizeof(*out_res));
    if (!st || !ch) return;

    st->ema_cn0 = (st->ema_cn0 == 0.0f) ? ch->c_n0_db_hz : (0.95f * st->ema_cn0 + 0.05f * ch->c_n0_db_hz);

    if (ch->state == L1IF_CHAN_STATE_PULL_IN || ch->state == L1IF_CHAN_STATE_WIDE) {
        st->chan_pli = 1.0f;
        st->chan_fault_count = 0;
        return;
    }
    if (ch->state != L1IF_CHAN_STATE_NARROW) return;

    int64_t elapsed_ms = ((uint64_t)ch->tracked_ms > st->first_seen_tracked_ms)
                             ? (int64_t)((uint64_t)ch->tracked_ms - st->first_seen_tracked_ms) : 0;
    int timeout = (ch->prn >= 120U) ? 120000 : 45000;
    bool failed_to_sync = (!has_locked_nav && elapsed_ms > (int64_t)timeout);
    bool bad_signal = (!has_locked_nav && elapsed_ms > 15000 && (st->chan_pli < 0.12f || st->ema_cn0 < 28.0f)) ||
                      (has_locked_nav && (st->chan_pli < 0.15f || st->ema_cn0 < 27.5f));

    if (isnan(ch->c_n0_db_hz) || bad_signal) st->chan_fault_count += 2;
    else if (st->chan_fault_count > 0) st->chan_fault_count--;

    if (is_masked || failed_to_sync || st->chan_fault_count > 250) {
        st->eviction_pending = true;
        l1if_c_chan_reset(st);
        if (out_res) { out_res->should_evict = true; out_res->failed_to_sync = failed_to_sync; }
    }
}

void l1if_c_chan_update_ui_emas(l1if_c_chan_state_t *st, const l1if_c_chan_epoch_in_t *ch) {
    if (!st || !ch) return;

    st->ema_doppler = (st->ema_doppler == 0.0f) ? ch->doppler_hz : (0.92f * st->ema_doppler + 0.08f * ch->doppler_hz);
    double inst_cp = (double)ch->epoch_idx / L1IF_SAMPLES_PER_CHIP_D;
    st->smooth_code_phase = (st->smooth_code_phase == 0.0) ? inst_cp : ((double)0.90f * st->smooth_code_phase + (double)0.10f * inst_cp);

    const float alpha = 0.02f;
    if (st->ema_i == 0.0f && st->ema_q == 0.0f) {
        st->ema_i = (float)ch->i_prompt;
        st->ema_q = (float)ch->q_prompt;
    } else {
        st->ema_i = (alpha * (float)ch->i_prompt) + ((1.0f - alpha) * st->ema_i);
        st->ema_q = (alpha * (float)ch->q_prompt) + ((1.0f - alpha) * st->ema_q);
    }

    if (++st->ui_update_counter >= 15 || st->display_mag == 0.0f) {
        st->ui_update_counter = 0;
        float raw_mag = sqrtf(st->ema_i * st->ema_i + st->ema_q * st->ema_q);
        float raw_angle = atan2f(fabsf(st->ema_q), fabsf(st->ema_i)) * (180.0f / L1IF_PI_F);
        float rmag = roundf(raw_mag / 100.0f) * 100.0f;
        st->display_mag = (rmag > 100.0f) ? rmag : 100.0f;
        st->display_angle = 0.9f * st->display_angle + 0.1f * raw_angle;
    }
}
