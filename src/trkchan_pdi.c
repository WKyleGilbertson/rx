#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <math.h>
#include <string.h>
#include "trkchan.h"

void trk_pdi_reset_accum(channel_tracker_t *trk)
{
    if (!trk) return;
    trk->acc_ip = 0; trk->acc_qp = 0;
    trk->acc_ie = 0; trk->acc_qe = 0;
    trk->acc_il = 0; trk->acc_ql = 0;
    trk->acc_in = 0; trk->acc_qn = 0;
    trk->acc_noise_pwr = 0.0;
    trk->acc_count = 0U;
}

static void mark_config_change(channel_tracker_t *trk, uint8_t reason, bool nms_changed)
{
    trk->config_dirty = true;
    trk->last_cfg_reason = reason;
    if (nms_changed) {
        trk_pdi_reset_accum(trk);
        trk->pdi_align_wait = false;
        trk->pdi_stable_ms = 0U;
        trk->slip_streak = 0U;
        trk->pdi_guard = 1U;
    }
}

static void drop_pdi_to_1ms(channel_tracker_t *trk, uint8_t reason)
{
    bool changed = (trk->nms != SPC_NMS_1MS);
    trk->nms = (uint8_t)SPC_NMS_1MS;
    trk->pdi_align_wait = false;
    trk->edge_locked = false;
    trk->edge_epochs = 0U;
    memset(trk->edge_hist, 0, sizeof(trk->edge_hist));
    trk_pdi_reset_accum(trk);
    if (changed) {
        mark_config_change(trk, reason, true);
    }
}

int trk_pdi_advance_epoch_phase(channel_tracker_t *trk, uint16_t epoch_idx)
{
    int ca_epochs = 1;
    if (trk->has_prev_epoch_idx) {
        int32_t ep_diff = (int32_t)epoch_idx - (int32_t)trk->prev_epoch_idx;
        if (ep_diff > 8184) ca_epochs = 2;
        else if (ep_diff < -8184) ca_epochs = 0;
    }
    trk->prev_epoch_idx = epoch_idx;
    trk->has_prev_epoch_idx = true;
    return ca_epochs;
}

void trk_pdi_observe_edge_1ms(channel_tracker_t *trk, int32_t ip, int32_t prev_ip, int ca_epochs)
{
    if (trk->edge_period == 0U) trk->edge_period = trk->is_sbas ? 2U : 20U;
    if (trk->nms != SPC_NMS_1MS || trk->use_fll || trk->edge_locked) {
        return;
    }

    float min_pli = trk->is_sbas ? 0.30f : 0.25f;
    float min_cn0 = trk->is_sbas ? 31.0f : 28.5f;
    if (ca_epochs == 1 && trk->filtered_pli > min_pli && trk->current_cn0_dbhz > min_cn0) {
        bool sign_flip = ((ip > 0) != (prev_ip > 0));
        if (sign_flip && trk->edge_phase < trk->edge_period) {
            trk->edge_hist[trk->edge_phase]++;
        }
        trk->edge_epochs++;

        if (trk->is_sbas && trk->edge_epochs >= 400U) {
            uint16_t b0 = trk->edge_hist[0];
            uint16_t b1 = trk->edge_hist[1];
            uint16_t max_f = (b0 > b1) ? b0 : b1;
            uint16_t min_f = (b0 < b1) ? b0 : b1;
            if (max_f >= 40U && max_f > (uint16_t)(min_f * 3U)) {
                trk->edge_bin = (b0 > b1) ? 0U : 1U;
                trk->edge_locked = true;
            } else {
                trk->edge_epochs = 0U;
                trk->edge_hist[0] = 0U;
                trk->edge_hist[1] = 0U;
            }
        } else if (!trk->is_sbas && trk->edge_epochs >= 1000U) {
            uint16_t max_f = 0U;
            uint32_t total_f = 0U;
            uint8_t best_bin = 0U;
            for (uint8_t i = 0U; i < 20U; ++i) {
                total_f += trk->edge_hist[i];
                if (trk->edge_hist[i] > max_f) {
                    max_f = trk->edge_hist[i];
                    best_bin = i;
                }
            }
            uint32_t other_f = total_f - (uint32_t)max_f;
            if (max_f >= 12U && max_f <= 40U && (uint32_t)max_f > other_f * 2U) {
                trk->edge_bin = best_bin;
                trk->edge_locked = true;
            } else {
                trk->edge_epochs = 0U;
                memset(trk->edge_hist, 0, sizeof(trk->edge_hist));
            }
        }
    }
}

bool trk_pdi_handle_rollover_or_wait(channel_tracker_t *trk, uint8_t pdi_ms, int ca_epochs)
{
    if (trk->nms == SPC_NMS_1MS) {
        trk->pdi_align_wait = false;
        return false;
    }
    if (trk->edge_period == 0U) trk->edge_period = trk->is_sbas ? 2U : 20U;
    if (ca_epochs == 0) return true;

    /* Ride through normal C/A double-rollover without slip-drop or wiping edge_locked */
    if (ca_epochs > 1) {
        trk_pdi_reset_accum(trk);
        trk->edge_phase = (uint8_t)((trk->edge_phase + (uint8_t)ca_epochs) % trk->edge_period);
        trk->pdi_align_wait = true;
        trk->pdi_guard = 1U;
        return true;
    }
    if (trk->pdi_align_wait) {
        uint8_t rel = (uint8_t)((trk->edge_phase + trk->edge_period - trk->edge_bin) % trk->edge_period);
        if ((rel % pdi_ms) == 0U) {
            trk->pdi_align_wait = false;
            trk->pdi_guard = 1U;
            return false;
        }
        trk->edge_phase = (uint8_t)((trk->edge_phase + 1U) % trk->edge_period);
        return true;
    }
    return false;
}

void trk_pdi_step_subepoch(channel_tracker_t *trk, int ca_epochs)
{
    if (trk->edge_period == 0U) trk->edge_period = trk->is_sbas ? 2U : 20U;
    if (ca_epochs > 0) {
        trk->edge_phase = (uint8_t)((trk->edge_phase + (uint8_t)ca_epochs) % trk->edge_period);
    }
}

void trk_pdi_eval_transitions(channel_tracker_t *trk,
                              float current_pli,
                              float carr_err_cycles,
                              float code_err_chips,
                              int ca_epochs)
{
    if (trk->edge_period == 0U) trk->edge_period = trk->is_sbas ? 2U : 20U;
    uint8_t pdi_ms = spc_nms_to_ms(trk->nms);
    uint8_t cur_phase = trk->edge_phase;
    uint8_t next_phase = (ca_epochs > 0)
        ? (uint8_t)((cur_phase + (uint8_t)ca_epochs) % trk->edge_period)
        : cur_phase;

    /* Keep acquisition and FLL pull-in strictly at wide spacing and 1 ms PDI */
    if (trk->use_fll) {
        trk->narrow_lock_ms = 0U;
        trk->pdi_stable_ms = 0U;
        if (trk->nms != SPC_NMS_1MS) {
            drop_pdi_to_1ms(trk, (uint8_t)TRK_CFG_REASON_SLIP_DROP);
        }
        trk->edge_phase = next_phase;
        return;
    }

    /* 1. Immediate drop-back to 1 ms PDI on phase slip, PLI loss, or C/N0 drop */
    if (trk->nms > SPC_NMS_1MS) {
        bool inst_bad = (current_pli < 0.0f || fabsf(carr_err_cycles) > 0.18f);
        if (inst_bad) {
            if (trk->slip_streak < 255U) trk->slip_streak++;
        } else {
            trk->slip_streak = 0U;
        }
        if (trk->filtered_pli < 0.45f || trk->current_cn0_dbhz < 28.0f || trk->slip_streak >= 2U) {
            drop_pdi_to_1ms(trk, (uint8_t)TRK_CFG_REASON_SLIP_DROP);
        }
    }

    /* 2. Dynamic hardware narrow correlator transition & loss-of-lock widening */
    if (trk->spacing != trk->target_spacing) {
        bool ready_narrow = (trk->tracked_ms >= 350ULL &&
                             trk->filtered_pli > 0.65f &&
                             trk->current_cn0_dbhz >= 30.0f &&
                             fabsf(code_err_chips) < 0.20f);
        if (ready_narrow) {
            if (trk->narrow_lock_ms < 1000U) {
                trk->narrow_lock_ms = (uint16_t)(trk->narrow_lock_ms + pdi_ms);
            }
            if (trk->narrow_lock_ms >= 50U) {
                trk->spacing = trk->target_spacing;
                trk->wide_fault_ms = 0U;
                mark_config_change(trk, (uint8_t)TRK_CFG_REASON_NARROW, false);
            }
        } else {
            trk->narrow_lock_ms = 0U;
        }
    } else if (trk->spacing < SPC_SPACING_DEFAULT) {
        if (trk->filtered_pli < 0.25f) {
            if (trk->wide_fault_ms < 1000U) {
                trk->wide_fault_ms = (uint16_t)(trk->wide_fault_ms + pdi_ms);
            }
            if (trk->wide_fault_ms >= 200U) {
                trk->spacing = (uint8_t)SPC_SPACING_DEFAULT;
                trk->narrow_lock_ms = 0U;
                trk->wide_fault_ms = 0U;
                if (trk->nms != SPC_NMS_1MS) {
                    drop_pdi_to_1ms(trk, (uint8_t)TRK_CFG_REASON_SLIP_DROP);
                }
                mark_config_change(trk, (uint8_t)TRK_CFG_REASON_WIDE, false);
            }
        } else {
            trk->wide_fault_ms = 0U;
        }
    }

    /* 3. Edge-gated software coherent PDI step-up (0->1->2->3 GPS; SBAS stays at 1 ms):
     *    Fire at the end of the last ms BEFORE edge_bin ((cur_phase + 1) % period == edge_bin)
     *    so the first sample of the new multi-ms coherent window is always ms 0 (edge_bin). */
    if (trk->nms < trk->max_nms) {
        bool stable = (trk->edge_locked &&
                       trk->filtered_pli >= 0.75f &&
                       trk->current_cn0_dbhz >= 30.0f &&
                       fabsf(carr_err_cycles) < 0.08f);
        if (stable) {
            if (trk->pdi_stable_ms < 10000U) {
                trk->pdi_stable_ms = (uint16_t)(trk->pdi_stable_ms + pdi_ms);
            }
            bool on_edge = (ca_epochs == 1 &&
                            (uint8_t)((cur_phase + 1U) % trk->edge_period) == trk->edge_bin);
            if (trk->pdi_stable_ms >= 500U && on_edge) {
                trk->nms = spc_clamp_nms_for_prn(trk->prn, (uint8_t)(trk->nms + 1U));
                mark_config_change(trk, (uint8_t)TRK_CFG_REASON_PDI_UP, true);
            }
        } else {
            trk->pdi_stable_ms = 0U;
        }
    }

    trk->edge_phase = next_phase;
}

void trk_chan_set_targets(channel_tracker_t *trk, uint8_t target_spacing, uint8_t max_nms)
{
    if (!trk) return;
    trk->target_spacing = spc_clamp_spacing(target_spacing);
    trk->max_nms = spc_clamp_nms_for_prn(trk->prn, max_nms);

    if (trk->nms > trk->max_nms) {
        trk->nms = (uint8_t)SPC_NMS_1MS;
        mark_config_change(trk, (uint8_t)TRK_CFG_REASON_RECONFIG, true);
    }
    if (!trk->use_fll && trk->filtered_pli > 0.65f && trk->spacing != trk->target_spacing) {
        trk->spacing = trk->target_spacing;
        mark_config_change(trk, (uint8_t)TRK_CFG_REASON_RECONFIG, false);
    }
}

bool trk_chan_take_config_update(channel_tracker_t *trk,
                                 uint8_t *out_spacing,
                                 uint8_t *out_nms,
                                 uint8_t *out_reason)
{
    if (!trk || !trk->config_dirty) return false;
    trk->config_dirty = false;
    if (out_spacing) *out_spacing = trk->spacing;
    if (out_nms) *out_nms = trk->nms;
    if (out_reason) *out_reason = trk->last_cfg_reason;
    return true;
}

void trk_chan_confirm_hw_spacing(channel_tracker_t *trk, uint8_t applied_spacing)
{
    if (!trk) return;
    trk->spacing = spc_clamp_spacing(applied_spacing);
}

const char *trk_cfg_reason_str(uint8_t reason)
{
    switch (reason) {
        case TRK_CFG_REASON_NARROW:     return "narrow";
        case TRK_CFG_REASON_WIDE:       return "wide";
        case TRK_CFG_REASON_PDI_UP:     return "pdi-up";
        case TRK_CFG_REASON_SLIP_DROP:  return "slip-drop";
        case TRK_CFG_REASON_STALL_DROP: return "stall-drop";
        case TRK_CFG_REASON_RECONFIG:   return "reconfig";
        default:                        return "none";
    }
}
