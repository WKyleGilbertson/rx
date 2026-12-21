#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "l1if_hal.h"
#include "l1iftrkd_chan.h"

void trkd_log(const char *fmt, ...)
{
    time_t now = time(NULL);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    char tbuf[32];
    strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tm_now);
    printf("[%s] ", tbuf);
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    printf("\n");
}

static void apply_pending_hw_config(int spc_fd, uint8_t ch_idx, trkd_active_channel_t *ch,
                                    uint8_t prev_sp, uint8_t prev_nms)
{
    uint8_t new_sp = 0U, new_nms = 0U, reason = 0U;
    if (!trk_chan_take_config_update(&ch->tracker, &new_sp, &new_nms, &reason)) {
        return;
    }
    uint8_t applied_sp = new_sp;
    /* Hardware stays permanently at nms = 0 (1 ms dumps); only spacing updates in-flight */
    if (new_sp != prev_sp) {
        channel_config_t applied;
        memset(&applied, 0, sizeof(applied));
        if (hal_spc_set_channel_mode(spc_fd, ch_idx, new_sp, (uint8_t)SPC_NMS_1MS, &applied) == 0) {
            applied_sp = applied.spacing;
            trk_chan_confirm_hw_spacing(&ch->tracker, applied_sp);
        }
    }
    trkd_log("[TRK-CFG] CH %u (PRN %02u) @ %u ms | sp:%u->%u | nms:%u(%ums)->%u(%ums) | reason:%s | CN0:%4.1f | PLI:%+.2f",
             (unsigned)ch_idx, (unsigned)ch->prn, (unsigned)trk_chan_get_tracked_ms(&ch->tracker),
             (unsigned)prev_sp, (unsigned)applied_sp,
             (unsigned)prev_nms, (unsigned)spc_nms_to_ms(prev_nms),
             (unsigned)new_nms, (unsigned)spc_nms_to_ms(new_nms),
             trk_cfg_reason_str(reason),
             (double)trk_chan_get_cn0_dbhz(&ch->tracker),
             (double)trk_chan_get_pli(&ch->tracker));
}

static uint8_t resolve_target_spacing(const struct ChannelControlCommand *cmd,
                                      const trkd_runtime_cfg_t *rt_cfg)
{
    if ((cmd->cmd_flags & CH_CTRL_FLAG_SET_SPACING) != 0U || cmd->correlator_spacing != 0U) {
        return spc_clamp_spacing(cmd->correlator_spacing);
    }
    return spc_clamp_spacing(rt_cfg->default_spacing);
}

static uint8_t resolve_max_nms(uint8_t prn, const struct ChannelControlCommand *cmd,
                               const trkd_runtime_cfg_t *rt_cfg)
{
    if ((cmd->cmd_flags & CH_CTRL_FLAG_SET_MAX_NMS) != 0U || cmd->max_pdi_nms != 0U) {
        return spc_clamp_nms_for_prn(prn, cmd->max_pdi_nms);
    }
    return spc_clamp_nms_for_prn(prn, rt_cfg->default_max_nms);
}

void trkd_handle_cmd(int spc_fd, trkd_active_channel_t channels[NUM_CHANNELS],
                     const struct ChannelControlCommand *cmd, const trkd_runtime_cfg_t *rt_cfg)
{
    if (!cmd || !rt_cfg || cmd->channel_idx >= NUM_CHANNELS) return;
    trkd_active_channel_t *ch = &channels[cmd->channel_idx];

    if (cmd->enable && (cmd->cmd_flags & CH_CTRL_FLAG_RECONFIG_ONLY) != 0U && ch->enabled) {
        uint8_t prev_sp = trk_chan_get_spacing(&ch->tracker);
        uint8_t prev_nms = trk_chan_get_nms(&ch->tracker);
        uint8_t tgt_sp = resolve_target_spacing(cmd, rt_cfg);
        uint8_t max_nms = resolve_max_nms(ch->prn, cmd, rt_cfg);
        trk_chan_set_targets(&ch->tracker, tgt_sp, max_nms);
        apply_pending_hw_config(spc_fd, cmd->channel_idx, ch, prev_sp, prev_nms);
        return;
    }

    ch->enabled = cmd->enable;
    if (ch->debug_log) { fclose(ch->debug_log); ch->debug_log = NULL; }

    if (cmd->enable) {
        ch->prn = cmd->target_prn;
        ch->assign_seq++;
        if (ch->assign_seq == 0U) ch->assign_seq = 1U;

        uint8_t tgt_sp = resolve_target_spacing(cmd, rt_cfg);
        uint8_t max_nms = resolve_max_nms(ch->prn, cmd, rt_cfg);

        /* Always start acquisition & pull-in at wide spacing (8 clocks) and nms = 0 (1 ms) */
        trk_chan_init_cfg(&ch->tracker, (float)cmd->seed_doppler_hz, ch->prn, tgt_sp, max_nms);
        ch->pipeline_flush_count = 3;

        channel_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        hal_spc_assign_channel(spc_fd, cmd->channel_idx, ch->prn,
                               cmd->seed_doppler_hz, cmd->seed_code_phase_chips,
                               (uint8_t)SPC_SPACING_DEFAULT, (uint8_t)SPC_NMS_1MS, &cfg);
        ch->diag_epochs = 0U;
        ch->prev_is_fll = true;
        ch->last_warn_epoch = 0U;
        ch->prev_ip = 0;
        ch->prev_qp = 0;
        ch->prev_epoch_idx = 0xFFFFU;
        ch->zombie_count = 0U;

        trkd_log("[+] ASSIGN CH %u -> PRN %02u | Dop: %+7.1f Hz | Chip: %4u | Sp:%u->%u MaxNMS:%u | G1: 0x%03X | G2: 0x%03X | CarrNCO: 0x%08X | CodeNCO: 0x%08X",
                 (unsigned)cmd->channel_idx, (unsigned)ch->prn, cmd->seed_doppler_hz,
                 (unsigned)cfg.code_phase, (unsigned)cfg.spacing, (unsigned)tgt_sp,
                 (unsigned)max_nms, (unsigned)cfg.g1_seed, (unsigned)cfg.g2_seed,
                 cfg.carr_freq, cfg.code_freq);
    } else {
        (void)hal_spc_set_channel_mode(spc_fd, cmd->channel_idx,
                                       (uint8_t)SPC_SPACING_DEFAULT, (uint8_t)SPC_NMS_1MS, NULL);
        trkd_log("[*] Daemon: Disabled CH %u (PRN %u)", (unsigned)cmd->channel_idx, (unsigned)ch->prn);
    }
}

void trkd_start_debug_logs(trkd_active_channel_t channels[NUM_CHANNELS])
{
    const char *log_dir = getenv("L1IF_LOG_DIR");
    if (!log_dir || !log_dir[0]) log_dir = "/tmp/l1if";
    mkdir(log_dir, 0777);

    for (int c = 0; c < NUM_CHANNELS; ++c) {
        trkd_active_channel_t *ch = &channels[c];
        if (!ch->enabled) continue;
        if (ch->debug_log) { fclose(ch->debug_log); ch->debug_log = NULL; }
        char fname[128];
        snprintf(fname, sizeof(fname), "%s/debug_prn%02u_%u.csv",
                 log_dir, (unsigned)ch->prn, (unsigned)time(NULL));
        ch->debug_log = fopen(fname, "w");
        if (ch->debug_log) {
            fprintf(ch->debug_log, "Epoch,IP,QP,IE,QE,IL,QL,IN,QN,Doppler,FLL,PLL,Spacing,NMS,Ready\n");
            ch->log_count = 0;
            trkd_log("[+] Daemon: On-demand log started for PRN %u -> %s", (unsigned)ch->prn, fname);
        }
    }
}

void trkd_close_debug_logs(trkd_active_channel_t channels[NUM_CHANNELS])
{
    for (int i = 0; i < NUM_CHANNELS; ++i) {
        if (channels[i].debug_log) { fclose(channels[i].debug_log); channels[i].debug_log = NULL; }
    }
}

static void set_obs_idle(struct ChannelObservables *obs)
{
    obs->state = TRACKING_STATE_IDLE;
    obs->spacing = 0U;
    obs->nms = 0U;
    obs->c_n0_db_hz = 0.0f;
    obs->pli = 0.0f;
    obs->doppler_hz = 0.0f;
    obs->tracked_ms = 0U;
}

void trkd_process_channel_epoch(int spc_fd, uint8_t ch_idx, trkd_active_channel_t *ch,
                                const struct spc_channel_data *hw, struct ChannelObservables *obs,
                                uint64_t epoch_counter_ms, const trkd_runtime_cfg_t *rt_cfg)
{
    obs->prn = ch->prn;
    obs->i_prompt = hw->ip; obs->q_prompt = hw->qp;
    obs->i_early = hw->ie;  obs->q_early = hw->qe;
    obs->i_late = hw->il;   obs->q_late = hw->ql;
    obs->i_noise = hw->in;  obs->q_noise = hw->qn;
    obs->carrier_phase = hw->carrier_phase;
    obs->epoch_idx = hw->epoch_idx;
    obs->epoch_cnt = hw->epoch_cnt;
    obs->data_ready = hw->data_ready;
    obs->assign_seq = ch->assign_seq;

    if (!ch->enabled) { set_obs_idle(obs); return; }

    uint8_t pre_sp = trk_chan_get_spacing(&ch->tracker);
    uint8_t pre_nms = trk_chan_get_nms(&ch->tracker);
    obs->spacing = pre_sp;
    obs->nms = pre_nms;

    if (ch->pipeline_flush_count > 0) {
        obs->state = TRACKING_STATE_PULL_IN;
        obs->pli = 1.0f;
        obs->tracked_ms = 0U;
        ch->pipeline_flush_count--;
        return;
    }

    /* Hardware stays permanently at nms = 0 (1 ms dumps); 10 ms freeze triggers reset */
    if (hw->ip == ch->prev_ip && hw->qp == ch->prev_qp && hw->epoch_idx == ch->prev_epoch_idx) {
        ch->zombie_count++;
        if (ch->zombie_count >= 10U) {
            trkd_log("[!] ZOMBIE WATCHDOG: CH %u (PRN %02u) frozen at IP=%d QP=%d idx=%u cnt=%u for %u ms (sp=%u nms=%u) | CodeNCO=0x%08X CarrNCO=0x%08X Dop=%+.1f Hz! Resetting channel.",
                     (unsigned)ch_idx, (unsigned)ch->prn, hw->ip, hw->qp,
                     (unsigned)hw->epoch_idx, (unsigned)hw->epoch_cnt, (unsigned)ch->zombie_count,
                     (unsigned)pre_sp, (unsigned)pre_nms,
                     obs->code_dphase, obs->carr_dphase, (double)trk_chan_get_doppler(&ch->tracker));
            hal_spc_reset_channel(spc_fd, ch_idx);
            if (ch->debug_log) { fclose(ch->debug_log); ch->debug_log = NULL; }
            ch->enabled = false;
            ch->zombie_count = 0U;
            set_obs_idle(obs);
            return;
        }
    } else {
        ch->prev_ip = hw->ip; ch->prev_qp = hw->qp;
        ch->prev_epoch_idx = hw->epoch_idx; ch->zombie_count = 0U;
    }

    channel_nco_update_t upd = trk_chan_process_epoch(&ch->tracker, hw, ch_idx);
    bool pdi_done = trk_chan_pdi_updated(&ch->tracker);
    if (pdi_done) hal_spc_update_nco(spc_fd, &upd);
    apply_pending_hw_config(spc_fd, ch_idx, ch, pre_sp, pre_nms);

    obs->data_ready = pdi_done ? 1U : 0U;
    obs->c_n0_db_hz = trk_chan_get_cn0_dbhz(&ch->tracker);
    obs->pli = trk_chan_get_pli(&ch->tracker);
    obs->doppler_hz = trk_chan_get_doppler(&ch->tracker);
    obs->tracked_ms = trk_chan_get_tracked_ms(&ch->tracker);
    obs->state = trk_chan_is_fll(&ch->tracker) ? TRACKING_STATE_WIDE_TRACKING : TRACKING_STATE_NARROW_TRACKING;
    obs->carr_dphase = upd.carr_freq;
    obs->code_dphase = upd.code_freq;

    ch->diag_epochs++;
    bool cur_is_fll = trk_chan_is_fll(&ch->tracker);
    bool is_milestone = (ch->diag_epochs == 1U || ch->diag_epochs == 4U ||
                         ch->diag_epochs == 50U || ch->diag_epochs == 250U ||
                         ch->diag_epochs == 1000U);
    bool mode_changed = (ch->diag_epochs > 1U && cur_is_fll != ch->prev_is_fll);
    bool is_degraded = (ch->diag_epochs > 1000U &&
                        (ch->tracker.filtered_pli < 0.50f || obs->c_n0_db_hz < 32.0f) &&
                        (ch->last_warn_epoch == 0U || (ch->diag_epochs - ch->last_warn_epoch) >= 5000U));
    bool is_periodic = (rt_cfg->diag_verbose && (ch->diag_epochs % 5000U == 0U));

    if (is_milestone || mode_changed || is_degraded || is_periodic) {
        const char *tag = is_degraded ? "[DIAG-WARN]" : "[DIAG]";
        trkd_log("%s CH %u (PRN %02u) @ %5u ms | %s sp=%u nms=%u | IP:%7d QP:%7d | IE:%6d IL:%6d | Dop:%+7.1f Hz | FLL:%+6.1f | PLL:%+6.3f | CN0:%4.1f | PLI:%+.2f",
                 tag, (unsigned)ch_idx, (unsigned)ch->prn, (unsigned)ch->diag_epochs,
                 cur_is_fll ? "FLL" : "PLL", (unsigned)pre_sp, (unsigned)pre_nms,
                 hw->ip, hw->qp, hw->ie, hw->il,
                 (double)obs->doppler_hz, (double)trk_chan_get_fll_err(&ch->tracker),
                 (double)trk_chan_get_pll_err(&ch->tracker), (double)obs->c_n0_db_hz, (double)obs->pli);
        if (is_degraded) ch->last_warn_epoch = ch->diag_epochs;
    }
    ch->prev_is_fll = cur_is_fll;

    if (ch->debug_log && ch->log_count < 1000) {
        fprintf(ch->debug_log, "%llu,%d,%d,%d,%d,%d,%d,%d,%d,%f,%f,%f,%u,%u,%u\n",
                (unsigned long long)epoch_counter_ms,
                hw->ip, hw->qp, hw->ie, hw->qe, hw->il, hw->ql, hw->in, hw->qn,
                (double)obs->doppler_hz, (double)trk_chan_get_fll_err(&ch->tracker),
                (double)trk_chan_get_pll_err(&ch->tracker),
                (unsigned)pre_sp, (unsigned)pre_nms, (unsigned)obs->data_ready);
        if (++ch->log_count >= 1000) {
            fclose(ch->debug_log);
            ch->debug_log = NULL;
            trkd_log("[+] Daemon: PRN %u debug log complete (1000 epochs).", (unsigned)ch->prn);
        }
    }
}
