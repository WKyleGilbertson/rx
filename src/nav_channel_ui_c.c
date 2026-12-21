#include "nav_channel_c.h"
#include "constellation_c.h"
#include "eeprom_storage_c.h"
#include "nav_almanac_c.h"
#include "waas_store_c.h"
#include <stdio.h>
#include <string.h>

void l1if_c_nav_decode_almanac_iono_utc(const l1if_c_nav_decoder_t *dec) {
    if (!dec) return;
    uint8_t data_id = (uint8_t)((dec->subframe_words[2] >> 22) & 0x03U);
    uint8_t sv_id   = (uint8_t)((dec->subframe_words[2] >> 16) & 0x3FU);
    uint32_t wk = dec->staging_eph.week_number ? dec->staging_eph.week_number
                                               : dec->ephemeris.week_number;
    l1if_c_almanac_t alm;
    memset(&alm, 0, sizeof(alm));
    if (l1if_c_decode_almanac_word(dec->subframe_words, wk, &alm) && alm.is_valid) {
        if (l1if_c_constellation_commit_almanac(alm.prn, &alm)) {
            int total = l1if_c_constellation_get_almanac_count();
            printf("[ALM] Decoded Almanac for PRN %02d (via PRN %02d) | Toa:%u Health:0x%02X | Collected: %d/32\n",
                   alm.prn, dec->prn, alm.toa, alm.health, total);
        }
    } else if (data_id == 1U && sv_id == 56U) {
        l1if_c_iono_page_t iono;
        l1if_c_utc_page_t utc;
        memset(&iono, 0, sizeof(iono));
        memset(&utc, 0, sizeof(utc));
        l1if_c_decode_iono_utc_words(dec->subframe_words, &iono, &utc);
        l1if_c_constellation_commit_utc(&utc);
        if (l1if_c_eeprom_writes_enabled()) {
            l1if_c_eeprom_queue_subframe(dec->prn, 4, 18, dec->subframe_words);
        }
        if (l1if_c_constellation_commit_iono(&iono)) {
            printf("[IONO] Decoded Klobuchar Iono & UTC (via PRN %02d): a0=%.2e b0=%.2e dTls=%ds\n",
                   dec->prn, iono.alpha[0], iono.beta[0], utc.dt_ls);
        }
    }
}

void l1if_c_nav_log_ephem_event(const l1if_c_nav_decoder_t *dec, l1if_c_eph_event_t ev) {
    if (!dec || ev == L1IF_C_EPH_EVENT_NONE) return;
    const char *action = (ev == L1IF_C_EPH_EVENT_FIRST_LOCK) ? "decoded" :
                         (ev == L1IF_C_EPH_EVENT_IODE_REFRESHED) ? "IODE refreshed" : "cross-checked";
    printf("\n[NAV] PRN %02d | Ephemeris %s (%s)! Week: %u | Toc: %u | Toe: %u\n",
           dec->prn, action, dec->ephemeris.is_verified ? "DO-229 VERIFIED" : "PROVISIONAL",
           dec->ephemeris.week_number, dec->ephemeris.toc, dec->ephemeris.toe);
}

void l1if_c_nav_dispatch_gps_bit(l1if_c_nav_decoder_t *dec, int8_t bit,
                                 l1if_c_raw_nav_fn raw_cb, void *raw_ctx) {
    if (!dec) return;
    l1if_c_nav_step_result_t res;
    l1if_c_nav_decoder_process_bit(dec, bit, &res);
    if (res.sync_locked_now) {
        printf("[NAV] PRN %02d | Subframe Sync LOCKED! SF:%d TOW:%u (%s)\n",
               dec->prn, res.subframe_id, res.tow, dec->is_inverted ? "INV" : "NORM");
    }
    if (res.subframe_completed) {
        if (l1if_c_eeprom_writes_enabled()) {
            l1if_c_eeprom_queue_subframe(dec->prn, res.subframe_id, res.page_id, dec->subframe_words);
        }
        if (raw_cb) {
            uint8_t raw[30];
            l1if_c_nav_pack_raw_subframe(dec->subframe_words, raw);
            raw_cb((uint8_t)dec->prn, 30U, res.subframe_start_tow, raw, raw_ctx);
        }
        printf("[NAV] PRN %02d | Completed Subframe %d (TOW: %u)\n", dec->prn, res.subframe_id, res.tow);
        if (res.need_almanac_decode) l1if_c_nav_decode_almanac_iono_utc(dec);
        l1if_c_nav_log_ephem_event(dec, res.eph_event);
    }
}

void l1if_c_nav_dispatch_waas_event(l1if_c_waas_decoder_t *dec,
                                    const l1if_c_waas_frame_event_t *ev,
                                    bool quiet, l1if_c_raw_nav_fn raw_cb, void *raw_ctx) {
    if (!dec || !ev || !ev->frame_valid) return;
    if (raw_cb) raw_cb((uint8_t)dec->prn, 32U, ev->msg_start_tow, ev->raw_frame, raw_ctx);
    if (ev->first_lock && !quiet) {
        printf("[WAAS] PRN %3d | Frame Sync LOCKED! Preamble:0x%02X MT:%02u (%s, Phase:%d)\n",
               dec->prn, ev->preamble, ev->msg_type, ev->inv ? "INV" : "NORM", ev->locked_phase);
    }
    if (ev->mt9_decoded) {
        if (!quiet) {
            printf("[WAAS] PRN %3d | Decoded MT 9 GEO Ephemeris! t0:%u X:%.1f Y:%.1f Z:%.1f\n",
                   dec->prn, dec->eph.toa, dec->eph.x, dec->eph.y, dec->eph.z);
        }
    } else {
        if (ev->forward_to_corrections) {
            l1if_c_waas_store_ingest(dec->prn, ev->msg_type, ev->bits, ev->inv, ev->msg_start_tow);
        }
        if (!quiet) {
            printf("[WAAS] PRN %3d | Valid Message MT %02u (CRC Pass: %d)\n",
                   dec->prn, ev->msg_type, dec->crc_pass_count);
        }
    }
}

static l1if_c_chan_epoch_in_t to_ui_epoch_in(const struct ChannelObservables *ch) {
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

void l1if_c_chan_mgr_update_ui(l1if_c_chan_mgr_t *cm,
                               const struct TrackingEpochSnapshot *snap,
                               const bool masked_prns[256],
                               int64_t prn_cooldown_ms[256],
                               int64_t now_mono_ms,
                               ipc_queue_t *cmd_queue,
                               l1if_ui_chan_t out_ui[NUM_CHANNELS],
                               int *out_active_count,
                               int *out_free_channel,
                               uint32_t *latest_gps_week,
                               l1if_c_log_fn ui_log_cb,
                               l1if_c_log_fn debug_log_cb,
                               void *log_ctx) {
    if (!cm || !snap || !out_ui) return;
    pthread_mutex_lock(&cm->mtx);
    memset(out_ui, 0, sizeof(l1if_ui_chan_t) * NUM_CHANNELS);
    int active_count = 0;
    int free_channel = -1;

    for (int c = 0; c < NUM_CHANNELS; ++c) {
        const struct ChannelObservables *ch = &snap->channels[c];
        l1if_ui_chan_t *u = &out_ui[c];
        u->ch_idx = (uint8_t)c;
        u->prn = ch->prn;
        snprintf(u->state_str, sizeof(u->state_str), "IDLE  ");
        snprintf(u->sf_str, sizeof(u->sf_str), "---");

        l1if_c_chan_epoch_in_t in = to_ui_epoch_in(ch);
        bool need_dec_reset = false;
        bool active_chan = l1if_c_chan_handle_ui_lifecycle(&cm->ch[c], &in, &need_dec_reset);
        if (need_dec_reset) {
            cm->gps_dec_active[c] = false;
            cm->waas_dec_active[c] = false;
        }

        if (ch->state == TRACKING_STATE_IDLE) {
            if (free_channel == -1) free_channel = c;
            continue;
        }
        if (!active_chan) {
            snprintf(u->state_str, sizeof(u->state_str), "EVICT ");
            continue;
        }

        bool is_sbas = (ch->prn >= 120U);
        bool has_locked_nav = false;
        const char *st_s = "IDLE  ";

        if (ch->state == TRACKING_STATE_PULL_IN) {
            st_s = "WARMUP";
        } else if (ch->state == TRACKING_STATE_WIDE_TRACKING) {
            st_s = "FLL   ";
        } else if (ch->state == TRACKING_STATE_NARROW_TRACKING) {
            if (is_sbas) {
                st_s = cm->ch[c].bit_sync_done ? "WAASLK" : "PLL-LK";
                u->bit_synced = cm->ch[c].bit_sync_done ? 1U : 0U;
                if (cm->waas_dec_active[c]) {
                    const l1if_c_waas_decoder_t *wd = &cm->waas_dec[c];
                    if (wd->sync_locked || wd->crc_pass_count > 0) st_s = "SUBFRM";
                    if (wd->eph.is_valid) { st_s = "EPH-LK"; u->eph_locked = 1U; }
                    u->parity_pass = (uint16_t)wd->crc_pass_count;
                    u->parity_fail = (uint16_t)wd->crc_fail_count;
                    has_locked_nav = wd->sync_locked || wd->eph.is_valid || (wd->crc_pass_count > 0);
                }
                snprintf(u->sf_str, sizeof(u->sf_str), "%s", cm->ch[c].bit_sync_done ? "GEO" : "---");
            } else {
                st_s = cm->ch[c].bit_sync_done ? "BITSYN" : "PLL-LK";
                u->bit_synced = cm->ch[c].bit_sync_done ? 1U : 0U;
                if (cm->gps_dec_active[c]) {
                    const l1if_c_nav_decoder_t *gd = &cm->gps_dec[c];
                    if (gd->frame_sync) st_s = "SUBFRM";
                    if (gd->ephemeris.is_valid) {
                        st_s = "EPH-LK";
                        u->eph_locked = 1U;
                        if (latest_gps_week && gd->ephemeris.week_number > 0U &&
                            (*latest_gps_week == 0U || ((gd->ephemeris.week_number - *latest_gps_week) & 0x3FFU) < 512U)) {
                            *latest_gps_week = gd->ephemeris.week_number;
                        }
                        l1if_c_constellation_commit_ephem((int)ch->prn, &gd->ephemeris);
                        if (!cm->ch[c].eph_logged) {
                            char msg[96];
                            snprintf(msg, sizeof(msg), "[+] EPHEMERIS LOCKED FOR PRN %u!", (unsigned)ch->prn);
                            if (ui_log_cb) ui_log_cb(msg, log_ctx);
                            snprintf(msg, sizeof(msg), "EPHEMERIS LOCKED FOR PRN %u", (unsigned)ch->prn);
                            if (debug_log_cb) debug_log_cb(msg, log_ctx);
                            l1if_c_constellation_print_ephem_check((int)ch->prn);
                            cm->ch[c].eph_logged = true;
                        }
                    }
                    has_locked_nav = gd->frame_sync || gd->ephemeris.is_valid;
                }
            }
        }
        snprintf(u->state_str, sizeof(u->state_str), "%s", st_s);

        l1if_c_chan_evict_result_t evict;
        bool is_masked = masked_prns ? masked_prns[ch->prn] : false;
        l1if_c_chan_eval_eviction(&cm->ch[c], &in, is_masked, has_locked_nav, &evict);
        if (evict.should_evict) {
            if (prn_cooldown_ms) prn_cooldown_ms[ch->prn] = now_mono_ms;
            struct ChannelControlCommand cmd = {
                .channel_idx = (uint8_t)c, .target_prn = 0, .enable = false,
                .seed_doppler_hz = 0.0, .seed_code_phase_chips = 0.0, .force_reacquire = false,
                .correlator_spacing = 0, .max_pdi_nms = 0, .cmd_flags = 0, .reserved = 0
            };
            if (cmd_queue) ipc_queue_send(cmd_queue, &cmd, 100);
            char msg[96];
            snprintf(msg, sizeof(msg), "EVICTED PRN %u%s", (unsigned)ch->prn,
                     evict.failed_to_sync ? " (No Subframe Sync)" : " (Lost Lock)");
            if (debug_log_cb) debug_log_cb(msg, log_ctx);
            snprintf(msg, sizeof(msg), "[-] EVICTED PRN %u", (unsigned)ch->prn);
            if (ui_log_cb) ui_log_cb(msg, log_ctx);
            cm->gps_dec_active[c] = false;
            cm->waas_dec_active[c] = false;
            snprintf(u->state_str, sizeof(u->state_str), "EVICT ");
            continue;
        }

        active_count++;
        l1if_c_chan_update_ui_emas(&cm->ch[c], &in);
        u->cn0 = cm->ch[c].ema_cn0;
        u->pli = cm->ch[c].chan_pli;
        u->doppler = cm->ch[c].ema_doppler;
        u->code_phase = cm->ch[c].smooth_code_phase;
        u->i_prompt = ch->i_prompt;
        u->q_prompt = ch->q_prompt;
        u->smooth_mag = cm->ch[c].display_mag;
        u->smooth_angle_deg = cm->ch[c].display_angle;

        if (cm->gps_dec_active[c] && !is_sbas) {
            const l1if_c_nav_decoder_t *gd = &cm->gps_dec[c];
            u->sf_str[0] = gd->has_sf1 ? '1' : '-';
            u->sf_str[1] = gd->has_sf2 ? '2' : '-';
            u->sf_str[2] = gd->has_sf3 ? '3' : '-';
            u->sf_str[3] = '\0';
            u->parity_pass = (uint16_t)gd->parity_pass_count;
            u->parity_fail = (uint16_t)gd->parity_fail_count;
        }
    }
    if (out_active_count) *out_active_count = active_count;
    if (out_free_channel) *out_free_channel = free_channel;
    pthread_mutex_unlock(&cm->mtx);
}
