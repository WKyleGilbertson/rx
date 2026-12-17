#include "nav_engine_c.h"
#include "constellation_c.h"
#include "eeprom_storage_c.h"
#include "ephemeris_math_c.h"
#include "l1ifutil.h"
#include "nav_decoder_c.h"
#include "waas_decoder_c.h"
#include "waas_store_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define L1IF_REPLAY_MAX_FRAME 1472U
#define L1IF_REPLAY_MAX_SBAS  8

static l1if_c_nav_decoder_t g_rep_gps[33];
static l1if_c_waas_decoder_t g_rep_waas[L1IF_REPLAY_MAX_SBAS];
static uint8_t g_rep_waas_prn[L1IF_REPLAY_MAX_SBAS];
static bool g_rep_waas_used[L1IF_REPLAY_MAX_SBAS];

static size_t expected_payload_len(uint8_t pkt_type) {
    switch (pkt_type) {
        case PKT_TYPE_TRK_SNAP:      return sizeof(struct TrackingEpochSnapshot);
        case PKT_TYPE_NAV_PVT_BIN:   return sizeof(l1if_nav_pvt_bin_t);
        case PKT_TYPE_SENSOR_STATUS: return sizeof(l1if_sensor_status_t);
        case PKT_TYPE_SYNC_OBS:      return sizeof(l1if_sync_obs_t);
        case PKT_TYPE_UI_CHANNELS:   return sizeof(l1if_ui_channels_t);
        case PKT_TYPE_RAW_NAV_FRAME: return sizeof(l1if_raw_nav_frame_t);
        case PKT_TYPE_SKY_MAP:       return sizeof(l1if_sky_map_t);
        case PKT_TYPE_DEBUG_MSG:     return sizeof(l1if_debug_msg_t);
        case PKT_TYPE_RTK_PVT:       return sizeof(l1if_rtk_pvt_t);
        case PKT_TYPE_REQ_QUERY:     return sizeof(l1if_req_query_t);
        default:                     return 0U;
    }
}

static uint64_t derive_epoch_ms(const struct RFE_Header_t *hdr, double fallback_tow_sec) {
    if (hdr->unix_time > 0U) {
        return ((uint64_t)hdr->unix_time * 1000ULL) +
               ((uint64_t)hdr->sample_tick / (uint64_t)L1IF_SAMPLES_PER_MS);
    }
    if (fallback_tow_sec > 0.0) return (uint64_t)llround(fallback_tow_sec * 1000.0);
    return (uint64_t)hdr->seq_num * 200ULL;
}

static l1if_c_waas_decoder_t *find_or_alloc_waas(uint8_t prn) {
    int free_i = -1;
    for (int i = 0; i < L1IF_REPLAY_MAX_SBAS; ++i) {
        if (g_rep_waas_used[i] && g_rep_waas_prn[i] == prn) return &g_rep_waas[i];
        if (!g_rep_waas_used[i] && free_i < 0) free_i = i;
    }
    if (free_i < 0) return NULL;
    g_rep_waas_used[free_i] = true;
    g_rep_waas_prn[free_i] = prn;
    l1if_c_waas_decoder_init(&g_rep_waas[free_i], (int)prn);
    return &g_rep_waas[free_i];
}

static const l1if_c_waas_decoder_t *find_waas(uint8_t prn) {
    for (int i = 0; i < L1IF_REPLAY_MAX_SBAS; ++i) {
        if (g_rep_waas_used[i] && g_rep_waas_prn[i] == prn) return &g_rep_waas[i];
    }
    return NULL;
}

static void handle_raw_nav(l1if_c_nav_engine_t *eng, const l1if_raw_nav_frame_t *raw) {
    if (raw->prn >= 1U && raw->prn <= 32U && raw->frame_len == 30U) {
        uint32_t words[10];
        for (int w = 0; w < 10; ++w) {
            words[w] = ((uint32_t)raw->data[w * 3 + 0] << 16) |
                       ((uint32_t)raw->data[w * 3 + 1] << 8)  |
                        (uint32_t)raw->data[w * 3 + 2];
        }
        int sf_id = (int)((words[1] >> 2) & 0x07U);
        if (sf_id >= 1 && sf_id <= 5) {
            l1if_c_nav_decoder_t *dec = &g_rep_gps[raw->prn];
            bool need_alm = false;
            l1if_c_eph_event_t ev = L1IF_C_EPH_EVENT_NONE;
            l1if_c_nav_decoder_ingest_stored_subframe(dec, sf_id, words, &need_alm, &ev);
            if (need_alm) l1if_c_nav_decode_almanac_iono_utc(dec);
            l1if_c_nav_log_ephem_event(dec, ev);
            if (dec->ephemeris.is_valid) {
                l1if_c_constellation_commit_ephem((int)raw->prn, &dec->ephemeris);
                if (dec->ephemeris.week_number > 0U) eng->latest_gps_week = dec->ephemeris.week_number;
            }
        }
    } else if (raw->prn >= 120U && raw->frame_len == 32U) {
        l1if_c_waas_decoder_t *wdec = find_or_alloc_waas(raw->prn);
        if (wdec) {
            l1if_c_waas_frame_event_t ev;
            if (l1if_c_waas_decoder_ingest_raw_frame(wdec, raw->data, raw->frame_len, raw->rx_tow_sec, &ev)) {
                l1if_c_nav_dispatch_waas_event(wdec, &ev, true, NULL, NULL);
            }
        }
    }
}

static void handle_sync_obs(l1if_c_nav_engine_t *eng, const struct RFE_Header_t *hdr,
                            const l1if_sync_obs_t *obs, l1if_c_replay_stats_t *stats) {
    if (obs->gps_week > 0U) eng->latest_gps_week = obs->gps_week;
    if (obs->rx_tow_sec > 0.0) l1if_c_waas_store_set_ref_tow(obs->rx_tow_sec);

    uint64_t epoch_ms = derive_epoch_ms(hdr, obs->rx_tow_sec);
    eng->snap.epoch_counter_ms = epoch_ms;

    l1if_c_sat_obs_t pvt_obs[L1IF_PVT_MAX_OBS];
    size_t n_obs = 0U;
    int sv_cnt = (obs->num_svs < (uint8_t)L1IF_PROTO_MAX_CH) ? (int)obs->num_svs : (int)L1IF_PROTO_MAX_CH;

    for (int i = 0; i < sv_cnt && n_obs < L1IF_PVT_MAX_OBS; ++i) {
        const l1if_sync_obs_sv_t *sv = &obs->svs[i];
        if (sv->prn == 0U || sv->pseudorange_m <= 0.0) continue;
        bool is_sbas = ((sv->flags & L1IF_OBS_FLAG_IS_SBAS) != 0U) || (sv->prn >= 120U);

        double tx_sec = obs->rx_tow_sec - (sv->pseudorange_m / L1IF_C_MPS);
        if (tx_sec < 0.0)       tx_sec += 604800.0;
        if (tx_sec >= 604800.0) tx_sec -= 604800.0;

        l1if_c_sat_obs_t so;
        memset(&so, 0, sizeof(so));
        so.prn = (int)sv->prn;
        so.tx_time_sec = tx_sec;
        so.sub_ms = ceil(tx_sec * 1000.0) - (tx_sec * 1000.0);
        so.doppler_hz = (double)sv->doppler_hz;
        so.cn0_dbhz = (double)sv->cn0_dbhz;
        so.carrier_phase_cycles = sv->carrier_phase_cycles;
        so.lock_time_ms = sv->lock_time_ms;
        so.adr_valid = ((sv->flags & L1IF_OBS_FLAG_ADR_VALID) != 0U);
        so.cycle_slip = ((sv->flags & L1IF_OBS_FLAG_CYC_SLIP) != 0U);
        so.is_sbas = is_sbas;

        if (is_sbas) {
            const l1if_c_waas_decoder_t *wd = find_waas(sv->prn);
            if (!wd || !wd->eph.is_valid) continue;
            so.waas_eph = wd->eph;
            pvt_obs[n_obs++] = so;
        } else if (sv->prn <= 32U) {
            if (g_rep_gps[sv->prn].ephemeris.is_valid) {
                so.eph = g_rep_gps[sv->prn].ephemeris;
            } else if (!l1if_c_constellation_get_ephem((int)sv->prn, &so.eph)) {
                continue;
            }
            pvt_obs[n_obs++] = so;
        }
    }
    stats->pvt_epochs++;
    l1if_c_nav_engine_process_5hz_pvt(eng, pvt_obs, n_obs, epoch_ms, sv_cnt);
}

static void handle_trk_snap(l1if_c_nav_engine_t *eng, const struct TrackingEpochSnapshot *snap,
                            l1if_c_replay_stats_t *stats) {
    eng->snap = *snap;
    l1if_c_chan_mgr_process_1ms(&eng->chan_mgr, &eng->snap, l1if_c_nav_engine_dbg_log, eng);
    if ((eng->snap.epoch_counter_ms % 200ULL) == eng->target_epoch_mod200) {
        l1if_c_sat_obs_t pvt_obs[NUM_CHANNELS];
        size_t n_obs = l1if_c_chan_mgr_collect_pvt_obs(&eng->chan_mgr, &eng->snap, pvt_obs,
                                                       l1if_c_nav_engine_dbg_log, eng);
        int active_ch = 0;
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            if (eng->snap.channels[c].state != TRACKING_STATE_IDLE) active_ch++;
        }
        stats->pvt_epochs++;
        l1if_c_nav_engine_process_5hz_pvt(eng, pvt_obs, n_obs, eng->snap.epoch_counter_ms, active_ch);
    }
}

static void process_replay_packet(l1if_c_nav_engine_t *eng, const struct RFE_Header_t *hdr,
                                  const uint8_t *payload, l1if_c_replay_stats_t *stats) {
    stats->records_total++;
    if (hdr->pkt_type == PKT_TYPE_RAW_NAV_FRAME) {
        stats->raw_nav_pkts++;
        l1if_raw_nav_frame_t raw;
        memcpy(&raw, payload, sizeof(raw));
        handle_raw_nav(eng, &raw);
    } else if (hdr->pkt_type == PKT_TYPE_SYNC_OBS) {
        stats->sync_obs_pkts++;
        l1if_sync_obs_t obs;
        memcpy(&obs, payload, sizeof(obs));
        handle_sync_obs(eng, hdr, &obs, stats);
    } else if (hdr->pkt_type == PKT_TYPE_TRK_SNAP) {
        stats->trk_snap_pkts++;
        struct TrackingEpochSnapshot snap;
        memcpy(&snap, payload, sizeof(snap));
        handle_trk_snap(eng, &snap, stats);
    } else if (hdr->pkt_type == PKT_TYPE_SENSOR_STATUS) {
        stats->status_pkts++;
        l1if_sensor_status_t st;
        memcpy(&st, payload, sizeof(st));
        eng->snap.epoch_counter_ms = st.epoch_counter_ms;
        if (st.waas_mode <= L1IF_WAAS_MODE_BETA3) {
            if (st.waas_mode != l1if_c_search_mgr_get_waas_mode(&eng->search_mgr)) {
                l1if_c_lpv_hysteresis_reset_hold(&eng->lpv_hyst);
            }
            l1if_c_search_mgr_set_waas_mode(&eng->search_mgr, st.waas_mode);
            l1if_c_obs_set_waas_mode(st.waas_mode);
        }
    } else if (hdr->pkt_type == PKT_TYPE_NAV_PVT_BIN) {
        stats->nav_pvt_pkts++;
        l1if_nav_pvt_bin_t p;
        memcpy(&p, payload, sizeof(p));
        if (eng->latest_gps_week == 0U && p.gps_week > 0U) eng->latest_gps_week = p.gps_week;
    } else {
        stats->other_pkts++;
    }
}

int l1if_c_nav_engine_replay_file(l1if_c_nav_engine_t *eng, const char *path,
                                  l1if_c_replay_stats_t *out_stats) {
    if (!eng || !path) return 1;
    bool prev_wr = l1if_c_eeprom_writes_enabled();
    if (!eng->replay_mode) {
        l1if_c_nav_engine_init_replay(eng, eng->raw_ui_log_cb, eng->debug_log_cb, eng->log_ctx);
    }
    l1if_c_eeprom_set_writes_enabled(false);

    for (int prn = 1; prn <= 32; ++prn) l1if_c_nav_decoder_init(&g_rep_gps[prn], prn);
    memset(g_rep_waas_used, 0, sizeof(g_rep_waas_used));
    memset(g_rep_waas_prn, 0, sizeof(g_rep_waas_prn));

    l1if_c_replay_stats_t stats;
    memset(&stats, 0, sizeof(stats));
    int rc = 0;

    FILE *fp = fopen(path, "rb");
    if (!fp) {
        snprintf(stats.error_msg, sizeof(stats.error_msg), "Failed to open replay file: %s", path);
        rc = 1;
        goto done;
    }

    uint8_t frame[L1IF_REPLAY_MAX_FRAME];
    uint64_t offset = 0ULL;
    for (;;) {
        size_t nh = fread(frame, 1U, sizeof(struct RFE_Header_t), fp);
        if (nh == 0U) {
            if (ferror(fp)) {
                snprintf(stats.error_msg, sizeof(stats.error_msg), "I/O read error at offset %llu",
                         (unsigned long long)offset);
                rc = 2;
            }
            break;
        }
        if (nh != sizeof(struct RFE_Header_t)) {
            snprintf(stats.error_msg, sizeof(stats.error_msg), "Truncated header at offset %llu",
                     (unsigned long long)offset);
            rc = 3;
            break;
        }
        struct RFE_Header_t hdr;
        memcpy(&hdr, frame, sizeof(hdr));
        size_t exp_len = expected_payload_len(hdr.pkt_type);
        if (exp_len == 0U || hdr.payload_len != exp_len ||
            sizeof(struct RFE_Header_t) + (size_t)hdr.payload_len + sizeof(uint32_t) > L1IF_REPLAY_MAX_FRAME) {
            snprintf(stats.error_msg, sizeof(stats.error_msg),
                     "Corrupt framing at rec %llu off %llu (type=0x%02X len=%u exp=%zu)",
                     (unsigned long long)stats.records_total, (unsigned long long)offset,
                     (unsigned)hdr.pkt_type, (unsigned)hdr.payload_len, exp_len);
            rc = 4;
            break;
        }
        size_t rem = (size_t)hdr.payload_len + sizeof(uint32_t);
        if (fread(frame + sizeof(struct RFE_Header_t), 1U, rem, fp) != rem) {
            snprintf(stats.error_msg, sizeof(stats.error_msg), "Truncated payload/CRC at offset %llu",
                     (unsigned long long)offset);
            rc = 5;
            break;
        }
        size_t body_len = sizeof(struct RFE_Header_t) + (size_t)hdr.payload_len;
        uint32_t rx_crc = 0U;
        memcpy(&rx_crc, frame + body_len, sizeof(rx_crc));
        uint32_t calc_crc = l1if_crc32q(frame, body_len);
        if (rx_crc != calc_crc) {
            snprintf(stats.error_msg, sizeof(stats.error_msg),
                     "CRC-32Q mismatch at rec %llu off %llu (type=0x%02X rx=0x%08X calc=0x%08X)",
                     (unsigned long long)stats.records_total, (unsigned long long)offset,
                     (unsigned)hdr.pkt_type, rx_crc, calc_crc);
            rc = 6;
            break;
        }
        process_replay_packet(eng, &hdr, frame + sizeof(struct RFE_Header_t), &stats);
        offset += (uint64_t)(body_len + sizeof(uint32_t));
    }
    fclose(fp);

done:
    stats.pvt_fixes = eng->pvt_fix_counter;
    stats.last_pvt = eng->last_pvt;
    stats.last_gps_week = eng->latest_gps_week;
    l1if_c_eeprom_set_writes_enabled(prev_wr);
    if (out_stats) *out_stats = stats;
    return rc;
}
