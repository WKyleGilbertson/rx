#include "nav_engine_c.h"
#include "constellation_c.h"
#include "eeprom_storage_c.h"
#include "version.h"
#include "waas_store_c.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static void fmt_rev_token(const char *s, size_t max_len, char *out, size_t cap) {
    if (!s || !*s || strcmp(s, "unknown") == 0) {
        snprintf(out, cap, "unknown");
        return;
    }
    bool dirty = (strstr(s, "-dirty") != NULL);
    size_t slen = strlen(s);
    size_t n = (slen < max_len) ? slen : max_len;
    if (n >= cap) n = cap - 1U;
    memcpy(out, s, n);
    out[n] = '\0';
    if (dirty && strstr(out, "-dirty") == NULL && n + 6U < cap) {
        memcpy(out + n, "-dirty", 7U);
    }
}

size_t l1if_c_nav_engine_format_stack_revs(const l1if_c_nav_engine_t *eng, char *out, size_t cap) {
    SWV ver = get_version_info();
    const char *trkd_ci = (eng && eng->shm_block && eng->shm_block->trkd_git_ci[0] != '\0')
                              ? eng->shm_block->trkd_git_ci : "unknown";
    char r_nav[24], r_trk[24], r_drv[24], r_gw[24];
    fmt_rev_token(ver.GitCI, 8U, r_nav, sizeof(r_nav));
    fmt_rev_token(trkd_ci, 8U, r_trk, sizeof(r_trk));
    fmt_rev_token(ver.DrvGitCI, 8U, r_drv, sizeof(r_drv));
    fmt_rev_token(ver.GwGitCI, 8U, r_gw, sizeof(r_gw));
    int n = snprintf(out, cap, "[+] Stack Revs: NAVD:%s | TRKD:%s | DRV:%s | GW:%s",
                     r_nav, r_trk, r_drv, r_gw);
    if (n <= 0) { if (cap > 0U) out[0] = '\0'; return 0U; }
    return ((size_t)n < cap) ? (size_t)n : (cap - 1U);
}

void l1if_c_nav_engine_set_bin_log(l1if_c_nav_engine_t *eng, bool en) {
    if (!eng) return;
    eng->bin_log_enabled = en;
    if (en) {
        if (!l1if_c_binlog_is_open(&eng->bin_log) &&
            l1if_c_binlog_open_session(&eng->bin_log, eng->net_if.dev_tag, "nav")) {
            char msg[300];
            snprintf(msg, sizeof(msg), "[C2] Binary log ENABLED: %s", l1if_c_binlog_path(&eng->bin_log));
            l1if_c_nav_engine_ui_log(msg, eng);
        }
    } else if (l1if_c_binlog_is_open(&eng->bin_log)) {
        l1if_c_nav_engine_ui_log("[C2] Binary log DISABLED", eng);
        l1if_c_binlog_close(&eng->bin_log);
    }
}

void l1if_c_nav_engine_purge_level(l1if_c_nav_engine_t *eng, int level) {
    if (!eng) return;
    if (level == 1) {
        l1if_c_eeprom_purge_ephemeris();
        eng->start_mode = L1IF_START_WARM;
        l1if_c_nav_engine_ui_log("[*] PURGE LEVEL 1: Ephemeris wiped. Downgrading to WARM start.", eng);
    } else if (level == 2) {
        l1if_c_eeprom_purge_ephemeris();
        l1if_c_eeprom_purge_almanac();
        eng->start_mode = L1IF_START_MILD;
        l1if_c_nav_engine_ui_log("[*] PURGE LEVEL 2: Almanac & Ephemeris wiped. Downgrading to MILD start.", eng);
    } else if (level == 3) {
        l1if_c_eeprom_purge_ephemeris();
        l1if_c_eeprom_purge_almanac();
        hal_nvram_purge();
        eng->start_mode = L1IF_START_COLD;
        l1if_c_nav_engine_ui_log("[*] PURGE LEVEL 3: All data wiped. Downgrading to COLD start.", eng);
    }
}

static size_t reply_fmt(char *reply, size_t cap, const char *s) {
    int n = snprintf(reply, cap, "%s", s);
    if (n <= 0) { if (cap > 0U) reply[0] = '\0'; return 0U; }
    return ((size_t)n < cap) ? (size_t)n : (cap - 1U);
}

size_t l1if_c_nav_engine_handle_c2(l1if_c_nav_engine_t *eng, const char *cmd,
                                   char *reply, size_t cap) {
    if (!eng || !cmd || !reply || cap == 0U) return 0U;

    if (strcmp(cmd, "SCAN") == 0) {
        l1if_c_search_mgr_trigger_scan(&eng->search_mgr, l1if_c_nav_engine_ui_log, l1if_c_nav_engine_dbg_log, eng);
        return reply_fmt(reply, cap, "OK SCAN");
    }
    if (strcmp(cmd, "DUMP") == 0) {
        int ret = system("killall -USR1 l1iftrkd 2>/dev/null"); (void)ret;
        l1if_c_nav_engine_ui_log("[C2] Triggered 1000-epoch CSV dump", eng);
        return reply_fmt(reply, cap, "OK DUMP");
    }
    if (strcmp(cmd, "RAW ON") == 0) {
        eng->net_if.raw_stream_enabled = true;
        l1if_c_nav_engine_ui_log("[C2] 1 kHz Raw Stream ENABLED on UDP 16369", eng);
        return reply_fmt(reply, cap, "OK RAW ON");
    }
    if (strcmp(cmd, "RAW OFF") == 0) {
        eng->net_if.raw_stream_enabled = false;
        l1if_c_nav_engine_ui_log("[C2] 1 kHz Raw Stream DISABLED", eng);
        return reply_fmt(reply, cap, "OK RAW OFF");
    }
    if (strcmp(cmd, "SEARCH_MS") == 0) {
        l1if_c_search_mgr_cycle_search_ms(&eng->search_mgr);
        char msg[96]; snprintf(msg, sizeof(msg), "[*] Search Integration Window set to %d ms", eng->search_mgr.search_ms);
        l1if_c_nav_engine_ui_log(msg, eng);
        return reply_fmt(reply, cap, "OK SEARCH_MS");
    }
    if (strcmp(cmd, "PURGE 1") == 0) { l1if_c_nav_engine_purge_level(eng, 1); return reply_fmt(reply, cap, "OK PURGE 1"); }
    if (strcmp(cmd, "PURGE 2") == 0) { l1if_c_nav_engine_purge_level(eng, 2); return reply_fmt(reply, cap, "OK PURGE 2"); }
    if (strcmp(cmd, "PURGE 3") == 0) { l1if_c_nav_engine_purge_level(eng, 3); return reply_fmt(reply, cap, "OK PURGE 3"); }
    if (strcmp(cmd, "SKYMAP") == 0) { l1if_c_nav_engine_broadcast_sky_map(eng); return reply_fmt(reply, cap, "OK SKYMAP"); }
    if (strcmp(cmd, "BINLOG ON") == 0) {
        l1if_c_nav_engine_set_bin_log(eng, true);
        if (l1if_c_binlog_is_open(&eng->bin_log)) {
            int n = snprintf(reply, cap, "OK BINLOG ON %s", l1if_c_binlog_path(&eng->bin_log));
            return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
        }
        return reply_fmt(reply, cap, "ERR BINLOG OPEN");
    }
    if (strcmp(cmd, "BINLOG OFF") == 0) { l1if_c_nav_engine_set_bin_log(eng, false); return reply_fmt(reply, cap, "OK BINLOG OFF"); }
    if (strcmp(cmd, "DBGLOG ON") == 0) {
        if (eng->dbg_log_toggle_cb) eng->dbg_log_toggle_cb(true, eng->dbg_toggle_ctx);
        l1if_c_nav_engine_ui_log("[C2] Text debug log ENABLED", eng);
        return reply_fmt(reply, cap, "OK DBGLOG ON");
    }
    if (strcmp(cmd, "DBGLOG OFF") == 0) {
        l1if_c_nav_engine_ui_log("[C2] Text debug log DISABLED", eng);
        if (eng->dbg_log_toggle_cb) eng->dbg_log_toggle_cb(false, eng->dbg_toggle_ctx);
        return reply_fmt(reply, cap, "OK DBGLOG OFF");
    }
    if (strncmp(cmd, "MASK ", 5U) == 0 || strncmp(cmd, "UNMASK ", 7U) == 0) {
        bool is_mask = (cmd[0] == 'M');
        int prn = atoi(cmd + (is_mask ? 5 : 7));
        if (prn >= 1 && prn <= 255) {
            l1if_c_search_mgr_set_prn_mask(&eng->search_mgr, (uint8_t)prn, is_mask);
            char msg[64];
            snprintf(msg, sizeof(msg), "[C2] %s PRN %d", is_mask ? "Masked" : "Unmasked", prn);
            l1if_c_nav_engine_ui_log(msg, eng);
            int n = snprintf(reply, cap, "OK %s", cmd);
            return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
        }
        return reply_fmt(reply, cap, "ERR MASK PRN");
    }
    if (strcmp(cmd, "WAAS") == 0 || strcmp(cmd, "WAAS STATUS") == 0) {
        uint8_t wm = l1if_c_search_mgr_get_waas_mode(&eng->search_mgr);
        const char *s = (wm == L1IF_WAAS_MODE_OFF) ? "OFF" :
                        (wm == L1IF_WAAS_MODE_BETA0) ? "BETA0" :
                        (wm == L1IF_WAAS_MODE_BETA1) ? "BETA1" :
                        (wm == L1IF_WAAS_MODE_BETA2) ? "BETA2" : "BETA3";
        char sum[192];
        l1if_c_waas_store_status_summary(sum, sizeof(sum));
        int n = snprintf(reply, cap, "OK WAAS %s | %s", s, sum);
        return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
    }
    if (strcmp(cmd, "WAAS OFF") == 0 || strcmp(cmd, "WAAS BETA0") == 0 ||
        strcmp(cmd, "WAAS BETA1") == 0 || strcmp(cmd, "WAAS BETA2") == 0 ||
        strcmp(cmd, "WAAS BETA3") == 0) {
        uint8_t m = (strcmp(cmd, "WAAS OFF") == 0) ? L1IF_WAAS_MODE_OFF :
                    (strcmp(cmd, "WAAS BETA0") == 0) ? L1IF_WAAS_MODE_BETA0 :
                    (strcmp(cmd, "WAAS BETA1") == 0) ? L1IF_WAAS_MODE_BETA1 :
                    (strcmp(cmd, "WAAS BETA2") == 0) ? L1IF_WAAS_MODE_BETA2 : L1IF_WAAS_MODE_BETA3;
        const char *desc = (m == L1IF_WAAS_MODE_OFF) ? "OFF (8 GPS / 0 WAAS)" :
                           (m == L1IF_WAAS_MODE_BETA0) ? "BETA0 (7 GPS / 1 WAAS)" :
                           (m == L1IF_WAAS_MODE_BETA1) ? "BETA1 (7 GPS / 1 WAAS)" :
                           (m == L1IF_WAAS_MODE_BETA2) ? "BETA2 (7 GPS / 1 WAAS, LNAV/VNAV)" :
                                                         "BETA3 (7 GPS / 1 WAAS, LPV-200)";
        if (m != l1if_c_search_mgr_get_waas_mode(&eng->search_mgr)) l1if_c_lpv_hysteresis_reset_hold(&eng->lpv_hyst);
        l1if_c_search_mgr_set_waas_mode(&eng->search_mgr, m);
        l1if_c_obs_set_waas_mode(m);
        char msg[96];
        snprintf(msg, sizeof(msg), "[C2] WAAS mode -> %s", desc);
        l1if_c_nav_engine_ui_log(msg, eng);
        int n = snprintf(reply, cap, "OK %s", cmd);
        return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
    }
    if (strcmp(cmd, "VERSION") == 0) {
        char rev_msg[192];
        l1if_c_nav_engine_format_stack_revs(eng, rev_msg, sizeof(rev_msg));
        l1if_c_nav_engine_emit_debug_msg(eng, 1U, 0U, rev_msg);
        int n = snprintf(reply, cap, "OK %s", rev_msg);
        return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
    }
    int n = snprintf(reply, cap, "ERR UNKNOWN %s", cmd);
    return (n > 0 && (size_t)n < cap) ? (size_t)n : (cap - 1U);
}

void l1if_c_nav_engine_emit_debug_msg(l1if_c_nav_engine_t *eng, uint8_t level, uint8_t subsys, const char *msg) {
    if (!eng || !msg) return;
    pthread_mutex_lock(&eng->dbg_mtx);
    l1if_debug_msg_t dbg; memset(&dbg, 0, sizeof(dbg));
    dbg.level = level; dbg.subsys = subsys;
    size_t len = strlen(msg);
    if (len >= (size_t)L1IF_DBG_MAX_TEXT) len = (size_t)(L1IF_DBG_MAX_TEXT - 1U);
    memcpy(dbg.text, msg, len); dbg.text[len] = '\0'; dbg.text_len = (uint16_t)len;
    l1if_c_net_broadcast_debug_msg(&eng->net_if, &dbg, eng->snap.epoch_counter_ms);
    l1if_c_binlog_write_record(&eng->bin_log, PKT_TYPE_DEBUG_MSG, eng->snap.epoch_counter_ms, &dbg, (uint16_t)sizeof(dbg));
    pthread_mutex_unlock(&eng->dbg_mtx);
}

void l1if_c_nav_engine_publish_sensor_status(l1if_c_nav_engine_t *eng, int active_channels) {
    if (!eng) return;
    uint64_t cur_sec = eng->snap.epoch_counter_ms / 1000ULL;
    if (cur_sec == eng->last_status_sec) return;
    eng->last_status_sec = cur_sec;

    SWV ver = get_version_info();
    int alm_cnt = l1if_c_constellation_get_almanac_count();
    l1if_sensor_status_t st;
    memset(&st, 0, sizeof(st));
    st.epoch_counter_ms = eng->snap.epoch_counter_ms;
    st.fault_mask = (eng->last_pvt.num_waas == 0 ? L1IF_FAULT_NO_WAAS : 0U) |
                    (eng->last_pvt.num_sats < 4 ? L1IF_FAULT_LOW_SVS : 0U) |
                    (!eng->last_pvt.valid ? L1IF_FAULT_LOSS_POS : 0U) |
                    (alm_cnt < 24 ? L1IF_FAULT_ALM_INCOMP : 0U);
    st.start_mode = (uint8_t)eng->start_mode;
    st.search_paradigm = eng->search_mgr.paradigm;
    st.is_scanning = atomic_load(&eng->search_mgr.scan_in_progress) ? 1U : 0U;
    st.search_ms = (uint8_t)eng->search_mgr.search_ms;
    st.active_channels = (uint8_t)active_channels;
    st.almanac_count = (uint8_t)alm_cnt;
    st.pps_jammed = eng->pps_disc.pps_jammed ? 1U : 0U;
    st.waas_mode = l1if_c_search_mgr_get_waas_mode(&eng->search_mgr);
    st.waas_applied = (uint8_t)l1if_c_waas_store_get_last_applied();
    snprintf(st.sw_git_ci, sizeof(st.sw_git_ci), "%.11s", ver.GitCI);
    snprintf(st.drv_git_ci, sizeof(st.drv_git_ci), "%.11s", ver.DrvGitCI);
    snprintf(st.gw_git_ci, sizeof(st.gw_git_ci), "%.15s", ver.GwGitCI);
    l1if_c_net_broadcast_sensor_status(&eng->net_if, &st, eng->snap.epoch_counter_ms);
    l1if_c_binlog_write_record(&eng->bin_log, PKT_TYPE_SENSOR_STATUS, eng->snap.epoch_counter_ms,
                               &st, (uint16_t)sizeof(st));
}

void l1if_c_nav_engine_broadcast_sky_map(l1if_c_nav_engine_t *eng) {
    if (!eng) return;
    double eval_tow = (eng->last_pvt.valid && eng->last_pvt.rx_tow_sec > 0.0) ? eng->last_pvt.rx_tow_sec : 0.0;
    if (eval_tow <= 0.0) {
        int leap_secs = 18;
        l1if_c_utc_page_t utc;
        l1if_c_constellation_get_utc(&utc);
        if (utc.is_valid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
        eval_tow = fmod((double)time(NULL) - 315964800.0 + (double)leap_secs, 604800.0);
    }

    int64_t now_ms = l1if_c_mono_ms();
    int all_prns[36];
    for (int i = 0; i < 32; ++i) all_prns[i] = i + 1;
    all_prns[32] = 131; all_prns[33] = 133; all_prns[34] = 135; all_prns[35] = 138;
    l1if_sky_sv_t list[36];
    size_t n_list = 0U;
    for (int idx = 0; idx < 36; ++idx) {
        int p = all_prns[idx];
        l1if_sky_sv_t sv; memset(&sv, 0, sizeof(sv));
        sv.prn = (uint8_t)p; sv.el_deg = -90.0f;
        bool has_az_el = false;
        if (p <= 32) {
            if (l1if_c_constellation_has_almanac(p)) sv.flags |= L1IF_SKY_FLAG_HAS_ALM;
            if (l1if_c_constellation_has_ephem(p))   sv.flags |= L1IF_SKY_FLAG_HAS_EPH;
            double az = 0.0, el = 0.0, dop = 0.0; bool fe = false;
            if ((eng->last_pvt.valid || eng->last_pvt.lat_deg != 0.0) &&
                l1if_c_search_mgr_predict_az_el_doppler((uint8_t)p, eval_tow, &eng->last_pvt, &az, &el, &dop, &fe)) {
                sv.az_deg = (float)az; sv.el_deg = (float)el; has_az_el = true;
            }
        } else {
            sv.flags |= (L1IF_SKY_FLAG_HAS_ALM | L1IF_SKY_FLAG_IS_SBAS);
            sv.el_deg = (p == 131) ? 35.0f : (p == 133) ? 43.0f : (p == 135) ? 38.0f : 30.0f;
            sv.az_deg = (p == 131) ? 215.0f : (p == 133) ? 185.0f : (p == 135) ? 208.0f : 145.0f;
            has_az_el = true;
        }
        bool tracked = false;
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            if (strcmp(eng->ui_chans[c].state_str, "IDLE  ") != 0 && (int)eng->ui_chans[c].prn == p) {
                tracked = true; sv.flags |= L1IF_SKY_FLAG_TRACKED;
                if (p >= 120 && eng->ui_chans[c].eph_locked) sv.flags |= L1IF_SKY_FLAG_HAS_EPH;
                break;
            }
        }
        bool has_pcs = !tracked && l1if_c_search_mgr_apply_pcs_sky(&eng->search_mgr, &sv, now_ms);
        if (tracked || has_pcs || (has_az_el && sv.el_deg >= 5.0f)) list[n_list++] = sv;
    }

    for (size_t i = 1U; i < n_list; ++i) {
        l1if_sky_sv_t key = list[i];
        size_t j = i;
        while (j > 0U && list[j - 1U].el_deg < key.el_deg) { list[j] = list[j - 1U]; --j; }
        list[j] = key;
    }

    l1if_sky_map_t pkt; memset(&pkt, 0, sizeof(pkt));
    pkt.gps_week = eng->latest_gps_week; pkt.rx_tow_sec = eval_tow;
    pkt.num_svs = (uint8_t)((n_list < (size_t)L1IF_SKY_MAX_SVS) ? n_list : (size_t)L1IF_SKY_MAX_SVS);
    for (uint8_t i = 0U; i < pkt.num_svs; ++i) pkt.svs[i] = list[i];
    l1if_c_net_broadcast_sky_map(&eng->net_if, &pkt, eng->snap.epoch_counter_ms);
}
