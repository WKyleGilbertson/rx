#include "nav_engine_c.h"
#include "constellation_c.h"
#include "eeprom_storage_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

void l1if_c_nav_engine_run_startup(l1if_c_nav_engine_t *eng) {
    if (!eng) return;
    struct HotStartNavState nvram;
    memset(&nvram, 0, sizeof(nvram));
    bool has_pos_time = false;
    uint32_t restored_week = 0U;
    double est_tow = 0.0;
    int eph_count = 0;

    if (hal_nvram_load(&nvram)) {
        has_pos_time = true;
        l1if_c_lla_to_ecef(nvram.last_lat_deg, nvram.last_lon_deg, (double)nvram.last_alt_m,
                           &eng->last_pvt.x_ecef, &eng->last_pvt.y_ecef, &eng->last_pvt.z_ecef);
        eng->last_pvt.lat_deg = nvram.last_lat_deg;
        eng->last_pvt.lon_deg = nvram.last_lon_deg;
        eng->last_pvt.alt_m = (double)nvram.last_alt_m;
        eng->last_pvt.valid = true;
        if (fabsf(nvram.tcxo_drift_ppb) > 1.0f && fabsf(nvram.tcxo_drift_ppb) < 5000.0f) {
            eng->last_pvt.clock_drift_ppb = (double)nvram.tcxo_drift_ppb;
        }
    }

    time_t now_unix = time(NULL);
    if (now_unix > 1700000000L) {
        int64_t gps_sec = (int64_t)now_unix - 315964800LL + 18LL;
        restored_week = (uint32_t)((gps_sec / 604800LL) & 0x3FFU);
        est_tow = (double)(gps_sec % 604800LL);
    }

    uint32_t words[10];
    l1if_c_nav_decoder_t temp_dec;
    for (int prn = 1; prn <= 32; ++prn) {
        l1if_c_nav_decoder_init(&temp_dec, prn);
        bool all_three = true;
        for (int sf = 1; sf <= 3; ++sf) {
            uint16_t addr = (uint16_t)(HAL_EEPROM_BASE_SF123 + ((prn - 1) * 192) + ((sf - 1) * 64));
            if (l1if_c_eeprom_read_subframe_words(addr, words)) {
                bool need_alm = false;
                l1if_c_eph_event_t ev = L1IF_C_EPH_EVENT_NONE;
                l1if_c_nav_decoder_ingest_stored_subframe(&temp_dec, sf, words, &need_alm, &ev);
                if (need_alm) l1if_c_nav_decode_almanac_iono_utc(&temp_dec);
            } else {
                all_three = false;
                break;
            }
        }
        if (all_three && temp_dec.ephemeris.is_valid) {
            bool fresh = true;
            if (est_tow > 0.0) {
                double dt = l1if_c_wrap_week_crossover(est_tow - (double)temp_dec.ephemeris.toe);
                if (fabs(dt) > 10800.0) fresh = false;
            }
            if (fresh && temp_dec.ephemeris.sqrta > 5000.0 && temp_dec.ephemeris.sqrta < 5300.0) {
                l1if_c_constellation_commit_ephem(prn, &temp_dec.ephemeris);
                if (temp_dec.ephemeris.week_number > 0U) restored_week = temp_dec.ephemeris.week_number;
                eph_count++;
            }
        }
    }

    l1if_c_nav_decoder_init(&temp_dec, 0);
    for (int page = 1; page <= 32; ++page) {
        bool need_alm = false;
        l1if_c_eph_event_t ev = L1IF_C_EPH_EVENT_NONE;
        uint16_t addr4 = (uint16_t)(HAL_EEPROM_BASE_SF4 + ((page - 1) * 64));
        if (l1if_c_eeprom_read_subframe_words(addr4, words)) {
            l1if_c_nav_decoder_ingest_stored_subframe(&temp_dec, 4, words, &need_alm, &ev);
            if (need_alm) l1if_c_nav_decode_almanac_iono_utc(&temp_dec);
        }
        uint16_t addr5 = (uint16_t)(HAL_EEPROM_BASE_SF5 + ((page - 1) * 64));
        if (l1if_c_eeprom_read_subframe_words(addr5, words)) {
            l1if_c_nav_decoder_ingest_stored_subframe(&temp_dec, 5, words, &need_alm, &ev);
            if (need_alm) l1if_c_nav_decode_almanac_iono_utc(&temp_dec);
        }
    }

    int alm_count = l1if_c_constellation_get_almanac_count();
    if (has_pos_time && alm_count >= 4 && eph_count >= 4) eng->start_mode = L1IF_START_HOT;
    else if (alm_count >= 4 && (has_pos_time || eph_count >= 1)) eng->start_mode = L1IF_START_WARM;
    else if (has_pos_time || alm_count >= 4) eng->start_mode = L1IF_START_MILD;
    else eng->start_mode = L1IF_START_COLD;
    eng->latest_gps_week = restored_week;

    const char *mname = (eng->start_mode == L1IF_START_HOT) ? "HOT" :
                        (eng->start_mode == L1IF_START_WARM) ? "WARM" :
                        (eng->start_mode == L1IF_START_MILD) ? "MILD" : "COLD";
    char msg[128];
    snprintf(msg, sizeof(msg), "[+] Startup State: %s (Pos:%s | Alm:%d/32 | Eph:%d)",
             mname, has_pos_time ? "Y" : "N", alm_count, eph_count);
    l1if_c_nav_engine_ui_log(msg, eng);
    l1if_c_nav_engine_dbg_log(msg, eng);
}
