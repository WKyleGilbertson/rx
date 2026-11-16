#pragma once
#include <ctime>
#include <cmath>
#include <string>
#include <functional>
#include "NavTypes.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "ConstellationManager.hpp"
#include "NavDecoder.h"
#include "PvtSolver.hpp"

struct StartupContext {
    StartMode   mode = StartMode::COLD;
    HotStartNavState nvram = {};
    bool        has_pos_time = false;
    uint32_t    restored_gps_week = 0;
    double      estimated_gps_tow = 0.0;
    int         almanac_count = 0;
    int         ephemeris_count = 0;
    PvtSolution initial_pvt_seed = {};
};

class StartupManager {
public:
    static StartupContext initialize(std::function<void(const std::string&)> log_cb) {
        StartupContext ctx;

        if (NvramStorage::load(ctx.nvram)) {
            ctx.has_pos_time = true;

            // Seed initial ECEF position
            double lat_rad = ctx.nvram.last_lat_deg * (M_PI / 180.0);
            double lon_rad = ctx.nvram.last_lon_deg * (M_PI / 180.0);
            double alt_m   = ctx.nvram.last_alt_m;
            double sin_lat = std::sin(lat_rad), cos_lat = std::cos(lat_rad);
            double sin_lon = std::sin(lon_rad), cos_lon = std::cos(lon_rad);
            double N = PvtSolver::WGS84_A / std::sqrt(1.0 - PvtSolver::WGS84_E2 * sin_lat * sin_lat);

            ctx.initial_pvt_seed.x_ecef = (N + alt_m) * cos_lat * cos_lon;
            ctx.initial_pvt_seed.y_ecef = (N + alt_m) * cos_lat * sin_lon;
            ctx.initial_pvt_seed.z_ecef = (N * (1.0 - PvtSolver::WGS84_E2) + alt_m) * sin_lat;
            ctx.initial_pvt_seed.lat_deg = ctx.nvram.last_lat_deg;
            ctx.initial_pvt_seed.lon_deg = ctx.nvram.last_lon_deg;
            ctx.initial_pvt_seed.alt_m   = alt_m;
            ctx.initial_pvt_seed.valid   = true;
            if (std::fabs(ctx.nvram.tcxo_drift_ppb) > 1.0f && std::fabs(ctx.nvram.tcxo_drift_ppb) < 5000.0f) {
                ctx.initial_pvt_seed.clock_drift_ppb = (double)ctx.nvram.tcxo_drift_ppb;
            }
        }

        std::time_t now_unix = std::time(nullptr);
        if (now_unix > 1700000000L) {
            const int64_t GPS_EPOCH_UNIX = 315964800LL;
            const int64_t LEAP_SECONDS   = 18LL;
            int64_t gps_sec = (int64_t)now_unix - GPS_EPOCH_UNIX + LEAP_SECONDS;
            ctx.restored_gps_week = (uint32_t)((gps_sec / 604800LL) & 0x3FFU);
            ctx.estimated_gps_tow = (double)(gps_sec % 604800LL);
        }

        auto& eeprom = EepromStorage::getInstance();
        uint32_t words[10];

       // Restore SF 1-3
        for (int prn = 1; prn <= 32; ++prn) {
            NavDecoder temp_dec(prn);
            bool all_three = true;
            for (int sf = 1; sf <= 3; ++sf) {
                uint16_t addr = EepromStorage::BASE_SF123 + ((prn - 1) * 192) + ((sf - 1) * 64);
                if (eeprom.read_subframe_words(addr, words)) {
                    temp_dec.ingest_stored_subframe(sf, words);
                } else {
                    all_three = false;
                    break;
                }
            }
            if (all_three && temp_dec.has_ephemeris()) {
                const Ephemeris& eph = temp_dec.get_ephemeris();
                bool fresh = true;
                if (ctx.estimated_gps_tow > 0.0) {
                    double dt = PvtSolver::wrap_week_crossover(ctx.estimated_gps_tow - (double)eph.toe);
                    if (std::fabs(dt) > 10800.0) fresh = false;
                }
                if (fresh && eph.sqrta > 5000.0 && eph.sqrta < 5300.0) {
                    ConstellationManager::getInstance().commitEphemeris(prn, eph);
                    if (eph.weekNumber > 0) ctx.restored_gps_week = eph.weekNumber;
                    ctx.ephemeris_count++;
                }
            }
        }

        // Restore SF 4-5
        NavDecoder alm_dec(0);
        for (int page = 1; page <= 32; ++page) {
            uint16_t addr4 = EepromStorage::BASE_SF4 + ((page - 1) * 64);
            if (eeprom.read_subframe_words(addr4, words)) {
                alm_dec.ingest_stored_subframe(4, words);
            }
            uint16_t addr5 = EepromStorage::BASE_SF5 + ((page - 1) * 64);
            if (eeprom.read_subframe_words(addr5, words)) {
                alm_dec.ingest_stored_subframe(5, words);
            }
        }
        ctx.almanac_count = ConstellationManager::getInstance().getAlmanacCount();

       if (ctx.has_pos_time && ctx.almanac_count >= 4 && ctx.ephemeris_count >= 4) {
            ctx.mode = StartMode::HOT;
        } else if (ctx.almanac_count >= 4 && (ctx.has_pos_time || ctx.ephemeris_count >= 1)) {
            ctx.mode = StartMode::WARM;
        } else if (ctx.has_pos_time || ctx.almanac_count >= 4) {
            ctx.mode = StartMode::MILD;
        } else {
            ctx.mode = StartMode::COLD;
        }

        const char* mode_name = (ctx.mode == StartMode::HOT)  ? "HOT"  :
                                (ctx.mode == StartMode::WARM) ? "WARM" :
                                (ctx.mode == StartMode::MILD) ? "MILD" : "COLD";

        log_cb(std::string("[+] Startup State: ") + mode_name +
               " (Pos:" + (ctx.has_pos_time ? "Y" : "N") +
               " | Alm:" + std::to_string(ctx.almanac_count) + "/32" +
               " | Eph:" + std::to_string(ctx.ephemeris_count) + ")");

        return ctx;
    }
};