#pragma once
#include <cstdint>
#include <string>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <cmath>
#include "ConstellationManager.hpp"

struct SeedTarget {
    uint8_t prn;
    double  doppler_hz;
    double  chip_phase;
    double  snr;
};

enum class SearchParadigm {
    OPEN_SKY_SCAN,      // 5-minute periodic sweep of /tmp/l1if/acq_results.txt
    ALMANAC_TARGETED    // Directed Doppler/elevation prediction from valid Almanac
};

enum class StartMode : uint8_t {
    COLD = 1, // No apriori position/time, no Almanac, no Ephemeris
    MILD = 2, // Valid NVRAM position & time seed only
    WARM = 3, // Valid NVRAM position/time + EEPROM Almanac
    HOT  = 4  // Valid NVRAM position/time + Almanac + unexpired Ephemeris
};

enum class WaasMode : uint8_t {
    OFF   = 0, // 8 GPS / 0 WAAS; intrinsic GPS only
    BETA0 = 1, // 7 GPS / 1 WAAS (CH 7); intrinsic GPS + opportunistic GEO ranging
    BETA1 = 2, // 6 GPS / 2 WAAS (CH 6-7); DO-229E Class Beta-1
    BETA2 = 3, // 6 GPS / 2 WAAS (CH 6-7); DO-229E Class Beta-2 (LNAV/VNAV)
    BETA3 = 4  // 6 GPS / 2 WAAS (CH 6-7); DO-229E Class Beta-3 (LPV / LPV-200)
};

class SystemUtils {
public:
        // Extracts clean Crockford Base32 product key string from getID
        static std::string get_rxid() {
        FILE* pipe = popen("getID 2>/dev/null", "r");
        if (pipe) {
            char line[256];
            std::string crockford_key = "";
            while (fgets(line, sizeof(line), pipe) != nullptr) {
                std::string s(line);
                if (s.find("Crockford Base32") != std::string::npos) {
                    size_t colon = s.find(':');
                    if (colon != std::string::npos) {
                        crockford_key = s.substr(colon + 1);
                        break; // Stop reading once found!
                    }
                }
            }
            pclose(pipe);

            // Trim leading/trailing whitespace and newlines
            while (!crockford_key.empty() && (crockford_key.front() == ' ' || crockford_key.front() == '\t')) {
                crockford_key.erase(crockford_key.begin());
            }
            while (!crockford_key.empty() && (crockford_key.back() == '\r' || crockford_key.back() == '\n' || crockford_key.back() == ' ')) {
                crockford_key.pop_back();
            }

            if (!crockford_key.empty()) return crockford_key;
        }
        return "GSW4H-48420-200X3-5N20A-Q400DR";
    }

    // Converts GPS Week (10-bit or full) and TOW (seconds) to ISO-8601 with milliseconds
    // Note: GPS Epoch is 1980-01-06T00:00:00Z (Unix 315964800). Current GPS-UTC leap seconds = 18s.
    static std::string gps_to_iso8601_ms(uint32_t gps_week_mod1024, double tow_sec) {
        if (gps_week_mod1024 == 0 || tow_sec <= 0.0) {
            return "YYYY-MM-DDTHH:MM:SS.sssZ (WAITING FOR TIME LOCK)";
        }
        // Rollover epoch: 2019-04-07 is Week 2048 (2 * 1024)
        uint32_t full_week = gps_week_mod1024;
        if (full_week < 1024) full_week += 2048;

        const int64_t GPS_EPOCH_UNIX = 315964800LL;
        int64_t leap_seconds = 18LL;
        double utc_bias_sec  = 0.0;
        auto utc_p = ConstellationManager::getInstance().getUtc();
        if (utc_p.isValid && utc_p.dt_ls > 0) {
            leap_seconds = (int64_t)utc_p.dt_ls;
            utc_bias_sec = utc_p.A0;
        }

        double corr_tow = tow_sec - utc_bias_sec;
        double int_sec_d = std::floor(corr_tow);
        int ms = (int)std::round((corr_tow - int_sec_d) * 1000.0);
        if (ms >= 1000) {
            ms -= 1000;
            int_sec_d += 1.0;
        }

        time_t utc_sec = (time_t)(GPS_EPOCH_UNIX + ((int64_t)full_week * 604800LL) + (int64_t)int_sec_d - leap_seconds);
        struct tm tm_utc;
        gmtime_r(&utc_sec, &tm_utc);

        char buf[64];
        std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm_utc);

        std::ostringstream oss;
        oss << buf << "." << std::setfill('0') << std::setw(3) << ms << "Z";
        return oss.str();
    }
};