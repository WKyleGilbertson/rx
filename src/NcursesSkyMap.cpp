#include "NcursesDisplay.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

void NcursesDisplay::render_page3(const std::vector<SeedTarget>& targets,
                                  const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                                  int active_gps, int active_waas,
                                  const PvtSolution& pvt, double tow_sec)
{
    erase();
    attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
    mvprintw(1, 2, "=== rxsh | Constellation Sky Map (Sorted High -> Low El) ===");
    attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

    bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);
    mvprintw(3, 2, "Tracking: %d GPS | %d WAAS | In PVT Solution: %d SVs (Green=In Fix, Yellow=Tracked)",
             active_gps, active_waas, is_current_fix ? (int)pvt.used_prns.size() : 0);

    mvprintw(5, 2, "PRN | Type     | SNR   | Dop (Hz)|  Az  |  El  | A | E | Status");
    mvprintw(6, 2, "----+----------+-------+---------+------+------+---+---+------------------");

    auto& cm = ConstellationManager::getInstance();
    double eval_tow = tow_sec;
    if (eval_tow <= 0.0) {
        int leap_secs = 18;
        auto utc = cm.getUtc();
        if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
        eval_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
    }

    struct SkyRow {
        int prn;
        std::string type;
        double snr;
        double doppler_hz;
        double az;
        double el;
        bool has_az_el;
        bool has_alm;
        bool has_eph;
        std::string status;
        short color;
    };
    std::vector<SkyRow> rows;

    std::vector<int> all_prns;
    for (int p = 1; p <= 32; ++p) all_prns.push_back(p);
    for (int p : {131, 133, 135, 138}) all_prns.push_back(p);

    for (int p : all_prns) {
        SkyRow r{};
        r.prn = p;
        r.type = (p >= 120) ? "WAAS GEO" : "GPS MEO ";
        r.snr = 0.0;
        r.doppler_hz = 0.0;
        r.az = 0.0;
        r.el = -90.0;
        r.has_az_el = false;
        r.has_alm = (p <= 32) ? cm.hasValidAlmanac(p) : true;
        r.has_eph = (p <= 32) ? cm.hasValidEphemeris(p) : false;
        r.status = "SKY VIS";
        r.color = PAIR_NEUTRAL;

        for (const auto& t : targets) {
            if ((int)t.prn == p) {
                r.snr = t.snr;
                r.doppler_hz = t.doppler_hz;
                break;
            }
        }

        if ((pvt.valid || pvt.lat_deg != 0.0) && p <= 32) {
            double pred_az = 0.0, pred_el = 0.0, pred_dop = 0.0;
            bool from_eph = false;
            if (SearchManager::predict_az_el_doppler((uint8_t)p, eval_tow, pvt, pred_az, pred_el, pred_dop, from_eph)) {
                r.az = pred_az;
                r.el = pred_el;
                r.has_az_el = true;
                if (r.doppler_hz == 0.0) r.doppler_hz = pred_dop;
            }
        } else if (p >= 120) {
            r.el = (p == 131) ? 35.0 : (p == 133) ? 43.0 : (p == 135) ? 38.0 : 30.0;
            r.az = (p == 131) ? 215.0 : (p == 133) ? 185.0 : (p == 135) ? 208.0 : 145.0;
            r.has_az_el = true;
        }

        bool is_tracked = false;
        for (const auto& ch : chans) {
            if (ch.state_str != "IDLE  " && (int)ch.prn == p) {
                is_tracked = true;
                r.snr = ch.cn0;
                r.doppler_hz = ch.doppler;
                if (p >= 120 && ch.eph_locked) r.has_eph = true;
                bool in_fix = is_current_fix &&
                              (std::find(pvt.used_prns.begin(), pvt.used_prns.end(), p) != pvt.used_prns.end());
                if (in_fix) {
                    r.status = "IN FIX (CH " + std::to_string(ch.ch_idx) + ")";
                    r.color = PAIR_VALID_GREEN;
                } else {
                    r.status = ch.state_str + " (CH " + std::to_string(ch.ch_idx) + ")";
                    r.color = PAIR_TRACK_YELLOW;
                }
                break;
            }
        }

        if (is_tracked || (r.has_az_el && r.el >= 5.0) || r.snr > 0.0) {
            rows.push_back(r);
        }
    }

    std::sort(rows.begin(), rows.end(), [](const SkyRow& a, const SkyRow& b) {
        return a.el > b.el;
    });

    int row = 7;
    for (const auto& r : rows) {
        if (row > 21) break;
        char az_str[8] = "---";
        char el_str[8] = "---";
        if (r.has_az_el) {
            std::snprintf(az_str, sizeof(az_str), "%3.0f", r.az);
            std::snprintf(el_str, sizeof(el_str), "%3.0f", r.el);
        }
        attron(COLOR_PAIR(r.color) | (r.color != PAIR_NEUTRAL ? A_BOLD : 0));
        mvprintw(row++, 2, "%3d | %s | %5.1f | %7.1f | %4s | %4s | %c | %c | %s",
                 r.prn, r.type.c_str(), r.snr, r.doppler_hz,
                 az_str, el_str,
                 r.has_alm ? 'Y' : 'N', r.has_eph ? 'Y' : 'N',
                 r.status.c_str());
        attroff(COLOR_PAIR(r.color) | (r.color != PAIR_NEUTRAL ? A_BOLD : 0));
    }

    mvprintw(22, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
    refresh();
}
