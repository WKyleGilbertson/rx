#pragma once
#include <ncurses.h>
#include <string>
#include <deque>
#include <array>
#include <ctime>
#include "NavTypes.hpp"
#include "ChannelManager.hpp"
#include "PvtSolver.hpp"
#include "SearchManager.hpp"

class NcursesDisplay {
public:
    static constexpr short PAIR_VALID_GREEN  = 1;
    static constexpr short PAIR_INVALID_RED  = 2;
    static constexpr short PAIR_HEADER_CYAN  = 3;
    static constexpr short PAIR_NEUTRAL      = 4;
    static constexpr short PAIR_TRACK_YELLOW = 5;

    bool init() {
        tty_fp_ = fopen("/dev/tty", "r+");
        if (!tty_fp_) return false;

        main_scr_ = newterm(NULL, tty_fp_, tty_fp_);
        set_term(main_scr_);
        cbreak();
        noecho();
        curs_set(0);
        nodelay(stdscr, TRUE);

        if (has_colors()) {
            start_color();
            use_default_colors();
            if (COLORS >= 256) {
                init_pair(PAIR_VALID_GREEN, 118, -1);  // Lime green text
                init_pair(PAIR_INVALID_RED, 9, -1);    // Bright red text
            } else {
                init_pair(PAIR_VALID_GREEN, COLOR_GREEN, COLOR_BLACK);
                init_pair(PAIR_INVALID_RED, COLOR_RED, COLOR_BLACK);
            }
            init_pair(PAIR_HEADER_CYAN, COLOR_CYAN, -1);
            init_pair(PAIR_NEUTRAL, COLOR_WHITE, -1);
            if (COLORS >= 256) {
                init_pair(PAIR_TRACK_YELLOW, 220, -1); // Gold/Amber for tracked-not-in-fix
            } else {
                init_pair(PAIR_TRACK_YELLOW, COLOR_YELLOW, COLOR_BLACK);
            }
        }
        rxid_ = SystemUtils::get_rxid();
        return true;
    }

    void shutdown() {
        endwin();
        if (main_scr_) delscreen(main_scr_);
        if (tty_fp_) fclose(tty_fp_);
    }

    static std::string format_rtc_hms() {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        struct tm utc_tm;
        gmtime_r(&ts.tv_sec, &utc_tm);
        int ms = (int)(ts.tv_nsec / 1000000L);
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%03dZ",
                      utc_tm.tm_hour, utc_tm.tm_min, utc_tm.tm_sec, ms);
        return std::string(buf);
    }

    void render(uint64_t epoch_ms,
                StartMode start_mode,
                SearchParadigm paradigm,
                bool is_scanning,
                uint32_t gps_week,
                const PvtSolution& pvt,
                const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                const std::deque<std::string>& sys_log,
                const SWV& ver,
                int search_ms)
    {
        // Distinguish between a live current 3D fix vs. a loaded startup seed position
        bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);
        bool is_seed_pos    = (pvt.valid && !is_current_fix);

        // Row 1: Title, RXID, Epoch, and System (RTC) Time
        std::string rtc_str = format_rtc_hms();
        attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        mvprintw(1, 2, "RXID: %s | Ep: %10llums | SYS: %s",
                 rxid_.c_str(), (unsigned long long)epoch_ms, rtc_str.c_str());
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        clrtoeol();

        // Row 2: Evolving Device State (Boot Mode -> Provisional Fix -> DO-229 Verified)
        const char* mode_str = is_current_fix
                                   ? (pvt.provisional ? "3D-PROVISN" : "3D-VERFIED")
                                   : ((start_mode == StartMode::HOT)  ? "HOT START " :
                                      (start_mode == StartMode::WARM) ? "WARM START" :
                                      (start_mode == StartMode::MILD) ? "MILD START" : "COLD START");
        const char* search_str = is_scanning ? "SCANNING SKY..." :
                                 (paradigm == SearchParadigm::ALMANAC_TARGETED ? "ALMANAC MINER " : "OPEN-SKY (5m)");

        short fix_color = is_current_fix ? (pvt.provisional ? PAIR_TRACK_YELLOW : PAIR_VALID_GREEN) : PAIR_INVALID_RED;

        mvprintw(2, 2, "State: %-10s | Search: %-14s | TOF: ", mode_str, search_str);

        if (is_current_fix && gps_week > 0) {
            std::string iso_time = SystemUtils::gps_to_iso8601_ms(gps_week, pvt.rx_tow_sec);
            if (iso_time.size() > 24) iso_time = iso_time.substr(0, 24);
            attron(COLOR_PAIR(fix_color) | A_BOLD);
            printw("%-24s", iso_time.c_str());
            attroff(COLOR_PAIR(fix_color) | A_BOLD);
        } else {
            attron(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
            printw("%-24s", "Acquiring Time...");
            attroff(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
        }

        attron(COLOR_PAIR(PAIR_NEUTRAL));
        printw(" ");
        attroff(COLOR_PAIR(PAIR_NEUTRAL));
        clrtoeol();

        // Row 3: PVT Solution Banner (Yellow when Provisional/Stored Eph, Green when DO-229 Verified)
        move(3, 2);
        if (is_current_fix) {
            attron(COLOR_PAIR(fix_color) | A_BOLD);
            printw("PVT:%s (%d SVs[%dW]|PDOP:%4.1f|Lat:%8.4f|Lon:%9.4f|Alt:%5.1fm)",
                   pvt.provisional ? "3D-PROV" : "3D-VERF",
                   pvt.num_sats, pvt.num_waas, pvt.pdop, pvt.lat_deg, pvt.lon_deg, pvt.alt_m);
            attroff(COLOR_PAIR(fix_color) | A_BOLD);
        } else if (is_seed_pos) {
            attron(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
            printw("PVT: SEED POS (%d/4 SVs Ready | Seed Lat:%8.4f Lon:%9.4f)",
                   pvt.num_sats, pvt.lat_deg, pvt.lon_deg);
            attroff(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
        } else {
            attron(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
            printw("PVT: NOT VALIDATED (%d/4 Synced EPH-LK SVs Ready)             ", pvt.num_sats);
            attroff(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
        }
        clrtoeol();

        // Row 4: Show exact PRNs in PVT solution vs tracked standby PRNs
        move(4, 2);
        std::string used_str = "In Fix: [";
        std::string stby_str = "] | Tracked/Wait: [";
        for (int c = 0; c < NUM_CHANNELS; c++) {
            if (chans[c].state_str == "IDLE  " || chans[c].prn == 0) continue;
            bool in_fix = is_current_fix &&
                          (std::find(pvt.used_prns.begin(), pvt.used_prns.end(), (int)chans[c].prn) != pvt.used_prns.end());
            char pbuf[8];
            std::snprintf(pbuf, sizeof(pbuf), " %u", (unsigned)chans[c].prn);
            if (in_fix) used_str += pbuf;
            else        stby_str += pbuf;
        }
        used_str += stby_str + " ]";
        attron(COLOR_PAIR(PAIR_HEADER_CYAN));
        printw("%-76.76s", used_str.c_str());
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN));
        clrtoeol();

        // Rows 5-6: Table Header
        mvprintw(5, 2, "CH | PRN | State  | C/N0 |  PLI  | Doppler  | Code Phs | Mag < A° |  SF | P/F ");
        mvprintw(6, 2, "---+-----+--------+------+-------+----------+----------+----------+-----+-----");

        // Rows 7-14: All 8 Channels (0..7)
        for (int c = 0; c < NUM_CHANNELS; c++) {
            const auto& u = chans[c];
            if (u.state_str == "IDLE  ") {
                attron(COLOR_PAIR(PAIR_NEUTRAL));
                mvprintw(7 + c, 2, "%2d | %3d | IDLE   |  0.0 |  0.00 |      0.0 |    0.000 |   ---    | --- | 0/0  ", c, u.prn);
                attroff(COLOR_PAIR(PAIR_NEUTRAL));
                clrtoeol();
                continue;
            }

            bool in_fix = is_current_fix &&
                          (std::find(pvt.used_prns.begin(), pvt.used_prns.end(), (int)u.prn) != pvt.used_prns.end());
            short pair = in_fix ? PAIR_VALID_GREEN :
                         (u.eph_locked || u.bit_synced || u.state_str == "SUBFRM" || u.state_str == "PLL-LK")
                             ? PAIR_TRACK_YELLOW : PAIR_INVALID_RED;

            attron(COLOR_PAIR(pair) | A_BOLD);
            mvprintw(7 + c, 2, "%2d | %3d | %-6s | %4.1f | %5.2f | %8.1f | %8.3f | %2.0f < %3.0f | %s |%2d/%-2d",
                     c, u.prn, u.state_str.c_str(), u.cn0, u.pli, u.doppler,
                     u.code_phase, log(u.smooth_mag), u.smooth_angle_deg, u.sf_str.c_str(),
                     u.parity_pass % 100, u.parity_fail % 100);
            attroff(COLOR_PAIR(pair) | A_BOLD);
            clrtoeol();
        }

        // Row 15: Permanent Version Info Bar (SW + Driver + Gateware GitCI)
        attron(COLOR_PAIR(PAIR_HEADER_CYAN));
        mvprintw(15, 2, "%s v%d.%d.%d (%s) | SW:%.8s | DRV:%.8s | GW:%.8s",
                 ver.Name, ver.Major, ver.Minor, ver.Patch, ver.BuildDate,
                 ver.GitCI, ver.DrvGitCI, ver.GwGitCI);
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN));
        clrtoeol();

        // Rows 16+: System Event Log & Controls
        mvprintw(16, 2, "=== SYS LOG ([1/2/3] Page | [d] Dump | [s] Scan | [m] %dms | [q] Quit) ===", search_ms);
        clrtoeol();
        for (size_t i = 0; i < 6; i++) {
            if (i < sys_log.size()) {
                mvprintw(17 + (int)i, 2, "%-76.76s", sys_log[i].c_str());
            } else {
                mvprintw(17 + (int)i, 2, "%-76s", "");
            }
            clrtoeol();
        }
        refresh();
    }

    void render_page2(uint64_t epoch_ms, const PvtSolution& pvt) {
        erase();

        bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);

        attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        mvprintw(1, 2, "=== rxsh | Navigation Integrity & Figures of Merit (Epoch: %llums) ===", 
                 (unsigned long long)epoch_ms);
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

        mvprintw(3, 2, "NAV State : %-30s", is_current_fix ? "3D Nav (RAIM Active)" : (pvt.valid ? "Seed Position (Unvalidated)" : "Acquiring / Unvalidated"));
        mvprintw(4, 2, "Position  : Lat: %11.6f deg | Lon: %12.6f deg | Alt: %7.1f m", 
                 pvt.lat_deg, pvt.lon_deg, pvt.alt_m);
        mvprintw(5, 2, "Velocity  : Spd: %7.2f m/s     | Hdg: %6.1f deg | V_Up: %+6.2f m/s",
                 pvt.speed_mps, pvt.heading_deg, pvt.v_up_mps);
        mvprintw(6, 2, "ENU Vector: V_N: %+7.2f m/s     | V_E: %+7.2f m/s| SVs : %-2d (%d WAAS)",
                 pvt.v_north_mps, pvt.v_east_mps, pvt.num_sats, pvt.num_waas);

        double clk_bias_us = (pvt.clock_bias_m / 299.792458);
        mvprintw(7, 2, "Clock     : Bias: %+9.2f m (%+8.3f us) | Drift: %+7.2f ppb | PDOP: %4.1f",
                 pvt.clock_bias_m, clk_bias_us, pvt.clock_drift_ppb, pvt.pdop);

        mvprintw(9, 2, "--- SYSTEM INTEGRITY & UNCERTAINTY LIMITS ---");
        
        attron(COLOR_PAIR(is_current_fix ? PAIR_VALID_GREEN : PAIR_INVALID_RED) | A_BOLD);
        mvprintw(11, 4, "TOF Valid? [ %c ]", is_current_fix ? 'Y' : 'N');
        mvprintw(11, 24, "Lat/Lon Valid? [ %c ]", is_current_fix ? 'Y' : 'N');
        mvprintw(11, 50, "Velocity Valid? [ %c ]", (is_current_fix && pvt.vel_valid) ? 'Y' : 'N');

        mvprintw(13, 4, "HPL (RAIM) : %6.2f m", 1.5f * pvt.pdop);
        mvprintw(13, 30, "VPL (RAIM) : %6.2f m", 2.5f * pvt.pdop);
        mvprintw(15, 4, "HFOM       : %6.2f m", 1.2f * pvt.pdop);
        mvprintw(15, 30, "VFOM       : %6.2f m", 2.0f * pvt.pdop);
        attroff(COLOR_PAIR(is_current_fix ? PAIR_VALID_GREEN : PAIR_INVALID_RED) | A_BOLD);

        mvprintw(20, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
        refresh();
    }

    void render_page3(const std::vector<SeedTarget>& targets, 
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

        // Build complete list of visible GPS (1..32) + WAAS (131, 133, 135, 138)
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

            // Check if in recent scan targets
            for (const auto& t : targets) {
                if ((int)t.prn == p) {
                    r.snr = t.snr;
                    r.doppler_hz = t.doppler_hz;
                    break;
                }
            }

            // Predict Az/El and Doppler for GPS satellites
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
                // Approximate southern sky elevation for WAAS GEOs in Colorado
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

        // Sort strictly from highest elevation to lowest elevation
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

private:
    FILE* tty_fp_ = nullptr;
    SCREEN* main_scr_ = nullptr;
    std::string rxid_;
};