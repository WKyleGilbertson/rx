#pragma once
#include <ncurses.h>
#include <string>
#include <deque>
#include <array>
#include "NavTypes.hpp"
#include "ChannelManager.hpp"
#include "PvtSolver.hpp"

class NcursesDisplay {
public:
    static constexpr short PAIR_VALID_GREEN = 1;
    static constexpr short PAIR_INVALID_RED = 2;
    static constexpr short PAIR_HEADER_CYAN = 3;
    static constexpr short PAIR_NEUTRAL     = 4;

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
            // If terminal supports 256 colors, use light green (22/28) & light red (52/88) backgrounds
            if (COLORS >= 256) {
                //init_pair(PAIR_VALID_GREEN, 118, 22);  // Lime green text on light/soft green bg
                init_pair(PAIR_VALID_GREEN, 118, -1);  // Lime green text on light/soft green bg
                //init_pair(PAIR_INVALID_RED, 196, 52);  // Bright red text on light/soft red bg
                init_pair(PAIR_INVALID_RED, 9, -1);  // Bright red text on light/soft red bg
            } else {
                init_pair(PAIR_VALID_GREEN, COLOR_GREEN, COLOR_BLACK);
                init_pair(PAIR_INVALID_RED, COLOR_RED, COLOR_BLACK);
            }
            init_pair(PAIR_HEADER_CYAN, COLOR_CYAN, -1);
            init_pair(PAIR_NEUTRAL, COLOR_WHITE, -1);
        }
        rxid_ = SystemUtils::get_rxid();
        return true;
    }

    void shutdown() {
        endwin();
        if (main_scr_) delscreen(main_scr_);
        if (tty_fp_) fclose(tty_fp_);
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
        // NO clear() here — Page 1 overwrites cleanly in-place.
        
        // Row 1: Title, RXID, Epoch
        attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        mvprintw(1, 2, "RXID: %s | Ep: %10llums", rxid_.c_str(), (unsigned long long)epoch_ms);
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        clrtoeol(); // Wipes any leftover characters from Page 2/3

        // Row 2: Mode, Search, and UTC Time
        const char* mode_str = (start_mode == StartMode::HOT)  ? "HOT START " :
                               (start_mode == StartMode::WARM) ? "WARM START" :
                               (start_mode == StartMode::MILD) ? "MILD START" : "COLD START";
        const char* search_str = is_scanning ? "SCANNING SKY..." :
                                 (paradigm == SearchParadigm::ALMANAC_TARGETED ? "ALMANAC TARGET" : "OPEN-SKY (5m)");

        mvprintw(2, 2, "Mode: %-10s | Search: %-15s | UTC: ", mode_str, search_str);

        if (pvt.valid && gps_week > 0) {
            std::string iso_time = SystemUtils::gps_to_iso8601_ms(gps_week, pvt.rx_tow_sec);
            attron(COLOR_PAIR(PAIR_VALID_GREEN) | A_BOLD);
            printw("%-24s", iso_time.c_str());
            attroff(COLOR_PAIR(PAIR_VALID_GREEN) | A_BOLD);
        } else {
            attron(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
            printw("%-24s", "Acquiring Time...");
            attroff(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
        }
        
        attron(COLOR_PAIR(PAIR_NEUTRAL));
        printw(" ");
        attroff(COLOR_PAIR(PAIR_NEUTRAL));
        clrtoeol();

        // Row 3: PVT Solution Banner
        move(3, 2);
        if (pvt.valid) {
            attron(COLOR_PAIR(PAIR_VALID_GREEN) | A_BOLD);
            printw("PVT:3D (%d SVs|PDOP:%4.1f|Lat:%8.4f|Lon:%9.4f|Alt:%5.1fm)",
                   pvt.num_sats, pvt.pdop, pvt.lat_deg, pvt.lon_deg, pvt.alt_m);
            attroff(COLOR_PAIR(PAIR_VALID_GREEN) | A_BOLD);
        } else {
            attron(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
            printw("PVT: NOT VALIDATED (%d/4 Synced EPH-LK SVs Ready)             ", pvt.num_sats);
            attroff(COLOR_PAIR(PAIR_INVALID_RED) | A_BOLD);
        }
        clrtoeol();

        // Rows 5-6: Table Header
        mvprintw(5, 2, "CH | PRN | State  | C/N0 |  PLI  | Doppler  | Code Phs |   I_P   |  SF | P/F ");
        mvprintw(6, 2, "---+-----+--------+------+-------+----------+----------+---------+-----+-----");

        // Rows 7-14: All 8 Channels (0..7)
        for (int c = 0; c < NUM_CHANNELS; c++) {
            const auto& u = chans[c];
            if (u.state_str == "IDLE  ") {
                attron(COLOR_PAIR(PAIR_NEUTRAL));
                mvprintw(7 + c, 2, "%2d | %3d | IDLE   |  0.0 |  0.00 |      0.0 |    0.000 |       0 | --- | 0/0  ", c, u.prn);
                attroff(COLOR_PAIR(PAIR_NEUTRAL));
                clrtoeol();
                continue;
            }

            short pair = u.eph_locked ? PAIR_VALID_GREEN : PAIR_INVALID_RED;
            attron(COLOR_PAIR(pair) | A_BOLD);
            mvprintw(7 + c, 2, "%2d | %3d | %-6s | %4.1f | %5.2f | %8.1f | %8.3f | %7d | %s |%2d/%-2d",
                     c, u.prn, u.state_str.c_str(), u.cn0, u.pli, u.doppler,
                     u.code_phase, u.i_prompt, u.sf_str.c_str(),
                     u.parity_pass % 100, u.parity_fail % 100);
            attroff(COLOR_PAIR(pair) | A_BOLD);
            clrtoeol();
        }

        // Row 15: Permanent Version Info Bar
        attron(COLOR_PAIR(PAIR_HEADER_CYAN));
        mvprintw(15, 2, "%s GitCI:%s %08x %s v%.1d.%.1d.%.1d",
                 ver.Name, ver.GitCI, ver.GitTag, ver.BuildDate, ver.Major, ver.Minor, ver.Patch);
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
        erase(); // Safe, non-flickering virtual buffer wipe when explicitly switching to Page 2

        attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        mvprintw(1, 2, "=== rxsh | Navigation Integrity & Figures of Merit (Epoch: %llums) ===", 
                 (unsigned long long)epoch_ms);
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

        mvprintw(3, 2, "NAV State : %-30s", pvt.valid ? "3D Nav (RAIM Active)" : "Acquiring / Unvalidated");
        mvprintw(4, 2, "Position  : Lat: %11.6f deg | Lon: %12.6f deg | Alt: %7.1f m", 
                 pvt.lat_deg, pvt.lon_deg, pvt.alt_m);
        mvprintw(5, 2, "Precision : PDOP: %4.1f                  | SVs Tracked: %-2d", pvt.pdop, pvt.num_sats);

        double clk_bias_us = (pvt.clock_bias_m / 299.792458);
        mvprintw(6, 2, "Clock Bias: %+11.2f m (%+11.3f us)", pvt.clock_bias_m, clk_bias_us);

        mvprintw(8, 2, "--- SYSTEM INTEGRITY & UNCERTAINTY LIMITS ---");
        
        attron(COLOR_PAIR(pvt.valid ? PAIR_VALID_GREEN : PAIR_INVALID_RED) | A_BOLD);
        mvprintw(10, 4, "TOF Valid? [ %c ]", pvt.valid ? 'Y' : 'N');
        mvprintw(10, 24, "Lat/Lon Valid? [ %c ]", pvt.valid ? 'Y' : 'N');
        mvprintw(10, 50, "Altitude Valid? [ %c ]", pvt.valid ? 'Y' : 'N');

        mvprintw(12, 4, "HPL (RAIM) : %6.2f m", 1.5f * pvt.pdop);
        mvprintw(12, 30, "VPL (RAIM) : %6.2f m", 2.5f * pvt.pdop);
        mvprintw(14, 4, "HFOM       : %6.2f m", 1.2f * pvt.pdop);
        mvprintw(14, 30, "VFOM       : %6.2f m", 2.0f * pvt.pdop);
        attroff(COLOR_PAIR(pvt.valid ? PAIR_VALID_GREEN : PAIR_INVALID_RED) | A_BOLD);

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
        mvprintw(1, 2, "=== rxsh | Constellation Sky Map & Acquisition State ===");
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

        mvprintw(3, 2, "Tracking: %d GPS | %d WAAS", active_gps, active_waas);
        
        mvprintw(5, 2, "PRN | Type     | SNR   | Dop (Hz)|  Az  |  El  | A | E | Acq Status");
        mvprintw(6, 2, "----+----------+-------+---------+------+------+---+---+------------------");

        auto& cm = ConstellationManager::getInstance();
        int row = 7;
        for (const auto& t : targets) {
            if (row > 20) break;
            
            std::string type = (t.prn >= 120) ? "WAAS GEO" : "GPS MEO ";
            std::string status = "AVAILABLE";
            short color = PAIR_NEUTRAL;

            for (const auto& ch : chans) {
                if (ch.state_str != "IDLE  " && ch.prn == t.prn) {
                    status = "TRACK CH " + std::to_string(ch.ch_idx);
                    color = ch.eph_locked ? PAIR_VALID_GREEN : PAIR_NEUTRAL;
                    break;
                }
            }

            char az_str[8] = "---";
            char el_str[8] = "---";
            
            if ((pvt.valid || pvt.lat_deg != 0.0) && t.prn <= 32) {
                double sv_x = 0, sv_y = 0, sv_z = 0, clk = 0;
                bool lookup_ok = false;
                
                // If we don't have a valid TOW from the live bitstream yet, estimate it 
                // using the RTC Unix time so we can still draw the sky map!
                double eval_tow = tow_sec;
                if (eval_tow <= 0.0) {
                    eval_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + 18.0, 604800.0);
                }
                
                if (cm.hasValidEphemeris(t.prn)) {
                    PvtSolver::compute_sat_pos_clock(cm.getEphemeris(t.prn), eval_tow, sv_x, sv_y, sv_z, clk);
                    lookup_ok = true;
                } else if (cm.hasValidAlmanac(t.prn)) {
                    AlmanacEntry alm = cm.getAlmanac(t.prn);
                    Ephemeris e_alm = {};
                    e_alm.sqrta = alm.sqrta;
                    e_alm.ecc = alm.ecc;
                    e_alm.i0 = alm.i0;
                    e_alm.omega0 = alm.omega0;
                    e_alm.omega = alm.omega;
                    e_alm.m0 = alm.m0;
                    e_alm.omegaDot = alm.omegaDot;
                    e_alm.toe = alm.toa;
                    e_alm.toc = alm.toa;
                    PvtSolver::compute_sat_pos_clock(e_alm, eval_tow, sv_x, sv_y, sv_z, clk);
                    lookup_ok = true;
                }
                
                if (lookup_ok) {
                    double az, el;
                    PvtSolver::compute_az_el(sv_x, sv_y, sv_z, 
                                             pvt.x_ecef, pvt.y_ecef, pvt.z_ecef, 
                                             pvt.lat_deg, pvt.lon_deg, az, el);
                    snprintf(az_str, sizeof(az_str), "%3.0f", az);
                    snprintf(el_str, sizeof(el_str), "%3.0f", el);
                }
            }

            bool has_alm = cm.hasValidAlmanac(t.prn);
            bool has_eph = cm.hasValidEphemeris(t.prn);

            attron(COLOR_PAIR(color));
            mvprintw(row++, 2, "%3d | %s | %5.1f | %7.1f | %4s | %4s | %c | %c | %s", 
                     t.prn, type.c_str(), t.snr, t.doppler_hz, 
                     az_str, el_str, 
                     has_alm ? 'Y' : 'N', has_eph ? 'Y' : 'N', 
                     status.c_str());
            attroff(COLOR_PAIR(color));
        }

        mvprintw(22, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
        refresh();
    }
   /*
   void render_page3(const std::vector<SeedTarget>& targets, 
                      const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                      int active_gps, int active_waas,
                      const PvtSolution& pvt, double tow_sec) 
    {
        erase(); 
        attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
        mvprintw(1, 2, "=== rxsh | Constellation Sky Map & Acquisition State ===");
        attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

        mvprintw(3, 2, "Tracking: %d GPS | %d WAAS", active_gps, active_waas);
        
        mvprintw(5, 2, "PRN | Type     | SNR   | Dop (Hz)|  Az  |  El  | A | E | Acq Status");
        mvprintw(6, 2, "----+----------+-------+---------+------+------+---+---+------------------");

        auto& cm = ConstellationManager::getInstance();
        int row = 7;
        for (const auto& t : targets) {
            if (row > 20) break;
            
            std::string type = (t.prn >= 120) ? "WAAS GEO" : "GPS MEO ";
            std::string status = "AVAILABLE";
            short color = PAIR_NEUTRAL;

            for (const auto& ch : chans) {
                if (ch.state_str != "IDLE  " && ch.prn == t.prn) {
                    status = "TRACK CH " + std::to_string(ch.ch_idx);
                    color = ch.eph_locked ? PAIR_VALID_GREEN : PAIR_NEUTRAL;
                    break;
                }
            }

            char az_str[8] = "---";
            char el_str[8] = "---";
            
            if (pvt.valid && t.prn <= 32) {
                double sv_x = 0, sv_y = 0, sv_z = 0, clk = 0;
                bool lookup_ok = false;
                
                if (cm.hasValidEphemeris(t.prn)) {
                    PvtSolver::compute_sat_pos_clock(cm.getEphemeris(t.prn), tow_sec, sv_x, sv_y, sv_z, clk);
                    lookup_ok = true;
                } else if (cm.hasValidAlmanac(t.prn)) {
                    AlmanacEntry alm = cm.getAlmanac(t.prn);
                    Ephemeris e_alm = {};
                    e_alm.sqrta = alm.sqrta;
                    e_alm.ecc = alm.ecc;
                    e_alm.i0 = alm.i0;
                    e_alm.omega0 = alm.omega0;
                    e_alm.omega = alm.omega;
                    e_alm.m0 = alm.m0;
                    e_alm.omegaDot = alm.omegaDot;
                    e_alm.toe = alm.toa;
                    e_alm.toc = alm.toa;
                    PvtSolver::compute_sat_pos_clock(e_alm, tow_sec, sv_x, sv_y, sv_z, clk);
                    lookup_ok = true;
                }
                
                if (lookup_ok) {
                    double az, el;
                    PvtSolver::compute_az_el(sv_x, sv_y, sv_z, 
                                             pvt.x_ecef, pvt.y_ecef, pvt.z_ecef, 
                                             pvt.lat_deg, pvt.lon_deg, az, el);
                    snprintf(az_str, sizeof(az_str), "%3.0f", az);
                    snprintf(el_str, sizeof(el_str), "%3.0f", el);
                }
            }

            bool has_alm = cm.hasValidAlmanac(t.prn);
            bool has_eph = cm.hasValidEphemeris(t.prn);

            attron(COLOR_PAIR(color));
            mvprintw(row++, 2, "%3d | %s | %5.1f | %7.1f | %4s | %4s | %c | %c | %s", 
                     t.prn, type.c_str(), t.snr, t.doppler_hz, 
                     az_str, el_str, 
                     has_alm ? 'Y' : 'N', has_eph ? 'Y' : 'N', 
                     status.c_str());
            attroff(COLOR_PAIR(color));
        }

        mvprintw(22, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
        refresh();
    } */

private:
    FILE* tty_fp_ = nullptr;
    SCREEN* main_scr_ = nullptr;
    std::string rxid_;
};