#include "NcursesDisplay.hpp"
#include "RxshFormat.hpp"
#include <algorithm>
#include <cmath>
#include <clocale>
#include <cstdio>
#include <ctime>

bool NcursesDisplay::init() {
    std::setlocale(LC_ALL, "");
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
            init_pair(PAIR_VALID_GREEN, 118, -1);
            init_pair(PAIR_INVALID_RED, 9, -1);
        } else {
            init_pair(PAIR_VALID_GREEN, COLOR_GREEN, COLOR_BLACK);
            init_pair(PAIR_INVALID_RED, COLOR_RED, COLOR_BLACK);
        }
        init_pair(PAIR_HEADER_CYAN, COLOR_CYAN, -1);
        init_pair(PAIR_NEUTRAL, COLOR_WHITE, -1);
        if (COLORS >= 256) {
            init_pair(PAIR_TRACK_YELLOW, 220, -1);
            init_pair(PAIR_DIM_GRAY, 245, -1);
        } else {
            init_pair(PAIR_TRACK_YELLOW, COLOR_YELLOW, COLOR_BLACK);
            init_pair(PAIR_DIM_GRAY, COLOR_WHITE, -1);
        }
    }
    rxid_ = SystemUtils::get_rxid();
    return true;
}

void NcursesDisplay::shutdown() {
    endwin();
    if (main_scr_) delscreen(main_scr_);
    if (tty_fp_) fclose(tty_fp_);
}

std::string NcursesDisplay::format_rtc_hms() {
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

void NcursesDisplay::render(uint64_t epoch_ms,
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
    bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);
    bool is_seed_pos    = (pvt.valid && !is_current_fix);

    std::string rtc_str = format_rtc_hms();
    attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
    mvprintw(1, 2, "RXID: %s | Ep: %10llums | SYS: %s",
             rxid_.c_str(), (unsigned long long)epoch_ms, rtc_str.c_str());
    attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
    clrtoeol();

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

    move(3, 2);
    if (is_current_fix) {
        attron(COLOR_PAIR(fix_color) | A_BOLD);
        printw("PVT:%s (%d SVs[%dW]|PDOP:%4.1f|Lat:%8.6f|Lon:%9.6f|Alt:%5.1fm)",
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

    move(4, 2);
    std::string used_str = "InFix: [";
    std::string stby_str = "] | Trkd/Wait: [";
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

    //mvprintw(5, 2, "CH | PRN | State  | C/N0 |  PLI  | Doppler  | Code Phs | Mag < A° |  SF | P/F ");
    mvprintw(5, 2, "CH | PRN | State  | C/N0 |  PLI  | Doppler  | Code Phs | Mag < A° |  SF | P/F ");
    mvprintw(6, 2, "---+-----+--------+------+-------+----------+----------+----------+-----+-----");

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

        char mag_buf[16];
        rxsh_format_mag_angle(u.smooth_mag, u.smooth_angle_deg, mag_buf, sizeof(mag_buf));
        attron(COLOR_PAIR(pair) | A_BOLD);
        mvprintw(7 + c, 2, "%2d | %3d | %-6s | %4.1f | %5.2f | %8.1f | %8.3f | %s | %s |%2d/%-2d",
                 c, u.prn, u.state_str.c_str(), u.cn0, u.pli, u.doppler,
                 u.code_phase, mag_buf, u.sf_str.c_str(),
                 u.parity_pass % 100, u.parity_fail % 100);
        attroff(COLOR_PAIR(pair) | A_BOLD);
        clrtoeol();
    }

    attron(COLOR_PAIR(PAIR_HEADER_CYAN));
    mvprintw(15, 2, "%s v%d.%d.%d (%s) | SW:%.8s | DRV:%.8s | GW:%.8s",
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.BuildDate,
             ver.GitCI, ver.DrvGitCI, ver.GwGitCI);
    attroff(COLOR_PAIR(PAIR_HEADER_CYAN));
    clrtoeol();

    mvprintw(16, 2, "= LOG ([1-3] Pg | [d] Dump | [s] Scan | [m] %dms | [w] WAAS | [q] Quit) =", search_ms);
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

void NcursesDisplay::render_page2(uint64_t epoch_ms, const PvtSolution& pvt,
                                  WaasMode waas_mode, uint8_t waas_applied,
                                  const l1if_rtk_pvt_t* rtk) {
    erase();

    bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);

    attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
    mvprintw(1, 2, "=== rxsh | Navigation Integrity & Figures of Merit (Epoch: %llums) ===",
             (unsigned long long)epoch_ms);
    attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

    const char* waas_lbl = (waas_mode == WaasMode::OFF)   ? "OFF" :
                           (waas_mode == WaasMode::BETA0) ? "BETA0" :
                           (waas_mode == WaasMode::BETA1) ? "BETA1" :
                           (waas_mode == WaasMode::BETA2) ? "BETA2" : "BETA3";
    char waas_buf[32];
    if (waas_mode >= WaasMode::BETA1) {
        if (waas_applied > 0) std::snprintf(waas_buf, sizeof(waas_buf), "%s (Active: %u SVs)", waas_lbl, (unsigned)waas_applied);
        else                  std::snprintf(waas_buf, sizeof(waas_buf), "%s (Waiting)", waas_lbl);
    } else {
        std::snprintf(waas_buf, sizeof(waas_buf), "%s", waas_lbl);
    }
    mvprintw(3, 2, "NAV State : %-26s | WAAS: %s",
             is_current_fix ? "3D Nav (RAIM Active)" : (pvt.valid ? "Seed Position (Unvalidated)" : "Acquiring / Unvalidated"),
             waas_buf);
    char lat_ddm[32], lon_ddm[32];
    rxsh_format_lat_ddm(pvt.lat_deg, lat_ddm, sizeof(lat_ddm));
    rxsh_format_lon_ddm(pvt.lon_deg, lon_ddm, sizeof(lon_ddm));
    mvprintw(4, 2, "Position  : %s | %s | Alt: %.1f m",
             lat_ddm, lon_ddm, pvt.alt_m);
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

    if (pvt.hpl_sbas_m > 0.0) {
        const char* pof_lbl = (pvt.phase_of_flight == 4U) ? "LPV" :
                              (pvt.phase_of_flight == 3U) ? "LNAV/VNAV" :
                              (pvt.phase_of_flight == 2U) ? "LNAV" : "EN-ROUTE";
        mvprintw(13, 4,  "HPL (SBAS) : %6.2f m [%c]", pvt.hpl_sbas_m, pvt.hpl_sbas_valid ? 'Y' : 'N');
        mvprintw(13, 34, "VPL (SBAS) : %6.2f m [%c] | %s", pvt.vpl_sbas_m, pvt.vpl_sbas_valid ? 'Y' : 'N', pof_lbl);
    } else {
        mvprintw(13, 4, "HPL (RAIM) : %6.2f m", 1.5f * pvt.pdop);
        mvprintw(13, 30, "VPL (RAIM) : %6.2f m", 2.5f * pvt.pdop);
    }
    mvprintw(15, 4, "HFOM       : %6.2f m", 1.2f * pvt.pdop);
    mvprintw(15, 30, "VFOM       : %6.2f m", 2.0f * pvt.pdop);
    attroff(COLOR_PAIR(is_current_fix ? PAIR_VALID_GREEN : PAIR_INVALID_RED) | A_BOLD);

    mvprintw(17, 2, "--- RTK SIDECAR (ISOLATED PHASE 4) ---");
    if (rtk) {
        const bool is_fix = (rtk->rtk_state == L1IF_RTK_STATE_FIXED);
        const bool is_flt = (rtk->rtk_state == L1IF_RTK_STATE_FLOAT);
        const char* rlbl  = is_fix ? "FIXED" : (is_flt ? "FLOAT" : "NONE");
        const short rcol  = is_fix ? PAIR_VALID_GREEN : (is_flt ? PAIR_TRACK_YELLOW : PAIR_NEUTRAL);
        attron(COLOR_PAIR(rcol) | A_BOLD);
        char rtk_l1[96], rtk_l2[96];
        std::snprintf(rtk_l1, sizeof(rtk_l1),
                      "RTK Sidecar: %-5s | SV:%2u(R%02u) | R:%5.1f | ENU:%+.2f,%+.2f,%+.2fm",
                      rlbl, (unsigned)rtk->num_common_sv, (unsigned)rtk->ref_prn, rtk->ratio,
                      rtk->enu_e_m, rtk->enu_n_m, rtk->enu_u_m);
        std::snprintf(rtk_l2, sizeof(rtk_l2),
                      "RTK Pos    : Lat:%10.6f | Lon:%11.6f | Alt:%7.2fm | Sig:%5.3fm",
                      rtk->lat_deg, rtk->lon_deg, rtk->alt_m, rtk->sigma_3d_m);
        mvprintw(18, 2, "%.78s", rtk_l1);
        clrtoeol();
        mvprintw(19, 2, "%.78s", rtk_l2);
        clrtoeol();
        attroff(COLOR_PAIR(rcol) | A_BOLD);
    } else {
        attron(COLOR_PAIR(PAIR_NEUTRAL));
        mvprintw(18, 2, "RTK Sidecar: OFFLINE (No 0x19 telemetry within 5s)");
        clrtoeol();
        attroff(COLOR_PAIR(PAIR_NEUTRAL));
    }

    mvprintw(21, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'w' WAAS | 'q' Quit]");
    refresh();
}
