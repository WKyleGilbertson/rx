#include "NcursesDisplay.hpp"
#include "RxshLink.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

void NcursesDisplay::render_page3(const std::vector<SeedTarget>& targets,
                                  const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                                  int active_gps, int active_waas,
                                  const PvtSolution& pvt, double /*tow_sec*/,
                                  const l1if_sky_map_t* sky_map)
{
    erase();
    attron(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);
    mvprintw(1, 2, "=== rxsh | Constellation Sky Map (Sorted High -> Low El) ===");
    attroff(COLOR_PAIR(PAIR_HEADER_CYAN) | A_BOLD);

    bool is_current_fix = (pvt.valid && pvt.rx_tow_sec > 0.0 && pvt.num_sats >= 4);
    mvprintw(3, 2, "Tracking: %d GPS | %d WAAS | In Fix: %d SVs (Grn=Fix, Yel=Trk, Dim=PCS)",
             active_gps, active_waas, is_current_fix ? (int)pvt.used_prns.size() : 0);

    mvprintw(5, 2, "PRN | Type     | SNR   | Dop (Hz) |  Az  |  El  | A | E | Status");
    mvprintw(6, 2, "----+----------+-------+----------+------+------+---+---+------------------");

    if (!sky_map || sky_map->num_svs == 0) {
        mvprintw(8, 2, "Waiting for 0x17 SKY_MAP response from l1ifnavd...");
        mvprintw(22, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
        refresh();
        return;
    }

    int row = 7;
    int cnt = std::min<int>(sky_map->num_svs, L1IF_SKY_MAX_SVS);
    for (int i = 0; i < cnt; ++i) {
        if (row > 21) break;
        const auto& sv = sky_map->svs[i];
        int p = (int)sv.prn;
        bool is_sbas = (sv.flags & L1IF_SKY_FLAG_IS_SBAS) || (p >= 120);
        bool has_alm = (sv.flags & L1IF_SKY_FLAG_HAS_ALM) != 0;
        bool has_eph = (sv.flags & L1IF_SKY_FLAG_HAS_EPH) != 0;
        bool has_az_el = (sv.el_deg > -89.0f);

        bool is_tracked = false;
        bool has_pcs = false;
        double snr = 0.0;
        double doppler_hz = 0.0;
        std::string status = "SKY VIS";
        short color = PAIR_NEUTRAL;
        int extra_attr = 0;

        for (const auto& ch : chans) {
            if (RxshLink::is_active_channel_state(ch.state_str) && (int)ch.prn == p) {
                is_tracked = true;
                snr = ch.cn0;
                doppler_hz = ch.doppler;
                if (is_sbas && ch.eph_locked) has_eph = true;
                bool in_fix = is_current_fix &&
                              (std::find(pvt.used_prns.begin(), pvt.used_prns.end(), p) != pvt.used_prns.end());
                if (in_fix) {
                    status = "IN FIX (CH " + std::to_string(ch.ch_idx) + ")";
                    color = PAIR_VALID_GREEN;
                } else {
                    status = ch.state_str + " (CH " + std::to_string(ch.ch_idx) + ")";
                    color = PAIR_TRACK_YELLOW;
                }
                extra_attr = A_BOLD;
                break;
            }
        }

        if (!is_tracked) {
            if ((sv.flags & L1IF_SKY_FLAG_HAS_PCS) != 0U) {
                has_pcs = true;
                snr = sv.pcs_snr;
                doppler_hz = sv.pcs_doppler_hz;
                unsigned sc = (sv.pcs_scope <= 2U) ? static_cast<unsigned>(sv.pcs_scope) : 2U;
                status = "PCS S" + std::to_string(sc);
                color = PAIR_DIM_GRAY;
                extra_attr = A_DIM;
            } else {
                for (const auto& t : targets) {
                    if ((int)t.prn == p) {
                        snr = t.snr;
                        doppler_hz = t.doppler_hz;
                        break;
                    }
                }
            }
        }

        char snr_str[12] = "  ---";
        char dop_str[12] = "     ---";
        if (is_tracked || has_pcs || snr > 0.0 || doppler_hz != 0.0) {
            std::snprintf(snr_str, sizeof(snr_str), "%5.1f", snr);
            std::snprintf(dop_str, sizeof(dop_str), "%+8.1f", doppler_hz);
        }

        char az_str[8] = "---";
        char el_str[8] = "---";
        if (has_az_el) {
            std::snprintf(az_str, sizeof(az_str), "%3.0f", sv.az_deg);
            std::snprintf(el_str, sizeof(el_str), "%3.0f", sv.el_deg);
        }

        attron(COLOR_PAIR(color) | extra_attr);
        mvprintw(row++, 2, "%3d | %s | %5s | %8s | %4s | %4s | %c | %c | %s",
                 p, is_sbas ? "WAAS GEO" : "GPS MEO ",
                 snr_str, dop_str, az_str, el_str,
                 has_alm ? 'Y' : 'N', has_eph ? 'Y' : 'N',
                 status.c_str());
        attroff(COLOR_PAIR(color) | extra_attr);
    }

    mvprintw(22, 2, "[Press '1' Dashboard | '2' Metrics | '3' Sky Map | 'q' Quit]");
    refresh();
}
