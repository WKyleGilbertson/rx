#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <clocale>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <unistd.h>
#include <vector>

#include "NcursesDisplay.hpp"
#include "RxshLink.hpp"
#include "l1if_proto.h"
#include "version.h"

namespace {

std::atomic<bool> g_running(true);
void sigint_handler(int) { g_running = false; }

struct RxshUiState {
    int current_page = 1;
    uint64_t epoch_ms = 0;
    uint32_t gps_week = 0;
    StartMode start_mode = StartMode::COLD;
    WaasMode waas_mode = WaasMode::BETA0;
    uint8_t waas_applied = 0;
    SearchParadigm paradigm = SearchParadigm::OPEN_SKY_SCAN;
    bool is_scanning = false;
    int search_ms = 2;
    bool raw_stream_on = false;
    bool got_telemetry = false;

    PvtSolution pvt{};
    std::chrono::steady_clock::time_point last_pvt_rx_time{};
    std::array<ChannelUiSnapshot, NUM_CHANNELS> ui_chans{};
    std::vector<SeedTarget> sky_targets;
    l1if_sky_map_t sky_map{};
    uint32_t sky_req_ticks = 0;
    SWV remote_ver = Version::get();
    std::deque<std::string> sys_log;

    void push_log(const std::string& msg) {
        if (sys_log.size() >= 6) sys_log.pop_front();
        sys_log.push_back(msg);
    }

    void init_channels() {
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            ui_chans[c].ch_idx = c;
            ui_chans[c].state_str = "IDLE";
            ui_chans[c].sf_str = "-";
        }
    }

    void apply_frame(const RFE_Header_t& hdr, const uint8_t* payload, RxshLink& link) {
        if (hdr.pkt_type == PKT_TYPE_NAV_PVT_BIN && hdr.payload_len == sizeof(l1if_nav_pvt_bin_t)) {
            l1if_nav_pvt_bin_t p{};
            std::memcpy(&p, payload, sizeof(p));
            pvt.valid           = (p.nav_state >= L1IF_NAV_STATE_2D);
            pvt.provisional     = (p.nav_state < L1IF_NAV_STATE_RAIM);
            pvt.vel_valid       = ((p.valid_mask & L1IF_PVT_VALID_HVEL) != 0);
            pvt.num_sats = p.num_sats; pvt.num_waas = p.num_waas;
            pvt.x_ecef = p.x_ecef; pvt.y_ecef = p.y_ecef; pvt.z_ecef = p.z_ecef;
            pvt.lat_deg = p.lat_deg; pvt.lon_deg = p.lon_deg; pvt.alt_m = p.alt_m;
            pvt.v_east_mps = p.v_east_mps; pvt.v_north_mps = p.v_north_mps; pvt.v_up_mps = p.v_up_mps;
            pvt.speed_mps = p.speed_mps; pvt.heading_deg = p.heading_deg;
            pvt.clock_bias_m = p.clock_bias_m; pvt.clock_drift_ppb = p.clock_drift_ppb;
            pvt.pdop = p.pdop; pvt.rx_tow_sec = p.rx_tow_sec;
            pvt.hpl_sbas_m = p.hpl_m; pvt.vpl_sbas_m = p.vpl_m;
            pvt.hpl_sbas_valid  = ((p.valid_mask & L1IF_PVT_VALID_HPL_SBAS) != 0);
            pvt.vpl_sbas_valid  = ((p.valid_mask & L1IF_PVT_VALID_VPL_SBAS) != 0);
            pvt.phase_of_flight = p.phase_of_flight;
            pvt.beta2_valid     = (p.phase_of_flight >= 3U) && pvt.vpl_sbas_valid;
            pvt.beta3_valid     = (p.phase_of_flight == 4U) && pvt.vpl_sbas_valid;
            if (p.gps_week > 0) gps_week = p.gps_week;
            if (pvt.valid) last_pvt_rx_time = std::chrono::steady_clock::now();
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_SENSOR_STATUS &&
                   hdr.payload_len == sizeof(l1if_sensor_status_t)) {
            l1if_sensor_status_t st{};
            std::memcpy(&st, payload, sizeof(st));
            epoch_ms     = st.epoch_counter_ms;
            start_mode   = static_cast<StartMode>(st.start_mode);
            paradigm     = static_cast<SearchParadigm>(st.search_paradigm);
            is_scanning  = (st.is_scanning != 0);
            search_ms    = st.search_ms > 0 ? st.search_ms : 2;
            waas_mode    = static_cast<WaasMode>(st.waas_mode);
            waas_applied = st.waas_applied;
            std::snprintf(remote_ver.GitCI, sizeof(remote_ver.GitCI), "%.11s", st.sw_git_ci);
            std::snprintf(remote_ver.DrvGitCI, sizeof(remote_ver.DrvGitCI), "%.11s", st.drv_git_ci);
            std::snprintf(remote_ver.GwGitCI, sizeof(remote_ver.GwGitCI), "%.15s", st.gw_git_ci);
            link.notify_revision(st.sw_git_ci, sizeof(st.sw_git_ci));
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_UI_CHANNELS &&
                   hdr.payload_len == sizeof(l1if_ui_channels_t)) {
            l1if_ui_channels_t ui{};
            std::memcpy(&ui, payload, sizeof(ui));
            epoch_ms = ui.epoch_counter_ms;
            if (ui.gps_week > 0) gps_week = ui.gps_week;
            int cnt = std::min<int>(ui.num_channels, NUM_CHANNELS);
            for (int c = 0; c < cnt; ++c) {
                const auto& s = ui.channels[c];
                auto& d = ui_chans[c];
                d.ch_idx = s.ch_idx; d.prn = s.prn;
                d.eph_locked = (s.eph_locked != 0); d.bit_synced = (s.bit_synced != 0);
                d.state_str = std::string(s.state_str, strnlen(s.state_str, sizeof(s.state_str)));
                d.sf_str    = std::string(s.sf_str, strnlen(s.sf_str, sizeof(s.sf_str)));
                d.cn0 = s.cn0; d.pli = s.pli; d.doppler = s.doppler; d.code_phase = s.code_phase;
                d.i_prompt = s.i_prompt; d.q_prompt = s.q_prompt;
                d.smooth_mag = s.smooth_mag; d.smooth_angle_deg = s.smooth_angle_deg;
                d.parity_pass = s.parity_pass; d.parity_fail = s.parity_fail;
            }
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS &&
                   hdr.payload_len == sizeof(l1if_sync_obs_t)) {
            l1if_sync_obs_t obs{};
            std::memcpy(&obs, payload, sizeof(obs));
            sky_targets.clear();
            pvt.used_prns.clear();
            int cnt = std::min<int>(obs.num_svs, L1IF_PROTO_MAX_CH);
            for (int i = 0; i < cnt; ++i) {
                if (obs.svs[i].prn == 0) continue;
                if (obs.svs[i].flags & L1IF_OBS_FLAG_USED_IN_PVT)
                    pvt.used_prns.push_back(obs.svs[i].prn);
                SeedTarget t{};
                t.prn = obs.svs[i].prn; t.doppler_hz = obs.svs[i].doppler_hz; t.snr = obs.svs[i].cn0_dbhz;
                sky_targets.push_back(t);
            }
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_SKY_MAP &&
                   hdr.payload_len == sizeof(l1if_sky_map_t)) {
            std::memcpy(&sky_map, payload, sizeof(sky_map));
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_RTK_PVT &&
                   hdr.payload_len == sizeof(l1if_rtk_pvt_t)) {
            got_telemetry = true;
        } else if (hdr.pkt_type == PKT_TYPE_DEBUG_MSG &&
                   hdr.payload_len == sizeof(l1if_debug_msg_t)) {
            l1if_debug_msg_t dbg{};
            std::memcpy(&dbg, payload, sizeof(dbg));
            size_t n = std::min<size_t>(dbg.text_len, L1IF_DBG_MAX_TEXT - 1U);
            std::string msg(dbg.text, strnlen(dbg.text, n));
            if (!msg.empty()) { push_log(msg); got_telemetry = true; }
        }
    }
};

void handle_key(int key, RxshUiState& st, RxshLink& link) {
    switch (key) {
        case 'q': case 'Q': g_running = false; break;
        case '1':
            if (st.current_page != 1) clear();
            st.current_page = 1;
            st.push_log("[*] Switched to Page 1: Main Dashboard");
            break;
        case '2':
            if (st.current_page != 2) clear();
            st.current_page = 2;
            st.push_log("[*] Switched to Page 2: Integrity & Metrics");
            break;
        case '3':
            if (st.current_page != 3) clear();
            st.current_page = 3;
            st.sky_req_ticks = 0;
            link.send_c2("SKYMAP");
            st.push_log("[*] Switched to Page 3: Constellation Map");
            break;
        case 'd': case 'D': link.send_c2("DUMP"); break;
        case 's': case 'S': link.send_c2("SCAN"); break;
        case 'm': case 'M': link.send_c2("SEARCH_MS"); break;
        case 'l': case 'L': link.toggle_recording(); break;
        case 'r': case 'R':
            st.raw_stream_on = !st.raw_stream_on;
            link.send_c2(st.raw_stream_on ? "RAW ON" : "RAW OFF");
            break;
        case '7': link.send_c2("PURGE 1"); break;
        case '8': link.send_c2("PURGE 2"); break;
        case '9': link.send_c2("PURGE 3"); break;
        case 'w': case 'W':
            if (st.waas_mode == WaasMode::OFF)        link.send_c2("WAAS BETA0");
            else if (st.waas_mode == WaasMode::BETA0) link.send_c2("WAAS BETA1");
            else if (st.waas_mode == WaasMode::BETA1) link.send_c2("WAAS BETA2");
            else if (st.waas_mode == WaasMode::BETA2) link.send_c2("WAAS BETA3");
            else                                      link.send_c2("WAAS OFF");
            break;
        default: break;
    }
}

} // namespace

int main(int argc, char* argv[]) {
    std::setlocale(LC_ALL, "");
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGTERM, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    bool explicit_host = false;
    bool record_enabled = false;
    std::string record_dir = "logs";
    std::string target_host = "127.0.0.1";
    if (const char* env_host = std::getenv("L1IF_HOST")) {
        if (env_host[0] != '\0') { target_host = env_host; explicit_host = true; }
    }
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--record" || arg == "-r") {
            record_enabled = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') record_dir = argv[++i];
        } else if (!arg.empty() && arg[0] != '-') {
            if (!explicit_host) {
                target_host = arg;
                explicit_host = true;
            } else {
                record_enabled = true;
                record_dir = arg;
            }
        }
    }

    RxshUiState st;
    st.init_channels();

    RxshLink link;
    if (!link.init(target_host, explicit_host, record_enabled, record_dir,
                   [&](const std::string& msg) { st.push_log(msg); })) {
        std::fprintf(stderr, "[-] Failed to initialize UDP sockets (ports %u/%u)\n",
                     L1IF_PORT_PVT_NI, L1IF_PORT_MI_OBS);
        return 1;
    }

    NcursesDisplay display;
    if (!display.init()) {
        std::fprintf(stderr, "[-] Failed to initialize ncurses on /dev/tty\n");
        link.shutdown();
        return 1;
    }

    st.push_log("[+] Remote rxsh attached -> target " + link.target_host() +
                (link.is_resolved() ? " (resolved)" : " (listening on UDP 16368/16370)"));

    auto on_frame = [&](const uint8_t*, const RFE_Header_t& hdr, const uint8_t* payload) {
        st.apply_frame(hdr, payload, link);
    };

    uint32_t idle_ticks = 0;
    while (g_running) {
        link.poll(on_frame, idle_ticks);

        if (st.pvt.valid && st.last_pvt_rx_time.time_since_epoch().count() > 0) {
            auto pvt_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - st.last_pvt_rx_time).count();
            if (pvt_age_ms > 3000) {
                st.pvt.valid = false; st.pvt.vel_valid = false; st.pvt.provisional = true;
                st.pvt.num_sats = static_cast<int>(st.pvt.used_prns.size());
                st.sky_targets.clear();
                st.got_telemetry = true;
            }
        }

        if (st.current_page == 3 && (++st.sky_req_ticks % 50U == 0U)) link.send_c2("SKYMAP");

        if (st.got_telemetry || (++idle_ticks % 10U == 1U)) {
            st.got_telemetry = false;
            if (st.current_page == 2) {
                l1if_rtk_pvt_t rtk{};
                const l1if_rtk_pvt_t* rtk_ptr = link.get_fresh_rtk_pvt(rtk) ? &rtk : nullptr;
                display.render_page2(st.epoch_ms, st.pvt, st.waas_mode, st.waas_applied, rtk_ptr);
            } else if (st.current_page == 3) {
                int active_gps = 0, active_waas = 0;
                for (int c = 0; c < NUM_CHANNELS; ++c) {
                    if (RxshLink::is_active_channel_state(st.ui_chans[c].state_str) && st.ui_chans[c].prn > 0) {
                        if (st.ui_chans[c].prn <= 32) active_gps++; else active_waas++;
                    }
                }
                double current_tow = (st.gps_week > 0 && st.pvt.valid) ? st.pvt.rx_tow_sec : 0.0;
                display.render_page3(st.sky_targets, st.ui_chans, active_gps, active_waas,
                                     st.pvt, current_tow, &st.sky_map);
            } else {
                display.render(st.epoch_ms, st.start_mode, st.paradigm, st.is_scanning,
                               st.gps_week, st.pvt, st.ui_chans, st.sys_log, st.remote_ver, st.search_ms);
            }
        }

        handle_key(getch(), st, link);
        usleep(20000); // 50 Hz UI/UDP poll
    }

    display.shutdown();
    link.shutdown();
    return 0;
}
