#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "l1if_proto.h"
#include "version.h"
#include "NcursesDisplay.hpp"

static std::atomic<bool> g_running(true);
static void sigint_handler(int) { g_running = false; }

static int open_udp_rx_socket(uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
#ifdef SO_REUSEPORT
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &yes, sizeof(yes));
#endif

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port);
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static bool resolve_ipv4_host(const std::string& host, uint16_t port, sockaddr_in& out_addr) {
    addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) {
        return false;
    }
    std::memcpy(&out_addr, res->ai_addr, sizeof(sockaddr_in));
    out_addr.sin_port = htons(port);
    freeaddrinfo(res);
    return true;
}

int main(int argc, char* argv[]) {
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGTERM, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    bool explicit_host = false;
    std::string target_host = "127.0.0.1";
    if (argc > 1 && argv[1][0] != '\0') {
        target_host = argv[1];
        explicit_host = true;
    } else if (const char* env_host = std::getenv("L1IF_HOST")) {
        if (env_host[0] != '\0') {
            target_host = env_host;
            explicit_host = true;
        }
    }

    int ni_fd = open_udp_rx_socket(L1IF_PORT_PVT_NI);
    int mi_fd = open_udp_rx_socket(L1IF_PORT_MI_OBS);
    int tx_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (ni_fd < 0 || mi_fd < 0 || tx_fd < 0) {
        std::fprintf(stderr, "[-] Failed to initialize UDP sockets (ports %u/%u)\n",
                     L1IF_PORT_PVT_NI, L1IF_PORT_MI_OBS);
        return 1;
    }

    sockaddr_in c2_addr{};
    bool c2_resolved = resolve_ipv4_host(target_host, L1IF_PORT_C2_CMD, c2_addr);

    NcursesDisplay display;
    if (!display.init()) {
        std::fprintf(stderr, "[-] Failed to initialize ncurses on /dev/tty\n");
        return 1;
    }

    std::deque<std::string> sys_log;
    auto push_log = [&](const std::string& msg) {
        if (sys_log.size() >= 6) sys_log.pop_front();
        sys_log.push_back(msg);
    };

    SWV remote_ver = Version::get();

    push_log("[+] Remote rxsh attached -> target " + target_host +
             (c2_resolved ? " (resolved)" : " (listening on UDP 16368/16370)"));

    auto send_c2 = [&](const std::string& cmd) {
        if (!c2_resolved) {
            c2_resolved = resolve_ipv4_host(target_host, L1IF_PORT_C2_CMD, c2_addr);
        }
        if (!c2_resolved) {
            push_log("[-] Unresolved C2 target: " + target_host);
            return;
        }
        ssize_t sent = sendto(tx_fd, cmd.data(), cmd.size(), 0,
                              reinterpret_cast<const sockaddr*>(&c2_addr), sizeof(c2_addr));
        if (sent < 0 && resolve_ipv4_host(target_host, L1IF_PORT_C2_CMD, c2_addr)) {
            sent = sendto(tx_fd, cmd.data(), cmd.size(), 0,
                          reinterpret_cast<const sockaddr*>(&c2_addr), sizeof(c2_addr));
        }
        if (sent > 0) {
            push_log("[C2 -> " + target_host + "] " + cmd);
        }
    };

    int current_page = 1;
    uint64_t epoch_ms = 0;
    uint32_t gps_week = 0;
    StartMode start_mode = StartMode::COLD;
    SearchParadigm paradigm = SearchParadigm::OPEN_SKY_SCAN;
    bool is_scanning = false;
    int search_ms = 2;
    bool raw_stream_on = false;
    bool got_telemetry = false;

    PvtSolution pvt{};
    std::chrono::steady_clock::time_point last_pvt_rx_time{};
    std::array<ChannelUiSnapshot, NUM_CHANNELS> ui_chans{};
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        ui_chans[c].ch_idx = c;
        ui_chans[c].state_str = "IDLE";
        ui_chans[c].sf_str = "-";
    }
    std::vector<SeedTarget> sky_targets;
    l1if_sky_map_t sky_map{};
    uint32_t sky_req_ticks = 0;

    auto poll_socket = [&](int fd) {
        uint8_t buf[1500];
        sockaddr_in src{};
        socklen_t slen = sizeof(src);
        ssize_t n = 0;
        while ((n = recvfrom(fd, buf, sizeof(buf), 0,
                             reinterpret_cast<sockaddr*>(&src), &slen)) > 0) {
            slen = sizeof(src);
            if ((size_t)n < sizeof(RFE_Header_t)) continue;

            RFE_Header_t hdr{};
            std::memcpy(&hdr, buf, sizeof(RFE_Header_t));
            const uint8_t* payload = buf + sizeof(RFE_Header_t);
            const size_t rem = (size_t)n - sizeof(RFE_Header_t);
            if (rem < hdr.payload_len) continue;

            if (!explicit_host && src.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
                char ip_buf[INET_ADDRSTRLEN]{};
                if (inet_ntop(AF_INET, &src.sin_addr, ip_buf, sizeof(ip_buf))) {
                    target_host = ip_buf;
                    c2_addr = src;
                    c2_addr.sin_port = htons(L1IF_PORT_C2_CMD);
                    c2_resolved = true;
                    explicit_host = true;
                    push_log("[+] Auto-discovered l1ifnavd at " + target_host);
                }
            }

            if (hdr.pkt_type == PKT_TYPE_NAV_PVT_BIN &&
                hdr.payload_len == sizeof(l1if_nav_pvt_bin_t))
            {
                l1if_nav_pvt_bin_t p{};
                std::memcpy(&p, payload, sizeof(p));
                pvt.valid           = (p.nav_state >= L1IF_NAV_STATE_2D);
                pvt.provisional     = (p.nav_state < L1IF_NAV_STATE_RAIM);
                pvt.vel_valid       = ((p.valid_mask & L1IF_PVT_VALID_HVEL) != 0);
                pvt.num_sats        = p.num_sats;
                pvt.num_waas        = p.num_waas;
                pvt.x_ecef          = p.x_ecef;
                pvt.y_ecef          = p.y_ecef;
                pvt.z_ecef          = p.z_ecef;
                pvt.lat_deg         = p.lat_deg;
                pvt.lon_deg         = p.lon_deg;
                pvt.alt_m           = p.alt_m;
                pvt.v_east_mps      = p.v_east_mps;
                pvt.v_north_mps     = p.v_north_mps;
                pvt.v_up_mps        = p.v_up_mps;
                pvt.speed_mps       = p.speed_mps;
                pvt.heading_deg     = p.heading_deg;
                pvt.clock_bias_m    = p.clock_bias_m;
                pvt.clock_drift_ppb = p.clock_drift_ppb;
                pvt.pdop            = p.pdop;
                pvt.rx_tow_sec      = p.rx_tow_sec;
                if (p.gps_week > 0) gps_week = p.gps_week;
                if (pvt.valid) last_pvt_rx_time = std::chrono::steady_clock::now();
                got_telemetry = true;
            }
            else if (hdr.pkt_type == PKT_TYPE_SENSOR_STATUS &&
                     hdr.payload_len == sizeof(l1if_sensor_status_t))
            {
                l1if_sensor_status_t st{};
                std::memcpy(&st, payload, sizeof(st));
                epoch_ms    = st.epoch_counter_ms;
                start_mode  = static_cast<StartMode>(st.start_mode);
                paradigm    = static_cast<SearchParadigm>(st.search_paradigm);
                is_scanning = (st.is_scanning != 0);
                search_ms   = st.search_ms > 0 ? st.search_ms : 2;
                std::snprintf(remote_ver.GitCI, sizeof(remote_ver.GitCI), "%.11s", st.sw_git_ci);
                std::snprintf(remote_ver.DrvGitCI, sizeof(remote_ver.DrvGitCI), "%.11s", st.drv_git_ci);
                std::snprintf(remote_ver.GwGitCI, sizeof(remote_ver.GwGitCI), "%.15s", st.gw_git_ci);
                got_telemetry = true;
            }
            else if (hdr.pkt_type == PKT_TYPE_UI_CHANNELS &&
                     hdr.payload_len == sizeof(l1if_ui_channels_t))
            {
                l1if_ui_channels_t ui{};
                std::memcpy(&ui, payload, sizeof(ui));
                epoch_ms = ui.epoch_counter_ms;
                if (ui.gps_week > 0) gps_week = ui.gps_week;
                pvt.used_prns.clear();
                int cnt = std::min<int>(ui.num_channels, NUM_CHANNELS);
                for (int c = 0; c < cnt; ++c) {
                    const auto& s = ui.channels[c];
                    auto& d = ui_chans[c];
                    d.ch_idx           = s.ch_idx;
                    d.prn              = s.prn;
                    d.eph_locked       = (s.eph_locked != 0);
                    d.bit_synced       = (s.bit_synced != 0);
                    d.state_str        = std::string(s.state_str, strnlen(s.state_str, sizeof(s.state_str)));
                    d.sf_str           = std::string(s.sf_str, strnlen(s.sf_str, sizeof(s.sf_str)));
                    d.cn0              = s.cn0;
                    d.pli              = s.pli;
                    d.doppler          = s.doppler;
                    d.code_phase       = s.code_phase;
                    d.i_prompt         = s.i_prompt;
                    d.q_prompt         = s.q_prompt;
                    d.smooth_mag       = s.smooth_mag;
                    d.smooth_angle_deg = s.smooth_angle_deg;
                    d.parity_pass      = s.parity_pass;
                    d.parity_fail      = s.parity_fail;
                    if (d.prn > 0 && d.eph_locked) {
                        pvt.used_prns.push_back(d.prn);
                    }
                }
                got_telemetry = true;
            }
            else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS &&
                     hdr.payload_len == sizeof(l1if_sync_obs_t))
            {
                l1if_sync_obs_t obs{};
                std::memcpy(&obs, payload, sizeof(obs));
                sky_targets.clear();
                int cnt = std::min<int>(obs.num_svs, L1IF_PROTO_MAX_CH);
                for (int i = 0; i < cnt; ++i) {
                    SeedTarget t{};
                    t.prn        = obs.svs[i].prn;
                    t.doppler_hz = obs.svs[i].doppler_hz;
                    t.snr        = obs.svs[i].cn0_dbhz;
                    sky_targets.push_back(t);
                }
            }
            else if (hdr.pkt_type == PKT_TYPE_SKY_MAP &&
                     hdr.payload_len == sizeof(l1if_sky_map_t))
            {
                std::memcpy(&sky_map, payload, sizeof(sky_map));
                got_telemetry = true;
            }
            else if (hdr.pkt_type == PKT_TYPE_DEBUG_MSG &&
                     hdr.payload_len == sizeof(l1if_debug_msg_t))
            {
                l1if_debug_msg_t dbg{};
                std::memcpy(&dbg, payload, sizeof(dbg));
                size_t n = std::min<size_t>(dbg.text_len, L1IF_DBG_MAX_TEXT - 1U);
                std::string msg(dbg.text, strnlen(dbg.text, n));
                if (!msg.empty()) {
                    push_log(msg);
                    got_telemetry = true;
                }
            }
        }
    };

    uint32_t idle_ticks = 0;
    while (g_running) {
        poll_socket(ni_fd);
        poll_socket(mi_fd);

        if (pvt.valid && last_pvt_rx_time.time_since_epoch().count() > 0) {
            auto pvt_age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_pvt_rx_time).count();
            if (pvt_age_ms > 3000) {
                pvt.valid       = false;
                pvt.vel_valid   = false;
                pvt.provisional = true;
                pvt.num_sats    = (int)pvt.used_prns.size();
                got_telemetry   = true;
            }
        }

        if (current_page == 3 && (++sky_req_ticks % 50U == 0U)) {
            send_c2("SKYMAP");
        }

        if (got_telemetry || (++idle_ticks % 10U == 1U)) {
            got_telemetry = false;
            if (current_page == 2) {
                display.render_page2(epoch_ms, pvt);
            } else if (current_page == 3) {
                int active_gps = 0, active_waas = 0;
                for (int c = 0; c < NUM_CHANNELS; ++c) {
                    if (ui_chans[c].state_str != "IDLE" && ui_chans[c].prn > 0) {
                        if (ui_chans[c].prn <= 32) active_gps++;
                        else active_waas++;
                    }
                }
                double current_tow = (gps_week > 0 && pvt.valid) ? pvt.rx_tow_sec : 0.0;
                display.render_page3(sky_targets, ui_chans, active_gps, active_waas, pvt, current_tow, &sky_map);
            } else {
                display.render(epoch_ms, start_mode, paradigm, is_scanning,
                               gps_week, pvt, ui_chans, sys_log, remote_ver, search_ms);
            }
        }

        int key = getch();
        if (key == 'q' || key == 'Q') {
            g_running = false;
        } else if (key == '1') {
            if (current_page != 1) clear();
            current_page = 1;
            push_log("[*] Switched to Page 1: Main Dashboard");
        } else if (key == '2') {
            if (current_page != 2) clear();
            current_page = 2;
            push_log("[*] Switched to Page 2: Integrity & Metrics");
        } else if (key == '3') {
            if (current_page != 3) clear();
            current_page = 3;
            sky_req_ticks = 0;
            send_c2("SKYMAP");
            push_log("[*] Switched to Page 3: Constellation Map");
        } else if (key == 'd' || key == 'D') {
            send_c2("DUMP");
        } else if (key == 's' || key == 'S') {
            send_c2("SCAN");
        } else if (key == 'm' || key == 'M') {
            send_c2("SEARCH_MS");
        } else if (key == 'r' || key == 'R') {
            raw_stream_on = !raw_stream_on;
            send_c2(raw_stream_on ? "RAW ON" : "RAW OFF");
        } else if (key == '7') {
            send_c2("PURGE 1");
        } else if (key == '8') {
            send_c2("PURGE 2");
        } else if (key == '9') {
            send_c2("PURGE 3");
        }

        usleep(20000); // 50 Hz UI/UDP poll
    }

    display.shutdown();
    close(ni_fd);
    close(mi_fd);
    close(tx_fd);
    return 0;
}
