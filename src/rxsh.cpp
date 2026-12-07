#include <arpa/inet.h>
#include <array>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <chrono>
#include <cstdlib>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <deque>
#include <fcntl.h>
#include <sys/stat.h>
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
    bool record_enabled = false;
    std::string record_dir = "logs";
    std::string target_host = "127.0.0.1";
    if (const char* env_host = std::getenv("L1IF_HOST")) {
        if (env_host[0] != '\0') {
            target_host = env_host;
            explicit_host = true;
        }
    }
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--record" || arg == "-r") {
            record_enabled = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                record_dir = argv[++i];
            }
        } else if (!arg.empty() && arg[0] != '-') {
            target_host = arg;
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

    int c2_tcp_fd = -1;
    std::vector<uint8_t> c2_tcp_rx;
    bool tcp_streaming = false;
    auto last_tcp_rx_time = std::chrono::steady_clock::now();
#ifdef MSG_NOSIGNAL
    constexpr int kTcpSendFlags = MSG_NOSIGNAL;
#else
    constexpr int kTcpSendFlags = 0;
#endif

    auto ensure_c2_tcp = [&]() -> bool {
        if (c2_tcp_fd >= 0) return true;
        if (!c2_resolved) {
            c2_resolved = resolve_ipv4_host(target_host, L1IF_PORT_C2_CMD, c2_addr);
        }
        if (!c2_resolved) return false;
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) return false;
        int keepalive = 1;
        setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
#ifdef SO_NOSIGPIPE
        int nosigpipe = 1;
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe));
#endif
        struct timeval tv{1, 0};
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        if (connect(fd, reinterpret_cast<const sockaddr*>(&c2_addr), sizeof(c2_addr)) < 0) {
            close(fd);
            return false;
        }
        int flags = fcntl(fd, F_GETFL, 0);
        if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        c2_tcp_fd = fd;
        c2_tcp_rx.clear();
        last_tcp_rx_time = std::chrono::steady_clock::now();
        const char* init_cmds = "STREAM ON\nVERSION\n";
        send(c2_tcp_fd, init_cmds, std::strlen(init_cmds), kTcpSendFlags);
        tcp_streaming = true;
        return true;
    };

    auto send_c2 = [&](const std::string& cmd) {
        if (ensure_c2_tcp()) {
            std::string line = cmd + "\n";
            ssize_t sent = send(c2_tcp_fd, line.data(), line.size(), kTcpSendFlags);
            if (sent == (ssize_t)line.size()) {
                push_log("[C2/TCP -> " + target_host + "] " + cmd);
                return;
            }
            close(c2_tcp_fd);
            c2_tcp_fd = -1;
            tcp_streaming = false;
        }
        if (!c2_resolved) {
            c2_resolved = resolve_ipv4_host(target_host, L1IF_PORT_C2_CMD, c2_addr);
        }
        if (!c2_resolved) {
            push_log("[-] Unresolved C2 target: " + target_host);
            return;
        }
        ssize_t sent = sendto(tx_fd, cmd.data(), cmd.size(), 0,
                              reinterpret_cast<const sockaddr*>(&c2_addr), sizeof(c2_addr));
        if (sent > 0) {
            push_log("[C2/UDP -> " + target_host + "] " + cmd);
        }
    };

    // Placeholder: poll_c2_tcp defined after handle_frame

    // Revision-keyed .bin recorder (writes verbatim RFE_Header_t + Payload + CRC-32Q)
    FILE* rec_fp = nullptr;
    std::string rec_rev_tag;
    std::string rec_path;
    uint32_t rec_pkts = 0;

    auto close_recorder = [&]() {
        if (rec_fp) {
            std::fclose(rec_fp);
            rec_fp = nullptr;
            push_log("[*] Stopped recording: " + rec_path + " (" + std::to_string(rec_pkts) + " pkts)");
        }
    };

    auto open_recorder = [&](const std::string& rev_tag) {
        if (rec_fp) {
            std::fclose(rec_fp);
            rec_fp = nullptr;
        }
        mkdir(record_dir.c_str(), 0775);
        std::time_t now = std::time(nullptr);
        std::tm tm_utc{};
        gmtime_r(&now, &tm_utc);
        char ts[32];
        std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm_utc);
        std::string safe_rev = rev_tag.empty() ? "unknown" : rev_tag;
        for (char& ch : safe_rev) {
            if (!std::isalnum((unsigned char)ch) && ch != '-' && ch != '_') ch = '_';
        }
        rec_rev_tag = safe_rev;
        rec_path = record_dir + "/nav_" + safe_rev + "_" + std::string(ts) + ".bin";
        rec_fp = std::fopen(rec_path.c_str(), "wb");
        rec_pkts = 0;
        if (rec_fp) {
            push_log("[+] Recording .bin -> " + rec_path);
        } else {
            push_log("[-] Failed to open record file: " + rec_path);
            record_enabled = false;
        }
    };

    auto record_packet = [&](const uint8_t* frame, size_t frame_len) {
        if (!record_enabled || frame_len < sizeof(RFE_Header_t)) return;
        uint8_t pt = frame[0];
        if (pt == PKT_TYPE_UI_CHANNELS || pt == PKT_TYPE_SKY_MAP || pt == PKT_TYPE_PVT_JSON) return;
        if (!rec_fp) {
            if (rec_rev_tag.empty()) return;
            open_recorder(rec_rev_tag);
        }
        if (!rec_fp) return;
        uint32_t crc = l1if_crc32q(frame, frame_len);
        std::fwrite(frame, 1, frame_len, rec_fp);
        std::fwrite(&crc, 1, sizeof(crc), rec_fp);
        if ((++rec_pkts & 0x1FU) == 0U) std::fflush(rec_fp);
    };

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
    for (int c = 0; c < NUM_CHANNELS; ++c) {
        ui_chans[c].ch_idx = c;
        ui_chans[c].state_str = "IDLE";
        ui_chans[c].sf_str = "-";
    }
    std::vector<SeedTarget> sky_targets;
    l1if_sky_map_t sky_map{};
    uint32_t sky_req_ticks = 0;

    auto handle_frame = [&](const uint8_t* frame_buf, const RFE_Header_t& hdr, const uint8_t* payload) {
            record_packet(frame_buf, sizeof(RFE_Header_t) + hdr.payload_len);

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
                search_ms    = st.search_ms > 0 ? st.search_ms : 2;
                waas_mode    = static_cast<WaasMode>(st.waas_mode);
                waas_applied = st.waas_applied;
                std::snprintf(remote_ver.GitCI, sizeof(remote_ver.GitCI), "%.11s", st.sw_git_ci);
                std::snprintf(remote_ver.DrvGitCI, sizeof(remote_ver.DrvGitCI), "%.11s", st.drv_git_ci);
                std::snprintf(remote_ver.GwGitCI, sizeof(remote_ver.GwGitCI), "%.15s", st.gw_git_ci);
                std::string new_rev(st.sw_git_ci, strnlen(st.sw_git_ci, sizeof(st.sw_git_ci)));
                if (new_rev.size() > 8U) new_rev = new_rev.substr(0, 8U);
                if (!new_rev.empty() && new_rev != rec_rev_tag) {
                    rec_rev_tag = new_rev;
                    if (record_enabled) {
                        open_recorder(rec_rev_tag);
                        send_c2("VERSION");
                    }
                }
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
    };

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
            if (!tcp_streaming) {
                handle_frame(buf, hdr, buf + sizeof(RFE_Header_t));
            }
        }
    };

    auto poll_c2_tcp = [&]() {
        if (c2_tcp_fd < 0) return;
        uint8_t rbuf[4096];
        ssize_t n = 0;
        bool got_bytes = false;
        while ((n = recv(c2_tcp_fd, rbuf, sizeof(rbuf), MSG_DONTWAIT)) > 0) {
            c2_tcp_rx.insert(c2_tcp_rx.end(), rbuf, rbuf + n);
            got_bytes = true;
        }
        if (got_bytes) {
            last_tcp_rx_time = std::chrono::steady_clock::now();
        } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
            close(c2_tcp_fd);
            c2_tcp_fd = -1;
            tcp_streaming = false;
            push_log("[-] TCP stream closed; reconnecting...");
            return;
        } else {
            auto idle_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_tcp_rx_time).count();
            if (idle_ms > 5000) {
                close(c2_tcp_fd);
                c2_tcp_fd = -1;
                tcp_streaming = false;
                push_log("[-] TCP stream stalled (>5s); reconnecting...");
                return;
            }
        }
        while (c2_tcp_rx.size() >= sizeof(RFE_Header_t) + 4U) {
            RFE_Header_t hdr{};
            std::memcpy(&hdr, c2_tcp_rx.data(), sizeof(RFE_Header_t));
            if (hdr.pkt_type < 0x10U || hdr.pkt_type > 0x25U || hdr.payload_len > 1400U) {
                c2_tcp_rx.erase(c2_tcp_rx.begin());
                continue;
            }
            const size_t total_len = sizeof(RFE_Header_t) + hdr.payload_len + 4U;
            if (c2_tcp_rx.size() < total_len) break;
            uint32_t rx_crc = 0;
            std::memcpy(&rx_crc, c2_tcp_rx.data() + sizeof(RFE_Header_t) + hdr.payload_len, 4U);
            uint32_t calc_crc = l1if_crc32q(c2_tcp_rx.data(), sizeof(RFE_Header_t) + hdr.payload_len);
            if (rx_crc != calc_crc) {
                c2_tcp_rx.erase(c2_tcp_rx.begin());
                continue;
            }
            handle_frame(c2_tcp_rx.data(), hdr, c2_tcp_rx.data() + sizeof(RFE_Header_t));
            c2_tcp_rx.erase(c2_tcp_rx.begin(), c2_tcp_rx.begin() + (ptrdiff_t)total_len);
        }
    };

    uint32_t idle_ticks = 0;
    while (g_running) {
        poll_socket(ni_fd);
        poll_socket(mi_fd);
        poll_c2_tcp();
        if (c2_tcp_fd < 0 && c2_resolved && (idle_ticks % 50U == 0U)) {
            ensure_c2_tcp();
        }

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
                display.render_page2(epoch_ms, pvt, waas_mode, waas_applied);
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
        } else if (key == 'l' || key == 'L') {
            record_enabled = !record_enabled;
            if (record_enabled) {
                if (!rec_rev_tag.empty()) open_recorder(rec_rev_tag);
                send_c2("VERSION");
            } else {
                close_recorder();
            }
        } else if (key == 'r' || key == 'R') {
            raw_stream_on = !raw_stream_on;
            send_c2(raw_stream_on ? "RAW ON" : "RAW OFF");
        } else if (key == '7') {
            send_c2("PURGE 1");
        } else if (key == '8') {
            send_c2("PURGE 2");
        } else if (key == '9') {
            send_c2("PURGE 3");
        } else if (key == 'w' || key == 'W') {
            if (waas_mode == WaasMode::OFF) {
                send_c2("WAAS BETA0");
            } else if (waas_mode == WaasMode::BETA0) {
                send_c2("WAAS BETA1");
            } else {
                send_c2("WAAS OFF");
            }
        }

        usleep(20000); // 50 Hz UI/UDP poll
    }

    close_recorder();
    display.shutdown();
    if (c2_tcp_fd >= 0) close(c2_tcp_fd);
    close(ni_fd);
    close(mi_fd);
    close(tx_fd);
    return 0;
}
