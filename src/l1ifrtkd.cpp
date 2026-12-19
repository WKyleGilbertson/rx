#include "EepromStorage.hpp"
#include "EphemerisMath.hpp"
#include "RtkSidecar.hpp"
#include "version.h"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

// Isolated sidecar stub: NavDecoder/NavAlmanac call queue_subframe; l1ifrtkd never touches EEPROM.
EepromStorage::EepromStorage() : running_(false) {}
EepromStorage::~EepromStorage() = default;
EepromStorage& EepromStorage::getInstance() { static EepromStorage s; return s; }
void EepromStorage::queue_subframe(int, int, int, const uint32_t[10]) {}

namespace {

std::atomic<bool> g_running(true);
void sig_handler(int) { g_running = false; }

void print_usage(const char* prog) {
    std::printf("Usage:\n"
                "  %s [--conf <ntrip.conf>] [--nav <host>] [--log <out.bin>] [--host <ip>] [--diag] [--version]\n"
                "  %s --replay <nav.bin> <base.rtcm3> [--log <out.bin>]\n", prog, prog);
}

void print_banner() {
    const SWV v = get_version_info();
    std::printf("=== l1ifrtkd v%u.%u.%u Built: %s GitTag:%08x GitCI:%s ===\n",
                v.Major, v.Minor, v.Patch, v.BuildDate, v.GitTag, v.GitCI);
}

const l1if_sync_obs_t* find_closest_obs(const std::deque<l1if_sync_obs_t>& ring, double base_tow) {
    const l1if_sync_obs_t* closest = &ring.back();
    double min_dt = std::fabs(EphemerisMath::wrap_week_crossover(closest->rx_tow_sec - base_tow));
    for (const auto& o : ring) {
        const double dt = std::fabs(EphemerisMath::wrap_week_crossover(o.rx_tow_sec - base_tow));
        if (dt < min_dt) { min_dt = dt; closest = &o; }
    }
    return closest;
}

const char* rtk_state_str(RtkStatus st) {
    return (st == RtkStatus::FIXED) ? "FIXED" : (st == RtkStatus::FLOAT ? "FLOAT" : "NONE");
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);
    std::signal(SIGPIPE, SIG_IGN);

    std::string conf_path = "ntrip.conf", nav_host, log_path, tx_host = "255.255.255.255";
    bool diag_mode = false, replay_mode = false;
    std::string replay_nav, replay_rtcm;

    for (int i = 1; i < argc; ++i) {
        std::string a(argv[i]);
        if (a == "-h" || a == "--help") { print_usage(argv[0]); return 0; }
        else if (a == "-v" || a == "--version") { print_banner(); return 0; }
        else if (a == "--conf" && i + 1 < argc) conf_path = argv[++i];
        else if (a == "--nav"  && i + 1 < argc) nav_host  = argv[++i];
        else if (a == "--log"  && i + 1 < argc) log_path  = argv[++i];
        else if (a == "--host" && i + 1 < argc) tx_host   = argv[++i];
        else if (a == "--diag") diag_mode = true;
        else if (a == "--replay" && i + 2 < argc) { replay_mode = true; replay_nav = argv[++i]; replay_rtcm = argv[++i]; }
        else { print_usage(argv[0]); return 1; }
    }

    print_banner();
    std::fflush(stdout);
    if (replay_mode) return run_rtk_replay(replay_nav, replay_rtcm, log_path);

    RtkNtripConfig ntrip_cfg;
    const bool has_conf = load_ntrip_conf(conf_path, ntrip_cfg);
    if (!has_conf) {
        std::fprintf(stderr, "[!] Could not open %s (running without NTRIP until available)\n", conf_path.c_str());
    } else {
        std::printf("[*] NTRIP conf (%s): %s:%d/%s (enabled=%s)\n",
                    conf_path.c_str(), ntrip_cfg.host.c_str(), ntrip_cfg.port,
                    ntrip_cfg.mountpoint.c_str(), ntrip_cfg.enabled ? "true" : "false");
    }

    const bool use_tcp_nav = !nav_host.empty();
    const int rx_fd = use_tcp_nav ? -1 : open_rtk_udp_rx(L1IF_PORT_MI_OBS);
    sockaddr_in tx_addr{};
    const int tx_fd = open_rtk_udp_tx(tx_host, L1IF_PORT_PVT_NI, &tx_addr);
    if ((!use_tcp_nav && rx_fd < 0) || tx_fd < 0) {
        std::fprintf(stderr, "[-] Failed to open UDP sockets (RX:%u TX:%u)\n", L1IF_PORT_MI_OBS, L1IF_PORT_PVT_NI);
        if (rx_fd >= 0) close(rx_fd);
        if (tx_fd >= 0) close(tx_fd);
        return 1;
    }
    const bool send_loopback = (tx_host == "255.255.255.255");
    sockaddr_in lo_addr{};
    if (send_loopback) {
        lo_addr.sin_family = AF_INET; lo_addr.sin_port = htons(L1IF_PORT_PVT_NI);
        inet_pton(AF_INET, "127.0.0.1", &lo_addr.sin_addr);
    }
    FILE* log_fp = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "wb");
    if (!log_path.empty() && !log_fp) std::fprintf(stderr, "[-] Failed to open log file %s\n", log_path.c_str());

    RtkNtripStream ntrip;
    RtkNavTcpStream nav_tcp;
    RtkTcpPublisher tcp_pub;
    if (!tcp_pub.start(L1IF_PORT_RTK_TCP))
        std::fprintf(stderr, "[-] Warning: failed to bind RTK TCP port %u\n", L1IF_PORT_RTK_TCP);
    RtcmDecoder rtcm;
    RtkEphemerisBank eph_bank;
    RtkSolver solver;

    RtcmBaseStation base_arp{};
    RtcmEpoch base_ep{};
    std::deque<l1if_sync_obs_t> obs_ring;
    RtkSolution last_sol{};
    bool arp_logged = false;
    double last_solved_tow = -1.0;
    uint64_t obs_rx_count = 0;
    uint32_t udp_seq = 0, log_seq = 0;

    rtcm.set_arp_callback([&](const RtcmBaseStation& a) {
        base_arp = a;
        if (!arp_logged && a.valid) {
            arp_logged = true;
            double lat = 0.0, lon = 0.0, alt = 0.0;
            EphemerisMath::ecef_to_lla(a.ecef_x_m, a.ecef_y_m, a.ecef_z_m, lat, lon, alt);
            std::printf("[+] Base ARP (MT %u stid=%u): ECEF=(%.3f, %.3f, %.3f) m "
                        "LLA=(%.6f, %.6f, %.2f m) ant_h=%.3f m\n",
                        a.msg_type, a.station_id, a.ecef_x_m, a.ecef_y_m, a.ecef_z_m,
                        lat, lon, alt, a.ant_height_m);
            std::fflush(stdout);
        }
    });
    rtcm.set_epoch_callback([&](const RtcmEpoch& e) { base_ep = e; });

    auto ingest_nav_frame = [&](const RFE_Header_t& hdr, const uint8_t* pl) {
        if (hdr.pkt_type == PKT_TYPE_RAW_NAV_FRAME && hdr.payload_len == sizeof(l1if_raw_nav_frame_t)) {
            l1if_raw_nav_frame_t raw{};
            std::memcpy(&raw, pl, sizeof(raw));
            eph_bank.ingest_raw_nav(raw);
        } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS && hdr.payload_len == sizeof(l1if_sync_obs_t)) {
            l1if_sync_obs_t obs{};
            std::memcpy(&obs, pl, sizeof(obs));
            obs_ring.push_back(obs);
            if (obs_ring.size() > 25U) obs_ring.pop_front();
            ++obs_rx_count;
        }
    };

    auto last_ntrip_try = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    int ntrip_backoff_s = 5;
    uint64_t ntrip_start_rtcm = 0;
    auto last_nav_try   = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    auto last_status    = std::chrono::steady_clock::now();
    auto last_diag      = std::chrono::steady_clock::now() - std::chrono::seconds(5);

    if (use_tcp_nav) {
        std::printf("[+] l1ifrtkd started: TCP nav %s:%u -> 0x19 RTK_PVT on %s:%u%s + TCP :%u\n",
                    nav_host.c_str(), L1IF_PORT_C2_CMD, tx_host.c_str(), L1IF_PORT_PVT_NI,
                    send_loopback ? " (+127.0.0.1)" : "", tcp_pub.bound_port());
    } else {
        std::printf("[+] l1ifrtkd started: UDP %u -> 0x19 RTK_PVT on %s:%u%s + TCP :%u\n",
                    L1IF_PORT_MI_OBS, tx_host.c_str(), L1IF_PORT_PVT_NI,
                    send_loopback ? " (+127.0.0.1)" : "", tcp_pub.bound_port());
    }
    std::fflush(stdout);

    while (g_running) {
        tcp_pub.poll();
        const auto now = std::chrono::steady_clock::now();
        if (has_conf && ntrip_cfg.enabled && !ntrip.is_connected() &&
            std::chrono::duration_cast<std::chrono::seconds>(now - last_ntrip_try).count() >= ntrip_backoff_s) {
            last_ntrip_try = now;
            if (ntrip.connect_caster(ntrip_cfg)) {
                ntrip_start_rtcm = rtcm.stats().frames_ok;
                std::printf("[+] NTRIP connected: %s:%d/%s\n",
                            ntrip_cfg.host.c_str(), ntrip_cfg.port, ntrip_cfg.mountpoint.c_str());
                std::fflush(stdout);
            } else {
                ntrip_backoff_s = (ntrip_backoff_s < 150) ? (ntrip_backoff_s * 2) : 300;
                std::printf("[-] NTRIP connect failed; retrying in %ds...\n", ntrip_backoff_s);
                std::fflush(stdout);
            }
        }
        if (ntrip.is_connected()) {
            (void)ntrip.poll(rtcm);
            if (rtcm.stats().frames_ok > ntrip_start_rtcm) {
                ntrip_backoff_s = 5;
            }
            if (!ntrip.is_connected()) {
                last_ntrip_try = now;
                if (rtcm.stats().frames_ok == ntrip_start_rtcm) {
                    ntrip_backoff_s = (ntrip_backoff_s < 150) ? (ntrip_backoff_s * 2) : 300;
                }
                std::printf("[-] NTRIP disconnected; retrying in %ds...\n", ntrip_backoff_s);
                std::fflush(stdout);
            }
        }

        if (use_tcp_nav) {
            if (!nav_tcp.is_connected() &&
                std::chrono::duration_cast<std::chrono::seconds>(now - last_nav_try).count() >= 5) {
                last_nav_try = now;
                if (nav_tcp.connect_nav(nav_host, L1IF_PORT_C2_CMD)) {
                    std::printf("[+] NAV TCP connected: %s:%u (STREAM ON)\n",
                                nav_host.c_str(), L1IF_PORT_C2_CMD);
                    std::fflush(stdout);
                }
            }
            if (nav_tcp.is_connected()) {
                (void)nav_tcp.poll(ingest_nav_frame);
                if (!nav_tcp.is_connected()) {
                    std::printf("[-] NAV TCP disconnected; retrying in 5s...\n");
                    std::fflush(stdout);
                }
            }
        } else {
            uint8_t buf[1500];
            ssize_t n = 0;
            while ((n = recv(rx_fd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
                if (static_cast<size_t>(n) < sizeof(RFE_Header_t)) continue;
                RFE_Header_t hdr{};
                std::memcpy(&hdr, buf, sizeof(hdr));
                if (static_cast<size_t>(n) - sizeof(hdr) < hdr.payload_len) continue;
                ingest_nav_frame(hdr, buf + sizeof(hdr));
            }
        }

        if (!obs_ring.empty() && base_arp.valid && base_ep.valid &&
            std::fabs(base_ep.tow_sec - last_solved_tow) > 1e-3) {
            const l1if_sync_obs_t* best_obs = nullptr;
            double best_dt = 0.050001;
            for (const auto& o : obs_ring) {
                const double dt = std::fabs(EphemerisMath::wrap_week_crossover(o.rx_tow_sec - base_ep.tow_sec));
                if (dt < best_dt) { best_dt = dt; best_obs = &o; }
            }
            if (best_obs) {
                const IonoParams iono = eph_bank.iono_params();
                if (iono.isValid) solver.set_iono_params(iono);
                const auto ephs = eph_bank.snapshot();
                const auto robs = sync_obs_to_rover_obs(*best_obs);
                const auto svs  = RtkSolver::compute_sat_states(best_obs->rx_tow_sec, ephs, base_arp, base_ep);
                last_sol        = solver.process_epoch(best_obs->rx_tow_sec, robs, base_ep, base_arp, svs);
                last_solved_tow = base_ep.tow_sec;
                if (diag_mode &&
                    std::chrono::duration_cast<std::chrono::seconds>(now - last_diag).count() >= 5) {
                    last_diag = now;
                    print_rtk_epoch_diag(*best_obs, base_ep, svs, solver, last_sol, ephs.size(), true, true);
                }
                const l1if_rtk_pvt_t pkt = make_rtk_pvt_packet(last_sol, base_arp.station_id, base_ep.tow_sec);
                send_rtk_udp_frame(tx_fd, &tx_addr, send_loopback ? &lo_addr : nullptr, pkt, udp_seq, &tcp_pub);
                write_rtk_bin_record(log_fp, pkt, log_seq);
            } else if (diag_mode &&
                       std::chrono::duration_cast<std::chrono::seconds>(now - last_diag).count() >= 5) {
                const l1if_sync_obs_t* closest = find_closest_obs(obs_ring, base_ep.tow_sec);
                const auto ephs = eph_bank.snapshot();
                const auto svs  = RtkSolver::compute_sat_states(closest->rx_tow_sec, ephs, base_arp, base_ep);
                last_diag = now;
                print_rtk_epoch_diag(*closest, base_ep, svs, solver, last_sol, ephs.size(), false, true);
            }
        } else if (diag_mode && base_ep.valid && !obs_ring.empty() && !base_arp.valid &&
                   std::chrono::duration_cast<std::chrono::seconds>(now - last_diag).count() >= 5) {
            const l1if_sync_obs_t* closest = find_closest_obs(obs_ring, base_ep.tow_sec);
            last_diag = now;
            print_rtk_epoch_diag(*closest, base_ep, {}, solver, last_sol, eph_bank.valid_count(), false, false);
        }

        if (std::chrono::duration_cast<std::chrono::seconds>(now - last_status).count() >= 5) {
            last_status = now;
            std::printf("[RTK] state=%s sv=%d ratio=%.2f obs=%llu rtcm=%llu",
                        rtk_state_str(last_sol.status), last_sol.num_common_sv, last_sol.ratio,
                        static_cast<unsigned long long>(obs_rx_count),
                        static_cast<unsigned long long>(rtcm.stats().frames_ok));
            if (last_sol.valid) {
                const double sig = (last_sol.status == RtkStatus::FIXED) ? last_sol.fixed_sigma_3d_m : last_sol.float_sigma_3d_m;
                std::printf(" | enu=(%+.2f,%+.2f,%+.2f)m sig=%.3fm",
                            last_sol.baseline_enu_m[0], last_sol.baseline_enu_m[1], last_sol.baseline_enu_m[2], sig);
            }
            if (diag_mode) print_rtk_diag_status(base_arp.valid, base_ep.valid, eph_bank.valid_count(), rtcm.stats());
            std::printf("\n"); std::fflush(stdout);
        }
        usleep(20000);
    }

    if (log_fp) std::fclose(log_fp);
    if (rx_fd >= 0) close(rx_fd);
    close(tx_fd);
    return 0;
}
