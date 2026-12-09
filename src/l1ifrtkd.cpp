#include "EepromStorage.hpp"
#include "EphemerisMath.hpp"
#include "RtkSidecar.hpp"

#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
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

int open_udp_rx(uint16_t port) {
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

int open_udp_tx(const std::string& dest_ip, uint16_t port, sockaddr_in& out_addr) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int bcast = 1;
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &bcast, sizeof(bcast));
    std::memset(&out_addr, 0, sizeof(out_addr));
    out_addr.sin_family = AF_INET;
    out_addr.sin_port   = htons(port);
    if (inet_pton(AF_INET, dest_ip.c_str(), &out_addr.sin_addr) != 1) {
        close(fd);
        return -1;
    }
    return fd;
}

void send_rtk_udp(int fd, const sockaddr_in& dst, const l1if_rtk_pvt_t& pkt, uint32_t& seq) {
    uint8_t frame[sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t)]{};
    RFE_Header_t hdr{};
    hdr.pkt_type    = PKT_TYPE_RTK_PVT;
    hdr.fs_rate     = 16368000U;
    hdr.unix_time   = static_cast<uint32_t>(std::time(nullptr));
    hdr.seq_num     = seq++;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "l1ifrtkd");
    hdr.payload_len = static_cast<uint16_t>(sizeof(l1if_rtk_pvt_t));
    std::memcpy(frame, &hdr, sizeof(hdr));
    std::memcpy(frame + sizeof(hdr), &pkt, sizeof(pkt));
    (void)sendto(fd, frame, sizeof(frame), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
}

void print_usage(const char* prog) {
    std::printf("Usage:\n"
                "  %s [--conf <ntrip.conf>] [--log <out.bin>] [--host <ip>]\n"
                "  %s --replay <nav.bin> <base.rtcm3> [--log <out.bin>]\n", prog, prog);
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);
    std::signal(SIGPIPE, SIG_IGN);

    std::string conf_path = "ntrip.conf";
    std::string log_path;
    std::string tx_host   = "255.255.255.255";
    bool replay_mode = false;
    std::string replay_nav, replay_rtcm;

    for (int i = 1; i < argc; ++i) {
        std::string a(argv[i]);
        if (a == "-h" || a == "--help") { print_usage(argv[0]); return 0; }
        else if (a == "--conf" && i + 1 < argc) conf_path = argv[++i];
        else if (a == "--log"  && i + 1 < argc) log_path  = argv[++i];
        else if (a == "--host" && i + 1 < argc) tx_host   = argv[++i];
        else if (a == "--replay" && i + 2 < argc) {
            replay_mode = true;
            replay_nav  = argv[++i];
            replay_rtcm = argv[++i];
        } else {
            print_usage(argv[0]);
            return 1;
        }
    }

    if (replay_mode) {
        return run_rtk_replay(replay_nav, replay_rtcm, log_path);
    }

    RtkNtripConfig ntrip_cfg;
    const bool has_conf = load_ntrip_conf(conf_path, ntrip_cfg);
    if (!has_conf) {
        std::fprintf(stderr, "[!] Could not open %s (running without NTRIP until available)\n", conf_path.c_str());
    } else {
        std::printf("[*] NTRIP conf (%s): %s:%d/%s (enabled=%s)\n",
                    conf_path.c_str(), ntrip_cfg.host.c_str(), ntrip_cfg.port,
                    ntrip_cfg.mountpoint.c_str(), ntrip_cfg.enabled ? "true" : "false");
    }

    const int rx_fd = open_udp_rx(L1IF_PORT_MI_OBS);
    sockaddr_in tx_addr{};
    const int tx_fd = open_udp_tx(tx_host, L1IF_PORT_PVT_NI, tx_addr);
    if (rx_fd < 0 || tx_fd < 0) {
        std::fprintf(stderr, "[-] Failed to open UDP sockets (RX:%u TX:%u)\n",
                     L1IF_PORT_MI_OBS, L1IF_PORT_PVT_NI);
        if (rx_fd >= 0) close(rx_fd);
        if (tx_fd >= 0) close(tx_fd);
        return 1;
    }

    FILE* log_fp = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "wb");
    if (!log_path.empty() && !log_fp) {
        std::fprintf(stderr, "[-] Failed to open log file %s\n", log_path.c_str());
    }

    RtkNtripStream ntrip;
    RtcmDecoder rtcm;
    RtkEphemerisBank eph_bank;
    RtkSolver solver;

    RtcmBaseStation base_arp{};
    RtcmEpoch base_ep{};
    l1if_sync_obs_t last_obs{};
    bool has_obs = false;
    double last_solved_tow = -1.0;
    uint32_t udp_seq = 0, log_seq = 0;

    rtcm.set_arp_callback([&](const RtcmBaseStation& a) { base_arp = a; });
    rtcm.set_epoch_callback([&](const RtcmEpoch& e) { base_ep = e; });

    auto last_conn_try = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    auto last_print    = std::chrono::steady_clock::now();

    std::printf("[+] l1ifrtkd started: listening UDP %u -> broadcasting 0x19 RTK_PVT on %s:%u\n",
                L1IF_PORT_MI_OBS, tx_host.c_str(), L1IF_PORT_PVT_NI);

    while (g_running) {
        const auto now = std::chrono::steady_clock::now();
        if (has_conf && ntrip_cfg.enabled && !ntrip.is_connected() &&
            std::chrono::duration_cast<std::chrono::seconds>(now - last_conn_try).count() >= 5) {
            last_conn_try = now;
            if (ntrip.connect_caster(ntrip_cfg)) {
                std::printf("[+] NTRIP connected: %s:%d/%s\n",
                            ntrip_cfg.host.c_str(), ntrip_cfg.port, ntrip_cfg.mountpoint.c_str());
            }
        }
        if (ntrip.is_connected()) (void)ntrip.poll(rtcm);

        uint8_t buf[1500];
        ssize_t n = 0;
        while ((n = recv(rx_fd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
            if (static_cast<size_t>(n) < sizeof(RFE_Header_t)) continue;
            RFE_Header_t hdr{};
            std::memcpy(&hdr, buf, sizeof(hdr));
            if (static_cast<size_t>(n) - sizeof(hdr) < hdr.payload_len) continue;
            const uint8_t* pl = buf + sizeof(hdr);
            if (hdr.pkt_type == PKT_TYPE_RAW_NAV_FRAME && hdr.payload_len == sizeof(l1if_raw_nav_frame_t)) {
                l1if_raw_nav_frame_t raw{};
                std::memcpy(&raw, pl, sizeof(raw));
                eph_bank.ingest_raw_nav(raw);
            } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS && hdr.payload_len == sizeof(l1if_sync_obs_t)) {
                std::memcpy(&last_obs, pl, sizeof(last_obs));
                has_obs = true;
            }
        }

        if (has_obs && base_arp.valid && base_ep.valid &&
            std::fabs(base_ep.tow_sec - last_solved_tow) > 1e-3) {
            const double dt = std::fabs(EphemerisMath::wrap_week_crossover(last_obs.rx_tow_sec - base_ep.tow_sec));
            if (dt <= 0.05) {
                const auto robs = sync_obs_to_rover_obs(last_obs);
                const auto svs  = RtkSolver::compute_sat_states(last_obs.rx_tow_sec, eph_bank.snapshot(), base_arp, robs);
                const RtkSolution sol = solver.process_epoch(last_obs.rx_tow_sec, robs, base_ep, base_arp, svs);
                last_solved_tow = base_ep.tow_sec;
                const l1if_rtk_pvt_t pkt = make_rtk_pvt_packet(sol, base_arp.station_id, base_ep.tow_sec);
                send_rtk_udp(tx_fd, tx_addr, pkt, udp_seq);
                write_rtk_bin_record(log_fp, pkt, log_seq);
                if (std::chrono::duration_cast<std::chrono::seconds>(now - last_print).count() >= 1) {
                    last_print = now;
                    const char* st = (sol.status == RtkStatus::FIXED) ? "FIXED" :
                                     (sol.status == RtkStatus::FLOAT) ? "FLOAT" : "NONE";
                    std::printf("[RTK] %s | SVs:%d Ref:%u Ratio:%.2f | ENU:(%+.2f,%+.2f,%+.2f)m Sig:%.3fm\n",
                                st, sol.num_common_sv, sol.ref_prn, sol.ratio,
                                sol.baseline_enu_m[0], sol.baseline_enu_m[1], sol.baseline_enu_m[2], pkt.sigma_3d_m);
                }
            }
        }
        usleep(20000);
    }

    if (log_fp) std::fclose(log_fp);
    close(rx_fd);
    close(tx_fd);
    return 0;
}
