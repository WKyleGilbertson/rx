#include "RxshLink.hpp"

#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

namespace {
#ifdef MSG_NOSIGNAL
constexpr int kTcpSendFlags = MSG_NOSIGNAL;
#else
constexpr int kTcpSendFlags = 0;
#endif
} // namespace

RxshLink::~RxshLink() { shutdown(); }
void RxshLink::log(const std::string& msg) { if (log_cb_) log_cb_(msg); }

bool RxshLink::is_active_channel_state(const std::string& state_str) {
    size_t first = 0, last = state_str.size();
    while (first < last && std::isspace(static_cast<unsigned char>(state_str[first]))) ++first;
    while (last > first && std::isspace(static_cast<unsigned char>(state_str[last - 1]))) --last;
    return (first < last) && (state_str.compare(first, last - first, "IDLE") != 0);
}

int RxshLink::open_udp_rx_socket(uint16_t port) {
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
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) { close(fd); return -1; }
    return fd;
}

bool RxshLink::resolve_ipv4_host(const std::string& host, uint16_t port, sockaddr_in& out_addr) {
    addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) return false;
    std::memcpy(&out_addr, res->ai_addr, sizeof(sockaddr_in));
    out_addr.sin_port = htons(port);
    freeaddrinfo(res);
    return true;
}

bool RxshLink::init(const std::string& target_host, bool explicit_host,
                    bool record_enabled, const std::string& record_dir, LogCallback log_cb) {
    target_host_ = target_host; explicit_host_ = explicit_host;
    record_enabled_ = record_enabled; record_dir_ = record_dir; log_cb_ = std::move(log_cb);
    ni_fd_ = open_udp_rx_socket(L1IF_PORT_PVT_NI);
    mi_fd_ = open_udp_rx_socket(L1IF_PORT_MI_OBS);
    tx_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (ni_fd_ < 0 || mi_fd_ < 0 || tx_fd_ < 0) { shutdown(); return false; }
    c2_resolved_ = resolve_ipv4_host(target_host_, L1IF_PORT_C2_CMD, c2_addr_);
    last_tcp_rx_time_ = std::chrono::steady_clock::now();
    return true;
}

void RxshLink::shutdown() {
    close_recorder(); drop_c2_tcp(nullptr);
    if (ni_fd_ >= 0) { close(ni_fd_); ni_fd_ = -1; }
    if (mi_fd_ >= 0) { close(mi_fd_); mi_fd_ = -1; }
    if (tx_fd_ >= 0) { close(tx_fd_); tx_fd_ = -1; }
    has_rtk_pvt_ = false; last_rtk_seq_ = 0; last_rtkd_git_ci_.clear();
}

bool RxshLink::has_fresh_rtk_pvt() const {
    if (!has_rtk_pvt_) return false;
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - last_rtk_rx_time_).count() <= kRtkStaleMs;
}

bool RxshLink::get_fresh_rtk_pvt(l1if_rtk_pvt_t& out) const {
    if (!has_fresh_rtk_pvt()) return false;
    out = last_rtk_pvt_; return true;
}

bool RxshLink::ingest_rtk_frame(const RFE_Header_t& hdr, const uint8_t* payload) {
    if (hdr.pkt_type != PKT_TYPE_RTK_PVT) return true;
    if (hdr.payload_len != sizeof(l1if_rtk_pvt_t)) return false;
    const auto now = std::chrono::steady_clock::now();
    if (has_rtk_pvt_ && hdr.seq_num == last_rtk_seq_ &&
        std::memcmp(&last_rtk_pvt_, payload, sizeof(last_rtk_pvt_)) == 0 &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_rtk_rx_time_).count() < 500) {
        return false;
    }
    std::memcpy(&last_rtk_pvt_, payload, sizeof(last_rtk_pvt_));
    has_rtk_pvt_ = true; last_rtk_seq_ = hdr.seq_num; last_rtk_rx_time_ = now;
    const size_t n = strnlen(hdr.dev_tag, sizeof(hdr.dev_tag));
    if (n > 5U && std::strncmp(hdr.dev_tag, "rtkd:", 5) == 0) last_rtkd_git_ci_.assign(hdr.dev_tag + 5, n - 5U);
    return true;
}

void RxshLink::drop_c2_tcp(const char* reason) {
    if (c2_tcp_fd_ >= 0) { close(c2_tcp_fd_); c2_tcp_fd_ = -1; }
    tcp_streaming_ = false;
    if (reason) log(reason);
}

bool RxshLink::ensure_c2_tcp() {
    if (c2_tcp_fd_ >= 0) return true;
    if (!c2_resolved_) c2_resolved_ = resolve_ipv4_host(target_host_, L1IF_PORT_C2_CMD, c2_addr_);
    if (!c2_resolved_) return false;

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
    if (connect(fd, reinterpret_cast<const sockaddr*>(&c2_addr_), sizeof(c2_addr_)) < 0) { close(fd); return false; }
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    c2_tcp_fd_ = fd;
    c2_tcp_rx_.clear();
    last_tcp_rx_time_ = std::chrono::steady_clock::now();
    const char* init_cmds = "STREAM ON\nVERSION\n";
    send(c2_tcp_fd_, init_cmds, std::strlen(init_cmds), kTcpSendFlags);
    tcp_streaming_ = true;
    return true;
}

void RxshLink::send_c2(const std::string& cmd) {
    if (ensure_c2_tcp()) {
        std::string line = cmd + "\n";
        ssize_t sent = send(c2_tcp_fd_, line.data(), line.size(), kTcpSendFlags);
        if (sent == static_cast<ssize_t>(line.size())) {
            log("[C2/TCP -> " + target_host_ + "] " + cmd);
            return;
        }
        drop_c2_tcp(nullptr);
    }
    if (!c2_resolved_) c2_resolved_ = resolve_ipv4_host(target_host_, L1IF_PORT_C2_CMD, c2_addr_);
    if (!c2_resolved_) { log("[-] Unresolved C2 target: " + target_host_); return; }
    ssize_t sent = sendto(tx_fd_, cmd.data(), cmd.size(), 0,
                          reinterpret_cast<const sockaddr*>(&c2_addr_), sizeof(c2_addr_));
    if (sent > 0) log("[C2/UDP -> " + target_host_ + "] " + cmd);
}

void RxshLink::close_recorder() {
    if (rec_fp_) {
        std::fclose(rec_fp_);
        rec_fp_ = nullptr;
        log("[*] Stopped recording: " + rec_path_ + " (" + std::to_string(rec_pkts_) + " pkts)");
    }
}

void RxshLink::open_recorder(const std::string& rev_tag) {
    if (rec_fp_) { std::fclose(rec_fp_); rec_fp_ = nullptr; }
    mkdir(record_dir_.c_str(), 0775);
    std::time_t now = std::time(nullptr);
    std::tm tm_utc{};
    gmtime_r(&now, &tm_utc);
    char ts[32];
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm_utc);

    std::string safe_rev = rev_tag.empty() ? "unknown" : rev_tag;
    for (char& ch : safe_rev) {
        if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '-' && ch != '_') ch = '_';
    }
    rec_rev_tag_ = safe_rev;
    rec_path_ = record_dir_ + "/nav_" + safe_rev + "_" + std::string(ts) + ".bin";
    rec_fp_ = std::fopen(rec_path_.c_str(), "wb");
    rec_pkts_ = 0;
    if (rec_fp_) log("[+] Recording .bin -> " + rec_path_);
    else { log("[-] Failed to open record file: " + rec_path_); record_enabled_ = false; }
}

void RxshLink::record_packet(const uint8_t* frame, size_t frame_len) {
    if (!record_enabled_ || frame_len < sizeof(RFE_Header_t)) return;
    uint8_t pt = frame[0];
    if (pt == PKT_TYPE_UI_CHANNELS || pt == PKT_TYPE_SKY_MAP || pt == PKT_TYPE_PVT_JSON) return;
    if (!rec_fp_) { if (rec_rev_tag_.empty()) return; open_recorder(rec_rev_tag_); }
    if (!rec_fp_) return;
    uint32_t crc = l1if_crc32q(frame, frame_len);
    std::fwrite(frame, 1, frame_len, rec_fp_);
    std::fwrite(&crc, 1, sizeof(crc), rec_fp_);
    if ((++rec_pkts_ & 0x1FU) == 0U) std::fflush(rec_fp_);
}

void RxshLink::toggle_recording() {
    record_enabled_ = !record_enabled_;
    if (record_enabled_) { if (!rec_rev_tag_.empty()) open_recorder(rec_rev_tag_); send_c2("VERSION"); }
    else close_recorder();
}

void RxshLink::notify_revision(const char* sw_git_ci, size_t max_len) {
    std::string new_rev(sw_git_ci, strnlen(sw_git_ci, max_len));
    if (new_rev.size() > 8U) new_rev = new_rev.substr(0, 8U);
    if (!new_rev.empty() && new_rev != rec_rev_tag_) {
        rec_rev_tag_ = new_rev;
        if (record_enabled_) { open_recorder(rec_rev_tag_); send_c2("VERSION"); }
    }
}

void RxshLink::poll_udp_socket(int fd, const FrameCallback& on_frame) {
    uint8_t buf[1500];
    sockaddr_in src{};
    socklen_t slen = sizeof(src);
    ssize_t n = 0;
    while ((n = recvfrom(fd, buf, sizeof(buf), 0,
                         reinterpret_cast<sockaddr*>(&src), &slen)) > 0) {
        slen = sizeof(src);
        if (static_cast<size_t>(n) < sizeof(RFE_Header_t)) continue;
        RFE_Header_t hdr{};
        std::memcpy(&hdr, buf, sizeof(RFE_Header_t));
        if (static_cast<size_t>(n) - sizeof(RFE_Header_t) < hdr.payload_len) continue;
        if (!explicit_host_ && hdr.pkt_type != PKT_TYPE_RTK_PVT &&
            src.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
            char ip_buf[INET_ADDRSTRLEN]{};
            if (inet_ntop(AF_INET, &src.sin_addr, ip_buf, sizeof(ip_buf))) {
                target_host_ = ip_buf; c2_addr_ = src; c2_addr_.sin_port = htons(L1IF_PORT_C2_CMD);
                c2_resolved_ = true; explicit_host_ = true;
                log("[+] Auto-discovered l1ifnavd at " + target_host_);
            }
        }
        const uint8_t* pl = buf + sizeof(RFE_Header_t);
        if (!ingest_rtk_frame(hdr, pl)) continue;
        if (!tcp_streaming_ || hdr.pkt_type == PKT_TYPE_RTK_PVT) {
            record_packet(buf, sizeof(RFE_Header_t) + hdr.payload_len);
            if (on_frame) on_frame(buf, hdr, pl);
        }
    }
}

void RxshLink::poll_c2_tcp(const FrameCallback& on_frame) {
    if (c2_tcp_fd_ < 0) return;
    uint8_t rbuf[4096];
    ssize_t n = 0;
    bool got_bytes = false;
    while ((n = recv(c2_tcp_fd_, rbuf, sizeof(rbuf), MSG_DONTWAIT)) > 0) {
        c2_tcp_rx_.insert(c2_tcp_rx_.end(), rbuf, rbuf + n);
        got_bytes = true;
    }
    if (got_bytes) {
        last_tcp_rx_time_ = std::chrono::steady_clock::now();
    } else if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
        drop_c2_tcp("[-] TCP stream closed; reconnecting...");
        return;
    } else {
        auto idle_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - last_tcp_rx_time_).count();
        if (idle_ms > 5000) {
            drop_c2_tcp("[-] TCP stream stalled (>5s); reconnecting...");
            return;
        }
    }
    while (c2_tcp_rx_.size() >= sizeof(RFE_Header_t) + 4U) {
        RFE_Header_t hdr{};
        std::memcpy(&hdr, c2_tcp_rx_.data(), sizeof(RFE_Header_t));
        if (hdr.pkt_type < 0x10U || hdr.pkt_type > 0x25U || hdr.payload_len > 1400U) {
            c2_tcp_rx_.erase(c2_tcp_rx_.begin());
            continue;
        }
        const size_t total_len = sizeof(RFE_Header_t) + hdr.payload_len + 4U;
        if (c2_tcp_rx_.size() < total_len) break;
        uint32_t rx_crc = 0;
        std::memcpy(&rx_crc, c2_tcp_rx_.data() + sizeof(RFE_Header_t) + hdr.payload_len, 4U);
        if (rx_crc != l1if_crc32q(c2_tcp_rx_.data(), sizeof(RFE_Header_t) + hdr.payload_len)) {
            c2_tcp_rx_.erase(c2_tcp_rx_.begin());
            continue;
        }
        const uint8_t* pl = c2_tcp_rx_.data() + sizeof(RFE_Header_t);
        if (ingest_rtk_frame(hdr, pl)) {
            record_packet(c2_tcp_rx_.data(), sizeof(RFE_Header_t) + hdr.payload_len);
            if (on_frame) on_frame(c2_tcp_rx_.data(), hdr, pl);
        }
        c2_tcp_rx_.erase(c2_tcp_rx_.begin(), c2_tcp_rx_.begin() + static_cast<ptrdiff_t>(total_len));
    }
}

void RxshLink::poll(const FrameCallback& on_frame, uint32_t idle_ticks) {
    poll_udp_socket(ni_fd_, on_frame);
    poll_udp_socket(mi_fd_, on_frame);
    poll_c2_tcp(on_frame);
    if (c2_tcp_fd_ < 0 && c2_resolved_ && (idle_ticks % 50U == 0U)) ensure_c2_tcp();
}
