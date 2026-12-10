#include "RtkSidecar.hpp"
#include "version.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace {
#ifdef MSG_NOSIGNAL
constexpr int kTcpSendFlags = MSG_NOSIGNAL;
#else
constexpr int kTcpSendFlags = 0;
#endif
constexpr int64_t kNavTcpStallMs  = 5000;
constexpr size_t  kNavMaxRxBufLen = 65536U;
} // namespace

void RtkNavTcpStream::disconnect() {
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
    rx_buf_.clear();
}

bool RtkNavTcpStream::connect_nav(const std::string& host, uint16_t port) {
    disconnect();
    addrinfo hints{}, *res = nullptr;
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    const std::string port_s = std::to_string(port);
    if (getaddrinfo(host.c_str(), port_s.c_str(), &hints, &res) != 0 || !res) return false;

    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        return false;
    }
    int keepalive = 1;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
#ifdef SO_NOSIGPIPE
    int nosigpipe = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe));
#endif
    struct timeval tv{2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
        close(fd);
        freeaddrinfo(res);
        return false;
    }
    freeaddrinfo(res);

    const char* cmd = "STREAM ON\n";
    const size_t cmd_len = std::strlen(cmd);
    size_t sent_tot = 0;
    while (sent_tot < cmd_len) {
        const ssize_t s = send(fd, cmd + sent_tot, cmd_len - sent_tot, kTcpSendFlags);
        if (s < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return false;
        }
        if (s == 0) {
            close(fd);
            return false;
        }
        sent_tot += static_cast<size_t>(s);
    }

    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    fd_ = fd;
    rx_buf_.clear();
    last_rx_time_ = std::chrono::steady_clock::now();
    return true;
}

size_t RtkNavTcpStream::poll(const FrameCallback& on_frame) {
    if (fd_ < 0) return 0;
    uint8_t rbuf[4096];
    bool got_bytes = false;
    while (true) {
        const ssize_t n = recv(fd_, rbuf, sizeof(rbuf), MSG_DONTWAIT);
        if (n > 0) {
            rx_buf_.insert(rx_buf_.end(), rbuf, rbuf + n);
            got_bytes = true;
            continue;
        }
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            disconnect();
            return 0;
        }
        disconnect();
        return 0;
    }

    const auto now = std::chrono::steady_clock::now();
    if (got_bytes) {
        last_rx_time_ = now;
    } else {
        const auto idle_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_rx_time_).count();
        if (idle_ms > kNavTcpStallMs) {
            disconnect();
            return 0;
        }
    }

    if (rx_buf_.size() > kNavMaxRxBufLen) {
        rx_buf_.erase(rx_buf_.begin(), rx_buf_.end() - 4096);
    }

    size_t frames = 0;
    while (rx_buf_.size() >= sizeof(RFE_Header_t) + 4U) {
        RFE_Header_t hdr{};
        std::memcpy(&hdr, rx_buf_.data(), sizeof(RFE_Header_t));
        if (hdr.pkt_type < 0x10U || hdr.pkt_type > 0x25U || hdr.payload_len > 1400U) {
            rx_buf_.erase(rx_buf_.begin());
            continue;
        }
        const size_t total_len = sizeof(RFE_Header_t) + hdr.payload_len + 4U;
        if (rx_buf_.size() < total_len) break;

        uint32_t rx_crc = 0;
        std::memcpy(&rx_crc, rx_buf_.data() + sizeof(RFE_Header_t) + hdr.payload_len, 4U);
        if (rx_crc != l1if_crc32q(rx_buf_.data(), sizeof(RFE_Header_t) + hdr.payload_len)) {
            rx_buf_.erase(rx_buf_.begin());
            continue;
        }
        if (on_frame) on_frame(hdr, rx_buf_.data() + sizeof(RFE_Header_t));
        rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + static_cast<ptrdiff_t>(total_len));
        ++frames;
    }
    return frames;
}

int open_rtk_udp_rx(uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
#ifdef SO_REUSEPORT
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &yes, sizeof(yes));
#endif
    const int flags = fcntl(fd, F_GETFL, 0);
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

int open_rtk_udp_tx(const std::string& dest_ip, uint16_t port, void* out_sockaddr_in) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int bcast = 1;
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &bcast, sizeof(bcast));
    auto* addr = static_cast<sockaddr_in*>(out_sockaddr_in);
    std::memset(addr, 0, sizeof(*addr));
    addr->sin_family = AF_INET;
    addr->sin_port   = htons(port);
    if (inet_pton(AF_INET, dest_ip.c_str(), &addr->sin_addr) != 1) {
        close(fd);
        return -1;
    }
    return fd;
}

void send_rtk_udp_frame(int fd, const void* dst_sockaddr_in, const void* lo_sockaddr_in,
                        const l1if_rtk_pvt_t& pkt, uint32_t& seq) {
    uint8_t frame[sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t)]{};
    RFE_Header_t hdr{};
    hdr.pkt_type    = PKT_TYPE_RTK_PVT;
    hdr.fs_rate     = 16368000U;
    hdr.unix_time   = static_cast<uint32_t>(std::time(nullptr));
    hdr.seq_num     = seq++;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "rtkd:%.8s", CURRENT_HASH);
    hdr.payload_len = static_cast<uint16_t>(sizeof(l1if_rtk_pvt_t));
    std::memcpy(frame, &hdr, sizeof(hdr));
    std::memcpy(frame + sizeof(hdr), &pkt, sizeof(pkt));
    (void)sendto(fd, frame, sizeof(frame), 0,
                 static_cast<const sockaddr*>(dst_sockaddr_in), sizeof(sockaddr_in));
    if (lo_sockaddr_in) {
        (void)sendto(fd, frame, sizeof(frame), 0,
                     static_cast<const sockaddr*>(lo_sockaddr_in), sizeof(sockaddr_in));
    }
}
