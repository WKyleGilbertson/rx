#include "RxshLink.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
constexpr int64_t kRtkTcpConnectTimeoutMs = 3000;
constexpr size_t  kRtkTcpMaxRxBufLen      = 8192U;
} // namespace

uint16_t RxshLink::ni_bound_port() const {
    if (ni_fd_ < 0) return 0U;
    sockaddr_in bound{};
    socklen_t blen = sizeof(bound);
    if (getsockname(ni_fd_, reinterpret_cast<sockaddr*>(&bound), &blen) != 0) return 0U;
    return ntohs(bound.sin_port);
}

bool RxshLink::has_fresh_rtk_pvt() const {
    if (!has_rtk_pvt_) return false;
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - last_rtk_rx_time_).count() <= kRtkStaleMs;
}

bool RxshLink::get_fresh_rtk_pvt(l1if_rtk_pvt_t& out) const {
    if (!has_fresh_rtk_pvt()) return false;
    out = last_rtk_pvt_;
    return true;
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
    has_rtk_pvt_ = true;
    last_rtk_seq_ = hdr.seq_num;
    last_rtk_rx_time_ = now;
    const size_t n = strnlen(hdr.dev_tag, sizeof(hdr.dev_tag));
    if (n > 5U && std::strncmp(hdr.dev_tag, "rtkd:", 5) == 0) {
        last_rtkd_git_ci_.assign(hdr.dev_tag + 5, n - 5U);
    }
    return true;
}

void RxshLink::reset_rtk_tcp_backoff() {
    rtk_tcp_backoff_ms_ = rtk_tcp_backoff_init_ms_;
    rtk_tcp_next_try_   = std::chrono::steady_clock::now();
    rtk_tcp_got_frame_  = false;
}

void RxshLink::drop_rtk_tcp(bool reset_backoff) {
    if (rtk_tcp_fd_ >= 0) {
        close(rtk_tcp_fd_);
        rtk_tcp_fd_ = -1;
    }
    rtk_tcp_connecting_ = false;
    rtk_tcp_got_frame_  = false;
    rtk_tcp_rx_.clear();
    const auto now = std::chrono::steady_clock::now();
    if (reset_backoff) {
        rtk_tcp_backoff_ms_ = rtk_tcp_backoff_init_ms_;
        rtk_tcp_next_try_   = now;
    } else {
        rtk_tcp_next_try_   = now + std::chrono::milliseconds(rtk_tcp_backoff_ms_);
        rtk_tcp_backoff_ms_ = std::min<int64_t>(rtk_tcp_backoff_ms_ * 2, rtk_tcp_backoff_max_ms_);
    }
}

void RxshLink::start_rtk_tcp() {
    if (!explicit_host_ || rtk_tcp_port_ == 0U || rtk_tcp_fd_ >= 0) return;
    if (!c2_resolved_) c2_resolved_ = resolve_ipv4_host(target_host_, L1IF_PORT_C2_CMD, c2_addr_);
    if (!c2_resolved_) {
        drop_rtk_tcp(false);
        return;
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        drop_rtk_tcp(false);
        return;
    }
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
#ifdef SO_NOSIGPIPE
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#endif

    sockaddr_in addr = c2_addr_;
    addr.sin_port = htons(rtk_tcp_port_);
    const int rc = connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc == 0) {
        rtk_tcp_fd_ = fd;
        rtk_tcp_connecting_ = false;
        rtk_tcp_got_frame_ = false;
        rtk_tcp_rx_.clear();
        return;
    }
    if (errno == EINPROGRESS) {
        rtk_tcp_fd_ = fd;
        rtk_tcp_connecting_ = true;
        rtk_tcp_got_frame_ = false;
        rtk_tcp_connect_start_ = std::chrono::steady_clock::now();
        return;
    }
    close(fd);
    drop_rtk_tcp(false);
}

void RxshLink::poll_rtk_tcp(const FrameCallback& on_frame) {
    const auto now = std::chrono::steady_clock::now();
    if (rtk_tcp_fd_ < 0) {
        if (explicit_host_ && rtk_tcp_port_ > 0U && now >= rtk_tcp_next_try_) start_rtk_tcp();
        if (rtk_tcp_fd_ < 0) return;
    }

    if (rtk_tcp_connecting_) {
        pollfd pfd{};
        pfd.fd     = rtk_tcp_fd_;
        pfd.events = POLLOUT;
        const int prc = ::poll(&pfd, 1, 0);
        if (prc > 0 && (pfd.revents & (POLLOUT | POLLERR | POLLHUP)) != 0) {
            int so_err = 0;
            socklen_t slen = sizeof(so_err);
            if (getsockopt(rtk_tcp_fd_, SOL_SOCKET, SO_ERROR, &so_err, &slen) == 0 &&
                so_err == 0 && (pfd.revents & POLLERR) == 0) {
                rtk_tcp_connecting_ = false;
                rtk_tcp_rx_.clear();
            } else {
                drop_rtk_tcp(false);
                return;
            }
        } else if (prc < 0 && errno != EINTR) {
            drop_rtk_tcp(false);
            return;
        } else {
            const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - rtk_tcp_connect_start_).count();
            if (elapsed_ms >= kRtkTcpConnectTimeoutMs) drop_rtk_tcp(false);
            return;
        }
    }

    uint8_t rbuf[2048];
    while (true) {
        const ssize_t n = recv(rtk_tcp_fd_, rbuf, sizeof(rbuf), MSG_DONTWAIT);
        if (n > 0) {
            rtk_tcp_rx_.insert(rtk_tcp_rx_.end(), rbuf, rbuf + n);
            continue;
        }
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            drop_rtk_tcp(false);
            return;
        }
        drop_rtk_tcp(false);
        return;
    }

    if (rtk_tcp_rx_.size() > kRtkTcpMaxRxBufLen) {
        rtk_tcp_rx_.erase(rtk_tcp_rx_.begin(), rtk_tcp_rx_.end() - 1024);
    }

    while (rtk_tcp_rx_.size() >= sizeof(RFE_Header_t) + 4U) {
        RFE_Header_t hdr{};
        std::memcpy(&hdr, rtk_tcp_rx_.data(), sizeof(RFE_Header_t));
        if (hdr.pkt_type != PKT_TYPE_RTK_PVT || hdr.payload_len != sizeof(l1if_rtk_pvt_t)) {
            rtk_tcp_rx_.erase(rtk_tcp_rx_.begin());
            continue;
        }
        const size_t total_len = sizeof(RFE_Header_t) + hdr.payload_len + 4U;
        if (rtk_tcp_rx_.size() < total_len) break;

        uint32_t rx_crc = 0;
        std::memcpy(&rx_crc, rtk_tcp_rx_.data() + sizeof(RFE_Header_t) + hdr.payload_len, 4U);
        if (rx_crc != l1if_crc32q(rtk_tcp_rx_.data(), sizeof(RFE_Header_t) + hdr.payload_len)) {
            rtk_tcp_rx_.erase(rtk_tcp_rx_.begin());
            continue;
        }
        rtk_tcp_got_frame_ = true;
        rtk_tcp_backoff_ms_ = rtk_tcp_backoff_init_ms_;
        const uint8_t* pl = rtk_tcp_rx_.data() + sizeof(RFE_Header_t);
        if (ingest_rtk_frame(hdr, pl)) {
            record_packet(rtk_tcp_rx_.data(), sizeof(RFE_Header_t) + hdr.payload_len);
            if (on_frame) on_frame(rtk_tcp_rx_.data(), hdr, pl);
        }
        rtk_tcp_rx_.erase(rtk_tcp_rx_.begin(),
                          rtk_tcp_rx_.begin() + static_cast<ptrdiff_t>(total_len));
    }
}
