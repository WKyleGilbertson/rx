#include "RtkTcpPublisher.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
#ifdef MSG_NOSIGNAL
constexpr int kTcpSendFlags = MSG_NOSIGNAL | MSG_DONTWAIT;
#else
constexpr int kTcpSendFlags = MSG_DONTWAIT;
#endif
} // namespace

bool RtkTcpPublisher::start(uint16_t port) {
    stop();
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;

    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(port);
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        listen(fd, static_cast<int>(kMaxClients)) < 0) {
        close(fd);
        return false;
    }

    sockaddr_in bound{};
    socklen_t blen = sizeof(bound);
    if (getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &blen) == 0) {
        bound_port_ = ntohs(bound.sin_port);
    } else {
        bound_port_ = port;
    }
    listen_fd_ = fd;
    return true;
}

void RtkTcpPublisher::stop() {
    for (size_t i = 0U; i < client_count_; ++i) {
        if (clients_[i] >= 0) {
            close(clients_[i]);
            clients_[i] = -1;
        }
    }
    client_count_ = 0U;
    if (listen_fd_ >= 0) {
        close(listen_fd_);
        listen_fd_ = -1;
    }
    bound_port_ = 0U;
}

void RtkTcpPublisher::remove_client(size_t idx) {
    if (idx >= client_count_) return;
    if (clients_[idx] >= 0) close(clients_[idx]);
    for (size_t i = idx + 1U; i < client_count_; ++i) {
        clients_[i - 1U] = clients_[i];
    }
    clients_[--client_count_] = -1;
}

void RtkTcpPublisher::poll() {
    if (listen_fd_ < 0) return;

    size_t i = 0U;
    while (i < client_count_) {
        uint8_t discard[64];
        bool dead = false;
        while (true) {
            const ssize_t n = recv(clients_[i], discard, sizeof(discard), MSG_DONTWAIT);
            if (n > 0) continue;
            if (n == 0) { dead = true; break; }
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            dead = true;
            break;
        }
        if (dead) remove_client(i);
        else ++i;
    }

    while (true) {
        const int cfd = accept(listen_fd_, nullptr, nullptr);
        if (cfd < 0) {
            if (errno == EINTR) continue;
            break;
        }
        const int flags = fcntl(cfd, F_GETFL, 0);
        if (flags >= 0) fcntl(cfd, F_SETFL, flags | O_NONBLOCK);
        int yes = 1;
        setsockopt(cfd, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
#ifdef SO_NOSIGPIPE
        setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#endif
        if (client_count_ >= kMaxClients) remove_client(0U);
        clients_[client_count_++] = cfd;
    }
}

bool RtkTcpPublisher::send_all_nonblock(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0U;
    while (sent < len) {
        const ssize_t n = send(fd, data + sent, len - sent, kTcpSendFlags);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

size_t RtkTcpPublisher::publish_frame(const uint8_t* frame, size_t len) {
    if (listen_fd_ < 0 || !frame || len == 0U) return 0U;
    poll();
    size_t sent_clients = 0U;
    size_t i = 0U;
    while (i < client_count_) {
        if (send_all_nonblock(clients_[i], frame, len)) {
            ++sent_clients;
            ++i;
        } else {
            remove_client(i);
        }
    }
    return sent_clients;
}

size_t RtkTcpPublisher::build_framed_rtk_pvt(const l1if_rtk_pvt_t& pkt, uint32_t seq,
                                             const char* git_hash,
                                             uint8_t out_frame[kFramedRtkPvtSize]) {
    RFE_Header_t hdr{};
    hdr.pkt_type    = PKT_TYPE_RTK_PVT;
    hdr.fs_rate     = 16368000U;
    hdr.unix_time   = static_cast<uint32_t>(std::time(nullptr));
    hdr.seq_num     = seq;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "rtkd:%.8s", git_hash ? git_hash : "unknown");
    hdr.payload_len = static_cast<uint16_t>(sizeof(l1if_rtk_pvt_t));
    std::memcpy(out_frame, &hdr, sizeof(hdr));
    std::memcpy(out_frame + sizeof(hdr), &pkt, sizeof(pkt));
    const size_t body_len = sizeof(hdr) + sizeof(pkt);
    const uint32_t crc = l1if_crc32q(out_frame, body_len);
    std::memcpy(out_frame + body_len, &crc, sizeof(crc));
    return kFramedRtkPvtSize;
}
