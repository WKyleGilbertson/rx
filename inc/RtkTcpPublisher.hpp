#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "l1if_proto.h"

class RtkTcpPublisher {
public:
    static constexpr size_t kMaxClients = 4U;
    static constexpr size_t kFramedRtkPvtSize =
        sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t) + sizeof(uint32_t);

    RtkTcpPublisher() = default;
    ~RtkTcpPublisher() { stop(); }

    RtkTcpPublisher(const RtkTcpPublisher&) = delete;
    RtkTcpPublisher& operator=(const RtkTcpPublisher&) = delete;

    bool start(uint16_t port = L1IF_PORT_RTK_TCP);
    void stop();
    void poll();
    size_t publish_frame(const uint8_t* frame, size_t len);

    bool is_listening() const { return listen_fd_ >= 0; }
    uint16_t bound_port() const { return bound_port_; }
    size_t client_count() const { return client_count_; }

    static size_t build_framed_rtk_pvt(const l1if_rtk_pvt_t& pkt, uint32_t seq,
                                       const char* git_hash,
                                       uint8_t out_frame[kFramedRtkPvtSize]);

private:
    void remove_client(size_t idx);
    static bool send_all_nonblock(int fd, const uint8_t* data, size_t len);

    int listen_fd_ = -1;
    uint16_t bound_port_ = 0U;
    std::array<int, kMaxClients> clients_{-1, -1, -1, -1};
    size_t client_count_ = 0U;
};
