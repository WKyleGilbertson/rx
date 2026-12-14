#pragma once
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <netinet/in.h>
#include <string>
#include <vector>

#include "l1if_proto.h"

class RxshLink {
public:
    using LogCallback = std::function<void(const std::string&)>;
    using FrameCallback = std::function<void(const uint8_t* frame_buf,
                                             const RFE_Header_t& hdr,
                                             const uint8_t* payload)>;

    RxshLink() = default;
    ~RxshLink();

    RxshLink(const RxshLink&) = delete;
    RxshLink& operator=(const RxshLink&) = delete;

    bool init(const std::string& target_host,
              bool explicit_host,
              bool record_enabled,
              const std::string& record_dir,
              LogCallback log_cb);
    void shutdown();

    void poll(const FrameCallback& on_frame, uint32_t idle_ticks);
    void send_c2(const std::string& cmd);

    void toggle_recording();
    void notify_revision(const char* sw_git_ci, size_t max_len);
    void close_recorder();

    static constexpr int64_t kRtkStaleMs = 5000;
    static bool is_active_channel_state(const std::string& state_str);

    bool is_resolved() const { return c2_resolved_; }
    const std::string& target_host() const { return target_host_; }
    bool has_fresh_rtk_pvt() const;
    bool get_fresh_rtk_pvt(l1if_rtk_pvt_t& out) const;
    const l1if_rtk_pvt_t& last_rtk_pvt() const { return last_rtk_pvt_; }
    const std::string& last_rtkd_git_ci() const { return last_rtkd_git_ci_; }

private:
    static int open_udp_rx_socket(uint16_t port);
    static bool resolve_ipv4_host(const std::string& host, uint16_t port, sockaddr_in& out_addr);

    void log(const std::string& msg);
    bool ensure_c2_tcp();
    void drop_c2_tcp(const char* reason);
    void poll_udp_socket(int fd, const FrameCallback& on_frame);
    void poll_c2_tcp(const FrameCallback& on_frame);
    void open_recorder(const std::string& rev_tag);
    void record_packet(const uint8_t* frame, size_t frame_len);
    bool ingest_rtk_frame(const RFE_Header_t& hdr, const uint8_t* payload);

    int ni_fd_ = -1;
    int mi_fd_ = -1;
    int tx_fd_ = -1;
    int c2_tcp_fd_ = -1;

    std::string target_host_ = "127.0.0.1";
    bool explicit_host_ = false;
    sockaddr_in c2_addr_{};
    bool c2_resolved_ = false;

    std::vector<uint8_t> c2_tcp_rx_;
    bool tcp_streaming_ = false;
    std::chrono::steady_clock::time_point last_tcp_rx_time_{};

    bool record_enabled_ = false;
    std::string record_dir_ = "logs";
    FILE* rec_fp_ = nullptr;
    std::string rec_rev_tag_;
    std::string rec_path_;
    uint32_t rec_pkts_ = 0;

    l1if_rtk_pvt_t last_rtk_pvt_{};
    bool has_rtk_pvt_ = false;
    uint32_t last_rtk_seq_ = 0;
    std::string last_rtkd_git_ci_;
    std::chrono::steady_clock::time_point last_rtk_rx_time_{};

    LogCallback log_cb_;
};
