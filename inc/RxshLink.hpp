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

    void set_rtk_tcp_port(uint16_t port) { rtk_tcp_port_ = port; }
    void set_udp_rx_ports(uint16_t ni_port, uint16_t mi_port) { ni_port_ = ni_port; mi_port_ = mi_port; }
    void set_rtk_tcp_backoff_ms(int64_t init_ms, int64_t max_ms) {
        rtk_tcp_backoff_init_ms_ = init_ms; rtk_tcp_backoff_max_ms_ = max_ms; rtk_tcp_backoff_ms_ = init_ms;
    }

    static constexpr int64_t kRtkStaleMs = 5000;
    static bool is_active_channel_state(const std::string& state_str);

    bool is_resolved() const { return c2_resolved_; }
    const std::string& target_host() const { return target_host_; }
    uint16_t ni_bound_port() const;
    bool is_rtk_tcp_connected() const { return rtk_tcp_fd_ >= 0 && !rtk_tcp_connecting_; }
    bool is_rtk_tcp_connecting() const { return rtk_tcp_fd_ >= 0 && rtk_tcp_connecting_; }
    int64_t rtk_tcp_backoff_ms() const { return rtk_tcp_backoff_ms_; }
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
    void reset_rtk_tcp_backoff();
    void drop_rtk_tcp(bool reset_backoff);
    void start_rtk_tcp();
    void poll_udp_socket(int fd, const FrameCallback& on_frame);
    void poll_c2_tcp(const FrameCallback& on_frame);
    void poll_rtk_tcp(const FrameCallback& on_frame);
    void open_recorder(const std::string& rev_tag);
    void record_packet(const uint8_t* frame, size_t frame_len);
    bool ingest_rtk_frame(const RFE_Header_t& hdr, const uint8_t* payload);

    uint16_t ni_port_ = L1IF_PORT_PVT_NI;
    uint16_t mi_port_ = L1IF_PORT_MI_OBS;
    uint16_t rtk_tcp_port_ = L1IF_PORT_RTK_TCP;
    int ni_fd_ = -1;
    int mi_fd_ = -1;
    int tx_fd_ = -1;
    int c2_tcp_fd_ = -1;
    int rtk_tcp_fd_ = -1;
    bool rtk_tcp_connecting_ = false;
    bool rtk_tcp_got_frame_ = false;
    int64_t rtk_tcp_backoff_init_ms_ = 2000;
    int64_t rtk_tcp_backoff_max_ms_ = 30000;
    int64_t rtk_tcp_backoff_ms_ = 2000;
    std::vector<uint8_t> rtk_tcp_rx_;
    std::chrono::steady_clock::time_point rtk_tcp_connect_start_{};
    std::chrono::steady_clock::time_point rtk_tcp_next_try_{};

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
