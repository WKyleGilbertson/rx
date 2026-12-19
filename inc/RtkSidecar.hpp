#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "Ephemeris.h"
#include "NavDecoder.h"
#include "RtcmDecoder.hpp"
#include "RtkSolver.hpp"
#include "RtkTcpPublisher.hpp"
#include "l1if_proto.h"

struct RtkNtripConfig {
    bool        enabled    = false;
    std::string host       = "rtk2go.com";
    int         port       = 2101;
    std::string mountpoint = "bldr_SparkFun1";
    std::string user;
    std::string password   = "none";
};

bool load_ntrip_conf(const std::string& path, RtkNtripConfig& out);

class RtkNtripStream {
public:
    RtkNtripStream() = default;
    ~RtkNtripStream() { disconnect(); }

    RtkNtripStream(const RtkNtripStream&) = delete;
    RtkNtripStream& operator=(const RtkNtripStream&) = delete;

    bool connect_caster(const RtkNtripConfig& cfg);
    void disconnect();
    bool is_connected() const { return fd_ >= 0; }
    size_t poll(RtcmDecoder& dec);

private:
    static std::string base64_encode(const std::string& in);
    bool consume_header(RtcmDecoder& dec, size_t& frames);

    int         fd_          = -1;
    bool        header_done_ = false;
    std::string header_buf_;
};

class RtkNavTcpStream {
public:
    using FrameCallback = std::function<void(const RFE_Header_t&, const uint8_t*)>;

    RtkNavTcpStream() = default;
    ~RtkNavTcpStream() { disconnect(); }

    RtkNavTcpStream(const RtkNavTcpStream&) = delete;
    RtkNavTcpStream& operator=(const RtkNavTcpStream&) = delete;

    bool connect_nav(const std::string& host, uint16_t port = L1IF_PORT_C2_CMD);
    void disconnect();
    bool is_connected() const { return fd_ >= 0; }
    size_t poll(const FrameCallback& on_frame);

private:
    int                                   fd_ = -1;
    std::vector<uint8_t>                  rx_buf_;
    std::chrono::steady_clock::time_point last_rx_time_{};
};

class RtkEphemerisBank {
public:
    RtkEphemerisBank();

    void ingest_raw_nav(const l1if_raw_nav_frame_t& raw);
    std::vector<Ephemeris> snapshot() const;
    size_t valid_count() const;
    IonoParams iono_params() const;

private:
    std::array<std::unique_ptr<NavDecoder>, 33> decoders_;
};

std::vector<RtkRoverObs> sync_obs_to_rover_obs(const l1if_sync_obs_t& obs);
l1if_rtk_pvt_t make_rtk_pvt_packet(const RtkSolution& sol, uint16_t base_stid, double base_tow_sec);
void write_rtk_bin_record(FILE* fp, const l1if_rtk_pvt_t& pkt, uint32_t& seq_num);
int open_rtk_udp_rx(uint16_t port);
int open_rtk_udp_tx(const std::string& dest_ip, uint16_t port, void* out_sockaddr_in);
void send_rtk_udp_frame(int fd, const void* dst_sockaddr_in, const void* lo_sockaddr_in,
                        const l1if_rtk_pvt_t& pkt, uint32_t& seq,
                        RtkTcpPublisher* tcp_pub = nullptr);
int run_rtk_replay(const std::string& nav_bin_path, const std::string& rtcm_path,
                   const std::string& log_path);
void print_rtk_epoch_diag(const l1if_sync_obs_t& obs, const RtcmEpoch& base_ep,
                          const std::vector<RtkSatState>& sat_states,
                          const RtkSolver& solver, const RtkSolution& sol,
                          size_t eph_count, bool aligned, bool has_arp);
void print_rtk_diag_status(bool has_arp, bool has_ep, size_t eph_count, const RtcmDecoderStats& st);
