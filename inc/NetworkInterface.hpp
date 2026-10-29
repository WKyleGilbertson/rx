#pragma once

#include <string>
#include <vector>
#include <cstdint>
#include <sys/socket.h>
#include <netinet/in.h>
#include "PvtSolver.hpp"

class NetworkInterface {
public:
    NetworkInterface();
    ~NetworkInterface();

    // UDP Broadcast (Port 16368)
    bool init_udp_broadcast(int port);
    void broadcast_pvt(const PvtSolution& pvt, int latest_gps_week);

    // NTRIP v1 TCP Client (e.g., rtk2go.com:2101)
    bool connect_ntrip(const std::string& host, int port,
                   const std::string& mountpoint,
                   const std::string& username,
                   const std::string& password);
    int poll_ntrip(std::vector<uint16_t>& new_msg_types);

    uint32_t get_rtcm_frame_count() const { return rtcm_frames_ok_; }
    uint16_t get_last_rtcm_type() const { return last_rtcm_type_; }

private:
    int udp_fd_ = -1;
    struct sockaddr_in broadcast_addr_;

    int ntrip_fd_ = -1;
    bool ntrip_header_done_ = false;
    std::string header_buf_;
    std::vector<uint8_t> rx_buf_;
    uint32_t rtcm_frames_ok_ = 0;
    uint16_t last_rtcm_type_ = 0;

    static uint32_t crc24q(const uint8_t* data, size_t len);
    static std::string base64_encode(const std::string& in);
};