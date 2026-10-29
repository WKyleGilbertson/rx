#include "NetworkInterface.hpp"
#include <arpa/inet.h>
#include <netdb.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <cstdio>

NetworkInterface::NetworkInterface() {
    memset(&broadcast_addr_, 0, sizeof(broadcast_addr_));
    rx_buf_.reserve(4096);
}

NetworkInterface::~NetworkInterface() {
    if (udp_fd_ >= 0) close(udp_fd_);
    if (ntrip_fd_ >= 0) close(ntrip_fd_);
}

bool NetworkInterface::init_udp_broadcast(int port) {
    udp_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd_ < 0) return false;

    int broadcast_enable = 1;
    setsockopt(udp_fd_, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    int flags = fcntl(udp_fd_, F_GETFL, 0);
    fcntl(udp_fd_, F_SETFL, flags | O_NONBLOCK);

    broadcast_addr_.sin_family = AF_INET;
    broadcast_addr_.sin_port = htons(port);
    broadcast_addr_.sin_addr.s_addr = inet_addr("255.255.255.255");
    return true;
}

void NetworkInterface::broadcast_pvt(const PvtSolution& pvt, int latest_gps_week) {
    if (udp_fd_ < 0 || !pvt.valid) return;

    char buf[512];
    int len = snprintf(buf, sizeof(buf),
        "{\"week\":%d,\"tow\":%.3f,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,"
        "\"vn\":%.3f,\"ve\":%.3f,\"vu\":%.3f,\"clk_bias\":%.3f,\"drift_ppb\":%.1f,"
        "\"sats\":%d,\"rtcm_pkts\":%u,\"last_rtcm\":%u}",
        latest_gps_week, pvt.rx_tow_sec, pvt.lat_deg, pvt.lon_deg, pvt.alt_m,
        pvt.v_north_mps, pvt.v_east_mps, pvt.v_up_mps,
        pvt.clock_bias_m, pvt.clock_drift_ppb, pvt.num_sats,
        rtcm_frames_ok_, last_rtcm_type_);

    sendto(udp_fd_, buf, len, 0, (struct sockaddr*)&broadcast_addr_, sizeof(broadcast_addr_));
}

std::string NetworkInterface::base64_encode(const std::string& in) {
    static const char* b64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    int val = 0, valb = -6;
    for (uint8_t c : in) {
        val = (val << 8) + c;
        valb += 8;
        while (valb >= 0) {
            out.push_back(b64[(val >> valb) & 0x3F]);
            valb -= 6;
        }
    }
    if (valb > -6) out.push_back(b64[((val << 8) >> (valb + 8)) & 0x3F]);
    while (out.size() % 4) out.push_back('=');
    return out;
}

bool NetworkInterface::connect_ntrip(const std::string& host, int port,
                                     const std::string& mountpoint,
                                     const std::string& username,
                                     const std::string& password) {
    if (ntrip_fd_ >= 0) {
        close(ntrip_fd_);
        ntrip_fd_ = -1;
    }
    ntrip_header_done_ = false;
    header_buf_.clear();
    rx_buf_.clear();

    struct hostent* he = gethostbyname(host.c_str());
    if (!he) {
        fprintf(stderr, "[NTRIP] Failed to resolve host: %s\n", host.c_str());
        return false;
    }

    ntrip_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (ntrip_fd_ < 0) return false;

    struct sockaddr_in srv{};
    srv.sin_family = AF_INET;
    srv.sin_port = htons(port);
    memcpy(&srv.sin_addr, he->h_addr_list[0], he->h_length);

    struct timeval tv;
    tv.tv_sec = 3;
    tv.tv_usec = 0;
    setsockopt(ntrip_fd_, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));
    setsockopt(ntrip_fd_, SOL_SOCKET, SO_SNDTIMEO, (const char*)&tv, sizeof(tv));

    if (connect(ntrip_fd_, (struct sockaddr*)&srv, sizeof(srv)) < 0) {
        fprintf(stderr, "[NTRIP] TCP connect failed to %s:%d\n", host.c_str(), port);
        close(ntrip_fd_);
        ntrip_fd_ = -1;
        return false;
    }

    std::string auth = base64_encode(username + ":" + password);
    char req[512];
    int len = snprintf(req, sizeof(req),
        "GET /%s HTTP/1.0\r\n"
        "User-Agent: NTRIP L1IFCape/1.0\r\n"
        "Authorization: Basic %s\r\n\r\n",
        mountpoint.c_str(), auth.c_str());

    send(ntrip_fd_, req, len, 0);

    int flags = fcntl(ntrip_fd_, F_GETFL, 0);
    fcntl(ntrip_fd_, F_SETFL, flags | O_NONBLOCK);

    return true;
}

uint32_t NetworkInterface::crc24q(const uint8_t* data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= ((uint32_t)data[i]) << 16;
        for (int b = 0; b < 8; ++b) {
            crc <<= 1;
            if (crc & 0x1000000) crc ^= 0x1864CFB;
        }
    }
    return crc & 0xFFFFFF;
}

int NetworkInterface::poll_ntrip(std::vector<uint16_t>& new_msg_types) {
    new_msg_types.clear();
    if (ntrip_fd_ < 0) return 0;

    uint8_t tmp[1024];
    ssize_t n = recv(ntrip_fd_, tmp, sizeof(tmp), 0);
    if (n <= 0) return 0;

    size_t offset = 0;
    if (!ntrip_header_done_) {
        header_buf_.append((const char*)tmp, n);
        size_t pos = header_buf_.find("\r\n\r\n");
        if (pos == std::string::npos) {
            // If headers are getting too big and no delimiter yet, print it for debugging
            if (header_buf_.size() > 512) {
                fprintf(stderr, "[NTRIP Header Response]: %s\n", header_buf_.c_str());
            }
            return 0;
        }
        ntrip_header_done_ = true;
        
        // Print the HTTP/ICY response line to stderr/debug log
        std::string first_line = header_buf_.substr(0, header_buf_.find("\r\n"));
        fprintf(stderr, "[NTRIP Status]: %s\n", first_line.c_str());

        size_t offset = pos + 4;
        if (offset < header_buf_.size()) {
            rx_buf_.insert(rx_buf_.end(), header_buf_.begin() + offset, header_buf_.end());
        }
        header_buf_.clear();
    } else {
        rx_buf_.insert(rx_buf_.end(), tmp, tmp + n);
    }

    // Parse RTCMv3 frames: [0xD3] [6-bit res + 10-bit len] [payload...] [24-bit CRC24Q]
    size_t i = 0;
    while (i + 6 <= rx_buf_.size()) {
        if (rx_buf_[i] != 0xD3) {
            i++;
            continue;
        }
        uint16_t payload_len = ((rx_buf_[i + 1] & 0x03) << 8) | rx_buf_[i + 2];
        size_t total_len = 3 + payload_len + 3;
        if (i + total_len > rx_buf_.size()) break; // Wait for remaining bytes

        uint32_t calc_crc = crc24q(&rx_buf_[i], 3 + payload_len);
        uint32_t rx_crc   = ((uint32_t)rx_buf_[i + 3 + payload_len] << 16) |
                            ((uint32_t)rx_buf_[i + 4 + payload_len] << 8)  |
                             (uint32_t)rx_buf_[i + 5 + payload_len];

        if (calc_crc == rx_crc && payload_len >= 2) {
            uint16_t msg_type = (rx_buf_[i + 3] << 4) | (rx_buf_[i + 4] >> 4);
            last_rtcm_type_ = msg_type;
            rtcm_frames_ok_++;
            new_msg_types.push_back(msg_type);
            i += total_len;
        } else {
            i++; // False 0xD3 sync byte, step forward
        }
    }

    if (i > 0) {
        rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + i);
    }
    return (int)new_msg_types.size();
}