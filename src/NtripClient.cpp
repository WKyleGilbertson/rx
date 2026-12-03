#include "NetworkInterface.hpp"
#include <cstdio>
#include <cstdlib>
#include <fstream>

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

void NetworkInterface::disconnect_ntrip() {
    hal_net_close(ntrip_fd_);
    ntrip_fd_ = -1;
    ntrip_header_done_ = false;
    header_buf_.clear();
    rx_buf_.clear();
}

bool NetworkInterface::load_and_connect_ntrip(const std::string& conf_path, std::string& out_status) {
    disconnect_ntrip();
    std::ifstream fp(conf_path);
    if (!fp.is_open()) {
        out_status = "[*] NTRIP disabled (no " + conf_path + ")";
        return false;
    }

    bool enabled = false;
    std::string host = "rtk2go.com", mountpoint = "bldr_SparkFun1", user = "", password = "none";
    int port = 2101;

    auto trim = [](std::string s) {
        while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) s.erase(s.begin());
        while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) s.pop_back();
        return s;
    };

    std::string line;
    while (std::getline(fp, line)) {
        auto hash_pos = line.find('#');
        if (hash_pos != std::string::npos) line = line.substr(0, hash_pos);
        auto eq_pos = line.find('=');
        if (eq_pos == std::string::npos) continue;
        std::string k = trim(line.substr(0, eq_pos));
        std::string v = trim(line.substr(eq_pos + 1));
        if (k == "enabled")         enabled = (v == "true" || v == "1" || v == "yes");
        else if (k == "host")       host = v;
        else if (k == "port")       port = std::atoi(v.c_str());
        else if (k == "mountpoint") mountpoint = v;
        else if (k == "user")       user = v;
        else if (k == "password")   password = v;
    }

    if (!enabled) {
        out_status = "[*] RTK/NTRIP Partition: DISABLED in " + conf_path + " (Pure DO-229E Mode)";
        return false;
    }

    if (connect_ntrip(host, port, mountpoint, user, password)) {
        out_status = "[+] RTK/NTRIP Partition connected: " + host + ":" + std::to_string(port) + "/" + mountpoint;
        return true;
    }
    out_status = "[-] RTK/NTRIP connection failed: " + host + "/" + mountpoint;
    return false;
}

bool NetworkInterface::connect_ntrip(const std::string& host, int port,
                                     const std::string& mountpoint,
                                     const std::string& username,
                                     const std::string& password) {
    hal_net_close(ntrip_fd_);
    ntrip_fd_ = -1;
    ntrip_header_done_ = false;
    header_buf_.clear();
    rx_buf_.clear();

    ntrip_fd_ = hal_net_tcp_connect(host.c_str(), (uint16_t)port, 3);
    if (ntrip_fd_ < 0) {
        std::fprintf(stderr, "[NTRIP] TCP connect failed to %s:%d\n", host.c_str(), port);
        return false;
    }

    std::string auth = base64_encode(username + ":" + password);
    char req[512];
    int len = std::snprintf(req, sizeof(req),
        "GET /%s HTTP/1.0\r\n"
        "User-Agent: NTRIP L1IFCape/1.0\r\n"
        "Authorization: Basic %s\r\n\r\n",
        mountpoint.c_str(), auth.c_str());

    hal_net_tcp_send(ntrip_fd_, req, (size_t)len);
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
    ssize_t n = hal_net_tcp_recv(ntrip_fd_, tmp, sizeof(tmp));
    if (n <= 0) return 0;

    if (!ntrip_header_done_) {
        header_buf_.append((const char*)tmp, (size_t)n);
        size_t pos = header_buf_.find("\r\n\r\n");
        if (pos == std::string::npos) {
            if (header_buf_.size() > 512) {
                std::fprintf(stderr, "[NTRIP Header Response]: %s\n", header_buf_.c_str());
            }
            return 0;
        }
        ntrip_header_done_ = true;

        std::string first_line = header_buf_.substr(0, header_buf_.find("\r\n"));
        std::fprintf(stderr, "[NTRIP Status]: %s\n", first_line.c_str());

        size_t offset = pos + 4;
        if (offset < header_buf_.size()) {
            rx_buf_.insert(rx_buf_.end(), header_buf_.begin() + offset, header_buf_.end());
        }
        header_buf_.clear();
    } else {
        rx_buf_.insert(rx_buf_.end(), tmp, tmp + n);
    }

    size_t i = 0;
    while (i + 6 <= rx_buf_.size()) {
        if (rx_buf_[i] != 0xD3) {
            i++;
            continue;
        }
        uint16_t payload_len = ((rx_buf_[i + 1] & 0x03) << 8) | rx_buf_[i + 2];
        size_t total_len = 3 + payload_len + 3;
        if (i + total_len > rx_buf_.size()) break;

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
            i++;
        }
    }

    if (i > 0) {
        rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + i);
    }
    return (int)new_msg_types.size();
}
