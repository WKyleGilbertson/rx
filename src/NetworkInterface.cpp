#include "NetworkInterface.hpp"
#include <cstring>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>

NetworkInterface::NetworkInterface() {
    rx_buf_.reserve(4096);
    if (!hal_eeprom_read_serial(dev_tag_)) {
        std::snprintf(dev_tag_, sizeof(dev_tag_), "L1IF-BEAGLEV-01");
    }
}

NetworkInterface::~NetworkInterface() {
    hal_net_close(udp_fd_);
    hal_net_close(c2_fd_);
    hal_net_close(ntrip_fd_);
}

bool NetworkInterface::init_udp_broadcast(int port) {
    pvt_port_ = (uint16_t)port;
    udp_fd_   = hal_net_udp_open_broadcast();
    return (udp_fd_ >= 0);
}

bool NetworkInterface::init_c2_listener(uint16_t port) {
    c2_fd_ = hal_net_udp_open_listener(port);
    return (c2_fd_ >= 0);
}

void NetworkInterface::broadcast_pvt(const PvtSolution& pvt, int latest_gps_week) {
    if (udp_fd_ < 0 || !pvt.valid) return;

    char buf[512];
    int len = std::snprintf(buf, sizeof(buf),
        "{\"week\":%d,\"tow\":%.3f,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,"
        "\"vn\":%.3f,\"ve\":%.3f,\"vu\":%.3f,\"clk_bias\":%.3f,\"drift_ppb\":%.1f,"
        "\"sats\":%d,\"rtcm_pkts\":%u,\"last_rtcm\":%u}",
        latest_gps_week, pvt.rx_tow_sec, pvt.lat_deg, pvt.lon_deg, pvt.alt_m,
        pvt.v_north_mps, pvt.v_east_mps, pvt.v_up_mps,
        pvt.clock_bias_m, pvt.clock_drift_ppb, pvt.num_sats,
        rtcm_frames_ok_, last_rtcm_type_);

    if (len > 0) {
        hal_net_udp_broadcast(udp_fd_, pvt_port_, buf, (size_t)len);
        pvt_seq_num_++;
    }
}

void NetworkInterface::broadcast_raw_snapshot(const TrackingEpochSnapshot& snap) {
    if (udp_fd_ < 0 || !raw_stream_enabled_) return;

    struct {
        RFE_Header_t hdr;
        TrackingEpochSnapshot payload;
    } __attribute__((packed)) pkt;

    pkt.hdr.pkt_type    = PKT_TYPE_TRK_SNAP;
    pkt.hdr.fs_rate     = (uint32_t)L1IF_SCLK_HZ;
    pkt.hdr.unix_time   = (uint32_t)std::time(nullptr);
    pkt.hdr.sample_tick = (uint32_t)((snap.epoch_counter_ms % 1000ULL) * (uint64_t)L1IF_SAMPLES_PER_MS);
    pkt.hdr.seq_num     = raw_seq_num_++;
    std::memcpy(pkt.hdr.dev_tag, dev_tag_, 16);
    pkt.hdr.payload_len = (uint16_t)sizeof(TrackingEpochSnapshot);
    pkt.payload         = snap;

    hal_net_udp_broadcast(udp_fd_, PORT_RAW_SNAP, &pkt, sizeof(pkt));
}

int NetworkInterface::poll_c2_commands(int spc_fd,
                                       ipc_queue_t* cmd_queue,
                                       std::function<void(const std::string&)> ascii_cmd_cb,
                                       std::function<void(const std::string&)> ui_log_cb)
{
    if (c2_fd_ < 0) return 0;

    int processed = 0;
    uint8_t buf[1024];
    ssize_t n = 0;

    while ((n = hal_net_udp_recv(c2_fd_, buf, sizeof(buf) - 1)) > 0) {
        // Check if packet carries a 35-byte RFE_Header_t prefix (0x20, 0x21, 0x22)
        if ((size_t)n >= sizeof(RFE_Header_t)) {
            RFE_Header_t hdr;
            std::memcpy(&hdr, buf, sizeof(RFE_Header_t));
            const uint8_t* payload = buf + sizeof(RFE_Header_t);
            size_t rem_bytes = (size_t)n - sizeof(RFE_Header_t);

            if (hdr.pkt_type == PKT_TYPE_CMD_CH_CTRL &&
                hdr.payload_len == sizeof(ChannelControlCommand) &&
                rem_bytes >= sizeof(ChannelControlCommand))
            {
                ChannelControlCommand cmd;
                std::memcpy(&cmd, payload, sizeof(ChannelControlCommand));
                if (cmd_queue) {
                    ipc_queue_send(cmd_queue, &cmd, 0);
                }
                if (ui_log_cb) {
                    ui_log_cb("[C2] Remote CH_CTRL -> CH " + std::to_string(cmd.channel_idx) +
                              " PRN " + std::to_string(cmd.target_prn) +
                              (cmd.enable ? " EN" : " DIS"));
                }
                processed++;
                continue;
            }
            else if (hdr.pkt_type == PKT_TYPE_CMD_NCO_UPD &&
                     hdr.payload_len == sizeof(channel_nco_update_t) &&
                     rem_bytes >= sizeof(channel_nco_update_t))
            {
                channel_nco_update_t upd;
                std::memcpy(&upd, payload, sizeof(channel_nco_update_t));
                if (spc_fd >= 0) {
                    hal_spc_update_nco(spc_fd, &upd);
                }
                processed++;
                continue;
            }
            else if (hdr.pkt_type == PKT_TYPE_CMD_ASCII && rem_bytes > 0) {
                std::string s((const char*)payload, std::min(rem_bytes, (size_t)hdr.payload_len));
                if (ascii_cmd_cb) ascii_cmd_cb(s);
                processed++;
                continue;
            }
        }

        // Fallback: Plain ASCII command datagram (e.g. via `nc -u <ip> 16367`)
        buf[n] = '\0';
        std::string cmd_str((const char*)buf);
        while (!cmd_str.empty() && (cmd_str.back() == '\r' || cmd_str.back() == '\n' || cmd_str.back() == ' ')) {
            cmd_str.pop_back();
        }
        if (!cmd_str.empty() && ascii_cmd_cb) {
            ascii_cmd_cb(cmd_str);
            processed++;
        }
    }
    return processed;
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
