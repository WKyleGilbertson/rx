#include "NetworkInterface.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>

NetworkInterface::NetworkInterface() {
    rx_buf_.reserve(4096);
    std::snprintf(dev_tag_, sizeof(dev_tag_), "L1IF-BEAGLEV-01");
}

void NetworkInterface::load_device_tag() {
    char sn[16] = {0};
    if (hal_eeprom_read_serial(sn)) {
        std::memcpy(dev_tag_, sn, sizeof(dev_tag_));
    }
}

NetworkInterface::~NetworkInterface() {
    for (auto& c : c2_clients_) hal_net_close(c.fd);
    c2_clients_.clear();
    hal_net_close(c2_tcp_fd_);
    hal_net_close(udp_fd_);
    hal_net_close(c2_fd_);
    hal_net_close(ntrip_fd_);
}

bool NetworkInterface::init_udp_broadcast(int port) {
    load_device_tag();
    pvt_port_ = (uint16_t)port;
    udp_fd_   = hal_net_udp_open_broadcast();
    return (udp_fd_ >= 0);
}

bool NetworkInterface::init_c2_listener(uint16_t port) {
    c2_tcp_fd_ = hal_net_tcp_open_listener(port);
    c2_fd_     = hal_net_udp_open_listener(port);
    return (c2_tcp_fd_ >= 0 || c2_fd_ >= 0);
}

void NetworkInterface::broadcast_framed_packet(uint16_t port, uint8_t pkt_type,
                                               uint64_t epoch_ms, uint32_t& seq_counter,
                                               const void* payload, uint16_t payload_len)
{
    if (udp_fd_ < 0 || !payload || payload_len == 0) return;
    if (sizeof(RFE_Header_t) + payload_len > 1472U) return;

    uint8_t buf[1472];
    RFE_Header_t hdr{};
    hdr.pkt_type    = pkt_type;
    hdr.fs_rate     = (uint32_t)L1IF_SCLK_HZ;
    hdr.unix_time   = (uint32_t)std::time(nullptr);
    hdr.sample_tick = (uint32_t)((epoch_ms % 1000ULL) * (uint64_t)L1IF_SAMPLES_PER_MS);
    hdr.seq_num     = seq_counter++;
    std::memcpy(hdr.dev_tag, dev_tag_, 16);
    hdr.payload_len = payload_len;

    std::memcpy(buf, &hdr, sizeof(RFE_Header_t));
    std::memcpy(buf + sizeof(RFE_Header_t), payload, payload_len);
    const size_t frame_len = sizeof(RFE_Header_t) + payload_len;
    hal_net_udp_broadcast(udp_fd_, port, buf, frame_len);

    if (pkt_type != PKT_TYPE_TRK_SNAP && !c2_clients_.empty() && frame_len + 4U <= sizeof(buf)) {
        uint32_t crc = l1if_crc32q(buf, frame_len);
        std::memcpy(buf + frame_len, &crc, sizeof(crc));
        for (const auto& c : c2_clients_) {
            if (c.streaming && c.fd >= 0) {
                hal_net_tcp_send(c.fd, buf, frame_len + 4U);
            }
        }
    }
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
    broadcast_framed_packet(PORT_RAW_SNAP, PKT_TYPE_TRK_SNAP, snap.epoch_counter_ms,
                            raw_seq_num_, &snap, (uint16_t)sizeof(snap));
}

void NetworkInterface::broadcast_pvt_bin(const l1if_nav_pvt_bin_t& pvt, uint64_t epoch_ms) {
    broadcast_framed_packet(pvt_port_, PKT_TYPE_NAV_PVT_BIN, epoch_ms,
                            pvt_seq_num_, &pvt, (uint16_t)sizeof(pvt));
}

void NetworkInterface::broadcast_sensor_status(const l1if_sensor_status_t& st, uint64_t epoch_ms) {
    broadcast_framed_packet(pvt_port_, PKT_TYPE_SENSOR_STATUS, epoch_ms,
                            pvt_seq_num_, &st, (uint16_t)sizeof(st));
}

void NetworkInterface::broadcast_sync_obs(const l1if_sync_obs_t& obs, uint64_t epoch_ms) {
    broadcast_framed_packet(PORT_MI_OBS, PKT_TYPE_SYNC_OBS, epoch_ms,
                            mi_seq_num_, &obs, (uint16_t)sizeof(obs));
}

void NetworkInterface::broadcast_ui_channels(const l1if_ui_channels_t& ui, uint64_t epoch_ms) {
    broadcast_framed_packet(PORT_MI_OBS, PKT_TYPE_UI_CHANNELS, epoch_ms,
                            mi_seq_num_, &ui, (uint16_t)sizeof(ui));
}

void NetworkInterface::broadcast_sky_map(const l1if_sky_map_t& sky, uint64_t epoch_ms) {
    broadcast_framed_packet(PORT_MI_OBS, PKT_TYPE_SKY_MAP, epoch_ms,
                            mi_seq_num_, &sky, (uint16_t)sizeof(sky));
}

void NetworkInterface::broadcast_debug_msg(const l1if_debug_msg_t& dbg, uint64_t epoch_ms) {
    broadcast_framed_packet(PORT_MI_OBS, PKT_TYPE_DEBUG_MSG, epoch_ms,
                            mi_seq_num_, &dbg, (uint16_t)sizeof(dbg));
}

void NetworkInterface::broadcast_raw_nav_frame(const l1if_raw_nav_frame_t& frame, uint64_t epoch_ms) {
    broadcast_framed_packet(PORT_MI_OBS, PKT_TYPE_RAW_NAV_FRAME, epoch_ms,
                            mi_seq_num_, &frame, (uint16_t)sizeof(frame));
}

int NetworkInterface::poll_c2_commands(int spc_fd,
                                       ipc_queue_t* cmd_queue,
                                       std::function<std::string(const std::string&)> ascii_cmd_cb,
                                       std::function<void(const std::string&)> ui_log_cb)
{
    int processed = 0;

    // 1. Accept & poll non-blocking TCP C2 clients (Port 16367)
    if (c2_tcp_fd_ >= 0) {
        int cfd = -1;
        while ((cfd = hal_net_tcp_accept(c2_tcp_fd_)) >= 0) {
            if (c2_clients_.size() >= 4U) {
                hal_net_close(c2_clients_.front().fd);
                c2_clients_.erase(c2_clients_.begin());
            }
            c2_clients_.push_back(C2TcpClient{cfd, false, {}});
        }

        for (auto it = c2_clients_.begin(); it != c2_clients_.end(); ) {
            char tbuf[512];
            bool dead = false;
            ssize_t rn = 0;
            while ((rn = hal_net_tcp_recv(it->fd, tbuf, sizeof(tbuf))) > 0) {
                it->rx_buf.append(tbuf, (size_t)rn);
                if (it->rx_buf.size() > 2048U) {
                    dead = true;
                    break;
                }
            }
            if (rn == 0 || (rn < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                dead = true;
            }

            size_t nl = std::string::npos;
            while (!dead && (nl = it->rx_buf.find('\n')) != std::string::npos) {
                std::string line = it->rx_buf.substr(0, nl);
                it->rx_buf.erase(0, nl + 1U);
                while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) {
                    line.pop_back();
                }
                if (line.empty()) continue;
                if (line == "STREAM ON") {
                    it->streaming = true;
                    processed++;
                    continue;
                }
                if (line == "STREAM OFF") {
                    it->streaming = false;
                    const char* ok = "OK STREAM OFF\n";
                    hal_net_tcp_send(it->fd, ok, std::strlen(ok));
                    processed++;
                    continue;
                }
                std::string reply = ascii_cmd_cb ? ascii_cmd_cb(line) : std::string("ERR no handler");
                if (it->streaming) {
                    l1if_debug_msg_t dbg{};
                    dbg.level = L1IF_DBG_LEVEL_EVENT;
                    size_t n = std::min(reply.size(), (size_t)(L1IF_DBG_MAX_TEXT - 1U));
                    std::memcpy(dbg.text, reply.data(), n);
                    dbg.text[n] = '\0';
                    dbg.text_len = (uint16_t)n;
                    uint8_t fbuf[sizeof(RFE_Header_t) + sizeof(l1if_debug_msg_t) + 4U];
                    RFE_Header_t hdr{};
                    hdr.pkt_type    = PKT_TYPE_DEBUG_MSG;
                    hdr.fs_rate     = (uint32_t)L1IF_SCLK_HZ;
                    hdr.unix_time   = (uint32_t)std::time(nullptr);
                    hdr.seq_num     = mi_seq_num_++;
                    std::memcpy(hdr.dev_tag, dev_tag_, 16);
                    hdr.payload_len = (uint16_t)sizeof(dbg);
                    std::memcpy(fbuf, &hdr, sizeof(hdr));
                    std::memcpy(fbuf + sizeof(hdr), &dbg, sizeof(dbg));
                    uint32_t crc = l1if_crc32q(fbuf, sizeof(hdr) + sizeof(dbg));
                    std::memcpy(fbuf + sizeof(hdr) + sizeof(dbg), &crc, sizeof(crc));
                    hal_net_tcp_send(it->fd, fbuf, sizeof(fbuf));
                } else {
                    reply.push_back('\n');
                    hal_net_tcp_send(it->fd, reply.data(), reply.size());
                }
                processed++;
            }

            if (dead) {
                hal_net_close(it->fd);
                it = c2_clients_.erase(it);
            } else {
                ++it;
            }
        }
    }

    if (c2_fd_ < 0) return processed;

    uint8_t buf[1024];
    ssize_t n = 0;

    while ((n = hal_net_udp_recv(c2_fd_, buf, sizeof(buf) - 1)) > 0) {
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
                if (cmd_queue) ipc_queue_send(cmd_queue, &cmd, 0);
                if (ui_log_cb) {
                    ui_log_cb("[C2] Remote CH_CTRL -> CH " + std::to_string(cmd.channel_idx) +
                              " PRN " + std::to_string(cmd.target_prn) +
                              (cmd.enable ? " EN" : " DIS"));
                }
                processed++;
                continue;
            }
            if (hdr.pkt_type == PKT_TYPE_CMD_NCO_UPD &&
                hdr.payload_len == sizeof(channel_nco_update_t) &&
                rem_bytes >= sizeof(channel_nco_update_t))
            {
                channel_nco_update_t upd;
                std::memcpy(&upd, payload, sizeof(channel_nco_update_t));
                if (spc_fd >= 0) hal_spc_update_nco(spc_fd, &upd);
                processed++;
                continue;
            }
            if (hdr.pkt_type == PKT_TYPE_CMD_ASCII && rem_bytes > 0) {
                std::string s((const char*)payload, std::min(rem_bytes, (size_t)hdr.payload_len));
                if (ascii_cmd_cb) ascii_cmd_cb(s);
                processed++;
                continue;
            }
            if (hdr.pkt_type == PKT_TYPE_REQ_QUERY &&
                hdr.payload_len == sizeof(l1if_req_query_t) &&
                rem_bytes >= sizeof(l1if_req_query_t))
            {
                l1if_req_query_t req;
                std::memcpy(&req, payload, sizeof(l1if_req_query_t));
                if (req.req_pkt_type == PKT_TYPE_SKY_MAP && ascii_cmd_cb) {
                    ascii_cmd_cb("SKYMAP");
                }
                processed++;
                continue;
            }
        }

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
