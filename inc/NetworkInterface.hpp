#pragma once

#include <string>
#include <vector>
#include <cstdint>
#include <functional>
#include "l1if_hal.h"
#include "l1ifutil.h"
#include "tracking_ipc.h"
#include "PvtSolver.hpp"

class NetworkInterface {
public:
    static constexpr uint16_t PORT_C2_CMD   = 16367;
    static constexpr uint16_t PORT_PVT_JSON = 16368;
    static constexpr uint16_t PORT_RAW_SNAP = 16369;

    NetworkInterface();
    ~NetworkInterface();

    // UDP Broadcast (Port 16368 for 5 Hz JSON, Port 16369 for 1 kHz RFE_Header_t + TrackingEpochSnapshot)
    bool init_udp_broadcast(int port = PORT_PVT_JSON);
    bool init_c2_listener(uint16_t port = PORT_C2_CMD);

    void broadcast_pvt(const PvtSolution& pvt, int latest_gps_week);
    void broadcast_raw_snapshot(const TrackingEpochSnapshot& snap);

    void set_raw_stream_enabled(bool en) { raw_stream_enabled_ = en; }
    bool is_raw_stream_enabled() const { return raw_stream_enabled_; }
    bool toggle_raw_stream() { raw_stream_enabled_ = !raw_stream_enabled_; return raw_stream_enabled_; }

    // Polls inbound UDP port 16367 for RFE_Header_t binary packets (0x20 ChannelControlCommand,
    // 0x21 channel_nco_update_t, 0x22 ASCII) or raw ASCII C2 commands.
    int poll_c2_commands(int spc_fd,
                         ipc_queue_t* cmd_queue,
                         std::function<void(const std::string&)> ascii_cmd_cb,
                         std::function<void(const std::string&)> ui_log_cb);

    // NTRIP v1 TCP Client (via l1if_hal)
    bool load_and_connect_ntrip(const std::string& conf_path, std::string& out_status);
    void disconnect_ntrip();
    bool is_ntrip_connected() const { return ntrip_fd_ >= 0; }
    bool connect_ntrip(const std::string& host, int port,
                       const std::string& mountpoint,
                       const std::string& username,
                       const std::string& password);
    int poll_ntrip(std::vector<uint16_t>& new_msg_types);

    uint32_t get_rtcm_frame_count() const { return rtcm_frames_ok_; }
    uint16_t get_last_rtcm_type() const { return last_rtcm_type_; }

private:
    int udp_fd_ = -1;
    int c2_fd_  = -1;
    uint16_t pvt_port_ = PORT_PVT_JSON;
    bool raw_stream_enabled_ = false;
    uint32_t raw_seq_num_ = 0;
    uint32_t pvt_seq_num_ = 0;
    char dev_tag_[16] = {0};

    int ntrip_fd_ = -1;
    bool ntrip_header_done_ = false;
    std::string header_buf_;
    std::vector<uint8_t> rx_buf_;
    uint32_t rtcm_frames_ok_ = 0;
    uint16_t last_rtcm_type_ = 0;

    static uint32_t crc24q(const uint8_t* data, size_t len);
    static std::string base64_encode(const std::string& in);
};
