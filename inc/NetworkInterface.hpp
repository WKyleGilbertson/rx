#pragma once

#include <string>
#include <vector>
#include <cstdint>
#include <functional>
#include "l1if_hal.h"
#include "l1ifutil.h"
#include "l1if_proto.h"
#include "tracking_ipc.h"
#include "PvtSolver.hpp"

class NetworkInterface {
public:
    static constexpr uint16_t PORT_C2_CMD   = L1IF_PORT_C2_CMD;
    static constexpr uint16_t PORT_PVT_JSON = L1IF_PORT_PVT_NI;
    static constexpr uint16_t PORT_RAW_SNAP = L1IF_PORT_RAW_SNAP;
    static constexpr uint16_t PORT_MI_OBS   = L1IF_PORT_MI_OBS;

    NetworkInterface();
    ~NetworkInterface();

    // UDP Broadcast & C2 Listener
    void load_device_tag();
    bool init_udp_broadcast(int port = PORT_PVT_JSON);
    bool init_c2_listener(uint16_t port = PORT_C2_CMD);

    // Outbound Telemetry (NI: 16368, MI Raw: 16369, MI Obs/UI: 16370)
    void broadcast_pvt(const PvtSolution& pvt, int latest_gps_week);
    void broadcast_raw_snapshot(const TrackingEpochSnapshot& snap);
    void broadcast_pvt_bin(const l1if_nav_pvt_bin_t& pvt, uint64_t epoch_ms);
    void broadcast_sensor_status(const l1if_sensor_status_t& st, uint64_t epoch_ms);
    void broadcast_sync_obs(const l1if_sync_obs_t& obs, uint64_t epoch_ms);
    void broadcast_ui_channels(const l1if_ui_channels_t& ui, uint64_t epoch_ms);
    void broadcast_sky_map(const l1if_sky_map_t& sky, uint64_t epoch_ms);
    void broadcast_debug_msg(const l1if_debug_msg_t& dbg, uint64_t epoch_ms);
    void broadcast_raw_nav_frame(const l1if_raw_nav_frame_t& frame, uint64_t epoch_ms);

    void set_raw_stream_enabled(bool en) { raw_stream_enabled_ = en; }
    bool is_raw_stream_enabled() const { return raw_stream_enabled_; }
    bool toggle_raw_stream() { raw_stream_enabled_ = !raw_stream_enabled_; return raw_stream_enabled_; }

    const char* dev_tag() const { return dev_tag_; }

    int poll_c2_commands(int spc_fd,
                         ipc_queue_t* cmd_queue,
                         std::function<std::string(const std::string&)> ascii_cmd_cb,
                         std::function<void(const std::string&)> ui_log_cb);

    // NTRIP v1 TCP Client (implemented in src/NtripClient.cpp)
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
    void broadcast_framed_packet(uint16_t port, uint8_t pkt_type,
                                 uint64_t epoch_ms, uint32_t& seq_counter,
                                 const void* payload, uint16_t payload_len);

    struct C2TcpClient {
        int fd = -1;
        bool streaming = false;
        std::string rx_buf;
    };

    int udp_fd_     = -1;
    int c2_fd_      = -1;
    int c2_tcp_fd_  = -1;
    std::vector<C2TcpClient> c2_clients_;
    uint16_t pvt_port_ = PORT_PVT_JSON;
    bool raw_stream_enabled_ = false;
    uint32_t raw_seq_num_ = 0;
    uint32_t pvt_seq_num_ = 0;
    uint32_t mi_seq_num_  = 0;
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
