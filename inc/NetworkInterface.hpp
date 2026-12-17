#pragma once

#include <string>
#include <vector>
#include <cstdint>
#include <functional>
#include "network_interface_c.h"
#include "PvtSolver.hpp"

class NetworkInterface {
public:
    static constexpr uint16_t PORT_C2_CMD   = L1IF_PORT_C2_CMD;
    static constexpr uint16_t PORT_PVT_JSON = L1IF_PORT_PVT_NI;
    static constexpr uint16_t PORT_RAW_SNAP = L1IF_PORT_RAW_SNAP;
    static constexpr uint16_t PORT_MI_OBS   = L1IF_PORT_MI_OBS;

    NetworkInterface();
    ~NetworkInterface();

    void load_device_tag();
    bool init_udp_broadcast(int port = PORT_PVT_JSON);
    bool init_c2_listener(uint16_t port = PORT_C2_CMD);

    void broadcast_pvt(const PvtSolution& pvt, int latest_gps_week);
    void broadcast_raw_snapshot(const TrackingEpochSnapshot& snap);
    void broadcast_pvt_bin(const l1if_nav_pvt_bin_t& pvt, uint64_t epoch_ms);
    void broadcast_sensor_status(const l1if_sensor_status_t& st, uint64_t epoch_ms);
    void broadcast_sync_obs(const l1if_sync_obs_t& obs, uint64_t epoch_ms);
    void broadcast_ui_channels(const l1if_ui_channels_t& ui, uint64_t epoch_ms);
    void broadcast_sky_map(const l1if_sky_map_t& sky, uint64_t epoch_ms);
    void broadcast_debug_msg(const l1if_debug_msg_t& dbg, uint64_t epoch_ms);
    void broadcast_raw_nav_frame(const l1if_raw_nav_frame_t& frame, uint64_t epoch_ms);

    void set_raw_stream_enabled(bool en) { c_net_.raw_stream_enabled = en; }
    bool is_raw_stream_enabled() const { return c_net_.raw_stream_enabled; }
    bool toggle_raw_stream() {
        c_net_.raw_stream_enabled = !c_net_.raw_stream_enabled;
        return c_net_.raw_stream_enabled;
    }

    const char* dev_tag() const { return c_net_.dev_tag; }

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
    l1if_c_net_if_t c_net_{};

    int ntrip_fd_ = -1;
    bool ntrip_header_done_ = false;
    std::string header_buf_;
    std::vector<uint8_t> rx_buf_;
    uint32_t rtcm_frames_ok_ = 0;
    uint16_t last_rtcm_type_ = 0;

    static uint32_t crc24q(const uint8_t* data, size_t len);
    static std::string base64_encode(const std::string& in);
};
