#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

#include "GuiStyle.hpp"
#include "RxshLink.hpp"
#include "l1if_proto.h"

struct GuiLogEntry {
    uint8_t level = L1IF_DBG_LEVEL_INFO;
    std::string time_str;
    std::string text;
};

struct RxshGuiState {
    static constexpr size_t kMaxLogEntries = 256U;
    static constexpr int64_t kStaleMs = 3000;
    static constexpr int64_t kRtkStaleMs = 5000;
    static constexpr int64_t kLedPulseMs = 250;

    // Telemetry snapshots (0x12, 0x13, 0x14, 0x15, 0x17)
    l1if_nav_pvt_bin_t pvt{};
    bool has_pvt = false;
    bool pvt_fresh = false;
    std::chrono::steady_clock::time_point last_pvt_rx{};

    l1if_sensor_status_t status{};
    bool has_status = false;
    std::chrono::steady_clock::time_point last_status_rx{};

    l1if_sync_obs_t sync_obs{};
    bool has_sync_obs = false;
    std::chrono::steady_clock::time_point last_sync_obs_rx{};

    l1if_ui_channels_t ui_chans{};
    bool has_ui_chans = false;
    std::chrono::steady_clock::time_point last_ui_chans_rx{};

    l1if_sky_map_t sky_map{};
    bool has_sky_map = false;
    std::chrono::steady_clock::time_point last_sky_map_rx{};

    l1if_rtk_pvt_t rtk_pvt{};
    bool has_rtk_pvt = false;
    bool rtk_fresh = false;
    std::string rtkd_git_ci;
    std::chrono::steady_clock::time_point last_rtk_rx{};

    // Derived metrics
    uint32_t gps_week = 0;
    float tdop = 0.0f;
    bool has_tdop = false;
    std::string dev_tag;

    // Debug Msg 0x18 + local event ring buffer
    std::deque<GuiLogEntry> log_ring;
    bool log_auto_scroll = true;
    bool log_drawer_open = true;

    // Link TX/RX pulse timestamps & counters
    std::chrono::steady_clock::time_point last_tx_time{};
    std::chrono::steady_clock::time_point last_rx_time{};
    uint64_t rx_pkt_count = 0;
    uint64_t tx_cmd_count = 0;

    // Control & session state
    uint8_t active_waas_mode = 1; // 0=OFF, 1=BETA0, 2=BETA1, 3=BETA2, 4=BETA3
    uint8_t search_ms = 2;
    bool record_enabled = false;
    bool raw_stream_on = false;
    GuiTheme theme = GuiTheme::DARK;
    GuiScaleState scale{};
    int active_tab = 0; // 0=Monitor, 1=Channels, 2=Skyplot

    std::string target_host = "127.0.0.1";
    char host_input[128] = "127.0.0.1";
    bool explicit_host = false;
    std::string record_dir = "logs";

    // On-demand 0x23 REQ_QUERY UDP sender state
    int req_udp_fd = -1;
    std::string req_resolved_host;
    sockaddr_in req_addr{};
    bool req_resolved = false;
    uint32_t req_seq = 0;
    std::chrono::steady_clock::time_point last_sky_query_tx{};

    void init_defaults();
    void shutdown_req_socket();
    void push_log(uint8_t level, const std::string& msg);
    void apply_frame(const RFE_Header_t& hdr, const uint8_t* payload, RxshLink& link);
    void update_staleness(std::chrono::steady_clock::time_point now);
    bool send_req_query(uint8_t req_pkt_type);
    void send_c2_logged(RxshLink& link, const std::string& cmd);

    bool is_prn_in_fix(uint8_t prn) const;
    bool find_sv_az_el(uint8_t prn, float& az_deg, float& el_deg) const;

    bool is_rx_active(std::chrono::steady_clock::time_point now) const {
        return last_rx_time.time_since_epoch().count() > 0 &&
               std::chrono::duration_cast<std::chrono::milliseconds>(now - last_rx_time).count() < kLedPulseMs;
    }
    bool is_tx_active(std::chrono::steady_clock::time_point now) const {
        return last_tx_time.time_since_epoch().count() > 0 &&
               std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tx_time).count() < kLedPulseMs;
    }
    bool is_link_connected(std::chrono::steady_clock::time_point now) const {
        return last_rx_time.time_since_epoch().count() > 0 &&
               std::chrono::duration_cast<std::chrono::milliseconds>(now - last_rx_time).count() < kStaleMs;
    }
};

// Shared helper utilities (implemented in src/GuiState.cpp)
const char* gui_nav_state_str(uint8_t nav_state);
const char* gui_start_mode_str(uint8_t start_mode);
const char* gui_waas_mode_str(uint8_t waas_mode);
bool gui_gps_to_utc(uint32_t gps_week, double tow_sec,
                    char* date_buf, size_t date_len,
                    char* time_buf, size_t time_len);

// Tab & drawer renderers
void render_gui_monitor_tab(const RxshGuiState& st);
void render_gui_channels_tab(const RxshGuiState& st);
void render_gui_skyplot_tab(RxshGuiState& st);
void render_gui_sys_log_drawer(RxshGuiState& st);
