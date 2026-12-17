#include "NetworkInterface.hpp"
#include <algorithm>
#include <cstring>

namespace {

struct C2BridgeCtx {
    ipc_queue_t* cmd_queue;
    const std::function<std::string(const std::string&)>* ascii_cb;
    const std::function<void(const std::string&)>* ui_log_cb;
};

void bridge_ch_ctrl(const ChannelControlCommand* cmd, void* vctx) {
    auto* ctx = static_cast<C2BridgeCtx*>(vctx);
    if (ctx && ctx->cmd_queue && cmd) ipc_queue_send(ctx->cmd_queue, cmd, 0);
}

size_t bridge_ascii_cmd(const char* cmd, char* reply_buf, size_t reply_cap, void* vctx) {
    auto* ctx = static_cast<C2BridgeCtx*>(vctx);
    std::string reply = (ctx && ctx->ascii_cb && *ctx->ascii_cb)
                            ? (*ctx->ascii_cb)(std::string(cmd))
                            : std::string("ERR no handler");
    size_t n = std::min(reply.size(), (reply_cap > 0U) ? (reply_cap - 1U) : 0U);
    if (reply_buf && reply_cap > 0U) {
        std::memcpy(reply_buf, reply.data(), n);
        reply_buf[n] = '\0';
    }
    return n;
}

void bridge_ui_log(const char* msg, void* vctx) {
    auto* ctx = static_cast<C2BridgeCtx*>(vctx);
    if (ctx && ctx->ui_log_cb && *ctx->ui_log_cb && msg) (*ctx->ui_log_cb)(std::string(msg));
}

} // namespace

NetworkInterface::NetworkInterface() {
    rx_buf_.reserve(4096);
    l1if_c_net_init(&c_net_);
}

NetworkInterface::~NetworkInterface() {
    l1if_c_net_destroy(&c_net_);
    hal_net_close(ntrip_fd_);
}

void NetworkInterface::load_device_tag() {
    l1if_c_net_load_device_tag(&c_net_);
}

bool NetworkInterface::init_udp_broadcast(int port) {
    return l1if_c_net_init_udp_broadcast(&c_net_, static_cast<uint16_t>(port));
}

bool NetworkInterface::init_c2_listener(uint16_t port) {
    return l1if_c_net_init_c2_listener(&c_net_, port);
}

void NetworkInterface::broadcast_pvt(const PvtSolution& pvt, int latest_gps_week) {
    if (!pvt.valid) return;
    l1if_c_net_broadcast_pvt_json(
        &c_net_, latest_gps_week, pvt.rx_tow_sec, pvt.lat_deg, pvt.lon_deg, pvt.alt_m,
        pvt.v_north_mps, pvt.v_east_mps, pvt.v_up_mps, pvt.clock_bias_m, pvt.clock_drift_ppb,
        pvt.num_sats, rtcm_frames_ok_, last_rtcm_type_);
}

void NetworkInterface::broadcast_raw_snapshot(const TrackingEpochSnapshot& snap) {
    l1if_c_net_broadcast_raw_snapshot(
        &c_net_, &snap, static_cast<uint16_t>(sizeof(snap)), snap.epoch_counter_ms);
}

void NetworkInterface::broadcast_pvt_bin(const l1if_nav_pvt_bin_t& pvt, uint64_t epoch_ms) {
    l1if_c_net_broadcast_pvt_bin(&c_net_, &pvt, epoch_ms);
}

void NetworkInterface::broadcast_sensor_status(const l1if_sensor_status_t& st, uint64_t epoch_ms) {
    l1if_c_net_broadcast_sensor_status(&c_net_, &st, epoch_ms);
}

void NetworkInterface::broadcast_sync_obs(const l1if_sync_obs_t& obs, uint64_t epoch_ms) {
    l1if_c_net_broadcast_sync_obs(&c_net_, &obs, epoch_ms);
}

void NetworkInterface::broadcast_ui_channels(const l1if_ui_channels_t& ui, uint64_t epoch_ms) {
    l1if_c_net_broadcast_ui_channels(&c_net_, &ui, epoch_ms);
}

void NetworkInterface::broadcast_sky_map(const l1if_sky_map_t& sky, uint64_t epoch_ms) {
    l1if_c_net_broadcast_sky_map(&c_net_, &sky, epoch_ms);
}

void NetworkInterface::broadcast_debug_msg(const l1if_debug_msg_t& dbg, uint64_t epoch_ms) {
    l1if_c_net_broadcast_debug_msg(&c_net_, &dbg, epoch_ms);
}

void NetworkInterface::broadcast_raw_nav_frame(const l1if_raw_nav_frame_t& frame, uint64_t epoch_ms) {
    l1if_c_net_broadcast_raw_nav_frame(&c_net_, &frame, epoch_ms);
}

int NetworkInterface::poll_c2_commands(int spc_fd,
                                       ipc_queue_t* cmd_queue,
                                       std::function<std::string(const std::string&)> ascii_cmd_cb,
                                       std::function<void(const std::string&)> ui_log_cb) {
    C2BridgeCtx ctx{cmd_queue, &ascii_cmd_cb, &ui_log_cb};
    return l1if_c_net_poll_c2(&c_net_, spc_fd, bridge_ch_ctrl, bridge_ascii_cmd, bridge_ui_log, &ctx);
}
