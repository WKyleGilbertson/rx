#ifndef L1IF_NETWORK_INTERFACE_C_H
#define L1IF_NETWORK_INTERFACE_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "l1if_hal.h"
#include "l1if_proto.h"
#include "l1ifutil.h"
#include "tracking_ipc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_NET_MAX_C2_CLIENTS 4U
#define L1IF_NET_C2_RX_CAP      2048U

typedef size_t (*l1if_c_ascii_cmd_fn)(const char *cmd, char *reply_buf, size_t reply_cap, void *ctx);
typedef void   (*l1if_c_ui_log_fn)(const char *msg, void *ctx);
typedef void   (*l1if_c_ch_ctrl_fn)(const struct ChannelControlCommand *cmd, void *ctx);

typedef struct {
    int fd;
    bool streaming;
    char rx_buf[L1IF_NET_C2_RX_CAP + 1U];
    size_t rx_len;
} l1if_c_c2_client_t;

typedef struct {
    int udp_fd;
    int c2_fd;
    int c2_tcp_fd;
    l1if_c_c2_client_t c2_clients[L1IF_NET_MAX_C2_CLIENTS];
    size_t c2_client_count;
    uint16_t pvt_port;
    bool raw_stream_enabled;
    uint32_t raw_seq_num;
    uint32_t pvt_seq_num;
    uint32_t mi_seq_num;
    char dev_tag[16];
} l1if_c_net_if_t;

void l1if_c_net_init(l1if_c_net_if_t *net);
void l1if_c_net_destroy(l1if_c_net_if_t *net);

void l1if_c_net_load_device_tag(l1if_c_net_if_t *net);
bool l1if_c_net_init_udp_broadcast(l1if_c_net_if_t *net, uint16_t port);
bool l1if_c_net_init_c2_listener(l1if_c_net_if_t *net, uint16_t port);

void l1if_c_net_broadcast_framed(l1if_c_net_if_t *net, uint16_t port, uint8_t pkt_type,
                                 uint64_t epoch_ms, uint32_t *seq_counter,
                                 const void *payload, uint16_t payload_len);

void l1if_c_net_broadcast_pvt_json(l1if_c_net_if_t *net, int latest_gps_week,
                                   double rx_tow_sec, double lat_deg, double lon_deg, double alt_m,
                                   double v_north_mps, double v_east_mps, double v_up_mps,
                                   double clock_bias_m, double clock_drift_ppb, int num_sats,
                                   uint32_t rtcm_frames_ok, uint16_t last_rtcm_type);

void l1if_c_net_broadcast_raw_snapshot(l1if_c_net_if_t *net, const void *snap_bytes,
                                       uint16_t snap_len, uint64_t epoch_ms);
void l1if_c_net_broadcast_pvt_bin(l1if_c_net_if_t *net, const l1if_nav_pvt_bin_t *pvt, uint64_t epoch_ms);
void l1if_c_net_broadcast_sensor_status(l1if_c_net_if_t *net, const l1if_sensor_status_t *st, uint64_t epoch_ms);
void l1if_c_net_broadcast_sync_obs(l1if_c_net_if_t *net, const l1if_sync_obs_t *obs, uint64_t epoch_ms);
void l1if_c_net_broadcast_ui_channels(l1if_c_net_if_t *net, const l1if_ui_channels_t *ui, uint64_t epoch_ms);
void l1if_c_net_broadcast_sky_map(l1if_c_net_if_t *net, const l1if_sky_map_t *sky, uint64_t epoch_ms);
void l1if_c_net_broadcast_debug_msg(l1if_c_net_if_t *net, const l1if_debug_msg_t *dbg, uint64_t epoch_ms);
void l1if_c_net_broadcast_raw_nav_frame(l1if_c_net_if_t *net, const l1if_raw_nav_frame_t *frame, uint64_t epoch_ms);

int l1if_c_net_poll_c2(l1if_c_net_if_t *net, int spc_fd,
                       l1if_c_ch_ctrl_fn ch_ctrl_cb,
                       l1if_c_ascii_cmd_fn ascii_cb,
                       l1if_c_ui_log_fn ui_log_cb,
                       void *cb_ctx);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NETWORK_INTERFACE_C_H */
