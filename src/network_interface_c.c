#include "network_interface_c.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

void l1if_c_net_init(l1if_c_net_if_t *net) {
    if (!net) return;
    memset(net, 0, sizeof(*net));
    net->udp_fd = net->c2_fd = net->c2_tcp_fd = -1;
    net->pvt_port = L1IF_PORT_PVT_NI;
    for (size_t i = 0; i < L1IF_NET_MAX_C2_CLIENTS; ++i) net->c2_clients[i].fd = -1;
    snprintf(net->dev_tag, sizeof(net->dev_tag), "L1IF-BEAGLEV-01");
}

void l1if_c_net_destroy(l1if_c_net_if_t *net) {
    if (!net) return;
    for (size_t i = 0; i < net->c2_client_count; ++i) {
        hal_net_close(net->c2_clients[i].fd);
        net->c2_clients[i].fd = -1;
    }
    net->c2_client_count = 0U;
    hal_net_close(net->c2_tcp_fd);
    hal_net_close(net->udp_fd);
    hal_net_close(net->c2_fd);
    net->c2_tcp_fd = net->udp_fd = net->c2_fd = -1;
}

void l1if_c_net_load_device_tag(l1if_c_net_if_t *net) {
    if (!net) return;
    char sn[16] = {0};
    if (hal_eeprom_read_serial(sn)) memcpy(net->dev_tag, sn, sizeof(net->dev_tag));
}

bool l1if_c_net_init_udp_broadcast(l1if_c_net_if_t *net, uint16_t port) {
    if (!net) return false;
    l1if_c_net_load_device_tag(net);
    net->pvt_port = port;
    net->udp_fd = hal_net_udp_open_broadcast();
    return (net->udp_fd >= 0);
}

bool l1if_c_net_init_c2_listener(l1if_c_net_if_t *net, uint16_t port) {
    if (!net) return false;
    net->c2_tcp_fd = hal_net_tcp_open_listener(port);
    net->c2_fd = hal_net_udp_open_listener(port);
    return (net->c2_tcp_fd >= 0 || net->c2_fd >= 0);
}

static void fill_rfe_hdr(struct RFE_Header_t *hdr, const l1if_c_net_if_t *net, uint8_t pkt_type,
                         uint64_t epoch_ms, uint32_t seq_num, uint16_t payload_len) {
    memset(hdr, 0, sizeof(*hdr));
    hdr->pkt_type    = pkt_type;
    hdr->fs_rate     = (uint32_t)L1IF_SCLK_HZ;
    hdr->unix_time   = (uint32_t)time(NULL);
    hdr->sample_tick = (uint32_t)((epoch_ms % 1000ULL) * (uint64_t)L1IF_SAMPLES_PER_MS);
    hdr->seq_num     = seq_num;
    memcpy(hdr->dev_tag, net->dev_tag, 16U);
    hdr->payload_len = payload_len;
}

void l1if_c_net_broadcast_framed(l1if_c_net_if_t *net, uint16_t port, uint8_t pkt_type,
                                 uint64_t epoch_ms, uint32_t *seq_counter,
                                 const void *payload, uint16_t payload_len) {
    if (!net || net->udp_fd < 0 || !payload || payload_len == 0U || !seq_counter) return;
    if (sizeof(struct RFE_Header_t) + (size_t)payload_len > 1472U) return;

    uint8_t buf[1472];
    struct RFE_Header_t hdr;
    fill_rfe_hdr(&hdr, net, pkt_type, epoch_ms, (*seq_counter)++, payload_len);
    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), payload, payload_len);
    size_t frame_len = sizeof(hdr) + (size_t)payload_len;
    hal_net_udp_broadcast(net->udp_fd, port, buf, frame_len);

    if (pkt_type != PKT_TYPE_TRK_SNAP && net->c2_client_count > 0U && frame_len + 4U <= sizeof(buf)) {
        uint32_t crc = l1if_crc32q(buf, frame_len);
        memcpy(buf + frame_len, &crc, sizeof(crc));
        for (size_t i = 0; i < net->c2_client_count; ++i) {
            if (net->c2_clients[i].streaming && net->c2_clients[i].fd >= 0) {
                hal_net_tcp_send(net->c2_clients[i].fd, buf, frame_len + 4U);
            }
        }
    }
}

void l1if_c_net_broadcast_pvt_json(l1if_c_net_if_t *net, int latest_gps_week,
                                   double rx_tow_sec, double lat_deg, double lon_deg, double alt_m,
                                   double v_north_mps, double v_east_mps, double v_up_mps,
                                   double clock_bias_m, double clock_drift_ppb, int num_sats,
                                   uint32_t rtcm_frames_ok, uint16_t last_rtcm_type) {
    if (!net || net->udp_fd < 0) return;
    char buf[512];
    int len = snprintf(buf, sizeof(buf),
        "{\"week\":%d,\"tow\":%.3f,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,"
        "\"vn\":%.3f,\"ve\":%.3f,\"vu\":%.3f,\"clk_bias\":%.3f,\"drift_ppb\":%.1f,"
        "\"sats\":%d,\"rtcm_pkts\":%u,\"last_rtcm\":%u}",
        latest_gps_week, rx_tow_sec, lat_deg, lon_deg, alt_m,
        v_north_mps, v_east_mps, v_up_mps, clock_bias_m, clock_drift_ppb, num_sats,
        rtcm_frames_ok, (unsigned)last_rtcm_type);
    if (len > 0) {
        size_t send_len = ((size_t)len < sizeof(buf)) ? (size_t)len : (sizeof(buf) - 1U);
        hal_net_udp_broadcast(net->udp_fd, net->pvt_port, buf, send_len);
        net->pvt_seq_num++;
    }
}

void l1if_c_net_broadcast_raw_snapshot(l1if_c_net_if_t *net, const void *snap_bytes,
                                       uint16_t snap_len, uint64_t epoch_ms) {
    if (net && net->raw_stream_enabled) {
        l1if_c_net_broadcast_framed(net, L1IF_PORT_RAW_SNAP, PKT_TYPE_TRK_SNAP, epoch_ms,
                                    &net->raw_seq_num, snap_bytes, snap_len);
    }
}

void l1if_c_net_broadcast_pvt_bin(l1if_c_net_if_t *net, const l1if_nav_pvt_bin_t *pvt, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, net->pvt_port, PKT_TYPE_NAV_PVT_BIN, epoch_ms, &net->pvt_seq_num, pvt, (uint16_t)sizeof(*pvt));
}
void l1if_c_net_broadcast_sensor_status(l1if_c_net_if_t *net, const l1if_sensor_status_t *st, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, net->pvt_port, PKT_TYPE_SENSOR_STATUS, epoch_ms, &net->pvt_seq_num, st, (uint16_t)sizeof(*st));
}
void l1if_c_net_broadcast_sync_obs(l1if_c_net_if_t *net, const l1if_sync_obs_t *obs, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, L1IF_PORT_MI_OBS, PKT_TYPE_SYNC_OBS, epoch_ms, &net->mi_seq_num, obs, (uint16_t)sizeof(*obs));
}
void l1if_c_net_broadcast_ui_channels(l1if_c_net_if_t *net, const l1if_ui_channels_t *ui, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, L1IF_PORT_MI_OBS, PKT_TYPE_UI_CHANNELS, epoch_ms, &net->mi_seq_num, ui, (uint16_t)sizeof(*ui));
}
void l1if_c_net_broadcast_sky_map(l1if_c_net_if_t *net, const l1if_sky_map_t *sky, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, L1IF_PORT_MI_OBS, PKT_TYPE_SKY_MAP, epoch_ms, &net->mi_seq_num, sky, (uint16_t)sizeof(*sky));
}
void l1if_c_net_broadcast_debug_msg(l1if_c_net_if_t *net, const l1if_debug_msg_t *dbg, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, L1IF_PORT_MI_OBS, PKT_TYPE_DEBUG_MSG, epoch_ms, &net->mi_seq_num, dbg, (uint16_t)sizeof(*dbg));
}
void l1if_c_net_broadcast_raw_nav_frame(l1if_c_net_if_t *net, const l1if_raw_nav_frame_t *frame, uint64_t epoch_ms) {
    if (net) l1if_c_net_broadcast_framed(net, L1IF_PORT_MI_OBS, PKT_TYPE_RAW_NAV_FRAME, epoch_ms, &net->mi_seq_num, frame, (uint16_t)sizeof(*frame));
}

static void send_tcp_reply(l1if_c_net_if_t *net, l1if_c_c2_client_t *c, const char *reply, size_t rlen) {
    if (c->streaming) {
        l1if_debug_msg_t dbg;
        memset(&dbg, 0, sizeof(dbg));
        dbg.level = L1IF_DBG_LEVEL_EVENT;
        size_t n = (rlen < (size_t)(L1IF_DBG_MAX_TEXT - 1U)) ? rlen : (size_t)(L1IF_DBG_MAX_TEXT - 1U);
        memcpy(dbg.text, reply, n);
        dbg.text[n] = '\0';
        dbg.text_len = (uint16_t)n;

        uint8_t fbuf[sizeof(struct RFE_Header_t) + sizeof(l1if_debug_msg_t) + 4U];
        struct RFE_Header_t hdr;
        fill_rfe_hdr(&hdr, net, PKT_TYPE_DEBUG_MSG, 0ULL, net->mi_seq_num++, (uint16_t)sizeof(dbg));
        memcpy(fbuf, &hdr, sizeof(hdr));
        memcpy(fbuf + sizeof(hdr), &dbg, sizeof(dbg));
        uint32_t crc = l1if_crc32q(fbuf, sizeof(hdr) + sizeof(dbg));
        memcpy(fbuf + sizeof(hdr) + sizeof(dbg), &crc, sizeof(crc));
        hal_net_tcp_send(c->fd, fbuf, sizeof(fbuf));
    } else {
        char out[514];
        size_t n = (rlen < sizeof(out) - 2U) ? rlen : (sizeof(out) - 2U);
        memcpy(out, reply, n);
        out[n++] = '\n';
        hal_net_tcp_send(c->fd, out, n);
    }
}

static int poll_tcp_c2(l1if_c_net_if_t *net, l1if_c_ascii_cmd_fn ascii_cb, void *cb_ctx) {
    int processed = 0;
    int cfd = -1;
    while ((cfd = hal_net_tcp_accept(net->c2_tcp_fd)) >= 0) {
        if (net->c2_client_count >= L1IF_NET_MAX_C2_CLIENTS) {
            hal_net_close(net->c2_clients[0].fd);
            memmove(&net->c2_clients[0], &net->c2_clients[1],
                    sizeof(l1if_c_c2_client_t) * (L1IF_NET_MAX_C2_CLIENTS - 1U));
            net->c2_client_count = L1IF_NET_MAX_C2_CLIENTS - 1U;
        }
        l1if_c_c2_client_t *slot = &net->c2_clients[net->c2_client_count++];
        memset(slot, 0, sizeof(*slot));
        slot->fd = cfd;
    }

    size_t i = 0U;
    while (i < net->c2_client_count) {
        l1if_c_c2_client_t *c = &net->c2_clients[i];
        char tbuf[512];
        bool dead = false;
        ssize_t rn = 0;
        while ((rn = hal_net_tcp_recv(c->fd, tbuf, sizeof(tbuf))) > 0) {
            if ((size_t)rn > L1IF_NET_C2_RX_CAP - c->rx_len) { dead = true; break; }
            memcpy(c->rx_buf + c->rx_len, tbuf, (size_t)rn);
            c->rx_len += (size_t)rn;
            c->rx_buf[c->rx_len] = '\0';
        }
        if (rn == 0 || (rn < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) dead = true;

        char *nl = NULL;
        while (!dead && (nl = (char *)memchr(c->rx_buf, '\n', c->rx_len)) != NULL) {
            size_t line_len = (size_t)(nl - c->rx_buf);
            char line[L1IF_NET_C2_RX_CAP + 1U];
            memcpy(line, c->rx_buf, line_len);
            line[line_len] = '\0';
            size_t rem = c->rx_len - (line_len + 1U);
            if (rem > 0U) memmove(c->rx_buf, nl + 1, rem);
            c->rx_len = rem;
            c->rx_buf[c->rx_len] = '\0';

            while (line_len > 0U && (line[line_len - 1U] == '\r' || line[line_len - 1U] == ' ' || line[line_len - 1U] == '\t')) {
                line[--line_len] = '\0';
            }
            if (line_len == 0U) continue;
            if (strcmp(line, "STREAM ON") == 0) { c->streaming = true; processed++; continue; }
            if (strcmp(line, "STREAM OFF") == 0) {
                c->streaming = false;
                hal_net_tcp_send(c->fd, "OK STREAM OFF\n", 14U);
                processed++; continue;
            }
            char reply[512];
            size_t rlen = ascii_cb ? ascii_cb(line, reply, sizeof(reply), cb_ctx)
                                   : (size_t)snprintf(reply, sizeof(reply), "ERR no handler");
            send_tcp_reply(net, c, reply, rlen);
            processed++;
        }
        if (dead) {
            hal_net_close(c->fd);
            if (i + 1U < net->c2_client_count) {
                memmove(&net->c2_clients[i], &net->c2_clients[i + 1U],
                        sizeof(l1if_c_c2_client_t) * (net->c2_client_count - i - 1U));
            }
            net->c2_client_count--;
        } else { ++i; }
    }
    return processed;
}

int l1if_c_net_poll_c2(l1if_c_net_if_t *net, int spc_fd, l1if_c_ch_ctrl_fn ch_ctrl_cb,
                       l1if_c_ascii_cmd_fn ascii_cb, l1if_c_ui_log_fn ui_log_cb, void *cb_ctx) {
    if (!net) return 0;
    int processed = (net->c2_tcp_fd >= 0) ? poll_tcp_c2(net, ascii_cb, cb_ctx) : 0;
    if (net->c2_fd < 0) return processed;

    uint8_t buf[1024];
    char reply[512];
    ssize_t n = 0;
    while ((n = hal_net_udp_recv(net->c2_fd, buf, sizeof(buf) - 1U)) > 0) {
        if ((size_t)n >= sizeof(struct RFE_Header_t)) {
            struct RFE_Header_t hdr;
            memcpy(&hdr, buf, sizeof(hdr));
            const uint8_t *payload = buf + sizeof(hdr);
            size_t rem_bytes = (size_t)n - sizeof(hdr);

            if (hdr.pkt_type == PKT_TYPE_CMD_CH_CTRL &&
                hdr.payload_len == sizeof(struct ChannelControlCommand) &&
                rem_bytes >= sizeof(struct ChannelControlCommand)) {
                struct ChannelControlCommand cmd;
                memcpy(&cmd, payload, sizeof(cmd));
                if (ch_ctrl_cb) ch_ctrl_cb(&cmd, cb_ctx);
                if (ui_log_cb) {
                    char msg[96];
                    snprintf(msg, sizeof(msg), "[C2] Remote CH_CTRL -> CH %u PRN %u %s",
                             (unsigned)cmd.channel_idx, (unsigned)cmd.target_prn, cmd.enable ? "EN" : "DIS");
                    ui_log_cb(msg, cb_ctx);
                }
                processed++; continue;
            }
            if (hdr.pkt_type == PKT_TYPE_CMD_NCO_UPD &&
                hdr.payload_len == sizeof(channel_nco_update_t) &&
                rem_bytes >= sizeof(channel_nco_update_t)) {
                channel_nco_update_t upd;
                memcpy(&upd, payload, sizeof(upd));
                if (spc_fd >= 0) hal_spc_update_nco(spc_fd, &upd);
                processed++; continue;
            }
            if (hdr.pkt_type == PKT_TYPE_CMD_ASCII && rem_bytes > 0U) {
                char cmd_s[1024];
                size_t clen = (rem_bytes < (size_t)hdr.payload_len) ? rem_bytes : (size_t)hdr.payload_len;
                if (clen >= sizeof(cmd_s)) clen = sizeof(cmd_s) - 1U;
                memcpy(cmd_s, payload, clen);
                cmd_s[clen] = '\0';
                if (ascii_cb) ascii_cb(cmd_s, reply, sizeof(reply), cb_ctx);
                processed++; continue;
            }
            if (hdr.pkt_type == PKT_TYPE_REQ_QUERY &&
                hdr.payload_len == sizeof(l1if_req_query_t) &&
                rem_bytes >= sizeof(l1if_req_query_t)) {
                l1if_req_query_t req;
                memcpy(&req, payload, sizeof(req));
                if (req.req_pkt_type == PKT_TYPE_SKY_MAP && ascii_cb) ascii_cb("SKYMAP", reply, sizeof(reply), cb_ctx);
                processed++; continue;
            }
        }
        buf[n] = '\0';
        size_t len = (size_t)n;
        while (len > 0U && (buf[len - 1U] == '\r' || buf[len - 1U] == '\n' || buf[len - 1U] == ' ')) buf[--len] = '\0';
        if (len > 0U && ascii_cb) { ascii_cb((const char *)buf, reply, sizeof(reply), cb_ctx); processed++; }
    }
    return processed;
}
