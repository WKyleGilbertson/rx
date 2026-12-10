#include "RxshGuiState.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr int64_t kGpsEpochUnix = 315964800LL;
constexpr int64_t kDefaultLeapSec = 18LL;

std::string local_hms_now() {
    std::time_t now = std::time(nullptr);
    std::tm tm_loc{};
    localtime_r(&now, &tm_loc);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tm_loc.tm_hour, tm_loc.tm_min, tm_loc.tm_sec);
    return std::string(buf);
}

bool compute_tdop_from_sync_obs(const l1if_sync_obs_t& obs, float& out_tdop) {
    double a[4][8]{};
    int used = 0;
    const int cnt = std::min<int>(obs.num_svs, L1IF_PROTO_MAX_CH);
    for (int i = 0; i < cnt; ++i) {
        const auto& sv = obs.svs[i];
        if ((sv.flags & L1IF_OBS_FLAG_USED_IN_PVT) == 0U || sv.el_deg <= -89.0f) continue;
        const double el = sv.el_deg * kDegToRad;
        const double az = sv.az_deg * kDegToRad;
        const double row[4] = {std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el), 1.0};
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) a[r][c] += row[r] * row[c];
        ++used;
    }
    if (used < 4) return false;
    for (int i = 0; i < 4; ++i) a[i][4 + i] = 1.0;
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::fabs(a[r][col]) > std::fabs(a[piv][col])) piv = r;
        if (std::fabs(a[piv][col]) < 1e-10) return false;
        if (piv != col)
            for (int c = 0; c < 8; ++c) std::swap(a[col][c], a[piv][c]);
        const double inv = 1.0 / a[col][col];
        for (int c = 0; c < 8; ++c) a[col][c] *= inv;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            const double f = a[r][col];
            for (int c = 0; c < 8; ++c) a[r][c] -= f * a[col][c];
        }
    }
    if (a[3][7] <= 0.0 || !std::isfinite(a[3][7])) return false;
    out_tdop = static_cast<float>(std::sqrt(a[3][7]));
    return true;
}

} // namespace

void RxshGuiState::init_defaults() {
    ui_chans.num_channels = L1IF_PROTO_MAX_CH;
    for (uint8_t c = 0; c < L1IF_PROTO_MAX_CH; ++c) {
        ui_chans.channels[c].ch_idx = c;
        std::snprintf(ui_chans.channels[c].state_str, sizeof(ui_chans.channels[c].state_str), "IDLE");
        std::snprintf(ui_chans.channels[c].sf_str, sizeof(ui_chans.channels[c].sf_str), "-");
    }
}

void RxshGuiState::shutdown_req_socket() {
    if (req_udp_fd >= 0) { close(req_udp_fd); req_udp_fd = -1; }
    req_resolved = false;
    req_resolved_host.clear();
}

void RxshGuiState::push_log(uint8_t level, const std::string& msg) {
    if (msg.empty()) return;
    if (log_ring.size() >= kMaxLogEntries) log_ring.pop_front();
    log_ring.push_back(GuiLogEntry{level, local_hms_now(), msg});
}

void RxshGuiState::apply_frame(const RFE_Header_t& hdr, const uint8_t* payload, RxshLink& link) {
    const auto now = std::chrono::steady_clock::now();
    last_rx_time = now;
    ++rx_pkt_count;

    const size_t tag_len = strnlen(hdr.dev_tag, sizeof(hdr.dev_tag));
    if (tag_len > 0U && hdr.pkt_type != PKT_TYPE_RTK_PVT) dev_tag.assign(hdr.dev_tag, tag_len);

    if (hdr.pkt_type == PKT_TYPE_NAV_PVT_BIN && hdr.payload_len == sizeof(l1if_nav_pvt_bin_t)) {
        std::memcpy(&pvt, payload, sizeof(pvt));
        has_pvt = true;
        pvt_fresh = (pvt.nav_state >= L1IF_NAV_STATE_2D);
        last_pvt_rx = now;
        if (pvt.gps_week > 0U) gps_week = pvt.gps_week;
    } else if (hdr.pkt_type == PKT_TYPE_SENSOR_STATUS && hdr.payload_len == sizeof(l1if_sensor_status_t)) {
        std::memcpy(&status, payload, sizeof(status));
        has_status = true;
        last_status_rx = now;
        active_waas_mode = status.waas_mode;
        if (status.search_ms > 0U) search_ms = status.search_ms;
        link.notify_revision(status.sw_git_ci, sizeof(status.sw_git_ci));
    } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS && hdr.payload_len == sizeof(l1if_sync_obs_t)) {
        std::memcpy(&sync_obs, payload, sizeof(sync_obs));
        has_sync_obs = true;
        last_sync_obs_rx = now;
        if (sync_obs.gps_week > 0U) gps_week = sync_obs.gps_week;
        float computed_tdop = 0.0f;
        has_tdop = compute_tdop_from_sync_obs(sync_obs, computed_tdop);
        if (has_tdop) tdop = computed_tdop;
    } else if (hdr.pkt_type == PKT_TYPE_UI_CHANNELS && hdr.payload_len == sizeof(l1if_ui_channels_t)) {
        std::memcpy(&ui_chans, payload, sizeof(ui_chans));
        has_ui_chans = true;
        last_ui_chans_rx = now;
        if (ui_chans.gps_week > 0U) gps_week = ui_chans.gps_week;
    } else if (hdr.pkt_type == PKT_TYPE_SKY_MAP && hdr.payload_len == sizeof(l1if_sky_map_t)) {
        std::memcpy(&sky_map, payload, sizeof(sky_map));
        has_sky_map = true;
        last_sky_map_rx = now;
        if (sky_map.gps_week > 0U) gps_week = sky_map.gps_week;
    } else if (hdr.pkt_type == PKT_TYPE_RTK_PVT && hdr.payload_len == sizeof(l1if_rtk_pvt_t)) {
        std::memcpy(&rtk_pvt, payload, sizeof(rtk_pvt));
        has_rtk_pvt = true;
        rtk_fresh = true;
        last_rtk_rx = now;
        if (tag_len > 5U && std::strncmp(hdr.dev_tag, "rtkd:", 5) == 0) {
            rtkd_git_ci.assign(hdr.dev_tag + 5, tag_len - 5U);
        }
    } else if (hdr.pkt_type == PKT_TYPE_DEBUG_MSG && hdr.payload_len == sizeof(l1if_debug_msg_t)) {
        l1if_debug_msg_t dbg{};
        std::memcpy(&dbg, payload, sizeof(dbg));
        const size_t n = std::min<size_t>(dbg.text_len, L1IF_DBG_MAX_TEXT - 1U);
        push_log(dbg.level, std::string(dbg.text, strnlen(dbg.text, n)));
    }
}

void RxshGuiState::update_staleness(std::chrono::steady_clock::time_point now) {
    if (pvt_fresh && last_pvt_rx.time_since_epoch().count() > 0 &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_pvt_rx).count() > kStaleMs) {
        pvt_fresh = false;
        has_tdop = false;
    }
    if (rtk_fresh && last_rtk_rx.time_since_epoch().count() > 0 &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_rtk_rx).count() > kRtkStaleMs) {
        rtk_fresh = false;
    }
}

bool RxshGuiState::send_req_query(uint8_t req_pkt_type) {
    if (req_udp_fd < 0) {
        req_udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (req_udp_fd < 0) return false;
        int flags = fcntl(req_udp_fd, F_GETFL, 0);
        if (flags >= 0) fcntl(req_udp_fd, F_SETFL, flags | O_NONBLOCK);
    }
    if (!req_resolved || req_resolved_host != target_host) {
        req_resolved = false;
        req_resolved_host = target_host;
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* res = nullptr;
        if (getaddrinfo(target_host.c_str(), nullptr, &hints, &res) == 0 && res) {
            std::memcpy(&req_addr, res->ai_addr, sizeof(sockaddr_in));
            req_addr.sin_port = htons(L1IF_PORT_C2_CMD);
            req_resolved = true;
            freeaddrinfo(res);
        }
    }
    if (!req_resolved) return false;

    uint8_t frame[sizeof(RFE_Header_t) + sizeof(l1if_req_query_t)]{};
    RFE_Header_t hdr{};
    hdr.pkt_type = PKT_TYPE_REQ_QUERY;
    hdr.fs_rate = 16368000U;
    hdr.unix_time = static_cast<uint32_t>(std::time(nullptr));
    hdr.seq_num = req_seq++;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "rxsh-gui");
    hdr.payload_len = static_cast<uint16_t>(sizeof(l1if_req_query_t));
    l1if_req_query_t req{req_pkt_type, 0U, 0U};
    std::memcpy(frame, &hdr, sizeof(hdr));
    std::memcpy(frame + sizeof(hdr), &req, sizeof(req));

    const ssize_t sent = sendto(req_udp_fd, frame, sizeof(frame), 0,
                                reinterpret_cast<const sockaddr*>(&req_addr), sizeof(req_addr));
    if (sent == static_cast<ssize_t>(sizeof(frame))) {
        last_tx_time = std::chrono::steady_clock::now();
        ++tx_cmd_count;
        return true;
    }
    return false;
}

void RxshGuiState::send_c2_logged(RxshLink& link, const std::string& cmd) {
    link.send_c2(cmd);
    last_tx_time = std::chrono::steady_clock::now();
    ++tx_cmd_count;
}

bool RxshGuiState::is_prn_in_fix(uint8_t prn) const {
    if (!pvt_fresh || prn == 0U) return false;
    if (has_sync_obs) {
        const int cnt = std::min<int>(sync_obs.num_svs, L1IF_PROTO_MAX_CH);
        for (int i = 0; i < cnt; ++i)
            if (sync_obs.svs[i].prn == prn) return (sync_obs.svs[i].flags & L1IF_OBS_FLAG_USED_IN_PVT) != 0U;
    }
    if (has_ui_chans) {
        const int cnt = std::min<int>(ui_chans.num_channels, L1IF_PROTO_MAX_CH);
        for (int i = 0; i < cnt; ++i)
            if (ui_chans.channels[i].prn == prn && ui_chans.channels[i].eph_locked != 0U) return true;
    }
    return false;
}

bool RxshGuiState::find_sv_az_el(uint8_t prn, float& az_deg, float& el_deg) const {
    if (prn == 0U) return false;
    if (has_sync_obs) {
        const int cnt = std::min<int>(sync_obs.num_svs, L1IF_PROTO_MAX_CH);
        for (int i = 0; i < cnt; ++i) {
            if (sync_obs.svs[i].prn == prn && sync_obs.svs[i].el_deg > -89.0f) {
                az_deg = sync_obs.svs[i].az_deg; el_deg = sync_obs.svs[i].el_deg; return true;
            }
        }
    }
    if (has_sky_map) {
        const int cnt = std::min<int>(sky_map.num_svs, L1IF_SKY_MAX_SVS);
        for (int i = 0; i < cnt; ++i) {
            if (sky_map.svs[i].prn == prn && sky_map.svs[i].el_deg > -89.0f) {
                az_deg = sky_map.svs[i].az_deg; el_deg = sky_map.svs[i].el_deg; return true;
            }
        }
    }
    return false;
}

const char* gui_nav_state_str(uint8_t s) {
    static const char* kNames[] = {"NO FIX", "DR", "2D FIX", "3D (NO INT)", "3D RAIM", "3D WAAS", "SV ERROR"};
    return (s < 7U) ? kNames[s] : "UNKNOWN";
}

const char* gui_start_mode_str(uint8_t m) {
    static const char* kNames[] = {"COLD", "COLD", "MILD", "WARM", "HOT"};
    return (m < 5U) ? kNames[m] : "UNKNOWN";
}

const char* gui_waas_mode_str(uint8_t m) {
    static const char* kNames[] = {"OFF", "BETA0", "BETA1", "BETA2", "BETA3"};
    return (m < 5U) ? kNames[m] : "OFF";
}

bool gui_gps_to_utc(uint32_t gps_week, double tow_sec,
                    char* date_buf, size_t date_len, char* time_buf, size_t time_len) {
    if (gps_week == 0U || tow_sec <= 0.0 || !std::isfinite(tow_sec)) {
        std::snprintf(date_buf, date_len, "----/--/--");
        std::snprintf(time_buf, time_len, "--:--:--.--- UTC");
        return false;
    }
    uint32_t full_week = (gps_week < 1024U) ? (gps_week + 2048U) : gps_week;
    double int_sec_d = std::floor(tow_sec);
    int ms = static_cast<int>(std::round((tow_sec - int_sec_d) * 1000.0));
    if (ms >= 1000) { ms -= 1000; int_sec_d += 1.0; }
    const std::time_t utc_sec = static_cast<std::time_t>(
        kGpsEpochUnix + (static_cast<int64_t>(full_week) * 604800LL) +
        static_cast<int64_t>(int_sec_d) - kDefaultLeapSec);
    std::tm tm_utc{};
    gmtime_r(&utc_sec, &tm_utc);
    std::snprintf(date_buf, date_len, "%04d-%02d-%02d", tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday);
    std::snprintf(time_buf, time_len, "%02d:%02d:%02d.%03d UTC", tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec, ms);
    return true;
}
