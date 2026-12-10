#include "NavEngine.hpp"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "NvramStorage.h"
#include "ObsPreprocessor.hpp"
#include "WaasCorrections.hpp"
#include "version.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>

std::string NavEngine::format_stack_revisions() const {
    auto fmt_rev = [](const char* s, size_t n) -> std::string {
        if (!s || !*s) return "unknown";
        std::string str(s);
        if (str == "unknown") return str;
        bool dirty = (str.find("-dirty") != std::string::npos);
        std::string out = str.substr(0, std::min(str.size(), n));
        if (dirty && out.find("-dirty") == std::string::npos) out += "-dirty";
        return out;
    };
    SWV ver = Version::get();
    const char* trkd_ci = (shm_block_ && shm_block_->trkd_git_ci[0] != '\0')
                              ? shm_block_->trkd_git_ci
                              : "unknown";
    return "[+] Stack Revs: NAVD:" + fmt_rev(ver.GitCI, 8) +
           " | TRKD:" + fmt_rev(trkd_ci, 8) +
           " | DRV:" + fmt_rev(ver.DrvGitCI, 8) +
           " | GW:" + fmt_rev(ver.GwGitCI, 8);
}

std::string NavEngine::handle_c2_command(const std::string& cmd) {
    if (cmd == "SCAN") {
        trigger_scan();
        return "OK SCAN";
    } else if (cmd == "DUMP") {
        int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
        (void)ret;
        if (ui_log_cb_) ui_log_cb_("[C2] Triggered 1000-epoch CSV dump");
        return "OK DUMP";
    } else if (cmd == "RAW ON") {
        net_if_.set_raw_stream_enabled(true);
        if (ui_log_cb_) ui_log_cb_("[C2] 1 kHz Raw Stream ENABLED on UDP 16369");
        return "OK RAW ON";
    } else if (cmd == "RAW OFF") {
        net_if_.set_raw_stream_enabled(false);
        if (ui_log_cb_) ui_log_cb_("[C2] 1 kHz Raw Stream DISABLED");
        return "OK RAW OFF";
    } else if (cmd == "SEARCH_MS") {
        cycle_search_ms();
        return "OK SEARCH_MS";
    } else if (cmd == "PURGE 1") {
        purge_level(1);
        return "OK PURGE 1";
    } else if (cmd == "PURGE 2") {
        purge_level(2);
        return "OK PURGE 2";
    } else if (cmd == "PURGE 3") {
        purge_level(3);
        return "OK PURGE 3";
    } else if (cmd == "SKYMAP") {
        broadcast_sky_map();
        return "OK SKYMAP";
    } else if (cmd == "BINLOG ON") {
        set_bin_log_enabled(true);
        return bin_log_.is_open() ? ("OK BINLOG ON " + bin_log_.path()) : "ERR BINLOG OPEN";
    } else if (cmd == "BINLOG OFF") {
        set_bin_log_enabled(false);
        return "OK BINLOG OFF";
    } else if (cmd == "DBGLOG ON") {
        if (dbg_log_toggle_cb_) dbg_log_toggle_cb_(true);
        if (ui_log_cb_) ui_log_cb_("[C2] Text debug log ENABLED");
        return "OK DBGLOG ON";
    } else if (cmd == "DBGLOG OFF") {
        if (ui_log_cb_) ui_log_cb_("[C2] Text debug log DISABLED");
        if (dbg_log_toggle_cb_) dbg_log_toggle_cb_(false);
        return "OK DBGLOG OFF";
    } else if (cmd == "WAAS" || cmd == "WAAS STATUS") {
        WaasMode wm = search_mgr_.get_waas_mode();
        const char* s = (wm == WaasMode::OFF)   ? "OFF" :
                        (wm == WaasMode::BETA0) ? "BETA0" :
                        (wm == WaasMode::BETA1) ? "BETA1" :
                        (wm == WaasMode::BETA2) ? "BETA2" : "BETA3";
        return std::string("OK WAAS ") + s + " | " + WaasCorrections::instance().status_summary();
    } else if (cmd == "WAAS OFF" || cmd == "WAAS BETA0" || cmd == "WAAS BETA1" ||
               cmd == "WAAS BETA2" || cmd == "WAAS BETA3") {
        WaasMode m = (cmd == "WAAS OFF")   ? WaasMode::OFF :
                     (cmd == "WAAS BETA0") ? WaasMode::BETA0 :
                     (cmd == "WAAS BETA1") ? WaasMode::BETA1 :
                     (cmd == "WAAS BETA2") ? WaasMode::BETA2 : WaasMode::BETA3;
        const char* desc = (m == WaasMode::OFF)   ? "OFF (8 GPS / 0 WAAS)" :
                           (m == WaasMode::BETA0) ? "BETA0 (7 GPS / 1 WAAS)" :
                           (m == WaasMode::BETA1) ? "BETA1 (6 GPS / 2 WAAS)" :
                           (m == WaasMode::BETA2) ? "BETA2 (6 GPS / 2 WAAS, LNAV/VNAV)" :
                                                    "BETA3 (6 GPS / 2 WAAS, LPV-200)";
        if (m != search_mgr_.get_waas_mode()) lpv_hyst_.reset_hold();
        search_mgr_.set_waas_mode(m);
        ObsPreprocessor::set_waas_mode(m);
        if (ui_log_cb_) ui_log_cb_(std::string("[C2] WAAS mode -> ") + desc);
        return "OK " + cmd;
    } else if (cmd == "VERSION") {
        std::string rev_msg = format_stack_revisions();
        emit_debug_msg(1, 0, rev_msg);
        return "OK " + rev_msg;
    }
    return "ERR UNKNOWN " + cmd;
}

void NavEngine::trigger_scan() {
    search_mgr_.trigger_open_sky_scan(ui_log_cb_, debug_log_cb_);
}

void NavEngine::cycle_search_ms() {
    search_mgr_.cycle_search_ms();
    if (ui_log_cb_) {
        ui_log_cb_("[*] Search Integration Window set to " + std::to_string(search_mgr_.get_search_ms()) + " ms");
    }
}

bool NavEngine::toggle_raw_stream() {
    bool en = net_if_.toggle_raw_stream();
    if (ui_log_cb_) {
        ui_log_cb_(std::string("[*] 1 kHz RFE_Header_t Raw Stream (UDP 16369): ") + (en ? "ENABLED" : "DISABLED"));
    }
    return en;
}

void NavEngine::set_bin_log_enabled(bool en) {
    bin_log_enabled_ = en;
    if (en) {
        if (!bin_log_.is_open() && bin_log_.open_session(net_if_.dev_tag(), "nav")) {
            if (ui_log_cb_) ui_log_cb_("[C2] Binary log ENABLED: " + bin_log_.path());
        }
    } else if (bin_log_.is_open()) {
        if (ui_log_cb_) ui_log_cb_("[C2] Binary log DISABLED");
        bin_log_.close();
    }
}

void NavEngine::trigger_csv_dump() {
    int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
    (void)ret;
    if (ui_log_cb_) {
        ui_log_cb_("[*] DIAGNOSTIC: Triggered 1000-epoch CSV dump on active channels");
    }
}

void NavEngine::purge_level(int level) {
    if (level == 1) {
        EepromStorage::getInstance().purge_ephemeris();
        start_mode_ = StartMode::WARM;
        if (ui_log_cb_) ui_log_cb_("[*] PURGE LEVEL 1: Ephemeris wiped. Downgrading to WARM start.");
    } else if (level == 2) {
        EepromStorage::getInstance().purge_ephemeris();
        EepromStorage::getInstance().purge_almanac();
        start_mode_ = StartMode::MILD;
        if (ui_log_cb_) ui_log_cb_("[*] PURGE LEVEL 2: Almanac & Ephemeris wiped. Downgrading to MILD start.");
    } else if (level == 3) {
        EepromStorage::getInstance().purge_ephemeris();
        EepromStorage::getInstance().purge_almanac();
        NvramStorage::purge();
        start_mode_ = StartMode::COLD;
        if (ui_log_cb_) ui_log_cb_("[*] PURGE LEVEL 3: All data wiped. Downgrading to COLD start.");
    }
}

void NavEngine::emit_debug_msg(uint8_t level, uint8_t subsys, const std::string& msg) {
    static std::mutex dbg_mtx;
    std::lock_guard<std::mutex> lk(dbg_mtx);
    l1if_debug_msg_t dbg{};
    dbg.level  = level;
    dbg.subsys = subsys;
    size_t n   = std::min(msg.size(), (size_t)(L1IF_DBG_MAX_TEXT - 1U));
    std::memcpy(dbg.text, msg.data(), n);
    dbg.text[n]  = '\0';
    dbg.text_len = (uint16_t)n;
    net_if_.broadcast_debug_msg(dbg, snap_.epoch_counter_ms);
    bin_log_.write_record(PKT_TYPE_DEBUG_MSG, snap_.epoch_counter_ms, &dbg, (uint16_t)sizeof(dbg));
}

void NavEngine::publish_sensor_status(int active_channels) {
    // 0x13: SENSOR_STATUS (1 Hz always-on UDP NI + .bin, independent of fix state)
    uint64_t cur_sec = snap_.epoch_counter_ms / 1000ULL;
    if (cur_sec == last_status_sec_) return;
    last_status_sec_ = cur_sec;

    SWV ver = Version::get();
    l1if_sensor_status_t st{};
    st.epoch_counter_ms = snap_.epoch_counter_ms;
    st.fault_mask       = (last_pvt_.num_waas == 0 ? L1IF_FAULT_NO_WAAS : 0U) |
                          (last_pvt_.num_sats < 4 ? L1IF_FAULT_LOW_SVS : 0U) |
                          (!last_pvt_.valid ? L1IF_FAULT_LOSS_POS : 0U) |
                          (ConstellationManager::getInstance().getAlmanacCount() < 24 ? L1IF_FAULT_ALM_INCOMP : 0U);
    st.start_mode       = (uint8_t)start_mode_;
    st.search_paradigm  = (uint8_t)search_mgr_.get_paradigm();
    st.is_scanning      = search_mgr_.is_scanning() ? 1U : 0U;
    st.search_ms        = (uint8_t)search_mgr_.get_search_ms();
    st.active_channels  = (uint8_t)active_channels;
    st.almanac_count    = (uint8_t)ConstellationManager::getInstance().getAlmanacCount();
    st.pps_jammed       = pps_disc_.pps_jammed ? 1U : 0U;
    st.waas_mode        = (uint8_t)search_mgr_.get_waas_mode();
    st.waas_applied     = (uint8_t)WaasCorrections::instance().get_last_applied();
    st.rtcm_frames_ok   = net_if_.get_rtcm_frame_count();
    st.last_rtcm_type   = net_if_.get_last_rtcm_type();
    std::snprintf(st.sw_git_ci, sizeof(st.sw_git_ci), "%.11s", ver.GitCI);
    std::snprintf(st.drv_git_ci, sizeof(st.drv_git_ci), "%.11s", ver.DrvGitCI);
    std::snprintf(st.gw_git_ci, sizeof(st.gw_git_ci), "%.15s", ver.GwGitCI);
    net_if_.broadcast_sensor_status(st, snap_.epoch_counter_ms);
    bin_log_.write_record(PKT_TYPE_SENSOR_STATUS, snap_.epoch_counter_ms, &st, (uint16_t)sizeof(st));
}

void NavEngine::broadcast_sky_map() {
    auto& cm = ConstellationManager::getInstance();
    double eval_tow = (last_pvt_.valid && last_pvt_.rx_tow_sec > 0.0) ? last_pvt_.rx_tow_sec : 0.0;
    if (eval_tow <= 0.0) {
        int leap_secs = 18;
        auto utc = cm.getUtc();
        if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
        eval_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
    }

    std::vector<l1if_sky_sv_t> list;
    list.reserve(L1IF_SKY_MAX_SVS);

    std::vector<int> all_prns;
    for (int p = 1; p <= 32; ++p) all_prns.push_back(p);
    for (int p : {131, 133, 135, 138}) all_prns.push_back(p);

    for (int p : all_prns) {
        l1if_sky_sv_t sv{};
        sv.prn = (uint8_t)p;
        sv.el_deg = -90.0f;
        sv.az_deg = 0.0f;
        bool has_az_el = false;

        if (p <= 32) {
            if (cm.hasValidAlmanac(p))   sv.flags |= L1IF_SKY_FLAG_HAS_ALM;
            if (cm.hasValidEphemeris(p)) sv.flags |= L1IF_SKY_FLAG_HAS_EPH;
            if (last_pvt_.valid || last_pvt_.lat_deg != 0.0) {
                double az = 0.0, el = 0.0, dop = 0.0;
                bool from_eph = false;
                if (SearchManager::predict_az_el_doppler((uint8_t)p, eval_tow, last_pvt_, az, el, dop, from_eph)) {
                    sv.az_deg = (float)az;
                    sv.el_deg = (float)el;
                    has_az_el = true;
                }
            }
        } else {
            sv.flags |= (L1IF_SKY_FLAG_HAS_ALM | L1IF_SKY_FLAG_IS_SBAS);
            sv.el_deg = (p == 131) ? 35.0f : (p == 133) ? 43.0f : (p == 135) ? 38.0f : 30.0f;
            sv.az_deg = (p == 131) ? 215.0f : (p == 133) ? 185.0f : (p == 135) ? 208.0f : 145.0f;
            has_az_el = true;
        }

        bool tracked = false;
        for (const auto& ch : ui_chans_) {
            if (ch.state_str != "IDLE  " && (int)ch.prn == p) {
                tracked = true;
                sv.flags |= L1IF_SKY_FLAG_TRACKED;
                if (p >= 120 && ch.eph_locked) sv.flags |= L1IF_SKY_FLAG_HAS_EPH;
                break;
            }
        }

        if (tracked || (has_az_el && sv.el_deg >= 5.0f)) {
            list.push_back(sv);
        }
    }

    std::sort(list.begin(), list.end(), [](const l1if_sky_sv_t& a, const l1if_sky_sv_t& b) {
        return a.el_deg > b.el_deg;
    });

    l1if_sky_map_t pkt{};
    pkt.gps_week   = latest_gps_week_;
    pkt.rx_tow_sec = eval_tow;
    pkt.num_svs    = (uint8_t)std::min(list.size(), (size_t)L1IF_SKY_MAX_SVS);
    for (uint8_t i = 0; i < pkt.num_svs; ++i) {
        pkt.svs[i] = list[i];
    }
    net_if_.broadcast_sky_map(pkt, snap_.epoch_counter_ms);
}
