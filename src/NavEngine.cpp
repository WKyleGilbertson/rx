#include <mutex>
#include <algorithm>
#include "ConstellationManager.hpp"
#include "version.h"
#include "NavEngine.hpp"
#include "ObsPreprocessor.hpp"
#include "WaasCorrections.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "StartupManager.hpp"

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <set>
#include <sys/mman.h>
#include <unistd.h>

NavEngine::~NavEngine() {
    shutdown();
}

bool NavEngine::init(std::function<void(const std::string&)> ui_log_cb,
                     std::function<void(const std::string&)> debug_log_cb)
{
    auto raw_ui_cb = std::move(ui_log_cb);
    ui_log_cb_ = [this, raw_ui_cb](const std::string& msg) {
        if (raw_ui_cb) raw_ui_cb(msg);
        uint8_t lvl = L1IF_DBG_LEVEL_INFO;
        if (msg.rfind("[-]", 0) == 0)           lvl = L1IF_DBG_LEVEL_ERROR;
        else if (msg.rfind("[!]", 0) == 0)      lvl = L1IF_DBG_LEVEL_WARN;
        else if (!msg.empty() && msg[0] == '[') lvl = L1IF_DBG_LEVEL_EVENT;
        emit_debug_msg(lvl, 0U, msg);
    };
    debug_log_cb_ = std::move(debug_log_cb);

    spc_fd_ = hal_spc_open();
    shm_fd_ = shm_open("/l1if_telemetry", O_RDWR, 0666);
    if (shm_fd_ < 0) {
        std::cerr << "[-] Failed to open /dev/shm/l1if_telemetry. Is l1iftrkd running?\n";
        return false;
    }

    void* mapped = mmap(0, sizeof(l1if_shm_block_t),
                        PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
    if (mapped == MAP_FAILED) {
        std::cerr << "[-] Failed to mmap /dev/shm/l1if_telemetry\n";
        close(shm_fd_);
        shm_fd_ = -1;
        return false;
    }

    shm_block_   = static_cast<l1if_shm_block_t*>(mapped);
    ring_buffer_ = &shm_block_->telemetry;
    cmd_queue_   = &shm_block_->cmd_ring;

    chan_mgr_.sync_on_startup(ring_buffer_, snap_);
    chan_mgr_.set_raw_nav_frame_callback([this](uint8_t prn, uint8_t len, double rx_tow_sec, const uint8_t* data) {
        l1if_raw_nav_frame_t frame{};
        frame.prn        = prn;
        frame.frame_len  = (len <= L1IF_RAW_NAV_MAX_BYTES) ? len : (uint8_t)L1IF_RAW_NAV_MAX_BYTES;
        frame.rx_tow_sec = rx_tow_sec;
        if (data && frame.frame_len > 0) {
            std::memcpy(frame.data, data, frame.frame_len);
        }
        net_if_.broadcast_raw_nav_frame(frame, snap_.epoch_counter_ms);
        bin_log_.write_record(PKT_TYPE_RAW_NAV_FRAME, snap_.epoch_counter_ms, &frame, (uint16_t)sizeof(frame));
    });

    bool udp_ok = net_if_.init_udp_broadcast(16368);
    bool c2_ok  = net_if_.init_c2_listener(16367);
    if (bin_log_enabled_ && bin_log_.open_session(net_if_.dev_tag(), "nav")) {
        if (ui_log_cb_) ui_log_cb_("[+] Binary log active: " + bin_log_.path());
    } else if (!bin_log_enabled_) {
        if (ui_log_cb_) ui_log_cb_("[*] Binary log disabled at startup (use BINLOG ON to enable)");
    }
    {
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
        std::string rev_msg = "[+] Stack Revisions: NAVD:" + fmt_rev(ver.GitCI, 8) +
                              " | TRKD:" + fmt_rev(trkd_ci, 8) +
                              " | DRV:" + fmt_rev(ver.DrvGitCI, 8) +
                              " | GW:" + fmt_rev(ver.GwGitCI, 12);
        if (ui_log_cb_) ui_log_cb_(rev_msg);
    }
    if (udp_ok && ui_log_cb_) {
        ui_log_cb_("[+] UDP Broadcaster initialized (Nav:16368 | Accum:16369 | Obs:16370)");
    }
    if (c2_ok && ui_log_cb_) {
        ui_log_cb_("[+] Command Listener active on TCP/UDP port 16367");
    } else if (!udp_ok && ui_log_cb_) {
        ui_log_cb_("[-] UDP Broadcaster failed to initialize");
    }

    StartupContext boot_ctx = StartupManager::initialize([this](const std::string& m) {
        if (ui_log_cb_) ui_log_cb_(m);
        if (debug_log_cb_) debug_log_cb_(m);
    });

    start_mode_      = boot_ctx.mode;
    latest_gps_week_ = boot_ctx.restored_gps_week;
    last_pvt_        = boot_ctx.initial_pvt_seed;
    hal_pps_init(&pps_disc_);
    search_mgr_.set_receiver_state(last_pvt_);

    std::string ntrip_status;
    net_if_.load_and_connect_ntrip("ntrip.conf", ntrip_status);
    if (ui_log_cb_) ui_log_cb_(ntrip_status);
    if (debug_log_cb_) debug_log_cb_(ntrip_status);

    return true;
}

void NavEngine::shutdown() {
    bin_log_.close();
    if (shm_block_) {
        munmap(shm_block_, sizeof(l1if_shm_block_t));
        shm_block_ = nullptr;
        ring_buffer_ = nullptr;
        cmd_queue_ = nullptr;
    }
    if (shm_fd_ >= 0) {
        close(shm_fd_);
        shm_fd_ = -1;
    }
    if (spc_fd_ >= 0) {
        hal_spc_close(spc_fd_);
        spc_fd_ = -1;
    }
}

bool NavEngine::step() {
    std::vector<uint16_t> rtcm_msgs;
    int ntrip_bytes = net_if_.poll_ntrip(rtcm_msgs);
    if (ntrip_bytes > 0) {
        for (uint16_t mt : rtcm_msgs) {
            if (net_if_.get_rtcm_frame_count() <= 15 && ui_log_cb_) {
                ui_log_cb_("[RTCM] Valid RTCMv3 Message Type " + std::to_string(mt) +
                           " (Total: " + std::to_string(net_if_.get_rtcm_frame_count()) + ")");
            }
        }
    }

    std::set<uint8_t> currently_tracked;
    for (int c = 0; c < NUM_CHANNELS; c++) {
        if (snap_.channels[c].state != TrackingState::IDLE && snap_.channels[c].prn > 0) {
            currently_tracked.insert(snap_.channels[c].prn);
        }
    }
    search_mgr_.set_receiver_state(last_pvt_, currently_tracked);

    bool has_stable_fix = last_pvt_.valid && (last_pvt_.num_sats >= 5);
    search_mgr_.update_paradigm(has_stable_fix, ui_log_cb_, debug_log_cb_);

    net_if_.poll_c2_commands(
        spc_fd_, cmd_queue_,
        [this](const std::string& cmd) -> std::string {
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
                const char* s = (wm == WaasMode::OFF) ? "OFF" : (wm == WaasMode::BETA0 ? "BETA0" : "BETA1");
                return std::string("OK WAAS ") + s + " | " + WaasCorrections::instance().status_summary();
            } else if (cmd == "WAAS OFF") {
                search_mgr_.set_waas_mode(WaasMode::OFF);
                ObsPreprocessor::set_waas_mode(WaasMode::OFF);
                if (ui_log_cb_) ui_log_cb_("[C2] WAAS mode -> OFF (8 GPS / 0 WAAS)");
                return "OK WAAS OFF";
            } else if (cmd == "WAAS BETA0") {
                search_mgr_.set_waas_mode(WaasMode::BETA0);
                ObsPreprocessor::set_waas_mode(WaasMode::BETA0);
                if (ui_log_cb_) ui_log_cb_("[C2] WAAS mode -> BETA0 (7 GPS / 1 WAAS)");
                return "OK WAAS BETA0";
            } else if (cmd == "WAAS BETA1") {
                search_mgr_.set_waas_mode(WaasMode::BETA1);
                ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
                if (ui_log_cb_) ui_log_cb_("[C2] WAAS mode -> BETA1 (6 GPS / 2 WAAS)");
                return "OK WAAS BETA1";
            } else if (cmd == "VERSION") {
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
                                          ? shm_block_->trkd_git_ci : "unknown";
                std::string rev_msg = "[+] Stack Revisions: NAVD:" + fmt_rev(ver.GitCI, 8) +
                                      " | TRKD:" + fmt_rev(trkd_ci, 8) +
                                      " | DRV:" + fmt_rev(ver.DrvGitCI, 8) +
                                      " | GW:" + fmt_rev(ver.GwGitCI, 12);
                emit_debug_msg(1, 0, rev_msg);
                return "OK " + rev_msg;
            }
            return "ERR UNKNOWN " + cmd;
        },
        ui_log_cb_);

    bool got_data = false;
    bool trigger_5hz_pvt = false;
    uint64_t latched_epoch_ms = 0;
    std::vector<SatObservation> pvt_obs;

    while (ring_buffer_->pop(snap_)) {
        got_data = true;
        net_if_.broadcast_raw_snapshot(snap_);
        chan_mgr_.process_1ms_epoch(snap_, debug_log_cb_);

        if ((snap_.epoch_counter_ms % 200) == target_epoch_mod200_) {
            pvt_obs = chan_mgr_.collect_pvt_observations(snap_, debug_log_cb_);
            latched_epoch_ms = snap_.epoch_counter_ms;
            trigger_5hz_pvt = true;
        }
    }

    if (!got_data) return false;

    int active_channels = 0;
    int free_channel = -1;
    {
        std::lock_guard<std::mutex> cd_lk(search_mgr_.get_cooldown_mutex());
        ui_chans_ = chan_mgr_.update_and_get_ui(
            snap_, search_mgr_.get_masked_prns(), search_mgr_.get_cooldowns(),
            cmd_queue_, active_channels, free_channel,
            latest_gps_week_, ui_log_cb_, debug_log_cb_);
    }

    if (trigger_5hz_pvt) {
        process_5hz_pvt(pvt_obs, latched_epoch_ms, active_channels);
    }

    if (++ui_bcast_div_ >= 10U) {
        ui_bcast_div_ = 0;
        l1if_ui_channels_t ui_pkt{};
        ui_pkt.epoch_counter_ms = snap_.epoch_counter_ms;
        ui_pkt.gps_week         = latest_gps_week_;
        ui_pkt.num_channels     = NUM_CHANNELS;
        for (int c = 0; c < NUM_CHANNELS; ++c) {
            const auto& u = ui_chans_[c];
            auto& d = ui_pkt.channels[c];
            d.ch_idx           = (uint8_t)u.ch_idx;
            d.prn              = u.prn;
            d.eph_locked       = u.eph_locked ? 1U : 0U;
            d.bit_synced       = u.bit_synced ? 1U : 0U;
            std::snprintf(d.state_str, sizeof(d.state_str), "%s", u.state_str.c_str());
            std::snprintf(d.sf_str, sizeof(d.sf_str), "%s", u.sf_str.c_str());
            d.cn0              = u.cn0;
            d.pli              = u.pli;
            d.doppler          = u.doppler;
            d.code_phase       = u.code_phase;
            d.i_prompt         = u.i_prompt;
            d.q_prompt         = u.q_prompt;
            d.smooth_mag       = u.smooth_mag;
            d.smooth_angle_deg = u.smooth_angle_deg;
            d.parity_pass      = (uint16_t)u.parity_pass;
            d.parity_fail      = (uint16_t)u.parity_fail;
        }
        net_if_.broadcast_ui_channels(ui_pkt, snap_.epoch_counter_ms);
    }

    // 0x13: SENSOR_STATUS (1 Hz always-on UDP NI + .bin, independent of fix state)
    uint64_t cur_sec = snap_.epoch_counter_ms / 1000ULL;
    if (cur_sec != last_status_sec_) {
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

    search_mgr_.manage_channel_handoffs(snap_, active_channels, free_channel, cmd_queue_, ui_log_cb_);
    return true;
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
