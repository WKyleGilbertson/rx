#include "ConstellationManager.hpp"
#include "version.h"
#include "NavEngine.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "StartupManager.hpp"

#include <cstdio>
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
    ui_log_cb_ = std::move(ui_log_cb);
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

    StartupContext boot_ctx = StartupManager::initialize([this](const std::string& m) {
        if (ui_log_cb_) ui_log_cb_(m);
        if (debug_log_cb_) debug_log_cb_(m);
    });

    start_mode_      = boot_ctx.mode;
    latest_gps_week_ = boot_ctx.restored_gps_week;
    last_pvt_        = boot_ctx.initial_pvt_seed;
    hal_pps_init(&pps_disc_);
    search_mgr_.set_receiver_state(last_pvt_);

    if (net_if_.init_udp_broadcast(16368)) {
        if (ui_log_cb_) ui_log_cb_("[+] UDP Broadcaster initialized (PVT:16368 | Raw1kHz:16369)");
    }
    if (net_if_.init_c2_listener(16367)) {
        if (ui_log_cb_) ui_log_cb_("[+] UDP C2 Command Listener active on port 16367");
    } else {
        if (ui_log_cb_) ui_log_cb_("[-] UDP Broadcaster failed to initialize");
    }

    if (bin_log_.open_session(net_if_.dev_tag(), "nav")) {
        if (ui_log_cb_) ui_log_cb_("[+] Binary log active: " + bin_log_.path());
    }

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
        [this](const std::string& cmd) {
            if (cmd == "SCAN") {
                trigger_scan();
            } else if (cmd == "DUMP") {
                int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
                (void)ret;
                if (ui_log_cb_) ui_log_cb_("[C2] Triggered 1000-epoch CSV dump");
            } else if (cmd == "RAW ON") {
                net_if_.set_raw_stream_enabled(true);
                if (ui_log_cb_) ui_log_cb_("[C2] 1 kHz Raw Stream ENABLED on UDP 16369");
            } else if (cmd == "RAW OFF") {
                net_if_.set_raw_stream_enabled(false);
                if (ui_log_cb_) ui_log_cb_("[C2] 1 kHz Raw Stream DISABLED");
            } else if (cmd == "SEARCH_MS") {
                cycle_search_ms();
            } else if (cmd == "PURGE 1") {
                purge_level(1);
            } else if (cmd == "PURGE 2") {
                purge_level(2);
            } else if (cmd == "PURGE 3") {
                purge_level(3);
            }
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
