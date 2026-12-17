#include "NavEngine.hpp"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "ObsPreprocessor.hpp"
#include "StartupManager.hpp"
#include "WaasCorrections.hpp"

#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <set>
#include <sys/mman.h>
#include <unistd.h>

NavEngine::~NavEngine() {
    shutdown();
}

bool NavEngine::init(std::function<void(const std::string&)> ui_log_cb,
                     std::function<void(const std::string&)> debug_log_cb)
{
    replay_mode_ = false;
    EepromStorage::set_writes_enabled(true);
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

    if (ui_log_cb_) ui_log_cb_(format_stack_revisions());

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

    return true;
}

void NavEngine::shutdown() {
    bin_log_.close();
    if (replay_mode_) {
        EepromStorage::set_writes_enabled(true);
        replay_mode_ = false;
    }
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
        [this](const std::string& cmd) -> std::string { return handle_c2_command(cmd); },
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

    publish_sensor_status(active_channels);
    search_mgr_.manage_channel_handoffs(snap_, active_channels, free_channel, cmd_queue_, ui_log_cb_);
    return true;
}

bool NavEngine::init_replay(std::function<void(const std::string&)> ui_log_cb,
                            std::function<void(const std::string&)> debug_log_cb)
{
    replay_mode_ = true;
    EepromStorage::set_writes_enabled(false);
    ui_log_cb_ = std::move(ui_log_cb);
    debug_log_cb_ = std::move(debug_log_cb);

    snap_ = {};
    ui_chans_ = {};
    start_mode_ = StartMode::COLD;
    latest_gps_week_ = 0;
    last_pvt_ = {};
    target_epoch_mod200_ = 0;
    pvt_fix_counter_ = 0;
    consecutive_pvt_rejections_ = 0;
    last_status_sec_ = 0;

    lpv_hyst_.reset();
    PvtSolver::reset_ekf();
    WaasCorrections::instance().reset();
    ConstellationManager::getInstance().reset();
    ObsPreprocessor::set_waas_mode(WaasMode::BETA0);
    search_mgr_.set_waas_mode(WaasMode::BETA0);
    chan_mgr_.soft_resync_all();
    hal_pps_init(&pps_disc_);

    if (bin_log_enabled_ && !bin_log_.is_open()) {
        if (bin_log_.open_session(net_if_.dev_tag(), "nav_replay") && ui_log_cb_) {
            ui_log_cb_("[+] Replay binary log active: " + bin_log_.path());
        }
    } else if (!bin_log_enabled_) {
        bin_log_.close();
    }
    return true;
}

int NavEngine::replay_file(const std::string& path, NavReplayStats* out_stats) {
    if (!replay_mode_) {
        init_replay(ui_log_cb_, debug_log_cb_);
    }

    NavReplaySession session;
    NavReplayStats stats{};
    uint64_t trk_pvt_epochs = 0;
    NavReplayHooks hooks{};
    hooks.log_cb = debug_log_cb_;
    hooks.on_gps_week = [this](uint32_t week) { latest_gps_week_ = week; };
    hooks.on_waas_mode = [this](WaasMode wm) {
        if (wm != search_mgr_.get_waas_mode()) lpv_hyst_.reset_hold();
        search_mgr_.set_waas_mode(wm);
        ObsPreprocessor::set_waas_mode(wm);
    };
    hooks.on_epoch_ms = [this](uint64_t epoch_ms) { snap_.epoch_counter_ms = epoch_ms; };
    hooks.on_pvt_epoch = [this](const std::vector<SatObservation>& pvt_obs,
                                uint64_t latched_epoch_ms,
                                int active_channels) {
        process_5hz_pvt(pvt_obs, latched_epoch_ms, active_channels);
    };
    hooks.on_trk_snap = [this, &trk_pvt_epochs](const TrackingEpochSnapshot& s) {
        snap_ = s;
        chan_mgr_.process_1ms_epoch(snap_, debug_log_cb_);
        if ((snap_.epoch_counter_ms % 200ULL) == target_epoch_mod200_) {
            std::vector<SatObservation> pvt_obs = chan_mgr_.collect_pvt_observations(snap_, debug_log_cb_);
            int active_ch = 0;
            for (int c = 0; c < NUM_CHANNELS; ++c) {
                if (snap_.channels[c].state != TrackingState::IDLE) active_ch++;
            }
            trk_pvt_epochs++;
            process_5hz_pvt(pvt_obs, snap_.epoch_counter_ms, active_ch);
        }
    };

    const int rc = session.replay_file(path, &stats, &hooks);
    stats.pvt_epochs += trk_pvt_epochs;
    stats.pvt_fixes = pvt_fix_counter_;
    stats.last_pvt = last_pvt_;
    stats.last_gps_week = latest_gps_week_;
    if (out_stats) *out_stats = stats;
    return rc;
}
