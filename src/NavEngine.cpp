#include "NavEngine.hpp"
#include "ObsPreprocessor.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "StartupManager.hpp"
#include "ConstellationManager.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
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

    std::string ntrip_status;
    net_if_.load_and_connect_ntrip("ntrip.conf", ntrip_status);
    if (ui_log_cb_) ui_log_cb_(ntrip_status);
    if (debug_log_cb_) debug_log_cb_(ntrip_status);

    return true;
}

void NavEngine::shutdown() {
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

    search_mgr_.manage_channel_handoffs(snap_, active_channels, free_channel, cmd_queue_, ui_log_cb_);
    return true;
}

void NavEngine::process_5hz_pvt(const std::vector<SatObservation>& pvt_obs,
                                uint64_t latched_epoch_ms,
                                int active_channels)
{
    if (pvt_obs.size() < 4) {
        last_pvt_.num_sats = (int)pvt_obs.size();
        static auto last_low_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
        auto now_low = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now_low - last_low_log).count() >= 3) {
            last_low_log = now_low;
            char low_buf[192];
            std::snprintf(low_buf, sizeof(low_buf),
                          "[DBG] No PVT fix: pvt_obs=%zu (<4), active_ch=%d",
                          pvt_obs.size(), active_channels);
            if (debug_log_cb_) debug_log_cb_(low_buf);
        }
        return;
    }

    PvtSolution candidate = PvtSolver::solve(pvt_obs, last_pvt_);
    if (!candidate.valid) {
        int gps_cnt = 0;
        for (const auto& o : pvt_obs) if (!o.is_sbas) gps_cnt++;
        bool pure_pdop_reject = (candidate.pdop >= 10.0 && candidate.pdop < 99.0);
        if (gps_cnt >= 4 && !pure_pdop_reject) consecutive_pvt_rejections_++;

        static auto last_rej_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
        auto now_rej = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now_rej - last_rej_log).count() >= 3) {
            last_rej_log = now_rej;
            char skip_buf[320];
            std::snprintf(skip_buf, sizeof(skip_buf),
                          "[DBG] PVT rejected: obs=%zu, gps=%d, sol_sats=%d (waas=%d), pdop=%.2f, streak=%d%s%s",
                          pvt_obs.size(), gps_cnt, candidate.num_sats, candidate.num_waas,
                          candidate.pdop, consecutive_pvt_rejections_,
                          g_obs_drop_diag.empty() ? "" : " | sat_gate_drops:",
                          g_obs_drop_diag.c_str());
            if (debug_log_cb_) debug_log_cb_(skip_buf);
        }
        if (!last_pvt_.valid) last_pvt_.num_sats = (int)pvt_obs.size();
        if (consecutive_pvt_rejections_ >= 40) {
            last_pvt_.valid = false;
            last_pvt_.vel_valid = false;
            last_pvt_.used_prns.clear();
            last_pvt_.num_sats = (int)pvt_obs.size();
            PvtSolver::reset_ekf();
            consecutive_pvt_rejections_ = 0;
            if (ui_log_cb_) ui_log_cb_("[-] WARNING: PVT Integrity lost. Resetting EKF & re-syncing channels.");
            if (debug_log_cb_) debug_log_cb_("[-] WARNING: PVT Integrity lost. Resetting EKF state.");
        }
        return;
    }

    consecutive_pvt_rejections_ = 0;
    bool first_fix = !(last_pvt_.valid && last_pvt_.rx_tow_sec > 0.0);

    if (std::fabs(candidate.latch_offset_ms) >= 1.5) {
        int64_t shift_ms = std::llround(candidate.latch_offset_ms);
        target_epoch_mod200_ = (uint64_t)(((int64_t)latched_epoch_ms + shift_ms) % 200 + 200) % 200;
    }

    if (candidate.vel_valid && std::fabs(candidate.clock_drift_ppb) < 5000.0) {
        if (!first_fix) {
            candidate.clock_drift_ppb = 0.85 * last_pvt_.clock_drift_ppb + 0.15 * candidate.clock_drift_ppb;
        }
    } else {
        candidate.clock_drift_ppb = last_pvt_.clock_drift_ppb;
    }

    if (latest_gps_week_ > 0 && last_pvt_.valid &&
        last_pvt_.rx_tow_sec > 600000.0 && candidate.rx_tow_sec < 4800.0) {
        latest_gps_week_ = (latest_gps_week_ + 1) & 0x3FF;
    }
    last_pvt_ = candidate;
    pvt_fix_counter_++;

    int leap_secs = 18;
    auto utc_params = ConstellationManager::getInstance().getUtc();
    if (utc_params.isValid && utc_params.dt_ls > 0) leap_secs = utc_params.dt_ls;

    if (latest_gps_week_ > 0 && last_pvt_.rx_tow_sec > 0.0) {
        bool was_jammed = pps_disc_.pps_jammed;
        double step_err_sec = 0.0;
        bool stepped = hal_time_discipline_pps_and_rtc(
            spc_fd_, &pps_disc_, latest_gps_week_,
            last_pvt_.rx_tow_sec, last_pvt_.clock_bias_m,
            last_pvt_.clock_drift_ppb, last_pvt_.pdop,
            leap_secs, snap_.epoch_counter_ms, latched_epoch_ms,
            &step_err_sec);

        if (!was_jammed && pps_disc_.pps_jammed) {
            if (ui_log_cb_) ui_log_cb_("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
            if (debug_log_cb_) debug_log_cb_("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
        }
        if (stepped) {
            char t_msg[128];
            std::snprintf(t_msg, sizeof(t_msg), "[+] Steered System & RTC Clock by %+.3f s to GPS UTC", step_err_sec);
            if (ui_log_cb_) ui_log_cb_(t_msg);
            if (debug_log_cb_) debug_log_cb_(t_msg);
        }
    }

    std::string prn_list;
    for (size_t i = 0; i < last_pvt_.used_prns.size(); ++i) {
        prn_list += (i == 0 ? "" : ",") + std::to_string(last_pvt_.used_prns[i]);
    }
    char pvt_log[320];
    double clk_bias_ms = (last_pvt_.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
    std::string iso_time = SystemUtils::gps_to_iso8601_ms(latest_gps_week_, last_pvt_.rx_tow_sec);
    std::snprintf(pvt_log, sizeof(pvt_log),
                  "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f) [%s]: Lat %.6f, Lon %.6f, Alt %.1f m | Spd: %.2f m/s, Hdg: %.1f°, VUp: %.2f m/s | ClkBias: %+.4f ms | Drift: %+.1f ppb | PRNs:[%s]",
                  last_pvt_.num_sats, last_pvt_.num_waas, last_pvt_.pdop,
                  iso_time.c_str(),
                  last_pvt_.lat_deg, last_pvt_.lon_deg, last_pvt_.alt_m,
                  last_pvt_.speed_mps, last_pvt_.heading_deg, last_pvt_.v_up_mps,
                  clk_bias_ms, last_pvt_.clock_drift_ppb, prn_list.c_str());
    if (debug_log_cb_) debug_log_cb_(pvt_log);

    net_if_.broadcast_pvt(last_pvt_, latest_gps_week_);
    if (first_fix && ui_log_cb_) {
        ui_log_cb_("[+] 3D NAVIGATION FIX LOCKED! (" + std::to_string(last_pvt_.num_sats) + " SVs)");
    }

    if ((first_fix || (pvt_fix_counter_ % 25 == 0)) && last_pvt_.pdop < 6.0) {
        HotStartNavState nvs = {};
        nvs.magic          = 0x484F5453;
        nvs.last_lat_deg   = last_pvt_.lat_deg;
        nvs.last_lon_deg   = last_pvt_.lon_deg;
        nvs.last_alt_m     = (float)last_pvt_.alt_m;
        nvs.tcxo_drift_ppb = (float)last_pvt_.clock_drift_ppb;
        if (latest_gps_week_ > 0) {
            uint32_t full_week = (latest_gps_week_ < 1024) ? (latest_gps_week_ + 2048) : latest_gps_week_;
            nvs.rtc_unix_sec = (uint32_t)(((int64_t)full_week * 604800LL) + (int64_t)last_pvt_.rx_tow_sec + 315964800LL - leap_secs);
        } else {
            nvs.rtc_unix_sec = (uint32_t)std::time(nullptr);
        }
        NvramStorage::save(nvs);
    }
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
