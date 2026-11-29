#include <cstdio>
#include <iostream>
#include <csignal>
#include <atomic>
#include <vector>
#include <deque>
#include <set>
#include <mutex>
#include <chrono>
#include <iomanip>
#include <fstream>
#include <cstdlib>
#include <ncurses.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <linux/rtc.h>

#include "spc.h"
#include "l1if_hal.h"
#include "tracking_ipc.h"
#include "version.hpp"
#include "PvtSolver.hpp"
#include "NavTypes.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "StartupManager.hpp"
#include "SearchManager.hpp"
#include "ChannelManager.hpp"
#include "NcursesDisplay.hpp"
#include "NetworkInterface.hpp"

static std::atomic<bool> g_running(true);
void sigint_handler(int) { g_running = false; }

static std::string get_log_path(const char *filename)
{
    const char *env = std::getenv("L1IF_LOG_DIR");
    std::string dir = (env && env[0]) ? env : "/tmp/l1if";
    mkdir(dir.c_str(), 0777);
    return dir + "/" + filename;
}

void write_debug_log(const std::string &message)
{
    static std::ofstream log_file(get_log_path("nav_debug.log"), std::ios_base::out | std::ios_base::app);
    static std::mutex log_mtx;
    std::lock_guard<std::mutex> lock(log_mtx);
    if (log_file.is_open())
    {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);

        if (!message.empty() && (message[0] == '-' || message.find('|') != std::string::npos))
        {
            log_file << message << "\n";
        }
        else
        {
            log_file << "[" << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S") << "] "
                     << message << "\n";
        }
        log_file.flush();
    }
}

int main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    int spc_fd = hal_spc_open();
    int shm_fd = shm_open("/l1if_telemetry", O_RDWR, 0666);
    if (shm_fd < 0)
    {
        std::cerr << "[-] Failed to open /dev/shm/l1if_telemetry. Is l1iftrkd running?\n";
        return 1;
    }
    auto *shm_block = (l1if_shm_block_t *)
        mmap(0, sizeof(l1if_shm_block_t),
             PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm_block == MAP_FAILED)
    {
        std::cerr << "[-] Failed to mmap /dev/shm/l1if_telemetry\n";
        return 1;
    }
    auto *ring_buffer      = &shm_block->telemetry;
    ipc_queue_t *cmd_queue = &shm_block->cmd_ring;

    NcursesDisplay display;
    if (!display.init())
    {
        std::cerr << "[-] Failed to initialize ncurses on /dev/tty\n";
        return 1;
    }
    int current_page = 1;

    std::string nav_log_path = get_log_path("nav_debug.log");
    FILE *log_fp1 = freopen(nav_log_path.c_str(), "a", stdout);
    FILE *log_fp2 = freopen(nav_log_path.c_str(), "a", stderr);
    (void)log_fp1;
    (void)log_fp2;
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    std::deque<std::string> sys_log;
    std::mutex log_mutex;
    auto push_log = [&](const std::string &msg)
    {
        std::lock_guard<std::mutex> lk(log_mutex);
        if (sys_log.size() >= 6)
            sys_log.pop_front();
        sys_log.push_back(msg);
    };

    SWV ver = Version::get();
    std::string ver_msg = "[+] Started " + std::string(ver.Name) +
                          " v" + std::to_string(ver.Major) + "." +
                          std::to_string(ver.Minor) + "." + std::to_string(ver.Patch) +
                          " [SW:" + std::string(ver.GitCI).substr(0, 8) +
                          " | DRV:" + std::string(ver.DrvGitCI).substr(0, 8) +
                          " | GW:" + std::string(ver.GwGitCI).substr(0, 16) + "]";
    push_log(ver_msg);
    Version::print();

    SearchManager search_mgr;
    ChannelManager chan_mgr;

    TrackingEpochSnapshot snap = {};
    chan_mgr.sync_on_startup(ring_buffer, snap);

    StartupContext boot_ctx = StartupManager::initialize([&](const std::string &m)
                                                         {
        push_log(m);
        write_debug_log(m); });

    StartMode start_mode = boot_ctx.mode;
    uint32_t latest_gps_week = boot_ctx.restored_gps_week;
    PvtSolution last_pvt = boot_ctx.initial_pvt_seed;
    uint64_t target_epoch_mod200 = 0;
    uint64_t pvt_fix_counter = 0;
    int consecutive_pvt_rejections = 0;
    hal_pps_discipliner_t pps_disc;
    hal_pps_init(&pps_disc);

    std::function<void(const std::string &)> push_log_func = push_log;
    std::function<void(const std::string &)> write_debug_func = write_debug_log;

    search_mgr.set_receiver_state(last_pvt);

    NetworkInterface net_if;
    if (net_if.init_udp_broadcast(16368))
    {
        push_log("[+] UDP Broadcaster initialized (PVT:16368 | Raw1kHz:16369)");
    }
    if (net_if.init_c2_listener(16367))
    {
        push_log("[+] UDP C2 Command Listener active on port 16367");
    }
    else
    {
        push_log("[-] UDP Broadcaster failed to initialize");
    }
    // Optional RTK/NTRIP Partition (Loaded from ntrip.conf, disabled by default for DO-229E)
    {
        std::string ntrip_status;
        net_if.load_and_connect_ntrip("ntrip.conf", ntrip_status);
        push_log(ntrip_status);
        write_debug_log(ntrip_status);
    }

    while (g_running)
    {
        // === INSERT PERIODIC DATA PULL HERE ===
        std::vector<uint16_t> rtcm_msgs;
        int ntrip_bytes = net_if.poll_ntrip(rtcm_msgs);
        if (ntrip_bytes > 0)
        {
            for (uint16_t mt : rtcm_msgs)
            {
                if (net_if.get_rtcm_frame_count() <= 15)
                {
                    push_log("[RTCM] Valid RTCMv3 Message Type " + std::to_string(mt) + 
                             " (Total: " + std::to_string(net_if.get_rtcm_frame_count()) + ")");
                }
            }
        }

        std::set<uint8_t> currently_tracked;
        for (int c = 0; c < NUM_CHANNELS; c++)
        {
            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn > 0)
            {
                currently_tracked.insert(snap.channels[c].prn);
            }
        }
        search_mgr.set_receiver_state(last_pvt, currently_tracked);

        bool has_stable_fix = last_pvt.valid && (last_pvt.num_sats >= 5);
        search_mgr.update_paradigm(has_stable_fix, push_log_func, write_debug_func);

        bool got_data = false;
        bool trigger_5hz_pvt = false;
        uint64_t latched_epoch_ms = 0;
        std::vector<SatObservation> pvt_obs;

        net_if.poll_c2_commands(
            spc_fd, cmd_queue,
            [&](const std::string &cmd) {
                if (cmd == "SCAN") {
                    search_mgr.trigger_open_sky_scan(push_log_func, write_debug_func);
                } else if (cmd == "DUMP") {
                    int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
                    (void)ret;
                    push_log("[C2] Triggered 1000-epoch CSV dump");
                } else if (cmd == "RAW ON") {
                    net_if.set_raw_stream_enabled(true);
                    push_log("[C2] 1 kHz Raw Stream ENABLED on UDP 16369");
                } else if (cmd == "RAW OFF") {
                    net_if.set_raw_stream_enabled(false);
                    push_log("[C2] 1 kHz Raw Stream DISABLED");
                }
            },
            push_log_func);

        while (ring_buffer->pop(snap))
        {
            got_data = true;
            net_if.broadcast_raw_snapshot(snap);
            chan_mgr.process_1ms_epoch(snap, write_debug_func);

            // Gate measurement harvest on the exact 200 ms (5 Hz) hardware boundary
            if ((snap.epoch_counter_ms % 200) == target_epoch_mod200)
            {
                pvt_obs = chan_mgr.collect_pvt_observations(snap, write_debug_func);
                latched_epoch_ms = snap.epoch_counter_ms;
                trigger_5hz_pvt = true;
            }
        }

        if (got_data)
        {
            int active_channels = 0;
            int free_channel = -1;

            std::array<ChannelUiSnapshot, NUM_CHANNELS> ui_chans;
            {
                std::lock_guard<std::mutex> cd_lk(search_mgr.get_cooldown_mutex());
                ui_chans = chan_mgr.update_and_get_ui(
                    snap, search_mgr.get_masked_prns(), search_mgr.get_cooldowns(),
                    cmd_queue, active_channels, free_channel,
                    latest_gps_week, push_log_func, write_debug_func);
            }

            // 5 Hz (200 ms) DO-229E PVT Solver & NVRAM Auto-save
            if (trigger_5hz_pvt)
            {
                if (pvt_obs.size() >= 4)
                {
                    PvtSolution candidate = PvtSolver::solve(pvt_obs, last_pvt);
                    if (candidate.valid)
                    {
                        consecutive_pvt_rejections = 0;
                        bool first_fix = !(last_pvt.valid && last_pvt.rx_tow_sec > 0.0);

                        // Keep hardware 200 ms harvest phase aligned within +/- 1.5 ms of GPS grid
                        if (std::fabs(candidate.latch_offset_ms) >= 1.5)
                        {
                            int64_t shift_ms = std::llround(candidate.latch_offset_ms);
                            target_epoch_mod200 = (uint64_t)(((int64_t)latched_epoch_ms + shift_ms) % 200 + 200) % 200;
                        }

                        // --- 1. Smooth Live TCXO Clock Drift (ppb) from Doppler WLS ---
                        if (candidate.vel_valid && std::fabs(candidate.clock_drift_ppb) < 5000.0)
                        {
                            if (!first_fix)
                            {
                                candidate.clock_drift_ppb = 0.85 * last_pvt.clock_drift_ppb + 0.15 * candidate.clock_drift_ppb;
                            }
                        }
                        else
                        {
                            candidate.clock_drift_ppb = last_pvt.clock_drift_ppb;
                        }
                        // Auto-advance GPS week on Saturday->Sunday TOW rollover before Subframe 1 arrives
                        if (latest_gps_week > 0 && last_pvt.valid &&
                            last_pvt.rx_tow_sec > 600000.0 && candidate.rx_tow_sec < 4800.0)
                        {
                            latest_gps_week = (latest_gps_week + 1) & 0x3FF;
                        }
                        last_pvt = candidate;
                        pvt_fix_counter++;

                        // --- 2. Discipline System Clock & MAX31343 RTC to GPS UTC ---
                        if (latest_gps_week > 0 && last_pvt.rx_tow_sec > 0.0)
                        {
                            int leap_secs = 18;
                            auto utc_params = ConstellationManager::getInstance().getUtc();
                            if (utc_params.isValid && utc_params.dt_ls > 0)
                                leap_secs = utc_params.dt_ls;

                            bool was_jammed = pps_disc.pps_jammed;
                            double step_err_sec = 0.0;
                            bool stepped = hal_time_discipline_pps_and_rtc(
                                spc_fd, &pps_disc, latest_gps_week,
                                last_pvt.rx_tow_sec, last_pvt.clock_bias_m,
                                last_pvt.clock_drift_ppb, last_pvt.pdop,
                                leap_secs, snap.epoch_counter_ms, latched_epoch_ms,
                                &step_err_sec);

                            if (!was_jammed && pps_disc.pps_jammed)
                            {
                                push_log("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
                                write_debug_log("[+] Hardware 1PPS jam-synced to GPS UTC second rollover");
                            }
                            if (stepped)
                            {
                                char t_msg[128];
                                snprintf(t_msg, sizeof(t_msg), "[+] Steered System & RTC Clock by %+.3f s to GPS UTC", step_err_sec);
                                push_log(t_msg);
                                write_debug_log(t_msg);
                            }
                        }

                        std::string prn_list = "";
                        for (size_t i = 0; i < last_pvt.used_prns.size(); ++i) {
                            prn_list += (i == 0 ? "" : ",") + std::to_string(last_pvt.used_prns[i]);
                        }
                        char pvt_log[320];
                        double clk_bias_ms = (last_pvt.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
                        std::string iso_time = SystemUtils::gps_to_iso8601_ms(latest_gps_week, last_pvt.rx_tow_sec);
                        snprintf(pvt_log, sizeof(pvt_log),
                                 "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f) [%s]: Lat %.6f, Lon %.6f, Alt %.1f m | Spd: %.2f m/s, Hdg: %.1f°, VUp: %.2f m/s | ClkBias: %+.4f ms | Drift: %+.1f ppb | PRNs:[%s]",
                                 last_pvt.num_sats, last_pvt.num_waas, last_pvt.pdop,
                                 iso_time.c_str(),
                                 last_pvt.lat_deg, last_pvt.lon_deg, last_pvt.alt_m,
                                 last_pvt.speed_mps, last_pvt.heading_deg, last_pvt.v_up_mps,
                                 clk_bias_ms, last_pvt.clock_drift_ppb, prn_list.c_str());
                        write_debug_log(pvt_log);

                        // Fire the 5 Hz EKF state over the network
                        net_if.broadcast_pvt(last_pvt, latest_gps_week);

                        if (first_fix)
                            push_log("[+] 3D NAVIGATION FIX LOCKED! (" + std::to_string(last_pvt.num_sats) + " SVs)");

                        // --- 3. Auto-save good fix + live TCXO drift to NVRAM (throttled to every 25 fixes = 5 sec) ---
                        if ((first_fix || (pvt_fix_counter % 25 == 0)) && last_pvt.pdop < 6.0)
                        {
                            HotStartNavState nvs = {};
                            nvs.magic = 0x484F5453;
                            nvs.last_lat_deg = last_pvt.lat_deg;
                            nvs.last_lon_deg = last_pvt.lon_deg;
                            nvs.last_alt_m = (float)last_pvt.alt_m;
                            nvs.tcxo_drift_ppb = (float)last_pvt.clock_drift_ppb;

                            int leap_secs = 18;
                            auto utc = ConstellationManager::getInstance().getUtc();
                            if (utc.isValid && utc.dt_ls > 0)
                                leap_secs = utc.dt_ls;

                            if (latest_gps_week > 0)
                            {
                                uint32_t full_week = (latest_gps_week < 1024) ? (latest_gps_week + 2048) : latest_gps_week;
                                nvs.rtc_unix_sec = (uint32_t)(((int64_t)full_week * 604800LL) + (int64_t)last_pvt.rx_tow_sec + 315964800LL - leap_secs);
                            }
                            else
                            {
                                nvs.rtc_unix_sec = (uint32_t)std::time(nullptr);
                            }
                            NvramStorage::save(nvs);
                        }
                    }
                    else
                    {
                        int gps_cnt = 0;
                        for (const auto& o : pvt_obs) if (!o.is_sbas) gps_cnt++;
                        bool pure_pdop_reject = (candidate.pdop >= 10.0 && candidate.pdop < 99.0);
                        if (gps_cnt >= 4 && !pure_pdop_reject) consecutive_pvt_rejections++;
                        static auto last_rej_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
                        auto now_rej = std::chrono::steady_clock::now();
                        if (std::chrono::duration_cast<std::chrono::seconds>(now_rej - last_rej_log).count() >= 3)
                        {
                            last_rej_log = now_rej;
                            extern std::string g_obs_drop_diag;
                            char skip_buf[320];
                            std::snprintf(skip_buf, sizeof(skip_buf),
                                          "[DBG] PVT rejected: obs=%zu, gps=%d, sol_sats=%d (waas=%d), pdop=%.2f, streak=%d%s%s",
                                          pvt_obs.size(), gps_cnt, candidate.num_sats, candidate.num_waas,
                                          candidate.pdop, consecutive_pvt_rejections,
                                          g_obs_drop_diag.empty() ? "" : " | sat_gate_drops:",
                                          g_obs_drop_diag.c_str());
                            write_debug_log(skip_buf);
                        }
                        if (!last_pvt.valid) {
                            last_pvt.num_sats = (int)pvt_obs.size();
                        }
                        if (consecutive_pvt_rejections >= 40) // 8 seconds at 5 Hz
                        {
                            last_pvt.valid = false;
                            last_pvt.vel_valid = false;
                            last_pvt.used_prns.clear();
                            last_pvt.num_sats = (int)pvt_obs.size();
                            PvtSolver::reset_ekf();
                            consecutive_pvt_rejections = 0;
                            push_log("[-] WARNING: PVT Integrity lost. Resetting EKF & re-syncing channels.");
                            write_debug_log("[-] WARNING: PVT Integrity lost. Resetting EKF state.");
                        }
                    }
                }
                else
                {
                    last_pvt.num_sats = (int)pvt_obs.size();
                    static auto last_low_log = std::chrono::steady_clock::now() - std::chrono::seconds(10);
                    auto now_low = std::chrono::steady_clock::now();
                    if (std::chrono::duration_cast<std::chrono::seconds>(now_low - last_low_log).count() >= 3)
                    {
                        last_low_log = now_low;
                        char low_buf[192];
                        std::snprintf(low_buf, sizeof(low_buf),
                                      "[DBG] No PVT fix: pvt_obs=%zu (<4), active_ch=%d",
                                      pvt_obs.size(), active_channels);
                        write_debug_log(low_buf);
                    }
                }
            }

            // Ncurses Rendering
            {
                std::lock_guard<std::mutex> lk(log_mutex);
                if (current_page == 2)
                {
                    display.render_page2(snap.epoch_counter_ms, last_pvt);
                }
                else if (current_page == 3)
                {
                    int active_gps = 0, active_waas = 0;
                    for (int c = 0; c < NUM_CHANNELS; c++)
                    {
                        if (snap.channels[c].state != TrackingState::IDLE)
                        {
                            if (snap.channels[c].prn <= 32)
                                active_gps++;
                            else
                                active_waas++;
                        }
                    }
                    double current_tow = (latest_gps_week > 0 && last_pvt.valid) ? last_pvt.rx_tow_sec : 0.0;
                    display.render_page3(search_mgr.get_targets(), ui_chans, active_gps, active_waas, last_pvt, current_tow);
                }
                else
                {
                    display.render(snap.epoch_counter_ms, start_mode, search_mgr.get_paradigm(),
                                   search_mgr.is_scanning(), latest_gps_week, last_pvt, ui_chans, sys_log,
                                   ver, search_mgr.get_search_ms());
                }
            }

            // Dynamic 8-Channel Re-Acquisition & Handoff
            search_mgr.manage_channel_handoffs(snap, active_channels, free_channel, cmd_queue, push_log_func);
        }

        // --- KEY COMMAND DISPATCH ---
        int key = getch();
        if (key == 'q' || key == 'Q')
        {
            g_running = false;
        }
        else if (key == '1')
        {
            if (current_page != 1)
                clear();
            current_page = 1;
            push_log("[*] Switched to Page 1: Main Dashboard");
        }
        else if (key == '2')
        {
            if (current_page != 2)
                clear();
            current_page = 2;
            push_log("[*] Switched to Page 2: Integrity & Metrics");
        }
        else if (key == '3')
        {
            if (current_page != 3)
                clear();
            current_page = 3;
            push_log("[*] Switched to Page 3: Constellation Map");
        }
        else if (key == 'd' || key == 'D')
        {
            int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
            (void)ret;
            push_log("[*] DIAGNOSTIC: Triggered 1000-epoch CSV dump on active channels");
        }
        else if (key == 's' || key == 'S')
        {
            search_mgr.trigger_open_sky_scan(push_log_func, write_debug_func);
        }
        else if (key == 'm' || key == 'M')
        {
            search_mgr.cycle_search_ms();
            push_log("[*] Search Integration Window set to " + std::to_string(search_mgr.get_search_ms()) + " ms");
        }
        else if (key == 'r' || key == 'R')
        {
            bool en = net_if.toggle_raw_stream();
            push_log(std::string("[*] 1 kHz RFE_Header_t Raw Stream (UDP 16369): ") + (en ? "ENABLED" : "DISABLED"));
        }
        else if (key == '7')
        {
            EepromStorage::getInstance().purge_ephemeris();
            start_mode = StartMode::WARM;
            push_log("[*] PURGE LEVEL 1: Ephemeris wiped. Downgrading to WARM start.");
        }
        else if (key == '8')
        {
            EepromStorage::getInstance().purge_ephemeris();
            EepromStorage::getInstance().purge_almanac();
            start_mode = StartMode::MILD;
            push_log("[*] PURGE LEVEL 2: Almanac & Ephemeris wiped. Downgrading to MILD start.");
        }
        else if (key == '9')
        {
            EepromStorage::getInstance().purge_ephemeris();
            EepromStorage::getInstance().purge_almanac();
            NvramStorage::purge();
            start_mode = StartMode::COLD;
            push_log("[*] PURGE LEVEL 3: All data wiped. Downgrading to COLD start.");
        }

        usleep(20000); // 50 Hz UI/RingBuffer poll
    }

    display.shutdown();
    munmap(shm_block, sizeof(l1if_shm_block_t));
    close(shm_fd);
    hal_spc_close(spc_fd);

    return 0;
}