#include <iostream>
#include <csignal>
#include <atomic>
#include <vector>
#include <deque>
#include <set>
#include <map>
#include <mutex>
#include <thread>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <ncurses.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <cmath>

#include "tracking_ipc.h"
#include "version.hpp"
#include "AcqEng.h"
#include "PvtSolver.hpp"
#include "NavTypes.hpp"
#include "NvramStorage.h"
#include "EepromStorage.hpp"
#include "StartupManager.hpp"
#include "SearchManager.hpp"
#include "ChannelManager.hpp"
#include "NcursesDisplay.hpp"

static std::atomic<bool> g_running(true);
static std::mutex g_acquisition_mutex;
void sigint_handler(int) { g_running = false; }

// Prints timestamped line to stdout (which is redirected to nav_debug.log)
void write_debug_log(const std::string& message) {
    static std::ofstream log_file("nav_debug.log", std::ios_base::out | std::ios_base::app);
    static std::mutex log_mtx;
    std::lock_guard<std::mutex> lock(log_mtx);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);
        
        // Preserve table alignment for divider/row lines
        if (!message.empty() && (message[0] == '-' || message.find('|') != std::string::npos)) {
            log_file << message << "\n";
        } else {
            log_file << "[" << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S") << "] " 
                     << message << "\n";
        }
        log_file.flush();
    }
}

int main(int argc, char* argv[]) {
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    int shm_fd = shm_open("/l1if_telemetry", O_RDWR, 0666);
    if (shm_fd < 0) {
        std::cerr << "[-] Failed to open /dev/shm/l1if_telemetry. Is L1IFTrkd running?\n";
        return 1;
    }
    auto* ring_buffer = (SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>*)
        mmap(0, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>), 
             PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);

    ipc_queue_t* cmd_queue = ipc_queue_create(sizeof(ChannelControlCommand), 10);
    if (!cmd_queue) return 1;

    // --- NON-BLOCKING BIDIRECTIONAL UDP TRANSCEIVER ---
    int udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_sock >= 0) {
        int broadcast = 1;
        setsockopt(udp_sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
        fcntl(udp_sock, F_SETFL, O_NONBLOCK);

        sockaddr_in rx_addr{};
        rx_addr.sin_family = AF_INET;
        rx_addr.sin_addr.s_addr = INADDR_ANY;
        rx_addr.sin_port = htons(9998);
        bind(udp_sock, (struct sockaddr*)&rx_addr, sizeof(rx_addr));
    }
    sockaddr_in tx_addr{};
    tx_addr.sin_family = AF_INET;
    tx_addr.sin_port = htons(9999);
    inet_pton(AF_INET, "255.255.255.255", &tx_addr.sin_addr);

    NcursesDisplay display;
    if (!display.init()) {
        std::cerr << "[-] Failed to initialize ncurses on /dev/tty\n";
        return 1;
    }
    int current_page = 1;

    FILE* log_fp1 = freopen("nav_debug.log", "a", stdout);
    FILE* log_fp2 = freopen("nav_debug.log", "a", stderr);
    (void)log_fp1; (void)log_fp2;
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    std::deque<std::string> sys_log;
    std::mutex log_mutex;
    auto push_log = [&](const std::string& msg) {
        std::lock_guard<std::mutex> lk(log_mutex);
        if (sys_log.size() >= 6) sys_log.pop_front();
        sys_log.push_back(msg);
    };

    SWV ver = Version::get();
    push_log("[+] Started " + std::string(ver.Name) + 
             " v" + std::to_string(ver.Major) + "." + 
             std::to_string(ver.Minor) + "." + std::to_string(ver.Patch) + 
             " [Git: " + std::string(ver.GitCI) + " | " + std::string(ver.BuildDate) + "]");

    SearchManager search_mgr;
    ChannelManager chan_mgr;
    AcquisitionEngine acq_eng;

    std::set<uint8_t> masked_prns;
    std::map<uint8_t, std::chrono::steady_clock::time_point> prn_cooldowns;
    std::mutex cooldown_mtx;
    size_t next_target_idx = 0;

    TrackingEpochSnapshot snap = {};
    chan_mgr.sync_on_startup(ring_buffer, snap);

    // Evaluate Startup State (COLD, MILD, WARM, HOT)
    StartupContext boot_ctx = StartupManager::initialize([&](const std::string& m) {
        push_log(m);
        write_debug_log(m);
    });

    StartMode start_mode = boot_ctx.mode;
    uint32_t latest_gps_week = boot_ctx.restored_gps_week;
    PvtSolution last_pvt = boot_ctx.initial_pvt_seed;
    uint64_t last_pvt_epoch = 0;
    int consecutive_pvt_rejections = 0;

    std::function<void(const std::string&)> push_log_func = push_log;
    std::function<void(const std::string&)> write_debug_func = write_debug_log;

    // Seed SearchManager with our NVRAM position right at boot!
    search_mgr.set_receiver_state(last_pvt);

    while (g_running) {
        std::set<uint8_t> currently_tracked;
        for (int c = 0; c < NUM_CHANNELS; c++) {
            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn > 0) {
                currently_tracked.insert(snap.channels[c].prn);
            }
        }
        search_mgr.set_receiver_state(last_pvt, currently_tracked);

        bool has_stable_fix = last_pvt.valid && (last_pvt.num_sats >= 5);
        search_mgr.update_paradigm(has_stable_fix, push_log_func, write_debug_func);

        bool got_data = false;
        while (ring_buffer->pop(snap)) {
            got_data = true;
            chan_mgr.process_1ms_epoch(snap, write_debug_func);
        }

        if (got_data) {
            int active_channels = 0;
            int free_channel = -1;
            
            std::array<ChannelUiSnapshot, NUM_CHANNELS> ui_chans;
            {
                std::lock_guard<std::mutex> cd_lk(cooldown_mtx);
                ui_chans = chan_mgr.update_and_get_ui(
                    snap, masked_prns, prn_cooldowns, cmd_queue, active_channels, free_channel,
                    latest_gps_week, push_log_func, write_debug_func);
            }

            // 1 Hz PVT Solver & NVRAM Auto-save
            if (snap.epoch_counter_ms - last_pvt_epoch >= 1000) {
                last_pvt_epoch = snap.epoch_counter_ms;
                auto pvt_obs = chan_mgr.collect_pvt_observations(snap, write_debug_func);

                if (pvt_obs.size() >= 4) {
                    PvtSolution candidate = PvtSolver::solve(pvt_obs, last_pvt);
                    if (candidate.valid) {
                        consecutive_pvt_rejections = 0;
                        bool first_fix = !(last_pvt.valid && last_pvt.rx_tow_sec > 0.0);
                        last_pvt = candidate;

                        char pvt_log[160];
                        double clk_bias_ms = (last_pvt.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
                        snprintf(pvt_log, sizeof(pvt_log),
                            "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f): Lat %.6f, Lon %.6f, Alt %.1f m | ClkBias: %+.4f ms",
                            last_pvt.num_sats, last_pvt.num_waas, last_pvt.pdop,
                            last_pvt.lat_deg, last_pvt.lon_deg, last_pvt.alt_m, clk_bias_ms);
                        write_debug_log(pvt_log);

                        if (first_fix) push_log("[+] 3D NAVIGATION FIX LOCKED! (" + std::to_string(last_pvt.num_sats) + " SVs)");

                        // Auto-save good fix to NVRAM
                        HotStartNavState nvs = {};
                        nvs.magic = 0x484F5453;
                        nvs.last_lat_deg = last_pvt.lat_deg;
                        nvs.last_lon_deg = last_pvt.lon_deg;
                        nvs.last_alt_m   = (float)last_pvt.alt_m;
                        
                        // --- CALCULATE TRUE UNIX TIME USING LIVE LEAP SECONDS ---
                        int leap_secs = 18;
                        auto utc = ConstellationManager::getInstance().getUtc();
                        if (utc.isValid) leap_secs = utc.dt_ls;
                        
                        if (latest_gps_week > 0) {
                            // GPS Epoch is Jan 6, 1980 (315964800 Unix Time)
                            nvs.rtc_unix_sec = (uint32_t)((latest_gps_week * 604800) + last_pvt.rx_tow_sec + 315964800 - leap_secs);
                        } else {
                            nvs.rtc_unix_sec = (uint32_t)std::time(nullptr);
                        }
                        // --------------------------------------------------------
                        
                        NvramStorage::save(nvs);
                        /*
                        // Auto-save good fix to NVRAM
                        HotStartNavState nvs = {};
                        nvs.magic = 0x484F5453;
                        nvs.last_lat_deg = last_pvt.lat_deg;
                        nvs.last_lon_deg = last_pvt.lon_deg;
                        nvs.last_alt_m   = (float)last_pvt.alt_m;
                        nvs.rtc_unix_sec = (uint32_t)std::time(nullptr);
                        NvramStorage::save(nvs); */

                    } else {
                        consecutive_pvt_rejections++;
                        last_pvt.num_sats = (int)pvt_obs.size();
                        if (consecutive_pvt_rejections >= 8) {
                            consecutive_pvt_rejections = 0;
                            last_pvt.rx_tow_sec = 0.0; // Revert to prior position seed without erasing seed Lat/Lon
                            push_log("[!] PVT diverged. Re-aligning bit/frame sync...");
                            chan_mgr.soft_resync_all();
                        }
                    }
                } else {
                    last_pvt.num_sats = (int)pvt_obs.size();
                }
            }

            // Ncurses Rendering
            {
                std::lock_guard<std::mutex> lk(log_mutex);
                if (current_page == 2) {
                    display.render_page2(snap.epoch_counter_ms, last_pvt);
                } else if (current_page == 3) {
                    int active_gps = 0, active_waas = 0;
                    for (int c = 0; c < NUM_CHANNELS; c++) {
                        if (snap.channels[c].state != TrackingState::IDLE) {
                            if (snap.channels[c].prn <= 32) active_gps++;
                            else active_waas++;
                        }
                    }
                    double current_tow = (latest_gps_week > 0 && last_pvt.valid) ? last_pvt.rx_tow_sec : 0.0;
                    display.render_page3(search_mgr.get_targets(), ui_chans, active_gps, active_waas, last_pvt, current_tow);
                } else {
                    display.render(snap.epoch_counter_ms, start_mode, search_mgr.get_paradigm(),
                        search_mgr.is_scanning(), latest_gps_week, last_pvt, ui_chans, sys_log,
                        ver, search_mgr.get_search_ms());
                }
            }

            // 5. Dynamic 8-Channel Re-Acquisition (Streams & verifies candidates live even during scans!)
            auto targets = search_mgr.get_targets();
            if (active_channels < NUM_CHANNELS && !targets.empty() && free_channel != -1) {
                if (g_acquisition_mutex.try_lock()) {
                    int active_gps = 0;
                    int active_waas = 0;
                    for (int c = 0; c < NUM_CHANNELS; c++) {
                        if (snap.channels[c].state != TrackingState::IDLE) {
                            if (snap.channels[c].prn >= 1 && snap.channels[c].prn <= 32) active_gps++;
                            else if (snap.channels[c].prn >= 120) active_waas++;
                        }
                    }

                    SeedTarget t{};
                    bool eligible = false;
                    int assigned_ch = -1;

                    {
                        std::lock_guard<std::mutex> cd_lk(cooldown_mtx);
                        for (size_t i = 0; i < targets.size(); i++) {
                            t = targets[next_target_idx % targets.size()];
                            next_target_idx = (next_target_idx + 1) % targets.size();

                            if (masked_prns.count(t.prn)) continue;
                            if (prn_cooldowns.count(t.prn)) {
                                auto el = std::chrono::duration_cast<std::chrono::seconds>(
                                    std::chrono::steady_clock::now() - prn_cooldowns[t.prn]).count();
                                //if (el < 60) continue; 
                                if (el < 25) continue; 
                            }

                            bool already_tracked = false;
                            for (int c = 0; c < NUM_CHANNELS; c++) {
                                if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == t.prn) {
                                    already_tracked = true;
                                    break;
                                }
                            }
                            if (already_tracked) continue;

                            if (t.prn >= 120) {
                                if (snap.channels[7].state == TrackingState::IDLE) {
                                    assigned_ch = 7;
                                    eligible = true;
                                    break;
                                } else if (snap.channels[6].state == TrackingState::IDLE && (active_gps < 7 || active_waas < 1)) {
                                    assigned_ch = 6;
                                    eligible = true;
                                    break;
                                }
                            } else {
                                for (int c = 0; c < 6; c++) {
                                    if (snap.channels[c].state == TrackingState::IDLE) {
                                        assigned_ch = c;
                                        eligible = true;
                                        break;
                                    }
                                }
                                if (eligible) break;

                                if (active_gps >= 5 && snap.channels[6].state == TrackingState::IDLE) {
                                    assigned_ch = 6;
                                    eligible = true;
                                    break;
                                }
                            }
                        }

                        if (eligible && assigned_ch != -1) {
                            prn_cooldowns[t.prn] = std::chrono::steady_clock::now();
                        }
                    }

                    if (eligible && assigned_ch != -1) {
                        push_log("[*] Verifying target PRN " + std::to_string(t.prn) + " for CH " + std::to_string(assigned_ch) + "...");

                        std::thread([t, assigned_ch, &acq_eng, cmd_queue, push_log_func, &prn_cooldowns, &cooldown_mtx]() {
                            AcquisitionResult fft_res = {false, t.prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
                            {
                                // Hold get_hw_mutex() across BOTH /dev/uio_snap capture AND /dev/uio0 FFT
                                // so rxsh and SearchManager never collide on the hardware FFT registers!
                                std::lock_guard<std::mutex> hw_lock(SearchManager::get_hw_mutex());
                                int snap_fd = open("/dev/uio_snap", O_RDWR);
                                if (snap_fd >= 0) {
                                    auto bb = acq_eng.capture_baseband(snap_fd, 2);
                                    close(snap_fd);

                                    if (!bb.empty()) {
                                        int c_bin = std::round(t.doppler_hz / 500.0);
                                        // 1. Try center bin with 100 Hz Vernier refinement
                                        fft_res = acq_eng.acquire_target(t.prn, c_bin, c_bin, bb, 2);
                                        // 2. If satellite Doppler drifted by 1 bin since scan, check adjacent bins with Vernier!
                                        if (!fft_res.found) {
                                            auto r_minus = acq_eng.acquire_target(t.prn, c_bin - 1, c_bin - 1, bb, 2);
                                            auto r_plus  = acq_eng.acquire_target(t.prn, c_bin + 1, c_bin + 1, bb, 2);
                                            if (r_minus.found && (!r_plus.found || r_minus.snr >= r_plus.snr)) {
                                                fft_res = r_minus;
                                            } else if (r_plus.found) {
                                                fft_res = r_plus;
                                            }
                                        }
                                    }
                                }
                            }

                            if (fft_res.found) {
                                ChannelControlCommand cmd = {
                                    .channel_idx           = (uint8_t)assigned_ch,
                                    .target_prn            = t.prn,
                                    .enable                = true,
                                    .seed_doppler_hz       = fft_res.doppler_hz,
                                    .seed_code_phase_chips = fft_res.code_phase,
                                    .force_reacquire       = true
                                };
                                ipc_queue_send(cmd_queue, &cmd, 100);
                                push_log_func("[+] Handoff: PRN " + std::to_string(t.prn) + " -> CH " + std::to_string(assigned_ch));
                            } else {
                                // Only cooldown for 15s (instead of 60s) if verification missed so we retry soon
                                {
                                    std::lock_guard<std::mutex> cd_lk(cooldown_mtx);
                                    prn_cooldowns[t.prn] = std::chrono::steady_clock::now() - std::chrono::seconds(45);
                                }
                                push_log_func("[-] Verification failed: PRN " + std::to_string(t.prn) + " peak lost");
                            }
                            g_acquisition_mutex.unlock();
                        }).detach();
                    } else {
                        g_acquisition_mutex.unlock();
                    }
                }
            }
        }

        // --- KEY COMMAND DISPATCH ---
        int key = getch();
        if (key == 'q' || key == 'Q') {
            g_running = false;
        } else if (key == '1') {
            if (current_page != 1) clear();
            current_page = 1;
            push_log("[*] Switched to Page 1: Main Dashboard");
        } else if (key == '2') {
            if (current_page != 2) clear();
            current_page = 2;
            push_log("[*] Switched to Page 2: Integrity & Metrics");
        } else if (key == '3') {
            if (current_page != 3) clear();
            current_page = 3;
            push_log("[*] Switched to Page 3: Constellation Map");
        } else if (key == 'd' || key == 'D') {
            int ret = std::system("killall -USR1 l1iftrkd 2>/dev/null");
            (void)ret;
            push_log("[*] DIAGNOSTIC: Triggered 1000-epoch CSV dump on active channels");
        } else if (key == 's' || key == 'S') {
            search_mgr.trigger_open_sky_scan(push_log_func, write_debug_func);
        } else if (key == 'm' || key == 'M') {
            search_mgr.cycle_search_ms();
            push_log("[*] Search Integration Window set to " + std::to_string(search_mgr.get_search_ms()) + " ms");
        } else if (key == '7') {
            EepromStorage::getInstance().purge_ephemeris();
            start_mode = StartMode::WARM;
            push_log("[*] PURGE LEVEL 1: Ephemeris wiped. Downgrading to WARM start.");
        } else if (key == '8') {
            EepromStorage::getInstance().purge_ephemeris();
            EepromStorage::getInstance().purge_almanac();
            start_mode = StartMode::MILD;
            push_log("[*] PURGE LEVEL 2: Almanac & Ephemeris wiped. Downgrading to MILD start.");
        } else if (key == '9') {
            EepromStorage::getInstance().purge_ephemeris();
            EepromStorage::getInstance().purge_almanac();
            NvramStorage::purge();
            start_mode = StartMode::COLD;
            push_log("[*] PURGE LEVEL 3: All data wiped. Downgrading to COLD start.");
        }

        usleep(20000); // 50 Hz UI/RingBuffer poll
    }

    display.shutdown();
    if (udp_sock >= 0) close(udp_sock);
    ipc_queue_destroy(cmd_queue);
    munmap(ring_buffer, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>));
    close(shm_fd);
    
    return 0;
}