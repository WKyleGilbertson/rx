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
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <cmath>
#include <cstdlib>

#include "tracking_ipc.h"
#include "version.hpp"
#include "AcqEng.h"
#include "PvtSolver.hpp"
#include "NavTypes.hpp"
#include "SearchManager.hpp"
#include "ChannelManager.hpp"
#include "NcursesDisplay.hpp"

static std::atomic<bool> g_running(true);
static std::mutex g_acquisition_mutex;
void sigint_handler(int) { g_running = false; }

void write_debug_log(const std::string& msg) {
    static std::ofstream debug_file("nav_debug.log", std::ios::app);
    static std::mutex log_mtx;
    
    std::lock_guard<std::mutex> lock(log_mtx);
    if (!debug_file.is_open()) {
        debug_file.open("nav_debug.log", std::ios::app);
    }
    
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    char time_str[32];
    std::strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", std::localtime(&tt));
    
    if (!msg.empty() && (msg[0] == '-' || msg.find('|') != std::string::npos)) {
        debug_file << msg << "\n";
    } else {
        debug_file << "[" << time_str << "] " << msg << "\n";
    }
    
    debug_file.flush();
}

int main() {
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    int shm_fd = shm_open("/l1if_telemetry", O_RDWR, 0666);
    if (shm_fd < 0) {
        std::cerr << "[-] Failed to open /dev/shm/l1if_telemetry. Is l1iftrkd running?\n";
        return 1;
    }
    auto* ring_buffer = (SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>*)
        mmap(0, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>),
             PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);

    ipc_queue_t* cmd_queue = ipc_queue_create(sizeof(ChannelControlCommand), 10);
    if (!cmd_queue) return 1;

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
    std::string ver_msg = "[+] Started " + std::string(ver.Name) + 
                          " v" + std::to_string(ver.Major) + "." + 
                          std::to_string(ver.Minor) + "." + 
                          std::to_string(ver.Patch) + 
                          " [Git: " + std::string(ver.GitCI) + " | " + std::string(ver.BuildDate) + "]";
    push_log(ver_msg);

    SearchManager search_mgr;
    ChannelManager chan_mgr;
    AcquisitionEngine acq_eng;

    TrackingEpochSnapshot snap = {};
    chan_mgr.sync_on_startup(ring_buffer, snap);

    StartMode start_mode = StartMode::COLD_START;
    uint32_t latest_gps_week = 0;

    PvtSolution last_pvt = {};
    uint64_t last_pvt_epoch = 0;
    int consecutive_pvt_rejections = 0;

    std::set<uint8_t> masked_prns;
    std::map<uint8_t, std::chrono::steady_clock::time_point> prn_cooldowns;
    size_t next_target_idx = 0;

    push_log("[+] NavShell Initialized (8-Ch Direct FFT Handoff).");
    write_debug_log("=== NavShell Started (Modular 8-Ch Direct FFT Handoff) ===");

    while (g_running) {
        // 1. Check Open-Sky Scan
        bool has_stable_fix = last_pvt.valid && (last_pvt.num_sats >= 5);
        search_mgr.update_paradigm(has_stable_fix, push_log, write_debug_log);

        // 2. Drain 1ms Ring Buffer
        bool got_data = false;
        while (ring_buffer->pop(snap)) {
            got_data = true;
            chan_mgr.process_1ms_epoch(snap, write_debug_log);
        }

        if (got_data) {
            int active_channels = 0;
            int free_channel = -1;
            auto ui_chans = chan_mgr.update_and_get_ui(
                snap, masked_prns, prn_cooldowns, cmd_queue, active_channels, free_channel,
                latest_gps_week, push_log, write_debug_log);

            // 3. 1 Hz PVT Solver
            if (snap.epoch_counter_ms - last_pvt_epoch >= 1000) {
                last_pvt_epoch = snap.epoch_counter_ms;
                auto pvt_obs = chan_mgr.collect_pvt_observations(snap, write_debug_log);

                if (pvt_obs.size() >= 4) {
                    PvtSolution candidate = PvtSolver::solve(pvt_obs, last_pvt);
                    if (candidate.valid) {
                        consecutive_pvt_rejections = 0;
                        bool first_fix = !last_pvt.valid;
                        last_pvt = candidate;

                        char pvt_log[160];
                        double clk_bias_ms = (last_pvt.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
                        snprintf(pvt_log, sizeof(pvt_log),
                            "PVT 3D FIX (%d SVs [%d WAAS], PDOP %.2f): Lat %.6f, Lon %.6f, Alt %.1f m | ClkBias: %+.4f ms",
                            last_pvt.num_sats, last_pvt.num_waas, last_pvt.pdop,
                            last_pvt.lat_deg, last_pvt.lon_deg, last_pvt.alt_m, clk_bias_ms);
                        write_debug_log(pvt_log);

                        if (first_fix) {
                            push_log("[+] 3D NAVIGATION FIX LOCKED! (" + std::to_string(last_pvt.num_sats) + " SVs)");
                        }
                    } else {
                        consecutive_pvt_rejections++;
                        last_pvt.num_sats = (int)pvt_obs.size();
                        if (consecutive_pvt_rejections >= 8) {
                            consecutive_pvt_rejections = 0;
                            last_pvt.valid = false;
                            push_log("[!] PVT diverged. Re-aligning bit/frame sync...");
                            write_debug_log("[!] SELF-HEAL: Resetting bit_sync & frame_sync across all channels");
                            chan_mgr.soft_resync_all();
                        }
                    }
                } else {
                    last_pvt.num_sats = (int)pvt_obs.size();
                }
            }

            // 4. Render Ncurses UI
            {
                std::lock_guard<std::mutex> lk(log_mutex);
                SWV current_ver = Version::get();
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
                    display.render_page3(search_mgr.get_targets(), ui_chans, active_gps, active_waas);
                } else {
                    display.render(snap.epoch_counter_ms, start_mode, search_mgr.get_paradigm(),
                        search_mgr.is_scanning(), latest_gps_week, last_pvt, ui_chans, sys_log,
                        current_ver, search_mgr.get_search_ms());
                }
            }

            // 5. Dynamic 8-Channel Re-Acquisition
            // Policy: Channels 6 & 7 reserved for WAAS until 5 GPS satellites are tracked.
            // Channel 6 is only given to GPS if there are >= 7 GPS satellites available.
            auto targets = search_mgr.get_targets();
            if (!search_mgr.is_scanning() && active_channels < NUM_CHANNELS && !targets.empty() && free_channel != -1) {
                if (g_acquisition_mutex.try_lock()) {
                    // Count currently active GPS and WAAS satellites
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

                    for (size_t i = 0; i < targets.size(); i++) {
                        t = targets[next_target_idx % targets.size()];
                        next_target_idx = (next_target_idx + 1) % targets.size();

                        if (masked_prns.count(t.prn)) continue;
                        if (prn_cooldowns.count(t.prn)) {
                            auto el = std::chrono::duration_cast<std::chrono::seconds>(
                                std::chrono::steady_clock::now() - prn_cooldowns[t.prn]).count();
                            if (el < 180) continue;
                        }

                        bool already_tracked = false;
                        for (int c = 0; c < NUM_CHANNELS; c++) {
                            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == t.prn) {
                                already_tracked = true;
                                break;
                            }
                        }
                        if (already_tracked) continue;

                        bool is_sbas = (t.prn >= 120);

                        // Route target to suitable channel
                        if (is_sbas) {
                            // Check CH 7 first, then CH 6 if GPS count < 7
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
                            // Standard GPS PRN 1..32: Use channels 0..5 first
                            for (int c = 0; c < 6; c++) {
                                if (snap.channels[c].state == TrackingState::IDLE) {
                                    assigned_ch = c;
                                    eligible = true;
                                    break;
                                }
                            }
                            if (eligible) break;

                            // Allow GPS on CH 6 only if we already have 5+ GPS satellites and CH 6 is idle
                            if (active_gps >= 5 && snap.channels[6].state == TrackingState::IDLE) {
                                assigned_ch = 6;
                                eligible = true;
                                break;
                            }
                        }
                    }

                    if (eligible && assigned_ch != -1) {
                        prn_cooldowns[t.prn] = std::chrono::steady_clock::now();
                        push_log("[*] Verifying target PRN " + std::to_string(t.prn) + " for CH " + std::to_string(assigned_ch) + "...");

                        std::thread([t, assigned_ch, &acq_eng, &cmd_queue, &push_log]() {
                            int snap_fd = open("/dev/uio_snap", O_RDWR);
                            if (snap_fd >= 0) {
                                auto bb = acq_eng.capture_baseband(snap_fd, 2);
                                close(snap_fd);

                                int c_bin = std::round(t.doppler_hz / 500.0);
                                auto fft_res = acq_eng.acquire_target(t.prn, c_bin, c_bin, bb, 2);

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
                                    push_log("[+] Background add: PRN " + std::to_string(t.prn) + " -> CH " + std::to_string(assigned_ch));
                                } else {
                                    push_log("[-] Verification failed: PRN " + std::to_string(t.prn) + " peak lost");
                                }
                            }
                            g_acquisition_mutex.unlock();
                        }).detach();
                    } else {
                        g_acquisition_mutex.unlock();
                    }
                }
            }
        }

        // 6. Keyboard Input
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
            search_mgr.trigger_open_sky_scan(push_log, write_debug_log);
        } else if (key == 'm' || key == 'M') {
            search_mgr.cycle_search_ms();
            push_log("[*] Search Integration Window set to " + std::to_string(search_mgr.get_search_ms()) + " ms");
        }

        usleep(20000);
    }

    display.shutdown();
    ipc_queue_destroy(cmd_queue);
    munmap(ring_buffer, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>));
    close(shm_fd);
    return 0;
}