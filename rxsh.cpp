#include <iostream>
#include <csignal>
#include <atomic>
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
    
    // Check if the message is a formatted table row or divider to preserve column alignment
    if (!msg.empty() && (msg[0] == '-' || msg.find('|') != std::string::npos)) {
        debug_file << msg << "\n";
    } else {
        debug_file << "[" << time_str << "] " << msg << "\n";
    }
    
    debug_file.flush(); // Critical: flush buffer to disk immediately
}

int main() {
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    // Attach to existing L1IFTrkd shared memory (DO NOT shm_unlink while daemon is running!)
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

    // Redirect stdout/stderr to nav_debug.log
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

    // --- 2. Inject and log version info immediately ---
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
    // Flush any stale overnight backlog from the ring buffer before starting!
    chan_mgr.sync_on_startup(ring_buffer, snap);

    StartMode start_mode = StartMode::COLD_START; // Honest Cold Start until EEPROM Eph/Almanac is loaded
    bool has_almanac = false;
    (void)has_almanac; // Currently unused, but may be used in future for EEPROM-based almanac detection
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
        // 1. Check 5-minute Open-Sky Scan (Pauses only when 5+ SVs have stable ephemeris fix)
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
                            "PVT 3D FIX (%d SVs, PDOP %.2f): Lat %.6f, Lon %.6f, Alt %.1f m | ClkBias: %+.4f ms",
                            last_pvt.num_sats, last_pvt.pdop,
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

            // Render Ncurses UI
            {
                std::lock_guard<std::mutex> lk(log_mutex);
                SWV ver = Version::get();
                if (current_page == 2) {
                    display.render_page2(snap.epoch_counter_ms, last_pvt);
                } else if (current_page == 3) {
                    // Count active sats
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
                        ver, search_mgr.get_search_ms());
                }
            }

            // 5. Dynamic 8-Channel Re-Acquisition (Additive only: never steal active channels)
            auto targets = search_mgr.get_targets();
            if (!search_mgr.is_scanning() && active_channels < NUM_CHANNELS && !targets.empty() && free_channel != -1) {
                if (g_acquisition_mutex.try_lock()) {
                    SeedTarget t{};
                    bool eligible = false;

                    for (size_t i = 0; i < targets.size(); i++) {
                        t = targets[next_target_idx % targets.size()];
                        next_target_idx = (next_target_idx + 1) % targets.size();

                        if (masked_prns.count(t.prn)) continue;
                        if (prn_cooldowns.count(t.prn)) {
                            auto el = std::chrono::duration_cast<std::chrono::seconds>(
                                std::chrono::steady_clock::now() - prn_cooldowns[t.prn]).count();
                            if (el < 180) continue; // 3-minute cooldown so we don't spam weak/occluded SVs
                        }

                        bool already_tracked = false;
                        for (int c = 0; c < NUM_CHANNELS; c++) {
                            // Check if this PRN is active or warming up on ANY channel
                            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn == t.prn) {
                                already_tracked = true;
                                break;
                            }
                        }
                        if (already_tracked) continue;

                        int sbas_tracked = 0;
                        for (int c = 0; c < NUM_CHANNELS; c++) {
                            if (snap.channels[c].state != TrackingState::IDLE && snap.channels[c].prn >= 120) {
                                sbas_tracked++;
                            }
                        }
                        if (t.prn <= 32 || (t.prn >= 120 && active_channels >= 6 && sbas_tracked == 0)) {
                            eligible = true;
                            break;
                        }
                    }

                    if (eligible) {
                        prn_cooldowns[t.prn] = std::chrono::steady_clock::now();
                        int assigned_ch = -1;

                        if (t.prn >= 120) {
                            // WAAS: Grow down from Channel 7
                            for (int c = NUM_CHANNELS - 1; c >= 0; c--) {
                                if (snap.channels[c].state == TrackingState::IDLE) { assigned_ch = c; break; }
                            }
                        } else {
                            // GPS: Grow up from Channel 0
                            for (int c = 0; c < NUM_CHANNELS; c++) {
                                if (snap.channels[c].state == TrackingState::IDLE) { assigned_ch = c; break; }
                            }
                        }

                        if (assigned_ch != -1) {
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
                    } else {
                        g_acquisition_mutex.unlock();
                    }
                }
            }
        } // <--- Closes if (got_data)

        // 6. Keyboard Input
        int key = getch();
        if (key == 'q' || key == 'Q') {
            g_running = false;
        } else if (key == '1') {
            current_page = 1;
            push_log("[*] Switched to Page 1: Main Dashboard");
        } else if (key == '2') {
            current_page = 2;
            push_log("[*] Switched to Page 2: Integrity & Metrics");
        } else if (key == '3') {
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