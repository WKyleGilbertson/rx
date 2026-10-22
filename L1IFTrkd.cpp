#include <iostream>
#include <cstdio>
#include <ctime>
#include <cstdarg>
#include <csignal>
#include <atomic>
#include <vector>
#include <array>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <sched.h>
#include <cmath>
#include <mqueue.h>

#include "tracking_ipc.h"
#include "spc.h"
#include "TrkChan.h"
#include "g2init.h"
#include "L1IFUtil.h"
#include "version.hpp"

static std::atomic<bool> g_running(true);
static std::atomic<bool> g_trigger_log(false);

void sigint_handler(int) { g_running = false; }
void sigusr1_handler(int) { g_trigger_log = true; }

struct ActiveChannel {
    bool enabled = false;
    uint8_t prn = 0;
    ChannelTracker* tracker = nullptr;
    int pipeline_flush_count = 0;
    FILE* debug_log = nullptr;
    int log_count = 0;
};

// Configures daemon runtime behavior: ignores SSH disconnect signals and forces line-buffering
void init_daemon_runtime(const char* log_filepath = nullptr) {
    // 1. Ignore terminal hangup (SSH drop) and broken pipe signals
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    // 2. Optional: Redirect stdout and stderr directly to a log file on disk
    if (log_filepath) {
        if (!std::freopen(log_filepath, "a", stdout)) {
            std::perror("[-] Failed to open daemon stdout log file");
        }
        if (!std::freopen(log_filepath, "a", stderr)) {
            std::perror("[-] Failed to open daemon stderr log file");
        }
    }

    // 3. Force line buffering so tee / tail -f / logfiles update immediately
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::setvbuf(stderr, nullptr, _IOLBF, 0);
}

// Timestamped logging helper matching NavShell convention: [YYYY-MM-DD HH:MM:SS] ...
void trkd_log(const char* fmt, ...) {
    std::time_t now = std::time(nullptr);
    char tbuf[32];
    std::strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", std::localtime(&now));
    
    std::printf("[%s] ", tbuf);
    va_list args;
    va_start(args, fmt);
    std::vprintf(fmt, args);
    va_end(args);
    std::printf("\n");
}

int main(int argc, char* argv[]) {
    // 0. Harden runtime against broken pipes and session disconnects
    // Pass a file path if you want internal redirection, or nullptr to log via shell redirection / systemd
    init_daemon_runtime(nullptr);

    std::signal(SIGINT, sigint_handler);
    std::signal(SIGTERM, sigint_handler);
    std::signal(SIGUSR1, sigusr1_handler);
    
    // Ensure clean state on fresh daemon startup
    shm_unlink("/l1if_telemetry");
    mq_unlink("/l1if_cmd_queue");

    // 1. Initialize Fast Path: Lockless Shared Memory Ring Buffer
    int shm_fd = shm_open("/l1if_telemetry", O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0) {
        perror("[-] Failed to open shared memory");
        return 1;
    }
    if (ftruncate(shm_fd, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>)) < 0) {
        perror("[-] Failed to size shared memory");
        return 1;
    }
    
    auto* ring_buffer = new (mmap(0, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>), 
                                 PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0)) 
                         SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>();

    // 2. Initialize Slow Path: OSAL Command Queue
    ipc_queue_t* cmd_queue = ipc_queue_create(sizeof(ChannelControlCommand), 10);
    if (!cmd_queue) return 1;

    // 3. Open Hardware Harvester Device
    int spc_fd = open("/dev/spc", O_RDWR);
    if (spc_fd < 0) {
        perror("[-] Failed to open /dev/spc. Is spc.ko loaded?");
        return 1;
    }

    // 4. Elevate to Real-Time Scheduling Priority
    sched_param sch_params;
    sch_params.sched_priority = 90;
    if (sched_setscheduler(0, SCHED_FIFO, &sch_params) < 0) {
        trkd_log("[!] Warning: Failed to set SCHED_FIFO. Run with sudo for hard RT determinism.");
    }

    std::array<ActiveChannel, NUM_CHANNELS> channels;
    spc_epoch_data raw_epoch;
    TrackingEpochSnapshot snap;

    // 5. Version Info and Daemon Readiness Banner
    SWV ver = Version::get();
    trkd_log("=== %s v%u.%u.%u (GitCI: %s, Date: %s) ===", 
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.GitCI, ver.BuildDate);
    trkd_log("[+] Tracking Daemon active. Awaiting OSAL commands...");

    // 6. The 1 ms Hard Real-Time Loop
    while (g_running) {
        
        // -- A. Drain OSAL Command Queue --
        ChannelControlCommand cmd;
        while (ipc_queue_recv(cmd_queue, &cmd, 0) == IpcStatus::IPC_OK) {
            if (cmd.channel_idx < NUM_CHANNELS) {
                auto& ch = channels[cmd.channel_idx];
                ch.enabled = cmd.enable;
                
                if (cmd.enable) {
                    if (ch.tracker) delete ch.tracker;
                    if (ch.debug_log) fclose(ch.debug_log);
                    
                    ch.prn = cmd.target_prn;
                    ch.tracker = new ChannelTracker(cmd.seed_doppler_hz);
                    ch.pipeline_flush_count = 3;

                    double real_if = 4092000.0;
                    double real_code = 1023000.0;
                    double tcxo_hz = 16368000.0;
                    uint32_t seed_carr = (uint32_t)(((real_if + cmd.seed_doppler_hz) / tcxo_hz) * 4294967296.0);
                    uint32_t seed_code = (uint32_t)(((real_code + (cmd.seed_doppler_hz / 1540.0f)) / tcxo_hz) * 4294967296.0);

                    G2INIT ca_engine(ch.prn, 0);
                    channel_config_t cfg = {0};
                    cfg.channel_idx = cmd.channel_idx;
                    cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
                    cfg.spacing     = 8;
                    cfg.nms         = 0;
                    cfg.carr_freq   = seed_carr;
                    cfg.code_freq   = seed_code;
                    cfg.g1_seed     = ca_engine.G1a[uint16_t(cmd.seed_code_phase_chips)];
                    cfg.g2_seed     = ca_engine.G2a[uint16_t(cmd.seed_code_phase_chips)];
                    cfg.code_phase  = uint16_t(cmd.seed_code_phase_chips);

                    ioctl(spc_fd, SPC_IOC_CONFIG_CH, &cfg);
                    trkd_log("[+] Daemon: Assigned PRN %d to CH %d (Seed Dop: %.1f Hz, Code: %.1f)", 
                             int(ch.prn), int(cmd.channel_idx), cmd.seed_doppler_hz, cmd.seed_code_phase_chips);
                } else {
                    if (ch.tracker) {
                        delete ch.tracker;
                        ch.tracker = nullptr;
                    }
                    if (ch.debug_log) {
                        fclose(ch.debug_log);
                        ch.debug_log = nullptr;
                    }
                    trkd_log("[*] Daemon: Disabled CH %d (PRN %d)", int(cmd.channel_idx), int(ch.prn));
                }
            }
        }

        // -- A.5 Catch On-Demand Log Signals --
        if (g_trigger_log) {
            g_trigger_log = false;
            for (int c = 0; c < NUM_CHANNELS; c++) {
                auto& ch = channels[c];
                if (ch.enabled && ch.tracker) {
                    if (ch.debug_log) fclose(ch.debug_log); 
                    
                    char fname[64];
                    snprintf(fname, sizeof(fname), "debug_prn%02d_%u.csv", 
                             ch.prn, (uint32_t)time(NULL));
                    ch.debug_log = fopen(fname, "w");
                    if (ch.debug_log) {
                        fprintf(ch.debug_log, "Epoch,IP,QP,IE,QE,IL,QL,IN,QN,Doppler,FLL,PLL\n");
                        ch.log_count = 0;
                        trkd_log("[+] Daemon: On-demand log started for PRN %d -> %s", int(ch.prn), fname);
                    }
                }
            }
        }

        // -- B. Blocking Hardware Synchronization (1 kHz) --
        ssize_t bytes = read(spc_fd, &raw_epoch, sizeof(raw_epoch));
        if (bytes != sizeof(raw_epoch)) continue;

        snap.epoch_counter_ms = raw_epoch.system_epoch;
        snap.raw_timestamp    = raw_epoch.ch[0].carrier_phase;

        // -- C. Process Tracking Loops --
        for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
            auto& ch = channels[c];
            auto& obs = snap.channels[c];
            obs.prn = ch.prn;

            const auto& hw = raw_epoch.ch[c];

            obs.i_prompt      = hw.ip;
            obs.q_prompt      = hw.qp;
            obs.i_early       = hw.ie;
            obs.q_early       = hw.qe;
            obs.i_late        = hw.il;
            obs.q_late        = hw.ql;
            obs.i_noise       = hw.in;
            obs.q_noise       = hw.qn;
            obs.carrier_phase = hw.carrier_phase;
            obs.epoch_idx     = hw.epoch_idx;
            obs.epoch_cnt     = hw.epoch_cnt;

            if (!ch.enabled || !ch.tracker) {
                obs.state = TrackingState::IDLE;
                obs.c_n0_db_hz = 0.0f;
                obs.doppler_hz = 0.0;
                continue;
            }

            // Close the loop and push the update to the FPGA for active tracking channels
            channel_nco_update_t upd = ch.tracker->process_epoch(hw, c);
            ioctl(spc_fd, SPC_IOC_UPDATE_NCO, &upd);

            obs.c_n0_db_hz  = ch.tracker->get_cn0_dbhz();
            obs.doppler_hz  = ch.tracker->get_doppler();
            obs.state       = ch.tracker->is_fll() ? TrackingState::WIDE_TRACKING : TrackingState::NARROW_TRACKING;
            obs.carr_dphase = upd.carr_freq;
            obs.code_dphase = upd.code_freq;

            // -- D. Debug Logging -- 
            if (ch.debug_log && ch.log_count < 1000) {
                fprintf(ch.debug_log, "%llu,%d,%d,%d,%d,%d,%d,%d,%d,%f,%f,%f\n",
                        (unsigned long long)snap.epoch_counter_ms, 
                        hw.ip, hw.qp, hw.ie, hw.qe, hw.il, hw.ql, hw.in, hw.qn, 
                        ch.tracker->get_doppler(), 
                        ch.tracker->get_fll_err(), 
                        ch.tracker->get_pll_err());
                
                ch.log_count++;
                if (ch.log_count >= 1000) {
                    fclose(ch.debug_log);
                    ch.debug_log = nullptr;
                    trkd_log("[+] Daemon: PRN %d debug log complete (1000 epochs).", int(ch.prn));
                }
            }
        }

        // -- E. Lockless Push to Nav Shell --
        ring_buffer->push(snap);
    }

    trkd_log("[+] Shutting down Tracking Daemon...");
    ipc_queue_destroy(cmd_queue);
    mq_unlink("/l1if_cmd_queue");
    close(spc_fd);
    munmap(ring_buffer, sizeof(SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>));
    shm_unlink("/l1if_telemetry");

    for (auto& ch : channels) {
        if (ch.tracker) delete ch.tracker;
        if (ch.debug_log) fclose(ch.debug_log);
    }

    return 0;
}