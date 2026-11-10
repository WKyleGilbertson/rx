#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <stdarg.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <sched.h>
#include <mqueue.h>
#include <errno.h>

#include "tracking_ipc.h"
#include "spc.h"
#include "trkchan.h"
#include "g2init.h"
#include "l1ifutil.h"
#include "version.h"

static volatile sig_atomic_t g_running = 1;
static volatile sig_atomic_t g_trigger_log = 0;

static void sigint_handler(int sig)
{
    (void)sig;
    g_running = 0;
}
static void sigusr1_handler(int sig)
{
    (void)sig;
    g_trigger_log = 1;
}

struct ActiveChannel
{
    bool enabled;
    uint8_t prn;
    channel_tracker_t tracker;
    int pipeline_flush_count;
    FILE *debug_log;
    int log_count;
    uint32_t diag_epochs;
    int32_t prev_ip;
    int32_t prev_qp;
    uint16_t prev_epoch_idx;
    uint16_t zombie_count;
};

// Exact C mirror of the C++ SpscRingBuffer layout
typedef struct
{
    struct TrackingEpochSnapshot buffer[RING_BUFFER_SIZE];
    _Alignas(64) _Atomic size_t head;
    _Alignas(64) _Atomic size_t tail;
} c_spsc_ring_buffer_t;

static bool c_spsc_push(c_spsc_ring_buffer_t *rb, const struct TrackingEpochSnapshot *item)
{
    size_t current_head = atomic_load_explicit(&rb->head, memory_order_relaxed);
    size_t current_tail = atomic_load_explicit(&rb->tail, memory_order_acquire);
    if ((current_head - current_tail) == RING_BUFFER_SIZE)
    {
        return false; // Full
    }
    rb->buffer[current_head & (RING_BUFFER_SIZE - 1)] = *item;
    atomic_store_explicit(&rb->head, current_head + 1, memory_order_release);
    return true;
}

static void init_daemon_runtime(void)
{
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);
}

static void trkd_log(const char *fmt, ...)
{
    time_t now = time(NULL);
    char tbuf[32];
    strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", localtime(&now));

    printf("[%s] ", tbuf);
    va_list args;
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    printf("\n");
}

int main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    init_daemon_runtime();

    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);
    signal(SIGUSR1, sigusr1_handler);

    shm_unlink("/l1if_telemetry");
    mq_unlink("/l1if_cmd_queue");

    // 1. Initialize Fast Path: Lockless Shared Memory Ring Buffer in pure C
    int shm_fd = shm_open("/l1if_telemetry", O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0)
    {
        perror("[-] Failed to open shared memory");
        return 1;
    }
    if (ftruncate(shm_fd, sizeof(c_spsc_ring_buffer_t)) < 0)
    {
        perror("[-] Failed to size shared memory");
        return 1;
    }

    c_spsc_ring_buffer_t *ring_buffer = (c_spsc_ring_buffer_t *)mmap(
        NULL, sizeof(c_spsc_ring_buffer_t), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    atomic_init(&ring_buffer->head, 0);
    atomic_init(&ring_buffer->tail, 0);

    // 2. Initialize Slow Path: OSAL Command Queue
    ipc_queue_t *cmd_queue = ipc_queue_create(sizeof(struct ChannelControlCommand), 10);
    if (!cmd_queue)
        return 1;

    // 3. Open Hardware Harvester Device
    int spc_fd = open("/dev/spc", O_RDWR);
    if (spc_fd < 0)
    {
        perror("[-] Failed to open /dev/spc. Is spc.ko loaded?");
        return 1;
    }

    // 4. Elevate to Real-Time Scheduling Priority
    struct sched_param sch_params;
    sch_params.sched_priority = 90;
    if (sched_setscheduler(0, SCHED_FIFO, &sch_params) < 0)
    {
        trkd_log("[!] Warning: Failed to set SCHED_FIFO. Run with sudo for hard RT determinism.");
    }

    struct ActiveChannel channels[NUM_CHANNELS];
    memset(channels, 0, sizeof(channels));

    struct spc_epoch_data raw_epoch;
    struct TrackingEpochSnapshot snap;

    // 5. Version Info and Readiness Banner
    SWV ver = get_version_info();
    trkd_log("=== %s v%u.%u.%u Built: %s GitTag:%07x ===",
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.BuildDate, ver.GitTag);
    trkd_log("[+] Tracking Daemon active (100% Pure C). Awaiting OSAL commands...");

    // 6. The 1 ms Hard Real-Time Loop
    while (g_running)
    {
        // -- A. Drain OSAL Command Queue --
        struct ChannelControlCommand cmd;
        while (ipc_queue_recv(cmd_queue, &cmd, 0) == IPC_OK)
        {
            if (cmd.channel_idx < NUM_CHANNELS)
            {
                struct ActiveChannel *ch = &channels[cmd.channel_idx];
                ch->enabled = cmd.enable;

                if (cmd.enable)
                {
                    if (ch->debug_log)
                    {
                        fclose(ch->debug_log);
                        ch->debug_log = NULL;
                    }

                    ch->prn = cmd.target_prn;
                    trk_chan_init(&ch->tracker, (float)cmd.seed_doppler_hz);
                    ch->pipeline_flush_count = 3; // Ensure 3-epoch warmup flush

                    double real_if = 4092000.0;
                    double real_code = 1023000.0;
                    double tcxo_hz = 16368000.0;
                    uint32_t seed_carr = (uint32_t)(((real_if + cmd.seed_doppler_hz) / tcxo_hz) * 4294967296.0);
                    uint32_t seed_code = (uint32_t)(((real_code - (cmd.seed_doppler_hz / 1540.0)) / tcxo_hz) * 4294967296.0);

                    uint16_t chip = ((uint16_t)cmd.seed_code_phase_chips) % 1023;

                    g2init_t ca_engine;
                    g2init(&ca_engine, ch->prn);

                    channel_config_t cfg = {0};
                    cfg.channel_idx = cmd.channel_idx;
                    cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
                    cfg.spacing = 8;
                    cfg.nms = 0;
                    cfg.carr_freq = seed_carr;
                    cfg.code_freq = seed_code;
                    cfg.g1_seed = ca_engine.G1[chip];
                    cfg.g2_seed = ca_engine.G2[chip];
                    cfg.code_phase = chip;

                    // Force a clean G1/G2 toggle in hardware even if new chip shares the same G1 seed
                    channel_config_t dummy_cfg = cfg;
                    dummy_cfg.g1_seed = (cfg.g1_seed == 0x3FF) ? 0x1FF : 0x3FF;
                    ioctl(spc_fd, SPC_IOC_CONFIG_CH, &dummy_cfg);

                    ioctl(spc_fd, SPC_IOC_CONFIG_CH, &cfg);
                    ch->diag_epochs = 0;
                    ch->prev_ip = 0;
                    ch->prev_qp = 0;
                    ch->prev_epoch_idx = 0xFFFF;
                    ch->zombie_count = 0;

                    trkd_log("[+] ASSIGN CH %d -> PRN %02d | Dop: %+7.1f Hz | Chip: %4u | G1: 0x%03X (o%04o) | G2: 0x%03X (o%04o) | CarrNCO: 0x%08X | CodeNCO: 0x%08X",
                             (int)cmd.channel_idx, (int)ch->prn, cmd.seed_doppler_hz, chip,
                             cfg.g1_seed, cfg.g1_seed, cfg.g2_seed, cfg.g2_seed,
                             cfg.carr_freq, cfg.code_freq);
                }
                else
                {
                    if (ch->debug_log)
                    {
                        fclose(ch->debug_log);
                        ch->debug_log = NULL;
                    }
                    trkd_log("[*] Daemon: Disabled CH %d (PRN %d)", (int)cmd.channel_idx, (int)ch->prn);
                }
            }
        }

        // -- A.5 Catch On-Demand Log Signals --
        if (g_trigger_log)
        {
            g_trigger_log = 0;
            for (int c = 0; c < NUM_CHANNELS; c++)
            {
                struct ActiveChannel *ch = &channels[c];
                if (ch->enabled)
                {
                    if (ch->debug_log)
                        fclose(ch->debug_log);

                    char fname[64];
                    snprintf(fname, sizeof(fname), "debug_prn%02d_%u.csv",
                             (int)ch->prn, (unsigned int)time(NULL));
                    ch->debug_log = fopen(fname, "w");
                    if (ch->debug_log)
                    {
                        fprintf(ch->debug_log, "Epoch,IP,QP,IE,QE,IL,QL,IN,QN,Doppler,FLL,PLL\n");
                        ch->log_count = 0;
                        trkd_log("[+] Daemon: On-demand log started for PRN %d -> %s", (int)ch->prn, fname);
                    }
                }
            }
        }

        // -- B. Blocking Hardware Synchronization (1 kHz) --
        ssize_t bytes = read(spc_fd, &raw_epoch, sizeof(raw_epoch));
        if (!g_running)
            break;

        if (bytes < 0) {
            if (errno == EINTR)
                break;
            continue;
        }

        if (bytes != sizeof(raw_epoch))
            continue;

        snap.epoch_counter_ms = raw_epoch.system_epoch;
        snap.raw_timestamp = raw_epoch.ch[0].carrier_phase;

        // -- C. Process Tracking Loops --
        for (uint8_t c = 0; c < NUM_CHANNELS; c++)
        {
            struct ActiveChannel *ch = &channels[c];
            struct ChannelObservables *obs = &snap.channels[c];
            obs->prn = ch->prn;

            const struct spc_channel_data *hw = &raw_epoch.ch[c];

            obs->i_prompt = hw->ip;
            obs->q_prompt = hw->qp;
            obs->i_early = hw->ie;
            obs->q_early = hw->qe;
            obs->i_late = hw->il;
            obs->q_late = hw->ql;
            obs->i_noise = hw->in;
            obs->q_noise = hw->qn;
            obs->carrier_phase = hw->carrier_phase;
            obs->epoch_idx = hw->epoch_idx;
            obs->epoch_cnt = hw->epoch_cnt;

            if (!ch->enabled)
            {
                obs->state = 0; // IDLE
                obs->c_n0_db_hz = 0.0f;
                obs->doppler_hz = 0.0f;
                continue;
            }

            // Flush handling
            if (ch->pipeline_flush_count > 0)
            {
                obs->state = 2; // PULL_IN
                ch->pipeline_flush_count--;
                continue;
            }

            // Hardware Zombie Watchdog: detect stuck LFSR / missing o_g1epoch
            if (hw->ip == ch->prev_ip && hw->qp == ch->prev_qp && hw->epoch_idx == ch->prev_epoch_idx)
            {
                ch->zombie_count++;
                if (ch->zombie_count >= 10)
                {
                    trkd_log("[!] ZOMBIE WATCHDOG: CH %u (PRN %02u) frozen at IP=%d QP=%d idx=%u for %u ms! Resetting channel.",
                             c, ch->prn, hw->ip, hw->qp, hw->epoch_idx, ch->zombie_count);
                    channel_config_t rst_cfg = {0};
                    rst_cfg.channel_idx = c;
                    rst_cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
                    rst_cfg.spacing = 8;
                    rst_cfg.carr_freq = 0x40000000;
                    rst_cfg.code_freq = 0x10000000;
                    rst_cfg.g1_seed = 0x3FF;
                    rst_cfg.g2_seed = 0x3FF;
                    ioctl(spc_fd, SPC_IOC_CONFIG_CH, &rst_cfg);

                    if (ch->debug_log)
                    {
                        fclose(ch->debug_log);
                        ch->debug_log = NULL;
                    }
                    ch->enabled = false;
                    ch->zombie_count = 0;
                    obs->state = 0; // IDLE
                    obs->c_n0_db_hz = 0.0f;
                    obs->doppler_hz = 0.0f;
                    continue;
                }
            }
            else
            {
                ch->prev_ip = hw->ip;
                ch->prev_qp = hw->qp;
                ch->prev_epoch_idx = hw->epoch_idx;
                ch->zombie_count = 0;
            }

            // Unconditionally process 1ms tracking epochs since IRQ 176 handles pacing
            channel_nco_update_t upd = trk_chan_process_epoch(&ch->tracker, hw, c);
            ioctl(spc_fd, SPC_IOC_UPDATE_NCO, &upd);

            obs->c_n0_db_hz = trk_chan_get_cn0_dbhz(&ch->tracker);
            obs->doppler_hz = trk_chan_get_doppler(&ch->tracker);
            obs->state = trk_chan_is_fll(&ch->tracker) ? 3 : 4; 
            obs->carr_dphase = upd.carr_freq;
            obs->code_dphase = upd.code_freq;

            // -- C.5 Milestone Diagnostic Logging --
            ch->diag_epochs++;
            if (ch->diag_epochs == 1 || ch->diag_epochs == 4 || ch->diag_epochs == 50 ||
                ch->diag_epochs == 250 || ch->diag_epochs == 1000 || (ch->diag_epochs % 5000 == 0))
            {
                trkd_log("[DIAG] CH %u (PRN %02u) @ %5u ms | %s | IP:%7d QP:%7d | IE:%6d IL:%6d | Dop:%+7.1f Hz | FLL:%+6.1f | PLL:%+6.3f | CN0:%4.1f | PLI:%+.2f",
                         c, ch->prn, ch->diag_epochs,
                         trk_chan_is_fll(&ch->tracker) ? "FLL" : "PLL",
                         hw->ip, hw->qp, hw->ie, hw->il,
                         (double)trk_chan_get_doppler(&ch->tracker),
                         (double)trk_chan_get_fll_err(&ch->tracker),
                         (double)trk_chan_get_pll_err(&ch->tracker),
                         (double)trk_chan_get_cn0_dbhz(&ch->tracker),
                         (double)ch->tracker.filtered_pli);
            }

            // -- D. Debug Logging (On-Demand CSV) --
            if (ch->debug_log && ch->log_count < 1000)
            {
                fprintf(ch->debug_log, "%llu,%d,%d,%d,%d,%d,%d,%d,%d,%f,%f,%f\n",
                        (unsigned long long)snap.epoch_counter_ms,
                        hw->ip, hw->qp, hw->ie, hw->qe, hw->il, hw->ql, hw->in, hw->qn,
                        (double)trk_chan_get_doppler(&ch->tracker),
                        (double)trk_chan_get_fll_err(&ch->tracker),
                        (double)trk_chan_get_pll_err(&ch->tracker));

                ch->log_count++;
                if (ch->log_count >= 1000)
                {
                    fclose(ch->debug_log);
                    ch->debug_log = NULL;
                    trkd_log("[+] Daemon: PRN %d debug log complete (1000 epochs).", (int)ch->prn);
                }
            }
        }

        // -- E. Lockless Push to Nav Shell --
        c_spsc_push(ring_buffer, &snap);
    }

    trkd_log("[+] Shutting down Tracking Daemon...");
    ipc_queue_destroy(cmd_queue);
    mq_unlink("/l1if_cmd_queue");
    close(spc_fd);
    munmap(ring_buffer, sizeof(c_spsc_ring_buffer_t));
    shm_unlink("/l1if_telemetry");

    for (int i = 0; i < NUM_CHANNELS; i++)
    {
        if (channels[i].debug_log)
            fclose(channels[i].debug_log);
    }

    return 0;
}