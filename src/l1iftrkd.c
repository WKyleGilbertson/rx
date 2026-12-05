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
#include <errno.h>

#include "tracking_ipc.h"
#include "spc.h"
#include "l1if_hal.h"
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
    uint32_t assign_seq;
    channel_tracker_t tracker;
    int pipeline_flush_count;
    FILE *debug_log;
    int log_count;
    uint32_t diag_epochs;
    bool prev_is_fll;
    uint32_t last_warn_epoch;
    int32_t prev_ip;
    int32_t prev_qp;
    uint16_t prev_epoch_idx;
    uint16_t zombie_count;
};

// Lockless SPSC Telemetry & Command rings provided by tracking_ipc.h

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
    bool diag_verbose = false;
    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--diag") == 0)
        {
            diag_verbose = true;
        }
    }
    const char *diag_env = getenv("L1IF_TRKD_DIAG");
    if (diag_env && diag_env[0] == '1')
    {
        diag_verbose = true;
    }
    init_daemon_runtime();

    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);
    signal(SIGUSR1, sigusr1_handler);

    shm_unlink("/l1if_telemetry");

    // 1. Initialize Unified Lockless Shared Memory Block (Telemetry + Command Rings)
    int shm_fd = shm_open("/l1if_telemetry", O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0)
    {
        perror("[-] Failed to open shared memory");
        return 1;
    }
    fchmod(shm_fd, 0666);
    if (ftruncate(shm_fd, sizeof(l1if_shm_block_t)) < 0)
    {
        perror("[-] Failed to size shared memory");
        return 1;
    }

    l1if_shm_block_t *shm_block = (l1if_shm_block_t *)mmap(
        NULL, sizeof(l1if_shm_block_t), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm_block == MAP_FAILED)
    {
        perror("[-] Failed to mmap shared memory");
        return 1;
    }
    c_spsc_ring_buffer_t *ring_buffer = &shm_block->telemetry;
    ipc_queue_t *cmd_queue            = &shm_block->cmd_ring;
    atomic_init(&ring_buffer->head, 0);
    atomic_init(&ring_buffer->tail, 0);
    atomic_init(&cmd_queue->head, 0);
    atomic_init(&cmd_queue->tail, 0);

    // 3. Open Hardware Harvester Device via C HAL
    int spc_fd = hal_spc_open();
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

    // 5. Version Info and Readiness Banner (publish to SHM for l1ifnavd / .bin)
    SWV ver = get_version_info();
    snprintf(shm_block->trkd_git_ci, sizeof(shm_block->trkd_git_ci), "%s", ver.GitCI);
    snprintf(shm_block->trkd_build_date, sizeof(shm_block->trkd_build_date), "%s", ver.BuildDate);
    trkd_log("=== %s v%u.%u.%u Built: %s GitTag:%07x GitCI:%s ===",
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.BuildDate, ver.GitTag, ver.GitCI);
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
                    ch->assign_seq++;
                    if (ch->assign_seq == 0) ch->assign_seq = 1;
                    trk_chan_init(&ch->tracker, (float)cmd.seed_doppler_hz);
                    ch->pipeline_flush_count = 3; // Ensure 3-epoch warmup flush

                    channel_config_t cfg = {0};
                    hal_spc_assign_channel(spc_fd, cmd.channel_idx, ch->prn,
                                           cmd.seed_doppler_hz, cmd.seed_code_phase_chips, &cfg);
                    ch->diag_epochs = 0;
                    ch->prev_is_fll = true;
                    ch->last_warn_epoch = 0;
                    ch->prev_ip = 0;
                    ch->prev_qp = 0;
                    ch->prev_epoch_idx = 0xFFFF;
                    ch->zombie_count = 0;

                    trkd_log("[+] ASSIGN CH %d -> PRN %02d | Dop: %+7.1f Hz | Chip: %4u | G1: 0x%03X (o%04o) | G2: 0x%03X (o%04o) | CarrNCO: 0x%08X | CodeNCO: 0x%08X",
                             (int)cmd.channel_idx, (int)ch->prn, cmd.seed_doppler_hz, cfg.code_phase,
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

                    const char *log_dir = getenv("L1IF_LOG_DIR");
                    if (!log_dir || !log_dir[0]) log_dir = "/tmp/l1if";
                    mkdir(log_dir, 0777);
                    char fname[128];
                    snprintf(fname, sizeof(fname), "%s/debug_prn%02d_%u.csv",
                             log_dir, (int)ch->prn, (unsigned int)time(NULL));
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
        ssize_t bytes = hal_spc_read_epoch(spc_fd, &raw_epoch);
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

            obs->assign_seq = ch->assign_seq;

            if (!ch->enabled)
            {
                obs->state = 0; // IDLE
                obs->c_n0_db_hz = 0.0f;
                obs->pli = 0.0f;
                obs->doppler_hz = 0.0f;
                obs->tracked_ms = 0;
                continue;
            }

            // Flush handling
            if (ch->pipeline_flush_count > 0)
            {
                obs->state = 2; // PULL_IN
                obs->pli = 1.0f;
                obs->tracked_ms = 0;
                ch->pipeline_flush_count--;
                continue;
            }

            // Hardware Zombie Watchdog: detect stuck LFSR / missing o_g1epoch
            if (hw->ip == ch->prev_ip && hw->qp == ch->prev_qp && hw->epoch_idx == ch->prev_epoch_idx)
            {
                ch->zombie_count++;
                if (ch->zombie_count >= 10)
                {
                    trkd_log("[!] ZOMBIE WATCHDOG: CH %u (PRN %02u) frozen at IP=%d QP=%d idx=%u cnt=%u for %u ms | CodeNCO=0x%08X CarrNCO=0x%08X Dop=%+.1f Hz! Resetting channel.",
                             c, ch->prn, hw->ip, hw->qp, hw->epoch_idx, hw->epoch_cnt, ch->zombie_count,
                             obs->code_dphase, obs->carr_dphase, (double)trk_chan_get_doppler(&ch->tracker));
                    hal_spc_reset_channel(spc_fd, c);

                    if (ch->debug_log)
                    {
                        fclose(ch->debug_log);
                        ch->debug_log = NULL;
                    }
                    ch->enabled = false;
                    ch->zombie_count = 0;
                    obs->state = 0; // IDLE
                    obs->c_n0_db_hz = 0.0f;
                    obs->pli = 0.0f;
                    obs->doppler_hz = 0.0f;
                    obs->tracked_ms = 0;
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
            hal_spc_update_nco(spc_fd, &upd);

            obs->c_n0_db_hz = trk_chan_get_cn0_dbhz(&ch->tracker);
            obs->pli = trk_chan_get_pli(&ch->tracker);
            obs->doppler_hz = trk_chan_get_doppler(&ch->tracker);
            obs->tracked_ms = trk_chan_get_tracked_ms(&ch->tracker);
            obs->state = trk_chan_is_fll(&ch->tracker) ? 3 : 4; 
            obs->carr_dphase = upd.carr_freq;
            obs->code_dphase = upd.code_freq;

            // -- C.5 Milestone & Anomaly Diagnostic Logging --
            ch->diag_epochs++;
            bool cur_is_fll = trk_chan_is_fll(&ch->tracker);
            bool is_milestone = (ch->diag_epochs == 1 || ch->diag_epochs == 4 ||
                                 ch->diag_epochs == 50 || ch->diag_epochs == 250 ||
                                 ch->diag_epochs == 1000);
            bool mode_changed = (ch->diag_epochs > 1 && cur_is_fll != ch->prev_is_fll);
            bool is_degraded = (ch->diag_epochs > 1000 &&
                                (ch->tracker.filtered_pli < 0.50f || obs->c_n0_db_hz < 32.0f) &&
                                (ch->last_warn_epoch == 0 || (ch->diag_epochs - ch->last_warn_epoch) >= 5000));
            bool is_periodic = (diag_verbose && (ch->diag_epochs % 5000 == 0));

            if (is_milestone || mode_changed || is_degraded || is_periodic)
            {
                const char *tag = is_degraded ? "[DIAG-WARN]" : "[DIAG]";
                trkd_log("%s CH %u (PRN %02u) @ %5u ms | %s | IP:%7d QP:%7d | IE:%6d IL:%6d | Dop:%+7.1f Hz | FLL:%+6.1f | PLL:%+6.3f | CN0:%4.1f | PLI:%+.2f",
                         tag, c, ch->prn, ch->diag_epochs,
                         cur_is_fll ? "FLL" : "PLL",
                         hw->ip, hw->qp, hw->ie, hw->il,
                         (double)trk_chan_get_doppler(&ch->tracker),
                         (double)trk_chan_get_fll_err(&ch->tracker),
                         (double)trk_chan_get_pll_err(&ch->tracker),
                         (double)trk_chan_get_cn0_dbhz(&ch->tracker),
                         (double)ch->tracker.filtered_pli);
                if (is_degraded)
                {
                    ch->last_warn_epoch = ch->diag_epochs;
                }
            }
            ch->prev_is_fll = cur_is_fll;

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
    hal_spc_close(spc_fd);
    munmap(shm_block, sizeof(l1if_shm_block_t));
    close(shm_fd);
    shm_unlink("/l1if_telemetry");

    for (int i = 0; i < NUM_CHANNELS; i++)
    {
        if (channels[i].debug_log)
            fclose(channels[i].debug_log);
    }

    return 0;
}