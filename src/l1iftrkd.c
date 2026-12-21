#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "l1if_hal.h"
#include "l1iftrkd_chan.h"
#include "spc.h"
#include "tracking_ipc.h"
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

static void init_daemon_runtime(void)
{
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);
}

static uint8_t parse_u8_clamped(const char *s, uint8_t lo, uint8_t hi)
{
    if (!s || !s[0]) return lo;
    long v = strtol(s, NULL, 10);
    if (v < (long)lo) return lo;
    if (v > (long)hi) return hi;
    return (uint8_t)v;
}

static uint8_t parse_pdi_ms_to_nms(const char *s)
{
    if (!s || !s[0]) return (uint8_t)SPC_NMS_1MS;
    long ms = strtol(s, NULL, 10);
    if (ms >= 10L) return (uint8_t)SPC_NMS_10MS;
    if (ms >= 5L)  return (uint8_t)SPC_NMS_5MS;
    if (ms >= 2L)  return (uint8_t)SPC_NMS_2MS;
    return (uint8_t)SPC_NMS_1MS;
}

static void parse_runtime_cfg(int argc, char *argv[], trkd_runtime_cfg_t *cfg)
{
    cfg->default_spacing = (uint8_t)SPC_SPACING_NARROW;
    cfg->default_max_nms = (uint8_t)SPC_NMS_10MS;
    cfg->diag_verbose    = false;

    const char *diag_env = getenv("L1IF_TRKD_DIAG");
    if (diag_env && diag_env[0] == '1') {
        cfg->diag_verbose = true;
    }
    const char *sp_env = getenv("L1IF_TRKD_SPACING");
    if (sp_env && sp_env[0] != '\0') {
        cfg->default_spacing = parse_u8_clamped(sp_env, (uint8_t)SPC_SPACING_MIN, (uint8_t)SPC_SPACING_MAX);
    }
    const char *nms_env = getenv("L1IF_TRKD_MAX_NMS");
    if (nms_env && nms_env[0] != '\0') {
        cfg->default_max_nms = parse_u8_clamped(nms_env, (uint8_t)SPC_NMS_MIN, (uint8_t)SPC_NMS_MAX);
    }
    const char *pdi_env = getenv("L1IF_TRKD_MAX_PDI_MS");
    if (pdi_env && pdi_env[0] != '\0') {
        cfg->default_max_nms = parse_pdi_ms_to_nms(pdi_env);
    }

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--diag") == 0) {
            cfg->diag_verbose = true;
        } else if (strcmp(argv[i], "--spacing") == 0 && (i + 1) < argc) {
            cfg->default_spacing = parse_u8_clamped(argv[++i], (uint8_t)SPC_SPACING_MIN, (uint8_t)SPC_SPACING_MAX);
        } else if (strncmp(argv[i], "--spacing=", 10U) == 0) {
            cfg->default_spacing = parse_u8_clamped(argv[i] + 10, (uint8_t)SPC_SPACING_MIN, (uint8_t)SPC_SPACING_MAX);
        } else if (strcmp(argv[i], "--max-nms") == 0 && (i + 1) < argc) {
            cfg->default_max_nms = parse_u8_clamped(argv[++i], (uint8_t)SPC_NMS_MIN, (uint8_t)SPC_NMS_MAX);
        } else if (strncmp(argv[i], "--max-nms=", 10U) == 0) {
            cfg->default_max_nms = parse_u8_clamped(argv[i] + 10, (uint8_t)SPC_NMS_MIN, (uint8_t)SPC_NMS_MAX);
        } else if (strcmp(argv[i], "--max-pdi-ms") == 0 && (i + 1) < argc) {
            cfg->default_max_nms = parse_pdi_ms_to_nms(argv[++i]);
        } else if (strncmp(argv[i], "--max-pdi-ms=", 13U) == 0) {
            cfg->default_max_nms = parse_pdi_ms_to_nms(argv[i] + 13);
        }
    }
}

int main(int argc, char *argv[])
{
    trkd_runtime_cfg_t rt_cfg;
    parse_runtime_cfg(argc, argv, &rt_cfg);
    init_daemon_runtime();

    signal(SIGINT, sigint_handler);
    signal(SIGTERM, sigint_handler);
    signal(SIGUSR1, sigusr1_handler);

    shm_unlink("/l1if_telemetry");

    int shm_fd = shm_open("/l1if_telemetry", O_CREAT | O_RDWR, 0666);
    if (shm_fd < 0) {
        perror("[-] Failed to open shared memory");
        return 1;
    }
    fchmod(shm_fd, 0666);
    if (ftruncate(shm_fd, sizeof(l1if_shm_block_t)) < 0) {
        perror("[-] Failed to size shared memory");
        close(shm_fd);
        return 1;
    }

    l1if_shm_block_t *shm_block = (l1if_shm_block_t *)mmap(
        NULL, sizeof(l1if_shm_block_t), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm_block == MAP_FAILED) {
        perror("[-] Failed to mmap shared memory");
        close(shm_fd);
        return 1;
    }

    c_spsc_ring_buffer_t *ring_buffer = &shm_block->telemetry;
    ipc_queue_t *cmd_queue            = &shm_block->cmd_ring;
    atomic_init(&ring_buffer->head, 0);
    atomic_init(&ring_buffer->tail, 0);
    atomic_init(&cmd_queue->head, 0);
    atomic_init(&cmd_queue->tail, 0);

    int spc_fd = hal_spc_open();
    if (spc_fd < 0) {
        perror("[-] Failed to open /dev/spc. Is spc.ko loaded?");
        munmap(shm_block, sizeof(l1if_shm_block_t));
        close(shm_fd);
        return 1;
    }

    struct sched_param sch_params;
    memset(&sch_params, 0, sizeof(sch_params));
    sch_params.sched_priority = 90;
    if (sched_setscheduler(0, SCHED_FIFO, &sch_params) < 0) {
        trkd_log("[!] Warning: Failed to set SCHED_FIFO. Run with sudo for hard RT determinism.");
    }

    trkd_active_channel_t channels[NUM_CHANNELS];
    memset(channels, 0, sizeof(channels));

    struct spc_epoch_data raw_epoch;
    struct TrackingEpochSnapshot snap;
    memset(&snap, 0, sizeof(snap));

    SWV ver = get_version_info();
    snprintf(shm_block->trkd_git_ci, sizeof(shm_block->trkd_git_ci), "%s", ver.GitCI);
    snprintf(shm_block->trkd_build_date, sizeof(shm_block->trkd_build_date), "%s", ver.BuildDate);
    trkd_log("=== %s v%u.%u.%u Built: %s GitTag:%07x GitCI:%s ===",
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.BuildDate, ver.GitTag, ver.GitCI);
    trkd_log("[+] Tracking Daemon active (100% Pure C | target_spacing=%u max_nms=%u (%ums)). Awaiting OSAL commands...",
             (unsigned)rt_cfg.default_spacing, (unsigned)rt_cfg.default_max_nms,
             (unsigned)spc_nms_to_ms(rt_cfg.default_max_nms));

    while (g_running) {
        struct ChannelControlCommand cmd;
        while (ipc_queue_recv(cmd_queue, &cmd, 0) == IPC_OK) {
            trkd_handle_cmd(spc_fd, channels, &cmd, &rt_cfg);
        }

        if (g_trigger_log) {
            g_trigger_log = 0;
            trkd_start_debug_logs(channels);
        }

        ssize_t bytes = hal_spc_read_epoch(spc_fd, &raw_epoch);
        if (!g_running) break;
        if (bytes < 0) {
            if (errno == EINTR) break;
            continue;
        }
        if (bytes != (ssize_t)sizeof(raw_epoch)) continue;

        snap.epoch_counter_ms = raw_epoch.system_epoch;
        snap.raw_timestamp = raw_epoch.ch[0].carrier_phase;

        for (uint8_t c = 0U; c < NUM_CHANNELS; ++c) {
            trkd_process_channel_epoch(spc_fd, c, &channels[c], &raw_epoch.ch[c],
                                       &snap.channels[c], snap.epoch_counter_ms, &rt_cfg);
        }

        c_spsc_push(ring_buffer, &snap);
    }

    trkd_log("[+] Shutting down Tracking Daemon...");
    hal_spc_close(spc_fd);
    munmap(shm_block, sizeof(l1if_shm_block_t));
    close(shm_fd);
    shm_unlink("/l1if_telemetry");
    trkd_close_debug_logs(channels);
    return 0;
}
