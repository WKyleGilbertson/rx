#define _GNU_SOURCE
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "nav_engine_c.h"
#include "version.h"

static _Atomic bool g_running = true;
static _Atomic bool g_debug_log_enabled = true;
static pthread_mutex_t g_log_mtx = PTHREAD_MUTEX_INITIALIZER;
static FILE *g_log_fp = NULL;
static l1if_c_nav_engine_t g_engine;

static void sigterm_handler(int sig) {
    (void)sig;
    atomic_store(&g_running, false);
}

static void get_log_path(const char *filename, char *out, size_t cap) {
    const char *env = getenv("L1IF_LOG_DIR");
    const char *dir = (env && env[0]) ? env : "/tmp/l1if";
    mkdir(dir, 0777);
    snprintf(out, cap, "%s/%s", dir, filename);
}

static void write_debug_log(const char *message, void *ctx) {
    (void)ctx;
    if (!message || !atomic_load(&g_debug_log_enabled)) return;
    pthread_mutex_lock(&g_log_mtx);
    if (!g_log_fp) {
        char path[256];
        get_log_path("nav_debug.log", path, sizeof(path));
        g_log_fp = fopen(path, "a");
    }
    if (g_log_fp) {
        if (message[0] == '-' || strchr(message, '|') != NULL) {
            fprintf(g_log_fp, "%s\n", message);
        } else {
            time_t now = time(NULL);
            struct tm tm_local;
            localtime_r(&now, &tm_local);
            char tbuf[32];
            strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tm_local);
            fprintf(g_log_fp, "[%s] %s\n", tbuf, message);
        }
        fflush(g_log_fp);
    }
    pthread_mutex_unlock(&g_log_mtx);
}

static void quiet_log(const char *msg, void *ctx) {
    (void)msg; (void)ctx;
}

static void on_dbg_log_toggle(bool en, void *ctx) {
    (void)ctx;
    atomic_store(&g_debug_log_enabled, en);
}

int main(int argc, char *argv[]) {
    bool bin_log_en = false;
    bool bin_log_cli_en = false;
    bool dbg_log_en = true;
    bool replay_requested = false;
    const char *replay_path = NULL;

    const char *env_bin = getenv("L1IF_BIN_LOG");
    if (env_bin && env_bin[0] == '1') bin_log_en = true;
    const char *env_dbg = getenv("L1IF_DEBUG_LOG");
    if (env_dbg && env_dbg[0] == '0') dbg_log_en = false;

    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (strcmp(arg, "--no-bin-log") == 0) {
            bin_log_en = false; bin_log_cli_en = false;
        } else if (strcmp(arg, "--bin-log") == 0) {
            bin_log_en = true; bin_log_cli_en = true;
        } else if (strcmp(arg, "--no-debug-log") == 0) {
            dbg_log_en = false;
        } else if (strcmp(arg, "--debug-log") == 0) {
            dbg_log_en = true;
        } else if (strcmp(arg, "--replay") == 0) {
            replay_requested = true;
            if (i + 1 < argc) {
                replay_path = argv[++i];
            } else {
                fprintf(stderr, "[-] --replay requires a <file.bin> argument\n");
                return 1;
            }
        } else if (strncmp(arg, "--replay=", 9U) == 0) {
            replay_requested = true;
            replay_path = arg + 9;
        }
    }

    l1if_c_nav_engine_construct(&g_engine);

    if (replay_requested) {
        if (!replay_path || replay_path[0] == '\0') {
            fprintf(stderr, "[-] --replay requires a non-empty <file.bin> path\n");
            l1if_c_nav_engine_shutdown(&g_engine);
            return 1;
        }
        g_engine.bin_log_enabled = bin_log_cli_en;
        if (!l1if_c_nav_engine_init_replay(&g_engine, quiet_log, quiet_log, NULL)) {
            fprintf(stderr, "[-] l1ifnavd failed to initialize replay mode\n");
            l1if_c_nav_engine_shutdown(&g_engine);
            return 1;
        }
        l1if_c_replay_stats_t stats;
        int rc = l1if_c_nav_engine_replay_file(&g_engine, replay_path, &stats);
        l1if_c_nav_engine_shutdown(&g_engine);
        if (rc != 0) {
            fprintf(stderr, "[-] Replay failed (%d): %s\n", rc, stats.error_msg);
            return rc;
        }
        printf("[NAV REPLAY] file=%s records=%llu raw_nav=%llu sync_obs=%llu trk_snap=%llu fixes=%llu/%llu",
               replay_path,
               (unsigned long long)stats.records_total,
               (unsigned long long)stats.raw_nav_pkts,
               (unsigned long long)stats.sync_obs_pkts,
               (unsigned long long)stats.trk_snap_pkts,
               (unsigned long long)stats.pvt_fixes,
               (unsigned long long)stats.pvt_epochs);
        if (stats.last_pvt.valid) {
            printf(" | last=(%.6f, %.6f, %.1f m, %d SVs, PDOP %.2f)",
                   stats.last_pvt.lat_deg, stats.last_pvt.lon_deg,
                   stats.last_pvt.alt_m, stats.last_pvt.num_sats,
                   stats.last_pvt.pdop);
        }
        printf("\n");
        return 0;
    }

    atomic_store(&g_debug_log_enabled, dbg_log_en);
    signal(SIGINT, sigterm_handler);
    signal(SIGTERM, sigterm_handler);
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);

    char nav_log_path[256];
    if (dbg_log_en) get_log_path("nav_debug.log", nav_log_path, sizeof(nav_log_path));
    else snprintf(nav_log_path, sizeof(nav_log_path), "/dev/null");

    FILE *fp1 = freopen(nav_log_path, "a", stdout);
    FILE *fp2 = freopen(nav_log_path, "a", stderr);
    (void)fp1; (void)fp2;
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    SWV ver = get_version_info();
    char ver_msg[256];
    snprintf(ver_msg, sizeof(ver_msg),
             "[+] Started l1ifnavd (%s v%u.%u.%u) [SW:%.8s | DRV:%.8s | GW:%.16s]",
             ver.Name, ver.Major, ver.Minor, ver.Patch, ver.GitCI, ver.DrvGitCI, ver.GwGitCI);
    write_debug_log(ver_msg, NULL);
    print_version_info();

    g_engine.bin_log_enabled = bin_log_en;
    l1if_c_nav_engine_set_dbg_toggle_cb(&g_engine, on_dbg_log_toggle, NULL);
    if (!l1if_c_nav_engine_init(&g_engine, write_debug_log, write_debug_log, NULL)) {
        write_debug_log("[-] l1ifnavd failed to initialize NavEngine", NULL);
        l1if_c_nav_engine_shutdown(&g_engine);
        return 1;
    }

    while (atomic_load(&g_running)) {
        l1if_c_nav_engine_step(&g_engine);
        usleep(20000);
    }

    write_debug_log("[*] l1ifnavd shutting down cleanly...", NULL);
    l1if_c_nav_engine_shutdown(&g_engine);
    if (g_log_fp) { fclose(g_log_fp); g_log_fp = NULL; }
    return 0;
}
