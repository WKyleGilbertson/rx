#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "version.h"
#include "NavEngine.hpp"

static std::atomic<bool> g_running(true);
static std::atomic<bool> g_debug_log_enabled(true);
static void sigterm_handler(int) { g_running = false; }

static std::string get_log_path(const char* filename)
{
    const char* env = std::getenv("L1IF_LOG_DIR");
    std::string dir = (env && env[0]) ? env : "/tmp/l1if";
    mkdir(dir.c_str(), 0777);
    return dir + "/" + filename;
}

static void write_debug_log(const std::string& message)
{
    if (!g_debug_log_enabled.load()) return;
    static std::ofstream log_file;
    static std::mutex log_mtx;
    std::lock_guard<std::mutex> lock(log_mtx);
    if (!log_file.is_open()) {
        log_file.open(get_log_path("nav_debug.log"), std::ios_base::out | std::ios_base::app);
    }
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);
        std::tm tm_local{};
        localtime_r(&in_time_t, &tm_local);

        if (!message.empty() && (message[0] == '-' || message.find('|') != std::string::npos)) {
            log_file << message << "\n";
        } else {
            log_file << "[" << std::put_time(&tm_local, "%Y-%m-%d %H:%M:%S") << "] "
                     << message << "\n";
        }
        log_file.flush();
    }
}

int main(int argc, char* argv[])
{
    bool bin_log_en = false;
    bool bin_log_cli_en = false;
    bool dbg_log_en = true;
    bool replay_requested = false;
    std::string replay_path;
    const char* env_bin = std::getenv("L1IF_BIN_LOG");
    if (env_bin && env_bin[0] == '1') bin_log_en = true;
    const char* env_dbg = std::getenv("L1IF_DEBUG_LOG");
    if (env_dbg && env_dbg[0] == '0') dbg_log_en = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--no-bin-log") {
            bin_log_en = false;
            bin_log_cli_en = false;
        } else if (arg == "--bin-log") {
            bin_log_en = true;
            bin_log_cli_en = true;
        } else if (arg == "--no-debug-log") {
            dbg_log_en = false;
        } else if (arg == "--debug-log") {
            dbg_log_en = true;
        } else if (arg == "--replay") {
            replay_requested = true;
            if (i + 1 < argc) {
                replay_path = argv[++i];
            } else {
                std::fprintf(stderr, "[-] --replay requires a <file.bin> argument\n");
                return 1;
            }
        } else if (arg.rfind("--replay=", 0) == 0) {
            replay_requested = true;
            replay_path = arg.substr(9);
        }
    }

    if (replay_requested) {
        if (replay_path.empty()) {
            std::fprintf(stderr, "[-] --replay requires a non-empty <file.bin> path\n");
            return 1;
        }
        NavEngine engine;
        engine.set_bin_log_enabled(bin_log_cli_en);
        auto quiet_log = [](const std::string&) {};
        if (!engine.init_replay(quiet_log, quiet_log)) {
            std::fprintf(stderr, "[-] l1ifnavd failed to initialize replay mode\n");
            return 1;
        }
        NavReplayStats stats{};
        const int rc = engine.replay_file(replay_path, &stats);
        engine.shutdown();
        if (rc != 0) {
            std::fprintf(stderr, "[-] Replay failed (%d): %s\n", rc, stats.error_msg.c_str());
            return rc;
        }
        std::printf("[NAV REPLAY] file=%s records=%llu raw_nav=%llu sync_obs=%llu trk_snap=%llu fixes=%llu/%llu",
                    replay_path.c_str(),
                    static_cast<unsigned long long>(stats.records_total),
                    static_cast<unsigned long long>(stats.raw_nav_pkts),
                    static_cast<unsigned long long>(stats.sync_obs_pkts),
                    static_cast<unsigned long long>(stats.trk_snap_pkts),
                    static_cast<unsigned long long>(stats.pvt_fixes),
                    static_cast<unsigned long long>(stats.pvt_epochs));
        if (stats.last_pvt.valid) {
            std::printf(" | last=(%.6f, %.6f, %.1f m, %d SVs, PDOP %.2f)",
                        stats.last_pvt.lat_deg, stats.last_pvt.lon_deg,
                        stats.last_pvt.alt_m, stats.last_pvt.num_sats,
                        stats.last_pvt.pdop);
        }
        std::printf("\n");
        return 0;
    }

    g_debug_log_enabled.store(dbg_log_en);

    std::signal(SIGINT, sigterm_handler);
    std::signal(SIGTERM, sigterm_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    std::string nav_log_path = dbg_log_en ? get_log_path("nav_debug.log") : "/dev/null";
    FILE* log_fp1 = std::freopen(nav_log_path.c_str(), "a", stdout);
    FILE* log_fp2 = std::freopen(nav_log_path.c_str(), "a", stderr);
    (void)log_fp1;
    (void)log_fp2;
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::setvbuf(stderr, nullptr, _IOLBF, 0);

    SWV ver = Version::get();
    std::string ver_msg = "[+] Started l1ifnavd (" + std::string(ver.Name) +
                          " v" + std::to_string(ver.Major) + "." +
                          std::to_string(ver.Minor) + "." + std::to_string(ver.Patch) +
                          ") [SW:" + std::string(ver.GitCI).substr(0, 8) +
                          " | DRV:" + std::string(ver.DrvGitCI).substr(0, 8) +
                          " | GW:" + std::string(ver.GwGitCI).substr(0, 16) + "]";
    write_debug_log(ver_msg);
    Version::print();

    NavEngine engine;
    engine.set_bin_log_enabled(bin_log_en);
    engine.set_debug_log_toggle_cb([](bool en) { g_debug_log_enabled.store(en); });
    if (!engine.init(write_debug_log, write_debug_log)) {
        write_debug_log("[-] l1ifnavd failed to initialize NavEngine");
        return 1;
    }

    while (g_running) {
        engine.step();
        usleep(20000); // 50 Hz executive & SPSC telemetry ring poll
    }

    write_debug_log("[*] l1ifnavd shutting down cleanly...");
    engine.shutdown();
    return 0;
}
