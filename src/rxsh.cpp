#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <ncurses.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "version.h"
#include "NavEngine.hpp"
#include "NcursesDisplay.hpp"

static std::atomic<bool> g_running(true);
static void sigint_handler(int) { g_running = false; }

static std::string get_log_path(const char* filename)
{
    const char* env = std::getenv("L1IF_LOG_DIR");
    std::string dir = (env && env[0]) ? env : "/tmp/l1if";
    mkdir(dir.c_str(), 0777);
    return dir + "/" + filename;
}

static void write_debug_log(const std::string& message)
{
    static std::ofstream log_file(get_log_path("nav_debug.log"), std::ios_base::out | std::ios_base::app);
    static std::mutex log_mtx;
    std::lock_guard<std::mutex> lock(log_mtx);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto in_time_t = std::chrono::system_clock::to_time_t(now);

        if (!message.empty() && (message[0] == '-' || message.find('|') != std::string::npos)) {
            log_file << message << "\n";
        } else {
            log_file << "[" << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S") << "] "
                     << message << "\n";
        }
        log_file.flush();
    }
}

int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;
    std::signal(SIGINT, sigint_handler);
    std::signal(SIGHUP, SIG_IGN);
    std::signal(SIGPIPE, SIG_IGN);

    NcursesDisplay display;
    if (!display.init()) {
        std::cerr << "[-] Failed to initialize ncurses on /dev/tty\n";
        return 1;
    }
    int current_page = 1;

    std::string nav_log_path = get_log_path("nav_debug.log");
    FILE* log_fp1 = freopen(nav_log_path.c_str(), "a", stdout);
    FILE* log_fp2 = freopen(nav_log_path.c_str(), "a", stderr);
    (void)log_fp1;
    (void)log_fp2;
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
                          std::to_string(ver.Minor) + "." + std::to_string(ver.Patch) +
                          " [SW:" + std::string(ver.GitCI).substr(0, 8) +
                          " | DRV:" + std::string(ver.DrvGitCI).substr(0, 8) +
                          " | GW:" + std::string(ver.GwGitCI).substr(0, 16) + "]";
    push_log(ver_msg);
    Version::print();

    NavEngine engine;
    if (!engine.init(push_log, write_debug_log)) {
        display.shutdown();
        return 1;
    }

    while (g_running) {
        if (engine.step()) {
            const auto& snap = engine.snapshot();
            const auto& pvt  = engine.last_pvt();
            std::lock_guard<std::mutex> lk(log_mutex);
            if (current_page == 2) {
                display.render_page2(snap.epoch_counter_ms, pvt);
            } else if (current_page == 3) {
                int active_gps = 0, active_waas = 0;
                for (int c = 0; c < NUM_CHANNELS; c++) {
                    if (snap.channels[c].state != TrackingState::IDLE) {
                        if (snap.channels[c].prn <= 32) active_gps++;
                        else active_waas++;
                    }
                }
                double current_tow = (engine.latest_gps_week() > 0 && pvt.valid) ? pvt.rx_tow_sec : 0.0;
                display.render_page3(engine.targets(), engine.ui_channels(),
                                     active_gps, active_waas, pvt, current_tow);
            } else {
                display.render(snap.epoch_counter_ms, engine.start_mode(), engine.paradigm(),
                               engine.is_scanning(), engine.latest_gps_week(), pvt,
                               engine.ui_channels(), sys_log, ver, engine.search_ms());
            }
        }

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
            engine.trigger_csv_dump();
        } else if (key == 's' || key == 'S') {
            engine.trigger_scan();
        } else if (key == 'm' || key == 'M') {
            engine.cycle_search_ms();
        } else if (key == 'r' || key == 'R') {
            engine.toggle_raw_stream();
        } else if (key == '7') {
            engine.purge_level(1);
        } else if (key == '8') {
            engine.purge_level(2);
        } else if (key == '9') {
            engine.purge_level(3);
        }

        usleep(20000); // 50 Hz UI/RingBuffer poll
    }

    display.shutdown();
    engine.shutdown();
    return 0;
}
