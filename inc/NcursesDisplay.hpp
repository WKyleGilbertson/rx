#include "l1if_proto.h"
#pragma once
#include <ncurses.h>
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>
#include "version.h"
#include "NavTypes.hpp"
#include "ChannelManager.hpp"
#include "PvtSolver.hpp"
#include "SearchManager.hpp"

class NcursesDisplay {
public:
    static constexpr short PAIR_VALID_GREEN  = 1;
    static constexpr short PAIR_INVALID_RED  = 2;
    static constexpr short PAIR_HEADER_CYAN  = 3;
    static constexpr short PAIR_NEUTRAL      = 4;
    static constexpr short PAIR_TRACK_YELLOW = 5;
    static constexpr short PAIR_DIM_GRAY     = 6;

    bool init();
    void shutdown();
    static std::string format_rtc_hms();

    void render(uint64_t epoch_ms,
                StartMode start_mode,
                SearchParadigm paradigm,
                bool is_scanning,
                uint32_t gps_week,
                const PvtSolution& pvt,
                const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                const std::deque<std::string>& sys_log,
                const SWV& ver,
                int search_ms);

    void render_page2(uint64_t epoch_ms, const PvtSolution& pvt,
                      WaasMode waas_mode = WaasMode::BETA0, uint8_t waas_applied = 0,
                      const l1if_rtk_pvt_t* rtk = nullptr);

    void render_page3(const std::vector<SeedTarget>& targets,
                      const std::array<ChannelUiSnapshot, NUM_CHANNELS>& chans,
                      int active_gps, int active_waas,
                      const PvtSolution& pvt, double tow_sec,
                      const l1if_sky_map_t* sky_map = nullptr);

private:
    FILE* tty_fp_ = nullptr;
    SCREEN* main_scr_ = nullptr;
    std::string rxid_;
};
