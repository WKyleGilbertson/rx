#include <iostream>
#include <iomanip>
#include <chrono>
#include "NvramStorage.h"

int main() {
    HotStartNavState state = {};
    state.magic = 0x484F5453; // "HOTS"
    // 9.78-hour RTK-surveyed antenna phase center (Louisville, CO; WGS-84)
    state.last_lat_deg = 39.98337652;
    state.last_lon_deg = -105.13598834;
    state.last_alt_m = 1629.707f;

    // Grab live system epoch time (synced to RTC)
    auto now = std::chrono::system_clock::now();
    state.rtc_unix_sec = (uint32_t)std::chrono::system_clock::to_time_t(now);
    state.tcxo_drift_ppb = 0.0f;
    state.valid_prn_mask = 0xFFFFFFFF; // Assume all 32 GPS PRNs eligible

    if (hal_nvram_save(state)) {
        std::cout << "[+] Successfully wrote Louisville test fix to MAX31343 SRAM." << std::endl;
        std::cout << std::fixed << std::setprecision(8)
                  << "    Lat:  " << state.last_lat_deg << std::endl
                  << "    Lon:  " << state.last_lon_deg << std::endl
                  << std::setprecision(3)
                  << "    Alt:  " << state.last_alt_m << " m" << std::endl;
        std::cout << "    Time: " << state.rtc_unix_sec << " (Unix s)" << std::endl;
        return 0;
    } else {
        std::cerr << "[-] Failed to write to NVRAM!" << std::endl;
        return 1;
    }
}
