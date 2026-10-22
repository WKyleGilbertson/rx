#include <iostream>
#include <fstream>
#include <chrono>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include "NvramStorage.h"

int main() {
    HotStartNavState state = {};
    state.magic = 0x484F5453; // "HOTS"
    state.last_lat_deg = 39.983378321868884;
    state.last_lon_deg = -105.13598495162547;
    state.last_alt_m = 1625.0f;

    // Grab live system epoch time (synced to RTC)
    auto now = std::chrono::system_clock::now();
    state.rtc_unix_sec = (uint32_t)std::chrono::system_clock::to_time_t(now);
    state.tcxo_drift_ppb = 0.0f;
    state.valid_prn_mask = 0xFFFFFFFF; // Assume all 32 GPS PRNs eligible

    // Compute checksum over payload
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&state);
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < sizeof(HotStartNavState) - 4; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) {
            crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1)));
        }
    }
    state.checksum = ~crc;

    if (NvramStorage::save(state)) {
        std::cout << "[+] Successfully wrote Louisville test fix to MAX31343 SRAM." << std::endl;
        std::cout << "    Lat:  " << state.last_lat_deg << std::endl;
        std::cout << "    Lon:  " << state.last_lon_deg << std::endl;
        std::cout << "    Time: " << state.rtc_unix_sec << " (Unix s)" << std::endl;
        return 0;
    } else {
        std::cerr << "[-] Failed to write to NVRAM!" << std::endl;
        return 1;
    }
}