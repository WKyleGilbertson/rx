// NvramStorage.h
#pragma once
#include <cstdint>
#include <string>
#include <fstream>
#include <fcntl.h>
#include <unistd.h>

enum class NavStateLevel { 
    ICE = 1,  // Frozen: No apriori information
    COLD = 2, // Prior position and time only
    WARM = 3, // Valid Almanac loaded
    HOT = 4   // Fully validated Ephemeris loaded
};

struct HotStartNavState {
    uint32_t magic;
    double   last_lat_deg;
    double   last_lon_deg;
    float    last_alt_m;
    uint32_t rtc_unix_sec;
    float    tcxo_drift_ppb;
    uint32_t valid_prn_mask;
    NavStateLevel nav_state; // <-- Added NavStateLevel
    uint32_t checksum;
} __attribute__((packed));

class NvramStorage {
public:
    static std::string find_nvram_path() {
        for (int i = 0; i < 4; ++i) {
            std::string base = "/sys/class/rtc/rtc" + std::to_string(i);
            std::string name_path = base + "/device/name";
            std::ifstream f(name_path);
            if (f.is_open()) {
                std::string name;
                f >> name;
                if (name.find("max31343") != std::string::npos) {
                    return base + "/device/userram";
                }
            }
        }
        return "/sys/class/rtc/rtc1/device/userram";
    }

    static bool save(const HotStartNavState &st) {
        std::string path = find_nvram_path();
        int fd = open(path.c_str(), O_WRONLY);
        if (fd < 0) return false;
        ssize_t written = pwrite(fd, &st, sizeof(st), 0);
        close(fd);
        return (written == sizeof(st));
    }

    static bool load(HotStartNavState &st) {
        std::string path = find_nvram_path();
        int fd = open(path.c_str(), O_RDONLY);
        if (fd < 0) return false;
        ssize_t rd = pread(fd, &st, sizeof(st), 0);
        close(fd);
        if (rd != sizeof(st) || st.magic != 0x484F5453) {
            return false;
        }
        return (compute_crc32(&st, sizeof(st) - 4) == st.checksum);
    }

    static bool purge() {
        HotStartNavState empty_state = {};
        empty_state.magic = 0x00000000; // Destroy the magic word
        empty_state.nav_state = NavStateLevel::ICE;
        std::string path = find_nvram_path();
        int fd = open(path.c_str(), O_WRONLY | O_TRUNC);
        if (fd < 0) return false;
        ssize_t written = pwrite(fd, &empty_state, sizeof(empty_state), 0);
        close(fd);
        return (written == sizeof(empty_state));
    }

private:
    static uint32_t compute_crc32(const void* data, size_t len) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        uint32_t crc = 0xFFFFFFFF;
        for (size_t i = 0; i < len; ++i) {
            crc ^= p[i];
            for (int k = 0; k < 8; ++k) {
                crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1)));
            }
        }
        return ~crc;
    }
};