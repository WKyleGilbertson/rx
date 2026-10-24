#pragma once
#include <cstdint>
#include <string>
#include <fstream>
#include <fcntl.h>
#include <unistd.h>
#include "l1ifutil.h"     // Pulls in HotStartNavState safely
#include "NavTypes.hpp"   // Pulls in StartMode enum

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

    static bool save(HotStartNavState st) { // Pass by value to mutate CRC
        st.checksum = compute_crc32(&st, sizeof(st) - 4);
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
        empty_state.magic = 0x00000000;
        empty_state.nav_state = static_cast<uint32_t>(StartMode::COLD);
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