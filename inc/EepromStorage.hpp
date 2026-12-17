#pragma once
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <queue>
#include <thread>
#include <unordered_map>
#include <vector>
#include "l1if_hal.h"

struct EepromWriteTask {
    uint16_t mem_addr;
    std::vector<uint8_t> data;
};

class EepromStorage {
public:
    static constexpr const char* I2C_DEV = "/dev/i2c-0";
    static constexpr uint8_t I2C_ADDR = 0x50; // 24CS256 256-Kbit (32 KB) EEPROM

    // Memory Map Defines (64-byte page aligned so 40B writes NEVER wrap across 64B EEPROM pages)
    static constexpr uint16_t BASE_SF123 = 0x0000; // 32 PRNs * 3 SFs * 64B = 6144 bytes (0x0000..0x17FF)
    static constexpr uint16_t BASE_SF4   = 0x1800; // 32 pages * 64B = 2048 bytes        (0x1800..0x1FFF)
    static constexpr uint16_t BASE_SF5   = 0x2000; // 32 pages * 64B = 2048 bytes        (0x2000..0x27FF)

    static EepromStorage& getInstance();
    static void set_writes_enabled(bool en) { writes_enabled_flag().store(en); }
    static bool writes_enabled() { return writes_enabled_flag().load(); }

    void queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]);
    bool read_block(uint16_t mem_addr, uint8_t* buffer, size_t length);
    bool read_subframe_words(uint16_t mem_addr, uint32_t words[10]);
    void purge_region(uint16_t start_addr, size_t length);
    void purge_ephemeris();
    void purge_almanac();

private:
    static std::atomic<bool>& writes_enabled_flag() {
        static std::atomic<bool> en{true};
        return en;
    }
    EepromStorage();
    ~EepromStorage();
    void writer_thread();

    std::unordered_map<uint16_t, std::array<uint32_t, 10>> slot_cache_;
    std::queue<EepromWriteTask> queue_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::atomic<bool> running_;
    std::thread worker_;
};
