#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "eeprom_storage_c.h"
#include "l1if_hal.h"

class EepromStorage {
public:
    static constexpr const char* I2C_DEV = "/dev/i2c-0";
    static constexpr uint8_t I2C_ADDR = 0x50;

    static constexpr uint16_t BASE_SF123 = L1IF_EEPROM_BASE_SF123;
    static constexpr uint16_t BASE_SF4   = L1IF_EEPROM_BASE_SF4;
    static constexpr uint16_t BASE_SF5   = L1IF_EEPROM_BASE_SF5;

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

    std::atomic<bool> running_;
};
