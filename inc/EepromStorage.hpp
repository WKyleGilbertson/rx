// EepromStorage.hpp
#pragma once
#include <iostream>
#include <cstdint>
#include <vector>
#include <queue>
#include <thread>
#include <pthread.h>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <cstring>
#include <unordered_map>
#include <array>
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

    static EepromStorage& getInstance() {
        static EepromStorage instance;
        return instance;
    }

    // Asynchronous non-blocking write queued from NavDecoder (with RAM deduplication)
    void queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
        uint16_t addr = 0;
        if (!hal_eeprom_calc_subframe_addr(prn, subframe_id, page_id, &addr)) {
            return;
        }

        // Check RAM cache: compare Words 3..10 (indices 2..9) so changing TOW in Word 2 doesn't trigger writes
        {
            std::lock_guard<std::mutex> lock(mtx_);
            auto it = slot_cache_.find(addr);
            if (it != slot_cache_.end()) {
                bool identical = true;
                for (int i = 2; i < 10; ++i) {
                    if ((it->second[i] & 0xFFFFFFU) != (words[i] & 0xFFFFFFU)) {
                        identical = false;
                        break;
                    }
                }
                if (identical) return; // Already in EEPROM! Skip I2C write.
            }
            for (int i = 0; i < 10; ++i) {
                slot_cache_[addr][i] = words[i] & 0xFFFFFFU;
            }
        }

        std::vector<uint8_t> buffer(40);
        for (int i = 0; i < 10; ++i) {
            buffer[i * 4 + 0] = (words[i] >> 24) & 0xFF;
            buffer[i * 4 + 1] = (words[i] >> 16) & 0xFF;
            buffer[i * 4 + 2] = (words[i] >> 8)  & 0xFF;
            buffer[i * 4 + 3] =  words[i]        & 0xFF;
        }

        {
            std::lock_guard<std::mutex> lock(mtx_);
            queue_.push({addr, std::move(buffer)});
        }
        cv_.notify_one();
    }

    // Synchronous block read via Pure-C HAL
    bool read_block(uint16_t mem_addr, uint8_t* buffer, size_t length) {
        return hal_eeprom_read_block(mem_addr, buffer, length);
    }

    // Reads a 40-byte stored subframe and unpacks into 10x 24-bit words via Pure-C HAL
    bool read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
        if (hal_eeprom_read_subframe_words(mem_addr, words)) {
            std::lock_guard<std::mutex> lock(mtx_);
            for (int i = 0; i < 10; ++i) {
                slot_cache_[mem_addr][i] = words[i] & 0xFFFFFFU;
            }
            return true;
        }
        return false;
    }

    // Wipes a specified memory region on 64-byte page boundaries
    void purge_region(uint16_t start_addr, size_t length) {
        for (size_t offset = 0; offset < length; offset += 64) {
            uint16_t addr = start_addr + offset;
            std::vector<uint8_t> chunk(40, 0x00);
            {
                std::lock_guard<std::mutex> lock(mtx_);
                slot_cache_.erase(addr);
                queue_.push({addr, std::move(chunk)});
            }
        }
        cv_.notify_one();
    }

    void purge_ephemeris() {
        purge_region(BASE_SF123, 6144);
    }

    void purge_almanac() {
        purge_region(BASE_SF4, 2048);
        purge_region(BASE_SF5, 2048);
    }


private:
    EepromStorage() : running_(true) {
        worker_ = std::thread(&EepromStorage::writer_thread, this);
    }

    ~EepromStorage() {
        running_ = false;
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    void writer_thread() {
        pthread_setname_np(pthread_self(), "EEPROM_Write");
        while (running_) {
            EepromWriteTask task;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait(lock, [this] { return !queue_.empty() || !running_; });
                if (!running_ && queue_.empty()) break;
                task = std::move(queue_.front());
                queue_.pop();
            }

            hal_eeprom_write_block(task.mem_addr, task.data.data(), task.data.size());
        }
    }

    std::unordered_map<uint16_t, std::array<uint32_t, 10>> slot_cache_;
    std::queue<EepromWriteTask> queue_;
    std::mutex mtx_;
    std::mutex i2c_bus_mtx_;
    std::condition_variable cv_;
    std::atomic<bool> running_;
    std::thread worker_;
};