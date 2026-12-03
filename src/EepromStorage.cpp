#include "EepromStorage.hpp"
#include <pthread.h>
#include <utility>

EepromStorage& EepromStorage::getInstance() {
    static EepromStorage instance;
    return instance;
}

EepromStorage::EepromStorage() : running_(true) {
    worker_ = std::thread(&EepromStorage::writer_thread, this);
}

EepromStorage::~EepromStorage() {
    running_ = false;
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}

void EepromStorage::queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
    uint16_t addr = 0;
    if (!hal_eeprom_calc_subframe_addr(prn, subframe_id, page_id, &addr)) {
        return;
    }

    // Compare Words 3..10 (indices 2..9) so changing TOW in Word 2 does not trigger writes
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
            if (identical) return;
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

bool EepromStorage::read_block(uint16_t mem_addr, uint8_t* buffer, size_t length) {
    return hal_eeprom_read_block(mem_addr, buffer, length);
}

bool EepromStorage::read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
    if (hal_eeprom_read_subframe_words(mem_addr, words)) {
        std::lock_guard<std::mutex> lock(mtx_);
        for (int i = 0; i < 10; ++i) {
            slot_cache_[mem_addr][i] = words[i] & 0xFFFFFFU;
        }
        return true;
    }
    return false;
}

void EepromStorage::purge_region(uint16_t start_addr, size_t length) {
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

void EepromStorage::purge_ephemeris() {
    purge_region(BASE_SF123, 6144);
}

void EepromStorage::purge_almanac() {
    purge_region(BASE_SF4, 2048);
    purge_region(BASE_SF5, 2048);
}

void EepromStorage::writer_thread() {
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
