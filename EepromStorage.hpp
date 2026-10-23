// EepromStorage.hpp
#pragma once
#include <iostream>
#include <cstdint>
#include <vector>
#include <queue>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

struct EepromWriteTask {
    uint16_t mem_addr;
    std::vector<uint8_t> data;
};

class EepromStorage {
public:
    static constexpr const char* I2C_DEV = "/dev/i2c-0";
    static constexpr uint8_t I2C_ADDR = 0x50;

    static EepromStorage& getInstance() {
        static EepromStorage instance;
        return instance;
    }

    // Memory Map Defines
    static constexpr uint16_t BASE_SF123 = 0x0000; // 32 PRNs * 120 bytes = 3840 bytes
    static constexpr uint16_t BASE_SF4   = 0x1000; // 25 pages * 40 bytes = 1000 bytes
    static constexpr uint16_t BASE_SF5   = 0x1800; // 25 pages * 40 bytes = 1000 bytes

    void queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
        uint16_t addr = 0;
        if (subframe_id >= 1 && subframe_id <= 3) {
            addr = BASE_SF123 + ((prn - 1) * 120) + ((subframe_id - 1) * 40);
        } else if (subframe_id == 4 && page_id >= 1 && page_id <= 25) {
            addr = BASE_SF4 + ((page_id - 1) * 40);
        } else if (subframe_id == 5 && page_id >= 1 && page_id <= 25) {
            addr = BASE_SF5 + ((page_id - 1) * 40);
        } else {
            return; // Invalid subframe or page
        }

        std::vector<uint8_t> buffer(40);
        for (int i = 0; i < 10; ++i) {
            buffer[i * 4 + 0] = (words[i] >> 24) & 0xFF;
            buffer[i * 4 + 1] = (words[i] >> 16) & 0xFF;
            buffer[i * 4 + 2] = (words[i] >> 8) & 0xFF;
            buffer[i * 4 + 3] = words[i] & 0xFF;
        }

        {
            std::lock_guard<std::mutex> lock(mtx_);
            queue_.push({addr, buffer});
        }
        cv_.notify_one();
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
        int fd = open(I2C_DEV, O_RDWR);
        if (fd >= 0) {
            ioctl(fd, I2C_SLAVE, I2C_ADDR);
        }

        while (running_) {
            EepromWriteTask task;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait(lock, [this] { return !queue_.empty() || !running_; });
                if (!running_ && queue_.empty()) break;
                task = queue_.front();
                queue_.pop();
            }

            if (fd >= 0) {
                // Page write limit is typically 64 bytes for 24CS256. 40 bytes fits in one page write.
                std::vector<uint8_t> i2c_buf(2 + task.data.size());
                i2c_buf[0] = (task.mem_addr >> 8) & 0xFF;
                i2c_buf[1] = task.mem_addr & 0xFF;
                std::copy(task.data.begin(), task.data.end(), i2c_buf.begin() + 2);
                
                size_t w_ret = write(fd, i2c_buf.data(), i2c_buf.size());
                (void)w_ret; // Suppress unused variable warning
                usleep(5000); // 5ms EEPROM write cycle time
            }
        }
        if (fd >= 0) close(fd);
    }

    std::queue<EepromWriteTask> queue_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::atomic<bool> running_;
    std::thread worker_;
};