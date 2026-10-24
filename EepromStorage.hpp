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
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>

struct EepromWriteTask {
    uint16_t mem_addr;
    std::vector<uint8_t> data;
};

class EepromStorage {
public:
    static constexpr const char* I2C_DEV = "/dev/i2c-0";
    static constexpr uint8_t I2C_ADDR = 0x50; // 24CS256 256-Kbit (32 KB) EEPROM

    // Memory Map Defines
    static constexpr uint16_t BASE_SF123 = 0x0000; // 32 PRNs * 3 SFs * 40B = 3840 bytes (0x0000..0x0EFF)
    static constexpr uint16_t BASE_SF4   = 0x1000; // 25 pages * 40B = 1000 bytes        (0x1000..0x13E7)
    static constexpr uint16_t BASE_SF5   = 0x1800; // 25 pages * 40B = 1000 bytes        (0x1800..0x1BE7)

    static EepromStorage& getInstance() {
        static EepromStorage instance;
        return instance;
    }

    // Asynchronous non-blocking write queued from NavDecoder
    void queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
        uint16_t addr = 0;
        if (subframe_id >= 1 && subframe_id <= 3 && prn >= 1 && prn <= 32) {
            addr = BASE_SF123 + ((prn - 1) * 120) + ((subframe_id - 1) * 40);
        } else if (subframe_id == 4 && page_id >= 1 && page_id <= 25) {
            addr = BASE_SF4 + ((page_id - 1) * 40);
        } else if (subframe_id == 5 && page_id >= 1 && page_id <= 25) {
            addr = BASE_SF5 + ((page_id - 1) * 40);
        } else {
            return;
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

    // Synchronous block read using repeated-start I2C_RDWR
    bool read_block(uint16_t mem_addr, uint8_t* buffer, size_t length) {
        std::lock_guard<std::mutex> io_lock(i2c_bus_mtx_);
        int fd = open(I2C_DEV, O_RDWR);
        if (fd < 0) return false;

        uint8_t addr_buf[2] = {
            static_cast<uint8_t>((mem_addr >> 8) & 0xFF),
            static_cast<uint8_t>(mem_addr & 0xFF)
        };

        struct i2c_msg msgs[2] = {
            { .addr = I2C_ADDR, .flags = 0,        .len = 2,             .buf = addr_buf },
            { .addr = I2C_ADDR, .flags = I2C_M_RD, .len = (__u16)length, .buf = buffer }
        };

        struct i2c_rdwr_ioctl_data transfer = { msgs, 2 };
        int res = ioctl(fd, I2C_RDWR, &transfer);
        close(fd);
        return (res >= 0);
    }

    // Reads a 40-byte stored subframe and unpacks into 10x 24-bit words.
    // Returns true if the subframe contains non-blank, valid preamble (0x8B) data.
    bool read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
        uint8_t raw[40];
        if (!read_block(mem_addr, raw, 40)) return false;

        for (int i = 0; i < 10; ++i) {
            words[i] = ((uint32_t)raw[i * 4 + 0] << 24) |
                       ((uint32_t)raw[i * 4 + 1] << 16) |
                       ((uint32_t)raw[i * 4 + 2] << 8)  |
                       ((uint32_t)raw[i * 4 + 3]);
        }

        // Word 1 (24-bit data) must have 0x8B preamble in its top 8 bits: bits [23:16]
        uint8_t preamble = (uint8_t)((words[0] >> 16) & 0xFFU);
        return (preamble == 0x8B);
    }

    // Wipes a specified memory region
    void purge_region(uint16_t start_addr, size_t length) {
        std::vector<uint8_t> zeros(length, 0x00);
        // Break into 40-byte page writes to reuse your existing async queue logic
        for (size_t offset = 0; offset < length; offset += 40) {
            uint16_t addr = start_addr + offset;
            std::vector<uint8_t> chunk(40, 0x00);
            {
                std::lock_guard<std::mutex> lock(mtx_);
                queue_.push({addr, std::move(chunk)});
            }
        }
        cv_.notify_one();
    }

    void purge_ephemeris() {
        // Wipes SF 1-3 for all 32 PRNs (32 * 120 bytes)
        purge_region(BASE_SF123, 3840);
    }

    void purge_almanac() {
        // Wipes SF 4 & 5 (25 pages * 40 bytes each)
        purge_region(BASE_SF4, 1000);
        purge_region(BASE_SF5, 1000);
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
        while (running_) {
            EepromWriteTask task;
            {
                std::unique_lock<std::mutex> lock(mtx_);
                cv_.wait(lock, [this] { return !queue_.empty() || !running_; });
                if (!running_ && queue_.empty()) break;
                task = std::move(queue_.front());
                queue_.pop();
            }

            std::lock_guard<std::mutex> io_lock(i2c_bus_mtx_);
            int fd = open(I2C_DEV, O_RDWR);
            if (fd >= 0) {
                if (ioctl(fd, I2C_SLAVE, I2C_ADDR) >= 0) {
                    std::vector<uint8_t> i2c_buf(2 + task.data.size());
                    i2c_buf[0] = (task.mem_addr >> 8) & 0xFF;
                    i2c_buf[1] = task.mem_addr & 0xFF;
                    std::copy(task.data.begin(), task.data.end(), i2c_buf.begin() + 2);

                    ssize_t w_ret = write(fd, i2c_buf.data(), i2c_buf.size());
                    (void)w_ret;
                    usleep(5500); // 5.5ms EEPROM page write cycle time
                }
                close(fd);
            }
        }
    }

    std::queue<EepromWriteTask> queue_;
    std::mutex mtx_;
    std::mutex i2c_bus_mtx_;
    std::condition_variable cv_;
    std::atomic<bool> running_;
    std::thread worker_;
};