// EepromStorage.hpp
#pragma once
#include <iostream>
#include <cstdint>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <cstring>

class EepromStorage {
public:
    static constexpr const char* I2C_DEV = "/dev/i2c-0";
    static constexpr uint8_t I2C_ADDR_EEPROM = 0x50; // Main 256-Kbit array base address[cite: 9]

    // Base addresses in EEPROM memory map (adjust based on your data packer)
    static constexpr uint16_t EPHEMERIS_BASE_ADDR = 0x0000;
    static constexpr uint16_t ALMANAC_BASE_ADDR   = 0x1000;

    static bool read_block(uint16_t mem_addr, uint8_t* buffer, size_t length) {
        int fd = open(I2C_DEV, O_RDWR);
        if (fd < 0) {
            perror("[-] Failed to open I2C bus for EEPROM");
            return false;
        }

        // The 24CS256 requires a 2-byte word address, MSB first[cite: 9]
        uint8_t addr_buf[2] = { 
            static_cast<uint8_t>((mem_addr >> 8) & 0xFF), 
            static_cast<uint8_t>(mem_addr & 0xFF) 
        };

        // Sequential read: issue word address, then read multiple bytes[cite: 9]
        struct i2c_msg msgs[2] = {
            { .addr = I2C_ADDR_EEPROM, .flags = 0,        .len = 2,             .buf = addr_buf },
            { .addr = I2C_ADDR_EEPROM, .flags = I2C_M_RD, .len = (__u16)length, .buf = buffer }
        };

        struct i2c_rdwr_ioctl_data transfer = { msgs, 2 };

        if (ioctl(fd, I2C_RDWR, &transfer) < 0) {
            perror("[-] I2C_RDWR transfer failed");
            close(fd);
            return false;
        }

        close(fd);
        return true;
    }
};