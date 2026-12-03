#define _GNU_SOURCE
#include "l1if_hal.h"

#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>

// =============================================================================
// 1. Non-Volatile Storage HAL (MAX31343 NVRAM with CRC-32)
// =============================================================================

uint32_t hal_crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) {
            crc = (crc >> 1) ^ (0xEDB88320U & (-(crc & 1U)));
        }
    }
    return ~crc;
}

const char* hal_nvram_find_path(void) {
    static char cached_path[64] = {0};
    if (cached_path[0] != '\0') {
        return cached_path;
    }
    for (int i = 0; i < 4; ++i) {
        char name_path[64];
        snprintf(name_path, sizeof(name_path), "/sys/class/rtc/rtc%d/device/name", i);
        FILE *fp = fopen(name_path, "r");
        if (fp) {
            char name[32] = {0};
            if (fgets(name, sizeof(name), fp)) {
                if (strstr(name, "max31343") != NULL) {
                    fclose(fp);
                    snprintf(cached_path, sizeof(cached_path), "/sys/class/rtc/rtc%d/device/userram", i);
                    return cached_path;
                }
            }
            fclose(fp);
        }
    }
    snprintf(cached_path, sizeof(cached_path), "/sys/class/rtc/rtc1/device/userram");
    return cached_path;
}

bool hal_nvram_save(struct HotStartNavState st) {
    st.checksum = hal_crc32(&st, sizeof(st) - 4);
    const char *path = hal_nvram_find_path();
    int fd = open(path, O_WRONLY);
    if (fd < 0) return false;
    ssize_t written = pwrite(fd, &st, sizeof(st), 0);
    close(fd);
    return (written == (ssize_t)sizeof(st));
}

bool hal_nvram_load(struct HotStartNavState *st) {
    if (!st) return false;
    const char *path = hal_nvram_find_path();
    int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    ssize_t rd = pread(fd, st, sizeof(*st), 0);
    close(fd);
    if (rd != (ssize_t)sizeof(*st) || st->magic != 0x484F5453U) {
        return false;
    }
    return (hal_crc32(st, sizeof(*st) - 4) == st->checksum);
}

bool hal_nvram_purge(void) {
    struct HotStartNavState empty_state;
    memset(&empty_state, 0, sizeof(empty_state));
    empty_state.magic = 0x00000000U;
    const char *path = hal_nvram_find_path();
    int fd = open(path, O_WRONLY | O_TRUNC);
    if (fd < 0) return false;
    ssize_t written = pwrite(fd, &empty_state, sizeof(empty_state), 0);
    close(fd);
    return (written == (ssize_t)sizeof(empty_state));
}

// =============================================================================
// 2. 24CS256 I2C EEPROM HAL (/dev/i2c-0 @ 0x50 & Serial @ 0x58)
// =============================================================================

static pthread_mutex_t g_i2c_bus_mtx = PTHREAD_MUTEX_INITIALIZER;

bool hal_eeprom_calc_subframe_addr(int prn, int subframe_id, int page_id, uint16_t *out_addr) {
    if (!out_addr) return false;
    if (subframe_id >= 1 && subframe_id <= 3 && prn >= 1 && prn <= 32) {
        *out_addr = (uint16_t)(HAL_EEPROM_BASE_SF123 + ((prn - 1) * 192) + ((subframe_id - 1) * 64));
        return true;
    } else if (subframe_id == 4 && page_id >= 1 && page_id <= 32) {
        *out_addr = (uint16_t)(HAL_EEPROM_BASE_SF4 + ((page_id - 1) * 64));
        return true;
    } else if (subframe_id == 5 && page_id >= 1 && page_id <= 32) {
        *out_addr = (uint16_t)(HAL_EEPROM_BASE_SF5 + ((page_id - 1) * 64));
        return true;
    }
    return false;
}

bool hal_eeprom_write_block(uint16_t mem_addr, const uint8_t *data, size_t len) {
    if (!data || len == 0 || len > 64) return false;

    pthread_mutex_lock(&g_i2c_bus_mtx);
    int fd = open(HAL_EEPROM_I2C_DEV, O_RDWR);
    if (fd < 0) {
        pthread_mutex_unlock(&g_i2c_bus_mtx);
        return false;
    }

    uint8_t i2c_buf[66];
    i2c_buf[0] = (uint8_t)((mem_addr >> 8) & 0xFFU);
    i2c_buf[1] = (uint8_t)(mem_addr & 0xFFU);
    memcpy(&i2c_buf[2], data, len);

    struct i2c_msg msg;
    msg.addr  = HAL_EEPROM_I2C_ADDR;
    msg.flags = 0;
    msg.len   = (uint16_t)(2 + len);
    msg.buf   = i2c_buf;

    struct i2c_rdwr_ioctl_data transfer;
    transfer.msgs  = &msg;
    transfer.nmsgs = 1;

    bool ok = true;
    if (ioctl(fd, I2C_RDWR, &transfer) < 0) {
        if (ioctl(fd, I2C_SLAVE_FORCE, HAL_EEPROM_I2C_ADDR) >= 0) {
            ssize_t w_ret = write(fd, i2c_buf, 2 + len);
            ok = (w_ret == (ssize_t)(2 + len));
        } else {
            ok = false;
        }
    }
    usleep(6000); // 6.0 ms 24CS256 page write cycle time
    close(fd);
    pthread_mutex_unlock(&g_i2c_bus_mtx);
    return ok;
}

bool hal_eeprom_read_block(uint16_t mem_addr, uint8_t *buffer, size_t len) {
    if (!buffer || len == 0) return false;

    pthread_mutex_lock(&g_i2c_bus_mtx);
    int fd = open(HAL_EEPROM_I2C_DEV, O_RDWR);
    if (fd < 0) {
        pthread_mutex_unlock(&g_i2c_bus_mtx);
        return false;
    }

    uint8_t addr_buf[2] = {
        (uint8_t)((mem_addr >> 8) & 0xFFU),
        (uint8_t)(mem_addr & 0xFFU)
    };

    struct i2c_msg msgs[2] = {
        { .addr = HAL_EEPROM_I2C_ADDR, .flags = 0,        .len = 2,             .buf = addr_buf },
        { .addr = HAL_EEPROM_I2C_ADDR, .flags = I2C_M_RD, .len = (uint16_t)len, .buf = buffer }
    };

    struct i2c_rdwr_ioctl_data transfer = { msgs, 2 };
    int res = ioctl(fd, I2C_RDWR, &transfer);
    close(fd);
    pthread_mutex_unlock(&g_i2c_bus_mtx);
    return (res >= 0);
}

bool hal_eeprom_read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
    uint8_t raw[40];
    if (!hal_eeprom_read_block(mem_addr, raw, 40)) return false;

    for (int i = 0; i < 10; ++i) {
        words[i] = ((uint32_t)raw[i * 4 + 0] << 24) |
                   ((uint32_t)raw[i * 4 + 1] << 16) |
                   ((uint32_t)raw[i * 4 + 2] << 8)  |
                   ((uint32_t)raw[i * 4 + 3]);
    }
    uint8_t preamble = (uint8_t)((words[0] >> 16) & 0xFFU);
    return (preamble == 0x8B);
}

bool hal_eeprom_read_serial(char out_sn16[16]) {
    if (!out_sn16) return false;
    memset(out_sn16, 0, 16);

    pthread_mutex_lock(&g_i2c_bus_mtx);
    int fd = open(HAL_EEPROM_I2C_DEV, O_RDWR);
    if (fd < 0) {
        pthread_mutex_unlock(&g_i2c_bus_mtx);
        return false;
    }

    uint8_t addr_buf[2] = {
        (uint8_t)((HAL_EEPROM_SN_OFFSET >> 8) & 0xFFU),
        (uint8_t)(HAL_EEPROM_SN_OFFSET & 0xFFU)
    };
    struct i2c_msg msgs[2] = {
        { .addr = HAL_EEPROM_I2C_ADDR_SN, .flags = 0,        .len = 2,                 .buf = addr_buf },
        { .addr = HAL_EEPROM_I2C_ADDR_SN, .flags = I2C_M_RD, .len = HAL_EEPROM_SN_LEN, .buf = (uint8_t *)out_sn16 }
    };
    struct i2c_rdwr_ioctl_data transfer = { msgs, 2 };
    int res = ioctl(fd, I2C_RDWR, &transfer);
    close(fd);
    pthread_mutex_unlock(&g_i2c_bus_mtx);
    return (res >= 0);
}
