#define _GNU_SOURCE
#include "l1if_hal.h"
#include "g2init.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/timex.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/file.h>
#include <pthread.h>
#include <linux/rtc.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>

#define C_MPS_HAL 299792458.0

// =============================================================================
// 1. SPC Correlator & Channel Control HAL
// =============================================================================

int hal_spc_open(void) {
    return open("/dev/spc", O_RDWR);
}

void hal_spc_close(int spc_fd) {
    if (spc_fd >= 0) {
        close(spc_fd);
    }
}

ssize_t hal_spc_read_epoch(int spc_fd, struct spc_epoch_data *out_epoch) {
    return read(spc_fd, out_epoch, sizeof(*out_epoch));
}

int hal_spc_assign_channel(int spc_fd,
                           uint8_t channel_idx,
                           uint8_t prn,
                           double doppler_hz,
                           double code_phase_chips,
                           channel_config_t *out_applied_cfg)
{
    uint32_t seed_carr = l1if_hz_to_nco(L1IF_IF_HZ + doppler_hz);
    uint32_t seed_code = l1if_hz_to_nco(L1IF_CODE_HZ - (doppler_hz / L1IF_CARR_TO_CODE_RATIO));
    uint16_t chip      = ((uint16_t)code_phase_chips) % L1IF_CA_CHIPS;

    g2init_t ca_engine;
    g2init(&ca_engine, prn);

    channel_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.channel_idx = channel_idx;
    cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
    cfg.spacing     = 8;
    cfg.nms         = 0;
    cfg.carr_freq   = seed_carr;
    cfg.code_freq   = seed_code;
    cfg.g1_seed     = ca_engine.G1[chip];
    cfg.g2_seed     = ca_engine.G2[chip];
    cfg.code_phase  = chip;

    // Force a clean G1/G2 toggle edge in hardware even if consecutive assignments share G1
    channel_config_t dummy_cfg = cfg;
    dummy_cfg.g1_seed = (cfg.g1_seed == 0x3FF) ? 0x1FF : 0x3FF;
    ioctl(spc_fd, SPC_IOC_CONFIG_CH, &dummy_cfg);

    int ret = ioctl(spc_fd, SPC_IOC_CONFIG_CH, &cfg);
    if (out_applied_cfg) {
        *out_applied_cfg = cfg;
    }
    return ret;
}

int hal_spc_reset_channel(int spc_fd, uint8_t channel_idx) {
    channel_config_t rst_cfg;
    memset(&rst_cfg, 0, sizeof(rst_cfg));
    rst_cfg.channel_idx = channel_idx;
    rst_cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
    rst_cfg.spacing     = 8;
    rst_cfg.carr_freq   = l1if_freq_to_nco_u32(L1IF_IF_HZ);
    rst_cfg.code_freq   = l1if_freq_to_nco_u32(L1IF_CODE_HZ);
    rst_cfg.g1_seed     = 0x3FFU;
    rst_cfg.g2_seed     = 0x3FFU;
    return ioctl(spc_fd, SPC_IOC_CONFIG_CH, &rst_cfg);
}

int hal_spc_update_nco(int spc_fd, const channel_nco_update_t *upd) {
    return ioctl(spc_fd, SPC_IOC_UPDATE_NCO, upd);
}

// =============================================================================
// 2. Hardware 1PPS & System/RTC Timebase Discipline HAL
// =============================================================================

void hal_pps_init(hal_pps_discipliner_t *ctx) {
    if (!ctx) return;
    ctx->pps_jammed        = false;
    ctx->pps_frac_accum    = 0.0;
    ctx->sys_freq_ppm      = 5.6; // Nominal BeagleV-Fire CPU crystal drift (+5.6 ppm)
    ctx->last_rtc_sync_sec = 0;
    ctx->step_confirm_streak = 0;
}

bool l1if_hal_rtc_set_utc(time_t utc_sec) {
    struct tm tm_utc;
    memset(&tm_utc, 0, sizeof(tm_utc));
    gmtime_r(&utc_sec, &tm_utc);

    char rtc_dev[32] = "/dev/rtc1";
    for (int i = 0; i < 4; ++i) {
        char name_path[64];
        snprintf(name_path, sizeof(name_path), "/sys/class/rtc/rtc%d/device/name", i);
        FILE *fp = fopen(name_path, "r");
        if (fp) {
            char name[32] = {0};
            if (fgets(name, sizeof(name), fp) && strstr(name, "max31343") != NULL) {
                snprintf(rtc_dev, sizeof(rtc_dev), "/dev/rtc%d", i);
                fclose(fp);
                break;
            }
            fclose(fp);
        }
    }

    int rtc_fd = open(rtc_dev, O_WRONLY);
    if (rtc_fd < 0) return false;
    int ret = ioctl(rtc_fd, RTC_SET_TIME, &tm_utc);
    close(rtc_fd);
    return (ret == 0);
}

static uint32_t clamp_u32(uint32_t val, uint32_t lo, uint32_t hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

bool hal_time_discipline_pps_and_rtc(int spc_fd,
                                     hal_pps_discipliner_t *ctx,
                                     uint32_t gps_week_mod1024,
                                     double rx_tow_sec,
                                     double clock_bias_m,
                                     double clock_drift_ppb,
                                     double pdop,
                                     int leap_secs,
                                     uint64_t current_epoch_ms,
                                     uint64_t latched_epoch_ms,
                                     double *out_step_err_sec)
{
    if (out_step_err_sec) *out_step_err_sec = 0.0;
    if (!ctx || gps_week_mod1024 == 0 || rx_tow_sec <= 0.0) {
        return false;
    }

    uint32_t full_week = (gps_week_mod1024 < 1024) ? (gps_week_mod1024 + 2048) : gps_week_mod1024;
    (void)clock_bias_m;
    double exact_gps_tow  = rx_tow_sec;
    double exact_unix_sec = 315964800.0 + (double)full_week * 604800.0 + exact_gps_tow - (double)leap_secs;

    struct timespec ts_now;
    memset(&ts_now, 0, sizeof(ts_now));
    clock_gettime(CLOCK_REALTIME, &ts_now);
    double sys_unix_sec = (double)ts_now.tv_sec + (double)ts_now.tv_nsec * 1e-9;

    double age_sec      = (double)(current_epoch_ms - latched_epoch_ms) * 0.001;
    double now_unix_sec = exact_unix_sec + age_sec;
    double time_err_sec = now_unix_sec - sys_unix_sec;

    // 1. Steer FPGA 24-bit 1PPS Generator (0x810..0x81C) via /dev/spc
    if (spc_fd >= 0) {
        double exact_period_ticks = L1IF_SCLK_HZ * (1.0 + clock_drift_ppb * 1e-9);
        double target_reg_f       = (exact_period_ticks - 1.0) + ctx->pps_frac_accum;
        uint32_t period_reg       = (uint32_t)llround(target_reg_f);
        ctx->pps_frac_accum       = target_reg_f - (double)period_reg;

        pps_config_t pps_cfg;
        memset(&pps_cfg, 0, sizeof(pps_cfg));
        pps_cfg.period_ticks = clamp_u32(period_reg, 16360000U, 16376000U);
        pps_cfg.pulse_width  = 0; // Leave at hardware default 20 us (327 ticks)

        if (!ctx->pps_jammed && pdop < 6.0) {
            double frac_sec          = now_unix_sec - floor(now_unix_sec);
            uint32_t rem_ticks       = (uint32_t)llround((1.0 - frac_sec) * exact_period_ticks);
            pps_cfg.jam_target_val   = clamp_u32(rem_ticks, 1U, pps_cfg.period_ticks);
            pps_cfg.trigger_jam      = 1;
            ctx->pps_jammed          = true;
        }
        ioctl(spc_fd, SPC_IOC_STEER_PPS, &pps_cfg);
    }

    // 2. Step CLOCK_REALTIME on large initial offsets (> 100 ms); otherwise smoothly slew via adjtimex()
    if (fabs(time_err_sec) > 0.100) {
        if (ctx->pps_jammed && fabs(time_err_sec) > 5.0) {
            ctx->step_confirm_streak = 0;
            return false;
        }
        if (ctx->pps_jammed && ++ctx->step_confirm_streak < 5) {
            return false;
        }
        ctx->step_confirm_streak = 0;
        struct timespec ts_set;
        ts_set.tv_sec  = (time_t)floor(now_unix_sec);
        ts_set.tv_nsec = (long)((now_unix_sec - (double)ts_set.tv_sec) * 1e9);
        spc_sys_time_t k_ts = { (int64_t)ts_set.tv_sec, (int64_t)ts_set.tv_nsec };
        bool sys_ok = (spc_fd >= 0 && ioctl(spc_fd, SPC_IOC_SET_SYS_TIME, &k_ts) == 0) ||
                      (clock_settime(CLOCK_REALTIME, &ts_set) == 0);
        bool rtc_ok = l1if_hal_rtc_set_utc(ts_set.tv_sec);
        if (rtc_ok) {
            ctx->last_rtc_sync_sec = (int64_t)ts_set.tv_sec;
        }
        if (sys_ok || rtc_ok) {
            if (fabs(time_err_sec) > 1.0) {
                ctx->pps_jammed = false; // Only re-jam FPGA 1PPS on large (>1s) cold clock steps
            }
            if (out_step_err_sec) *out_step_err_sec = time_err_sec;
            return true;
        }
    } else {
        ctx->step_confirm_streak = 0;
        // Continuous PI frequency/phase slew of Linux CLOCK_REALTIME (65536 scaled units = 1 ppm)
        ctx->sys_freq_ppm += 0.05 * time_err_sec;
        if (ctx->sys_freq_ppm >  500.0) ctx->sys_freq_ppm =  500.0;
        if (ctx->sys_freq_ppm < -500.0) ctx->sys_freq_ppm = -500.0;

        double cmd_ppm = ctx->sys_freq_ppm + (2.0 * time_err_sec);
        if (cmd_ppm >  500.0) cmd_ppm =  500.0;
        if (cmd_ppm < -500.0) cmd_ppm = -500.0;

        struct timex tx;
        memset(&tx, 0, sizeof(tx));
        tx.modes = ADJ_FREQUENCY;
        tx.freq  = (long)(cmd_ppm * 65536.0);
        adjtimex(&tx);

        // Periodically refresh MAX31343 RTC once every 6 hours on the integer UTC second rollover
        int64_t cur_sec = (int64_t)floor(now_unix_sec);
        double frac_sec = now_unix_sec - (double)cur_sec;
        if (frac_sec < 0.050 && (cur_sec - ctx->last_rtc_sync_sec) >= 21600) {
            if (l1if_hal_rtc_set_utc((time_t)cur_sec)) {
                ctx->last_rtc_sync_sec = cur_sec;
            }
        }
    }
    return false;
}

// =============================================================================
// 3. Non-Volatile Storage HAL (MAX31343 NVRAM with CRC-32)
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
// 4. 24CS256 I2C EEPROM HAL (/dev/i2c-0 @ 0x50)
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

// =============================================================================
// 5. Baseband Snapshot FIFO (/dev/uio_snap) & CoreFFT (/dev/uio0) HAL
// =============================================================================

__attribute__((optimize("O0"), noinline))
static void hal_strict_apb_read(volatile uint32_t *fifo, uint32_t *buffer, int words) {
    for (int i = 0; i < words; i++) {
        buffer[i] = fifo[0];
    }
}

bool hal_snap_capture_ms(int ms_to_process, struct ComplexSample *out_samples) {
    if (ms_to_process <= 0 || !out_samples) return false;

    int snap_fd = open("/dev/uio_snap", O_RDWR);
    if (snap_fd < 0) return false;

    flock(snap_fd, LOCK_EX);
    void *map_snap = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, snap_fd, 0);
    if (map_snap == MAP_FAILED) {
        flock(snap_fd, LOCK_UN);
        close(snap_fd);
        return false;
    }

    size_t total_words = (size_t)(2046 * ms_to_process);
    uint32_t *raw_buffer = (uint32_t *)malloc(total_words * sizeof(uint32_t));
    if (!raw_buffer) {
        munmap(map_snap, 4096);
        flock(snap_fd, LOCK_UN);
        close(snap_fd);
        return false;
    }

    volatile uint32_t *snap_fifo = (volatile uint32_t *)map_snap;
    snap_fifo[2] = 1;
    usleep(10);

    int flags = fcntl(snap_fd, F_GETFL, 0);
    fcntl(snap_fd, F_SETFL, flags | O_NONBLOCK);
    uint32_t unmask = 1, irq_count = 0;
    for (int f = 0; f < 3; ++f) {
        if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}
        usleep(5);
        while (read(snap_fd, &irq_count, sizeof(irq_count)) > 0) {}
    }
    fcntl(snap_fd, F_SETFL, flags);

    snap_fifo[2] = 0;
    usleep(5);
    snap_fifo[2] = 1;
    usleep(5);
    snap_fifo[2] = 0;

    if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}

    bool first_capture = true;
    for (int m = 0; m < ms_to_process; m++) {
        if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) {}
        if (m + 1 < ms_to_process) {
            if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}
        }
        if (first_capture) {
            uint32_t ts = snap_fifo[0];
            (void)ts;
            first_capture = false;
        }
        hal_strict_apb_read(snap_fifo, &raw_buffer[m * 2046], 2046);
    }

    munmap(map_snap, 4096);

    const struct UnpackEntry *bvf_lut = GetLUT_BVF();
    const uint8_t *byte_ptr = (const uint8_t *)raw_buffer;
    size_t total_bytes = total_words * sizeof(uint32_t);

    for (size_t i = 0; i < total_bytes; i++) {
        unpackL1IF_LUT(byte_ptr[i], bvf_lut, &out_samples[i * 2], &out_samples[i * 2 + 1]);
    }

    free(raw_buffer);
    flock(snap_fd, LOCK_UN);
    close(snap_fd);
    return true;
}

bool hal_fft_open(hal_fft_dev_t *dev) {
    if (!dev) return false;
    memset(dev, 0, sizeof(*dev));
    dev->uio_fd = open("/dev/uio0", O_RDWR);
    if (dev->uio_fd < 0) {
        dev->map_base = MAP_FAILED;
        return false;
    }
    dev->map_base = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, dev->uio_fd, 0);
    if (dev->map_base == MAP_FAILED) {
        close(dev->uio_fd);
        dev->uio_fd = -1;
        return false;
    }
    dev->ctrl_reg = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x00);
    dev->data_in  = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x04);
    dev->data_out = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x10);
    return true;
}

void hal_fft_close(hal_fft_dev_t *dev) {
    if (!dev) return;
    if (dev->map_base && dev->map_base != MAP_FAILED) {
        munmap(dev->map_base, 0x1000);
        dev->map_base = MAP_FAILED;
    }
    if (dev->uio_fd >= 0) {
        close(dev->uio_fd);
        dev->uio_fd = -1;
    }
}

void hal_fft_lock(hal_fft_dev_t *dev) {
    if (dev && dev->uio_fd >= 0) {
        flock(dev->uio_fd, LOCK_EX);
    }
}

void hal_fft_unlock(hal_fft_dev_t *dev) {
    if (dev && dev->uio_fd >= 0) {
        flock(dev->uio_fd, LOCK_UN);
    }
}

static inline void hal_wait_fft_complete(volatile uint32_t *ctrl_reg) {
    usleep(2900);
    for (int spin = 0; spin < 100000; ++spin) {
        if ((*ctrl_reg) & 0x02) return;
    }
}

void hal_fft_execute_16k(hal_fft_dev_t *dev, const uint32_t *in_packed, uint32_t *out_packed) {
    *(dev->ctrl_reg) = 0x03; // Reset frame counter
    *(dev->ctrl_reg) = 0x01; // Forward FFT mode

    for (int i = 0; i < L1IF_FFT_SIZE; i++) {
        *(dev->data_in) = in_packed[i];
    }

    hal_wait_fft_complete(dev->ctrl_reg);

    for (int i = 0; i < L1IF_FFT_SIZE; i++) {
        out_packed[i] = *(dev->data_out);
    }
}

// =============================================================================
// 6. Networking & Hardware Serial ID HAL
// =============================================================================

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

int hal_net_udp_open_broadcast(void) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int broadcast_enable = 1;
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

int hal_net_udp_open_listener(uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

ssize_t hal_net_udp_broadcast(int fd, uint16_t port, const void *buf, size_t len) {
    if (fd < 0 || !buf || len == 0) return -1;
    struct sockaddr_in baddr;
    memset(&baddr, 0, sizeof(baddr));
    baddr.sin_family      = AF_INET;
    baddr.sin_port        = htons(port);
    baddr.sin_addr.s_addr = inet_addr("255.255.255.255");
    return sendto(fd, buf, len, MSG_DONTWAIT, (struct sockaddr *)&baddr, sizeof(baddr));
}

ssize_t hal_net_udp_recv(int fd, void *buf, size_t max_len) {
    if (fd < 0 || !buf || max_len == 0) return -1;
    return recvfrom(fd, buf, max_len, MSG_DONTWAIT, NULL, NULL);
}

int hal_net_tcp_connect(const char *host, uint16_t port, int timeout_sec) {
    if (!host) return -1;
    struct hostent *he = gethostbyname(host);
    if (!he) return -1;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    struct sockaddr_in srv;
    memset(&srv, 0, sizeof(srv));
    srv.sin_family = AF_INET;
    srv.sin_port   = htons(port);
    memcpy(&srv.sin_addr, he->h_addr_list[0], he->h_length);

    struct timeval tv;
    tv.tv_sec  = timeout_sec;
    tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (const char *)&tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, (const char *)&tv, sizeof(tv));

    if (connect(fd, (struct sockaddr *)&srv, sizeof(srv)) < 0) {
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

ssize_t hal_net_tcp_send(int fd, const void *buf, size_t len) {
    if (fd < 0 || !buf || len == 0) return -1;
    return send(fd, buf, len, 0);
}

ssize_t hal_net_tcp_recv(int fd, void *buf, size_t max_len) {
    if (fd < 0 || !buf || max_len == 0) return -1;
    return recv(fd, buf, max_len, MSG_DONTWAIT);
}

void hal_net_close(int fd) {
    if (fd >= 0) close(fd);
}
