#define _GNU_SOURCE
#include "l1if_hal.h"
#include "g2init.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/rtc.h>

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
    rst_cfg.carr_freq   = 0x40000000U;
    rst_cfg.code_freq   = 0x10000000U;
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
    ctx->pps_jammed     = false;
    ctx->pps_frac_accum = 0.0;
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
    double exact_gps_tow  = rx_tow_sec - (clock_bias_m / C_MPS_HAL);
    double exact_unix_sec = 315964800.0 + (double)full_week * 604800.0 + exact_gps_tow - (double)leap_secs;

    struct timespec ts_now;
    memset(&ts_now, 0, sizeof(ts_now));
    clock_gettime(CLOCK_REALTIME, &ts_now);
    double sys_unix_sec = (double)ts_now.tv_sec + (double)ts_now.tv_nsec * 1e-9;
    double time_err_sec = exact_unix_sec - sys_unix_sec;

    double age_sec      = (double)(current_epoch_ms - latched_epoch_ms) * 0.001;
    double now_unix_sec = exact_unix_sec + age_sec;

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

    // 2. Step CLOCK_REALTIME and sync MAX31343 RTC if off by > 25 ms
    if (fabs(time_err_sec) > 0.025) {
        struct timespec ts_set;
        ts_set.tv_sec  = (time_t)floor(now_unix_sec);
        ts_set.tv_nsec = (long)((now_unix_sec - (double)ts_set.tv_sec) * 1e9);
        if (clock_settime(CLOCK_REALTIME, &ts_set) == 0) {
            time_t rtc_t = ts_set.tv_sec;
            struct tm tm_utc;
            memset(&tm_utc, 0, sizeof(tm_utc));
            gmtime_r(&rtc_t, &tm_utc);
            int rtc_fd = open("/dev/rtc1", O_WRONLY);
            if (rtc_fd >= 0) {
                ioctl(rtc_fd, RTC_SET_TIME, &tm_utc);
                close(rtc_fd);
            }
            ctx->pps_jammed = false; // Re-verify PPS jam alignment on next epoch
            if (out_step_err_sec) *out_step_err_sec = time_err_sec;
            return true;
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
