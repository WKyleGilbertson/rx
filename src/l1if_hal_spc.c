#define _GNU_SOURCE
#include "l1if_hal.h"
#include "g2init.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/timex.h>
#include <linux/rtc.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

#define SIT5155_I2C_DEV          "/dev/i2c-0"
#define SIT5155_I2C_ADDR         0x62
#define SIT5155_PULL_RANGE_PPB   6250.0
#define SIT5155_COUNTS_PER_PPB   (33554432.0 / SIT5155_PULL_RANGE_PPB)
#define SIT5155_MAX_PULL_PPB     5500.0
#define SIT5155_MAX_SLEW_PPB_S   1.0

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
    ctx->pps_jammed          = false;
    ctx->pps_frac_accum      = 0.0;
    ctx->sys_freq_ppm        = 5.6; // Nominal BeagleV-Fire CPU crystal drift (+5.6 ppm)
    ctx->last_rtc_sync_sec   = 0;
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

static bool sit5155_read_reg16(int fd, uint8_t reg, uint16_t *out_val) {
    uint8_t rx[2] = {0, 0};
    struct i2c_msg msgs[2] = {
        { .addr = SIT5155_I2C_ADDR, .flags = 0,        .len = 1, .buf = &reg },
        { .addr = SIT5155_I2C_ADDR, .flags = I2C_M_RD, .len = 2, .buf = rx   },
    };
    struct i2c_rdwr_ioctl_data xfer = { .msgs = msgs, .nmsgs = 2 };
    if (ioctl(fd, I2C_RDWR, &xfer) < 0) return false;
    *out_val = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    return true;
}

static bool sit5155_write_reg16(int fd, uint8_t reg, uint16_t val) {
    uint8_t tx[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    struct i2c_msg msg = { .addr = SIT5155_I2C_ADDR, .flags = 0, .len = 3, .buf = tx };
    struct i2c_rdwr_ioctl_data xfer = { .msgs = &msg, .nmsgs = 1 };
    return (ioctl(fd, I2C_RDWR, &xfer) >= 0);
}

static void sit5155_discipline_step(hal_pps_discipliner_t *ctx,
                                    double clock_bias_m,
                                    double clock_drift_ppb,
                                    double pdop,
                                    uint64_t current_epoch_ms)
{
    if (ctx->tcxo_present < 0) return;
    if (pdop >= 4.5 || fabs(clock_drift_ppb) > 5000.0) return;
    if (ctx->tcxo_last_ms != 0 && (current_epoch_ms - ctx->tcxo_last_ms) < 1000ULL) return;

    int fd = open(SIT5155_I2C_DEV, O_RDWR);
    if (fd < 0) {
        ctx->tcxo_present = -1;
        return;
    }

    if (ctx->tcxo_present == 0) {
        uint16_t r00 = 0, r01 = 0;
        if (!sit5155_read_reg16(fd, 0x00, &r00) || !sit5155_read_reg16(fd, 0x01, &r01)) {
            close(fd);
            ctx->tcxo_present = -1;
            return;
        }
        ctx->tcxo_reg01_hi = (uint16_t)(r01 & 0xFC00U);
        uint32_t raw26     = (((uint32_t)(r01 & 0x03FFU)) << 16) | (uint32_t)r00;
        int32_t fcw_init   = (raw26 & 0x02000000U) ? (int32_t)(raw26 | 0xFC000000U) : (int32_t)raw26;
        ctx->tcxo_pull_ppb = (double)fcw_init / SIT5155_COUNTS_PER_PPB;
        if (ctx->tcxo_pull_ppb >  SIT5155_MAX_PULL_PPB) ctx->tcxo_pull_ppb =  SIT5155_MAX_PULL_PPB;
        if (ctx->tcxo_pull_ppb < -SIT5155_MAX_PULL_PPB) ctx->tcxo_pull_ppb = -SIT5155_MAX_PULL_PPB;
        ctx->tcxo_present  = 1;
    }

    // Outer phase loop (tau = 600 s, capped at +/-0.5 ppb) drives clock bias smoothly to 0
    double bias_ns = (clock_bias_m / 299792458.0) * 1e9;
    double phase_ppb = bias_ns / 600.0;
    if (phase_ppb >  0.5) phase_ppb =  0.5;
    if (phase_ppb < -0.5) phase_ppb = -0.5;

    // Integral step with slew limit (<= 1.0 ppb/s keeps L1 carrier slew <= 1.575 Hz/s)
    double delta_ppb = -0.10 * (clock_drift_ppb + phase_ppb);
    if (delta_ppb >  SIT5155_MAX_SLEW_PPB_S) delta_ppb =  SIT5155_MAX_SLEW_PPB_S;
    if (delta_ppb < -SIT5155_MAX_SLEW_PPB_S) delta_ppb = -SIT5155_MAX_SLEW_PPB_S;

    ctx->tcxo_pull_ppb += delta_ppb;
    if (ctx->tcxo_pull_ppb >  SIT5155_MAX_PULL_PPB) ctx->tcxo_pull_ppb =  SIT5155_MAX_PULL_PPB;
    if (ctx->tcxo_pull_ppb < -SIT5155_MAX_PULL_PPB) ctx->tcxo_pull_ppb = -SIT5155_MAX_PULL_PPB;

    int32_t fcw = (int32_t)llround(ctx->tcxo_pull_ppb * SIT5155_COUNTS_PER_PPB);
    uint32_t ufcw = ((uint32_t)fcw) & 0x03FFFFFFU;
    uint16_t reg00 = (uint16_t)(ufcw & 0xFFFFU);
    uint16_t reg01 = (uint16_t)(ctx->tcxo_reg01_hi | ((ufcw >> 16) & 0x03FFU));

    if (sit5155_write_reg16(fd, 0x00, reg00)) {
        sit5155_write_reg16(fd, 0x01, reg01);
    }
    close(fd);
    ctx->tcxo_last_ms = current_epoch_ms;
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
            double frac_sec        = now_unix_sec - floor(now_unix_sec);
            uint32_t rem_ticks     = (uint32_t)llround((1.0 - frac_sec) * exact_period_ticks);
            pps_cfg.jam_target_val = clamp_u32(rem_ticks, 1U, pps_cfg.period_ticks);
            pps_cfg.trigger_jam    = 1;
            ctx->pps_jammed        = true;
        }
        ioctl(spc_fd, SPC_IOC_STEER_PPS, &pps_cfg);
    }

    // 1b. Discipline onboard SiT5155 I2C DCTCXO (0x62 on /dev/i2c-0) toward 0.0 ppb drift & 0 ns bias
    sit5155_discipline_step(ctx, clock_bias_m, clock_drift_ppb, pdop, current_epoch_ms);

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
