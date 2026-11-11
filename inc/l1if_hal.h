#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>
#include "spc.h"
#include "l1ifutil.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// 1. Hardware Clock & Signal Constants (Single Source of Truth)
// =============================================================================
#define L1IF_SCLK_HZ             16368000.0
#define L1IF_IF_HZ               4092000.0
#define L1IF_CODE_HZ             1023000.0
#define L1IF_GPS_L1_HZ           1575420000.0
#define L1IF_CARR_TO_CODE_RATIO  1540.0
#define L1IF_TWO_POW_32          4294967296.0
#define L1IF_CA_CHIPS            1023
#define L1IF_SAMPLES_PER_CHIP    16
#define L1IF_SAMPLES_PER_MS      16368
#define L1IF_FFT_SIZE            16384

static inline uint32_t l1if_hz_to_nco(double freq_hz) {
    double val = (freq_hz / L1IF_SCLK_HZ) * L1IF_TWO_POW_32;
    return (uint32_t)((int64_t)val);
}

// =============================================================================
// 2. SPC Correlator & Channel Control HAL (/dev/spc)
// =============================================================================
int     hal_spc_open(void);
void    hal_spc_close(int spc_fd);
ssize_t hal_spc_read_epoch(int spc_fd, struct spc_epoch_data *out_epoch);

// Assigns a PRN to a hardware channel, computes NCO words & G1/G2 seeds,
// performs the dummy G1 toggle edge, and arms the channel.
int     hal_spc_assign_channel(int spc_fd,
                               uint8_t channel_idx,
                               uint8_t prn,
                               double doppler_hz,
                               double code_phase_chips,
                               channel_config_t *out_applied_cfg);

// Resets a channel back to nominal idle state (used by Zombie Watchdog / Eviction)
int     hal_spc_reset_channel(int spc_fd, uint8_t channel_idx);

// Updates carrier and code NCO tuning words for a single channel
int     hal_spc_update_nco(int spc_fd, const channel_nco_update_t *upd);

// =============================================================================
// 3. Hardware 1PPS & System/RTC Timebase Discipline HAL
// =============================================================================
typedef struct {
    bool   pps_jammed;
    double pps_frac_accum;
} hal_pps_discipliner_t;

void    hal_pps_init(hal_pps_discipliner_t *ctx);

// Steers the 24-bit FPGA 1PPS generator (0x810..0x81C) and, if CLOCK_REALTIME
// diverges by > 25 ms, steps system time & updates MAX31343 (/dev/rtc1).
// Returns true if a system/RTC clock step was performed ( setting *out_step_err_sec ).
bool    hal_time_discipline_pps_and_rtc(int spc_fd,
                                        hal_pps_discipliner_t *ctx,
                                        uint32_t gps_week_mod1024,
                                        double rx_tow_sec,
                                        double clock_bias_m,
                                        double clock_drift_ppb,
                                        double pdop,
                                        int leap_secs,
                                        uint64_t current_epoch_ms,
                                        uint64_t latched_epoch_ms,
                                        double *out_step_err_sec);

// =============================================================================
// 4. Non-Volatile Storage HAL (MAX31343 NVRAM with CRC-32)
// =============================================================================
uint32_t    hal_crc32(const void *data, size_t len);
const char* hal_nvram_find_path(void);
bool        hal_nvram_save(struct HotStartNavState st);
bool        hal_nvram_load(struct HotStartNavState *st);
bool        hal_nvram_purge(void);

#ifdef __cplusplus
}
#endif
