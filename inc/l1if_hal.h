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
#define L1IF_SCLK_HZ             L1IF_TCXO_HZ
#define L1IF_GPS_L1_HZ           1575420000.0
#define L1IF_CARR_TO_CODE_RATIO  1540.0
#define L1IF_TWO_POW_32          4294967296.0
#define L1IF_CA_CHIPS            1023
#define L1IF_SAMPLES_PER_CHIP    16
#define L1IF_SAMPLES_PER_MS      ((int)L1IF_HW_EPOCH_TICKS)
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

// Clamps correlator spacing to [SPC_SPACING_MIN, SPC_SPACING_MAX] (1..8 clocks at 16 clocks/chip)
// and coherent PDI selector nms to [SPC_NMS_MIN, SPC_NMS_MAX] (0..3 -> 1/2/5/10 ms).
uint8_t hal_spc_clamp_spacing(uint8_t spacing);
uint8_t hal_spc_clamp_nms(uint8_t nms);

// Validates channel_idx (< SPC_NUM_CHANNELS) and clamps spacing, nms, code_phase,
// LFSR seeds, and ctrl_strobe before SPC_IOC_CONFIG_CH. Returns false on invalid channel_idx.
bool    hal_spc_validate_config(channel_config_t *cfg);

// Validates/clamps cfg and issues SPC_IOC_CONFIG_CH; writes sanitized config to out_applied_cfg.
int     hal_spc_config_channel(int spc_fd,
                               const channel_config_t *cfg,
                               channel_config_t *out_applied_cfg);

// Updates correlator spacing and coherent PDI (nms) in-flight using SPC_STROBE_CONFIG
// without disturbing G1/G2 code phase or carrier/code NCO state.
int     hal_spc_set_channel_mode(int spc_fd,
                                 uint8_t channel_idx,
                                 uint8_t spacing,
                                 uint8_t nms,
                                 channel_config_t *out_applied_cfg);

// Assigns a PRN to a hardware channel, computes NCO words & G1/G2 seeds,
// validates/clamps spacing & nms, performs the dummy G1 toggle edge, and arms the channel.
int     hal_spc_assign_channel(int spc_fd,
                               uint8_t channel_idx,
                               uint8_t prn,
                               double doppler_hz,
                               double code_phase_chips,
                               uint8_t spacing,
                               uint8_t nms,
                               channel_config_t *out_applied_cfg);

// Resets a channel back to nominal idle state (used by Zombie Watchdog / Eviction)
int     hal_spc_reset_channel(int spc_fd, uint8_t channel_idx);

// Updates carrier and code NCO tuning words for a single channel
int     hal_spc_update_nco(int spc_fd, const channel_nco_update_t *upd);

// =============================================================================
// 3. Hardware 1PPS & System/RTC Timebase Discipline HAL
// =============================================================================
typedef struct {
    bool     pps_jammed;
    double   pps_frac_accum;
    double   sys_freq_ppm;
    int64_t  last_rtc_sync_sec;
    uint8_t  step_confirm_streak;
    int8_t   tcxo_present;     // 0=unprobed, 1=SiT5155 @ 0x62, -1=absent
    uint16_t tcxo_reg01_hi;    // Preserved upper bits [15:10] of reg 0x01 (OE)
    double   tcxo_pull_ppb;    // Current commanded SiT5155 pull (ppb)
    uint64_t tcxo_last_ms;     // Last 1 Hz servo update epoch_ms
} hal_pps_discipliner_t;

void    hal_pps_init(hal_pps_discipliner_t *ctx);

// Synchronizes the onboard MAX31343 I2C hardware RTC to the given UTC Unix timestamp.
bool    l1if_hal_rtc_set_utc(time_t utc_sec);

// Steers the 24-bit FPGA 1PPS generator (0x810..0x81C) and, if CLOCK_REALTIME
// diverges by > 100 ms, steps system time & updates MAX31343 (/dev/rtc1).
// Returns true if a system/RTC clock step was performed (setting *out_step_err_sec).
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
// 4. Non-Volatile Storage HAL (MAX31343 NVRAM & 24CS256 I2C EEPROM)
// =============================================================================
#define HAL_EEPROM_I2C_DEV     "/dev/i2c-0"
#define HAL_EEPROM_I2C_ADDR    0x50
#define HAL_EEPROM_BASE_SF123  0x0000
#define HAL_EEPROM_BASE_SF4    0x1800
#define HAL_EEPROM_BASE_SF5    0x2000

uint32_t    hal_crc32(const void *data, size_t len);
const char* hal_nvram_find_path(void);
bool        hal_nvram_save(struct HotStartNavState st);
bool        hal_nvram_load(struct HotStartNavState *st);
bool        hal_nvram_purge(void);

bool        hal_eeprom_calc_subframe_addr(int prn, int subframe_id, int page_id, uint16_t *out_addr);
bool        hal_eeprom_write_block(uint16_t mem_addr, const uint8_t *data, size_t len);
bool        hal_eeprom_read_block(uint16_t mem_addr, uint8_t *buffer, size_t len);
bool        hal_eeprom_read_subframe_words(uint16_t mem_addr, uint32_t words[10]);

// =============================================================================
// 5. Baseband Snapshot FIFO (/dev/uio_snap) & CoreFFT (/dev/uio0) HAL
// =============================================================================
typedef struct {
    int               uio_fd;
    void             *map_base;
    volatile uint32_t *ctrl_reg;
    volatile uint32_t *data_in;
    volatile uint32_t *data_out;
} hal_fft_dev_t;

typedef struct {
    int                uio_fd;
    void              *map_base;
    volatile uint32_t *snap_fifo;
} hal_snap_dev_t;

// Zero-heap streaming snapshot API (/dev/uio_snap): 1 ms (16,368 samples) per call.
bool hal_snap_open(hal_snap_dev_t *dev);
void hal_snap_close(hal_snap_dev_t *dev);
bool hal_snap_capture_1ms(hal_snap_dev_t *dev,
                          struct ComplexSample *out_1ms,
                          uint32_t *out_ts);

// Captures ms_to_process milliseconds (16,368 ComplexSamples per ms) from /dev/uio_snap.
// out_samples must point to a buffer of at least (ms_to_process * L1IF_SAMPLES_PER_MS) elements.
bool hal_snap_capture_ms(int ms_to_process, struct ComplexSample *out_samples);

bool hal_fft_open(hal_fft_dev_t *dev);
void hal_fft_close(hal_fft_dev_t *dev);
void hal_fft_lock(hal_fft_dev_t *dev);
void hal_fft_unlock(hal_fft_dev_t *dev);

// Streams 16,384 packed (Q<<16 | I) 32-bit words into CoreFFT, waits for completion,
// and reads out 16,384 packed (Im<<16 | Re) frequency bins.
void hal_fft_execute_16k(hal_fft_dev_t *dev, const uint32_t *in_packed, uint32_t *out_packed);

// =============================================================================
// 6. Networking & Hardware Serial ID HAL (UDP Broadcast, C2 Listener, TCP NTRIP)
// =============================================================================
#define HAL_EEPROM_I2C_ADDR_SN 0x58
#define HAL_EEPROM_SN_OFFSET   0x0800
#define HAL_EEPROM_SN_LEN      16

// Reads the 16-byte hardware serial number from 24CS256 (0x58 @ 0x0800) into out_sn16.
bool    hal_eeprom_read_serial(char out_sn16[16]);

int     hal_net_udp_open_broadcast(void);
int     hal_net_udp_open_listener(uint16_t port);
ssize_t hal_net_udp_broadcast(int fd, uint16_t port, const void *buf, size_t len);
ssize_t hal_net_udp_recv(int fd, void *buf, size_t max_len);
int     hal_net_tcp_open_listener(uint16_t port);
int     hal_net_tcp_accept(int listen_fd);
int     hal_net_tcp_connect(const char *host, uint16_t port, int timeout_sec);
ssize_t hal_net_tcp_send(int fd, const void *buf, size_t len);
ssize_t hal_net_tcp_recv(int fd, void *buf, size_t max_len);
void    hal_net_close(int fd);

#ifdef __cplusplus
}
#endif
