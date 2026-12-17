#ifndef L1IF_CHANNEL_OBS_C_H
#define L1IF_CHANNEL_OBS_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "channel_sync_c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t prn;
    double tx_time_sec;
    double sub_ms;
    float doppler_hz;
    float cn0_dbhz;
    double carrier_phase_cycles;
    uint32_t lock_time_ms;
    bool adr_valid;
    bool cycle_slip;
    bool is_sbas;
} l1if_c_chan_obs_t;

double l1if_c_chan_unwrap_hatch_sub_ms(uint16_t epoch_idx,
                                       int hatch_count,
                                       double hatch_sub_ms);

double l1if_c_chan_compute_median(const double *vals, size_t n);

bool l1if_c_chan_ref_gps_candidate(const l1if_c_chan_state_t *st,
                                   uint8_t prn,
                                   uint8_t state,
                                   uint16_t epoch_idx,
                                   bool decoder_synced,
                                   double bit_tx_sec,
                                   double *out_full_tx);

bool l1if_c_chan_build_sbas_obs(l1if_c_chan_state_t *st,
                                uint8_t prn,
                                uint8_t state,
                                uint16_t epoch_idx,
                                double ref_gps_tow,
                                uint32_t waas_toa,
                                l1if_c_chan_obs_t *out_obs);

bool l1if_c_chan_build_gps_obs(l1if_c_chan_state_t *st,
                               uint8_t prn,
                               uint8_t state,
                               uint16_t epoch_idx,
                               double bit_tx_sec,
                               uint32_t eph_toe,
                               l1if_c_chan_obs_t *out_obs,
                               bool *out_need_soft_resync,
                               bool *out_eph_expired);

void l1if_c_chan_filter_obs_outliers(double *tx_sec,
                                     const bool *is_sbas,
                                     size_t n,
                                     bool *out_keep,
                                     bool *out_resync_prn,
                                     double *out_median_tx);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_CHANNEL_OBS_C_H */
