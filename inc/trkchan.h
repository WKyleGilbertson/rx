#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "spc.h"
#include "l1ifutil.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float initial_doppler_hz;
    float carr_freq_basis;
    float code_freq_basis;

    float filtered_error;
    float mean_fll_error;
    int pll_epochs;
    float filtered_pli;
    uint64_t tracked_ms;
    bool use_fll;

    bool enable_carrier;
    bool enable_code;

    float old_carr_nco;
    float old_carr_error;
    float old_code_nco;
    float old_code_error;
    float current_commanded_freq;
    float doppler_hz;
    float fll_integrator;
    float last_fll_error;
    float last_pll_error;
    float current_cn0_dbhz;
    int32_t prev_pi;
    int32_t prev_pq;

    float carr_tau1, carr_tau2;
    float code_tau1, code_tau2;
    uint32_t base_carr_nco;
    uint32_t base_code_nco;
} channel_tracker_t;

void trk_chan_init(channel_tracker_t *trk, float initial_doppler_hz);
channel_nco_update_t trk_chan_process_epoch(channel_tracker_t *trk, const struct spc_channel_data *ch, uint8_t channel_idx);
float trk_chan_get_doppler(const channel_tracker_t *trk);
bool trk_chan_is_fll(const channel_tracker_t *trk);
float trk_chan_get_fll_err(const channel_tracker_t *trk);
float trk_chan_get_pll_err(const channel_tracker_t *trk);
float trk_chan_get_cn0_dbhz(const channel_tracker_t *trk);
float trk_chan_get_pli(const channel_tracker_t *trk);
uint32_t trk_chan_get_tracked_ms(const channel_tracker_t *trk);

#ifdef __cplusplus
}
#endif