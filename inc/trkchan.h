#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "spc.h"
#include "l1ifutil.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TRK_CFG_REASON_NONE = 0,
    TRK_CFG_REASON_NARROW,
    TRK_CFG_REASON_WIDE,
    TRK_CFG_REASON_PDI_UP,
    TRK_CFG_REASON_SLIP_DROP,
    TRK_CFG_REASON_STALL_DROP,
    TRK_CFG_REASON_RECONFIG
} trk_cfg_reason_t;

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
    int64_t prev_pi;
    int64_t prev_pq;
    int32_t prev_1ms_ip;

    float carr_tau1, carr_tau2;
    float code_tau1, code_tau2;
    uint32_t base_carr_nco;
    uint32_t base_code_nco;

    /* Hardware spacing (1..8) & software coherent PDI (0=1ms, 1=2ms, 2=5ms, 3=10ms) */
    uint8_t prn;
    bool is_sbas;
    uint8_t spacing;          /* Active hardware E-L half-spacing (1..8 clocks) */
    uint8_t nms;              /* Active software coherent PDI selector (0..3) */
    uint8_t target_spacing;   /* Desired narrow half-spacing once locked (1..8) */
    uint8_t max_nms;          /* Max gated software PDI (0..3 GPS, 0 [1 ms] SBAS) */
    bool config_dirty;
    uint8_t last_cfg_reason;
    bool pdi_updated;
    bool pdi_align_wait;
    uint8_t pdi_guard;
    uint8_t slip_streak;
    uint16_t narrow_lock_ms;
    uint16_t wide_fault_ms;
    uint16_t pdi_stable_ms;

    /* Per-channel software coherent I/Q accumulators (summed over active_pdi_ms 1 ms dumps) */
    int64_t acc_ip, acc_qp;
    int64_t acc_ie, acc_qe;
    int64_t acc_il, acc_ql;
    int64_t acc_in, acc_qn;
    double  acc_noise_pwr;
    uint8_t acc_count;

    /* Bit (20 ms GPS) / symbol (2 ms SBAS) edge synchronization */
    uint16_t edge_hist[20];
    uint8_t edge_period;
    uint8_t edge_phase;
    uint8_t edge_bin;
    uint16_t edge_epochs;
    bool edge_locked;
    uint16_t prev_epoch_idx;
    bool has_prev_epoch_idx;

    /* Unbiased 1 ms-normalized power EMAs for PDI-invariant C/N0 */
    double ema_sig_pwr;
    double ema_noise_pwr;
    uint16_t cn0_samples;
    bool cn0_initialized;

    channel_nco_update_t last_upd;
} channel_tracker_t;

void trk_chan_init(channel_tracker_t *trk, float initial_doppler_hz);
void trk_chan_init_cfg(channel_tracker_t *trk,
                       float initial_doppler_hz,
                       uint8_t prn,
                       uint8_t target_spacing,
                       uint8_t max_nms);
void trk_chan_set_targets(channel_tracker_t *trk, uint8_t target_spacing, uint8_t max_nms);

channel_nco_update_t trk_chan_process_epoch(channel_tracker_t *trk,
                                            const struct spc_channel_data *ch,
                                            uint8_t channel_idx);

bool trk_chan_take_config_update(channel_tracker_t *trk,
                                 uint8_t *out_spacing,
                                 uint8_t *out_nms,
                                 uint8_t *out_reason);
void trk_chan_confirm_hw_spacing(channel_tracker_t *trk, uint8_t applied_spacing);
const char *trk_cfg_reason_str(uint8_t reason);

/* Internal software PDI / spacing helpers (implemented in src/trkchan_pdi.c) */
void trk_pdi_reset_accum(channel_tracker_t *trk);
int  trk_pdi_advance_epoch_phase(channel_tracker_t *trk, uint16_t epoch_idx);
void trk_pdi_observe_edge_1ms(channel_tracker_t *trk, int32_t ip, int32_t prev_ip, int ca_epochs);
bool trk_pdi_handle_rollover_or_wait(channel_tracker_t *trk, uint8_t pdi_ms, int ca_epochs);
void trk_pdi_step_subepoch(channel_tracker_t *trk, int ca_epochs);
void trk_pdi_eval_transitions(channel_tracker_t *trk,
                              float current_pli,
                              float carr_err_cycles,
                              float code_err_chips,
                              int ca_epochs);

float trk_chan_get_doppler(const channel_tracker_t *trk);
bool trk_chan_is_fll(const channel_tracker_t *trk);
float trk_chan_get_fll_err(const channel_tracker_t *trk);
float trk_chan_get_pll_err(const channel_tracker_t *trk);
float trk_chan_get_cn0_dbhz(const channel_tracker_t *trk);
float trk_chan_get_pli(const channel_tracker_t *trk);
uint32_t trk_chan_get_tracked_ms(const channel_tracker_t *trk);
uint8_t trk_chan_get_spacing(const channel_tracker_t *trk);
uint8_t trk_chan_get_nms(const channel_tracker_t *trk);
uint8_t trk_chan_get_pdi_ms(const channel_tracker_t *trk);
bool trk_chan_is_edge_locked(const channel_tracker_t *trk);
bool trk_chan_pdi_updated(const channel_tracker_t *trk);

#ifdef __cplusplus
}
#endif
