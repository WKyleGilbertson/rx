#ifndef L1IF_CHANNEL_SYNC_C_H
#define L1IF_CHANNEL_SYNC_C_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_CHAN_STATE_IDLE      0U
#define L1IF_CHAN_STATE_SEARCHING 1U
#define L1IF_CHAN_STATE_PULL_IN   2U
#define L1IF_CHAN_STATE_WIDE      3U
#define L1IF_CHAN_STATE_NARROW    4U

typedef struct {
    uint8_t last_prn;
    uint32_t last_assign_seq;
    uint64_t first_seen_tracked_ms;
    float ema_doppler;
    float chan_pli;
    int chan_fault_count;
    bool eph_logged;
    bool eviction_pending;

    double last_seen_bit_tx;
    int stale_decoder_count;

    int bit_sync_hist[20];
    int bit_sync_idx;
    int bit_epochs;
    int ms_in_current_bit;
    int pending_rollover;
    bool bit_sync_done;
    int bit_boundary_offset;
    int32_t bit_accumulator;
    int32_t prev_ip;
    uint16_t prev_epoch_idx;
    bool has_prev_epoch;
    int sbas_sym_count;

    float ema_i;
    float ema_q;
    float ema_cn0;
    double smooth_code_phase;
    double hatch_sub_ms;
    int hatch_count;
    double adr_cycles;
    uint32_t adr_lock_ms;
    bool adr_valid;
    bool adr_cycle_slip;
    int ui_update_counter;
    float display_mag;
    float display_angle;
} l1if_c_chan_state_t;

typedef struct {
    uint8_t prn;
    uint8_t state;
    uint8_t spacing;
    uint8_t nms;
    uint8_t data_ready;
    uint32_t assign_seq;
    uint32_t tracked_ms;
    uint16_t epoch_idx;
    float pli;
    float c_n0_db_hz;
    float doppler_hz;
    int32_t i_prompt;
    int32_t q_prompt;
} l1if_c_chan_epoch_in_t;

typedef struct {
    bool need_decoder_reset;
    bool need_waas_decoder_create;
    bool need_gps_decoder_create;
    int lock_bin;
    int lock_max_flips;
    int lock_min_flips;
    int num_waas_syms;
    int32_t waas_syms[2];
    int num_gps_bits;
    int8_t gps_bits[2];
} l1if_c_chan_sync_events_t;

typedef struct {
    bool should_evict;
    bool failed_to_sync;
} l1if_c_chan_evict_result_t;

void l1if_c_chan_init(l1if_c_chan_state_t *st);

void l1if_c_chan_sync_on_startup(l1if_c_chan_state_t *st);

void l1if_c_chan_soft_resync(l1if_c_chan_state_t *st);

void l1if_c_chan_reset(l1if_c_chan_state_t *st);

bool l1if_c_chan_check_telemetry_gap(uint64_t *prev_sys_epoch_ms,
                                     uint64_t cur_epoch_ms,
                                     uint64_t *out_dropped_ms);

void l1if_c_chan_step_1ms(l1if_c_chan_state_t *st,
                          const l1if_c_chan_epoch_in_t *ch,
                          l1if_c_chan_sync_events_t *out_ev);

bool l1if_c_chan_handle_ui_lifecycle(l1if_c_chan_state_t *st,
                                     const l1if_c_chan_epoch_in_t *ch,
                                     bool *out_need_decoder_reset);

void l1if_c_chan_eval_eviction(l1if_c_chan_state_t *st,
                               const l1if_c_chan_epoch_in_t *ch,
                               bool is_masked,
                               bool has_locked_nav,
                               l1if_c_chan_evict_result_t *out_res);

void l1if_c_chan_update_ui_emas(l1if_c_chan_state_t *st,
                                const l1if_c_chan_epoch_in_t *ch);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_CHANNEL_SYNC_C_H */
