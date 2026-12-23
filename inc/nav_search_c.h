#ifndef L1IF_NAV_SEARCH_C_H
#define L1IF_NAV_SEARCH_C_H

#include <pthread.h>
#ifdef __cplusplus
#include <atomic>
#define L1IF_ATOMIC(T) std::atomic<T>
#else
#include <stdatomic.h>
#define L1IF_ATOMIC(T) _Atomic T
#endif
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "acq_eng_c.h"
#include "nav_channel_c.h"
#include "nav_pvt_c.h"
#include "search_manager_c.h"
#include "tracking_ipc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_SEARCH_PARADIGM_OPEN_SKY 0U
#define L1IF_SEARCH_PARADIGM_TARGETED 1U
#define L1IF_SEARCH_SCAN_INTERVAL_SEC 120
#define L1IF_SEARCH_MAX_TARGETS       64
#define L1IF_ACQ_FAST_MS              5
#define L1IF_ACQ_DEEP_MS              20
#define L1IF_ACQ_MAX_MS               32

typedef struct {
    uint8_t prn;
    double doppler_hz;
    double chip_phase;
    double snr;
    double score;
    uint8_t scope;
} l1if_c_seed_target_t;

typedef struct {
    pthread_mutex_t mtx;
    l1if_c_seed_target_t targets[L1IF_SEARCH_MAX_TARGETS];
    size_t target_count;
    bool tracked_prns[256];
    size_t tracked_count;
    int tracked_gps_count;
    l1if_c_pvt_sol_t rx_pvt;
    bool has_rx_pos;
    uint8_t paradigm;
    int64_t last_scan_sec;
    int64_t last_wide_scan_sec;
    int64_t last_swap_sec;
    L1IF_ATOMIC(bool) scan_in_progress;
    int search_ms;

    L1IF_ATOMIC(uint8_t) waas_mode;
    L1IF_ATOMIC(bool) handoff_in_progress;
    int64_t ch_assign_holdoff_ms[NUM_CHANNELS];
    pthread_mutex_t cooldown_mtx;
    bool masked_prns[256];
    int64_t prn_cooldown_ms[256];
    uint8_t prn_miss_count[256];

    int64_t low_gps_since_sec;
    int64_t unused_since_sec[NUM_CHANNELS];
    uint8_t unused_prn_track[NUM_CHANNELS];
    l1if_c_pcs_cache_t pcs_cache;
} l1if_c_search_mgr_t;

int64_t l1if_c_mono_sec(void);
int64_t l1if_c_mono_ms(void);

/* Hardware streaming acquisition helpers (zero heap, fixed 1-ms BSS workspace) */
bool l1if_c_acq_hw_acquire_stream(int prn, double center_dop_hz,
                                  double half_span_hz, double step_hz,
                                  int ms_to_process,
                                  int64_t *out_t0_ms,
                                  l1if_c_acq_result_t *out_res);
void l1if_c_acq_hw_shutdown(void);

/* Search manager lifecycle and queries */
void l1if_c_search_mgr_init(l1if_c_search_mgr_t *sm);
void l1if_c_search_mgr_destroy(l1if_c_search_mgr_t *sm);

void l1if_c_search_mgr_set_rx_state(l1if_c_search_mgr_t *sm,
                                    const l1if_c_pvt_sol_t *pvt,
                                    const bool tracked_prns[256]);

double l1if_c_search_mgr_resolve_eval_tow(const l1if_c_pvt_sol_t *pvt);

bool l1if_c_search_mgr_almanac_is_stale(double eval_tow);

bool l1if_c_search_mgr_predict_az_el_rate_doppler(uint8_t prn, double eval_tow,
                                                  const l1if_c_pvt_sol_t *rx_pvt,
                                                  double *az_deg, double *el_deg,
                                                  double *el_rate_dps,
                                                  double *doppler_hz, bool *from_eph);

bool l1if_c_search_mgr_predict_az_el_doppler(uint8_t prn, double eval_tow,
                                             const l1if_c_pvt_sol_t *rx_pvt,
                                             double *az_deg, double *el_deg,
                                             double *doppler_hz, bool *from_eph);

void l1if_c_search_mgr_update_paradigm(l1if_c_search_mgr_t *sm,
                                       bool has_almanac_or_fix,
                                       l1if_c_log_fn ui_log_cb,
                                       l1if_c_log_fn debug_log_cb,
                                       void *log_ctx);

void l1if_c_search_mgr_trigger_scan_scope(l1if_c_search_mgr_t *sm,
                                          l1if_c_pcs_scope_t scope,
                                          l1if_c_log_fn ui_log_cb,
                                          l1if_c_log_fn debug_log_cb,
                                          void *log_ctx);

void l1if_c_search_mgr_trigger_scan(l1if_c_search_mgr_t *sm,
                                    l1if_c_log_fn ui_log_cb,
                                    l1if_c_log_fn debug_log_cb,
                                    void *log_ctx);

void l1if_c_search_mgr_evict_channels(l1if_c_search_mgr_t *sm,
                                      const struct TrackingEpochSnapshot *snap,
                                      ipc_queue_t *cmd_queue,
                                      l1if_c_log_fn ui_log_cb,
                                      void *log_ctx);

void l1if_c_search_mgr_manage_handoffs(l1if_c_search_mgr_t *sm,
                                       const struct TrackingEpochSnapshot *snap,
                                       int active_channels,
                                       int free_channel,
                                       ipc_queue_t *cmd_queue,
                                       l1if_c_log_fn ui_log_cb,
                                       void *log_ctx);

void l1if_c_search_mgr_set_waas_mode(l1if_c_search_mgr_t *sm, uint8_t mode);
uint8_t l1if_c_search_mgr_get_waas_mode(const l1if_c_search_mgr_t *sm);
void l1if_c_search_mgr_cycle_search_ms(l1if_c_search_mgr_t *sm);
void l1if_c_search_mgr_set_prn_cooldown(l1if_c_search_mgr_t *sm, uint8_t prn);
void l1if_c_search_mgr_record_prn_miss(l1if_c_search_mgr_t *sm, uint8_t prn);
void l1if_c_search_mgr_clear_prn_miss(l1if_c_search_mgr_t *sm, uint8_t prn);
void l1if_c_search_mgr_set_prn_mask(l1if_c_search_mgr_t *sm, uint8_t prn, bool masked);
void l1if_c_search_mgr_reset_pcs_cache(l1if_c_search_mgr_t *sm);
void l1if_c_search_mgr_record_pcs_hit(l1if_c_search_mgr_t *sm, uint8_t prn,
                                      float doppler_hz, float pcs_snr,
                                      uint8_t scope, int64_t now_ms);
void l1if_c_search_mgr_clear_pcs_hit(l1if_c_search_mgr_t *sm, uint8_t prn);
bool l1if_c_search_mgr_apply_pcs_sky(l1if_c_search_mgr_t *sm,
                                     l1if_sky_sv_t *sv, int64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_SEARCH_C_H */
