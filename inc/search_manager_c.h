#ifndef L1IF_SEARCH_MANAGER_C_H
#define L1IF_SEARCH_MANAGER_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ephemeris_math_c.h"
#include "l1if_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_L1_WAVELENGTH_M    (L1IF_C_MPS / 1575420000.0)
#define L1IF_SEARCH_MAX_CH      8
#define L1IF_ALM_MAX_AGE_SEC    (7.0 * 86400.0)
#define L1IF_PCS_MIN_ALM_EL_DEG 10.0
#define L1IF_PCS_SWAP_VICTIM_EL 12.0
#define L1IF_PCS_SWAP_RISER_EL  18.0
#define L1IF_PCS_SWAP_MIN_PVT   6
#define L1IF_PCS_SWAP_EL_MARGIN 8.0
#define L1IF_PCS_CACHE_MAX_PRN  256U
#define L1IF_PCS_CACHE_TTL_MS   120000LL

typedef struct {
    bool    valid;
    uint8_t scope;       /* 0=S0 Fast Alm, 1=S1 Deep Alm, 2=S2 Wide */
    float   doppler_hz;
    float   pcs_snr;     /* Linear PCS peak-to-noise ratio */
    int64_t detected_ms; /* Monotonic timestamp (ms) */
} l1if_c_pcs_hit_t;

typedef struct {
    l1if_c_pcs_hit_t entries[L1IF_PCS_CACHE_MAX_PRN];
} l1if_c_pcs_cache_t;

typedef enum {
    L1IF_PCS_SCOPE_NONE     = -1,
    L1IF_PCS_SCOPE_FAST_ALM = 0,
    L1IF_PCS_SCOPE_DEEP_ALM = 1,
    L1IF_PCS_SCOPE_WIDE     = 2
} l1if_c_pcs_scope_t;

typedef struct {
    l1if_c_pcs_scope_t scope;
    double half_span_hz;
    double step_hz;
    int integration_ms;
} l1if_c_pcs_scope_cfg_t;

typedef struct {
    bool has_almanac;
    bool almanac_stale;
    bool has_rx_pos;
    int tracked_gps;
    int gps_slot_cap;
    int eligible_alm_cands;
    int scope0_miss_cands;
    bool swap_candidate_ready;
    int64_t elapsed_sec;
    int64_t wide_elapsed_sec;
} l1if_c_pcs_sched_in_t;

typedef struct {
    int prn;
    int min_b;
    int max_b;
    double score;
    double center_dop_hz;
    double el_deg;
    double el_rate_dps;
    uint8_t scope;
    uint8_t miss_count;
} l1if_c_scan_candidate_t;

typedef struct {
    uint8_t prn;
    double doppler_hz;
    double score;
    double el_deg;
    double el_rate_dps;
    uint8_t miss_count;
} l1if_c_mined_candidate_t;

typedef struct {
    uint8_t prn;
    bool active;
    uint32_t tracked_ms;
    bool has_el;
    double el_deg;
    double el_rate_dps;
} l1if_c_tracked_sv_info_t;

typedef enum {
    L1IF_SEARCH_EVICT_NONE = 0,
    L1IF_SEARCH_EVICT_WAAS_OFF = 1,
    L1IF_SEARCH_EVICT_WAAS_BETA0 = 2,
    L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS = 3,
    L1IF_SEARCH_EVICT_GPS_CH6_FOR_WAAS2 = 4
} l1if_c_search_waas_evict_t;

double l1if_c_search_resolve_eval_tow(double unix_now_sec,
                                      int leap_secs,
                                      bool pvt_valid,
                                      double pvt_tow_sec);

bool l1if_c_search_eph_is_fresh(uint32_t eph_toe, double eval_tow);

bool l1if_c_search_alm_is_fresh(uint32_t alm_week,
                                uint32_t alm_toa,
                                uint32_t cur_gps_week,
                                double eval_tow);

bool l1if_c_search_predict_az_el_rate_doppler(const l1if_c_ephem_t *eph,
                                              double eval_tow,
                                              double rx_x, double rx_y, double rx_z,
                                              double rx_lat_deg, double rx_lon_deg,
                                              double rx_clk_drift_ppb,
                                              double *out_az_deg,
                                              double *out_el_deg,
                                              double *out_el_rate_dps,
                                              double *out_doppler_hz);

bool l1if_c_search_predict_az_el_doppler(const l1if_c_ephem_t *eph,
                                         double eval_tow,
                                         double rx_x, double rx_y, double rx_z,
                                         double rx_lat_deg, double rx_lon_deg,
                                         double rx_clk_drift_ppb,
                                         double *out_az_deg,
                                         double *out_el_deg,
                                         double *out_doppler_hz);

int l1if_c_search_next_ms_window(int cur_ms);

int l1if_c_search_gps_slot_cap(uint8_t waas_mode, int active_gps);

bool l1if_c_search_should_trigger_scan(bool is_open_sky,
                                       bool has_almanac_or_fix,
                                       size_t tracked_cnt,
                                       int64_t elapsed_sec);

l1if_c_pcs_scope_t l1if_c_search_select_scan_scope(const l1if_c_pcs_sched_in_t *in);

l1if_c_pcs_scope_t l1if_c_search_cand_scope(l1if_c_pcs_scope_t scan_scope,
                                            int tracked_gps,
                                            uint8_t miss_count);

l1if_c_pcs_scope_cfg_t l1if_c_search_scope_params(l1if_c_pcs_scope_t scope,
                                                  int base_search_ms,
                                                  int max_ms);

int64_t l1if_c_search_miss_cooldown_ms(uint8_t miss_count);

bool l1if_c_search_prn_in_cooldown(int64_t last_fail_ms,
                                   uint8_t miss_count,
                                   int64_t now_ms);

bool l1if_c_search_score_candidate_geom(double pred_el_deg,
                                        double pred_az_deg,
                                        double el_rate_dps,
                                        const double *tracked_az_deg,
                                        size_t n_tracked_az,
                                        double *out_score);

bool l1if_c_search_score_targeted_cand(double pred_el_deg,
                                       double pred_dop_hz,
                                       double rx_clk_drift_ppb,
                                       bool pvt_has_tow,
                                       double *out_score,
                                       int *out_min_b,
                                       int *out_max_b);

void l1if_c_search_sort_scan_cands(l1if_c_scan_candidate_t *cands, size_t n);

void l1if_c_search_sort_mined_cands(l1if_c_mined_candidate_t *cands, size_t n);

int l1if_c_search_select_swap_victim(const l1if_c_tracked_sv_info_t ch[L1IF_SEARCH_MAX_CH],
                                     int pvt_svs,
                                     int gps_slot_cap,
                                     bool has_free_gps_slot,
                                     bool has_rising_cand,
                                     double best_rising_el_deg,
                                     int64_t now_sec,
                                     int64_t last_swap_sec);

l1if_c_search_waas_evict_t l1if_c_search_check_waas_slot_policy(
    uint8_t waas_mode,
    const uint8_t ch_prn[L1IF_SEARCH_MAX_CH],
    const bool ch_active[L1IF_SEARCH_MAX_CH],
    int cur_gps,
    int *out_ch,
    uint8_t *out_prn);

bool l1if_c_search_should_yield_waas2(bool has_live_pvt,
                                      int gps_in_pvt,
                                      int cur_gps,
                                      int cur_waas,
                                      bool high_el_waiting,
                                      bool ch6_is_waas,
                                      int64_t now_sec,
                                      int64_t *low_gps_since_sec);

bool l1if_c_search_eval_gps_degraded_evict(uint32_t tracked_ms,
                                           bool has_el,
                                           double el_deg,
                                           double pred_dop_hz,
                                           double rx_clk_drift_ppb,
                                           bool high_el_waiting,
                                           int unused_sec,
                                           bool *out_below_mask);

int l1if_c_search_select_handoff_channel(uint8_t prn,
                                         uint8_t waas_mode,
                                         const bool ch_free[L1IF_SEARCH_MAX_CH],
                                         int active_gps,
                                         int active_waas);

double l1if_c_search_propagate_code_phase(double code_phase_chips,
                                          double doppler_hz,
                                          double dt_sec,
                                          double *out_chip_shift);

void l1if_c_pcs_cache_reset(l1if_c_pcs_cache_t *cache);

void l1if_c_pcs_cache_record_hit(l1if_c_pcs_cache_t *cache, uint8_t prn,
                                 float doppler_hz, float pcs_snr,
                                 uint8_t scope, int64_t now_ms);

void l1if_c_pcs_cache_clear_prn(l1if_c_pcs_cache_t *cache, uint8_t prn);

bool l1if_c_pcs_cache_get(const l1if_c_pcs_cache_t *cache, uint8_t prn,
                          int64_t now_ms, l1if_c_pcs_hit_t *out_hit);

bool l1if_c_sky_sv_apply_pcs(l1if_sky_sv_t *sv,
                             const l1if_c_pcs_cache_t *cache,
                             int64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_SEARCH_MANAGER_C_H */
