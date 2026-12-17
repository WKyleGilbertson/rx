#ifndef L1IF_WAAS_INTEGRITY_C_H
#define L1IF_WAAS_INTEGRITY_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_WAAS_HAL_BETA2_M       556.0
#define L1IF_WAAS_VAL_BETA2_M       50.0
#define L1IF_WAAS_HAL_BETA3_M       40.0
#define L1IF_WAAS_VAL_BETA3_M       35.0
#define L1IF_WAAS_PHASE_ENROUTE     0U
#define L1IF_WAAS_PHASE_LNAV        2U
#define L1IF_WAAS_PHASE_LNAV_VNAV   3U
#define L1IF_WAAS_PHASE_LPV         4U
#define L1IF_WAAS_KH_PA             6.0
#define L1IF_WAAS_KV_PA             5.33
#define L1IF_WAAS_TTA_SEC           6.2
#define L1IF_WAAS_PA_LTC_TIMEOUT_S  240.0
#define L1IF_WAAS_PA_MT18_TIMEOUT_S 1200.0
#define L1IF_WAAS_PA_MT26_TIMEOUT_S 600.0
#define L1IF_WAAS_PA_MT10_TIMEOUT_S 240.0
#define L1IF_WAAS_PA_MT28_TIMEOUT_S 240.0
#define L1IF_WAAS_PA_MT7_TIMEOUT_S  240.0
#define L1IF_WAAS_PA_MT9_TIMEOUT_S  240.0
#define L1IF_WAAS_PA_MT27_TIMEOUT_S 864.0

typedef struct {
    bool valid;
    double prc_m;
    double rrc_mps;
    double dt_rrc;
    double t_of;
    uint8_t udrei;
    uint8_t iodf;
    uint8_t ai;
} l1if_c_waas_fast_corr_t;

typedef struct {
    bool valid;
    uint8_t iode;
    uint8_t vel_code;
    double dx_m;
    double dy_m;
    double dz_m;
    double daf0_s;
    double dvx_mps;
    double dvy_mps;
    double dvz_mps;
    double daf1_sps;
    double t0_tod;
    double t_rec;
} l1if_c_waas_ltc_t;

typedef struct {
    bool valid;
    double b_rrc;
    double c_ltc_lsb;
    double c_ltc_v1;
    double i_ltc_v1;
    double c_ltc_v0;
    double tau_ltc;
    double c_geo_lsb;
    double c_geo_v;
    double i_geo;
    double c_er;
    double c_iono_step;
    double i_iono;
    double c_iono_ramp;
    bool rss_udre;
    bool rss_iono;
    double c_covariance;
    double t_rec;
} l1if_c_waas_deg_t;

typedef struct {
    bool valid;
    uint8_t iodp;
    uint8_t scale_exp;
    double e[4][4];
    double t_rec;
} l1if_c_waas_cov_t;

typedef struct {
    int16_t lat1_deg;
    int16_t lon1_deg;
    int16_t lat2_deg;
    int16_t lon2_deg;
    uint8_t shape;
} l1if_c_waas_region_t;

typedef struct {
    bool valid;
    uint8_t iods;
    uint8_t num_msgs;
    uint8_t msg_num;
    uint8_t num_regions;
    uint8_t priority_code;
    uint8_t delta_udre_in_idx;
    uint8_t delta_udre_out_idx;
    l1if_c_waas_region_t regions[5];
    double t_rec;
} l1if_c_waas_service_msg_t;

typedef struct {
    bool valid;
    uint8_t num_bands;
    uint8_t band;
    uint8_t iodi;
    uint8_t mask[201];
    double t_rec;
} l1if_c_waas_iono_mask_t;

typedef struct {
    bool valid;
    uint8_t band;
    uint8_t block;
    uint8_t iodi;
    double delay_m[15];
    uint8_t givei[15];
    double t_rec;
} l1if_c_waas_iono_block_t;

typedef struct {
    double mt0_tow;
    double mt7_tow;
    uint8_t iodp;
    uint8_t t_lat;
    bool has_mask;
    uint8_t slot_to_prn[52];
    l1if_c_waas_fast_corr_t fast[52];
    l1if_c_waas_ltc_t ltc[33];
    l1if_c_waas_deg_t mt10;
    l1if_c_waas_cov_t mt28[52];
    l1if_c_waas_service_msg_t mt27[8];
    uint8_t mt27_count;
    l1if_c_waas_iono_mask_t mt18[11];
    l1if_c_waas_iono_block_t mt26[11][16];
} l1if_c_waas_geo_state_t;

typedef struct {
    bool valid;
    double pr_corr_m;
    double dx_m;
    double dy_m;
    double dz_m;
    double iono_delay_m;
    double delta_udre;
    double sigma_flt_var_m2;
    double sigma_uire_var_m2;
} l1if_c_waas_beta2_eval_t;

typedef struct {
    bool valid;
    double hpl_sbas_m;
    double vpl_sbas_m;
    bool hpl_sbas_valid;
    bool vpl_sbas_valid;
    bool beta2_valid;
    bool beta3_valid;
    uint8_t phase_of_flight;
} l1if_c_waas_pl_t;

void l1if_c_waas_geo_state_init(l1if_c_waas_geo_state_t *geo);
double l1if_c_waas_wrap_week(double dt);
double l1if_c_waas_wrap_day(double dt);
uint32_t l1if_c_waas_bits(const uint8_t *bits, uint8_t inv, int start, int len);
int32_t l1if_c_waas_sbits(const uint8_t *bits, uint8_t inv, int start, int len);

double l1if_c_waas_udrei_to_var_m2(uint8_t udrei);
double l1if_c_waas_ai_to_accel_mps2(uint8_t ai);
double l1if_c_waas_fast_corr_timeout_s(uint8_t ai, uint8_t iodf, bool has_mt7, bool pa_mode);
double l1if_c_waas_mt27_delta_udre_scale(uint8_t idx);
double l1if_c_waas_givei_to_var_m2(uint8_t givei);

void l1if_c_waas_decode_mt10(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_deg_t *out);
void l1if_c_waas_decode_mt18(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_iono_mask_t *out);
void l1if_c_waas_decode_mt26(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_iono_block_t *out);
void l1if_c_waas_decode_mt27(const uint8_t *bits250, uint8_t inv, double rx_tow_sec, l1if_c_waas_service_msg_t *out);
int l1if_c_waas_decode_mt28_block(const uint8_t *bits250, uint8_t inv, int block_idx, double rx_tow_sec, l1if_c_waas_cov_t *out);
bool l1if_c_waas_ingest_integrity_msg(l1if_c_waas_geo_state_t *geo, uint8_t msg_type, const uint8_t *bits250, uint8_t inv, double rx_tow_sec);

double l1if_c_waas_compute_mt28_delta_udre(const l1if_c_waas_cov_t *cov, double los_x, double los_y, double los_z, double c_cov);
bool l1if_c_waas_point_in_region(const l1if_c_waas_region_t *reg, double lat_deg, double lon_deg);
double l1if_c_waas_resolve_mt27_delta_udre(const l1if_c_waas_service_msg_t *msgs, size_t n_msgs, double lat_deg, double lon_deg, double rx_tow_sec, bool *out_has_active);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_WAAS_INTEGRITY_C_H */
