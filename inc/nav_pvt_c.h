#ifndef L1IF_NAV_PVT_C_H
#define L1IF_NAV_PVT_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ephemeris_math_c.h"
#include "nav_decoder_c.h"
#include "nav_ekf_c.h"
#include "nav_lpv_hysteresis_c.h"
#include "waas_decoder_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_PVT_MAX_OBS 8

typedef struct {
    int prn;
    double tx_time_sec;
    double sub_ms;
    double doppler_hz;
    double cn0_dbhz;
    double carrier_phase_cycles;
    uint32_t lock_time_ms;
    bool adr_valid;
    bool cycle_slip;
    bool is_sbas;
    l1if_c_gps_ephem_t eph;
    l1if_c_waas_geo_ephem_t waas_eph;
} l1if_c_sat_obs_t;

typedef struct {
    bool valid;
    bool provisional;
    bool vel_valid;
    int num_sats;
    int num_waas;
    int num_verified_sats;
    uint8_t used_prns[L1IF_PVT_MAX_OBS];
    size_t num_used_prns;

    double rx_tow_sec;
    double latch_offset_ms;

    double x_ecef;
    double y_ecef;
    double z_ecef;
    double lat_deg;
    double lon_deg;
    double alt_m;

    double vx_ecef;
    double vy_ecef;
    double vz_ecef;
    double v_east_mps;
    double v_north_mps;
    double v_up_mps;
    double speed_mps;
    double heading_deg;

    double clock_bias_m;
    double clock_drift_ppb;

    double pdop;
    double hdop;
    double vdop;
    double wsse;

    double hpl_sbas_m;
    double vpl_sbas_m;
    bool hpl_sbas_valid;
    bool vpl_sbas_valid;
    bool beta2_valid;
    bool beta3_valid;
    uint8_t phase_of_flight;
} l1if_c_pvt_sol_t;

typedef struct {
    bool valid;
    size_t n;
    l1if_c_sat_obs_t clean_obs[L1IF_PVT_MAX_OBS];
    double sv_x[L1IF_PVT_MAX_OBS];
    double sv_y[L1IF_PVT_MAX_OBS];
    double sv_z[L1IF_PVT_MAX_OBS];
    double pr_m[L1IF_PVT_MAX_OBS];
    double w_sat[L1IF_PVT_MAX_OBS];
    double sigma_sat[L1IF_PVT_MAX_OBS];

    double xu;
    double yu;
    double zu;
    double cdt;
    double t_rx_nom;
    double rx_tow_sec;
    double latch_offset_ms;
    double step_shift_m;

    bool has_prior_pos;
    bool has_live_prior;
    double prior_age_any;

    int num_sats;
    int num_waas;
    int clean_gps_sats;
    bool waas_beta1_active;
    bool waas_beta2_active;
    uint8_t waas_mode;
} l1if_c_prep_epoch_t;

void l1if_c_gps_to_math_ephem(const l1if_c_gps_ephem_t *src, l1if_c_ephem_t *dst);
void l1if_c_waas_to_math_ephem(const l1if_c_waas_geo_ephem_t *src, l1if_c_waas_ephem_t *dst);
double l1if_c_compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                    double rx_x, double rx_y, double rx_z,
                                    double t_gps_sec);

void l1if_c_obs_set_waas_mode(uint8_t mode);
uint8_t l1if_c_obs_get_waas_mode(void);
const char *l1if_c_obs_drop_diag(void);

void l1if_c_obs_prepare(const l1if_c_sat_obs_t *obs, size_t n_obs,
                        const l1if_c_pvt_sol_t *last_fix,
                        l1if_c_nav_ekf_t *ekf,
                        double last_nom_tow,
                        double last_clk_bias_m,
                        l1if_c_prep_epoch_t *prep);

void l1if_c_obs_apply_waas_and_weights(l1if_c_prep_epoch_t *prep,
                                       double ref_lat, double ref_lon);

void l1if_c_pvt_reset_ekf(void);
void l1if_c_pvt_solve(const l1if_c_sat_obs_t *obs, size_t n_obs,
                      const l1if_c_pvt_sol_t *last_fix,
                      l1if_c_pvt_sol_t *out_sol);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_PVT_C_H */
