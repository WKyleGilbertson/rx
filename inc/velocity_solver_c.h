#ifndef L1IF_VELOCITY_SOLVER_C_H
#define L1IF_VELOCITY_SOLVER_C_H

#include <stdbool.h>
#include <stddef.h>
#include "ephemeris_math_c.h"
#include "nav_ekf_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_L1_FREQ_HZ       1575420000.0
#define L1IF_L1_WAVELENGTH_M  (L1IF_C_MPS / L1IF_L1_FREQ_HZ)

typedef struct {
    bool is_sbas;
    double tx_time_sec;
    double doppler_hz;
    double sv_x;
    double sv_y;
    double sv_z;
    double w_sat;
    const l1if_c_ephem_t *eph;
    const l1if_c_waas_ephem_t *waas_eph;
} l1if_c_vel_obs_t;

typedef struct {
    int gps_vel_sats;
    bool vel_valid;
    double vx_ecef;
    double vy_ecef;
    double vz_ecef;
    double clock_drift_ppb;
} l1if_c_vel_wls_out_t;

void l1if_c_vel_solve_wls(const l1if_c_vel_obs_t *obs,
                          size_t n,
                          double xu,
                          double yu,
                          double zu,
                          double *z_vel,
                          double *hx_v,
                          double *hy_v,
                          double *hz_v,
                          l1if_c_vel_wls_out_t *out);

void l1if_c_vel_update_ekf_range_rates(const l1if_c_vel_obs_t *obs,
                                       size_t n,
                                       int gps_vel_sats,
                                       const double *z_vel,
                                       const double *hx_v,
                                       const double *hy_v,
                                       const double *hz_v,
                                       l1if_c_nav_ekf_t *ekf);

void l1if_c_vel_compute_enu(double lat_deg,
                            double lon_deg,
                            double vx_ecef,
                            double vy_ecef,
                            double vz_ecef,
                            double *v_east_mps,
                            double *v_north_mps,
                            double *v_up_mps,
                            double *speed_mps,
                            double *heading_deg);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_VELOCITY_SOLVER_C_H */
