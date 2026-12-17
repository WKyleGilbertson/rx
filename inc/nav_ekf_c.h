#ifndef L1IF_NAV_EKF_C_H
#define L1IF_NAV_EKF_C_H

#include <stdbool.h>
#include "ephemeris_math_c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool initialized;
    double x[8];
    double P[8][8];
    double last_tow_sec;
} l1if_c_nav_ekf_t;

typedef struct {
    double x_ecef;
    double y_ecef;
    double z_ecef;
    double clock_bias_m;
    bool vel_valid;
    double vx_ecef;
    double vy_ecef;
    double vz_ecef;
    double clock_drift_ppb;
    double rx_tow_sec;
} l1if_c_ekf_seed_t;

void l1if_c_nav_ekf_reset(l1if_c_nav_ekf_t *ekf);

void l1if_c_nav_ekf_init(l1if_c_nav_ekf_t *ekf, const l1if_c_ekf_seed_t *seed);

void l1if_c_nav_ekf_shift_clock_bias_m(l1if_c_nav_ekf_t *ekf, double delta_m);

void l1if_c_nav_ekf_predict(l1if_c_nav_ekf_t *ekf, double dt, double wls_cdt_m);

void l1if_c_nav_ekf_scalar_update(l1if_c_nav_ekf_t *ekf,
                                  const double h[8],
                                  double y_res,
                                  double R_var);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_EKF_C_H */
