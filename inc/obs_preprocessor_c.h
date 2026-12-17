#ifndef L1IF_OBS_PREPROCESSOR_C_H
#define L1IF_OBS_PREPROCESSOR_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ephemeris_math_c.h"

#ifdef __cplusplus
extern "C" {
#endif

double l1if_c_sagnac_range_m(double sv_x, double sv_y, double sv_z,
                             double rx_x, double rx_y, double rx_z);

double l1if_c_median_wrapped_tow(const double *vals, size_t n, double ref);

double l1if_c_median_double(const double *vals, size_t n);

bool l1if_c_waas_mt9_age_valid(double med_rx_gps, unsigned int toa);

void l1if_c_compute_obs_weight(double sv_x, double sv_y, double sv_z,
                               double xu, double yu, double zu,
                               double ref_lat, double ref_lon,
                               bool is_sbas, double cn0_dbhz,
                               bool adr_valid, uint32_t lock_time_ms,
                               bool has_beta2, double beta2_flt_var,
                               double beta2_uire_var, double udre_var,
                               double *out_sigma_m, double *out_weight);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_OBS_PREPROCESSOR_C_H */
