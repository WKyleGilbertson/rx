#ifndef L1IF_PVT_SOLVER_C_H
#define L1IF_PVT_SOLVER_C_H

#include <stdbool.h>
#include <stddef.h>
#include "ephemeris_math_c.h"

#ifdef __cplusplus
extern "C" {
#endif

double l1if_c_pvt_snap_waas_tx(double rx_gps_est,
                               double rho_hat,
                               double atmos_m,
                               double old_tx,
                               double sub_ms,
                               double sv_clk_old,
                               double sv_clk_new,
                               double *out_new_tx,
                               double *out_pr_delta_m);

void l1if_c_pvt_accum_wls_normal_eq(const double *sv_x,
                                    const double *sv_y,
                                    const double *sv_z,
                                    const double *pr_m,
                                    const double *w_sat,
                                    size_t n,
                                    double xu,
                                    double yu,
                                    double zu,
                                    double cdt,
                                    double HT_H[4][4],
                                    double HT_dy[4]);

bool l1if_c_pvt_compute_dops(const double *sv_x,
                             const double *sv_y,
                             const double *sv_z,
                             size_t n,
                             double xu,
                             double yu,
                             double zu,
                             double lat_deg,
                             double lon_deg,
                             double *out_pdop,
                             double *out_hdop,
                             double *out_vdop);

void l1if_c_pvt_eval_raim(const double *sv_x,
                          const double *sv_y,
                          const double *sv_z,
                          const double *pr_m,
                          const double *w_sat,
                          const double *sigma_sat,
                          size_t n,
                          double xu,
                          double yu,
                          double zu,
                          double cdt,
                          bool waas_beta2_active,
                          double *out_max_norm_res,
                          double *out_wsse,
                          size_t *out_worst_idx);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_PVT_SOLVER_C_H */
