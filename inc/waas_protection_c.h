#ifndef L1IF_WAAS_PROTECTION_C_H
#define L1IF_WAAS_PROTECTION_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "waas_integrity_c.h"

#ifdef __cplusplus
extern "C" {
#endif

void l1if_c_waas_compute_ipp(double rx_lat_deg, double rx_lon_deg,
                             double az_deg, double el_deg,
                             double *out_ipp_lat_deg, double *out_ipp_lon_deg);

bool l1if_c_waas_interpolate_iono_ipp(const l1if_c_waas_geo_state_t *geo,
                                      double rx_tow_sec,
                                      double rx_lat_deg, double rx_lon_deg,
                                      double az_deg, double el_deg,
                                      double *out_vert_delay_m,
                                      double *out_uive_var_m2,
                                      double *out_age_s);

double l1if_c_waas_compute_sigma_flt_var(double udre_var_m2, double delta_udre,
                                         const l1if_c_waas_deg_t *deg,
                                         uint8_t ai, uint8_t iodf, double t_lat_s,
                                         double dt_fc_s, double dt_rrc_s,
                                         uint8_t vel_code, double dt_ltc_rec_s,
                                         double t_tod_s, double t0_tod_s);

double l1if_c_waas_compute_sigma_uire_var(double uive_var_m2, double el_deg,
                                          const l1if_c_waas_deg_t *deg,
                                          double dt_iono_s);

bool l1if_c_waas_evaluate_geo_beta2(const l1if_c_waas_geo_state_t *geo,
                                    uint8_t prn, int iode, double rx_tow_sec,
                                    double rx_lat_deg, double rx_lon_deg,
                                    double az_deg, double el_deg,
                                    l1if_c_waas_beta2_eval_t *out);

bool l1if_c_waas_evaluate_sbas_beta2(const l1if_c_waas_geo_state_t *geo,
                                     uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                                     double rx_tow_sec,
                                     double rx_lat_deg, double rx_lon_deg,
                                     double az_deg, double el_deg,
                                     l1if_c_waas_beta2_eval_t *out);

void l1if_c_waas_evaluate_alert_limits(double hpl_sbas_m, double vpl_sbas_m,
                                       bool beta2_data_active,
                                       bool beta1_data_active,
                                       bool beta3_requested,
                                       l1if_c_waas_pl_t *out_pl);

void l1if_c_waas_compute_protection_levels(const double *sv_x, const double *sv_y,
                                           const double *sv_z, const double *sigma_m,
                                           size_t n,
                                           double rx_x, double rx_y, double rx_z,
                                           double lat_deg, double lon_deg,
                                           bool beta2_data_active,
                                           bool beta1_data_active,
                                           bool beta3_requested,
                                           l1if_c_waas_pl_t *out_pl);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_WAAS_PROTECTION_C_H */
