#ifndef L1IF_WAAS_STORE_C_H
#define L1IF_WAAS_STORE_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "waas_integrity_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_WAAS_STORE_MAX_GEOS 8

void l1if_c_waas_store_reset(void);
void l1if_c_waas_store_set_ref_tow(double gps_tow_sec);
void l1if_c_waas_store_record_applied(int n_applied);
int  l1if_c_waas_store_get_last_applied(void);
size_t l1if_c_waas_store_status_summary(char *out, size_t cap);

void l1if_c_waas_store_ingest(int geo_prn, uint8_t msg_type,
                              const uint8_t *bits250, uint8_t inv,
                              double rx_tow_sec);

bool l1if_c_waas_store_apply_gps_corr(uint8_t prn, int iode, double rx_tow_sec,
                                      double *sv_x, double *sv_y, double *sv_z,
                                      double *out_pr_corr_m, double *out_udre_var_m2);

bool l1if_c_waas_store_eval_gps_beta2(uint8_t prn, int iode, double rx_tow_sec,
                                      double rx_lat_deg, double rx_lon_deg,
                                      double az_deg, double el_deg,
                                      l1if_c_waas_beta2_eval_t *out);

bool l1if_c_waas_store_eval_sbas_beta2(uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                                       double rx_tow_sec,
                                       double rx_lat_deg, double rx_lon_deg,
                                       double az_deg, double el_deg,
                                       l1if_c_waas_beta2_eval_t *out);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_WAAS_STORE_C_H */
