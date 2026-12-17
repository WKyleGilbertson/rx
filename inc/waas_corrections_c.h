#ifndef L1IF_WAAS_CORRECTIONS_C_H
#define L1IF_WAAS_CORRECTIONS_C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "waas_integrity_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_WAAS_INC_MT1  (1U << 0)
#define L1IF_WAAS_INC_FAST (1U << 1)
#define L1IF_WAAS_INC_LTC  (1U << 2)
#define L1IF_WAAS_INC_MT10 (1U << 3)
#define L1IF_WAAS_INC_MT26 (1U << 4)
#define L1IF_WAAS_INC_MT27 (1U << 5)
#define L1IF_WAAS_INC_MT28 (1U << 6)

uint32_t l1if_c_waas_ingest_message(l1if_c_waas_geo_state_t *geo,
                                    uint8_t msg_type,
                                    const uint8_t *bits250,
                                    uint8_t inv,
                                    double rx_tow_sec);

bool l1if_c_waas_eval_geo_gps_corr(const l1if_c_waas_geo_state_t *geo,
                                   uint8_t prn,
                                   int iode,
                                   double rx_tow_sec,
                                   double *out_dx_m,
                                   double *out_dy_m,
                                   double *out_dz_m,
                                   double *out_pr_corr_m,
                                   double *out_udre_var_m2);

bool l1if_c_waas_get_cov_matrix(const l1if_c_waas_geo_state_t *geo,
                                uint8_t prn,
                                l1if_c_waas_cov_t *out_cov);

void l1if_c_waas_geo_counts(const l1if_c_waas_geo_state_t *geo,
                            size_t *out_ltc_svs,
                            size_t *out_mt18_bands);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_WAAS_CORRECTIONS_C_H */
