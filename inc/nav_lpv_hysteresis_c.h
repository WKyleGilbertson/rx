#ifndef L1IF_NAV_LPV_HYSTERESIS_C_H
#define L1IF_NAV_LPV_HYSTERESIS_C_H

#include <stdbool.h>
#include <stdint.h>
#include "waas_integrity_c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_LPV_HPL_PROMOTE_MAX_M   38.0
#define L1IF_LPV_VPL_PROMOTE_MAX_M   33.5
#define L1IF_LPV_PROMOTE_HOLD_EPOCHS 15

#define L1IF_WAAS_MODE_OFF   0U
#define L1IF_WAAS_MODE_BETA0 1U
#define L1IF_WAAS_MODE_BETA1 2U
#define L1IF_WAAS_MODE_BETA2 3U
#define L1IF_WAAS_MODE_BETA3 4U

typedef struct {
    uint8_t prev_phase;
    int promote_epochs;
    uint8_t prev_waas_mode;
    bool has_waas_mode;
} l1if_c_lpv_hysteresis_t;

void l1if_c_lpv_hysteresis_reset(l1if_c_lpv_hysteresis_t *f);

void l1if_c_lpv_hysteresis_reset_hold(l1if_c_lpv_hysteresis_t *f);

void l1if_c_lpv_hysteresis_apply(l1if_c_lpv_hysteresis_t *f,
                                 l1if_c_waas_pl_t *pl,
                                 uint8_t waas_mode);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_NAV_LPV_HYSTERESIS_C_H */
