#include "nav_lpv_hysteresis_c.h"
#include <math.h>

void l1if_c_lpv_hysteresis_reset(l1if_c_lpv_hysteresis_t *f) {
    if (!f) return;
    f->prev_phase     = L1IF_WAAS_PHASE_ENROUTE;
    f->promote_epochs = 0;
    f->prev_waas_mode = L1IF_WAAS_MODE_OFF;
    f->has_waas_mode  = false;
}

void l1if_c_lpv_hysteresis_reset_hold(l1if_c_lpv_hysteresis_t *f) {
    if (!f) return;
    f->promote_epochs = 0;
}

void l1if_c_lpv_hysteresis_apply(l1if_c_lpv_hysteresis_t *f,
                                 l1if_c_waas_pl_t *pl,
                                 uint8_t waas_mode) {
    if (!f || !pl) return;

    if (!f->has_waas_mode || waas_mode != f->prev_waas_mode) {
        f->promote_epochs = 0;
        f->prev_waas_mode = waas_mode;
        f->has_waas_mode  = true;
    }

    if (waas_mode != L1IF_WAAS_MODE_BETA3 && pl->phase_of_flight == L1IF_WAAS_PHASE_LPV) {
        pl->phase_of_flight = L1IF_WAAS_PHASE_LNAV_VNAV;
        pl->beta3_valid     = false;
    }

    /* Fail-down from PHASE_LPV (4) to PHASE_LNAV_VNAV (3) or lower is always instant. */
    if (pl->phase_of_flight < L1IF_WAAS_PHASE_LPV) {
        f->promote_epochs = 0;
        pl->beta3_valid   = false;
        f->prev_phase     = pl->phase_of_flight;
        return;
    }

    /* Already in PHASE_LPV: hold LPV up to DO-229E alert limits (HAL=40 m, VAL=35 m). */
    if (f->prev_phase == L1IF_WAAS_PHASE_LPV) {
        f->promote_epochs = 0;
        f->prev_phase     = L1IF_WAAS_PHASE_LPV;
        return;
    }

    /* Promotion into PHASE_LPV requires tighter margins continuously for 15 epochs. */
    bool qualifies = pl->valid &&
                     isfinite(pl->hpl_sbas_m) && isfinite(pl->vpl_sbas_m) &&
                     (pl->hpl_sbas_m <= L1IF_LPV_HPL_PROMOTE_MAX_M) &&
                     (pl->vpl_sbas_m <= L1IF_LPV_VPL_PROMOTE_MAX_M);
    if (qualifies) {
        f->promote_epochs++;
        if (f->promote_epochs >= L1IF_LPV_PROMOTE_HOLD_EPOCHS) {
            f->promote_epochs = 0;
            f->prev_phase     = L1IF_WAAS_PHASE_LPV;
            return;
        }
    } else {
        f->promote_epochs = 0;
    }

    pl->phase_of_flight = L1IF_WAAS_PHASE_LNAV_VNAV;
    pl->beta3_valid     = false;
    f->prev_phase       = L1IF_WAAS_PHASE_LNAV_VNAV;
}
