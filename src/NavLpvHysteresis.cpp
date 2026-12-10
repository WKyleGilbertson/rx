#include "NavPvtLoop.hpp"
#include <cmath>

void LpvHysteresisFilter::reset() {
    prev_phase_     = WaasIntegrity::PHASE_ENROUTE;
    promote_epochs_ = 0;
    prev_waas_mode_ = WaasMode::OFF;
    has_waas_mode_  = false;
}

void LpvHysteresisFilter::reset_hold() {
    promote_epochs_ = 0;
}

void LpvHysteresisFilter::apply(WaasProtectionLevels& pl, WaasMode waas_mode) {
    if (!has_waas_mode_ || waas_mode != prev_waas_mode_) {
        promote_epochs_ = 0;
        prev_waas_mode_ = waas_mode;
        has_waas_mode_  = true;
    }

    if (waas_mode != WaasMode::BETA3 && pl.phase_of_flight == WaasIntegrity::PHASE_LPV) {
        pl.phase_of_flight = WaasIntegrity::PHASE_LNAV_VNAV;
        pl.beta3_valid     = false;
    }

    // Fail-down from PHASE_LPV (4) to PHASE_LNAV_VNAV (3) or lower is always instant.
    // Any phase below PHASE_LPV (including < PHASE_LNAV_VNAV) resets the hold counter.
    if (pl.phase_of_flight < WaasIntegrity::PHASE_LPV) {
        promote_epochs_ = 0;
        pl.beta3_valid  = false;
        prev_phase_     = pl.phase_of_flight;
        return;
    }

    // Already in PHASE_LPV: hold LPV up to DO-229E alert limits (HAL=40 m, VAL=35 m).
    if (prev_phase_ == WaasIntegrity::PHASE_LPV) {
        promote_epochs_ = 0;
        prev_phase_     = WaasIntegrity::PHASE_LPV;
        return;
    }

    // Promotion into PHASE_LPV from a lower phase requires tighter margins continuously for 15 epochs.
    const bool qualifies = pl.valid &&
                           std::isfinite(pl.hpl_sbas_m) && std::isfinite(pl.vpl_sbas_m) &&
                           (pl.hpl_sbas_m <= HPL_PROMOTE_MAX_M) &&
                           (pl.vpl_sbas_m <= VPL_PROMOTE_MAX_M);
    if (qualifies) {
        promote_epochs_++;
        if (promote_epochs_ >= PROMOTE_HOLD_EPOCHS) {
            promote_epochs_ = 0;
            prev_phase_     = WaasIntegrity::PHASE_LPV;
            return;
        }
    } else {
        promote_epochs_ = 0;
    }

    pl.phase_of_flight = WaasIntegrity::PHASE_LNAV_VNAV;
    pl.beta3_valid     = false;
    prev_phase_        = WaasIntegrity::PHASE_LNAV_VNAV;
}

void LpvHysteresisFilter::apply(PvtSolution& sol, WaasMode waas_mode) {
    WaasProtectionLevels pl{};
    pl.valid           = sol.valid &&
                         std::isfinite(sol.hpl_sbas_m) && std::isfinite(sol.vpl_sbas_m) &&
                         (sol.hpl_sbas_m > 0.0) && (sol.vpl_sbas_m > 0.0);
    pl.hpl_sbas_m      = sol.hpl_sbas_m;
    pl.vpl_sbas_m      = sol.vpl_sbas_m;
    pl.hpl_sbas_valid  = sol.hpl_sbas_valid;
    pl.vpl_sbas_valid  = sol.vpl_sbas_valid;
    pl.beta2_valid     = sol.beta2_valid;
    pl.beta3_valid     = sol.beta3_valid;
    pl.phase_of_flight = sol.phase_of_flight;

    apply(pl, waas_mode);

    sol.beta3_valid     = pl.beta3_valid;
    sol.phase_of_flight = pl.phase_of_flight;
}
