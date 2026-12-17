#include "NavPvtLoop.hpp"
#include <cmath>

void LpvHysteresisFilter::reset() {
    l1if_c_lpv_hysteresis_reset(&c_filt_);
}

void LpvHysteresisFilter::reset_hold() {
    l1if_c_lpv_hysteresis_reset_hold(&c_filt_);
}

void LpvHysteresisFilter::apply(WaasProtectionLevels& pl, WaasMode waas_mode) {
    l1if_c_waas_pl_t c_pl{};
    c_pl.valid           = pl.valid;
    c_pl.hpl_sbas_m      = pl.hpl_sbas_m;
    c_pl.vpl_sbas_m      = pl.vpl_sbas_m;
    c_pl.hpl_sbas_valid  = pl.hpl_sbas_valid;
    c_pl.vpl_sbas_valid  = pl.vpl_sbas_valid;
    c_pl.beta2_valid     = pl.beta2_valid;
    c_pl.beta3_valid     = pl.beta3_valid;
    c_pl.phase_of_flight = pl.phase_of_flight;

    l1if_c_lpv_hysteresis_apply(&c_filt_, &c_pl, static_cast<uint8_t>(waas_mode));

    pl.beta3_valid     = c_pl.beta3_valid;
    pl.phase_of_flight = c_pl.phase_of_flight;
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
