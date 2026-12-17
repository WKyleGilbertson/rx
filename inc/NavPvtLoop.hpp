#pragma once
#include <cstdint>
#include "NavTypes.hpp"
#include "PvtSolver.hpp"
#include "WaasIntegrity.hpp"
#include "nav_lpv_hysteresis_c.h"

// DO-229E asymmetric LPV re-promotion hysteresis filter for the 5 Hz PVT loop.
// Fail-down from PHASE_LPV (4) is always instant; promotion into PHASE_LPV from
// a lower phase requires tighter HPL/VPL margins held continuously for 15 epochs.
class LpvHysteresisFilter {
public:
    static constexpr double HPL_PROMOTE_MAX_M   = L1IF_LPV_HPL_PROMOTE_MAX_M;
    static constexpr double VPL_PROMOTE_MAX_M   = L1IF_LPV_VPL_PROMOTE_MAX_M;
    static constexpr int    PROMOTE_HOLD_EPOCHS = L1IF_LPV_PROMOTE_HOLD_EPOCHS;

    LpvHysteresisFilter() { l1if_c_lpv_hysteresis_reset(&c_filt_); }

    void reset();
    void reset_hold();
    void apply(WaasProtectionLevels& pl, WaasMode waas_mode);
    void apply(PvtSolution& sol, WaasMode waas_mode);

    uint8_t prev_phase() const { return c_filt_.prev_phase; }
    int     qualifying_epochs() const { return c_filt_.promote_epochs; }

private:
    l1if_c_lpv_hysteresis_t c_filt_{};
};
