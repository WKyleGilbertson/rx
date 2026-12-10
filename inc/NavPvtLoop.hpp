#pragma once
#include <cstdint>
#include "NavTypes.hpp"
#include "PvtSolver.hpp"
#include "WaasIntegrity.hpp"

// DO-229E asymmetric LPV re-promotion hysteresis filter for the 5 Hz PVT loop.
// Fail-down from PHASE_LPV (4) is always instant; promotion into PHASE_LPV from
// a lower phase requires tighter HPL/VPL margins held continuously for 15 epochs.
class LpvHysteresisFilter {
public:
    static constexpr double HPL_PROMOTE_MAX_M   = 38.0; // 2.0 m below HAL_BETA3_M (40.0 m)
    static constexpr double VPL_PROMOTE_MAX_M   = 33.5; // 1.5 m below VAL_BETA3_M (35.0 m)
    static constexpr int    PROMOTE_HOLD_EPOCHS = 15;   // 3.0 s continuous at 5 Hz

    void reset();
    void reset_hold();
    void apply(WaasProtectionLevels& pl, WaasMode waas_mode);
    void apply(PvtSolution& sol, WaasMode waas_mode);

    uint8_t prev_phase() const { return prev_phase_; }
    int     qualifying_epochs() const { return promote_epochs_; }

private:
    uint8_t  prev_phase_     = WaasIntegrity::PHASE_ENROUTE;
    int      promote_epochs_ = 0;
    WaasMode prev_waas_mode_ = WaasMode::OFF;
    bool     has_waas_mode_  = false;
};
