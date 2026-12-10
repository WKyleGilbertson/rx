#include "NavPvtLoop.hpp"
#include "WaasIntegrity.hpp"
#include <cassert>
#include <cstdio>

namespace {

WaasProtectionLevels eval_raw(double hpl_m, double vpl_m,
                              bool beta2_data = true,
                              bool beta1_data = true,
                              bool beta3_req  = true) {
    return WaasIntegrity::evaluate_alert_limits(hpl_m, vpl_m, beta2_data, beta1_data, beta3_req);
}

void test_pure_alert_limits_unchanged() {
    auto pass = eval_raw(40.0, 35.0);
    assert(pass.valid && pass.beta3_valid && pass.phase_of_flight == WaasIntegrity::PHASE_LPV);

    auto fail_vpl = eval_raw(24.0, 35.1);
    assert(fail_vpl.valid && !fail_vpl.beta3_valid && fail_vpl.beta2_valid);
    assert(fail_vpl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);

    auto fail_hpl = eval_raw(40.1, 25.0);
    assert(fail_hpl.valid && !fail_hpl.beta3_valid && fail_hpl.beta2_valid);
    assert(fail_hpl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
}

void test_instant_faildown_and_debounced_repromotion() {
    LpvHysteresisFilter filt;

    // 1. Initial promotion from PHASE_ENROUTE into PHASE_LPV requires 15 qualifying epochs.
    for (int i = 1; i < LpvHysteresisFilter::PROMOTE_HOLD_EPOCHS; ++i) {
        auto pl = eval_raw(24.0, 30.0);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl.beta3_valid && pl.beta2_valid);
        assert(filt.qualifying_epochs() == i);
    }
    {
        auto pl = eval_raw(24.0, 30.0);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LPV);
        assert(pl.beta3_valid && pl.beta2_valid);
        assert(filt.prev_phase() == WaasIntegrity::PHASE_LPV);
    }

    // 2. While in PHASE_LPV, hold LPV inside the deadband all the way to DO-229E limits (40 m / 35 m).
    for (double vpl : {33.6, 34.5, 35.0}) {
        auto pl = eval_raw(39.5, vpl);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LPV);
        assert(pl.beta3_valid);
    }

    // 3. Instant fail-down at VPL = 35.1 m (zero delay).
    {
        auto pl = eval_raw(24.0, 35.1);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl.beta3_valid && pl.beta2_valid);
        assert(filt.prev_phase() == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(filt.qualifying_epochs() == 0);
    }

    // 4. Chatter inside the hysteresis deadband (VPL > 33.5 m or HPL > 38.0 m) stays at LNAV/VNAV.
    for (int i = 0; i < 20; ++i) {
        auto pl_v = eval_raw(24.0, 33.6);
        filt.apply(pl_v, WaasMode::BETA3);
        assert(pl_v.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl_v.beta3_valid && filt.qualifying_epochs() == 0);

        auto pl_h = eval_raw(38.1, 33.5);
        filt.apply(pl_h, WaasMode::BETA3);
        assert(pl_h.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl_h.beta3_valid && filt.qualifying_epochs() == 0);
    }

    // 5. Debounced re-promotion at HPL = 38.0 m, VPL = 33.5 m for 15 continuous epochs.
    for (int i = 1; i < LpvHysteresisFilter::PROMOTE_HOLD_EPOCHS; ++i) {
        auto pl = eval_raw(38.0, 33.5);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl.beta3_valid && pl.beta2_valid);
        assert(filt.qualifying_epochs() == i);
    }
    {
        auto pl = eval_raw(38.0, 33.5);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LPV);
        assert(pl.beta3_valid && pl.beta2_valid);
    }

    // 6. Instant fail-down at HPL = 40.1 m (zero delay).
    {
        auto pl = eval_raw(40.1, 25.0);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl.beta3_valid);
    }
}

void test_counter_resets_and_pvt_solution_overload() {
    LpvHysteresisFilter filt;

    // Accumulate 10 qualifying epochs, then drop to PHASE_LNAV (VPL = 55.0 m) -> counter must reset.
    for (int i = 0; i < 10; ++i) {
        auto pl = eval_raw(24.0, 33.5);
        filt.apply(pl, WaasMode::BETA3);
        assert(pl.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV && !pl.beta3_valid);
    }
    assert(filt.qualifying_epochs() == 10);
    {
        auto pl_lnav = eval_raw(24.0, 55.0);
        filt.apply(pl_lnav, WaasMode::BETA3);
        assert(pl_lnav.phase_of_flight == WaasIntegrity::PHASE_LNAV);
        assert(!pl_lnav.beta3_valid && filt.qualifying_epochs() == 0);
    }

    // Accumulate 10 qualifying epochs, then change waas_mode BETA3 -> BETA2 -> BETA3 -> counter resets.
    for (int i = 0; i < 10; ++i) {
        auto pl = eval_raw(24.0, 33.5);
        filt.apply(pl, WaasMode::BETA3);
    }
    assert(filt.qualifying_epochs() == 10);
    {
        auto pl_b2 = eval_raw(24.0, 33.5, true, true, false);
        filt.apply(pl_b2, WaasMode::BETA2);
        assert(pl_b2.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);
        assert(!pl_b2.beta3_valid && filt.qualifying_epochs() == 0);
    }

    // Verify PvtSolution overload: 14 epochs hold at LNAV/VNAV, 15th promotes, VPL=35.1 fails instantly.
    auto make_sol = [](double hpl, double vpl) {
        auto pl = eval_raw(hpl, vpl);
        PvtSolution s{};
        s.valid           = true;
        s.hpl_sbas_m      = pl.hpl_sbas_m;
        s.vpl_sbas_m      = pl.vpl_sbas_m;
        s.hpl_sbas_valid  = pl.hpl_sbas_valid;
        s.vpl_sbas_valid  = pl.vpl_sbas_valid;
        s.beta2_valid     = pl.beta2_valid;
        s.beta3_valid     = pl.beta3_valid;
        s.phase_of_flight = pl.phase_of_flight;
        return s;
    };

    for (int i = 1; i <= LpvHysteresisFilter::PROMOTE_HOLD_EPOCHS; ++i) {
        PvtSolution s = make_sol(30.0, 33.5);
        filt.apply(s, WaasMode::BETA3);
        if (i < LpvHysteresisFilter::PROMOTE_HOLD_EPOCHS) {
            assert(s.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV && !s.beta3_valid);
        } else {
            assert(s.phase_of_flight == WaasIntegrity::PHASE_LPV && s.beta3_valid);
        }
    }

    PvtSolution s_fail = make_sol(30.0, 35.1);
    filt.apply(s_fail, WaasMode::BETA3);
    assert(s_fail.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV && !s_fail.beta3_valid);
}

} // namespace

int main() {
    test_pure_alert_limits_unchanged();
    test_instant_faildown_and_debounced_repromotion();
    test_counter_resets_and_pvt_solution_overload();
    std::printf("[PASS] test_lpv_hysteresis\n");
    return 0;
}
