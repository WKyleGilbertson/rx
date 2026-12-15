#include "RtkLambda.hpp"
#include "RtkSimWorld.hpp"
#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

namespace {

void test_lambda_correlated(size_t n, const std::vector<double>& A, const std::vector<double>& diag_v,
                            const std::vector<double>& a_true, const std::vector<double>& z_err) {
    std::vector<double> Q(n * n, 0.0), a_flt(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double e = 0.0;
        for (size_t k = 0; k < n; ++k) e += A[i * n + k] * z_err[k];
        a_flt[i] = a_true[i] + e;
        for (size_t j = 0; j < n; ++j)
            for (size_t k = 0; k < n; ++k) Q[i * n + j] += A[i * n + k] * diag_v[k] * A[j * n + k];
    }
    RtkLambdaResult res;
    assert(RtkLambda::resolve(a_flt, Q, res));
    assert(res.success && res.d1 < res.d2 && res.ratio > 3.0);
    for (size_t i = 0; i < n; ++i) assert(std::fabs(res.z1[i] - a_true[i]) < 1e-9);
    double exp_d1 = 0.0;
    for (size_t k = 0; k < n; ++k) exp_d1 += (z_err[k] * z_err[k]) / diag_v[k];
    assert(std::fabs(res.d1 - exp_d1) < 1e-6);
}

void test_rtk_lambda() {
    const std::vector<double> A4 = { 1,2,1,0, 0,1,2,1, 0,0,1,2, 0,0,0,1 };
    test_lambda_correlated(4, A4, {0.02, 0.03, 0.04, 0.05}, {15.0, -42.0, 108.0, -7.0}, {0.04, -0.05, 0.06, -0.04});
    const std::vector<double> A6 = {
        1,1,2,0,1,0, 0,1,1,2,0,1, 0,0,1,1,2,0, 0,0,0,1,1,2, 0,0,0,0,1,1, 0,0,0,0,0,1 };
    test_lambda_correlated(6, A6, {0.02, 0.025, 0.03, 0.035, 0.04, 0.05},
                           {300.0, -120.0, 45.0, 88.0, -512.0, 19.0}, {0.03, -0.04, 0.02, -0.03, 0.04, -0.02});
}

void test_synthetic_l1_rtk() {
    SimWorld world; std::mt19937 rng(424242U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    world.make_epoch(339230.0, rng, 0.3, 0.003, r_obs, b_ep, svs);
    assert(!solver.process_epoch(339230.5, r_obs, b_ep, world.base_arp, svs).valid);
    int fixed_count = 0; double first_float_sig = 0.0; RtkSolution last_sol;
    for (int ep = 0; ep < 30; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        last_sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(last_sol.valid && last_sol.num_common_sv == 7);
        if (ep == 0) first_float_sig = last_sol.float_sigma_3d_m;
        if (last_sol.status == RtkStatus::FIXED) ++fixed_count;
    }
    assert(last_sol.float_sigma_3d_m < first_float_sig && fixed_count >= 1);
    assert(last_sol.status == RtkStatus::FIXED && last_sol.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(last_sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
    std::printf("  [Synthetic 13km RTK] FIXED (%d/30) ratio=%.2f sig=%.3f/%.4f m\n",
                fixed_count, last_sol.ratio, last_sol.float_sigma_3d_m, last_sol.fixed_sigma_3d_m);
}

void test_cycle_slip_and_ref_handoff() {
    SimWorld world; std::mt19937 rng(777777U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    RtkSolution sol; uint8_t initial_ref = 0;
    for (int ep = 0; ep < 40; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        if (ep >= 28) world.el_override_prn2 = 85.0; // Elevate PRN 3 above PRN 1 -> ref handoff!
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs, (ep == 20) ? 14U : 0U, (ep == 20) ? 17.0 : 0.0);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
        if (ep == 0) initial_ref = sol.ref_prn;
        if (ep == 19) assert(sol.status == RtkStatus::FIXED);
        if (ep == 20) {
            assert(sol.status == RtkStatus::FIXED && !solver.last_sv_fixed(14U));
            for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
        }
        if (ep == 27) assert(sol.status == RtkStatus::FIXED);
        if (ep >= 28) {
            assert(sol.ref_prn == 3U && sol.ref_prn != initial_ref && sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
            for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
        }
    }
    std::printf("  [Slip & Ref Handoff] ref %u -> %u | final FIXED ratio=%.2f\n", initial_ref, sol.ref_prn, sol.ratio);
}

void test_ms_outlier_gating() {
    SimWorld world; std::mt19937 rng(987654U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs; RtkSolution sol;
    for (int ep = 0; ep < 30; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        for (auto& ro : r_obs) if (ro.prn == 1U) ro.pseudorange_m -= 0.001 * EphemerisMath::C_MPS;
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
    }
    assert(sol.valid && sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
    for (double bad_off : {150000.0, 220000.0}) {
        RtkSolver rej_solver(cfg);
        world.make_epoch(339260.0, rng, 0.3, 0.003, r_obs, b_ep, svs);
        for (auto& ro : r_obs) if (ro.prn == 1U) ro.pseudorange_m += bad_off;
        RtkSolution r0 = rej_solver.process_epoch(339260.0, r_obs, b_ep, world.base_arp, svs);
        RtkSolution r1 = solver.process_epoch(339260.0, r_obs, b_ep, world.base_arp, svs);
        assert(r0.valid && r0.num_common_sv == 6 && r0.ref_prn != 1U);
        assert(r1.valid && r1.num_common_sv == 6 && r1.ref_prn != 1U);
    }
    RtkSolver rms_guard(cfg);
    world.make_epoch(339230.0, rng, 0.3, 0.003, r_obs, b_ep, svs);
    for (auto& ro : r_obs) if (ro.prn == 14U) ro.pseudorange_m += 200.0;
    assert(!rms_guard.process_epoch(339230.0, r_obs, b_ep, world.base_arp, svs).valid && !rms_guard.is_initialized());
    std::printf("  [1ms Slip Heal & Gating] healed -1ms (7 SVs) -> FIXED ratio=%.2f\n", sol.ratio);
}

void test_3v3_ms_split() {
    SimWorld world; world.orbits.pop_back(); // 6 SVs
    std::mt19937 rng(314159U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs; RtkSolution sol;
    for (int ep = 0; ep < 60; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        for (auto& ro : r_obs)
            if (ro.prn == 1U || ro.prn == 14U || ro.prn == 22U) ro.pseudorange_m -= 0.001 * EphemerisMath::C_MPS;
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 6);
    }
    assert(sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
    std::printf("  [3-vs-3 1ms Split] healed 3/6 -1ms -> FIXED (kept=%d) ratio=%.2f\n", sol.num_common_sv, sol.ratio);
}

void test_rover_clock_wrap() {
    SimWorld world; std::mt19937 rng(271828U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs; RtkSolution sol;
    double max_u_err = 0.0;
    for (int ep = 0; ep < 60; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        const double b_rx = (ep >= 20) ? 0.002 : 0.0;
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs, 0, 0.0, &b_rx);
        if (ep >= 20) for (size_t i = 0; i < r_obs.size(); ++i) r_obs[i].carrier_phase_cyc += static_cast<double>(7 + i * 3);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
        if (ep == 19) assert(sol.status == RtkStatus::FIXED);
        if (ep == 20) assert(sol.status == RtkStatus::FLOAT); // Wrap slip drops FIX
        if (ep >= 20) max_u_err = std::max(max_u_err, std::fabs(sol.baseline_enu_m[2] - world.true_enu[2]));
    }
    std::printf("  [+2ms Clock Wrap] max_u_err=%.3f m FIXED ratio=%.2f\n", max_u_err, sol.ratio);
    assert(max_u_err < 0.25 && sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
}

void test_drifting_tcxo() {
    SimWorld w_ref, w_drf; std::mt19937 r_ref(424242U), r_drf(424242U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver s_ref(cfg), s_drf(cfg);
    std::vector<RtkRoverObs> ro0, ro1; RtcmEpoch be0, be1; std::vector<RtkSatState> sv0, sv1;
    RtkSolution sol0, sol1; double max_float_u_diff = 0.0; int float_cnt = 0;
    for (int ep = 0; ep < 30; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        const double b0 = 0.0, b1 = 0.0008 - 20.34e-6 * static_cast<double>(ep);
        w_ref.make_epoch(tow, r_ref, 0.3, 0.003, ro0, be0, sv0, 0, 0.0, &b0);
        w_drf.make_epoch(tow, r_drf, 0.3, 0.003, ro1, be1, sv1, 0, 0.0, &b1);
        sol0 = s_ref.process_epoch(tow, ro0, be0, w_ref.base_arp, sv0);
        sol1 = s_drf.process_epoch(tow, ro1, be1, w_drf.base_arp, sv1);
        assert(sol0.valid && sol1.valid && sol1.num_common_sv == 7);
        if (sol1.status == RtkStatus::FLOAT) {
            ++float_cnt;
            max_float_u_diff = std::max(max_float_u_diff, std::fabs(sol1.baseline_enu_m[2] - sol0.baseline_enu_m[2]));
        }
    }
    assert(float_cnt >= 5 && max_float_u_diff < 0.05 && sol1.status == RtkStatus::FIXED && sol1.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol1.baseline_enu_m[i] - w_drf.true_enu[i]) < 0.02);
    std::printf("  [-20.34ppm TCXO] float_cnt=%d max_u_drift=%.4f m FIXED ratio=%.2f\n", float_cnt, max_float_u_diff, sol1.ratio);
}

void test_fix_gate_5sv_and_3epoch_hold() {
    // (a) 5 common SVs must stay FLOAT (never FIX) even with tight noise
    SimWorld w5; w5.orbits.resize(5);
    std::mt19937 rng5(111222U);
    RtkConfig cfg; cfg.code_sigma_m = 0.25; cfg.carrier_sigma_m = 0.003;
    RtkSolver s5(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    for (int ep = 0; ep < 40; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        w5.make_epoch(tow, rng5, 0.20, 0.002, r_obs, b_ep, svs);
        RtkSolution sol = s5.process_epoch(tow, r_obs, b_ep, w5.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 5 && sol.status == RtkStatus::FLOAT);
    }

    // (b) 6 common SVs requires 3 consecutive epochs with ratio >= 3.0 to enter FIX
    SimWorld w6; w6.orbits.resize(6); std::mt19937 rng6(333444U); RtkSolver s6(cfg);
    int consec_hi = 0; bool saw1 = false, saw2 = false, entered_fix = false; double last_tow = 339230.0;
    for (int ep = 0; ep < 60 && !entered_fix; ++ep) {
        last_tow = 339230.0 + static_cast<double>(ep);
        w6.make_epoch(last_tow, rng6, 0.25, 0.003, r_obs, b_ep, svs);
        RtkSolution sol = s6.process_epoch(last_tow, r_obs, b_ep, w6.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 6);
        if (sol.ratio >= 3.0) {
            ++consec_hi;
            if (consec_hi == 1) { assert(sol.status == RtkStatus::FLOAT); saw1 = true; }
            else if (consec_hi == 2) { assert(sol.status == RtkStatus::FLOAT); saw2 = true; }
            else if (consec_hi == 3) { assert(sol.status == RtkStatus::FIXED); entered_fix = true; }
        } else { consec_hi = 0; assert(sol.status == RtkStatus::FLOAT); }
    }
    assert(saw1 && saw2 && entered_fix);
    // Drop to 5 SVs -> demote to FLOAT, then require 3 epochs >= 3.0 again
    last_tow += 1.0; w6.make_epoch(last_tow, rng6, 0.25, 0.003, r_obs, b_ep, svs); r_obs.pop_back();
    RtkSolution dem = s6.process_epoch(last_tow, r_obs, b_ep, w6.base_arp, svs);
    assert(dem.valid && dem.num_common_sv == 5 && dem.status == RtkStatus::FLOAT);
    consec_hi = 0; bool refixed = false;
    for (int k = 1; k <= 10 && !refixed; ++k) {
        last_tow += 1.0; w6.make_epoch(last_tow, rng6, 0.25, 0.003, r_obs, b_ep, svs);
        RtkSolution sol = s6.process_epoch(last_tow, r_obs, b_ep, w6.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 6);
        if (sol.ratio >= 3.0) {
            if (++consec_hi < 3) assert(sol.status == RtkStatus::FLOAT);
            else { assert(sol.status == RtkStatus::FIXED); refixed = true; }
        } else { consec_hi = 0; assert(sol.status == RtkStatus::FLOAT); }
    }
    assert(refixed);
    std::printf("  [Strict FIX Gate] 5-SV held FLOAT (40/40) | 6-SV 3-epoch confirm & demote OK\n");
}

void test_outage_and_float_jump_reset() {
    SimWorld world; std::mt19937 rng(555666U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    RtkSolution sol; double tow = 339230.0;
    for (int ep = 0; ep < 30; ++ep, tow += 1.0) {
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
    }
    assert(sol.valid && sol.status == RtkStatus::FIXED && solver.is_initialized());

    // (c) Outage (< 4 SVs) must reset float EKF state cleanly
    world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
    r_obs.resize(3);
    RtkSolution out_sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
    assert(!out_sol.valid && out_sol.status == RtkStatus::NONE && out_sol.num_common_sv == 3);
    assert(!solver.is_initialized());
    tow += 1.0;
    for (auto& o : world.orbits) o.amb_rover += 43.0; // Fresh post-outage ambiguities
    for (int ep = 0; ep < 30; ++ep, tow += 1.0) {
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
    }
    assert(sol.status == RtkStatus::FIXED);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);

    // (d) >10 m baseline jump triggers float EKF reset + clean DD code WLS re-seed
    world.true_enu[0] += 25.0; world.update_rover_ecef_from_enu();
    for (auto& o : world.orbits) o.amb_rover -= 19.0;
    world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
    RtkSolution jmp = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
    assert(jmp.valid && jmp.status == RtkStatus::FLOAT);
    assert(std::fabs(jmp.baseline_enu_m[0] - world.true_enu[0]) < 3.0);
    tow += 1.0;
    for (int ep = 0; ep < 30; ++ep, tow += 1.0) {
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
    }
    assert(sol.valid && sol.status == RtkStatus::FIXED);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);

    // Single-epoch 200 m DD code outlier must reset without emitting a wild jump
    world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs);
    for (auto& ro : r_obs) if (ro.prn == 14U) ro.pseudorange_m += 200.0;
    RtkSolution bad = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
    assert(!bad.valid && bad.status == RtkStatus::NONE && !solver.is_initialized());
    std::printf("  [Outage & Jump Guard] <4-SV reset, +25m re-seed -> FIXED, 200m blowup rejected\n");
}
} // namespace
int main() {
    test_rtk_lambda();
    test_synthetic_l1_rtk();
    test_cycle_slip_and_ref_handoff();
    test_ms_outlier_gating();
    test_3v3_ms_split();
    test_rover_clock_wrap();
    test_drifting_tcxo();
    test_fix_gate_5sv_and_3epoch_hold();
    test_outage_and_float_jump_reset();
    test_diff_tropo_iono_and_slip_retention();
    std::printf("[PASS] test_rtk_solver\n");
    return 0;
}
