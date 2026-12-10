#include "RtkLambda.hpp"
#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

namespace {

constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

struct SimOrbit { uint8_t prn; double raan_deg, u0_deg, inc_deg, amb_rover, amb_base; };

struct SimWorld {
    RtcmBaseStation base_arp;
    double base_lat = 0.0, base_lon = 0.0, base_alt = 0.0;
    double rover_ecef[3] = {0.0, 0.0, 0.0}, true_enu[3] = { -7500.0, -10600.0, 120.0 };
    std::vector<SimOrbit> orbits;
    double el_override_prn2 = -1.0;

    SimWorld() {
        base_arp.valid = true; base_arp.msg_type = 1006; base_arp.has_ant_height = true;
        base_arp.ecef_x_m = -1280225.6640; base_arp.ecef_y_m = -4716732.0860; base_arp.ecef_z_m = 4086733.7230;
        EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m, base_lat, base_lon, base_alt);
        const double sp = std::sin(base_lat * DEG2RAD), cp = std::cos(base_lat * DEG2RAD);
        const double sl = std::sin(base_lon * DEG2RAD), cl = std::cos(base_lon * DEG2RAD);
        const double e = true_enu[0], n = true_enu[1], u = true_enu[2];
        rover_ecef[0] = base_arp.ecef_x_m + (-sl * e - sp * cl * n + cp * cl * u);
        rover_ecef[1] = base_arp.ecef_y_m + ( cl * e - sp * sl * n + cp * sl * u);
        rover_ecef[2] = base_arp.ecef_z_m + (          cp      * n + sp      * u);
        orbits = { // 7 GPS SVs with full-sky geometry over Niwot/Boulder (40.09N, -105.19W)
            {  1, 210.0,  62.0, 55.0,  123456.0,  40000.0 }, {  3, 195.0,  90.0, 55.0,  -98765.0, -12000.0 },
            {  7, 255.0,  55.0, 55.0,   54321.0,  22000.0 }, { 14, 185.0,  35.0, 55.0,  -22222.0,  15000.0 },
            { 17, 130.0, 125.0, 55.0,   77777.0, -31000.0 }, { 22, 235.0,  20.0, 55.0,  -33333.0,  18000.0 },
            { 30, 150.0,  75.0, 55.0,   11111.0,  -9500.0 }
        };
    }

    static void sat_pos_at(const SimOrbit& orb, double tow_sec, double p[3]) {
        constexpr double A_ORBIT = 26560000.0;
        const double n_orb = std::sqrt(EphemerisMath::MU_EARTH / (A_ORBIT * A_ORBIT * A_ORBIT));
        const double dt = tow_sec - 339230.0;
        const double u = orb.u0_deg * DEG2RAD + n_orb * dt, om = orb.raan_deg * DEG2RAD - EphemerisMath::OMEGA_E_DOT * dt;
        const double inc = orb.inc_deg * DEG2RAD, x_p = A_ORBIT * std::cos(u), y_p = A_ORBIT * std::sin(u);
        p[0] = x_p * std::cos(om) - y_p * std::cos(inc) * std::sin(om);
        p[1] = x_p * std::sin(om) + y_p * std::cos(inc) * std::cos(om);
        p[2] = y_p * std::sin(inc);
    }

    void make_epoch(double tow_sec, std::mt19937& rng, double code_sig, double cp_sig,
                    std::vector<RtkRoverObs>& rover_obs, RtcmEpoch& base_ep,
                    std::vector<RtkSatState>& sat_states, uint8_t slip_prn = 0, double slip_cyc = 0.0,
                    const double* b_rx_sec = nullptr) {
        std::normal_distribution<double> n_pr(0.0, code_sig), n_cp(0.0, cp_sig);
        rover_obs.clear(); sat_states.clear();
        base_ep = RtcmEpoch{}; base_ep.valid = true; base_ep.msg_type = 1077; base_ep.tow_sec = tow_sec;
        const double dt = tow_sec - 339230.0;
        const double clk_r = b_rx_sec ? (EphemerisMath::C_MPS * (*b_rx_sec)) : (42000.0 + 12.5 * dt);
        const double clk_b = b_rx_sec ? 0.0 : (-18500.0 - 3.2 * dt);
        for (auto& orb : orbits) {
            if (orb.prn == slip_prn) orb.amb_rover += slip_cyc;
            double p0[3], pm[3], pp[3], az = 0.0, el = 0.0;
            sat_pos_at(orb, tow_sec, p0);
            EphemerisMath::compute_az_el(p0[0], p0[1], p0[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                                         base_lat, base_lon, az, el);
            if (orb.prn == 3 && el_override_prn2 > 0.0) el = el_override_prn2;
            RtkSatState sv{ orb.prn, p0[0], p0[1], p0[2], {0.0, 0.0, 0.0}, el, true };
            if (b_rx_sec) {
                sat_pos_at(orb, tow_sec - 0.05, pm); sat_pos_at(orb, tow_sec + 0.05, pp);
                for (int k = 0; k < 3; ++k) sv.vel_ecef[k] = (pp[k] - pm[k]) / 0.10;
            }
            sat_states.push_back(sv);
            auto rng_m = [](const double s[3], double rx, double ry, double rz) {
                return std::sqrt((s[0] - rx) * (s[0] - rx) + (s[1] - ry) * (s[1] - ry) + (s[2] - rz) * (s[2] - rz));
            };
            const double rho_r = rng_m(p0, rover_ecef[0], rover_ecef[1], rover_ecef[2]);
            const double rho_b = rng_m(p0, base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
            const double sv_clk_m = 1500.0 * static_cast<double>(orb.prn);
            rover_obs.push_back(RtkRoverObs{ orb.prn, rho_r + clk_r - sv_clk_m + n_pr(rng),
                (rho_r + clk_r - sv_clk_m + n_cp(rng)) / RtkSolver::L1_LAMBDA_M + orb.amb_rover,
                46.0f, (orb.prn == slip_prn), false });
            RtcmGpsObs bo;
            bo.prn = orb.prn; bo.signal_id = RtcmDecoder::GPS_SIG_L1_CA;
            bo.pseudorange_m = rho_b + clk_b - sv_clk_m + n_pr(rng);
            bo.carrier_phase_cycles = (rho_b + clk_b - sv_clk_m + n_cp(rng)) / RtkSolver::L1_LAMBDA_M + orb.amb_base;
            bo.lock_time_ind = static_cast<uint16_t>(600 + static_cast<int>(dt));
            bo.half_cycle_ambig = false; bo.cn0_dbhz = 47.0f;
            base_ep.obs.push_back(bo);
        }
    }
};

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
    RtkSolution bad_align = solver.process_epoch(339230.5, r_obs, b_ep, world.base_arp, svs);
    assert(!bad_align.valid && bad_align.status == RtkStatus::NONE);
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
    std::printf("  [Synthetic 13km RTK] FIXED (%d/30 epochs) ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm | sig=%.3f/%.4f m\n",
                fixed_count, last_sol.ratio, (last_sol.baseline_enu_m[0] - world.true_enu[0]) * 100.0,
                (last_sol.baseline_enu_m[1] - world.true_enu[1]) * 100.0, (last_sol.baseline_enu_m[2] - world.true_enu[2]) * 100.0,
                last_sol.float_sigma_3d_m, last_sol.fixed_sigma_3d_m);
}

void test_cycle_slip_and_ref_handoff() {
    SimWorld world; std::mt19937 rng(777777U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    RtkSolution sol; uint8_t initial_ref = 0;
    for (int ep = 0; ep < 40; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        const uint8_t slip_prn = (ep == 20) ? 14U : 0U;
        const double  slip_cyc = (ep == 20) ? 17.0 : 0.0;
        if (ep >= 28) world.el_override_prn2 = 85.0; // Elevate PRN 3 above PRN 1 -> ref handoff!
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs, slip_prn, slip_cyc);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
        if (ep == 0) initial_ref = sol.ref_prn;
        if (ep == 19) assert(sol.status == RtkStatus::FIXED);
        if (ep == 27) assert(sol.status == RtkStatus::FIXED); // Recovered after PRN 14 slip
        if (ep >= 28) {
            assert(sol.ref_prn == 3U && sol.ref_prn != initial_ref);
            assert(sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
            for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
        }
    }
    std::printf("  [Slip & Ref Handoff] ref %u -> %u | final FIXED ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm\n",
                initial_ref, sol.ref_prn, sol.ratio,
                (sol.baseline_enu_m[0] - world.true_enu[0]) * 100.0,
                (sol.baseline_enu_m[1] - world.true_enu[1]) * 100.0,
                (sol.baseline_enu_m[2] - world.true_enu[2]) * 100.0);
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
        RtkSolution rej0 = rej_solver.process_epoch(339260.0, r_obs, b_ep, world.base_arp, svs);
        assert(rej0.valid && rej0.num_common_sv == 6 && rej0.ref_prn != 1U);
        RtkSolution rej1 = solver.process_epoch(339260.0, r_obs, b_ep, world.base_arp, svs);
        assert(rej1.valid && rej1.num_common_sv == 6 && rej1.ref_prn != 1U);
    }
    RtkSolver rms_guard(cfg);
    world.make_epoch(339230.0, rng, 0.3, 0.003, r_obs, b_ep, svs);
    for (auto& ro : r_obs) if (ro.prn == 14U) ro.pseudorange_m += 200.0;
    assert(!rms_guard.process_epoch(339230.0, r_obs, b_ep, world.base_arp, svs).valid && !rms_guard.is_initialized());
    std::printf("  [1ms Slip Heal & Gating] healed -1ms (7 SVs) -> FIXED ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm\n",
                sol.ratio, (sol.baseline_enu_m[0] - world.true_enu[0]) * 100.0,
                (sol.baseline_enu_m[1] - world.true_enu[1]) * 100.0, (sol.baseline_enu_m[2] - world.true_enu[2]) * 100.0);
}

void test_3v3_ms_split() {
    SimWorld world;
    world.orbits.pop_back(); // 6 SVs: PRNs 1, 3, 7, 14, 17, 22
    std::mt19937 rng(314159U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    RtkSolution sol;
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
    std::printf("  [3-vs-3 1ms Split] healed 3/6 -1ms -> FIXED (kept=%d) ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm\n",
                sol.num_common_sv, sol.ratio, (sol.baseline_enu_m[0] - world.true_enu[0]) * 100.0,
                (sol.baseline_enu_m[1] - world.true_enu[1]) * 100.0, (sol.baseline_enu_m[2] - world.true_enu[2]) * 100.0);
}

void test_rover_clock_wrap() {
    SimWorld world; std::mt19937 rng(271828U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver solver(cfg);
    std::vector<RtkRoverObs> r_obs; RtcmEpoch b_ep; std::vector<RtkSatState> svs;
    RtkSolution sol;
    double max_u_err = 0.0;
    for (int ep = 0; ep < 60; ++ep) {
        const double tow = 339230.0 + static_cast<double>(ep);
        const double b_rx = (ep >= 20) ? 0.002 : 0.0;
        world.make_epoch(tow, rng, 0.3, 0.003, r_obs, b_ep, svs, 0, 0.0, &b_rx);
        if (ep >= 20) for (size_t i = 0; i < r_obs.size(); ++i) r_obs[i].carrier_phase_cyc += static_cast<double>(7 + i * 3);
        sol = solver.process_epoch(tow, r_obs, b_ep, world.base_arp, svs);
        assert(sol.valid && sol.num_common_sv == 7);
        if (ep == 19) assert(sol.status == RtkStatus::FIXED);
        if (ep >= 20) max_u_err = std::max(max_u_err, std::fabs(sol.baseline_enu_m[2] - world.true_enu[2]));
    }
    std::printf("  [+2ms Clock Wrap] max_u_err=%.3f m FIXED ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm\n",
                max_u_err, sol.ratio, (sol.baseline_enu_m[0] - world.true_enu[0]) * 100.0,
                (sol.baseline_enu_m[1] - world.true_enu[1]) * 100.0, (sol.baseline_enu_m[2] - world.true_enu[2]) * 100.0);
    assert(max_u_err < 0.10 && sol.status == RtkStatus::FIXED && sol.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol.baseline_enu_m[i] - world.true_enu[i]) < 0.02);
}

void test_drifting_tcxo() {
    SimWorld w_ref, w_drf; std::mt19937 r_ref(424242U), r_drf(424242U);
    RtkConfig cfg; cfg.code_sigma_m = 0.35; cfg.carrier_sigma_m = 0.004;
    RtkSolver s_ref(cfg), s_drf(cfg);
    std::vector<RtkRoverObs> ro0, ro1; RtcmEpoch be0, be1; std::vector<RtkSatState> sv0, sv1;
    RtkSolution sol0, sol1;
    double max_float_u_diff = 0.0;
    int float_cnt = 0;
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
    std::printf("  [-20.34ppm TCXO] float_cnt=%d max_u_drift=%.4f m FIXED ratio=%.2f | ENU err=(%+.2f, %+.2f, %+.2f) cm\n",
                float_cnt, max_float_u_diff, sol1.ratio, (sol1.baseline_enu_m[0] - w_drf.true_enu[0]) * 100.0,
                (sol1.baseline_enu_m[1] - w_drf.true_enu[1]) * 100.0, (sol1.baseline_enu_m[2] - w_drf.true_enu[2]) * 100.0);
    assert(float_cnt >= 5 && max_float_u_diff < 0.05 && sol1.status == RtkStatus::FIXED && sol1.ratio >= 3.0);
    for (int i = 0; i < 3; ++i) assert(std::fabs(sol1.baseline_enu_m[i] - w_drf.true_enu[i]) < 0.02);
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
    std::printf("[PASS] test_rtk_solver\n");
    return 0;
}
