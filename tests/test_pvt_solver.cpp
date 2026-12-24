#include "EphemerisMath.hpp"
#include "ObsPreprocessor.hpp"
#include "PvtSolver.hpp"
#include "WaasCorrections.hpp"
#include "l1ifutil.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

constexpr double RX_LAT = 39.9778;
constexpr double RX_LON = -105.1319;
constexpr double RX_ALT = 1626.0;
constexpr double GPS_R  = 26561603.0;
constexpr double GEO_R  = 42164000.0;
constexpr double L1_LAMBDA = PvtSolver::C_MPS / 1575420000.0;

double sagnac_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    const double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    const double th = EphemerisMath::OMEGA_E_DOT *
                      (std::sqrt(dx * dx + dy * dy + dz * dz) / EphemerisMath::C_MPS);
    const double xr = sx * std::cos(th) + sy * std::sin(th);
    const double yr = -sx * std::sin(th) + sy * std::cos(th);
    return std::sqrt((xr - rx) * (xr - rx) + (yr - ry) * (yr - ry) + (sz - rz) * (sz - rz));
}

double vec3_dist(double ax, double ay, double az, double bx, double by, double bz) {
    const double dx = ax - bx, dy = ay - by, dz = az - bz;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

Ephemeris make_sv_eph(int prn, double az_deg, double el_deg,
                      double rx_x, double rx_y, double rx_z, uint32_t toe_sec) {
    const double phi = RX_LAT * M_PI / 180.0, lam = RX_LON * M_PI / 180.0;
    const double az  = az_deg * M_PI / 180.0, el  = el_deg * M_PI / 180.0;
    const double e_c = std::cos(el) * std::sin(az), n_c = std::cos(el) * std::cos(az), u_c = std::sin(el);
    const double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);

    const double ux = -sl * e_c - sp * cl * n_c + cp * cl * u_c;
    const double uy =  cl * e_c - sp * sl * n_c + cp * sl * u_c;
    const double uz =             cp * n_c      + sp * u_c;

    const double b   = rx_x * ux + rx_y * uy + rx_z * uz;
    const double c   = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - GPS_R * GPS_R;
    const double rng = -b + std::sqrt(b * b - c);
    const double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    Ephemeris e{};
    e.prn = prn; e.isValid = true; e.isVerified = true; e.weekNumber = 2400;
    e.toc = toe_sec; e.toe = toe_sec; e.sqrta = std::sqrt(GPS_R); e.i0 = M_PI * 0.5;
    e.m0 = std::asin(std::clamp(pz / GPS_R, -1.0, 1.0));
    e.omega0 = std::atan2(py, px) + EphemerisMath::OMEGA_E_DOT * static_cast<double>(e.toe);
    return e;
}

SatObservation synth_obs(const Ephemeris& e, double t_rx_true,
                         double rx_x, double rx_y, double rx_z,
                         double rx_clk_drift_mps, double pr_fault_m, bool include_atmos) {
    double t_tx = t_rx_true - 0.070;
    double sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0;
    for (int k = 0; k < 6; ++k) {
        EphemerisMath::compute_sat_pos_clock(e, t_tx, sx, sy, sz, clk);
        const double rho = sagnac_range(sx, sy, sz, rx_x, rx_y, rx_z);
        const double atm = include_atmos
            ? EphemerisMath::compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx)
            : 0.0;
        t_tx = t_rx_true - (rho + atm) / EphemerisMath::C_MPS + clk;
    }

    const double t_tx_obs = t_tx - (pr_fault_m / EphemerisMath::C_MPS);
    double xm = 0.0, ym = 0.0, zm = 0.0, cm = 0.0;
    double xp = 0.0, yp = 0.0, zp = 0.0, cp = 0.0;
    EphemerisMath::compute_sat_pos_clock(e, t_tx_obs, sx, sy, sz, clk);
    EphemerisMath::compute_sat_pos_clock(e, t_tx_obs - 0.05, xm, ym, zm, cm);
    EphemerisMath::compute_sat_pos_clock(e, t_tx_obs + 0.05, xp, yp, zp, cp);

    const double vx_sv = (xp - xm) * 10.0, vy_sv = (yp - ym) * 10.0, vz_sv = (zp - zm) * 10.0;
    const double sv_clk_dot_mps = ((cp - cm) * 10.0) * PvtSolver::C_MPS;

    const double dx0 = sx - rx_x, dy0 = sy - rx_y, dz0 = sz - rx_z;
    const double r0 = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
    const double th = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
    const double cth = std::cos(th), sth = std::sin(th);

    const double xr = sx * cth + sy * sth, yr = -sx * sth + sy * cth;
    const double vxr = vx_sv * cth + vy_sv * sth, vyr = -vx_sv * sth + vy_sv * cth;
    const double dx = xr - rx_x, dy = yr - rx_y, dz = sz - rx_z;
    const double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double sv_los_vel = (dx * vxr + dy * vyr + dz * vz_sv) / rho;
    const double pr_rate_meas = sv_los_vel - sv_clk_dot_mps + rx_clk_drift_mps;

    SatObservation so{};
    so.prn = e.prn; so.tx_time_sec = t_tx_obs; so.doppler_hz = -pr_rate_meas / L1_LAMBDA;
    so.cn0_dbhz = 46.0; so.lock_time_ms = 60000U; so.adr_valid = true; so.eph = e;
    return so;
}

std::vector<Ephemeris> make_constellation6(double rx_x, double rx_y, double rx_z, uint32_t toe) {
    return {
        make_sv_eph(1,   0.0, 45.0, rx_x, rx_y, rx_z, toe),
        make_sv_eph(2,  60.0, 55.0, rx_x, rx_y, rx_z, toe),
        make_sv_eph(3, 120.0, 35.0, rx_x, rx_y, rx_z, toe),
        make_sv_eph(4, 180.0, 65.0, rx_x, rx_y, rx_z, toe),
        make_sv_eph(5, 240.0, 40.0, rx_x, rx_y, rx_z, toe),
        make_sv_eph(6, 300.0, 50.0, rx_x, rx_y, rx_z, toe),
    };
}

bool contains_prn(const std::vector<int>& prns, int prn) {
    return std::find(prns.begin(), prns.end(), prn) != prns.end();
}

void test_wls_cold_and_offset_convergence(double rx_x, double rx_y, double rx_z) {
    constexpr double T0 = 200000.0;
    const auto ephs = make_constellation6(rx_x, rx_y, rx_z, static_cast<uint32_t>(T0));
    const double drift_mps = (150.0 * 1e-9) * PvtSolver::C_MPS;

    // 1. Cold WLS from ~15 km offset initial guess (no EKF, valid=false, rx_tow_sec=0)
    PvtSolver::reset_ekf();
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
    PvtSolution cold_guess{};
    EphemerisMath::lla_to_ecef(RX_LAT + 0.10, RX_LON - 0.12, RX_ALT + 50.0,
                               cold_guess.x_ecef, cold_guess.y_ecef, cold_guess.z_ecef);
    assert(vec3_dist(cold_guess.x_ecef, cold_guess.y_ecef, cold_guess.z_ecef, rx_x, rx_y, rx_z) > 10000.0);
    std::vector<SatObservation> cold_obs;
    for (const auto& e : ephs) cold_obs.push_back(synth_obs(e, T0, rx_x, rx_y, rx_z, drift_mps, 0.0, true));
    PvtSolution cold_sol = PvtSolver::solve(cold_obs, cold_guess);
    assert(cold_sol.valid && cold_sol.vel_valid && !cold_sol.provisional);
    assert(cold_sol.num_sats == 6 && cold_sol.pdop < 4.0);
    assert(vec3_dist(cold_sol.x_ecef, cold_sol.y_ecef, cold_sol.z_ecef, rx_x, rx_y, rx_z) < 0.05);

    // 2. Opposite-quadrant ~18 km offset initial guess -> converges to < 0.05 m
    PvtSolver::reset_ekf();
    PvtSolution offset_guess{};
    EphemerisMath::lla_to_ecef(RX_LAT - 0.12, RX_LON + 0.14, RX_ALT - 50.0,
                               offset_guess.x_ecef, offset_guess.y_ecef, offset_guess.z_ecef);
    assert(vec3_dist(offset_guess.x_ecef, offset_guess.y_ecef, offset_guess.z_ecef, rx_x, rx_y, rx_z) > 15000.0);
    PvtSolution off_sol = PvtSolver::solve(cold_obs, offset_guess);
    assert(off_sol.valid && off_sol.vel_valid && off_sol.num_sats == 6);
    assert(vec3_dist(off_sol.x_ecef, off_sol.y_ecef, off_sol.z_ecef, rx_x, rx_y, rx_z) < 0.05);
}

void test_raim_fde_and_min_gps_guard(double rx_x, double rx_y, double rx_z) {
    constexpr double T0 = 200000.0;
    const auto ephs = make_constellation6(rx_x, rx_y, rx_z, static_cast<uint32_t>(T0));
    const double drift_mps = (100.0 * 1e-9) * PvtSolver::C_MPS;

    // 1. 6-GPS WLS post-fit RAIM FDE recursion excludes single-SV 120 m fault on PRN 6
    PvtSolver::reset_ekf();
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
    PvtSolution guess{};
    guess.x_ecef = rx_x + 20.0; guess.y_ecef = rx_y - 15.0; guess.z_ecef = rx_z + 10.0;
    std::vector<SatObservation> obs_fde;
    for (const auto& e : ephs) obs_fde.push_back(synth_obs(e, T0, rx_x, rx_y, rx_z, drift_mps, (e.prn == 6) ? 120.0 : 0.0, true));
    PvtSolution fde_sol = PvtSolver::solve(obs_fde, guess);
    assert(fde_sol.valid);
    assert(fde_sol.used_prns.size() == 5 && !contains_prn(fde_sol.used_prns, 6));
    assert(vec3_dist(fde_sol.x_ecef, fde_sol.y_ecef, fde_sol.z_ecef, rx_x, rx_y, rx_z) < 0.05);

    // 2. 6-GPS multi-epoch ramp fault (0 -> 120 m on PRN 6) with live EKF
    PvtSolver::reset_ekf();
    PvtSolution prev = guess;
    for (int step = 0; step <= 6; ++step) {
        const double t_ep = T0 + step * 0.2;
        const double fault_m = static_cast<double>(step) * 20.0;
        std::vector<SatObservation> obs6;
        for (const auto& e : ephs) obs6.push_back(synth_obs(e, t_ep, rx_x, rx_y, rx_z, drift_mps, (e.prn == 6) ? fault_m : 0.0, true));
        PvtSolution sol = PvtSolver::solve(obs6, prev);
        assert(sol.valid && vec3_dist(sol.x_ecef, sol.y_ecef, sol.z_ecef, rx_x, rx_y, rx_z) < 0.5);
        if (fault_m >= 120.0) assert(sol.used_prns.size() == 5 && !contains_prn(sol.used_prns, 6));
        prev = sol;
    }

    // 3. < 4 GPS SV protection: refuse 3-GPS-SV geometry (alone and with 1 WAAS GEO)
    PvtSolver::reset_ekf();
    std::vector<SatObservation> obs3 = {obs_fde[0], obs_fde[1], obs_fde[2]};
    PvtSolution sol3 = PvtSolver::solve(obs3, PvtSolution{});
    assert(!sol3.valid);

    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
    SatObservation geo{};
    const double lon = -107.0 * M_PI / 180.0;
    geo.prn = 135; geo.is_sbas = true; geo.cn0_dbhz = 42.0; geo.adr_valid = true;
    geo.waas_eph.isValid = true;
    geo.waas_eph.toa = static_cast<uint32_t>(std::fmod(T0 - 30.0, 86400.0));
    geo.waas_eph.x = GEO_R * std::cos(lon);
    geo.waas_eph.y = GEO_R * std::sin(lon);
    const double rho_g = sagnac_range(geo.waas_eph.x, geo.waas_eph.y, 0.0, rx_x, rx_y, rx_z);
    geo.tx_time_sec = T0 - rho_g / PvtSolver::C_MPS;
    geo.sub_ms = std::ceil(geo.tx_time_sec * 1000.0) - (geo.tx_time_sec * 1000.0);
    obs3.push_back(geo);
    PvtSolution sol3_geo = PvtSolver::solve(obs3, PvtSolution{});
    assert(!sol3_geo.valid);
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
}

void run_clock_rollover_direction(double rx_x, double rx_y, double rx_z, double drift_ppb) {
    constexpr double T0 = 200000.0;
    const auto ephs = make_constellation6(rx_x, rx_y, rx_z, static_cast<uint32_t>(T0));
    const double dt_hw = 1000.0 * L1IF_HW_EPOCH_SEC;
    const double drift_s_per_s = drift_ppb * 1e-9;
    const double drift_mps = drift_s_per_s * PvtSolver::C_MPS;

    PvtSolver::reset_ekf();
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);

    double t_rx_true = T0;
    PvtSolution prev{};
    prev.x_ecef = rx_x + 20.0; prev.y_ecef = rx_y - 15.0; prev.z_ecef = rx_z + 10.0;
    bool saw_rollover = false;
    double prev_bias_ms = 0.0;
    for (int ep = 0; ep < 145; ++ep) {
        std::vector<SatObservation> obs;
        for (const auto& e : ephs) obs.push_back(synth_obs(e, t_rx_true, rx_x, rx_y, rx_z, drift_mps, 0.0, true));
        PvtSolution sol = PvtSolver::solve(obs, prev);
        assert(sol.valid);
        const double err_m = vec3_dist(sol.x_ecef, sol.y_ecef, sol.z_ecef, rx_x, rx_y, rx_z);
        assert(err_m < 0.5);

        const double cur_bias_ms = (sol.clock_bias_m / PvtSolver::C_MPS) * 1000.0;
        if (ep > 1) {
            const double step_pos = vec3_dist(sol.x_ecef, sol.y_ecef, sol.z_ecef,
                                              prev.x_ecef, prev.y_ecef, prev.z_ecef);
            assert(step_pos < 0.25);
            const double d_bias = cur_bias_ms - prev_bias_ms;
            if (drift_ppb > 0.0 && d_bias < -0.8) {
                saw_rollover = true;
                assert(std::fabs(d_bias + 1.0) < 0.05);
            } else if (drift_ppb < 0.0 && d_bias > 0.8) {
                saw_rollover = true;
                assert(std::fabs(d_bias - 1.0) < 0.05);
            }
            assert(sol.rx_tow_sec > prev.rx_tow_sec);
        }
        prev_bias_ms = cur_bias_ms;
        prev = sol;
        t_rx_true += dt_hw - (drift_s_per_s * dt_hw);
    }
    assert(saw_rollover);
}

void test_ekf_reseed_after_60s_gap(double rx_x, double rx_y, double rx_z) {
    constexpr double T0 = 200000.0;
    const auto ephs = make_constellation6(rx_x, rx_y, rx_z, static_cast<uint32_t>(T0));
    const double drift_mps = (100.0 * 1e-9) * PvtSolver::C_MPS;
    PvtSolver::reset_ekf();
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
    PvtSolution guess{};
    guess.x_ecef = rx_x + 15.0; guess.y_ecef = rx_y - 10.0; guess.z_ecef = rx_z + 5.0;
    std::vector<SatObservation> obs6;
    for (const auto& e : ephs) obs6.push_back(synth_obs(e, T0, rx_x, rx_y, rx_z, drift_mps, 0.0, true));
    PvtSolution seed_fix = PvtSolver::solve(obs6, guess);
    assert(seed_fix.valid && seed_fix.pdop < 4.0);

    const double t_gap = T0 + 75.0;
    auto make_obs4 = [&](double t, double f0) {
        return std::vector<SatObservation>{
            synth_obs(ephs[0], t, rx_x, rx_y, rx_z, drift_mps, f0, true),
            synth_obs(ephs[2], t, rx_x, rx_y, rx_z, drift_mps, 0.0, true),
            synth_obs(ephs[3], t, rx_x, rx_y, rx_z, drift_mps, 0.0, true),
            synth_obs(ephs[4], t, rx_x, rx_y, rx_z, drift_mps, 0.0, true),
        };
    };
    assert(!PvtSolver::solve(make_obs4(t_gap, +200.0), seed_fix).valid);
    assert(!PvtSolver::solve(make_obs4(t_gap + 0.1, 0.0), seed_fix).valid);
    std::vector<SatObservation> obs5;
    for (size_t i = 0; i < 5; ++i) obs5.push_back(synth_obs(ephs[i], t_gap + 0.2, rx_x, rx_y, rx_z, drift_mps, 0.0, true));
    PvtSolution reseed = PvtSolver::solve(obs5, seed_fix);
    assert(reseed.valid && reseed.vel_valid && reseed.num_sats == 5 && reseed.pdop < 6.0);
    assert(vec3_dist(reseed.x_ecef, reseed.y_ecef, reseed.z_ecef, rx_x, rx_y, rx_z) < 0.5);
    PvtSolution live4 = PvtSolver::solve(make_obs4(t_gap + 0.4, 0.0), reseed);
    assert(live4.valid && live4.num_sats == 4 && vec3_dist(live4.x_ecef, live4.y_ecef, live4.z_ecef, rx_x, rx_y, rx_z) < 0.5);
}

} // namespace

int main() {
    ConstellationManager::getInstance().commitIono(IonoParams{});
    WaasCorrections::instance().reset();
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    EphemerisMath::lla_to_ecef(RX_LAT, RX_LON, RX_ALT, rx_x, rx_y, rx_z);
    test_wls_cold_and_offset_convergence(rx_x, rx_y, rx_z);
    test_raim_fde_and_min_gps_guard(rx_x, rx_y, rx_z);
    run_clock_rollover_direction(rx_x, rx_y, rx_z, +4000.0);
    run_clock_rollover_direction(rx_x, rx_y, rx_z, -4000.0);
    test_ekf_reseed_after_60s_gap(rx_x, rx_y, rx_z);
    std::printf("[PASS] test_pvt_solver\n");
    return 0;
}
