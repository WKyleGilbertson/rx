#include "ephemeris_math_c.h"
#include "nav_ekf_c.h"
#include "velocity_solver_c.h"
#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

l1if_c_ephem_t make_gps_ephem(double omega0, double m0, double i0 = 0.96) {
    l1if_c_ephem_t e{};
    e.toc = 200000U;
    e.toe = 200000U;
    e.sqrta = 5153.625;
    e.ecc = 0.005;
    e.i0 = i0;
    e.omega0 = omega0;
    e.omega = 0.5;
    e.m0 = m0;
    e.af1 = 2.0e-12;
    return e;
}

l1if_c_waas_ephem_t make_sbas_ephem(double x, double y, double z) {
    l1if_c_waas_ephem_t w{};
    w.toa = 27200U;
    w.x = x;
    w.y = y;
    w.z = z;
    w.vx = 1.2;
    w.vy = -0.8;
    w.vz = 0.5;
    w.af1 = 1.0e-12;
    return w;
}

double expected_doppler_hz(const l1if_c_vel_obs_t& o, double xu, double yu, double zu,
                           double vx_u, double vy_u, double vz_u, double drift_ppb) {
    double xm = 0, ym = 0, zm = 0, cm = 0, xp = 0, yp = 0, zp = 0, cp = 0;
    if (!o.is_sbas) {
        l1if_c_compute_sat_pos_clock(o.eph, o.tx_time_sec - 0.05, &xm, &ym, &zm, &cm);
        l1if_c_compute_sat_pos_clock(o.eph, o.tx_time_sec + 0.05, &xp, &yp, &zp, &cp);
    } else {
        l1if_c_compute_waas_pos_clock(o.waas_eph, o.tx_time_sec - 0.05, &xm, &ym, &zm, &cm);
        l1if_c_compute_waas_pos_clock(o.waas_eph, o.tx_time_sec + 0.05, &xp, &yp, &zp, &cp);
    }
    const double vx_sv = (xp - xm) * 10.0, vy_sv = (yp - ym) * 10.0, vz_sv = (zp - zm) * 10.0;
    const double clk_sv = (cp - cm) * 10.0 * L1IF_C_MPS;
    const double dx0 = o.sv_x - xu, dy0 = o.sv_y - yu, dz0 = o.sv_z - zu;
    const double r0 = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
    const double th = L1IF_OMEGA_E_DOT * (r0 / L1IF_C_MPS);
    const double ct = std::cos(th), st = std::sin(th);
    const double xr = o.sv_x * ct + o.sv_y * st, yr = -o.sv_x * st + o.sv_y * ct;
    const double vxr = vx_sv * ct + vy_sv * st, vyr = -vx_sv * st + vy_sv * ct;
    const double dx = xr - xu, dy = yr - yu, dz = o.sv_z - zu;
    const double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double ux = dx / rho, uy = dy / rho, uz = dz / rho;
    const double los_sv = ux * vxr + uy * vyr + uz * vz_sv;
    const double cdt_u = (drift_ppb * 1e-9) * L1IF_C_MPS;
    const double z_val = -ux * vx_u - uy * vy_u - uz * vz_u + cdt_u;
    const double pr_rate = z_val + los_sv - clk_sv;
    return -pr_rate / L1IF_L1_WAVELENGTH_M;
}

void test_wls_guards_and_edge_cases() {
    double xu = 0.0, yu = 0.0, zu = 0.0;
    l1if_c_lla_to_ecef(40.0, -105.0, 1600.0, &xu, &yu, &zu);

    l1if_c_ephem_t ephs[4] = {
        make_gps_ephem(-2.0, 0.4), make_gps_ephem(-1.1, 1.3),
        make_gps_ephem(-0.2, 2.2), make_gps_ephem(0.9, 0.9)
    };
    l1if_c_waas_ephem_t weph = make_sbas_ephem(-1.5e7, -3.9e7, 1.0e5);
    const double t0 = 200000.0;
    const double vx_true = 12.0, vy_true = -8.0, vz_true = 3.0, drift_true = 150.0;

    l1if_c_vel_obs_t obs[6]{};
    for (int i = 0; i < 4; ++i) {
        double clk = 0.0;
        obs[i].is_sbas = false;
        obs[i].tx_time_sec = t0;
        obs[i].eph = &ephs[i];
        obs[i].w_sat = 1.0;
        l1if_c_compute_sat_pos_clock(&ephs[i], t0, &obs[i].sv_x, &obs[i].sv_y, &obs[i].sv_z, &clk);
        obs[i].doppler_hz = expected_doppler_hz(obs[i], xu, yu, zu, vx_true, vy_true, vz_true, drift_true);
    }
    obs[4].is_sbas = true;
    obs[4].tx_time_sec = t0;
    obs[4].waas_eph = &weph;
    obs[4].w_sat = 0.5;
    double wclk = 0.0;
    l1if_c_compute_waas_pos_clock(&weph, t0, &obs[4].sv_x, &obs[4].sv_y, &obs[4].sv_z, &wclk);
    obs[4].doppler_hz = expected_doppler_hz(obs[4], xu, yu, zu, vx_true, vy_true, vz_true, drift_true);

    double z[6]{}, hx[6]{}, hy[6]{}, hz[6]{};
    l1if_c_vel_wls_out_t out{};

    // NULL and n == 0 guards
    l1if_c_vel_solve_wls(obs, 4U, xu, yu, zu, z, hx, hy, hz, nullptr);
    l1if_c_vel_solve_wls(nullptr, 4U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(!out.vel_valid);
    l1if_c_vel_solve_wls(obs, 0U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(!out.vel_valid);
    l1if_c_vel_solve_wls(obs, 4U, xu, yu, zu, nullptr, hx, hy, hz, &out);
    l1if_c_vel_solve_wls(obs, 4U, xu, yu, zu, z, nullptr, hy, hz, &out);
    l1if_c_vel_solve_wls(obs, 4U, xu, yu, zu, z, hx, nullptr, hz, &out);
    l1if_c_vel_solve_wls(obs, 4U, xu, yu, zu, z, hx, hy, nullptr, &out);

    // Singular system (< 4 sats => l1if_c_solve_4x4 returns false)
    l1if_c_vel_solve_wls(obs, 2U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(!out.vel_valid && out.gps_vel_sats == 2);

    // 4 GPS + 1 SBAS: SBAS skipped when gps_vel_sats >= 4; solution accurate
    l1if_c_vel_solve_wls(obs, 5U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(out.vel_valid && out.gps_vel_sats == 4);
    assert(std::fabs(out.vx_ecef - vx_true) < 1e-3);
    assert(std::fabs(out.vy_ecef - vy_true) < 1e-3);
    assert(std::fabs(out.vz_ecef - vz_true) < 1e-3);
    assert(std::fabs(out.clock_drift_ppb - drift_true) < 1e-2);

    // 3 GPS + 1 valid SBAS: gps_vel_sats == 3 < 4 => uses SBAS in WLS
    l1if_c_vel_obs_t mixed[5]{};
    mixed[0] = obs[0];
    mixed[1] = obs[1];
    mixed[2] = obs[2];
    mixed[3] = obs[4]; // valid SBAS
    l1if_c_vel_solve_wls(mixed, 4U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(out.vel_valid && out.gps_vel_sats == 3);
    assert(std::fabs(out.vx_ecef - vx_true) < 1e-2);

    // Also exercise !obs[i].waas_eph skip when gps_vel_sats < 4
    mixed[4].is_sbas = true;
    mixed[4].waas_eph = nullptr;
    l1if_c_vel_solve_wls(mixed, 5U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(out.gps_vel_sats == 3);

    // Exercise !obs[i].eph and rho < 1.0 continue guards
    l1if_c_vel_obs_t guard_obs[6]{};
    for (int i = 0; i < 4; ++i) guard_obs[i] = obs[i];
    guard_obs[4] = obs[0];
    guard_obs[4].eph = nullptr;
    guard_obs[5] = obs[0];
    guard_obs[5].sv_x = 0.0; guard_obs[5].sv_y = 0.0; guard_obs[5].sv_z = 0.0;
    l1if_c_vel_solve_wls(guard_obs, 6U, 0.0, 0.0, 0.0, z, hx, hy, hz, &out);

    // Residual rejection (max_vel_res_mps >= 1.5)
    l1if_c_vel_obs_t bad_res[5]{};
    for (int i = 0; i < 4; ++i) bad_res[i] = obs[i];
    bad_res[4] = obs[0];
    bad_res[4].doppler_hz += 200.0; // ~38 m/s residual on duplicate geometry
    l1if_c_vel_solve_wls(bad_res, 5U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(!out.vel_valid);

    // Low residual (< 1.5 m/s) but excessive clock drift (|drift_ppb| >= 5000 ppb)
    l1if_c_vel_obs_t bad_drift[4]{};
    for (int i = 0; i < 4; ++i) {
        bad_drift[i] = obs[i];
        bad_drift[i].doppler_hz = expected_doppler_hz(obs[i], xu, yu, zu, vx_true, vy_true, vz_true, 8000.0);
    }
    l1if_c_vel_solve_wls(bad_drift, 4U, xu, yu, zu, z, hx, hy, hz, &out);
    assert(!out.vel_valid);
}

void test_ekf_range_rate_updates_and_enu() {
    l1if_c_nav_ekf_t ekf{};
    l1if_c_ekf_seed_t seed{};
    seed.x_ecef = -1280000.0; seed.y_ecef = -4730000.0; seed.z_ecef = 4070000.0;
    seed.vel_valid = true;
    seed.rx_tow_sec = 200000.0;
    l1if_c_nav_ekf_init(&ekf, &seed);

    l1if_c_vel_obs_t obs[6]{};
    double z[6]  = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
    double hx[6] = {0.0, 0.0, 0.0, 0.6, 0.5, 0.4};
    double hy[6] = {0.0, 0.5, 0.0, 0.0, 0.5, 0.4};
    double hz[6] = {0.0, 0.0, 0.8, 0.8, 0.7, 0.8};
    // idx 0: zero LOS (skipped); idx 1: hx==0, hy!=0; idx 2: hx==0, hy==0, hz!=0;
    // idx 3: w_sat <= 1e-12; idx 4: SBAS skipped; idx 5: normal high weight (0.05/w < 0.04)
    obs[0].w_sat = 1.0;
    obs[1].w_sat = 0.5;
    obs[2].w_sat = 0.5;
    obs[3].w_sat = 0.0;
    obs[4].is_sbas = true;
    obs[4].w_sat = 1.0;
    obs[5].w_sat = 10.0;

    // NULL and gps_vel_sats < 4 guards
    l1if_c_vel_update_ekf_range_rates(nullptr, 6U, 4, z, hx, hy, hz, &ekf);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, nullptr, hx, hy, hz, &ekf);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, z, nullptr, hy, hz, &ekf);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, z, hx, nullptr, hz, &ekf);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, z, hx, hy, nullptr, &ekf);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, z, hx, hy, hz, nullptr);
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 3, z, hx, hy, hz, &ekf);
    assert(ekf.x[4] == 0.0 && ekf.x[5] == 0.0 && ekf.x[6] == 0.0);

    // Valid range-rate EKF update
    l1if_c_vel_update_ekf_range_rates(obs, 6U, 4, z, hx, hy, hz, &ekf);
    assert(ekf.x[4] != 0.0 || ekf.x[5] != 0.0 || ekf.x[6] != 0.0);

    // ENU + heading: positive heading (NE) and wrapped negative heading (NW -> ~315 deg), plus NULL outputs
    double ve = 0, vn = 0, vu = 0, spd = 0, hdg = 0;
    l1if_c_vel_compute_enu(0.0, 0.0, 0.0, 10.0, 10.0, &ve, &vn, &vu, &spd, &hdg);
    assert(std::fabs(ve - 10.0) < 1e-9 && std::fabs(vn - 10.0) < 1e-9 && std::fabs(hdg - 45.0) < 1e-9);
    l1if_c_vel_compute_enu(0.0, 0.0, 0.0, -10.0, 10.0, &ve, &vn, &vu, &spd, &hdg);
    assert(std::fabs(hdg - 315.0) < 1e-9 && std::fabs(spd - std::sqrt(200.0)) < 1e-9);
    l1if_c_vel_compute_enu(0.0, 0.0, 1.0, 2.0, 3.0, nullptr, nullptr, nullptr, nullptr, nullptr);
}

} // namespace

int main() {
    test_wls_guards_and_edge_cases();
    test_ekf_range_rate_updates_and_enu();

    std::printf("[PASS] test_velocity_solver\n");
    return 0;
}
