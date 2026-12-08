#include "EphemerisMath.hpp"
#include "NavEkf.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

constexpr double RX_LAT = 39.9778;
constexpr double RX_LON = -105.1319;
constexpr double RX_ALT = 1626.0;
constexpr double GPS_R  = 26561603.0;

struct SvPos {
    double x;
    double y;
    double z;
};

SvPos make_sv_pos(double az_deg, double el_deg, double rx_x, double rx_y, double rx_z) {
    const double phi = RX_LAT * M_PI / 180.0;
    const double lam = RX_LON * M_PI / 180.0;
    const double az  = az_deg * M_PI / 180.0;
    const double el  = el_deg * M_PI / 180.0;

    const double e_c = std::cos(el) * std::sin(az);
    const double n_c = std::cos(el) * std::cos(az);
    const double u_c = std::sin(el);

    const double sp = std::sin(phi), cp = std::cos(phi);
    const double sl = std::sin(lam), cl = std::cos(lam);

    const double ux = -sl * e_c - sp * cl * n_c + cp * cl * u_c;
    const double uy =  cl * e_c - sp * sl * n_c + cp * sl * u_c;
    const double uz =             cp * n_c      + sp * u_c;

    const double b   = rx_x * ux + rx_y * uy + rx_z * uz;
    const double c   = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - GPS_R * GPS_R;
    const double rng = -b + std::sqrt(b * b - c);
    return {rx_x + rng * ux, rx_y + rng * uy, rx_z + rng * uz};
}

double vec3_dist(double ax, double ay, double az, double bx, double by, double bz) {
    const double dx = ax - bx, dy = ay - by, dz = az - bz;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void assert_covariance_healthy(const NavEkf& ekf) {
    for (int i = 0; i < 8; ++i) {
        assert(std::isfinite(ekf.x[i]));
        assert(std::isfinite(ekf.P[i][i]) && ekf.P[i][i] > 0.0);
        for (int j = i + 1; j < 8; ++j) {
            assert(std::isfinite(ekf.P[i][j]));
            assert(std::fabs(ekf.P[i][j] - ekf.P[j][i]) < 1e-12);
        }
    }
}

void test_init_reset_and_shift() {
    NavEkf ekf;
    assert(!ekf.initialized);
    assert(ekf.last_tow_sec == -1.0);

    // Shifting clock bias before initialization must be a no-op
    ekf.shift_clock_bias_m(500.0);
    assert(ekf.x[3] == 0.0);

    PvtSolution seed{};
    seed.x_ecef = -1280000.0;
    seed.y_ecef = -4730000.0;
    seed.z_ecef =  4075000.0;
    seed.clock_bias_m = 420.5;
    seed.vx_ecef = 3.0;
    seed.vy_ecef = -2.0;
    seed.vz_ecef = 1.5;
    seed.vel_valid = false;
    seed.clock_drift_ppb = 175.0;
    seed.rx_tow_sec = 200000.0;

    ekf.init(seed);
    assert(ekf.initialized);
    assert(ekf.last_tow_sec == 200000.0);
    assert(ekf.x[0] == seed.x_ecef && ekf.x[1] == seed.y_ecef && ekf.x[2] == seed.z_ecef);
    assert(ekf.x[3] == seed.clock_bias_m);
    assert(ekf.x[4] == 0.0 && ekf.x[5] == 0.0 && ekf.x[6] == 0.0);
    const double exp_drift = (175.0 * 1e-9) * PvtSolver::C_MPS;
    assert(std::fabs(ekf.x[7] - exp_drift) < 1e-12);

    const double expected_diag[8] = {25.0, 25.0, 25.0, 100.0, 1.0, 1.0, 1.0, 4.0};
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            const double want = (i == j) ? expected_diag[i] : 0.0;
            assert(std::fabs(ekf.P[i][j] - want) < 1e-12);
        }
    }

    // Re-init with vel_valid = true
    seed.vel_valid = true;
    ekf.init(seed);
    assert(ekf.x[4] == 3.0 && ekf.x[5] == -2.0 && ekf.x[6] == 1.5);

    const double ms_m = 0.001 * PvtSolver::C_MPS;
    ekf.shift_clock_bias_m(-ms_m);
    assert(std::fabs(ekf.x[3] - (seed.clock_bias_m - ms_m)) < 1e-9);

    ekf.reset();
    assert(!ekf.initialized);
    assert(ekf.last_tow_sec == -1.0);
}

void test_constant_velocity_predict_and_clock_handover() {
    NavEkf ekf;
    PvtSolution seed{};
    seed.x_ecef = 1000.0;
    seed.y_ecef = -2000.0;
    seed.z_ecef = 3000.0;
    seed.clock_bias_m = 500.0;
    seed.vx_ecef = 15.0;
    seed.vy_ecef = -8.0;
    seed.vz_ecef = 4.5;
    seed.vel_valid = true;
    seed.clock_drift_ppb = 200.0;
    seed.rx_tow_sec = 100000.0;
    ekf.init(seed);

    const double dt = 0.2;
    const double drift_mps = (200.0 * 1e-9) * PvtSolver::C_MPS;
    ekf.predict(dt, seed.clock_bias_m + drift_mps * dt);

    assert(std::fabs(ekf.x[0] - (1000.0 + 15.0 * dt)) < 1e-12);
    assert(std::fabs(ekf.x[1] - (-2000.0 - 8.0 * dt)) < 1e-12);
    assert(std::fabs(ekf.x[2] - (3000.0 + 4.5 * dt)) < 1e-12);
    assert(std::fabs(ekf.x[3] - (500.0 + drift_mps * dt)) < 1e-12);
    assert(ekf.x[4] == 15.0 && ekf.x[5] == -8.0 && ekf.x[6] == 4.5);

    assert(std::fabs(ekf.P[0][0] - (25.0 + dt * dt * 1.0 + 0.02 * dt)) < 1e-12);
    assert(std::fabs(ekf.P[0][4] - dt * 1.0) < 1e-12);
    assert(std::fabs(ekf.P[4][0] - dt * 1.0) < 1e-12);
    assert(std::fabs(ekf.P[4][4] - (1.0 + 0.005 * dt)) < 1e-12);
    assert(std::fabs(ekf.P[3][3] - (100.0 + dt * dt * 4.0 + 2.0 * dt)) < 1e-12);
    assert(std::fabs(ekf.P[7][7] - (4.0 + 0.05 * dt)) < 1e-12);
    assert_covariance_healthy(ekf);

    // Verify +/-1 ms virtual clock steering handover synchronization inside predict()
    const double ms_m = 0.001 * PvtSolver::C_MPS;
    const double prev_cdt = ekf.x[3];
    ekf.predict(dt, prev_cdt + drift_mps * dt + ms_m);
    assert(std::fabs(ekf.x[3] - (prev_cdt + drift_mps * dt + ms_m)) < 1e-6);

    const double prev_cdt2 = ekf.x[3];
    ekf.predict(dt, prev_cdt2 + drift_mps * dt - ms_m);
    assert(std::fabs(ekf.x[3] - (prev_cdt2 + drift_mps * dt - ms_m)) < 1e-6);
}

void run_epoch_updates(NavEkf& ekf, const SvPos svs[6],
                       double tx, double ty, double tz,
                       double cdt_true, double cdt_dot_true,
                       double fault_sv0_m, bool check_vel_decouple) {
    for (int i = 0; i < 6; ++i) {
        const double dx_e = svs[i].x - ekf.x[0];
        const double dy_e = svs[i].y - ekf.x[1];
        const double dz_e = svs[i].z - ekf.x[2];
        const double rho_hat = std::sqrt(dx_e * dx_e + dy_e * dy_e + dz_e * dz_e);
        const double ux = dx_e / rho_hat, uy = dy_e / rho_hat, uz = dz_e / rho_hat;

        const double rho_true = vec3_dist(svs[i].x, svs[i].y, svs[i].z, tx, ty, tz);
        const double pr_meas = rho_true + cdt_true + ((i == 0) ? fault_sv0_m : 0.0);
        const double h_pr[8] = {-ux, -uy, -uz, 1.0, 0.0, 0.0, 0.0, 0.0};
        const double res_pr = pr_meas - (rho_hat + ekf.x[3]);

        double v_before[4] = {ekf.x[4], ekf.x[5], ekf.x[6], ekf.x[7]};
        ekf.scalar_update(h_pr, res_pr, 4.0);
        if (check_vel_decouple) {
            for (int k = 0; k < 4; ++k) assert(ekf.x[4 + k] == v_before[k]);
        }

        // Static receiver (v_true = 0): range-rate observation equals clock drift
        const double h_rr[8] = {0.0, 0.0, 0.0, 0.0, -ux, -uy, -uz, 1.0};
        const double pred_rr = -ux * ekf.x[4] - uy * ekf.x[5] - uz * ekf.x[6] + ekf.x[7];
        const double res_rr = cdt_dot_true - pred_rr;
        ekf.scalar_update(h_rr, res_rr, 0.05);
    }
}

void test_convergence_and_500m_step_gating(double tx, double ty, double tz) {
    const SvPos svs[6] = {
        make_sv_pos(  0.0, 45.0, tx, ty, tz),
        make_sv_pos( 60.0, 55.0, tx, ty, tz),
        make_sv_pos(120.0, 35.0, tx, ty, tz),
        make_sv_pos(180.0, 65.0, tx, ty, tz),
        make_sv_pos(240.0, 40.0, tx, ty, tz),
        make_sv_pos(300.0, 50.0, tx, ty, tz),
    };

    double cdt_true = 1200.0;
    const double cdt_dot_true = (125.0 * 1e-9) * PvtSolver::C_MPS;
    const double dt = 0.2;

    PvtSolution seed{};
    seed.x_ecef = tx + 3.2;
    seed.y_ecef = ty - 3.8;
    seed.z_ecef = tz + 2.4;
    seed.clock_bias_m = cdt_true + 5.5;
    seed.vx_ecef = 0.6;
    seed.vy_ecef = -0.5;
    seed.vz_ecef = 0.4;
    seed.vel_valid = true;
    seed.clock_drift_ppb = 132.0;
    seed.rx_tow_sec = 200000.0;

    NavEkf ekf;
    ekf.init(seed);
    assert(vec3_dist(ekf.x[0], ekf.x[1], ekf.x[2], tx, ty, tz) > 5.0);

    for (int ep = 0; ep < 60; ++ep) {
        cdt_true += cdt_dot_true * dt;
        ekf.predict(dt, cdt_true);
        run_epoch_updates(ekf, svs, tx, ty, tz, cdt_true, cdt_dot_true, 0.0, ep == 0);
    }

    const double pos_err = vec3_dist(ekf.x[0], ekf.x[1], ekf.x[2], tx, ty, tz);
    const double vel_err = vec3_dist(ekf.x[4], ekf.x[5], ekf.x[6], 0.0, 0.0, 0.0);
    assert(pos_err < 0.5);
    assert(std::fabs(ekf.x[3] - cdt_true) < 0.5);
    assert(vel_err < 0.05);
    assert(std::fabs(ekf.x[7] - cdt_dot_true) < 0.05);
    assert(ekf.P[0][0] < 2.0 && ekf.P[1][1] < 2.0 && ekf.P[2][2] < 2.0);
    assert_covariance_healthy(ekf);

    // Zero-S guard must return cleanly without modifying state
    double x_snap[8];
    double P_snap[8][8];
    std::memcpy(x_snap, ekf.x, sizeof(x_snap));
    std::memcpy(P_snap, ekf.P, sizeof(P_snap));
    const double h_zero[8] = {0.0};
    ekf.scalar_update(h_zero, 10.0, 0.0);
    assert(std::memcmp(x_snap, ekf.x, sizeof(x_snap)) == 0);
    assert(std::memcmp(P_snap, ekf.P, sizeof(P_snap)) == 0);

    // Direct +/-500 m single-epoch pseudorange step must be rejected without touching state
    const double dx = svs[0].x - ekf.x[0];
    const double dy = svs[0].y - ekf.x[1];
    const double dz = svs[0].z - ekf.x[2];
    const double r0 = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double h_step[8] = {-dx / r0, -dy / r0, -dz / r0, 1.0, 0.0, 0.0, 0.0, 0.0};
    ekf.scalar_update(h_step, +500.0, 4.0);
    assert(std::memcmp(x_snap, ekf.x, sizeof(x_snap)) == 0);
    assert(std::memcmp(P_snap, ekf.P, sizeof(P_snap)) == 0);
    ekf.scalar_update(h_step, -500.0, 4.0);
    assert(std::memcmp(x_snap, ekf.x, sizeof(x_snap)) == 0);
    assert(std::memcmp(P_snap, ekf.P, sizeof(P_snap)) == 0);

    // Full epoch with +500 m fault on SV 0 and 5 clean SVs must not corrupt state
    cdt_true += cdt_dot_true * dt;
    ekf.predict(dt, cdt_true);
    run_epoch_updates(ekf, svs, tx, ty, tz, cdt_true, cdt_dot_true, +500.0, false);
    assert(vec3_dist(ekf.x[0], ekf.x[1], ekf.x[2], tx, ty, tz) < 0.5);
    assert(std::fabs(ekf.x[3] - cdt_true) < 0.5);
    assert(vec3_dist(ekf.x[4], ekf.x[5], ekf.x[6], 0.0, 0.0, 0.0) < 0.05);
    assert_covariance_healthy(ekf);
}

} // namespace

int main() {
    double tx = 0.0, ty = 0.0, tz = 0.0;
    EphemerisMath::lla_to_ecef(RX_LAT, RX_LON, RX_ALT, tx, ty, tz);

    test_init_reset_and_shift();
    test_constant_velocity_predict_and_clock_handover();
    test_convergence_and_500m_step_gating(tx, ty, tz);

    std::printf("[PASS] test_nav_ekf\n");
    return 0;
}
