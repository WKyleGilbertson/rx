#include "PvtSolver.hpp"
#include "pvt_solver_c.h"
#include "EphemerisMath.hpp"
#include "NavEkf.hpp"
#include "ObsPreprocessor.hpp"
#include "VelocitySolver.hpp"
#include "WaasIntegrity.hpp"

namespace {
static NavEkf g_ekf;
static double g_last_nom_tow = -1.0;
static double g_last_clk_bias_m = 0.0;
} // namespace

void PvtSolver::reset_ekf() {
    g_ekf.reset();
    g_last_nom_tow = -1.0;
    g_last_clk_bias_m = 0.0;
}

PvtSolution PvtSolver::solve(const std::vector<SatObservation>& obs, const PvtSolution& last_fix) {
    PvtSolution sol;
    sol.num_sats = (int)obs.size();
    if (obs.size() < 4) return sol;

    PreparedEpoch prep = ObsPreprocessor::prepare(obs, last_fix, g_ekf, g_last_nom_tow, g_last_clk_bias_m);
    sol.latch_offset_ms = prep.latch_offset_ms;
    sol.rx_tow_sec      = prep.rx_tow_sec;
    sol.num_sats        = prep.num_sats;
    sol.num_waas        = prep.num_waas;
    if (!prep.valid) return sol;

    double xu  = prep.xu;
    double yu  = prep.yu;
    double zu  = prep.zu;
    double cdt = prep.cdt;
    const size_t N = prep.clean_obs.size();

    for (int iter = 0; iter < 10; ++iter) {
        if (iter >= 1 && iter <= 3) {
            double rx_gps_est = prep.t_rx_nom - (cdt / C_MPS);
            for (size_t i = 0; i < N; ++i) {
                if (!prep.clean_obs[i].is_sbas) continue;
                double dx0 = prep.sv_x[i] - xu, dy0 = prep.sv_y[i] - yu, dz0 = prep.sv_z[i] - zu;
                double atmos_m = compute_atmos_delay_m(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i], xu, yu, zu, prep.clean_obs[i].tx_time_sec);
                double sx_w, sy_w, sz_w, sc_w, sc_n, new_tx = 0.0, pr_d = 0.0;
                compute_waas_pos_clock(prep.clean_obs[i].waas_eph, prep.clean_obs[i].tx_time_sec, sx_w, sy_w, sz_w, sc_w);
                double snapped = l1if_c_pvt_snap_waas_tx(rx_gps_est, std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0),
                                                         atmos_m, prep.clean_obs[i].tx_time_sec, prep.clean_obs[i].sub_ms, sc_w, sc_w, &new_tx, &pr_d);
                if (pr_d != 0.0) {
                    prep.clean_obs[i].tx_time_sec = snapped;
                    compute_waas_pos_clock(prep.clean_obs[i].waas_eph, snapped, prep.sv_x[i], prep.sv_y[i], prep.sv_z[i], sc_n);
                    l1if_c_pvt_snap_waas_tx(rx_gps_est, std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0), atmos_m, prep.clean_obs[i].tx_time_sec, prep.clean_obs[i].sub_ms, sc_w, sc_n, &new_tx, &pr_d);
                    prep.pr_m[i] += pr_d;
                }
            }
        }
        double HT_H[4][4] = {{0}}, HT_dy[4] = {0}, delta[4] = {0};
        l1if_c_pvt_accum_wls_normal_eq(prep.sv_x.data(), prep.sv_y.data(), prep.sv_z.data(), prep.pr_m.data(), prep.w_sat.data(), N, xu, yu, zu, cdt, HT_H, HT_dy);
        if (!solve_4x4(HT_H, HT_dy, delta)) return sol;
        double step_len = std::sqrt(delta[0]*delta[0] + delta[1]*delta[1] + delta[2]*delta[2]);
        double s = (step_len > 1000000.0) ? (1000000.0 / step_len) : 1.0;
        for (int k = 0; k < 4; ++k) delta[k] *= s;
        xu += delta[0]; yu += delta[1]; zu += delta[2]; cdt += delta[3];
        if (step_len < 1e-4) break;
    }
    sol.x_ecef = xu; sol.y_ecef = yu; sol.z_ecef = zu; sol.clock_bias_m = cdt;
    ecef_to_lla(xu, yu, zu, sol.lat_deg, sol.lon_deg, sol.alt_m);
    l1if_c_pvt_compute_dops(prep.sv_x.data(), prep.sv_y.data(), prep.sv_z.data(), N, xu, yu, zu, sol.lat_deg, sol.lon_deg, &sol.pdop, &sol.hdop, &sol.vdop);
    double max_norm_res = 0.0, wsse_sum = 0.0;
    size_t worst_sat_idx = 0;
    l1if_c_pvt_eval_raim(prep.sv_x.data(), prep.sv_y.data(), prep.sv_z.data(), prep.pr_m.data(), prep.w_sat.data(), prep.sigma_sat.data(), N,
                         xu, yu, zu, cdt, prep.waas_beta2_active, &max_norm_res, &wsse_sum, &worst_sat_idx);
    sol.wsse = wsse_sum;
    double wsse_limit = 9.0 + 3.0 * static_cast<double>(N > 4 ? (N - 4) : 1);

    if ((max_norm_res > 1.0 || wsse_sum > wsse_limit) && N >= 5) {
        std::vector<SatObservation> subset;
        for (size_t i = 0; i < N; ++i) {
            if (i != worst_sat_idx) subset.push_back(prep.clean_obs[i]);
        }
        return solve(subset, last_fix);
    }

    // 4. Solution Sanity & EKF Consistency Gate
    bool step_ok = true;
    bool reseed_ok = (N >= 5 && sol.pdop < 6.0 && max_norm_res <= 0.75);
    bool well_constrained_wls = (reseed_ok && prep.clean_gps_sats >= 4 && sol.pdop < 4.5);
    if (g_ekf.initialized) {
        double pos_jump = std::sqrt((xu - g_ekf.x[0])*(xu - g_ekf.x[0]) +
                                    (yu - g_ekf.x[1])*(yu - g_ekf.x[1]) +
                                    (zu - g_ekf.x[2])*(zu - g_ekf.x[2]));
        // 4-SV fixes have zero FDE redundancy; reject weak geometry (>8.0) or >12m excursions
        if (N == 4 && (sol.pdop > 8.0 || max_norm_res > 0.45 || pos_jump > 12.0)) {
            step_ok = false;
        } else if (pos_jump > 150.0) {
            if (well_constrained_wls) g_ekf.reset();
            else step_ok = false;
        }
    } else if (!reseed_ok) {
        step_ok = false;
    } else if (prep.has_prior_pos && prep.prior_age_any < 60.0) {
        double max_jump_m = 150.0 + 300.0 * prep.prior_age_any;
        double pos_jump = std::sqrt((xu - last_fix.x_ecef)*(xu - last_fix.x_ecef) +
                                    (yu - last_fix.y_ecef)*(yu - last_fix.y_ecef) +
                                    (zu - last_fix.z_ecef)*(zu - last_fix.z_ecef));
        if (pos_jump > max_jump_m && !well_constrained_wls) {
            step_ok = false;
        }
    }

    // 5. Velocity WLS & 8-State EKF Fusion
    if (step_ok && max_norm_res <= 1.0 && sol.pdop < 10.0 &&
        sol.alt_m > -500.0 && sol.alt_m < 5000.0 && !std::isnan(sol.lat_deg)) {
        sol.valid = true;
        g_last_nom_tow = prep.t_rx_nom;
        if (prep.step_shift_m != 0.0) {
            g_ekf.shift_clock_bias_m(prep.step_shift_m);
        }
        sol.used_prns.clear();
        sol.num_verified_sats = 0;
        for (const auto& co : prep.clean_obs) {
            sol.used_prns.push_back(co.prn);
            if (!co.is_sbas && co.eph.isVerified) {
                sol.num_verified_sats++;
            }
        }
        sol.provisional = (sol.num_verified_sats < 4);

        VelocityWlsState vst = VelocitySolver::solve_wls(prep, xu, yu, zu, sol);

        double dt_ekf = g_ekf.initialized ? wrap_week_crossover(prep.t_rx_nom - g_ekf.last_tow_sec) : 0.0;
        if (!g_ekf.initialized) {
            if (vst.gps_vel_sats >= 4) {
                PvtSolution ekf_seed = sol;
                ekf_seed.rx_tow_sec = prep.t_rx_nom;
                g_ekf.init(ekf_seed);
            }
            VelocitySolver::update_enu_velocity(sol);
        } else {
            double dt_clamped = std::clamp(dt_ekf, 0.0, 10.0);
            g_ekf.predict(dt_clamped, sol.clock_bias_m);
            g_ekf.last_tow_sec = prep.t_rx_nom;

            for (size_t i = 0; i < N; ++i) {
                double dx0 = prep.sv_x[i] - g_ekf.x[0];
                double dy0 = prep.sv_y[i] - g_ekf.x[1];
                double dz0 = prep.sv_z[i] - g_ekf.x[2];
                double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double theta = OMEGA_E_DOT * (r0 / C_MPS);
                double x_rot =  prep.sv_x[i] * std::cos(theta) + prep.sv_y[i] * std::sin(theta);
                double y_rot = -prep.sv_x[i] * std::sin(theta) + prep.sv_y[i] * std::cos(theta);
                double z_rot =  prep.sv_z[i];

                double dx = x_rot - g_ekf.x[0];
                double dy = y_rot - g_ekf.x[1];
                double dz = z_rot - g_ekf.x[2];
                double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (rho_hat < 1.0) continue;

                double h_pr[8] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0, 0.0, 0.0, 0.0, 0.0 };
                double res_pr  = prep.pr_m[i] - (rho_hat + g_ekf.x[3]);
                double pdop_scale = (sol.pdop > 3.5) ? std::min(9.0, sol.pdop) : 1.0;
                double R_pr    = std::max(2.0, (1.0 / prep.w_sat[i]) * pdop_scale);
                g_ekf.scalar_update(h_pr, res_pr, R_pr);
            }

            VelocitySolver::update_ekf_range_rates(prep, vst, g_ekf);

            sol.x_ecef = g_ekf.x[0]; sol.y_ecef = g_ekf.x[1]; sol.z_ecef = g_ekf.x[2];
            sol.clock_bias_m = g_ekf.x[3];
            ecef_to_lla(sol.x_ecef, sol.y_ecef, sol.z_ecef, sol.lat_deg, sol.lon_deg, sol.alt_m);
            sol.vx_ecef = g_ekf.x[4]; sol.vy_ecef = g_ekf.x[5]; sol.vz_ecef = g_ekf.x[6];
            sol.clock_drift_ppb = (g_ekf.x[7] / C_MPS) * 1e9;
            sol.vel_valid = true;
            VelocitySolver::update_enu_velocity(sol);
        }
        g_last_clk_bias_m = sol.clock_bias_m;

        // 6. DO-229E Protection Levels (HPL_SBAS K_H=6.0, VPL_SBAS K_V=5.33) & Beta-2/3 Gating
        WaasProtectionLevels pl = WaasIntegrity::compute_protection_levels(
            prep.sv_x, prep.sv_y, prep.sv_z, prep.sigma_sat,
            sol.x_ecef, sol.y_ecef, sol.z_ecef, sol.lat_deg, sol.lon_deg,
            prep.waas_beta2_active, prep.waas_beta1_active,
            prep.waas_mode == WaasMode::BETA3);
        sol.hpl_sbas_m      = pl.hpl_sbas_m;
        sol.vpl_sbas_m      = pl.vpl_sbas_m;
        sol.hpl_sbas_valid  = pl.hpl_sbas_valid;
        sol.vpl_sbas_valid  = pl.vpl_sbas_valid;
        sol.beta2_valid     = pl.beta2_valid;
        sol.beta3_valid     = pl.beta3_valid;
        sol.phase_of_flight = pl.phase_of_flight;

        // Compute exact bias-corrected Time of Fix (TOF) and 200ms grid offset
        double true_rx_gps = prep.t_rx_nom - (sol.clock_bias_m / C_MPS);
        if (true_rx_gps >= 604800.0) true_rx_gps -= 604800.0;
        if (true_rx_gps < 0.0)       true_rx_gps += 604800.0;
        double t_rx_grid = std::round(true_rx_gps * 5.0) * 0.200;
        sol.latch_offset_ms = wrap_week_crossover(t_rx_grid - true_rx_gps) * 1000.0;
        if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
        if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;
        sol.rx_tow_sec = (std::fabs(sol.latch_offset_ms) < 1.5) ? t_rx_grid : true_rx_gps;
    }

    return sol;
}
