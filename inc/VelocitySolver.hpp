#pragma once
#include <vector>
#include <cmath>
#include <algorithm>
#include "PvtSolver.hpp"
#include "ObsPreprocessor.hpp"
#include "NavEkf.hpp"

struct VelocityWlsState {
    int gps_vel_sats = 0;
    std::vector<double> z_vel;
    std::vector<double> hx_v;
    std::vector<double> hy_v;
    std::vector<double> hz_v;
};

class VelocitySolver {
public:
    static VelocityWlsState solve_wls(const PreparedEpoch& prep,
                                      double xu, double yu, double zu,
                                      PvtSolution& sol)
    {
        const size_t N = prep.clean_obs.size();
        VelocityWlsState vst;
        vst.z_vel.assign(N, 0.0);
        vst.hx_v.assign(N, 0.0);
        vst.hy_v.assign(N, 0.0);
        vst.hz_v.assign(N, 0.0);

        for (size_t i = 0; i < N; ++i) {
            if (!prep.clean_obs[i].is_sbas) vst.gps_vel_sats++;
        }

        constexpr double L1_WAVELENGTH_M = PvtSolver::C_MPS / 1575420000.0;
        double HT_Hv[4][4] = {{0}};
        double HT_zv[4]    = {0};

        for (size_t i = 0; i < N; ++i) {
            if (vst.gps_vel_sats >= 4 && prep.clean_obs[i].is_sbas) continue;

            double t0 = prep.clean_obs[i].tx_time_sec;
            double x_m, y_m, z_m, clk_m, x_p, y_p, z_p, clk_p;
            if (!prep.clean_obs[i].is_sbas) {
                PvtSolver::compute_sat_pos_clock(prep.clean_obs[i].eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                PvtSolver::compute_sat_pos_clock(prep.clean_obs[i].eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            } else {
                PvtSolver::compute_waas_pos_clock(prep.clean_obs[i].waas_eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                PvtSolver::compute_waas_pos_clock(prep.clean_obs[i].waas_eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            }
            double vx_sv = (x_p - x_m) * 10.0;
            double vy_sv = (y_p - y_m) * 10.0;
            double vz_sv = (z_p - z_m) * 10.0;
            double clk_drift_sv_mps = ((clk_p - clk_m) * 10.0) * PvtSolver::C_MPS;

            double dx0 = prep.sv_x[i] - xu, dy0 = prep.sv_y[i] - yu, dz0 = prep.sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double theta = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
            double c_th = std::cos(theta), s_th = std::sin(theta);

            double x_rot  =  prep.sv_x[i] * c_th + prep.sv_y[i] * s_th;
            double y_rot  = -prep.sv_x[i] * s_th + prep.sv_y[i] * c_th;
            double z_rot  =  prep.sv_z[i];
            double vx_rot =  vx_sv * c_th + vy_sv * s_th;
            double vy_rot = -vx_sv * s_th + vy_sv * c_th;
            double vz_rot =  vz_sv;

            double dx = x_rot - xu, dy = y_rot - yu, dz = z_rot - zu;
            double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (rho < 1.0) continue;

            double ux = dx / rho, uy = dy / rho, uz = dz / rho;
            vst.hx_v[i] = -ux;
            vst.hy_v[i] = -uy;
            vst.hz_v[i] = -uz;
            double h[4] = { -ux, -uy, -uz, 1.0 };

            double pr_rate_meas = -prep.clean_obs[i].doppler_hz * L1_WAVELENGTH_M;
            double sv_los_vel   = ux * vx_rot + uy * vy_rot + uz * vz_rot;
            vst.z_vel[i]        = pr_rate_meas - sv_los_vel + clk_drift_sv_mps;

            double w = prep.w_sat[i];
            for (int r = 0; r < 4; ++r) {
                HT_zv[r] += w * h[r] * vst.z_vel[i];
                for (int c = 0; c < 4; ++c) {
                    HT_Hv[r][c] += w * h[r] * h[c];
                }
            }
        }

        double v_sol[4] = {0};
        if (PvtSolver::solve_4x4(HT_Hv, HT_zv, v_sol)) {
            double max_vel_res_mps = 0.0;
            for (size_t i = 0; i < N; ++i) {
                if (vst.gps_vel_sats >= 4 && prep.clean_obs[i].is_sbas) continue;
                double pred = vst.hx_v[i] * v_sol[0] + vst.hy_v[i] * v_sol[1] +
                              vst.hz_v[i] * v_sol[2] + v_sol[3];
                max_vel_res_mps = std::max(max_vel_res_mps, std::fabs(vst.z_vel[i] - pred));
            }

            double drift_ppb = (v_sol[3] / PvtSolver::C_MPS) * 1e9;
            if (max_vel_res_mps < 1.5 && std::fabs(drift_ppb) < 5000.0) {
                sol.vx_ecef = v_sol[0];
                sol.vy_ecef = v_sol[1];
                sol.vz_ecef = v_sol[2];
                sol.clock_drift_ppb = drift_ppb;
                sol.vel_valid = true;
            }
        }
        return vst;
    }

    static void update_ekf_range_rates(const PreparedEpoch& prep,
                                       const VelocityWlsState& vst,
                                       NavEkf& ekf)
    {
        if (vst.gps_vel_sats < 4) return;
        const size_t N = prep.clean_obs.size();
        for (size_t i = 0; i < N; ++i) {
            if (vst.gps_vel_sats >= 4 && prep.clean_obs[i].is_sbas) continue;
            if (vst.hx_v[i] == 0.0 && vst.hy_v[i] == 0.0 && vst.hz_v[i] == 0.0) continue;

            double h_rr[8] = { 0.0, 0.0, 0.0, 0.0, vst.hx_v[i], vst.hy_v[i], vst.hz_v[i], 1.0 };
            double pred_rr = vst.hx_v[i] * ekf.x[4] + vst.hy_v[i] * ekf.x[5] +
                             vst.hz_v[i] * ekf.x[6] + ekf.x[7];
            double res_rr  = vst.z_vel[i] - pred_rr;
            double R_rr    = std::max(0.04, 0.05 / prep.w_sat[i]);
            ekf.scalar_update(h_rr, res_rr, R_rr);
        }
    }

    static void update_enu_velocity(PvtSolution& sol) {
        double phi = sol.lat_deg * (M_PI / 180.0);
        double lam = sol.lon_deg * (M_PI / 180.0);
        double s_p = std::sin(phi), c_p = std::cos(phi);
        double s_l = std::sin(lam), c_l = std::cos(lam);

        sol.v_east_mps  = -s_l * sol.vx_ecef + c_l * sol.vy_ecef;
        sol.v_north_mps = -s_p * c_l * sol.vx_ecef - s_p * s_l * sol.vy_ecef + c_p * sol.vz_ecef;
        sol.v_up_mps    =  c_p * c_l * sol.vx_ecef + c_p * s_l * sol.vy_ecef + s_p * sol.vz_ecef;

        sol.speed_mps   = std::sqrt(sol.v_east_mps * sol.v_east_mps + sol.v_north_mps * sol.v_north_mps);
        sol.heading_deg = std::atan2(sol.v_east_mps, sol.v_north_mps) * (180.0 / M_PI);
        if (sol.heading_deg < 0.0) sol.heading_deg += 360.0;
    }
};
