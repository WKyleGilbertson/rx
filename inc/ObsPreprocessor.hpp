#pragma once
#include <string>
#include <cstdio>
inline std::string g_obs_drop_diag;
#include <vector>
#include <cmath>
#include <algorithm>
#include "PvtSolver.hpp"
#include "EphemerisMath.hpp"
#include "NavEkf.hpp"

struct PreparedEpoch {
    bool valid = false;
    bool has_prior_pos = false;
    bool has_live_prior = false;
    double prior_age_any = 999.0;
    double xu = 0.0;
    double yu = 0.0;
    double zu = 0.0;
    double cdt = 0.0;
    double t_rx_nom = 0.0;
    double rx_tow_sec = 0.0;
    double latch_offset_ms = 0.0;
    double step_shift_m = 0.0;
    int num_sats = 0;
    int num_waas = 0;
    int clean_gps_sats = 0;
    std::vector<SatObservation> clean_obs;
    std::vector<double> sv_x;
    std::vector<double> sv_y;
    std::vector<double> sv_z;
    std::vector<double> pr_m;
    std::vector<double> w_sat;
    std::vector<double> sigma_sat;
};

class ObsPreprocessor {
public:
    static PreparedEpoch prepare(const std::vector<SatObservation>& obs,
                                 const PvtSolution& last_fix,
                                 NavEkf& ekf,
                                 double last_nom_tow,
                                 double last_clk_bias_m)
    {
        PreparedEpoch prep;
        prep.num_sats = (int)obs.size();
        if (obs.size() < 4) return prep;

        std::vector<double> tx_list;
        for (const auto& o : obs) {
            if (!o.is_sbas) tx_list.push_back(o.tx_time_sec);
        }
        if (tx_list.empty()) {
            for (const auto& o : obs) tx_list.push_back(o.tx_time_sec);
        }
        std::sort(tx_list.begin(), tx_list.end());
        double med_tx = tx_list[tx_list.size() / 2];

        std::vector<SatObservation> coarse_obs;
        for (const auto& o : obs) {
            if (!o.is_sbas) {
                if (std::fabs(o.tx_time_sec - med_tx) < 0.022) {
                    coarse_obs.push_back(o);
                }
            } else {
                coarse_obs.push_back(o);
            }
        }
        if (coarse_obs.size() < 4) return prep;

        // Seed from EKF or last known good ECEF (from live fix or NVRAM)
        prep.has_prior_pos = (std::fabs(last_fix.x_ecef) > 1000.0 || std::fabs(last_fix.y_ecef) > 1000.0);
        prep.xu  = ekf.initialized ? ekf.x[0] : (prep.has_prior_pos ? last_fix.x_ecef : 0.0);
        prep.yu  = ekf.initialized ? ekf.x[1] : (prep.has_prior_pos ? last_fix.y_ecef : 0.0);
        prep.zu  = ekf.initialized ? ekf.x[2] : (prep.has_prior_pos ? last_fix.z_ecef : 0.0);
        prep.cdt = ekf.initialized ? ekf.x[3] : (last_fix.valid ? last_fix.clock_bias_m : last_clk_bias_m);

        const size_t M_coarse = coarse_obs.size();
        std::vector<double> c_svx(M_coarse), c_svy(M_coarse), c_svz(M_coarse), c_clk(M_coarse), c_rx_gps(M_coarse);
        std::vector<double> gps_rx_list;

        for (size_t i = 0; i < M_coarse; ++i) {
            if (!coarse_obs[i].is_sbas) {
                PvtSolver::compute_sat_pos_clock(coarse_obs[i].eph, coarse_obs[i].tx_time_sec,
                                                 c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

                double dx0 = c_svx[i] - prep.xu, dy0 = c_svy[i] - prep.yu, dz0 = c_svz[i] - prep.zu;
                double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
                double theta = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
                double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
                double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
                double rho = std::sqrt((x_rot - prep.xu)*(x_rot - prep.xu) +
                                       (y_rot - prep.yu)*(y_rot - prep.yu) +
                                       (c_svz[i] - prep.zu)*(c_svz[i] - prep.zu));

                double atmos_m = PvtSolver::compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                                  prep.xu, prep.yu, prep.zu, coarse_obs[i].tx_time_sec);
                c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / PvtSolver::C_MPS);
                gps_rx_list.push_back(c_rx_gps[i]);
            }
        }

        if (gps_rx_list.size() < 4) return prep;
        std::sort(gps_rx_list.begin(), gps_rx_list.end());
        double med_rx_gps = gps_rx_list[gps_rx_list.size() / 2];

        for (size_t i = 0; i < M_coarse; ++i) {
            if (coarse_obs[i].is_sbas) {
                PvtSolver::compute_waas_pos_clock(coarse_obs[i].waas_eph, med_rx_gps - 0.125,
                                                  c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

                double dx0 = c_svx[i] - prep.xu, dy0 = c_svy[i] - prep.yu, dz0 = c_svz[i] - prep.zu;
                double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
                double theta = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
                double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
                double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
                double rho = std::sqrt((x_rot - prep.xu)*(x_rot - prep.xu) +
                                       (y_rot - prep.yu)*(y_rot - prep.yu) +
                                       (c_svz[i] - prep.zu)*(c_svz[i] - prep.zu));

                double atmos_m = PvtSolver::compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                                  prep.xu, prep.yu, prep.zu, coarse_obs[i].tx_time_sec);
                double expected_tx = med_rx_gps - ((rho + atmos_m) / PvtSolver::C_MPS) + c_clk[i];
                double n_ms = std::round((expected_tx + coarse_obs[i].sub_ms * 0.001) * 1000.0);
                coarse_obs[i].tx_time_sec = (n_ms - coarse_obs[i].sub_ms) * 0.001;
                PvtSolver::compute_waas_pos_clock(coarse_obs[i].waas_eph, coarse_obs[i].tx_time_sec,
                                                  c_svx[i], c_svy[i], c_svz[i], c_clk[i]);
                c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / PvtSolver::C_MPS);
            }
        }

        // Nearest 200 ms (5 Hz) GPS grid point and hardware latch offset
        double t_rx_grid = std::round(med_rx_gps * 5.0) * 0.200;
        prep.latch_offset_ms = PvtSolver::wrap_week_crossover(t_rx_grid - med_rx_gps) * 1000.0;
        if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
        if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;

        if (last_nom_tow > 0.0) {
            double prev_rx_gps = last_nom_tow - (last_clk_bias_m / PvtSolver::C_MPS);
            double dt_gps = PvtSolver::wrap_week_crossover(med_rx_gps - prev_rx_gps);
            if (std::fabs(dt_gps) < 60.0) {
                double dt_hw_ms = std::round(dt_gps * 1000.0) * 0.001;
                prep.t_rx_nom = last_nom_tow + dt_hw_ms;

                // Keep virtual receiver clock bias bounded within +/- 0.5 ms and sync EKF atomically
                double prev_bias_sec = last_clk_bias_m / PvtSolver::C_MPS;
                if (prev_bias_sec >= 0.0005) {
                    prep.t_rx_nom     -= 0.001;
                    prep.step_shift_m  = -0.001 * PvtSolver::C_MPS;
                    prep.cdt          += prep.step_shift_m;
                } else if (prev_bias_sec <= -0.0005) {
                    prep.t_rx_nom     += 0.001;
                    prep.step_shift_m  = +0.001 * PvtSolver::C_MPS;
                    prep.cdt          += prep.step_shift_m;
                }

                if (prep.t_rx_nom >= 604800.0) prep.t_rx_nom -= 604800.0;
                if (prep.t_rx_nom < 0.0)       prep.t_rx_nom += 604800.0;
            } else {
                prep.t_rx_nom = med_rx_gps;
                prep.cdt = 0.0;
            }
        } else {
            prep.t_rx_nom = med_rx_gps;
            prep.cdt = 0.0;
        }

        prep.rx_tow_sec = (std::fabs(prep.latch_offset_ms) < 1.5) ? t_rx_grid : prep.t_rx_nom;

        double prior_age_sec = (last_nom_tow > 0.0)
                                   ? std::fabs(PvtSolver::wrap_week_crossover(prep.t_rx_nom - last_nom_tow))
                                   : 999.0;
        if (ekf.initialized && prior_age_sec > 10.0) {
            ekf.reset();
        }
        prep.prior_age_any = (prep.has_prior_pos && last_fix.rx_tow_sec > 0.0)
                                 ? std::fabs(PvtSolver::wrap_week_crossover(prep.t_rx_nom - last_fix.rx_tow_sec))
                                 : 999.0;
        prep.has_live_prior = (ekf.initialized && prior_age_sec < 2.5);
        double dynamic_gate_m = prep.has_prior_pos ? std::min(25000.0, 150.0 + 300.0 * std::min(prep.prior_age_any, 60.0)) : 25000.0;
        double gate_sec = (prep.has_live_prior ? 150.0 : dynamic_gate_m) / PvtSolver::C_MPS;
        g_obs_drop_diag.clear();

        for (size_t i = 0; i < M_coarse; ++i) {
            double sat_gate = coarse_obs[i].is_sbas ? (90.0 / PvtSolver::C_MPS) : gate_sec;
            double rx_diff = c_rx_gps[i] - med_rx_gps;

            // Auto-heal +/- 1..2 ms bit-sync histogram edge slips on high-SNR GPS channels
            if (!coarse_obs[i].is_sbas && std::fabs(rx_diff) >= sat_gate) {
                double err_ms = std::round(rx_diff * 1000.0);
                if (std::fabs(err_ms) >= 1.0 && std::fabs(err_ms) <= 10.0) {
                    double snapped_diff = rx_diff - (err_ms * 0.001);
                    if (std::fabs(snapped_diff) < sat_gate) {
                        coarse_obs[i].tx_time_sec -= err_ms * 0.001;
                        c_rx_gps[i]               -= err_ms * 0.001;
                        rx_diff                    = snapped_diff;
                    }
                }
            }

            if (std::fabs(rx_diff) < sat_gate) {
                prep.clean_obs.push_back(coarse_obs[i]);
                prep.sv_x.push_back(c_svx[i]);
                prep.sv_y.push_back(c_svy[i]);
                prep.sv_z.push_back(c_svz[i]);
                double atmos_m = PvtSolver::compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                                  prep.xu, prep.yu, prep.zu, coarse_obs[i].tx_time_sec);
                prep.pr_m.push_back(((prep.t_rx_nom - coarse_obs[i].tx_time_sec) + c_clk[i]) * PvtSolver::C_MPS - atmos_m);
            } else {
                char dbuf[48];
                std::snprintf(dbuf, sizeof(dbuf), "%s%u(%+.2fms)",
                              g_obs_drop_diag.empty() ? "" : ",",
                              (unsigned)coarse_obs[i].prn, rx_diff * 1000.0);
                g_obs_drop_diag += dbuf;
            }
        }

        // DO-229E §2.1.1.5.2(b) & Appendix R (§R.3.2.1): Pre-Fit Step Detector
        if (ekf.initialized && prep.clean_obs.size() >= 5 && last_fix.pdop < 12.0) {
            std::vector<double> inno(prep.clean_obs.size(), 0.0);
            std::vector<double> gps_inno;
            for (size_t i = 0; i < prep.clean_obs.size(); ++i) {
                double dx0 = prep.sv_x[i] - ekf.x[0], dy0 = prep.sv_y[i] - ekf.x[1], dz0 = prep.sv_z[i] - ekf.x[2];
                double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double theta = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
                double x_rot =  prep.sv_x[i] * std::cos(theta) + prep.sv_y[i] * std::sin(theta);
                double y_rot = -prep.sv_x[i] * std::sin(theta) + prep.sv_y[i] * std::cos(theta);
                double rho_ekf = std::sqrt((x_rot - ekf.x[0])*(x_rot - ekf.x[0]) +
                                           (y_rot - ekf.x[1])*(y_rot - ekf.x[1]) +
                                           (prep.sv_z[i] - ekf.x[2])*(prep.sv_z[i] - ekf.x[2]));
                inno[i] = prep.pr_m[i] - rho_ekf;
                if (!prep.clean_obs[i].is_sbas) gps_inno.push_back(inno[i]);
            }
            if (!gps_inno.empty()) {
                std::sort(gps_inno.begin(), gps_inno.end());
                double med_clk_m = gps_inno[gps_inno.size() / 2];

                int disagree_cnt = 0;
                for (size_t i = 0; i < prep.clean_obs.size(); ++i) {
                    if (!prep.clean_obs[i].is_sbas && std::fabs(inno[i] - med_clk_m) > 12.0) {
                        disagree_cnt++;
                    }
                }
                if (disagree_cnt <= 1) {
                    int cur_gps_cnt = 0;
                    for (const auto& co : prep.clean_obs) if (!co.is_sbas) cur_gps_cnt++;
                    for (int i = (int)prep.clean_obs.size() - 1; i >= 0; --i) {
                        double step_err_m = std::fabs(inno[i] - med_clk_m);
                        double step_limit = prep.clean_obs[i].is_sbas ? 12.0 : 18.0;
                        bool can_drop = prep.clean_obs[i].is_sbas ? (prep.clean_obs.size() > 4) : (cur_gps_cnt > 4);
                        if (step_err_m > step_limit && can_drop) {
                            if (!prep.clean_obs[i].is_sbas) cur_gps_cnt--;
                            prep.clean_obs.erase(prep.clean_obs.begin() + i);
                            prep.sv_x.erase(prep.sv_x.begin() + i);
                            prep.sv_y.erase(prep.sv_y.begin() + i);
                            prep.sv_z.erase(prep.sv_z.begin() + i);
                            prep.pr_m.erase(prep.pr_m.begin() + i);
                        }
                    }
                }
            }
        }

        double ref_lat = 0.0, ref_lon = 0.0, ref_alt = 0.0;
        PvtSolver::ecef_to_lla(prep.xu, prep.yu, prep.zu, ref_lat, ref_lon, ref_alt);

        // DO-229E §2.1.4.1 & §2.5.8.1: Strict 5.0-degree Antenna Elevation Mask Angle
        if ((prep.has_live_prior || ekf.initialized) && prep.clean_obs.size() > 4) {
            for (int i = (int)prep.clean_obs.size() - 1; i >= 0; --i) {
                double az_d = 0.0, el_d = 45.0;
                PvtSolver::compute_az_el(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                         prep.xu, prep.yu, prep.zu, ref_lat, ref_lon, az_d, el_d);
                if (el_d < 5.0 && prep.clean_obs.size() > 4) {
                    int gps_left = 0;
                    for (const auto& co : prep.clean_obs) if (!co.is_sbas) gps_left++;
                    if (prep.clean_obs[i].is_sbas || gps_left > 4) {
                        prep.clean_obs.erase(prep.clean_obs.begin() + i);
                        prep.sv_x.erase(prep.sv_x.begin() + i);
                        prep.sv_y.erase(prep.sv_y.begin() + i);
                        prep.sv_z.erase(prep.sv_z.begin() + i);
                        prep.pr_m.erase(prep.pr_m.begin() + i);
                    }
                }
            }
        }

        const size_t N = prep.clean_obs.size();
        prep.num_sats = (int)N;
        prep.num_waas = 0;
        for (size_t i = 0; i < N; ++i) {
            if (prep.clean_obs[i].is_sbas) prep.num_waas++;
        }
        prep.clean_gps_sats = (int)N - prep.num_waas;
        if (N < 4 || prep.clean_gps_sats < 4) return prep;

        // DO-229E §2.1.2.2.2.2 & Appendix J: Total Measurement Variance (w_i = 1 / sigma_i^2)
        prep.w_sat.assign(N, 1.0);
        prep.sigma_sat.assign(N, 3.0);
        for (size_t i = 0; i < N; ++i) {
            double az_d = 0.0, el_d = 45.0;
            PvtSolver::compute_az_el(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                     prep.xu, prep.yu, prep.zu, ref_lat, ref_lon, az_d, el_d);
            double el_clamped = std::max(el_d, 5.0);
            double el_rad     = el_clamped * (M_PI / 180.0);
            double sin_el     = std::sin(el_rad);
            double cos_el     = std::cos(el_rad);

            double sigma_mp = 0.13 + 0.53 * std::exp(-el_clamped / 10.0);

            double cn0 = std::clamp(prep.clean_obs[i].cn0_dbhz, 30.0, 55.0);
            double var_noise = 0.0625 * std::pow(10.0, (45.0 - cn0) / 10.0);
            if (cn0 < 41.0) {
                var_noise *= std::pow(10.0, (41.0 - cn0) / 5.0);
            }
            double var_air = (sigma_mp * sigma_mp) + var_noise;

            double var_tropo = (0.12 * 1.001) * (0.12 * 1.001) / (0.002001 + sin_el * sin_el);

            double sin_z_prime = 0.9479801 * cos_el;
            double f_pp_sq     = 1.0 / std::max(0.1, 1.0 - sin_z_prime * sin_z_prime);
            double var_uire    = 2.25 * f_pp_sq;

            double var_flt = prep.clean_obs[i].is_sbas ? 12.0 : 4.0;

            double var_total  = var_flt + var_uire + var_tropo + var_air;
            prep.sigma_sat[i] = std::sqrt(var_total);
            prep.w_sat[i]     = 1.0 / std::max(0.5, var_total);
        }

        prep.valid = true;
        return prep;
    }
};
