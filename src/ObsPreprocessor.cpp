#include "ObsPreprocessor.hpp"
#include "WaasCorrections.hpp"
#include <atomic>
#include "l1ifutil.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
double sagnac_range_m(double sv_x, double sv_y, double sv_z,
                      double rx_x, double rx_y, double rx_z)
{
    double dx0 = sv_x - rx_x, dy0 = sv_y - rx_y, dz0 = sv_z - rx_z;
    double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
    double theta = PvtSolver::OMEGA_E_DOT * (r0 / PvtSolver::C_MPS);
    double x_rot =  sv_x * std::cos(theta) + sv_y * std::sin(theta);
    double y_rot = -sv_x * std::sin(theta) + sv_y * std::cos(theta);
    return std::sqrt((x_rot - rx_x) * (x_rot - rx_x) +
                     (y_rot - rx_y) * (y_rot - rx_y) +
                     (sv_z  - rx_z) * (sv_z  - rx_z));
}
} // namespace

static std::atomic<WaasMode> g_waas_mode{WaasMode::BETA0};

void ObsPreprocessor::set_waas_mode(WaasMode mode) { g_waas_mode.store(mode); }
WaasMode ObsPreprocessor::get_waas_mode() { return g_waas_mode.load(); }

PreparedEpoch ObsPreprocessor::prepare(const std::vector<SatObservation>& obs,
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
    double tx_ref = tx_list[0];
    std::vector<double> tx_off;
    tx_off.reserve(tx_list.size());
    for (double t : tx_list) tx_off.push_back(PvtSolver::wrap_week_crossover(t - tx_ref));
    std::sort(tx_off.begin(), tx_off.end());
    double med_tx = tx_ref + tx_off[tx_off.size() / 2];
    if (med_tx >= 604800.0) med_tx -= 604800.0;
    if (med_tx < 0.0)       med_tx += 604800.0;

    std::vector<SatObservation> coarse_obs;
    for (const auto& o : obs) {
        if (!o.is_sbas) {
            if (std::fabs(PvtSolver::wrap_week_crossover(o.tx_time_sec - med_tx)) < 0.022) {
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
            double rho = sagnac_range_m(c_svx[i], c_svy[i], c_svz[i], prep.xu, prep.yu, prep.zu);
            double atmos_m = PvtSolver::compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                              prep.xu, prep.yu, prep.zu, coarse_obs[i].tx_time_sec);
            c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / PvtSolver::C_MPS);
            gps_rx_list.push_back(c_rx_gps[i]);
        }
    }

    if (gps_rx_list.size() < 4) return prep;
    double rx_ref = gps_rx_list[0];
    std::vector<double> rx_off;
    rx_off.reserve(gps_rx_list.size());
    for (double t : gps_rx_list) rx_off.push_back(PvtSolver::wrap_week_crossover(t - rx_ref));
    std::sort(rx_off.begin(), rx_off.end());
    double med_rx_gps = rx_ref + rx_off[rx_off.size() / 2];
    if (med_rx_gps >= 604800.0) med_rx_gps -= 604800.0;
    if (med_rx_gps < 0.0)       med_rx_gps += 604800.0;

    for (size_t i = 0; i < M_coarse; ++i) {
        if (coarse_obs[i].is_sbas) {
            // DO-229E MT 9 GEO ephemeris validity gate (<= 360 s with midnight wrap)
            double tod = std::fmod(med_rx_gps - 0.125, 86400.0);
            if (tod < 0.0) tod += 86400.0;
            double mt9_age = tod - (double)coarse_obs[i].waas_eph.toa;
            if (mt9_age >  43200.0) mt9_age -= 86400.0;
            if (mt9_age < -43200.0) mt9_age += 86400.0;
            if (std::fabs(mt9_age) > 360.0) {
                c_rx_gps[i] = med_rx_gps + 100.0;
                continue;
            }
            PvtSolver::compute_waas_pos_clock(coarse_obs[i].waas_eph, med_rx_gps - 0.125,
                                              c_svx[i], c_svy[i], c_svz[i], c_clk[i]);
            double rho = sagnac_range_m(c_svx[i], c_svy[i], c_svz[i], prep.xu, prep.yu, prep.zu);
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
            double n_hw_epochs = std::round(dt_gps / L1IF_HW_EPOCH_SEC);
            prep.t_rx_nom = last_nom_tow + (n_hw_epochs * L1IF_HW_EPOCH_SEC);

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

        // Auto-heal +/- 1..10 ms bit-sync histogram edge slips on high-SNR GPS channels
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
            double rho_ekf = sagnac_range_m(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                            ekf.x[0], ekf.x[1], ekf.x[2]);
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

    // WAAS mode policy: OFF strips all SBAS; BETA0 uses GEOs only if < 5 GPS; BETA1 keeps GEOs
    int gps_clean_cnt = 0;
    for (const auto& co : prep.clean_obs) {
        if (!co.is_sbas) gps_clean_cnt++;
    }
    WaasMode wmode = g_waas_mode.load();
    bool strip_sbas = (wmode == WaasMode::OFF) ||
                      (wmode == WaasMode::BETA0 && gps_clean_cnt >= 5);
    if (strip_sbas) {
        for (int i = (int)prep.clean_obs.size() - 1; i >= 0; --i) {
            if (prep.clean_obs[i].is_sbas) {
                prep.clean_obs.erase(prep.clean_obs.begin() + i);
                prep.sv_x.erase(prep.sv_x.begin() + i);
                prep.sv_y.erase(prep.sv_y.begin() + i);
                prep.sv_z.erase(prep.sv_z.begin() + i);
                prep.pr_m.erase(prep.pr_m.begin() + i);
            }
        }
    }

    size_t N = prep.clean_obs.size();
    prep.num_sats = (int)N;
    prep.num_waas = 0;
    for (size_t i = 0; i < N; ++i) {
        if (prep.clean_obs[i].is_sbas) prep.num_waas++;
    }
    prep.clean_gps_sats = (int)N - prep.num_waas;
    if (N < 4 || prep.clean_gps_sats < 4) return prep;

    // DO-229E BETA1: apply matched fast+long-term corrections when >= 4 GPS SVs match;
    // prune uncorrected GPS SVs rather than mixing WNT/GPST or dropping the whole fleet.
    std::vector<double> udre_var(N, -1.0);
    int applied_gps = 0;
    if (wmode == WaasMode::BETA1 && prep.clean_gps_sats >= 4) {
        std::vector<double> tx_x = prep.sv_x, tx_y = prep.sv_y, tx_z = prep.sv_z;
        std::vector<double> tx_pr(N, 0.0), tx_var(N, -1.0);
        std::vector<bool> tx_ok(N, false);
        int matched = 0;
        for (size_t i = 0; i < N; ++i) {
            if (prep.clean_obs[i].is_sbas) continue;
            if (WaasCorrections::instance().apply_gps_correction(
                    prep.clean_obs[i].prn, -1, prep.t_rx_nom,
                    tx_x[i], tx_y[i], tx_z[i], tx_pr[i], tx_var[i])) {
                tx_ok[i] = true;
                matched++;
            }
        }
        if (matched >= 4) {
            std::vector<SatObservation> kept_obs;
            std::vector<double> kept_x, kept_y, kept_z, kept_pr, kept_udre;
            kept_obs.reserve(N);
            kept_x.reserve(N); kept_y.reserve(N); kept_z.reserve(N);
            kept_pr.reserve(N); kept_udre.reserve(N);
            int kept_waas = 0;
            for (size_t i = 0; i < N; ++i) {
                if (prep.clean_obs[i].is_sbas) {
                    kept_obs.push_back(prep.clean_obs[i]);
                    kept_x.push_back(prep.sv_x[i]);
                    kept_y.push_back(prep.sv_y[i]);
                    kept_z.push_back(prep.sv_z[i]);
                    kept_pr.push_back(prep.pr_m[i]);
                    kept_udre.push_back(-1.0);
                    kept_waas++;
                } else if (tx_ok[i]) {
                    kept_obs.push_back(prep.clean_obs[i]);
                    kept_x.push_back(tx_x[i]);
                    kept_y.push_back(tx_y[i]);
                    kept_z.push_back(tx_z[i]);
                    kept_pr.push_back(prep.pr_m[i] + tx_pr[i]);
                    kept_udre.push_back(tx_var[i]);
                }
            }
            prep.clean_obs      = std::move(kept_obs);
            prep.sv_x           = std::move(kept_x);
            prep.sv_y           = std::move(kept_y);
            prep.sv_z           = std::move(kept_z);
            prep.pr_m           = std::move(kept_pr);
            udre_var            = std::move(kept_udre);
            N                   = prep.clean_obs.size();
            prep.num_sats       = (int)N;
            prep.num_waas       = kept_waas;
            prep.clean_gps_sats = matched;
            applied_gps         = matched;
        }
    }
    WaasCorrections::instance().record_epoch_applied(applied_gps);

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
        if (el_clamped < 15.0) {
            sigma_mp += 0.60 * (15.0 - el_clamped);
        }

        double cn0 = std::clamp(prep.clean_obs[i].cn0_dbhz, 30.0, 55.0);
        double var_noise = 0.0625 * std::pow(10.0, (45.0 - cn0) / 10.0);
        if (cn0 < 41.0) {
            var_noise *= std::pow(10.0, (41.0 - cn0) / 5.0);
        }
        double var_warmup = 0.0;
        if (prep.clean_obs[i].adr_valid && prep.clean_obs[i].lock_time_ms < 30000U) {
            double lock_sec = std::max(1.0, (double)prep.clean_obs[i].lock_time_ms * 0.001);
            var_warmup = 1.5 * ((30.0 / lock_sec) - 1.0);
        }
        double var_air = (sigma_mp * sigma_mp) + var_noise + var_warmup;

        double var_tropo = (0.12 * 1.001) * (0.12 * 1.001) / (0.002001 + sin_el * sin_el);

        double sin_z_prime = 0.9479801 * cos_el;
        double f_pp_sq     = 1.0 / std::max(0.1, 1.0 - sin_z_prime * sin_z_prime);
        double var_uire    = 2.25 * f_pp_sq;

        double var_flt = (udre_var[i] > 0.0) ? udre_var[i] : (prep.clean_obs[i].is_sbas ? 12.0 : 4.0);

        double var_total  = var_flt + var_uire + var_tropo + var_air;
        prep.sigma_sat[i] = std::sqrt(var_total);
        prep.w_sat[i]     = 1.0 / std::max(0.5, var_total);
    }

    prep.valid = true;
    return prep;
}
