#include "nav_pvt_c.h"
#include "pvt_solver_c.h"
#include "velocity_solver_c.h"
#include "waas_protection_c.h"
#include <math.h>
#include <string.h>

static l1if_c_nav_ekf_t g_ekf;
static double g_last_nom_tow = -1.0;
static double g_last_clk_bias_m = 0.0;

void l1if_c_pvt_reset_ekf(void) {
    l1if_c_nav_ekf_reset(&g_ekf);
    g_last_nom_tow = -1.0;
    g_last_clk_bias_m = 0.0;
}

static void build_vel_obs(const l1if_c_prep_epoch_t *prep,
                          l1if_c_vel_obs_t c_obs[L1IF_PVT_MAX_OBS],
                          l1if_c_ephem_t c_ephs[L1IF_PVT_MAX_OBS],
                          l1if_c_waas_ephem_t c_waas[L1IF_PVT_MAX_OBS]) {
    for (size_t i = 0; i < prep->n; ++i) {
        l1if_c_gps_to_math_ephem(&prep->clean_obs[i].eph, &c_ephs[i]);
        l1if_c_waas_to_math_ephem(&prep->clean_obs[i].waas_eph, &c_waas[i]);
        c_obs[i].is_sbas = prep->clean_obs[i].is_sbas;
        c_obs[i].tx_time_sec = prep->clean_obs[i].tx_time_sec;
        c_obs[i].doppler_hz = prep->clean_obs[i].doppler_hz;
        c_obs[i].sv_x = prep->sv_x[i];
        c_obs[i].sv_y = prep->sv_y[i];
        c_obs[i].sv_z = prep->sv_z[i];
        c_obs[i].w_sat = prep->w_sat[i];
        c_obs[i].eph = &c_ephs[i];
        c_obs[i].waas_eph = &c_waas[i];
    }
}

void l1if_c_pvt_solve(const l1if_c_sat_obs_t *obs, size_t n_obs,
                      const l1if_c_pvt_sol_t *last_fix,
                      l1if_c_pvt_sol_t *out_sol) {
    if (!out_sol) return;
    memset(out_sol, 0, sizeof(*out_sol));
    out_sol->pdop = 99.9;
    out_sol->hdop = 99.9;
    out_sol->vdop = 99.9;
    if (!obs || !last_fix) return;
    if (n_obs > L1IF_PVT_MAX_OBS) n_obs = L1IF_PVT_MAX_OBS;
    out_sol->num_sats = (int)n_obs;
    if (n_obs < 4U) return;

    l1if_c_prep_epoch_t prep;
    l1if_c_obs_prepare(obs, n_obs, last_fix, &g_ekf, g_last_nom_tow, g_last_clk_bias_m, &prep);
    out_sol->latch_offset_ms = prep.latch_offset_ms;
    out_sol->rx_tow_sec      = prep.rx_tow_sec;
    out_sol->num_sats        = prep.num_sats;
    out_sol->num_waas        = prep.num_waas;
    if (!prep.valid) return;

    double xu = prep.xu, yu = prep.yu, zu = prep.zu, cdt = prep.cdt;
    const size_t n = prep.n;

    for (int iter = 0; iter < 10; ++iter) {
        if (iter >= 1 && iter <= 3) {
            double rx_gps_est = prep.t_rx_nom - (cdt / L1IF_C_MPS);
            for (size_t i = 0; i < n; ++i) {
                if (!prep.clean_obs[i].is_sbas) continue;
                double dx0 = prep.sv_x[i] - xu, dy0 = prep.sv_y[i] - yu, dz0 = prep.sv_z[i] - zu;
                double rho0 = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double atmos_m = l1if_c_compute_atmos_delay_m(
                    prep.sv_x[i], prep.sv_y[i], prep.sv_z[i], xu, yu, zu, prep.clean_obs[i].tx_time_sec);
                l1if_c_waas_ephem_t mw;
                l1if_c_waas_to_math_ephem(&prep.clean_obs[i].waas_eph, &mw);
                double sx_w = 0.0, sy_w = 0.0, sz_w = 0.0, sc_w = 0.0, sc_n = 0.0;
                double new_tx = 0.0, pr_d = 0.0;
                l1if_c_compute_waas_pos_clock(&mw, prep.clean_obs[i].tx_time_sec, &sx_w, &sy_w, &sz_w, &sc_w);
                double snapped = l1if_c_pvt_snap_waas_tx(
                    rx_gps_est, rho0, atmos_m, prep.clean_obs[i].tx_time_sec,
                    prep.clean_obs[i].sub_ms, sc_w, sc_w, &new_tx, &pr_d);
                if (pr_d != 0.0) {
                    prep.clean_obs[i].tx_time_sec = snapped;
                    l1if_c_compute_waas_pos_clock(&mw, snapped, &prep.sv_x[i], &prep.sv_y[i], &prep.sv_z[i], &sc_n);
                    l1if_c_pvt_snap_waas_tx(rx_gps_est, rho0, atmos_m, prep.clean_obs[i].tx_time_sec,
                                            prep.clean_obs[i].sub_ms, sc_w, sc_n, &new_tx, &pr_d);
                    prep.pr_m[i] += pr_d;
                }
            }
        }
        double HT_H[4][4] = {{0}}, HT_dy[4] = {0}, delta[4] = {0};
        l1if_c_pvt_accum_wls_normal_eq(prep.sv_x, prep.sv_y, prep.sv_z, prep.pr_m, prep.w_sat,
                                       n, xu, yu, zu, cdt, HT_H, HT_dy);
        if (!l1if_c_solve_4x4(HT_H, HT_dy, delta)) return;
        double step_len = sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
        double s = (step_len > 1000000.0) ? (1000000.0 / step_len) : 1.0;
        for (int k = 0; k < 4; ++k) delta[k] *= s;
        xu += delta[0]; yu += delta[1]; zu += delta[2]; cdt += delta[3];
        if (step_len < 1e-4) break;
    }

    out_sol->x_ecef = xu; out_sol->y_ecef = yu; out_sol->z_ecef = zu; out_sol->clock_bias_m = cdt;
    l1if_c_ecef_to_lla(xu, yu, zu, &out_sol->lat_deg, &out_sol->lon_deg, &out_sol->alt_m);
    l1if_c_pvt_compute_dops(prep.sv_x, prep.sv_y, prep.sv_z, n, xu, yu, zu,
                            out_sol->lat_deg, out_sol->lon_deg,
                            &out_sol->pdop, &out_sol->hdop, &out_sol->vdop);

    double max_norm_res = 0.0, wsse_sum = 0.0;
    size_t worst_sat_idx = 0U;
    l1if_c_pvt_eval_raim(prep.sv_x, prep.sv_y, prep.sv_z, prep.pr_m, prep.w_sat, prep.sigma_sat,
                         n, xu, yu, zu, cdt, prep.waas_beta2_active,
                         &max_norm_res, &wsse_sum, &worst_sat_idx);
    out_sol->wsse = wsse_sum;
    double wsse_limit = 9.0 + 3.0 * (double)(n > 4U ? (n - 4U) : 1U);

    if ((max_norm_res > 1.0 || wsse_sum > wsse_limit) && n >= 5U) {
        l1if_c_sat_obs_t subset[L1IF_PVT_MAX_OBS];
        size_t ns = 0U;
        for (size_t i = 0; i < n; ++i) {
            if (i != worst_sat_idx) subset[ns++] = prep.clean_obs[i];
        }
        l1if_c_pvt_solve(subset, ns, last_fix, out_sol);
        return;
    }

    bool step_ok = true;
    bool reseed_ok = (n >= 5U && out_sol->pdop < 6.0 && max_norm_res <= 0.75);
    bool well_constrained = (reseed_ok && prep.clean_gps_sats >= 4 && out_sol->pdop < 4.5);
    if (g_ekf.initialized) {
        double dx = xu - g_ekf.x[0], dy = yu - g_ekf.x[1], dz = zu - g_ekf.x[2];
        double pos_jump = sqrt(dx * dx + dy * dy + dz * dz);
        if (n == 4U && (out_sol->pdop > 8.0 || max_norm_res > 0.45 || pos_jump > 12.0)) {
            step_ok = false;
        } else if (pos_jump > 150.0) {
            if (well_constrained) l1if_c_nav_ekf_reset(&g_ekf);
            else step_ok = false;
        }
    } else if (!reseed_ok) {
        step_ok = false;
    } else if (prep.has_prior_pos && prep.prior_age_any < 60.0) {
        double max_jump_m = 150.0 + 300.0 * prep.prior_age_any;
        double dx = xu - last_fix->x_ecef, dy = yu - last_fix->y_ecef, dz = zu - last_fix->z_ecef;
        if (sqrt(dx * dx + dy * dy + dz * dz) > max_jump_m && !well_constrained) step_ok = false;
    }

    if (step_ok && max_norm_res <= 1.0 && out_sol->pdop < 10.0 &&
        out_sol->alt_m > -500.0 && out_sol->alt_m < 5000.0 && !isnan(out_sol->lat_deg)) {
        out_sol->valid = true;
        g_last_nom_tow = prep.t_rx_nom;
        if (prep.step_shift_m != 0.0) l1if_c_nav_ekf_shift_clock_bias_m(&g_ekf, prep.step_shift_m);
        out_sol->num_used_prns = 0U;
        out_sol->num_verified_sats = 0;
        for (size_t i = 0; i < n; ++i) {
            out_sol->used_prns[out_sol->num_used_prns++] = (uint8_t)prep.clean_obs[i].prn;
            if (!prep.clean_obs[i].is_sbas && prep.clean_obs[i].eph.is_verified) out_sol->num_verified_sats++;
        }
        out_sol->provisional = (out_sol->num_verified_sats < 4);

        l1if_c_vel_obs_t v_obs[L1IF_PVT_MAX_OBS];
        l1if_c_ephem_t v_ephs[L1IF_PVT_MAX_OBS];
        l1if_c_waas_ephem_t v_waas[L1IF_PVT_MAX_OBS];
        build_vel_obs(&prep, v_obs, v_ephs, v_waas);

        double z_vel[L1IF_PVT_MAX_OBS] = {0}, hx_v[L1IF_PVT_MAX_OBS] = {0};
        double hy_v[L1IF_PVT_MAX_OBS] = {0}, hz_v[L1IF_PVT_MAX_OBS] = {0};
        l1if_c_vel_wls_out_t vout;
        l1if_c_vel_solve_wls(v_obs, n, xu, yu, zu, z_vel, hx_v, hy_v, hz_v, &vout);
        if (vout.vel_valid) {
            out_sol->vx_ecef = vout.vx_ecef; out_sol->vy_ecef = vout.vy_ecef; out_sol->vz_ecef = vout.vz_ecef;
            out_sol->clock_drift_ppb = vout.clock_drift_ppb;
            out_sol->vel_valid = true;
        }

        double dt_ekf = g_ekf.initialized ? l1if_c_wrap_week_crossover(prep.t_rx_nom - g_ekf.last_tow_sec) : 0.0;
        if (!g_ekf.initialized) {
            if (vout.gps_vel_sats >= 4) {
                l1if_c_ekf_seed_t seed;
                seed.x_ecef = out_sol->x_ecef; seed.y_ecef = out_sol->y_ecef; seed.z_ecef = out_sol->z_ecef;
                seed.clock_bias_m = out_sol->clock_bias_m; seed.vel_valid = out_sol->vel_valid;
                seed.vx_ecef = out_sol->vx_ecef; seed.vy_ecef = out_sol->vy_ecef; seed.vz_ecef = out_sol->vz_ecef;
                seed.clock_drift_ppb = out_sol->clock_drift_ppb; seed.rx_tow_sec = prep.t_rx_nom;
                l1if_c_nav_ekf_init(&g_ekf, &seed);
            }
        } else {
            double dt_clamped = (dt_ekf < 0.0) ? 0.0 : ((dt_ekf > 10.0) ? 10.0 : dt_ekf);
            l1if_c_nav_ekf_predict(&g_ekf, dt_clamped, out_sol->clock_bias_m);
            g_ekf.last_tow_sec = prep.t_rx_nom;

            for (size_t i = 0; i < n; ++i) {
                double dx0 = prep.sv_x[i] - g_ekf.x[0], dy0 = prep.sv_y[i] - g_ekf.x[1], dz0 = prep.sv_z[i] - g_ekf.x[2];
                double r0 = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double theta = L1IF_OMEGA_E_DOT * (r0 / L1IF_C_MPS);
                double x_rot =  prep.sv_x[i] * cos(theta) + prep.sv_y[i] * sin(theta);
                double y_rot = -prep.sv_x[i] * sin(theta) + prep.sv_y[i] * cos(theta);
                double z_rot =  prep.sv_z[i];
                double dx = x_rot - g_ekf.x[0], dy = y_rot - g_ekf.x[1], dz = z_rot - g_ekf.x[2];
                double rho_hat = sqrt(dx * dx + dy * dy + dz * dz);
                if (rho_hat < 1.0) continue;
                double h_pr[8] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0, 0.0, 0.0, 0.0, 0.0 };
                double res_pr = prep.pr_m[i] - (rho_hat + g_ekf.x[3]);
                double pdop_scale = (out_sol->pdop > 3.5) ? ((out_sol->pdop < 9.0) ? out_sol->pdop : 9.0) : 1.0;
                double R_pr = (1.0 / prep.w_sat[i]) * pdop_scale;
                if (R_pr < 2.0) R_pr = 2.0;
                l1if_c_nav_ekf_scalar_update(&g_ekf, h_pr, res_pr, R_pr);
            }
            if (vout.gps_vel_sats >= 4) {
                l1if_c_vel_update_ekf_range_rates(v_obs, n, vout.gps_vel_sats, z_vel, hx_v, hy_v, hz_v, &g_ekf);
            }
            out_sol->x_ecef = g_ekf.x[0]; out_sol->y_ecef = g_ekf.x[1]; out_sol->z_ecef = g_ekf.x[2];
            out_sol->clock_bias_m = g_ekf.x[3];
            l1if_c_ecef_to_lla(out_sol->x_ecef, out_sol->y_ecef, out_sol->z_ecef,
                               &out_sol->lat_deg, &out_sol->lon_deg, &out_sol->alt_m);
            out_sol->vx_ecef = g_ekf.x[4]; out_sol->vy_ecef = g_ekf.x[5]; out_sol->vz_ecef = g_ekf.x[6];
            out_sol->clock_drift_ppb = (g_ekf.x[7] / L1IF_C_MPS) * 1e9;
            out_sol->vel_valid = true;
        }
        l1if_c_vel_compute_enu(out_sol->lat_deg, out_sol->lon_deg,
                               out_sol->vx_ecef, out_sol->vy_ecef, out_sol->vz_ecef,
                               &out_sol->v_east_mps, &out_sol->v_north_mps, &out_sol->v_up_mps,
                               &out_sol->speed_mps, &out_sol->heading_deg);
        g_last_clk_bias_m = out_sol->clock_bias_m;

        l1if_c_waas_pl_t pl;
        l1if_c_waas_compute_protection_levels(
            prep.sv_x, prep.sv_y, prep.sv_z, prep.sigma_sat, n,
            out_sol->x_ecef, out_sol->y_ecef, out_sol->z_ecef, out_sol->lat_deg, out_sol->lon_deg,
            prep.waas_beta2_active, prep.waas_beta1_active, prep.waas_mode == L1IF_WAAS_MODE_BETA3, &pl);
        out_sol->hpl_sbas_m = pl.hpl_sbas_m; out_sol->vpl_sbas_m = pl.vpl_sbas_m;
        out_sol->hpl_sbas_valid = pl.hpl_sbas_valid; out_sol->vpl_sbas_valid = pl.vpl_sbas_valid;
        out_sol->beta2_valid = pl.beta2_valid; out_sol->beta3_valid = pl.beta3_valid;
        out_sol->phase_of_flight = pl.phase_of_flight;

        double true_rx_gps = prep.t_rx_nom - (out_sol->clock_bias_m / L1IF_C_MPS);
        if (true_rx_gps >= 604800.0) true_rx_gps -= 604800.0;
        if (true_rx_gps < 0.0)       true_rx_gps += 604800.0;
        double t_rx_grid = round(true_rx_gps * 5.0) * 0.200;
        out_sol->latch_offset_ms = l1if_c_wrap_week_crossover(t_rx_grid - true_rx_gps) * 1000.0;
        if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
        if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;
        out_sol->rx_tow_sec = (fabs(out_sol->latch_offset_ms) < 1.5) ? t_rx_grid : true_rx_gps;
    }
}
