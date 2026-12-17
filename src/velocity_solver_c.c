#include "velocity_solver_c.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double max_d(double a, double b) {
    return (a > b) ? a : b;
}

void l1if_c_vel_solve_wls(const l1if_c_vel_obs_t *obs,
                          size_t n,
                          double xu,
                          double yu,
                          double zu,
                          double *z_vel,
                          double *hx_v,
                          double *hy_v,
                          double *hz_v,
                          l1if_c_vel_wls_out_t *out) {
    if (!out) return;
    out->gps_vel_sats = 0;
    out->vel_valid = false;
    out->vx_ecef = 0.0;
    out->vy_ecef = 0.0;
    out->vz_ecef = 0.0;
    out->clock_drift_ppb = 0.0;
    if (!obs || n == 0 || !z_vel || !hx_v || !hy_v || !hz_v) return;

    for (size_t i = 0; i < n; ++i) {
        z_vel[i] = 0.0;
        hx_v[i] = 0.0;
        hy_v[i] = 0.0;
        hz_v[i] = 0.0;
        if (!obs[i].is_sbas) out->gps_vel_sats++;
    }

    double HT_Hv[4][4] = {{0.0}};
    double HT_zv[4]    = {0.0};

    for (size_t i = 0; i < n; ++i) {
        if (out->gps_vel_sats >= 4 && obs[i].is_sbas) continue;

        double t0 = obs[i].tx_time_sec;
        double x_m = 0.0, y_m = 0.0, z_m = 0.0, clk_m = 0.0;
        double x_p = 0.0, y_p = 0.0, z_p = 0.0, clk_p = 0.0;
        if (!obs[i].is_sbas) {
            if (!obs[i].eph) continue;
            l1if_c_compute_sat_pos_clock(obs[i].eph, t0 - 0.05, &x_m, &y_m, &z_m, &clk_m);
            l1if_c_compute_sat_pos_clock(obs[i].eph, t0 + 0.05, &x_p, &y_p, &z_p, &clk_p);
        } else {
            if (!obs[i].waas_eph) continue;
            l1if_c_compute_waas_pos_clock(obs[i].waas_eph, t0 - 0.05, &x_m, &y_m, &z_m, &clk_m);
            l1if_c_compute_waas_pos_clock(obs[i].waas_eph, t0 + 0.05, &x_p, &y_p, &z_p, &clk_p);
        }

        double vx_sv = (x_p - x_m) * 10.0;
        double vy_sv = (y_p - y_m) * 10.0;
        double vz_sv = (z_p - z_m) * 10.0;
        double clk_drift_sv_mps = ((clk_p - clk_m) * 10.0) * L1IF_C_MPS;

        double dx0 = obs[i].sv_x - xu;
        double dy0 = obs[i].sv_y - yu;
        double dz0 = obs[i].sv_z - zu;
        double r0  = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
        double theta = L1IF_OMEGA_E_DOT * (r0 / L1IF_C_MPS);
        double c_th = cos(theta), s_th = sin(theta);

        double x_rot  =  obs[i].sv_x * c_th + obs[i].sv_y * s_th;
        double y_rot  = -obs[i].sv_x * s_th + obs[i].sv_y * c_th;
        double vx_rot =  vx_sv * c_th + vy_sv * s_th;
        double vy_rot = -vx_sv * s_th + vy_sv * c_th;
        double vz_rot =  vz_sv;

        double dx = x_rot - xu, dy = y_rot - yu, dz = obs[i].sv_z - zu;
        double rho = sqrt(dx * dx + dy * dy + dz * dz);
        if (rho < 1.0) continue;

        double ux = dx / rho, uy = dy / rho, uz = dz / rho;
        hx_v[i] = -ux;
        hy_v[i] = -uy;
        hz_v[i] = -uz;
        double h[4] = { -ux, -uy, -uz, 1.0 };

        double pr_rate_meas = -obs[i].doppler_hz * L1IF_L1_WAVELENGTH_M;
        double sv_los_vel   = ux * vx_rot + uy * vy_rot + uz * vz_rot;
        z_vel[i]            = pr_rate_meas - sv_los_vel + clk_drift_sv_mps;

        double w = obs[i].w_sat;
        for (int r = 0; r < 4; ++r) {
            HT_zv[r] += w * h[r] * z_vel[i];
            for (int c = 0; c < 4; ++c) {
                HT_Hv[r][c] += w * h[r] * h[c];
            }
        }
    }

    double v_sol[4] = {0.0};
    if (l1if_c_solve_4x4(HT_Hv, HT_zv, v_sol)) {
        double max_vel_res_mps = 0.0;
        for (size_t i = 0; i < n; ++i) {
            if (out->gps_vel_sats >= 4 && obs[i].is_sbas) continue;
            double pred = hx_v[i] * v_sol[0] + hy_v[i] * v_sol[1] +
                          hz_v[i] * v_sol[2] + v_sol[3];
            max_vel_res_mps = max_d(max_vel_res_mps, fabs(z_vel[i] - pred));
        }

        double drift_ppb = (v_sol[3] / L1IF_C_MPS) * 1e9;
        if (max_vel_res_mps < 1.5 && fabs(drift_ppb) < 5000.0) {
            out->vx_ecef = v_sol[0];
            out->vy_ecef = v_sol[1];
            out->vz_ecef = v_sol[2];
            out->clock_drift_ppb = drift_ppb;
            out->vel_valid = true;
        }
    }
}

void l1if_c_vel_update_ekf_range_rates(const l1if_c_vel_obs_t *obs,
                                       size_t n,
                                       int gps_vel_sats,
                                       const double *z_vel,
                                       const double *hx_v,
                                       const double *hy_v,
                                       const double *hz_v,
                                       l1if_c_nav_ekf_t *ekf) {
    if (!obs || !z_vel || !hx_v || !hy_v || !hz_v || !ekf) return;
    if (gps_vel_sats < 4) return;
    for (size_t i = 0; i < n; ++i) {
        if (gps_vel_sats >= 4 && obs[i].is_sbas) continue;
        if (hx_v[i] == 0.0 && hy_v[i] == 0.0 && hz_v[i] == 0.0) continue;

        double h_rr[8] = { 0.0, 0.0, 0.0, 0.0, hx_v[i], hy_v[i], hz_v[i], 1.0 };
        double pred_rr = hx_v[i] * ekf->x[4] + hy_v[i] * ekf->x[5] +
                         hz_v[i] * ekf->x[6] + ekf->x[7];
        double res_rr  = z_vel[i] - pred_rr;
        double w_safe  = (obs[i].w_sat > 1e-12) ? obs[i].w_sat : 1e-12;
        double R_rr    = max_d(0.04, 0.05 / w_safe);
        l1if_c_nav_ekf_scalar_update(ekf, h_rr, res_rr, R_rr);
    }
}

void l1if_c_vel_compute_enu(double lat_deg,
                            double lon_deg,
                            double vx_ecef,
                            double vy_ecef,
                            double vz_ecef,
                            double *v_east_mps,
                            double *v_north_mps,
                            double *v_up_mps,
                            double *speed_mps,
                            double *heading_deg) {
    double phi = lat_deg * (M_PI / 180.0);
    double lam = lon_deg * (M_PI / 180.0);
    double s_p = sin(phi), c_p = cos(phi);
    double s_l = sin(lam), c_l = cos(lam);

    double ve = -s_l * vx_ecef + c_l * vy_ecef;
    double vn = -s_p * c_l * vx_ecef - s_p * s_l * vy_ecef + c_p * vz_ecef;
    double vu =  c_p * c_l * vx_ecef + c_p * s_l * vy_ecef + s_p * vz_ecef;

    if (v_east_mps)  *v_east_mps  = ve;
    if (v_north_mps) *v_north_mps = vn;
    if (v_up_mps)    *v_up_mps    = vu;
    if (speed_mps)   *speed_mps   = sqrt(ve * ve + vn * vn);
    if (heading_deg) {
        double hdg = atan2(ve, vn) * (180.0 / M_PI);
        if (hdg < 0.0) hdg += 360.0;
        *heading_deg = hdg;
    }
}
