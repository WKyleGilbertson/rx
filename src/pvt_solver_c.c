#include "pvt_solver_c.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

double l1if_c_pvt_snap_waas_tx(double rx_gps_est,
                               double rho_hat,
                               double atmos_m,
                               double old_tx,
                               double sub_ms,
                               double sv_clk_old,
                               double sv_clk_new,
                               double *out_new_tx,
                               double *out_pr_delta_m) {
    double expected_tx = rx_gps_est - ((rho_hat + atmos_m) / L1IF_C_MPS) + sv_clk_old;
    double n_ms = round((expected_tx + sub_ms * 0.001) * 1000.0);
    double new_tx = (n_ms - sub_ms) * 0.001;
    if (out_new_tx) *out_new_tx = new_tx;
    if (fabs(new_tx - old_tx) > 1e-6) {
        if (out_pr_delta_m) {
            *out_pr_delta_m = ((old_tx - new_tx) + (sv_clk_new - sv_clk_old)) * L1IF_C_MPS;
        }
        return new_tx;
    }
    if (out_pr_delta_m) *out_pr_delta_m = 0.0;
    return old_tx;
}

void l1if_c_pvt_accum_wls_normal_eq(const double *sv_x,
                                    const double *sv_y,
                                    const double *sv_z,
                                    const double *pr_m,
                                    const double *w_sat,
                                    size_t n,
                                    double xu,
                                    double yu,
                                    double zu,
                                    double cdt,
                                    double HT_H[4][4],
                                    double HT_dy[4]) {
    for (int r = 0; r < 4; ++r) {
        HT_dy[r] = 0.0;
        for (int c = 0; c < 4; ++c) HT_H[r][c] = 0.0;
    }
    if (!sv_x || !sv_y || !sv_z || !pr_m || !w_sat || n == 0) return;

    for (size_t i = 0; i < n; ++i) {
        double dx0 = sv_x[i] - xu, dy0 = sv_y[i] - yu, dz0 = sv_z[i] - zu;
        double theta = L1IF_OMEGA_E_DOT * (sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0) / L1IF_C_MPS);
        double x_rot =  sv_x[i] * cos(theta) + sv_y[i] * sin(theta);
        double y_rot = -sv_x[i] * sin(theta) + sv_y[i] * cos(theta);
        double dx = x_rot - xu, dy = y_rot - yu, dz = sv_z[i] - zu;
        double rho_hat = sqrt(dx*dx + dy*dy + dz*dz);
        if (rho_hat < 1.0) continue;

        double w = w_sat[i];
        double h[4] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0 };
        double res  = pr_m[i] - (rho_hat + cdt);
        for (int r = 0; r < 4; ++r) {
            HT_dy[r] += w * h[r] * res;
            for (int c = 0; c < 4; ++c) HT_H[r][c] += w * h[r] * h[c];
        }
    }
}

bool l1if_c_pvt_compute_dops(const double *sv_x,
                             const double *sv_y,
                             const double *sv_z,
                             size_t n,
                             double xu,
                             double yu,
                             double zu,
                             double lat_deg,
                             double lon_deg,
                             double *out_pdop,
                             double *out_hdop,
                             double *out_vdop) {
    if (!sv_x || !sv_y || !sv_z || n == 0) return false;
    double G_H[4][4] = {{0.0}};
    for (size_t i = 0; i < n; ++i) {
        double dx = sv_x[i] - xu, dy = sv_y[i] - yu, dz = sv_z[i] - zu;
        double r = sqrt(dx*dx + dy*dy + dz*dz);
        if (r < 1.0) continue;
        double h[4] = { -dx/r, -dy/r, -dz/r, 1.0 };
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col) G_H[row][col] += h[row] * h[col];
    }

    double q_xyz[3][3] = {{0.0}};
    bool q_ok = true;
    for (int axis = 0; axis < 3; ++axis) {
        double e_vec[4] = {0.0, 0.0, 0.0, 0.0}, col_inv[4] = {0.0};
        e_vec[axis] = 1.0;
        if (l1if_c_solve_4x4(G_H, e_vec, col_inv)) {
            for (int r = 0; r < 3; ++r) q_xyz[r][axis] = col_inv[r];
        } else { q_ok = false; }
    }
    double tr_xyz = q_xyz[0][0] + q_xyz[1][1] + q_xyz[2][2];
    if (!q_ok || !(tr_xyz > 0.0 && tr_xyz < 10000.0)) return false;
    if (out_pdop) *out_pdop = sqrt(tr_xyz);

    double deg2rad = M_PI / 180.0;
    double phi = lat_deg * deg2rad, lam = lon_deg * deg2rad;
    double sp = sin(phi), cp = cos(phi), sl = sin(lam), cl = cos(lam);
    double e_u[3] = { -sl, cl, 0.0 }, n_u[3] = { -sp*cl, -sp*sl, cp }, u_u[3] = { cp*cl, cp*sl, sp };
    double q_ee = 0.0, q_nn = 0.0, q_uu = 0.0;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            q_ee += e_u[r] * q_xyz[r][c] * e_u[c];
            q_nn += n_u[r] * q_xyz[r][c] * n_u[c];
            q_uu += u_u[r] * q_xyz[r][c] * u_u[c];
        }
    if (out_hdop && (q_ee + q_nn > 0.0)) *out_hdop = sqrt(q_ee + q_nn);
    if (out_vdop && (q_uu > 0.0))        *out_vdop = sqrt(q_uu);
    return true;
}

void l1if_c_pvt_eval_raim(const double *sv_x,
                          const double *sv_y,
                          const double *sv_z,
                          const double *pr_m,
                          const double *w_sat,
                          const double *sigma_sat,
                          size_t n,
                          double xu,
                          double yu,
                          double zu,
                          double cdt,
                          bool waas_beta2_active,
                          double *out_max_norm_res,
                          double *out_wsse,
                          size_t *out_worst_idx) {
    double max_norm_res = 0.0, wsse_sum = 0.0;
    size_t worst_sat_idx = 0;
    for (size_t i = 0; i < n; ++i) {
        double dx0 = sv_x[i] - xu, dy0 = sv_y[i] - yu, dz0 = sv_z[i] - zu;
        double theta = L1IF_OMEGA_E_DOT * (sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0) / L1IF_C_MPS);
        double x_rot =  sv_x[i] * cos(theta) + sv_y[i] * sin(theta);
        double y_rot = -sv_x[i] * sin(theta) + sv_y[i] * cos(theta);
        double rho = sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (sv_z[i] - zu)*(sv_z[i] - zu));
        double err = fabs(pr_m[i] - (rho + cdt));
        wsse_sum += w_sat[i] * (err * err);
        double limit = waas_beta2_active
            ? clamp_d(3.5 * sigma_sat[i], 4.5, 15.0)
            : clamp_d(4.0 * sigma_sat[i], 10.0, 25.0);
        double norm_err = err / limit;
        if (norm_err > max_norm_res) { max_norm_res = norm_err; worst_sat_idx = i; }
    }
    if (out_max_norm_res) *out_max_norm_res = max_norm_res;
    if (out_wsse)         *out_wsse         = wsse_sum;
    if (out_worst_idx)    *out_worst_idx    = worst_sat_idx;
}
