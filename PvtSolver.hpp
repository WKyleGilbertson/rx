#pragma once
#include <vector>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "Ephemeris.h"

struct SatObservation {
    int prn;
    double tx_time_sec;   // Precise satellite transmit time (GPS TOW in seconds)
    double doppler_hz;
    double cn0_dbhz;
    Ephemeris eph;
};

struct PvtSolution {
    bool valid = false;
    int num_sats = 0;
    double x_ecef = 0.0;
    double y_ecef = 0.0;
    double z_ecef = 0.0;
    double clock_bias_m = 0.0;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    double pdop = 99.9;
    double rx_tow_sec = 0.0;
};

class PvtSolver {
public:
    static constexpr double C_MPS        = 299792458.0;
    static constexpr double MU_EARTH     = 3.986005e14;
    static constexpr double OMEGA_E_DOT  = 7.2921151467e-5;
    static constexpr double F_REL        = -4.442807633e-10;
    static constexpr double WGS84_A      = 6378137.0;
    static constexpr double WGS84_E2     = 0.00669437999014;

    static double wrap_week_crossover(double dt) {
        if (dt >  302400.0) dt -= 604800.0;
        if (dt < -302400.0) dt += 604800.0;
        return dt;
    }

    // Compute Satellite ECEF (X, Y, Z) and Clock Correction (seconds) at transmit time t_tx
    static void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                                     double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec)
    {
        double A = e.sqrta * e.sqrta;
        double n0 = std::sqrt(MU_EARTH / (A * A * A));
        double n = n0 + e.dn;

        // 1. First-pass clock correction
        double dt_c = wrap_week_crossover(t_tx - (double)e.toc);
        double clk_corr = e.af0 + e.af1 * dt_c + e.af2 * dt_c * dt_c - e.tgd;
        double t_k_time = t_tx - clk_corr;

        // 2. Kepler's Equation for Eccentric Anomaly E_k
        double tk = wrap_week_crossover(t_k_time - (double)e.toe);
        double Mk = e.m0 + n * tk;
        double Ek = Mk;
        for (int iter = 0; iter < 10; ++iter) {
            double f  = Ek - e.ecc * std::sin(Ek) - Mk;
            double fp = 1.0 - e.ecc * std::cos(Ek);
            Ek -= f / fp;
        }

        // 3. Relativistic correction
        double dtr = F_REL * e.ecc * e.sqrta * std::sin(Ek);
        sv_clk_sec = clk_corr + dtr;

        // Recompute tk with relativistic correction included
        tk = wrap_week_crossover((t_tx - sv_clk_sec) - (double)e.toe);
        Mk = e.m0 + n * tk;
        Ek = Mk;
        for (int iter = 0; iter < 10; ++iter) {
            Ek -= (Ek - e.ecc * std::sin(Ek) - Mk) / (1.0 - e.ecc * std::cos(Ek));
        }

        // 4. True Anomaly v_k and Argument of Latitude Phi_k
        double sin_v = std::sqrt(1.0 - e.ecc * e.ecc) * std::sin(Ek) / (1.0 - e.ecc * std::cos(Ek));
        double cos_v = (std::cos(Ek) - e.ecc) / (1.0 - e.ecc * std::cos(Ek));
        double vk = std::atan2(sin_v, cos_v);
        double Phik = vk + e.omega;

        // 5. Second Harmonic Perturbations
        double sin2Phi = std::sin(2.0 * Phik);
        double cos2Phi = std::cos(2.0 * Phik);

        double du = e.cus * sin2Phi + e.cuc * cos2Phi;
        double dr = e.crs * sin2Phi + e.crc * cos2Phi;
        double di = e.cis * sin2Phi + e.cic * cos2Phi;

        double uk = Phik + du;
        double rk = A * (1.0 - e.ecc * std::cos(Ek)) + dr;
        double ik = e.i0 + di + e.iDot * tk;

        // 6. Positions in Orbital Plane
        double xk_prime = rk * std::cos(uk);
        double yk_prime = rk * std::sin(uk);

        // 7. Corrected Longitude of Ascending Node
        double Omegak = e.omega0 + (e.omegaDot - OMEGA_E_DOT) * tk - OMEGA_E_DOT * (double)e.toe;

        // 8. Earth-Fixed ECEF Coordinates (at time of transmission)
        sv_x = xk_prime * std::cos(Omegak) - yk_prime * std::cos(ik) * std::sin(Omegak);
        sv_y = xk_prime * std::sin(Omegak) + yk_prime * std::cos(ik) * std::cos(Omegak);
        sv_z = yk_prime * std::sin(ik);
    }

    static void ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m) {
        double p = std::sqrt(x * x + y * y);
        if (p < 1.0) {
            lat_deg = 0.0; lon_deg = 0.0; alt_m = 0.0;
            return;
        }
        lon_deg = std::atan2(y, x) * (180.0 / M_PI);
        double lat = std::atan2(z, p * (1.0 - WGS84_E2));
        double N = WGS84_A;
        for (int i = 0; i < 6; ++i) {
            double sin_lat = std::sin(lat);
            N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
            alt_m = (p / std::cos(lat)) - N;
            lat = std::atan2(z, p * (1.0 - WGS84_E2 * (N / (N + alt_m))));
        }
        lat_deg = lat * (180.0 / M_PI);
    }

    // Solve 4x4 linear system A * x = b using Gaussian elimination with partial pivoting
    static bool solve_4x4(double A[4][4], double b[4], double x[4]) {
        double M[4][5];
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) M[r][c] = A[r][c];
            M[r][4] = b[r];
        }
        for (int k = 0; k < 4; ++k) {
            int pivot = k;
            double max_v = std::fabs(M[k][k]);
            for (int r = k + 1; r < 4; ++r) {
                if (std::fabs(M[r][k]) > max_v) {
                    max_v = std::fabs(M[r][k]);
                    pivot = r;
                }
            }
            if (max_v < 1e-12) return false;
            if (pivot != k) {
                for (int c = k; c <= 4; ++c) std::swap(M[k][c], M[pivot][c]);
            }
            for (int r = k + 1; r < 4; ++r) {
                double factor = M[r][k] / M[k][k];
                for (int c = k; c <= 4; ++c) M[r][c] -= factor * M[k][c];
            }
        }
        for (int r = 3; r >= 0; --r) {
            double sum = M[r][4];
            for (int c = r + 1; c < 4; ++c) sum -= M[r][c] * x[c];
            x[r] = sum / M[r][r];
        }
        return true;
    }

    static PvtSolution solve(const std::vector<SatObservation>& obs, const PvtSolution& last_fix = PvtSolution()) {
        PvtSolution sol;
        sol.num_sats = (int)obs.size();
        if (obs.size() < 4) return sol;

        // 1. Rigorous Pre-Fit Median Filter on Raw Transmit Times (TOW)
        // Earth-to-orbit transit time varies strictly between ~67 ms and ~86 ms.
        // Therefore, ALL valid SVs must have tx_times within an 18 ms window of each other.
        std::vector<double> tx_list;
        for (const auto& o : obs) tx_list.push_back(o.tx_time_sec);
        std::sort(tx_list.begin(), tx_list.end());
        double med_tx = tx_list[tx_list.size() / 2];

        std::vector<SatObservation> clean_obs;
        for (const auto& o : obs) {
            double dt = std::fabs(o.tx_time_sec - med_tx);
            // Drop any observation with a 1ms or 20ms bit/code slip
            if (dt < 0.018) {
                clean_obs.push_back(o);
            }
        }

        sol.num_sats = (int)clean_obs.size();
        if (clean_obs.size() < 4) return sol;

        // Nominal receiver time reference
        double max_tx = clean_obs[0].tx_time_sec;
        for (const auto& o : clean_obs) {
            if (o.tx_time_sec > max_tx) max_tx = o.tx_time_sec;
        }
        double t_rx_nom = max_tx + 0.075;
        sol.rx_tow_sec = t_rx_nom;

        // 2. Precompute satellite ECEF positions and clock corrections
        const size_t N = clean_obs.size();
        std::vector<double> sv_x(N), sv_y(N), sv_z(N), pr_m(N);

        for (size_t i = 0; i < N; ++i) {
            double clk_sec = 0.0;
            compute_sat_pos_clock(clean_obs[i].eph, clean_obs[i].tx_time_sec,
                                  sv_x[i], sv_y[i], sv_z[i], clk_sec);
            pr_m[i] = ((t_rx_nom - clean_obs[i].tx_time_sec) + clk_sec) * C_MPS;
        }

        // 3. Iterative Least-Squares Solver
        double xu = last_fix.valid ? last_fix.x_ecef : -1288000.0;
        double yu = last_fix.valid ? last_fix.y_ecef : -4720000.0;
        double zu = last_fix.valid ? last_fix.z_ecef :  4070000.0;
        double cdt = last_fix.valid ? last_fix.clock_bias_m : 0.0;

        for (int iter = 0; iter < 10; ++iter) {
            double HT_H[4][4] = {{0}};
            double HT_dy[4]   = {0};

            for (size_t i = 0; i < N; ++i) {
                double dx0 = sv_x[i] - xu;
                double dy0 = sv_y[i] - yu;
                double dz0 = sv_z[i] - zu;
                double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double tau = r0 / C_MPS;

                // Sagnac frame rotation
                double theta = OMEGA_E_DOT * tau;
                double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
                double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
                double z_rot =  sv_z[i];

                double dx = x_rot - xu;
                double dy = y_rot - yu;
                double dz = z_rot - zu;
                double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (rho_hat < 1.0) continue;

                double h[4] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0 };
                double res  = pr_m[i] - (rho_hat + cdt);

                for (int r = 0; r < 4; ++r) {
                    HT_dy[r] += h[r] * res;
                    for (int c = 0; c < 4; ++c) {
                        HT_H[r][c] += h[r] * h[c];
                    }
                }
            }

            double delta[4] = {0};
            if (!solve_4x4(HT_H, HT_dy, delta)) return sol;

            double step_len = std::sqrt(delta[0]*delta[0] + delta[1]*delta[1] + delta[2]*delta[2]);
            if (step_len > 1000000.0) {
                double scale = 1000000.0 / step_len;
                delta[0] *= scale; delta[1] *= scale; delta[2] *= scale; delta[3] *= scale;
            }

            xu  += delta[0];
            yu  += delta[1];
            zu  += delta[2];
            cdt += delta[3];

            if (step_len < 1e-4) break;
        }

        // 4. Compute PDOP
        double HT_H[4][4] = {{0}};
        for (size_t i = 0; i < N; ++i) {
            double dx = sv_x[i] - xu, dy = sv_y[i] - yu, dz = sv_z[i] - zu;
            double r = std::sqrt(dx*dx + dy*dy + dz*dz);
            double h[4] = { -dx/r, -dy/r, -dz/r, 1.0 };
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 4; ++col)
                    HT_H[row][col] += h[row] * h[col];
        }
        double tr_xyz = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            double e_vec[4] = {0, 0, 0, 0};
            e_vec[axis] = 1.0;
            double col_inv[4] = {0};
            if (solve_4x4(HT_H, e_vec, col_inv)) {
                tr_xyz += col_inv[axis];
            }
        }
        if (tr_xyz > 0.0 && tr_xyz < 10000.0) {
            sol.pdop = std::sqrt(tr_xyz);
        }

        sol.x_ecef = xu;
        sol.y_ecef = yu;
        sol.z_ecef = zu;
        sol.clock_bias_m = cdt;
        ecef_to_lla(xu, yu, zu, sol.lat_deg, sol.lon_deg, sol.alt_m);

        // 5. Autonomous Fault Detection and Exclusion (RAIM)
        // Check post-fit residuals against an 80m threshold
        double max_res = 0.0;
        size_t worst_sat_idx = 0;

        for (size_t i = 0; i < N; ++i) {
            double dx0 = sv_x[i] - xu, dy0 = sv_y[i] - yu, dz0 = sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double tau = r0 / C_MPS;
            double theta = OMEGA_E_DOT * tau;
            double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
            double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
            double rho = std::sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (sv_z[i] - zu)*(sv_z[i] - zu));
            double err = std::fabs(pr_m[i] - (rho + cdt));

            if (err > max_res) {
                max_res = err;
                worst_sat_idx = i;
            }
        }

        // If an outlier exceeds 80 meters and we have >= 5 SVs, drop the single worst SV and re-solve
        if (max_res > 80.0 && N >= 5) {
            std::vector<SatObservation> subset;
            for (size_t i = 0; i < N; ++i) {
                if (i != worst_sat_idx) subset.push_back(clean_obs[i]);
            }
            return solve(subset, last_fix);
        }

        // Plausibility gate: altitude between -500m and 5000m, residual < 80m, PDOP < 20
        if (max_res < 80.0 && sol.pdop < 20.0 && sol.alt_m > -500.0 && sol.alt_m < 5000.0 && !std::isnan(sol.lat_deg)) {
            sol.valid = true;
        }

        return sol;
    }
};