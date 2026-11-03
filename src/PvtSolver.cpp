#include "PvtSolver.hpp"

double PvtSolver::wrap_week_crossover(double dt) {
    if (dt >  302400.0) dt -= 604800.0;
    if (dt < -302400.0) dt += 604800.0;
    return dt;
}

void PvtSolver::compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                                      double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec)
{
    double A = e.sqrta * e.sqrta;
    double n0 = std::sqrt(MU_EARTH / (A * A * A));
    double n = n0 + e.dn;

    double dt_c = wrap_week_crossover(t_tx - (double)e.toc);
    double clk_corr = e.af0 + e.af1 * dt_c + e.af2 * dt_c * dt_c - e.tgd;
    double t_k_time = t_tx - clk_corr;

    double tk = wrap_week_crossover(t_k_time - (double)e.toe);
    double Mk = e.m0 + n * tk;
    double Ek = Mk;
    for (int iter = 0; iter < 10; ++iter) {
        double f  = Ek - e.ecc * std::sin(Ek) - Mk;
        double fp = 1.0 - e.ecc * std::cos(Ek);
        Ek -= f / fp;
    }

    double dtr = F_REL * e.ecc * e.sqrta * std::sin(Ek);
    sv_clk_sec = clk_corr + dtr;

    tk = wrap_week_crossover((t_tx - sv_clk_sec) - (double)e.toe);
    Mk = e.m0 + n * tk;
    Ek = Mk;
    for (int iter = 0; iter < 10; ++iter) {
        Ek -= (Ek - e.ecc * std::sin(Ek) - Mk) / (1.0 - e.ecc * std::cos(Ek));
    }

    double sin_v = std::sqrt(1.0 - e.ecc * e.ecc) * std::sin(Ek) / (1.0 - e.ecc * std::cos(Ek));
    double cos_v = (std::cos(Ek) - e.ecc) / (1.0 - e.ecc * std::cos(Ek));
    double vk = std::atan2(sin_v, cos_v);
    double Phik = vk + e.omega;

    double sin2Phi = std::sin(2.0 * Phik);
    double cos2Phi = std::cos(2.0 * Phik);

    double du = e.cus * sin2Phi + e.cuc * cos2Phi;
    double dr = e.crs * sin2Phi + e.crc * cos2Phi;
    double di = e.cis * sin2Phi + e.cic * cos2Phi;

    double uk = Phik + du;
    double rk = A * (1.0 - e.ecc * std::cos(Ek)) + dr;
    double ik = e.i0 + di + e.iDot * tk;

    double xk_prime = rk * std::cos(uk);
    double yk_prime = rk * std::sin(uk);

    double Omegak = e.omega0 + (e.omegaDot - OMEGA_E_DOT) * tk - OMEGA_E_DOT * (double)e.toe;

    sv_x = xk_prime * std::cos(Omegak) - yk_prime * std::cos(ik) * std::sin(Omegak);
    sv_y = xk_prime * std::sin(Omegak) + yk_prime * std::cos(ik) * std::cos(Omegak);
    sv_z = yk_prime * std::sin(ik);
}

void PvtSolver::compute_waas_pos_clock(const WaasEphemeris& e, double t_tx, 
                                       double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) 
{
    // 1. Convert input t_tx (GPS TOW: 0..604800) unconditionally to Time-of-Day (0..86400)
    double sec_in_day = std::fmod(t_tx, 86400.0);
    if (sec_in_day < 0.0) sec_in_day += 86400.0;

    // 2. Compute dt relative to e.toa (which is always 0..86384)
    double dt = sec_in_day - (double)e.toa;

    // 3. Midnight rollover protection (+-12 hours)
    if (dt >  43200.0) dt -= 86400.0;
    if (dt < -43200.0) dt += 86400.0;

    // 4. Clock correction (DO-229D Eq. A-45)
    sv_clk_sec = e.af0 + e.af1 * dt;

    // 5. Kinematic orbital propagation (DO-229D Eq. A-44)
    double dt2 = 0.5 * dt * dt;
    sv_x = e.x + e.vx * dt + e.ax * dt2;
    sv_y = e.y + e.vy * dt + e.ay * dt2;
    sv_z = e.z + e.vz * dt + e.az * dt2;
}

void PvtSolver::ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m) {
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

void PvtSolver::compute_az_el(double sv_x, double sv_y, double sv_z,
                              double rx_x, double rx_y, double rx_z,
                              double lat_deg, double lon_deg,
                              double& az_deg, double& el_deg) 
{
    double dx = sv_x - rx_x;
    double dy = sv_y - rx_y;
    double dz = sv_z - rx_z;

    double phi = lat_deg * M_PI / 180.0;
    double lam = lon_deg * M_PI / 180.0;
    double sin_phi = std::sin(phi), cos_phi = std::cos(phi);
    double sin_lam = std::sin(lam), cos_lam = std::cos(lam);

    double e = -sin_lam * dx + cos_lam * dy;
    double n = -sin_phi * cos_lam * dx - sin_phi * sin_lam * dy + cos_phi * dz;
    double u =  cos_phi * cos_lam * dx + cos_phi * sin_lam * dy + sin_phi * dz;

    az_deg = std::atan2(e, n) * 180.0 / M_PI;
    if (az_deg < 0.0) az_deg += 360.0;
    el_deg = std::asin(u / std::sqrt(e*e + n*n + u*u)) * 180.0 / M_PI;
}

double PvtSolver::compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                        double rx_x, double rx_y, double rx_z,
                                        double t_gps_sec)
{
    double r_rx = std::sqrt(rx_x * rx_x + rx_y * rx_y + rx_z * rx_z);
    if (r_rx < 6000000.0) return 0.0;

    double lat_deg = 0.0, lon_deg = 0.0, alt_m = 0.0;
    ecef_to_lla(rx_x, rx_y, rx_z, lat_deg, lon_deg, alt_m);

    double az_deg = 0.0, el_deg = 0.0;
    compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, lat_deg, lon_deg, az_deg, el_deg);
    if (el_deg < 2.0) return 0.0;

    double el_rad = el_deg * (M_PI / 180.0);
    double h_km = std::clamp(alt_m * 0.001, 0.0, 10.0);
    double tropo_m = (2.312 * std::exp(-h_km / 7.0)) / (std::sin(el_rad) + 0.0121);

    double iono_m = 0.0;
    IonoParams iono = ConstellationManager::getInstance().getIono();
    if (iono.isValid) {
        double el_sc  = el_deg / 180.0;
        double az_rad = az_deg * (M_PI / 180.0);
        double phi_u  = lat_deg / 180.0;
        double lam_u  = lon_deg / 180.0;

        double psi = (0.0137 / (el_sc + 0.11)) - 0.022;
        double phi_i = std::clamp(phi_u + psi * std::cos(az_rad), -0.416, 0.416);
        double lam_i = lam_u + (psi * std::sin(az_rad)) / std::cos(phi_i * M_PI);
        double phi_m = phi_i + 0.064 * std::cos((lam_i - 1.616) * M_PI);

        double t_local = std::fmod(43200.0 * lam_i + t_gps_sec, 86400.0);
        if (t_local < 0.0) t_local += 86400.0;

        double amp = iono.alpha[0] + phi_m * (iono.alpha[1] + phi_m * (iono.alpha[2] + phi_m * iono.alpha[3]));
        if (amp < 0.0) amp = 0.0;
        double per = iono.beta[0]  + phi_m * (iono.beta[1]  + phi_m * (iono.beta[2]  + phi_m * iono.beta[3]));
        if (per < 72000.0) per = 72000.0;

        double x_i = 2.0 * M_PI * (t_local - 50400.0) / per;
        double F   = 1.0 + 16.0 * std::pow(0.53 - el_sc, 3.0);
        double t_iono_sec = F * ((std::fabs(x_i) < 1.57)
            ? (5.0e-9 + amp * (1.0 - (x_i * x_i) / 2.0 + std::pow(x_i, 4.0) / 24.0))
            : 5.0e-9);
        iono_m = t_iono_sec * C_MPS;
    }
    return tropo_m + iono_m;
}

bool PvtSolver::solve_4x4(double A[4][4], double b[4], double x[4]) {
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

namespace {

struct NavEkf {
    bool initialized = false;
    double x[8] = {0.0}; // [x, y, z, cdt_m, vx, vy, vz, cdt_dot_mps]
    double P[8][8] = {{0.0}};
    double last_tow_sec = -1.0;

    void reset() {
        initialized = false;
        last_tow_sec = -1.0;
    }

    void init(const PvtSolution& sol) {
        x[0] = sol.x_ecef;
        x[1] = sol.y_ecef;
        x[2] = sol.z_ecef;
        x[3] = sol.clock_bias_m;
        x[4] = sol.vel_valid ? sol.vx_ecef : 0.0;
        x[5] = sol.vel_valid ? sol.vy_ecef : 0.0;
        x[6] = sol.vel_valid ? sol.vz_ecef : 0.0;
        x[7] = (sol.clock_drift_ppb * 1e-9) * PvtSolver::C_MPS;

        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 8; ++j)
                P[i][j] = 0.0;

        for (int i = 0; i < 3; ++i) P[i][i] = 25.0;   // 5 m initial pos std
        P[3][3] = 100.0;                               // 10 m initial clk bias std
        for (int i = 4; i < 7; ++i) P[i][i] = 1.0;    // 1 m/s initial vel std
        P[7][7] = 4.0;                                 // 2 m/s initial clk drift std

        last_tow_sec = sol.rx_tow_sec;
        initialized = true;
    }

    void predict(double dt, double wls_cdt_m) {
        // Synchronize EKF clock bias state across any 1ms virtual clock steering handover
        double clk_jump = wls_cdt_m - (x[3] + x[7] * dt);
        double ms_step = std::round((clk_jump / PvtSolver::C_MPS) * 1000.0) * 0.001;
        if (std::fabs(ms_step) >= 0.0009) {
            x[3] += ms_step * PvtSolver::C_MPS;
        }

        // State propagation: x_k|k-1 = F * x_k-1
        for (int i = 0; i < 4; ++i) {
            x[i] += x[i + 4] * dt;
        }

        // Covariance propagation: P = F * P * F^T + Q
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 8; ++j) {
                P[i][j] += dt * P[i + 4][j];
            }
        }
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 4; ++j) {
                P[i][j] += dt * P[i][j + 4];
            }
        }

        // Process noise Q (tuned for 5 Hz / 200 ms update rate)
        double q_pos   = 0.02 * dt;   // (m^2) allows smooth trajectory tracking
        double q_vel   = 0.005 * dt;  // (m^2/s^2) ~7 cm/s/sqrt(s) random walk
        double q_clk   = 2.0 * dt;    // (m^2) TCXO phase noise
        double q_drift = 0.05 * dt;   // (m^2/s^2) TCXO frequency random walk

        for (int i = 0; i < 3; ++i) P[i][i] += q_pos;
        P[3][3] += q_clk;
        for (int i = 4; i < 7; ++i) P[i][i] += q_vel;
        P[7][7] += q_drift;
    }

    void scalar_update(const double h[8], double y_res, double R_var) {
        double Ph[8] = {0.0};
        double S = R_var;
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                Ph[i] += P[i][j] * h[j];
            }
            S += h[i] * Ph[i];
        }
        if (S <= 1e-9) return;

        // DO-229E Appendix R (§R.3.2.1): 3-sigma Mahalanobis innovation gate (r_scale = 9.0)
        if ((y_res * y_res) > 9.0 * S) return;

        double K[8];
        for (int i = 0; i < 8; ++i) {
            K[i] = Ph[i] / S;
            x[i] += K[i] * y_res;
        }

        // Joseph-form covariance update: P = (I - K*h)*P*(I - K*h)^T + K*R*K^T
        double I_Kh[8][8] = {{0.0}};
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                I_Kh[i][j] = (i == j ? 1.0 : 0.0) - K[i] * h[j];
            }
        }
        double tmp[8][8] = {{0.0}};
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                for (int k = 0; k < 8; ++k) {
                    tmp[i][j] += I_Kh[i][k] * P[k][j];
                }
            }
        }
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                double sum = 0.0;
                for (int k = 0; k < 8; ++k) {
                    sum += tmp[i][k] * I_Kh[j][k];
                }
                P[i][j] = sum + K[i] * R_var * K[j];
            }
        }
        // Enforce exact symmetry
        for (int i = 0; i < 8; ++i) {
            for (int j = i + 1; j < 8; ++j) {
                double avg = 0.5 * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = avg;
            }
        }
    }
    /*
    void scalar_update(const double h[8], double y_res, double R_var) {
        double Ph[8] = {0.0};
        double S = R_var;
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                Ph[i] += P[i][j] * h[j];
            }
            S += h[i] * Ph[i];
        }
        if (S <= 1e-9) return;

        // 5-sigma Mahalanobis innovation gate
        if ((y_res * y_res) > 25.0 * S) return;

        double K[8];
        for (int i = 0; i < 8; ++i) {
            K[i] = Ph[i] / S;
            x[i] += K[i] * y_res;
        }

        // Joseph-form covariance update: P = (I - K*h)*P*(I - K*h)^T + K*R*K^T
        double I_Kh[8][8] = {{0.0}};
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                I_Kh[i][j] = (i == j ? 1.0 : 0.0) - K[i] * h[j];
            }
        }
        double tmp[8][8] = {{0.0}};
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                for (int k = 0; k < 8; ++k) {
                    tmp[i][j] += I_Kh[i][k] * P[k][j];
                }
            }
        }
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                double sum = 0.0;
                for (int k = 0; k < 8; ++k) {
                    sum += tmp[i][k] * I_Kh[j][k];
                }
                P[i][j] = sum + K[i] * R_var * K[j];
            }
        }
        // Enforce exact symmetry
        for (int i = 0; i < 8; ++i) {
            for (int j = i + 1; j < 8; ++j) {
                double avg = 0.5 * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = avg;
            }
        }
    } */
};

static NavEkf g_ekf;
static double g_last_nom_tow = -1.0;

} // namespace

void PvtSolver::reset_ekf() {
    g_ekf.reset();
    g_last_nom_tow = -1.0;
}

PvtSolution PvtSolver::solve(const std::vector<SatObservation>& obs, const PvtSolution& last_fix) {
    PvtSolution sol;
    sol.num_sats = (int)obs.size();
    if (obs.size() < 4) return sol;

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
            if (std::fabs(o.tx_time_sec - med_tx) < 0.018) {
                coarse_obs.push_back(o);
            }
        } else {
            coarse_obs.push_back(o);
        }
    }
    if (coarse_obs.size() < 4) return sol;

    double xu = g_ekf.initialized ? g_ekf.x[0] : (last_fix.valid ? last_fix.x_ecef : -1288000.0);
    double yu = g_ekf.initialized ? g_ekf.x[1] : (last_fix.valid ? last_fix.y_ecef : -4720000.0);
    double zu = g_ekf.initialized ? g_ekf.x[2] : (last_fix.valid ? last_fix.z_ecef :  4070000.0);
    double cdt = last_fix.valid ? last_fix.clock_bias_m : 0.0;

    const size_t M_coarse = coarse_obs.size();
    std::vector<double> c_svx(M_coarse), c_svy(M_coarse), c_svz(M_coarse), c_clk(M_coarse), c_rx_gps(M_coarse);
    std::vector<double> gps_rx_list;

    for (size_t i = 0; i < M_coarse; ++i) {
        if (!coarse_obs[i].is_sbas) {
            compute_sat_pos_clock(coarse_obs[i].eph, coarse_obs[i].tx_time_sec,
                                  c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

            double dx0 = c_svx[i] - xu, dy0 = c_svy[i] - yu, dz0 = c_svz[i] - zu;
            double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
            double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
            double rho = std::sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (c_svz[i] - zu)*(c_svz[i] - zu));

            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / C_MPS);
            gps_rx_list.push_back(c_rx_gps[i]);
        }
    }

    if (gps_rx_list.empty()) return sol;
    std::sort(gps_rx_list.begin(), gps_rx_list.end());
    double med_rx_gps = gps_rx_list[gps_rx_list.size() / 2];

    for (size_t i = 0; i < M_coarse; ++i) {
        if (coarse_obs[i].is_sbas) {
            compute_waas_pos_clock(coarse_obs[i].waas_eph, med_rx_gps - 0.125,
                                   c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

            double dx0 = c_svx[i] - xu, dy0 = c_svy[i] - yu, dz0 = c_svz[i] - zu;
            double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
            double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
            double rho = std::sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (c_svz[i] - zu)*(c_svz[i] - zu));

            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            double expected_tx = med_rx_gps - ((rho + atmos_m) / C_MPS) + c_clk[i];
            double n_ms = std::round((expected_tx + coarse_obs[i].sub_ms * 0.001) * 1000.0);
            coarse_obs[i].tx_time_sec = (n_ms - coarse_obs[i].sub_ms) * 0.001;
            compute_waas_pos_clock(coarse_obs[i].waas_eph, coarse_obs[i].tx_time_sec,
                                   c_svx[i], c_svy[i], c_svz[i], c_clk[i]);
            c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / C_MPS);
        }
    }

    // Nearest 200 ms (5 Hz) GPS grid point and hardware latch offset
    double t_rx_grid = std::round(med_rx_gps * 5.0) * 0.200;
    sol.latch_offset_ms = wrap_week_crossover(t_rx_grid - med_rx_gps) * 1000.0;
    if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
    if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;

    double t_rx_nom = 0.0;
    if (last_fix.valid && g_last_nom_tow > 0.0) {
        double prev_rx_gps = g_last_nom_tow - (last_fix.clock_bias_m / C_MPS);
        double dt_gps = wrap_week_crossover(med_rx_gps - prev_rx_gps);
        double dt_hw_ms = std::round(dt_gps * 1000.0) * 0.001;
        t_rx_nom = g_last_nom_tow + dt_hw_ms;

        // Virtual Clock Steering: keep clock bias bounded within +/- 0.5 ms
        double bias_sec = last_fix.clock_bias_m / C_MPS;
        if (std::fabs(bias_sec) >= 0.0005) {
            double ms_shift = std::round(bias_sec * 1000.0) * 0.001;
            t_rx_nom -= ms_shift;
            cdt      -= ms_shift * C_MPS;
        }

        if (t_rx_nom >= 604800.0) t_rx_nom -= 604800.0;
        if (t_rx_nom < 0.0)       t_rx_nom += 604800.0;
    } else {
        t_rx_nom = med_rx_gps;
        cdt = 0.0;
    }
    // Report the exact 200 ms grid epoch once hardware harvesting is aligned within +/- 1.5 ms
    sol.rx_tow_sec = (std::fabs(sol.latch_offset_ms) < 1.5) ? t_rx_grid : t_rx_nom;

    bool has_live_prior = (last_fix.valid && last_fix.rx_tow_sec > 0.0);
    double gate_sec = (has_live_prior ? 60.0 : 25000.0) / C_MPS;
    std::vector<SatObservation> clean_obs;
    std::vector<double> sv_x, sv_y, sv_z, pr_m;

    for (size_t i = 0; i < M_coarse; ++i) {
        double sat_gate = coarse_obs[i].is_sbas ? (90.0 / C_MPS) : gate_sec;
        if (std::fabs(c_rx_gps[i] - med_rx_gps) < sat_gate) {
            clean_obs.push_back(coarse_obs[i]);
            sv_x.push_back(c_svx[i]);
            sv_y.push_back(c_svy[i]);
            sv_z.push_back(c_svz[i]);
            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            pr_m.push_back(((t_rx_nom - coarse_obs[i].tx_time_sec) + c_clk[i]) * C_MPS - atmos_m);
        }
    }

    // --- DO-229E §2.1.1.5.2(b) & Appendix R (§R.3.2.1): Pre-Fit Step Detector ---
    // If EKF is converged, screen out any satellite with a >12.0 m range step relative to the median clock innovation
    if (g_ekf.initialized && clean_obs.size() >= 5) {
        std::vector<double> inno(clean_obs.size(), 0.0);
        std::vector<double> gps_inno;
        for (size_t i = 0; i < clean_obs.size(); ++i) {
            double dx0 = sv_x[i] - g_ekf.x[0], dy0 = sv_y[i] - g_ekf.x[1], dz0 = sv_z[i] - g_ekf.x[2];
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
            double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
            double rho_ekf = std::sqrt((x_rot - g_ekf.x[0])*(x_rot - g_ekf.x[0]) +
                                       (y_rot - g_ekf.x[1])*(y_rot - g_ekf.x[1]) +
                                       (sv_z[i] - g_ekf.x[2])*(sv_z[i] - g_ekf.x[2]));
            inno[i] = pr_m[i] - rho_ekf;
            if (!clean_obs[i].is_sbas) gps_inno.push_back(inno[i]);
        }
        if (!gps_inno.empty()) {
            std::sort(gps_inno.begin(), gps_inno.end());
            double med_clk_m = gps_inno[gps_inno.size() / 2];

            for (int i = (int)clean_obs.size() - 1; i >= 0; --i) {
                double step_err_m = std::fabs(inno[i] - med_clk_m);
                double step_limit = clean_obs[i].is_sbas ? 10.0 : 12.0;
                if (step_err_m > step_limit && clean_obs.size() > 4) {
                    clean_obs.erase(clean_obs.begin() + i);
                    sv_x.erase(sv_x.begin() + i);
                    sv_y.erase(sv_y.begin() + i);
                    sv_z.erase(sv_z.begin() + i);
                    pr_m.erase(pr_m.begin() + i);
                }
            }
        }
    }

    const size_t N = clean_obs.size();
    sol.num_sats = (int)N;
    sol.num_waas = 0;
    for (size_t i = 0; i < N; ++i) {
        if (clean_obs[i].is_sbas) sol.num_waas++;
    }
    if (N < 4) return sol;

    // --- DO-229E §2.1.2.2.2.2 & Appendix J (§J.2.4): Total Measurement Variance (w_i = 1 / sigma_i^2) ---
    std::vector<double> w_sat(N, 1.0);
    std::vector<double> sigma_sat(N, 3.0);
    double ref_lat = 0.0, ref_lon = 0.0, ref_alt = 0.0;
    ecef_to_lla(xu, yu, zu, ref_lat, ref_lon, ref_alt);
    for (size_t i = 0; i < N; ++i) {
        double az_d = 0.0, el_d = 45.0;
        compute_az_el(sv_x[i], sv_y[i], sv_z[i], xu, yu, zu, ref_lat, ref_lon, az_d, el_d);
        double el_clamped = std::max(el_d, 5.0);
        double el_rad     = el_clamped * (M_PI / 180.0);
        double sin_el     = std::sin(el_rad);

        // 1. DO-229E Appendix J (§J.2.4): Airborne Multipath sigma_mp = 0.13 + 0.53 * exp(-el / 10 deg)
        double sigma_mp = 0.13 + 0.53 * std::exp(-el_clamped / 10.0);

        // 2. DO-229E Appendix J (§J.2.4): Airborne Receiver DLL Thermal Noise Variance (scaled by C/N0)
        double cn0 = std::clamp(clean_obs[i].cn0_dbhz, 30.0, 55.0);
        // At 45 dB-Hz, smoothed sigma_noise ~ 0.25 m; at 38 dB-Hz, inflates exponentially
        double var_noise = 0.0625 * std::pow(10.0, (45.0 - cn0) / 10.0);
        if (cn0 < 41.0) {
            // Penalize low-C/N0 fading channels heavily so they cannot pull the fix
            double fade_penalty = std::pow(10.0, (41.0 - cn0) / 5.0);
            var_noise *= fade_penalty;
        }
        double var_air = (sigma_mp * sigma_mp) + var_noise;

        // 3. DO-229E §2.1.2.2.2.2: Tropospheric & Residual Ionospheric/Orbit Variance
        double var_tropo = (0.12 * 1.001) * (0.12 * 1.001) / (0.002001 + sin_el * sin_el);
        double var_uire  = 1.0 / (sin_el * sin_el);
        double var_flt   = clean_obs[i].is_sbas ? 9.0 : 1.0; // Higher orbit/clock uncertainty for broadcast GEO

        double var_total = var_flt + var_uire + var_tropo + var_air;
        sigma_sat[i]     = std::sqrt(var_total);
        w_sat[i]         = 1.0 / std::max(0.5, var_total);
    }

    for (int iter = 0; iter < 10; ++iter) {
        double HT_H[4][4] = {{0}};
        double HT_dy[4]   = {0};

        for (size_t i = 0; i < N; ++i) {
            double dx0 = sv_x[i] - xu;
            double dy0 = sv_y[i] - yu;
            double dz0 = sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double tau = r0 / C_MPS;

            double theta = OMEGA_E_DOT * tau;
            double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
            double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
            double z_rot =  sv_z[i];

            double dx = x_rot - xu;
            double dy = y_rot - yu;
            double dz = z_rot - zu;
            double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (rho_hat < 1.0) continue;

            double w = w_sat[i];
            double h[4] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0 };
            double res  = pr_m[i] - (rho_hat + cdt);

            for (int r = 0; r < 4; ++r) {
                HT_dy[r] += w * h[r] * res;
                for (int c = 0; c < 4; ++c) {
                    HT_H[r][c] += w * h[r] * h[c];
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

    // --- DO-229E §2.1.1.5: Post-Fit Fault Detection & Exclusion (FDE) ---
    double max_norm_res = 0.0;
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
        // 4-sigma normalized residual threshold (clamped between 10 m and 25 m)
        double limit = std::clamp(4.0 * sigma_sat[i], 10.0, 25.0);
        double norm_err = err / limit;

        if (norm_err > max_norm_res) {
            max_norm_res = norm_err;
            worst_sat_idx = i;
        }
    }

    if (max_norm_res > 1.0 && N >= 5) {
        std::vector<SatObservation> subset;
        for (size_t i = 0; i < N; ++i) {
            if (i != worst_sat_idx) subset.push_back(clean_obs[i]);
        }
        return solve(subset, last_fix);
    }

    bool step_ok = true;
    if (last_fix.valid && last_fix.rx_tow_sec > 0.0) {
        double pos_jump = std::sqrt((xu - last_fix.x_ecef)*(xu - last_fix.x_ecef) +
                                    (yu - last_fix.y_ecef)*(yu - last_fix.y_ecef) +
                                    (zu - last_fix.z_ecef)*(zu - last_fix.z_ecef));
        if (pos_jump > 200.0) {
            step_ok = false;
        }
    }

    if (step_ok && max_norm_res <= 1.0 && sol.pdop < 15.0 &&
        sol.alt_m > -500.0 && sol.alt_m < 5000.0 && !std::isnan(sol.lat_deg)) {
        sol.valid = true;
        g_last_nom_tow = t_rx_nom;

        // --- 4x4 Weighted Least Squares Doppler Velocity & Clock Drift Solver ---
        constexpr double L1_WAVELENGTH_M = C_MPS / 1575420000.0;
        double HT_Hv[4][4] = {{0}};
        double HT_zv[4]    = {0};

        int gps_vel_sats = 0;
        for (size_t i = 0; i < N; ++i) {
            if (!clean_obs[i].is_sbas) gps_vel_sats++;
        }

        std::vector<double> z_vel(N, 0.0);
        std::vector<double> hx_v(N, 0.0), hy_v(N, 0.0), hz_v(N, 0.0);

        for (size_t i = 0; i < N; ++i) {
            if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;

            double t0 = clean_obs[i].tx_time_sec;
            double x_m, y_m, z_m, clk_m, x_p, y_p, z_p, clk_p;
            if (!clean_obs[i].is_sbas) {
                compute_sat_pos_clock(clean_obs[i].eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                compute_sat_pos_clock(clean_obs[i].eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            } else {
                compute_waas_pos_clock(clean_obs[i].waas_eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                compute_waas_pos_clock(clean_obs[i].waas_eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            }
            double vx_sv = (x_p - x_m) * 10.0;
            double vy_sv = (y_p - y_m) * 10.0;
            double vz_sv = (z_p - z_m) * 10.0;
            double clk_drift_sv_mps = ((clk_p - clk_m) * 10.0) * C_MPS;

            double dx0 = sv_x[i] - xu, dy0 = sv_y[i] - yu, dz0 = sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double c_th = std::cos(theta), s_th = std::sin(theta);

            double x_rot  =  sv_x[i] * c_th + sv_y[i] * s_th;
            double y_rot  = -sv_x[i] * s_th + sv_y[i] * c_th;
            double z_rot  =  sv_z[i];
            double vx_rot =  vx_sv * c_th + vy_sv * s_th;
            double vy_rot = -vx_sv * s_th + vy_sv * c_th;
            double vz_rot =  vz_sv;

            double dx = x_rot - xu, dy = y_rot - yu, dz = z_rot - zu;
            double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (rho < 1.0) continue;

            double ux = dx / rho, uy = dy / rho, uz = dz / rho;
            hx_v[i] = -ux;
            hy_v[i] = -uy;
            hz_v[i] = -uz;
            double h[4] = { -ux, -uy, -uz, 1.0 };

            double pr_rate_meas = -clean_obs[i].doppler_hz * L1_WAVELENGTH_M;
            double sv_los_vel   = ux * vx_rot + uy * vy_rot + uz * vz_rot;
            z_vel[i]            = pr_rate_meas - sv_los_vel + clk_drift_sv_mps;

            double w = w_sat[i];
            for (int r = 0; r < 4; ++r) {
                HT_zv[r] += w * h[r] * z_vel[i];
                for (int c = 0; c < 4; ++c) {
                    HT_Hv[r][c] += w * h[r] * h[c];
                }
            }
        }

        double v_sol[4] = {0};
        if (solve_4x4(HT_Hv, HT_zv, v_sol)) {
            double max_vel_res_mps = 0.0;
            for (size_t i = 0; i < N; ++i) {
                if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;
                double pred = hx_v[i] * v_sol[0] + hy_v[i] * v_sol[1] +
                              hz_v[i] * v_sol[2] + v_sol[3];
                max_vel_res_mps = std::max(max_vel_res_mps, std::fabs(z_vel[i] - pred));
            }

            double drift_ppb = (v_sol[3] / C_MPS) * 1e9;
            if (max_vel_res_mps < 1.5 && std::fabs(drift_ppb) < 5000.0) {
                sol.vx_ecef = v_sol[0];
                sol.vy_ecef = v_sol[1];
                sol.vz_ecef = v_sol[2];
                sol.clock_drift_ppb = drift_ppb;
                sol.vel_valid = true;
            }
        }

        // --- 8-State Extended Kalman Filter (EKF) Fusion ---
        double dt_ekf = g_ekf.initialized ? wrap_week_crossover(t_rx_nom - g_ekf.last_tow_sec) : 0.0;
        if (!g_ekf.initialized) {
            if (sol.pdop < 6.5 && gps_vel_sats >= 4) {
                PvtSolution ekf_seed = sol;
                ekf_seed.rx_tow_sec = t_rx_nom;
                g_ekf.init(ekf_seed);
            }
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
        } else {
            double dt_clamped = std::clamp(dt_ekf, 0.0, 10.0);
            g_ekf.predict(dt_clamped, sol.clock_bias_m);
            g_ekf.last_tow_sec = t_rx_nom;

            // 1. Sequential Pseudorange Measurement Updates
            for (size_t i = 0; i < N; ++i) {
                double dx0 = sv_x[i] - g_ekf.x[0];
                double dy0 = sv_y[i] - g_ekf.x[1];
                double dz0 = sv_z[i] - g_ekf.x[2];
                double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double theta = OMEGA_E_DOT * (r0 / C_MPS);
                double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
                double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
                double z_rot =  sv_z[i];

                double dx = x_rot - g_ekf.x[0];
                double dy = y_rot - g_ekf.x[1];
                double dz = z_rot - g_ekf.x[2];
                double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (rho_hat < 1.0) continue;

                double h_pr[8] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0, 0.0, 0.0, 0.0, 0.0 };
                double res_pr  = pr_m[i] - (rho_hat + g_ekf.x[3]);
                // Use exact DO-229E variance (1.0 / w_sat[i]) without artificial 0.01 floor
                double R_pr    = std::max(4.0, 4.0 / w_sat[i]);
                g_ekf.scalar_update(h_pr, res_pr, R_pr);
            }

            // 2. Sequential Doppler Range-Rate Measurement Updates
            if (sol.vel_valid) {
                for (size_t i = 0; i < N; ++i) {
                    if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;
                    if (hx_v[i] == 0.0 && hy_v[i] == 0.0 && hz_v[i] == 0.0) continue;

                    double h_rr[8] = { 0.0, 0.0, 0.0, 0.0, hx_v[i], hy_v[i], hz_v[i], 1.0 };
                    double pred_rr = hx_v[i] * g_ekf.x[4] + hy_v[i] * g_ekf.x[5] +
                                     hz_v[i] * g_ekf.x[6] + g_ekf.x[7];
                    double res_rr  = z_vel[i] - pred_rr;
                    double R_rr    = std::max(0.04, 0.05 / w_sat[i]);
                    g_ekf.scalar_update(h_rr, res_rr, R_rr);
                }
            }

            // Export EKF-filtered state back to PvtSolution
            sol.x_ecef = g_ekf.x[0];
            sol.y_ecef = g_ekf.x[1];
            sol.z_ecef = g_ekf.x[2];
            sol.clock_bias_m = g_ekf.x[3];
            ecef_to_lla(sol.x_ecef, sol.y_ecef, sol.z_ecef, sol.lat_deg, sol.lon_deg, sol.alt_m);

            sol.vx_ecef = g_ekf.x[4];
            sol.vy_ecef = g_ekf.x[5];
            sol.vz_ecef = g_ekf.x[6];
            sol.clock_drift_ppb = (g_ekf.x[7] / C_MPS) * 1e9;
            sol.vel_valid = true;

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
    }

    return sol;
}
/*
PvtSolution PvtSolver::solve(const std::vector<SatObservation>& obs, const PvtSolution& last_fix) {
    PvtSolution sol;
    sol.num_sats = (int)obs.size();
    if (obs.size() < 4) return sol;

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
            if (std::fabs(o.tx_time_sec - med_tx) < 0.018) {
                coarse_obs.push_back(o);
            }
        } else {
            coarse_obs.push_back(o);
        }
    }
    if (coarse_obs.size() < 4) return sol;

    double xu = last_fix.valid ? last_fix.x_ecef : -1288000.0;
    double yu = last_fix.valid ? last_fix.y_ecef : -4720000.0;
    double zu = last_fix.valid ? last_fix.z_ecef :  4070000.0;
    double cdt = last_fix.valid ? last_fix.clock_bias_m : 0.0;

    const size_t M_coarse = coarse_obs.size();
    std::vector<double> c_svx(M_coarse), c_svy(M_coarse), c_svz(M_coarse), c_clk(M_coarse), c_rx_gps(M_coarse);
    std::vector<double> gps_rx_list;

    for (size_t i = 0; i < M_coarse; ++i) {
        if (!coarse_obs[i].is_sbas) {
            compute_sat_pos_clock(coarse_obs[i].eph, coarse_obs[i].tx_time_sec,
                                  c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

            double dx0 = c_svx[i] - xu, dy0 = c_svy[i] - yu, dz0 = c_svz[i] - zu;
            double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
            double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
            double rho = std::sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (c_svz[i] - zu)*(c_svz[i] - zu));

            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / C_MPS);
            gps_rx_list.push_back(c_rx_gps[i]);
        }
    }

    if (gps_rx_list.empty()) return sol;
    std::sort(gps_rx_list.begin(), gps_rx_list.end());
    double med_rx_gps = gps_rx_list[gps_rx_list.size() / 2];

    for (size_t i = 0; i < M_coarse; ++i) {
        if (coarse_obs[i].is_sbas) {
            compute_waas_pos_clock(coarse_obs[i].waas_eph, med_rx_gps - 0.125,
                                   c_svx[i], c_svy[i], c_svz[i], c_clk[i]);

            double dx0 = c_svx[i] - xu, dy0 = c_svy[i] - yu, dz0 = c_svz[i] - zu;
            double r0  = std::sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double x_rot =  c_svx[i] * std::cos(theta) + c_svy[i] * std::sin(theta);
            double y_rot = -c_svx[i] * std::sin(theta) + c_svy[i] * std::cos(theta);
            double rho = std::sqrt((x_rot - xu)*(x_rot - xu) + (y_rot - yu)*(y_rot - yu) + (c_svz[i] - zu)*(c_svz[i] - zu));

            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            double expected_tx = med_rx_gps - ((rho + atmos_m) / C_MPS) + c_clk[i];
            double n_ms = std::round((expected_tx + coarse_obs[i].sub_ms * 0.001) * 1000.0);
            coarse_obs[i].tx_time_sec = (n_ms - coarse_obs[i].sub_ms) * 0.001;
            compute_waas_pos_clock(coarse_obs[i].waas_eph, coarse_obs[i].tx_time_sec,
                                   c_svx[i], c_svy[i], c_svz[i], c_clk[i]);
            c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / C_MPS);
        }
    }

    // Nearest 200 ms (5 Hz) GPS grid point and hardware latch offset
    double t_rx_grid = std::round(med_rx_gps * 5.0) * 0.200;
    sol.latch_offset_ms = wrap_week_crossover(t_rx_grid - med_rx_gps) * 1000.0;
    if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
    if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;

    double t_rx_nom = 0.0;
    if (last_fix.valid && g_last_nom_tow > 0.0) {
        double prev_rx_gps = g_last_nom_tow - (last_fix.clock_bias_m / C_MPS);
        double dt_gps = wrap_week_crossover(med_rx_gps - prev_rx_gps);
        double dt_hw_ms = std::round(dt_gps * 1000.0) * 0.001;
        t_rx_nom = g_last_nom_tow + dt_hw_ms;

        // Virtual Clock Steering: keep clock bias bounded within +/- 0.5 ms
        double bias_sec = last_fix.clock_bias_m / C_MPS;
        if (std::fabs(bias_sec) >= 0.0005) {
            double ms_shift = std::round(bias_sec * 1000.0) * 0.001;
            t_rx_nom -= ms_shift;
            cdt      -= ms_shift * C_MPS;
        }

        if (t_rx_nom >= 604800.0) t_rx_nom -= 604800.0;
        if (t_rx_nom < 0.0)       t_rx_nom += 604800.0;
    } else {
        t_rx_nom = med_rx_gps;
        cdt = 0.0;
    }
    // Report the exact 200 ms grid epoch once hardware harvesting is aligned within +/- 1.5 ms
    sol.rx_tow_sec = (std::fabs(sol.latch_offset_ms) < 1.5) ? t_rx_grid : t_rx_nom;

    bool has_live_prior = (last_fix.valid && last_fix.rx_tow_sec > 0.0);
    double gate_sec = (has_live_prior ? 300.0 : 25000.0) / C_MPS;
    std::vector<SatObservation> clean_obs;
    std::vector<double> sv_x, sv_y, sv_z, pr_m;

    for (size_t i = 0; i < M_coarse; ++i) {
        double sat_gate = coarse_obs[i].is_sbas ? (600.0 / C_MPS) : gate_sec;
        if (std::fabs(c_rx_gps[i] - med_rx_gps) < sat_gate) {
            clean_obs.push_back(coarse_obs[i]);
            if (coarse_obs[i].is_sbas) sol.num_waas++;
            sv_x.push_back(c_svx[i]);
            sv_y.push_back(c_svy[i]);
            sv_z.push_back(c_svz[i]);
            double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
            pr_m.push_back(((t_rx_nom - coarse_obs[i].tx_time_sec) + c_clk[i]) * C_MPS - atmos_m);
        }
    }

    const size_t N = clean_obs.size();
    sol.num_sats = (int)N;
    if (N < 4) return sol;

    // Precompute Elevation + C/N0 Measurement Weights (w_i = 1 / sigma_i^2)
    std::vector<double> w_sat(N, 1.0);
    double ref_lat = 0.0, ref_lon = 0.0, ref_alt = 0.0;
    ecef_to_lla(xu, yu, zu, ref_lat, ref_lon, ref_alt);
    for (size_t i = 0; i < N; ++i) {
        double az_d = 0.0, el_d = 45.0;
        compute_az_el(sv_x[i], sv_y[i], sv_z[i], xu, yu, zu, ref_lat, ref_lon, az_d, el_d);
        double sin_el = std::sin(std::max(el_d, 5.0) * (M_PI / 180.0));
        double cn0 = std::clamp(clean_obs[i].cn0_dbhz, 30.0, 55.0);
        // Variance model: atmospheric/multipath (1/sin^2(el)) + thermal DLL tracking noise
        double var_m2 = (1.0 / (sin_el * sin_el)) + 15000.0 * std::pow(10.0, -cn0 / 10.0);
        w_sat[i] = (clean_obs[i].is_sbas ? 0.15 : 1.0) / var_m2;
    }

    for (int iter = 0; iter < 10; ++iter) {
        double HT_H[4][4] = {{0}};
        double HT_dy[4]   = {0};

        for (size_t i = 0; i < N; ++i) {
            double dx0 = sv_x[i] - xu;
            double dy0 = sv_y[i] - yu;
            double dz0 = sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double tau = r0 / C_MPS;

            double theta = OMEGA_E_DOT * tau;
            double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
            double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
            double z_rot =  sv_z[i];

            double dx = x_rot - xu;
            double dy = y_rot - yu;
            double dz = z_rot - zu;
            double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (rho_hat < 1.0) continue;

            double w = w_sat[i];
            double h[4] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0 };
            double res  = pr_m[i] - (rho_hat + cdt);

            for (int r = 0; r < 4; ++r) {
                HT_dy[r] += w * h[r] * res;
                for (int c = 0; c < 4; ++c) {
                    HT_H[r][c] += w * h[r] * h[c];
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

    double max_norm_res = 0.0;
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
        double limit = clean_obs[i].is_sbas ? 150.0 : 65.0;
        double norm_err = err / limit;

        if (norm_err > max_norm_res) {
            max_norm_res = norm_err;
            worst_sat_idx = i;
        }
    }

    if (max_norm_res > 1.0 && N >= 5) {
        std::vector<SatObservation> subset;
        for (size_t i = 0; i < N; ++i) {
            if (i != worst_sat_idx) subset.push_back(clean_obs[i]);
        }
        return solve(subset, last_fix);
    }

    bool step_ok = true;
    if (last_fix.valid && last_fix.rx_tow_sec > 0.0) {
        double pos_jump = std::sqrt((xu - last_fix.x_ecef)*(xu - last_fix.x_ecef) +
                                    (yu - last_fix.y_ecef)*(yu - last_fix.y_ecef) +
                                    (zu - last_fix.z_ecef)*(zu - last_fix.z_ecef));
        if (pos_jump > 200.0) {
            step_ok = false;
        }
    }

    if (step_ok && max_norm_res <= 1.0 && sol.pdop < 15.0 &&
        sol.alt_m > -500.0 && sol.alt_m < 5000.0 && !std::isnan(sol.lat_deg)) {
        sol.valid = true;
        g_last_nom_tow = t_rx_nom;

        // --- 4x4 Weighted Least Squares Doppler Velocity & Clock Drift Solver ---
        constexpr double L1_WAVELENGTH_M = C_MPS / 1575420000.0;
        double HT_Hv[4][4] = {{0}};
        double HT_zv[4]    = {0};

        int gps_vel_sats = 0;
        for (size_t i = 0; i < N; ++i) {
            if (!clean_obs[i].is_sbas) gps_vel_sats++;
        }

        std::vector<double> z_vel(N, 0.0);
        std::vector<double> hx_v(N, 0.0), hy_v(N, 0.0), hz_v(N, 0.0);

        for (size_t i = 0; i < N; ++i) {
            if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;

            double t0 = clean_obs[i].tx_time_sec;
            double x_m, y_m, z_m, clk_m, x_p, y_p, z_p, clk_p;
            if (!clean_obs[i].is_sbas) {
                compute_sat_pos_clock(clean_obs[i].eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                compute_sat_pos_clock(clean_obs[i].eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            } else {
                compute_waas_pos_clock(clean_obs[i].waas_eph, t0 - 0.05, x_m, y_m, z_m, clk_m);
                compute_waas_pos_clock(clean_obs[i].waas_eph, t0 + 0.05, x_p, y_p, z_p, clk_p);
            }
            double vx_sv = (x_p - x_m) * 10.0;
            double vy_sv = (y_p - y_m) * 10.0;
            double vz_sv = (z_p - z_m) * 10.0;
            double clk_drift_sv_mps = ((clk_p - clk_m) * 10.0) * C_MPS;

            double dx0 = sv_x[i] - xu, dy0 = sv_y[i] - yu, dz0 = sv_z[i] - zu;
            double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
            double theta = OMEGA_E_DOT * (r0 / C_MPS);
            double c_th = std::cos(theta), s_th = std::sin(theta);

            double x_rot  =  sv_x[i] * c_th + sv_y[i] * s_th;
            double y_rot  = -sv_x[i] * s_th + sv_y[i] * c_th;
            double z_rot  =  sv_z[i];
            double vx_rot =  vx_sv * c_th + vy_sv * s_th;
            double vy_rot = -vx_sv * s_th + vy_sv * c_th;
            double vz_rot =  vz_sv;

            double dx = x_rot - xu, dy = y_rot - yu, dz = z_rot - zu;
            double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (rho < 1.0) continue;

            double ux = dx / rho, uy = dy / rho, uz = dz / rho;
            hx_v[i] = -ux;
            hy_v[i] = -uy;
            hz_v[i] = -uz;
            double h[4] = { -ux, -uy, -uz, 1.0 };

            double pr_rate_meas = -clean_obs[i].doppler_hz * L1_WAVELENGTH_M;
            double sv_los_vel   = ux * vx_rot + uy * vy_rot + uz * vz_rot;
            z_vel[i]            = pr_rate_meas - sv_los_vel + clk_drift_sv_mps;

            double w = w_sat[i];
            for (int r = 0; r < 4; ++r) {
                HT_zv[r] += w * h[r] * z_vel[i];
                for (int c = 0; c < 4; ++c) {
                    HT_Hv[r][c] += w * h[r] * h[c];
                }
            }
        }

        double v_sol[4] = {0};
        if (solve_4x4(HT_Hv, HT_zv, v_sol)) {
            double max_vel_res_mps = 0.0;
            for (size_t i = 0; i < N; ++i) {
                if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;
                double pred = hx_v[i] * v_sol[0] + hy_v[i] * v_sol[1] +
                              hz_v[i] * v_sol[2] + v_sol[3];
                max_vel_res_mps = std::max(max_vel_res_mps, std::fabs(z_vel[i] - pred));
            }

            double drift_ppb = (v_sol[3] / C_MPS) * 1e9;
            if (max_vel_res_mps < 1.5 && std::fabs(drift_ppb) < 5000.0) {
                sol.vx_ecef = v_sol[0];
                sol.vy_ecef = v_sol[1];
                sol.vz_ecef = v_sol[2];
                sol.clock_drift_ppb = drift_ppb;
                sol.vel_valid = true;
            }
        }

        // --- 8-State Extended Kalman Filter (EKF) Fusion ---
        double dt_ekf = g_ekf.initialized ? wrap_week_crossover(t_rx_nom - g_ekf.last_tow_sec) : 0.0;
        if (!g_ekf.initialized) {
            if (sol.pdop < 6.5 && gps_vel_sats >= 4) {
                PvtSolution ekf_seed = sol;
                ekf_seed.rx_tow_sec = t_rx_nom;
                g_ekf.init(ekf_seed);
            }
            // Do NOT set sol.valid = false here! Allow the WLS fix to output while waiting for PDOP < 6.5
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
        } else {
            double dt_clamped = std::clamp(dt_ekf, 0.0, 10.0);
            g_ekf.predict(dt_clamped, sol.clock_bias_m);
            g_ekf.last_tow_sec = t_rx_nom;

            // 1. Sequential Pseudorange Measurement Updates
            for (size_t i = 0; i < N; ++i) {
                double dx0 = sv_x[i] - g_ekf.x[0];
                double dy0 = sv_y[i] - g_ekf.x[1];
                double dz0 = sv_z[i] - g_ekf.x[2];
                double r0  = std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
                double theta = OMEGA_E_DOT * (r0 / C_MPS);
                double x_rot =  sv_x[i] * std::cos(theta) + sv_y[i] * std::sin(theta);
                double y_rot = -sv_x[i] * std::sin(theta) + sv_y[i] * std::cos(theta);
                double z_rot =  sv_z[i];

                double dx = x_rot - g_ekf.x[0];
                double dy = y_rot - g_ekf.x[1];
                double dz = z_rot - g_ekf.x[2];
                double rho_hat = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (rho_hat < 1.0) continue;

                double h_pr[8] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0, 0.0, 0.0, 0.0, 0.0 };
                double res_pr  = pr_m[i] - (rho_hat + g_ekf.x[3]);
                // Measurement noise variance R_pr (scaled from elevation/CN0 weight w_sat[i])
                double R_pr    = std::max(4.0, 9.0 / std::max(w_sat[i], 0.01));
                g_ekf.scalar_update(h_pr, res_pr, R_pr);
            }

            // 2. Sequential Doppler Range-Rate Measurement Updates
            if (sol.vel_valid) {
                for (size_t i = 0; i < N; ++i) {
                    if (gps_vel_sats >= 4 && clean_obs[i].is_sbas) continue;
                    if (hx_v[i] == 0.0 && hy_v[i] == 0.0 && hz_v[i] == 0.0) continue;

                    double h_rr[8] = { 0.0, 0.0, 0.0, 0.0, hx_v[i], hy_v[i], hz_v[i], 1.0 };
                    double pred_rr = hx_v[i] * g_ekf.x[4] + hy_v[i] * g_ekf.x[5] +
                                     hz_v[i] * g_ekf.x[6] + g_ekf.x[7];
                    double res_rr  = z_vel[i] - pred_rr;
                    double R_rr    = std::max(0.04, 0.10 / std::max(w_sat[i], 0.01));
                    g_ekf.scalar_update(h_rr, res_rr, R_rr);
                }
            }

            // Export EKF-filtered state back to PvtSolution
            sol.x_ecef = g_ekf.x[0];
            sol.y_ecef = g_ekf.x[1];
            sol.z_ecef = g_ekf.x[2];
            sol.clock_bias_m = g_ekf.x[3];
            ecef_to_lla(sol.x_ecef, sol.y_ecef, sol.z_ecef, sol.lat_deg, sol.lon_deg, sol.alt_m);

            sol.vx_ecef = g_ekf.x[4];
            sol.vy_ecef = g_ekf.x[5];
            sol.vz_ecef = g_ekf.x[6];
            sol.clock_drift_ppb = (g_ekf.x[7] / C_MPS) * 1e9;
            sol.vel_valid = true;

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
    }

    return sol;
} */