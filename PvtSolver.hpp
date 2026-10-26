#pragma once
#include <vector>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include "Ephemeris.h"
#include "ConstellationManager.hpp"

struct SatObservation {
    int prn;
    double tx_time_sec;   
    double sub_ms;
    double doppler_hz;
    double cn0_dbhz;
    bool is_sbas;
    Ephemeris eph;
    WaasEphemeris waas_eph;
};

struct PvtSolution {
    bool valid = false;
    int num_sats = 0;
    int num_waas = 0;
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

    static void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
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

    static void compute_waas_pos_clock(const WaasEphemeris& e, double t_tx, 
                                       double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) 
    {
        // Handle both full-week TOW and 86400s time-of-day toa representations cleanly
        double dt = t_tx - e.toa;
        if (dt > 43200.0 && e.toa < 86400.0) {
            double sec_in_day = std::fmod(t_tx, 86400.0);
            if (sec_in_day < 0.0) sec_in_day += 86400.0;
            dt = sec_in_day - e.toa;
            if (dt > 43200.0) dt -= 86400.0;
            if (dt < -43200.0) dt += 86400.0;
        }
        sv_x = e.x + e.vx * dt;
        sv_y = e.y + e.vy * dt;
        sv_z = e.z + e.vz * dt;
        sv_clk_sec = e.af0 + e.af1 * dt;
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

    static void compute_az_el(double sv_x, double sv_y, double sv_z,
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

    // Computes IS-GPS-200 Section 20.3.3.5.2.5 Klobuchar Ionospheric + Saastamoinen Tropospheric delay (meters)
    static double compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                        double rx_x, double rx_y, double rx_z,
                                        double t_gps_sec)
    {
        double r_rx = std::sqrt(rx_x * rx_x + rx_y * rx_y + rx_z * rx_z);
        if (r_rx < 6000000.0) return 0.0; // Receiver position not yet converged

        double lat_deg = 0.0, lon_deg = 0.0, alt_m = 0.0;
        ecef_to_lla(rx_x, rx_y, rx_z, lat_deg, lon_deg, alt_m);

        double az_deg = 0.0, el_deg = 0.0;
        compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, lat_deg, lon_deg, az_deg, el_deg);
        if (el_deg < 2.0) return 0.0;

        // 1. Saastamoinen / Hopfield Tropospheric Delay (scaled for receiver altitude)
        double el_rad = el_deg * (M_PI / 180.0);
        double h_km = std::clamp(alt_m * 0.001, 0.0, 10.0);
        double tropo_m = (2.312 * std::exp(-h_km / 7.0)) / (std::sin(el_rad) + 0.0121);

        // 2. IS-GPS-200 Klobuchar Ionospheric Delay (in semicircles)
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

        // Compute median transmit time from MEO GPS if available, else all SVs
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
                // Always admit WAAS GEO candidates here; we resolve their integer-ms ambiguity below!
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

        // Pass 1A: Evaluate MEO GPS satellites first to establish median GPS arrival time (med_rx_gps)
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

                c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + (rho / C_MPS);
                gps_rx_list.push_back(c_rx_gps[i]);
            }
        }

        if (gps_rx_list.empty()) return sol;
        std::sort(gps_rx_list.begin(), gps_rx_list.end());
        double med_rx_gps = gps_rx_list[gps_rx_list.size() / 2];

        // Pass 1B: Evaluate WAAS GEO satellites and resolve their 1-ms C/A code epoch ambiguity
        // using the known receiver-to-GEO transit time while preserving the hardware sub_ms measurement!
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
                // Expected transmit time based on med_rx_gps and geometric range (including atmospheric delay):
                double expected_tx = med_rx_gps - ((rho + atmos_m) / C_MPS) + c_clk[i];
                // Snap integer millisecond N so that (N*0.001 - sub_ms*0.001) is closest to expected_tx:
                double n_ms = std::round((expected_tx + coarse_obs[i].sub_ms * 0.001) * 1000.0);
                coarse_obs[i].tx_time_sec = (n_ms - coarse_obs[i].sub_ms) * 0.001;
                // Recompute GEO state at exact transmit time
                compute_waas_pos_clock(coarse_obs[i].waas_eph, coarse_obs[i].tx_time_sec,
                                       c_svx[i], c_svy[i], c_svz[i], c_clk[i]);
                // Final receiver time calculation with atmospheric delay included
                c_rx_gps[i] = (coarse_obs[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / C_MPS);
            }
        }

        double t_rx_nom = 0.0;
        if (last_fix.valid && last_fix.rx_tow_sec > 0.0) {
            double prev_rx_gps = last_fix.rx_tow_sec - (last_fix.clock_bias_m / C_MPS);
            double dt_gps = wrap_week_crossover(med_rx_gps - prev_rx_gps);
            double dt_hw_ms = std::round(dt_gps * 1000.0) * 0.001;
            t_rx_nom = last_fix.rx_tow_sec + dt_hw_ms;
            if (t_rx_nom >= 604800.0) t_rx_nom -= 604800.0;
        } else {
            t_rx_nom = med_rx_gps;
        }
        sol.rx_tow_sec = t_rx_nom;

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
                // Calculate and subtract the atmospheric delay from the measured pseudorange
                double atmos_m = compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i], xu, yu, zu, coarse_obs[i].tx_time_sec);
                pr_m.push_back(((t_rx_nom - coarse_obs[i].tx_time_sec) + c_clk[i]) * C_MPS - atmos_m);
            }
        }

        const size_t N = clean_obs.size();
        sol.num_sats = (int)N;
        if (N < 4) return sol;

        for (int iter = 0; iter < 10; ++iter) {
            double HT_H[4][4] = {{0}};
            double HT_dy[4]   = {0};
            
            double cur_lat, cur_lon, cur_alt;
            ecef_to_lla(xu, yu, zu, cur_lat, cur_lon, cur_alt);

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
                
                double az_deg, el_deg;
                compute_az_el(x_rot, y_rot, z_rot, xu, yu, zu, cur_lat, cur_lon, az_deg, el_deg);
                double el_rad = el_deg * M_PI / 180.0;
                
                // Simplified Saastamoinen Tropospheric Delay (Removes ~20m vertical error)
                double tropo_m = 0.0;
                if (el_rad > 0.05) {
                    tropo_m = 2.47 / (std::sin(el_rad) + 0.0121);
                }

                double w = clean_obs[i].is_sbas ? 0.35 : 1.0;
                double h[4] = { -dx / rho_hat, -dy / rho_hat, -dz / rho_hat, 1.0 };
                double res  = pr_m[i] - (rho_hat + cdt + tropo_m);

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
            
            double cur_lat, cur_lon, cur_alt;
            ecef_to_lla(xu, yu, zu, cur_lat, cur_lon, cur_alt);
            double az_deg, el_deg, tropo_m = 0.0;
            compute_az_el(x_rot, y_rot, sv_z[i], xu, yu, zu, cur_lat, cur_lon, az_deg, el_deg);
            if (el_deg > 2.8) tropo_m = 2.47 / (std::sin(el_deg * M_PI / 180.0) + 0.0121);
            
            double err = std::fabs(pr_m[i] - (rho + cdt + tropo_m));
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
        }

        return sol;
    }
};