#include "EphemerisMath.hpp"
#include "PvtSolver.hpp"

namespace EphemerisMath {

double wrap_week_crossover(double dt) {
    if (dt >  302400.0) dt -= 604800.0;
    if (dt < -302400.0) dt += 604800.0;
    return dt;
}

void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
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

void compute_waas_pos_clock(const WaasEphemeris& e, double t_tx,
                            double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec)
{
    double sec_in_day = std::fmod(t_tx, 86400.0);
    if (sec_in_day < 0.0) sec_in_day += 86400.0;

    double dt = sec_in_day - (double)e.toa;
    if (dt >  43200.0) dt -= 86400.0;
    if (dt < -43200.0) dt += 86400.0;

    sv_clk_sec = e.af0 + e.af1 * dt;

    double dt2 = 0.5 * dt * dt;
    sv_x = e.x + e.vx * dt + e.ax * dt2;
    sv_y = e.y + e.vy * dt + e.ay * dt2;
    sv_z = e.z + e.vz * dt + e.az * dt2;
}

void lla_to_ecef(double lat_deg, double lon_deg, double alt_m,
                 double& x, double& y, double& z)
{
    double lat = lat_deg * (M_PI / 180.0);
    double lon = lon_deg * (M_PI / 180.0);
    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    double sin_lon = std::sin(lon);
    double cos_lon = std::cos(lon);
    double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
    x = (N + alt_m) * cos_lat * cos_lon;
    y = (N + alt_m) * cos_lat * sin_lon;
    z = (N * (1.0 - WGS84_E2) + alt_m) * sin_lat;
}

void ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m) {
    double p = std::sqrt(x * x + y * y);
    if (p < 1e-12 && std::fabs(z) < 1.0) {
        lat_deg = 0.0; lon_deg = 0.0; alt_m = 0.0;
        return;
    }
    lon_deg = (p < 1e-12) ? 0.0 : (std::atan2(y, x) * (180.0 / M_PI));
    double lat = std::atan2(z, p * (1.0 - WGS84_E2));
    double N = WGS84_A;
    for (int i = 0; i < 10; ++i) {
        double sin_lat = std::sin(lat);
        N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
        lat = std::atan2(z + WGS84_E2 * N * sin_lat, p);
    }
    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
    if (std::fabs(cos_lat) >= std::fabs(sin_lat)) {
        alt_m = (p / cos_lat) - N;
    } else {
        alt_m = (z / sin_lat) - N * (1.0 - WGS84_E2);
    }
    lat_deg = lat * (180.0 / M_PI);
}

void compute_az_el(double sv_x, double sv_y, double sv_z,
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
    el_deg = std::atan2(u, std::sqrt(e * e + n * n)) * 180.0 / M_PI;
}

double saastamoinen_tropo_delay(double el_deg, double alt_m) {
    if (el_deg < 2.0) return 0.0;
    // DO-229E Appendix A (§A.4.2.4) Tropospheric Delay & Black-and-Eisner Mapping Function
    double el_rad = el_deg * (M_PI / 180.0);
    double sin_el = std::sin(el_rad);
    double h_m    = std::clamp(alt_m, 0.0, 15000.0);
    double d_hyd  = 2.312 * std::pow(1.0 - 2.26e-5 * h_m, 5.225);
    double d_wet  = 0.110 * std::pow(1.0 - 2.26e-5 * h_m, 4.225);
    double map_el = 1.001 / std::sqrt(0.002001 + sin_el * sin_el);
    return (d_hyd + d_wet) * map_el;
}

double klobuchar_iono_delay(double lat_deg, double lon_deg,
                            double az_deg, double el_deg,
                            double t_gps_sec, const IonoParams& iono)
{
    if (!iono.isValid || el_deg < 2.0) return 0.0;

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
    return t_iono_sec * C_MPS;
}

double compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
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

    double tropo_m = saastamoinen_tropo_delay(el_deg, alt_m);
    IonoParams iono = ConstellationManager::getInstance().getIono();
    double iono_m = klobuchar_iono_delay(lat_deg, lon_deg, az_deg, el_deg, t_gps_sec, iono);
    return tropo_m + iono_m;
}

bool solve_4x4(double A[4][4], double b[4], double x[4]) {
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

} // namespace EphemerisMath

// Forward PvtSolver:: static methods to EphemerisMath:: so existing callers remain 100% compatible
double PvtSolver::wrap_week_crossover(double dt) {
    return EphemerisMath::wrap_week_crossover(dt);
}
void PvtSolver::compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                                      double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) {
    EphemerisMath::compute_sat_pos_clock(e, t_tx, sv_x, sv_y, sv_z, sv_clk_sec);
}
void PvtSolver::compute_waas_pos_clock(const WaasEphemeris& e, double t_tx,
                                       double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) {
    EphemerisMath::compute_waas_pos_clock(e, t_tx, sv_x, sv_y, sv_z, sv_clk_sec);
}
void PvtSolver::ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m) {
    EphemerisMath::ecef_to_lla(x, y, z, lat_deg, lon_deg, alt_m);
}
void PvtSolver::compute_az_el(double sv_x, double sv_y, double sv_z,
                              double rx_x, double rx_y, double rx_z,
                              double lat_deg, double lon_deg,
                              double& az_deg, double& el_deg) {
    EphemerisMath::compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, lat_deg, lon_deg, az_deg, el_deg);
}
double PvtSolver::compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                        double rx_x, double rx_y, double rx_z,
                                        double t_gps_sec) {
    return EphemerisMath::compute_atmos_delay_m(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, t_gps_sec);
}
bool PvtSolver::solve_4x4(double A[4][4], double b[4], double x[4]) {
    return EphemerisMath::solve_4x4(A, b, x);
}
