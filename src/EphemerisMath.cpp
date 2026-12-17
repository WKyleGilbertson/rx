#include "EphemerisMath.hpp"
#include "PvtSolver.hpp"
#include "ephemeris_math_c.h"

namespace {

l1if_c_ephem_t to_c_ephem(const Ephemeris& e) {
    l1if_c_ephem_t out{};
    out.toc = e.toc;
    out.af0 = e.af0;
    out.af1 = e.af1;
    out.af2 = e.af2;
    out.tgd = e.tgd;
    out.toe = e.toe;
    out.ecc = e.ecc;
    out.sqrta = e.sqrta;
    out.m0 = e.m0;
    out.crs = e.crs;
    out.cuc = e.cuc;
    out.dn = e.dn;
    out.cus = e.cus;
    out.i0 = e.i0;
    out.omega0 = e.omega0;
    out.omega = e.omega;
    out.omegaDot = e.omegaDot;
    out.iDot = e.iDot;
    out.cic = e.cic;
    out.cis = e.cis;
    out.crc = e.crc;
    return out;
}

l1if_c_waas_ephem_t to_c_waas(const WaasEphemeris& e) {
    l1if_c_waas_ephem_t out{};
    out.toa = e.toa;
    out.x = e.x;
    out.y = e.y;
    out.z = e.z;
    out.vx = e.vx;
    out.vy = e.vy;
    out.vz = e.vz;
    out.af0 = e.af0;
    out.af1 = e.af1;
    return out;
}

l1if_c_iono_t to_c_iono(const IonoParams& iono) {
    l1if_c_iono_t out{};
    out.is_valid = iono.isValid;
    for (int i = 0; i < 4; ++i) {
        out.alpha[i] = iono.alpha[i];
        out.beta[i]  = iono.beta[i];
    }
    return out;
}

} // namespace

namespace EphemerisMath {

double wrap_week_crossover(double dt) {
    return l1if_c_wrap_week_crossover(dt);
}

void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                           double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) {
    l1if_c_ephem_t ce = to_c_ephem(e);
    l1if_c_compute_sat_pos_clock(&ce, t_tx, &sv_x, &sv_y, &sv_z, &sv_clk_sec);
}

void compute_waas_pos_clock(const WaasEphemeris& e, double t_tx,
                            double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec) {
    l1if_c_waas_ephem_t cw = to_c_waas(e);
    l1if_c_compute_waas_pos_clock(&cw, t_tx, &sv_x, &sv_y, &sv_z, &sv_clk_sec);
}

void lla_to_ecef(double lat_deg, double lon_deg, double alt_m,
                 double& x, double& y, double& z) {
    l1if_c_lla_to_ecef(lat_deg, lon_deg, alt_m, &x, &y, &z);
}

void ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m) {
    l1if_c_ecef_to_lla(x, y, z, &lat_deg, &lon_deg, &alt_m);
}

void compute_az_el(double sv_x, double sv_y, double sv_z,
                   double rx_x, double rx_y, double rx_z,
                   double lat_deg, double lon_deg,
                   double& az_deg, double& el_deg) {
    l1if_c_compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z,
                         lat_deg, lon_deg, &az_deg, &el_deg);
}

double saastamoinen_tropo_delay(double el_deg, double alt_m) {
    return l1if_c_saastamoinen_tropo_delay(el_deg, alt_m);
}

double klobuchar_iono_delay(double lat_deg, double lon_deg,
                            double az_deg, double el_deg,
                            double t_gps_sec, const IonoParams& iono) {
    l1if_c_iono_t ci = to_c_iono(iono);
    return l1if_c_klobuchar_iono_delay(lat_deg, lon_deg, az_deg, el_deg, t_gps_sec, &ci);
}

double compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                             double rx_x, double rx_y, double rx_z,
                             double t_gps_sec) {
    double r_rx = l1if_c_saastamoinen_tropo_delay(0.0, 0.0);
    (void)r_rx;
    double norm_rx = std::sqrt(rx_x * rx_x + rx_y * rx_y + rx_z * rx_z);
    if (norm_rx < 6000000.0) return 0.0;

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
    return l1if_c_solve_4x4(A, b, x);
}

} // namespace EphemerisMath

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
