#pragma once
#include <cmath>
#include <algorithm>
#include "Ephemeris.h"
#include "ConstellationManager.hpp"

namespace EphemerisMath {

constexpr double C_MPS       = 299792458.0;
constexpr double MU_EARTH    = 3.986005e14;
constexpr double OMEGA_E_DOT = 7.2921151467e-5;
constexpr double F_REL       = -4.442807633e-10;
constexpr double WGS84_A     = 6378137.0;
constexpr double WGS84_E2    = 0.00669437999014;

double wrap_week_crossover(double dt);

void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                           double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec);

void compute_waas_pos_clock(const WaasEphemeris& e, double t_tx,
                            double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec);

void lla_to_ecef(double lat_deg, double lon_deg, double alt_m,
                 double& x, double& y, double& z);

void ecef_to_lla(double x, double y, double z,
                 double& lat_deg, double& lon_deg, double& alt_m);

void compute_az_el(double sv_x, double sv_y, double sv_z,
                   double rx_x, double rx_y, double rx_z,
                   double lat_deg, double lon_deg,
                   double& az_deg, double& el_deg);

double saastamoinen_tropo_delay(double el_deg, double alt_m);

double klobuchar_iono_delay(double lat_deg, double lon_deg,
                            double az_deg, double el_deg,
                            double t_gps_sec, const IonoParams& iono);

double compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                             double rx_x, double rx_y, double rx_z,
                             double t_gps_sec);

bool solve_4x4(double A[4][4], double b[4], double x[4]);

} // namespace EphemerisMath
