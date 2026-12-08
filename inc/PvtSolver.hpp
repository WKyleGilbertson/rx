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
    double carrier_phase_cycles = 0.0;
    uint32_t lock_time_ms = 0;
    bool adr_valid = false;
    bool cycle_slip = false;
    bool is_sbas = false;
    Ephemeris eph;
    WaasEphemeris waas_eph;
};

struct PvtSolution {
    bool valid = false;
    bool provisional = true; // True until >=4 GPS SVs have DO-229 cross-verified ephemerides
    bool vel_valid = false;
    int num_sats = 0;
    int num_verified_sats = 0;
    int num_waas = 0;
    std::vector<int> used_prns;
    double x_ecef = 0.0;
    double y_ecef = 0.0;
    double z_ecef = 0.0;
    double vx_ecef = 0.0;
    double vy_ecef = 0.0;
    double vz_ecef = 0.0;
    double v_east_mps = 0.0;
    double v_north_mps = 0.0;
    double v_up_mps = 0.0;
    double speed_mps = 0.0;
    double heading_deg = 0.0;
    double clock_bias_m = 0.0;
    double clock_drift_ppb = 175.0;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    double hdop = 99.9;
    double vdop = 99.9;
    double pdop = 99.9;
    double wsse = 0.0;
    double hpl_sbas_m = 0.0;
    double vpl_sbas_m = 0.0;
    bool   hpl_sbas_valid = false;
    bool   vpl_sbas_valid = false;
    bool   beta2_valid = false;
    bool   beta3_valid = false;
    uint8_t phase_of_flight = 0;
    double rx_tow_sec = 0.0;
    double latch_offset_ms = 0.0;
};

class PvtSolver {
public:
    static constexpr double C_MPS        = 299792458.0;
    static constexpr double MU_EARTH     = 3.986005e14;
    static constexpr double OMEGA_E_DOT  = 7.2921151467e-5;
    static constexpr double F_REL        = -4.442807633e-10;
    static constexpr double WGS84_A      = 6378137.0;
    static constexpr double WGS84_E2     = 0.00669437999014;

    static void reset_ekf();

    static double wrap_week_crossover(double dt);
    static void compute_sat_pos_clock(const Ephemeris& e, double t_tx,
                                      double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec);
    static void compute_waas_pos_clock(const WaasEphemeris& e, double t_tx, 
                                       double& sv_x, double& sv_y, double& sv_z, double& sv_clk_sec);
    static void ecef_to_lla(double x, double y, double z, double& lat_deg, double& lon_deg, double& alt_m);
    static void compute_az_el(double sv_x, double sv_y, double sv_z,
                              double rx_x, double rx_y, double rx_z,
                              double lat_deg, double lon_deg,
                              double& az_deg, double& el_deg);
    static double compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                        double rx_x, double rx_y, double rx_z,
                                        double t_gps_sec);
    static bool solve_4x4(double A[4][4], double b[4], double x[4]);
    static PvtSolution solve(const std::vector<SatObservation>& obs, const PvtSolution& last_fix = PvtSolution());
};