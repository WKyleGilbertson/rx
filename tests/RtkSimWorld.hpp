#pragma once
#include "RtkSolver.hpp"
#include <cstdint>
#include <random>
#include <vector>

struct SimOrbit {
    uint8_t prn;
    double raan_deg;
    double u0_deg;
    double inc_deg;
    double amb_rover;
    double amb_base;
};

struct SimWorld {
    RtcmBaseStation base_arp{};
    double base_lat = 0.0;
    double base_lon = 0.0;
    double base_alt = 0.0;
    double rover_ecef[3] = { 0.0, 0.0, 0.0 };
    double rover_lat = 0.0;
    double rover_lon = 0.0;
    double rover_alt = 0.0;
    double true_enu[3] = { -7500.0, -10600.0, 120.0 };
    IonoParams iono{};
    bool enable_tropo = true;
    std::vector<SimOrbit> orbits;
    double el_override_prn2 = -1.0;

    SimWorld();
    void update_rover_ecef_from_enu();
    static void sat_pos_at(const SimOrbit& orb, double tow_sec, double p[3]);
    void make_epoch(double tow_sec, std::mt19937& rng, double code_sig, double cp_sig,
                    std::vector<RtkRoverObs>& rover_obs, RtcmEpoch& base_ep,
                    std::vector<RtkSatState>& sat_states, uint8_t slip_prn = 0, double slip_cyc = 0.0,
                    const double* b_rx_sec = nullptr);
};

void test_diff_tropo_iono_and_slip_retention();
