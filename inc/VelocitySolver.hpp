#pragma once
#include <vector>
#include "PvtSolver.hpp"
#include "ObsPreprocessor.hpp"
#include "NavEkf.hpp"

struct VelocityWlsState {
    int gps_vel_sats = 0;
    std::vector<double> z_vel;
    std::vector<double> hx_v;
    std::vector<double> hy_v;
    std::vector<double> hz_v;
};

class VelocitySolver {
public:
    static VelocityWlsState solve_wls(const PreparedEpoch& prep,
                                      double xu, double yu, double zu,
                                      PvtSolution& sol);

    static void update_ekf_range_rates(const PreparedEpoch& prep,
                                       const VelocityWlsState& vst,
                                       NavEkf& ekf);

    static void update_enu_velocity(PvtSolution& sol);
};
