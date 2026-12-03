#pragma once
#include "PvtSolver.hpp"

struct NavEkf {
    bool initialized = false;
    double x[8] = {0.0}; // [x, y, z, cdt_m, vx, vy, vz, cdt_dot_mps]
    double P[8][8] = {{0.0}};
    double last_tow_sec = -1.0;

    void reset();
    void init(const PvtSolution& sol);
    void shift_clock_bias_m(double delta_m);
    void predict(double dt, double wls_cdt_m);
    void scalar_update(const double h[8], double y_res, double R_var);
};
