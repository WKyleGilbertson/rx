#pragma once
#include <cmath>
#include "PvtSolver.hpp"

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

    void shift_clock_bias_m(double delta_m) {
        if (initialized) {
            x[3] += delta_m;
        }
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

        // [FILTER 6: EKF State Decoupling] Prevent pseudorange steps from kicking velocity/drift states x[4..7]
        bool is_pr_update = (h[4] == 0.0 && h[5] == 0.0 && h[6] == 0.0 && h[7] == 0.0);

        double K[8] = {0.0};
        for (int i = 0; i < 8; ++i) {
            if (is_pr_update && i >= 4) {
                K[i] = 0.0;
            } else {
                K[i] = Ph[i] / S;
                x[i] += K[i] * y_res;
            }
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
        for (int i = 0; i < 8; ++i) {
            for (int j = i + 1; j < 8; ++j) {
                double avg = 0.5 * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = avg;
            }
        }
    }
};
