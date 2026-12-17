#include "nav_ekf_c.h"
#include <math.h>

void l1if_c_nav_ekf_reset(l1if_c_nav_ekf_t *ekf) {
    if (!ekf) return;
    ekf->initialized = false;
    ekf->last_tow_sec = -1.0;
}

void l1if_c_nav_ekf_init(l1if_c_nav_ekf_t *ekf, const l1if_c_ekf_seed_t *seed) {
    if (!ekf || !seed) return;
    ekf->x[0] = seed->x_ecef;
    ekf->x[1] = seed->y_ecef;
    ekf->x[2] = seed->z_ecef;
    ekf->x[3] = seed->clock_bias_m;
    ekf->x[4] = seed->vel_valid ? seed->vx_ecef : 0.0;
    ekf->x[5] = seed->vel_valid ? seed->vy_ecef : 0.0;
    ekf->x[6] = seed->vel_valid ? seed->vz_ecef : 0.0;
    ekf->x[7] = (seed->clock_drift_ppb * 1e-9) * L1IF_C_MPS;

    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            ekf->P[i][j] = 0.0;
        }
    }

    for (int i = 0; i < 3; ++i) ekf->P[i][i] = 25.0;
    ekf->P[3][3] = 100.0;
    for (int i = 4; i < 7; ++i) ekf->P[i][i] = 1.0;
    ekf->P[7][7] = 4.0;

    ekf->last_tow_sec = seed->rx_tow_sec;
    ekf->initialized = true;
}

void l1if_c_nav_ekf_shift_clock_bias_m(l1if_c_nav_ekf_t *ekf, double delta_m) {
    if (!ekf) return;
    if (ekf->initialized) {
        ekf->x[3] += delta_m;
    }
}

void l1if_c_nav_ekf_predict(l1if_c_nav_ekf_t *ekf, double dt, double wls_cdt_m) {
    if (!ekf) return;
    double clk_jump = wls_cdt_m - (ekf->x[3] + ekf->x[7] * dt);
    double ms_step = round((clk_jump / L1IF_C_MPS) * 1000.0) * 0.001;
    if (fabs(ms_step) >= 0.0009) {
        ekf->x[3] += ms_step * L1IF_C_MPS;
    }

    for (int i = 0; i < 4; ++i) {
        ekf->x[i] += ekf->x[i + 4] * dt;
    }

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 8; ++j) {
            ekf->P[i][j] += dt * ekf->P[i + 4][j];
        }
    }
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 4; ++j) {
            ekf->P[i][j] += dt * ekf->P[i][j + 4];
        }
    }

    double q_pos   = 0.02 * dt;
    double q_vel   = 0.005 * dt;
    double q_clk   = 2.0 * dt;
    double q_drift = 0.05 * dt;

    for (int i = 0; i < 3; ++i) ekf->P[i][i] += q_pos;
    ekf->P[3][3] += q_clk;
    for (int i = 4; i < 7; ++i) ekf->P[i][i] += q_vel;
    ekf->P[7][7] += q_drift;
}

void l1if_c_nav_ekf_scalar_update(l1if_c_nav_ekf_t *ekf,
                                  const double h[8],
                                  double y_res,
                                  double R_var) {
    if (!ekf || !h) return;
    double Ph[8] = {0.0};
    double S = R_var;
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            Ph[i] += ekf->P[i][j] * h[j];
        }
        S += h[i] * Ph[i];
    }
    if (S <= 1e-9) return;
    if ((y_res * y_res) > 9.0 * S) return;

    bool is_pr_update = (h[4] == 0.0 && h[5] == 0.0 && h[6] == 0.0 && h[7] == 0.0);

    double K[8] = {0.0};
    for (int i = 0; i < 8; ++i) {
        if (is_pr_update && i >= 4) {
            K[i] = 0.0;
        } else {
            K[i] = Ph[i] / S;
            ekf->x[i] += K[i] * y_res;
        }
    }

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
                tmp[i][j] += I_Kh[i][k] * ekf->P[k][j];
            }
        }
    }
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 8; ++k) {
                sum += tmp[i][k] * I_Kh[j][k];
            }
            ekf->P[i][j] = sum + K[i] * R_var * K[j];
        }
    }
    for (int i = 0; i < 8; ++i) {
        for (int j = i + 1; j < 8; ++j) {
            double avg = 0.5 * (ekf->P[i][j] + ekf->P[j][i]);
            ekf->P[i][j] = ekf->P[j][i] = avg;
        }
    }
}
