#pragma once
#include <string>
#include <vector>
#include "PvtSolver.hpp"
#include "EphemerisMath.hpp"
#include "NavEkf.hpp"
#include "NavTypes.hpp"

inline std::string g_obs_drop_diag;

struct PreparedEpoch {
    bool valid = false;
    bool has_prior_pos = false;
    bool has_live_prior = false;
    double prior_age_any = 999.0;
    double xu = 0.0;
    double yu = 0.0;
    double zu = 0.0;
    double cdt = 0.0;
    double t_rx_nom = 0.0;
    double rx_tow_sec = 0.0;
    double latch_offset_ms = 0.0;
    double step_shift_m = 0.0;
    int num_sats = 0;
    int num_waas = 0;
    int clean_gps_sats = 0;
    bool waas_beta1_active = false;
    bool waas_beta2_active = false;
    WaasMode waas_mode = WaasMode::BETA0;
    std::vector<SatObservation> clean_obs;
    std::vector<double> sv_x;
    std::vector<double> sv_y;
    std::vector<double> sv_z;
    std::vector<double> pr_m;
    std::vector<double> w_sat;
    std::vector<double> sigma_sat;
};

class ObsPreprocessor {
public:
    static void set_waas_mode(WaasMode mode);
    static WaasMode get_waas_mode();
    static PreparedEpoch prepare(const std::vector<SatObservation>& obs,
                                 const PvtSolution& last_fix,
                                 NavEkf& ekf,
                                 double last_nom_tow,
                                 double last_clk_bias_m);

private:
    static void apply_waas_and_weights(PreparedEpoch& prep, double ref_lat, double ref_lon);
};
