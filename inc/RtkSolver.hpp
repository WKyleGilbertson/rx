#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "Ephemeris.h"
#include "RtcmDecoder.hpp"

using RtcmEpoch       = RtcmGpsEpoch;
using RtcmBaseStation = RtcmStationArp;

enum class RtkStatus : uint8_t {
    NONE  = 0,
    FLOAT = 1,
    FIXED = 2
};

enum class RtkSvDrop : uint8_t {
    KEPT       = 0,
    NO_EPH     = 1,
    NO_BASE    = 2,
    LOW_EL     = 3,
    HALF_CYCLE = 4,
    OUTLIER    = 5
};

struct RtkConfig {
    double max_age_diff_sec      = 0.25;  // Max |rover_tow - base_tow|
    double el_mask_deg           = 15.0;  // Elevation cutoff (deg)
    double code_sigma_m          = 0.5;   // Zenith SD code noise (m)
    double carrier_sigma_m       = 0.005; // Zenith SD carrier noise (m)
    double baseline_iono_ppm     = 1.5;   // Zenith L1 diff iono/tropo 1-sigma (mm/km)
    double pos_process_noise_mps = 0.0;   // Rover position RW (0 = static)
    double init_pos_sigma_m      = 50.0;  // Initial position sigma after WLS seed (m)
    double init_amb_sigma_cyc    = 50.0;  // Initial DD ambiguity sigma (cycles)
    double ratio_threshold       = 3.0;      // LAMBDA acceptance ratio
    int    min_sats_fix          = 6;        // Min common SVs for integer fix (>=5 DDs)
    int    min_fix_hold_epochs   = 3;        // Consecutive valid epochs >= ratio to enter FIX
    bool   reject_half_cycle     = true;     // Exclude half-cycle ambiguous obs
    double max_baseline_m        = 100000.0; // Max 3D baseline from base ARP (m)
    double max_dd_code_res_m     = 100000.0; // Max pre-fit SD/DD code residual (m)
    double max_seed_code_rms_m   = 15.0;     // Max post-fit WLS DD code RMS for seeding (m)
    double max_float_jump_m      = 10.0;     // Max single-epoch float jump / code innov RMS (m)
    double max_dd_code_innov_m   = 25.0;     // Max pre-update single-SV DD code innovation (m)
};

struct RtkRoverObs {
    uint8_t prn               = 0;
    double  pseudorange_m     = 0.0;
    double  carrier_phase_cyc = 0.0;
    float   cn0_dbhz          = 0.0f;
    bool    cycle_slip        = false;
    bool    half_cycle_amb    = false;
};

struct RtkSatState {
    uint8_t prn         = 0;
    double  ecef_x_m    = 0.0;
    double  ecef_y_m    = 0.0;
    double  ecef_z_m    = 0.0;
    double  vel_ecef[3] = {0.0, 0.0, 0.0};
    double  el_deg      = 0.0;
    bool    valid       = false;
};

struct RtkSolution {
    bool      valid             = false;
    RtkStatus status            = RtkStatus::NONE;
    double    tow_sec           = 0.0;
    int       num_common_sv     = 0;
    uint8_t   ref_prn           = 0;
    double    ratio             = 0.0;
    double    rover_ecef_m[3]   = {0.0, 0.0, 0.0};
    double    rover_lat_deg     = 0.0;
    double    rover_lon_deg     = 0.0;
    double    rover_alt_m       = 0.0;
    double    baseline_enu_m[3] = {0.0, 0.0, 0.0};
    double    float_sigma_3d_m  = 0.0;
    double    fixed_sigma_3d_m  = 0.0;
};

class RtkSolver {
public:
    static constexpr double L1_LAMBDA_M = RtcmDecoder::L1_WAVELENGTH_M;

    explicit RtkSolver(const RtkConfig& cfg = RtkConfig{});

    void reset();
    void set_config(const RtkConfig& cfg) { cfg_ = cfg; }
    const RtkConfig& config() const { return cfg_; }
    void set_iono_params(const IonoParams& iono) { iono_ = iono; }
    const IonoParams& iono_params() const { return iono_; }
    bool is_initialized() const { return initialized_; }
    uint8_t ref_prn() const { return ref_prn_; }
    RtkSvDrop last_sv_status(uint8_t prn) const {
        return (prn >= 1U && prn <= 32U) ? last_sv_status_[prn] : RtkSvDrop::NO_BASE;
    }
    bool last_sv_slip(uint8_t prn) const {
        return (prn >= 1U && prn <= 32U) ? last_sv_slip_[prn] : false;
    }
    bool last_sv_fixed(uint8_t prn) const {
        return (prn >= 1U && prn <= 32U) ? sv_fixed_[prn] : false;
    }

    // Standard-atmosphere Saastamoinen slant tropospheric delay (meters).
    static double saastamoinen_tropo_m(double el_deg, double h_m);

    // Helper: compute satellite ECEF positions (Sagnac-corrected) & elevations via EphemerisMath.
    static std::vector<RtkSatState> compute_sat_states(
        double rx_tow_sec,
        const std::vector<Ephemeris>& eph_list,
        const RtcmBaseStation& base_arp,
        const RtcmEpoch& base_epoch);

    RtkSolution process_epoch(double rover_tow_sec,
                              const std::vector<RtkRoverObs>& rover_obs,
                              const RtcmEpoch& base_epoch,
                              const RtcmBaseStation& base_arp,
                              const std::vector<RtkSatState>& sat_states);

private:
    struct MatchedSat {
        uint8_t prn       = 0;
        double  sd_pr_m   = 0.0;
        double  sd_cp_cyc = 0.0;
        double  sv_x      = 0.0;
        double  sv_y      = 0.0;
        double  sv_z      = 0.0;
        double  sv_vx     = 0.0;
        double  sv_vy     = 0.0;
        double  sv_vz     = 0.0;
        double  svr_x     = 0.0;
        double  svr_y     = 0.0;
        double  svr_z     = 0.0;
        double  el_deg    = 0.0;
        bool    slip      = false;
    };

    struct AtmoRef {
        double r_lat        = 0.0;
        double r_lon        = 0.0;
        double r_alt        = 0.0;
        double b_lat        = 0.0;
        double b_lon        = 0.0;
        double b_alt        = 0.0;
        double sd_tropo_ref = 0.0;
        double sd_iono_ref  = 0.0;
    };

    static bool chol_factor(size_t n, const std::vector<double>& A, std::vector<double>& L);
    static void chol_solve_vec(size_t n, const std::vector<double>& L,
                               const std::vector<double>& b, std::vector<double>& x);
    static double geom_range(double sx, double sy, double sz, double rx, double ry, double rz);
    static double sd_var(double sigma0, double el_deg);
    static size_t select_ref_idx(const std::vector<MatchedSat>& sats);
    size_t select_ref_idx_for_epoch(const std::vector<MatchedSat>& sats) const;

    AtmoRef make_atmo_ref(const MatchedSat& ref, const double rx[3],
                          const RtcmBaseStation& base_arp) const;
    void compute_dd_atmo(const MatchedSat& s, const double rx[3],
                         const RtcmBaseStation& base_arp, const AtmoRef& aref,
                         double& dd_tropo, double& dd_iono) const;

    bool solve_dd_code_wls(const std::vector<MatchedSat>& sats, size_t ref_idx,
                           const RtcmBaseStation& base_arp, double rx[3]) const;
    void screen_code_outliers(std::vector<MatchedSat>& sats,
                              const RtcmBaseStation& base_arp) const;
    bool seed_position_wls(const std::vector<MatchedSat>& sats, size_t ref_idx,
                           const RtcmBaseStation& base_arp);
    void reconcile_states(const std::vector<MatchedSat>& sats, size_t ref_idx, double dt_sec,
                          std::vector<bool>& is_fresh, bool& ref_lost);
    bool ekf_dd_update(const std::vector<MatchedSat>& sats, size_t ref_idx,
                       const RtcmBaseStation& base_arp, std::vector<bool>& ekf_slipped,
                       double max_code_rms);

    RtkConfig  cfg_;
    IonoParams iono_{};
    bool       initialized_     = false;
    double     last_tow_sec_    = -1.0;
    double     cur_tow_sec_     = 0.0;
    double     prev_sd_clk_m_   = 0.0;
    bool       has_prev_sd_clk_ = false;
    uint8_t    ref_prn_         = 0;
    int        fix_confirm_cnt_ = 0;
    bool       in_fixed_        = false;

    std::vector<uint8_t> active_prns_; // Non-ref PRNs matching state indices 3..3+m-1
    std::vector<double>  x_;           // [rx_x, rx_y, rx_z, N_dd_0..N_dd_{m-1}]
    std::vector<double>  P_;           // n*n symmetric covariance (row-major)

    std::array<uint16_t, 33>  prev_base_lock_{};
    std::array<bool, 33>      has_prev_base_lock_{};
    std::array<RtkSvDrop, 33> last_sv_status_{};
    std::array<bool, 33>      last_sv_slip_{};
    std::array<bool, 33>      sv_fixed_{};
};
