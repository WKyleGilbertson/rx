#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include "waas_integrity_c.h"

struct WaasFastCorr {
    bool    valid   = false;
    double  prc_m   = 0.0;
    double  rrc_mps = 0.0;
    double  dt_rrc  = 0.0;
    double  t_of    = 0.0;
    uint8_t udrei   = 15;
    uint8_t iodf    = 0;
    uint8_t ai      = 0;
};

struct WaasLongTermCorr {
    bool    valid    = false;
    uint8_t iode     = 0;
    uint8_t vel_code = 0;
    double  dx_m     = 0.0;
    double  dy_m     = 0.0;
    double  dz_m     = 0.0;
    double  daf0_s   = 0.0;
    double  dvx_mps  = 0.0;
    double  dvy_mps  = 0.0;
    double  dvz_mps  = 0.0;
    double  daf1_sps = 0.0;
    double  t0_tod   = 0.0;
    double  t_rec    = 0.0;
};

struct WaasDegradationParams {
    bool   valid        = false;
    double b_rrc        = 0.0;
    double c_ltc_lsb    = 0.0;
    double c_ltc_v1     = 0.0;
    double i_ltc_v1     = 0.0;
    double c_ltc_v0     = 0.0;
    double tau_ltc      = 0.0;
    double c_geo_lsb    = 0.0;
    double c_geo_v      = 0.0;
    double i_geo        = 0.0;
    double c_er         = 0.0;
    double c_iono_step  = 0.0;
    double i_iono       = 0.0;
    double c_iono_ramp  = 0.0;
    bool   rss_udre     = false;
    bool   rss_iono     = false;
    double c_covariance = 0.0;
    double t_rec        = 0.0;
};

struct WaasCovMatrix {
    bool    valid     = false;
    uint8_t iodp      = 0;
    uint8_t scale_exp = 0;
    double  e[4][4]{};
    double  t_rec     = 0.0;
};

struct WaasServiceRegion {
    int16_t lat1_deg = 0;
    int16_t lon1_deg = 0;
    int16_t lat2_deg = 0;
    int16_t lon2_deg = 0;
    uint8_t shape    = 1;
};

struct WaasServiceMsg {
    bool    valid              = false;
    uint8_t iods               = 0;
    uint8_t num_msgs           = 0;
    uint8_t msg_num            = 0;
    uint8_t num_regions        = 0;
    uint8_t priority_code      = 0;
    uint8_t delta_udre_in_idx  = 0;
    uint8_t delta_udre_out_idx = 0;
    std::array<WaasServiceRegion, 5> regions{};
    double  t_rec              = 0.0;
};

struct WaasIonoBandMask {
    bool    valid     = false;
    uint8_t num_bands = 0;
    uint8_t band      = 0;
    uint8_t iodi      = 0;
    std::array<uint8_t, 201> mask{};
    double  t_rec     = 0.0;
};

struct WaasIonoBlock {
    bool    valid = false;
    uint8_t band  = 0;
    uint8_t block = 0;
    uint8_t iodi  = 0;
    std::array<double, 15>  delay_m{};
    std::array<uint8_t, 15> givei{};
    double  t_rec = 0.0;
};

struct WaasGeoState {
    l1if_c_waas_geo_state_t c;
    WaasGeoState() { l1if_c_waas_geo_state_init(&c); }
};

struct WaasBeta2Eval {
    bool   valid             = false;
    double pr_corr_m         = 0.0;
    double dx_m              = 0.0;
    double dy_m              = 0.0;
    double dz_m              = 0.0;
    double iono_delay_m      = 0.0;
    double delta_udre        = 1.0;
    double sigma_flt_var_m2  = 0.0;
    double sigma_uire_var_m2 = 0.0;
};

struct WaasProtectionLevels {
    bool    valid           = false;
    double  hpl_sbas_m      = 0.0;
    double  vpl_sbas_m      = 0.0;
    bool    hpl_sbas_valid  = false;
    bool    vpl_sbas_valid  = false;
    bool    beta2_valid     = false;
    bool    beta3_valid     = false;
    uint8_t phase_of_flight = 0;
};

class WaasIntegrity {
public:
    static constexpr double  HAL_BETA2_M       = L1IF_WAAS_HAL_BETA2_M;
    static constexpr double  VAL_BETA2_M       = L1IF_WAAS_VAL_BETA2_M;
    static constexpr double  HAL_BETA3_M       = L1IF_WAAS_HAL_BETA3_M;
    static constexpr double  VAL_BETA3_M       = L1IF_WAAS_VAL_BETA3_M;
    static constexpr uint8_t PHASE_ENROUTE     = L1IF_WAAS_PHASE_ENROUTE;
    static constexpr uint8_t PHASE_LNAV        = L1IF_WAAS_PHASE_LNAV;
    static constexpr uint8_t PHASE_LNAV_VNAV   = L1IF_WAAS_PHASE_LNAV_VNAV;
    static constexpr uint8_t PHASE_LPV         = L1IF_WAAS_PHASE_LPV;
    static constexpr double  KH_PA             = L1IF_WAAS_KH_PA;
    static constexpr double  KV_PA             = L1IF_WAAS_KV_PA;
    static constexpr double  TTA_SEC           = L1IF_WAAS_TTA_SEC;
    static constexpr double PA_LTC_TIMEOUT_S  = L1IF_WAAS_PA_LTC_TIMEOUT_S;
    static constexpr double PA_MT18_TIMEOUT_S = L1IF_WAAS_PA_MT18_TIMEOUT_S;
    static constexpr double PA_MT26_TIMEOUT_S = L1IF_WAAS_PA_MT26_TIMEOUT_S;
    static constexpr double PA_MT10_TIMEOUT_S = L1IF_WAAS_PA_MT10_TIMEOUT_S;
    static constexpr double PA_MT28_TIMEOUT_S = L1IF_WAAS_PA_MT28_TIMEOUT_S;
    static constexpr double PA_MT7_TIMEOUT_S  = L1IF_WAAS_PA_MT7_TIMEOUT_S;
    static constexpr double PA_MT9_TIMEOUT_S  = L1IF_WAAS_PA_MT9_TIMEOUT_S;
    static constexpr double PA_MT27_TIMEOUT_S = L1IF_WAAS_PA_MT27_TIMEOUT_S;

    static double   wrap_week(double dt);
    static uint32_t get_bits(const uint8_t* bits, uint8_t inv, int start, int len);
    static int32_t  get_signed(const uint8_t* bits, uint8_t inv, int start, int len);

    static double udrei_to_var_m2(uint8_t udrei);
    static double ai_to_accel_mps2(uint8_t ai);
    static double fast_corr_timeout_s(uint8_t ai, uint8_t iodf, bool has_mt7, bool pa_mode);
    static double mt27_delta_udre_scale(uint8_t idx);
    static double givei_to_var_m2(uint8_t givei);

    static WaasDegradationParams decode_mt10(const uint8_t* bits250, uint8_t inv, double rx_tow_sec);
    static WaasIonoBandMask      decode_mt18(const uint8_t* bits250, uint8_t inv, double rx_tow_sec);
    static WaasIonoBlock         decode_mt26(const uint8_t* bits250, uint8_t inv, double rx_tow_sec);
    static WaasServiceMsg        decode_mt27(const uint8_t* bits250, uint8_t inv, double rx_tow_sec);
    static int                   decode_mt28_block(const uint8_t* bits250, uint8_t inv,
                                                   int block_idx, double rx_tow_sec,
                                                   WaasCovMatrix& out_cov);
    static bool                  ingest_integrity_msg(WaasGeoState& geo, uint8_t msg_type,
                                                      const uint8_t* bits250, uint8_t inv,
                                                      double rx_tow_sec);

    static double compute_mt28_delta_udre(const WaasCovMatrix& cov,
                                          double los_x, double los_y, double los_z,
                                          double c_cov = 0.0);
    static void   compute_ipp(double rx_lat_deg, double rx_lon_deg,
                              double az_deg, double el_deg,
                              double& ipp_lat_deg, double& ipp_lon_deg);
    static bool   interpolate_iono_ipp(const WaasGeoState& geo, double rx_tow_sec,
                                       double rx_lat_deg, double rx_lon_deg,
                                       double az_deg, double el_deg,
                                       double& out_vert_delay_m, double& out_uive_var_m2,
                                       double& out_age_s);
    static bool   point_in_region(const WaasServiceRegion& reg, double lat_deg, double lon_deg);
    static double resolve_mt27_delta_udre(const std::vector<WaasServiceMsg>& msgs,
                                          double lat_deg, double lon_deg,
                                          double rx_tow_sec, bool& has_active);

    static double compute_sigma_flt_var(double udre_var_m2, double delta_udre,
                                        const WaasDegradationParams& deg,
                                        uint8_t ai, uint8_t iodf, double t_lat_s,
                                        double dt_fc_s, double dt_rrc_s,
                                        uint8_t vel_code, double dt_ltc_rec_s,
                                        double t_tod_s, double t0_tod_s);
    static double compute_sigma_uire_var(double uive_var_m2, double el_deg,
                                         const WaasDegradationParams& deg,
                                         double dt_iono_s);

    static bool evaluate_geo_beta2(const WaasGeoState& geo, uint8_t prn, int iode,
                                   double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                   double az_deg, double el_deg, WaasBeta2Eval& out);

    static bool evaluate_sbas_beta2(const WaasGeoState& geo, uint8_t prn,
                                    uint32_t mt9_toa, uint8_t mt9_ura,
                                    double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                    double az_deg, double el_deg, WaasBeta2Eval& out);

    static WaasProtectionLevels evaluate_alert_limits(
        double hpl_sbas_m, double vpl_sbas_m,
        bool beta2_data_active, bool beta1_data_active,
        bool beta3_requested = false);

    static WaasProtectionLevels compute_protection_levels(
        const std::vector<double>& sv_x, const std::vector<double>& sv_y,
        const std::vector<double>& sv_z, const std::vector<double>& sigma_m,
        double rx_x, double rx_y, double rx_z, double lat_deg, double lon_deg,
        bool beta2_data_active, bool beta1_data_active,
        bool beta3_requested = false);
};
