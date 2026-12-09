#pragma once
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include "WaasIntegrity.hpp"

class WaasCorrections {
public:
    static WaasCorrections& instance();

    void reset();
    void set_reference_tow(double gps_tow_sec);
    void record_epoch_applied(int n_applied);
    int get_last_applied() const { std::lock_guard<std::mutex> lk(mtx_); return last_applied_; }
    std::string status_summary() const;

    void ingest_message(int geo_prn, uint8_t msg_type,
                        const uint8_t* bits250, uint8_t inv,
                        double rx_tow_sec);

    bool apply_gps_correction(uint8_t prn, int iode, double rx_tow_sec,
                              double& sv_x, double& sv_y, double& sv_z,
                              double& pr_corr_m, double& udre_var_m2) const;

    bool evaluate_gps_beta2(uint8_t prn, int iode, double rx_tow_sec,
                            double rx_lat_deg, double rx_lon_deg,
                            double az_deg, double el_deg,
                            WaasBeta2Eval& out) const;

    bool evaluate_sbas_beta2(uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                             double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                             double az_deg, double el_deg,
                             WaasBeta2Eval& out) const;

    bool get_degradation_params(int geo_prn, WaasDegradationParams& out) const;
    bool get_cov_matrix(int geo_prn, uint8_t prn, WaasCovMatrix& out) const;
    double get_region_delta_udre(int geo_prn, double lat_deg, double lon_deg,
                                 double rx_tow_sec, bool& has_active) const;

    static double udrei_to_var_m2(uint8_t udrei) { return WaasIntegrity::udrei_to_var_m2(udrei); }

private:
    static void parse_ltc_half(WaasGeoState& geo, const uint8_t* bits, uint8_t inv,
                               int start_bit, double rx_tow_sec);
    static void update_fast_slot(WaasGeoState& geo, int slot, double prc_m,
                                 uint8_t udrei, uint8_t iodf, double rx_tow_sec);

    mutable std::mutex mtx_;
    double ref_tow_sec_ = 0.0;
    uint32_t mt1_cnt_ = 0;
    uint32_t fast_cnt_ = 0;
    uint32_t ltc_cnt_ = 0;
    uint32_t mt10_cnt_ = 0;
    uint32_t mt26_cnt_ = 0;
    uint32_t mt27_cnt_ = 0;
    uint32_t mt28_cnt_ = 0;
    int last_applied_ = 0;
    std::unordered_map<int, WaasGeoState> geos_;
};
