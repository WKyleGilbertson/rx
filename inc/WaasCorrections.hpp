#pragma once
#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>

struct WaasFastCorr {
    bool    valid   = false;
    double  prc_m   = 0.0;
    double  rrc_mps = 0.0;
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

    static double udrei_to_var_m2(uint8_t udrei);

private:
    struct GeoState {
        double mt0_tow = -1e9;
        uint8_t iodp = 0;
        bool has_mask = false;
        std::array<uint8_t, 52> slot_to_prn{};
        std::array<WaasFastCorr, 52> fast{};
        std::unordered_map<uint8_t, WaasLongTermCorr> ltc;
    };

    static uint32_t get_bits(const uint8_t* bits, uint8_t inv, int start, int len);
    static int32_t get_signed(const uint8_t* bits, uint8_t inv, int start, int len);
    static void parse_ltc_half(GeoState& geo, const uint8_t* bits, uint8_t inv,
                               int start_bit, double rx_tow_sec);
    static void update_fast_slot(GeoState& geo, int slot, double prc_m,
                                 uint8_t udrei, uint8_t iodf, double rx_tow_sec);

    mutable std::mutex mtx_;
    double ref_tow_sec_ = 0.0;
    uint32_t mt1_cnt_ = 0;
    uint32_t fast_cnt_ = 0;
    uint32_t ltc_cnt_ = 0;
    int last_applied_ = 0;
    std::unordered_map<int, GeoState> geos_;
};
