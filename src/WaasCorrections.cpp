#include "WaasCorrections.hpp"
#include "waas_corrections_c.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

WaasDegradationParams from_c_deg(const l1if_c_waas_deg_t& c) {
    WaasDegradationParams d{};
    d.valid        = c.valid;
    d.b_rrc        = c.b_rrc;
    d.c_ltc_lsb    = c.c_ltc_lsb;
    d.c_ltc_v1     = c.c_ltc_v1;
    d.i_ltc_v1     = c.i_ltc_v1;
    d.c_ltc_v0     = c.c_ltc_v0;
    d.tau_ltc      = c.tau_ltc;
    d.c_geo_lsb    = c.c_geo_lsb;
    d.c_geo_v      = c.c_geo_v;
    d.i_geo        = c.i_geo;
    d.c_er         = c.c_er;
    d.c_iono_step  = c.c_iono_step;
    d.i_iono       = c.i_iono;
    d.c_iono_ramp  = c.c_iono_ramp;
    d.rss_udre     = c.rss_udre;
    d.rss_iono     = c.rss_iono;
    d.c_covariance = c.c_covariance;
    d.t_rec        = c.t_rec;
    return d;
}

} // namespace

WaasCorrections& WaasCorrections::instance() { static WaasCorrections inst; return inst; }

void WaasCorrections::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    ref_tow_sec_ = 0.0;
    mt1_cnt_ = fast_cnt_ = ltc_cnt_ = 0;
    mt10_cnt_ = mt26_cnt_ = mt27_cnt_ = mt28_cnt_ = 0;
    last_applied_ = 0;
    geos_.clear();
}

void WaasCorrections::set_reference_tow(double gps_tow_sec) {
    if (gps_tow_sec <= 0.0) return;
    std::lock_guard<std::mutex> lk(mtx_);
    ref_tow_sec_ = gps_tow_sec;
}

void WaasCorrections::record_epoch_applied(int n_applied) {
    std::lock_guard<std::mutex> lk(mtx_);
    last_applied_ = n_applied;
}

std::string WaasCorrections::status_summary() const {
    std::lock_guard<std::mutex> lk(mtx_);
    size_t max_ltc = 0, max_mt18 = 0;
    for (const auto& kv : geos_) {
        size_t ltc_n = 0, mt18_n = 0;
        l1if_c_waas_geo_counts(&kv.second.c, &ltc_n, &mt18_n);
        if (ltc_n > max_ltc) max_ltc = ltc_n;
        if (mt18_n > max_mt18) max_mt18 = mt18_n;
    }
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "geos=%zu mt1=%u fast=%u ltc=%u ltc_svs=%zu mt10=%u mt18_b=%zu mt26=%u mt27=%u mt28=%u applied=%d",
                  geos_.size(), mt1_cnt_, fast_cnt_, ltc_cnt_, max_ltc,
                  mt10_cnt_, max_mt18, mt26_cnt_, mt27_cnt_, mt28_cnt_, last_applied_);
    return std::string(buf);
}

void WaasCorrections::ingest_message(int geo_prn, uint8_t msg_type,
                                     const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (rx_tow_sec <= 0.0 && ref_tow_sec_ > 0.0) rx_tow_sec = std::round(ref_tow_sec_);
    WaasGeoState& geo = geos_[geo_prn];
    uint32_t inc = l1if_c_waas_ingest_message(&geo.c, msg_type, bits250, inv, rx_tow_sec);
    if (inc & L1IF_WAAS_INC_MT1)  mt1_cnt_++;
    if (inc & L1IF_WAAS_INC_FAST) fast_cnt_++;
    if (inc & L1IF_WAAS_INC_LTC)  ltc_cnt_++;
    if (inc & L1IF_WAAS_INC_MT10) mt10_cnt_++;
    if (inc & L1IF_WAAS_INC_MT26) mt26_cnt_++;
    if (inc & L1IF_WAAS_INC_MT27) mt27_cnt_++;
    if (inc & L1IF_WAAS_INC_MT28) mt28_cnt_++;
}

bool WaasCorrections::apply_gps_correction(uint8_t prn, int iode, double rx_tow_sec,
                                           double& sv_x, double& sv_y, double& sv_z,
                                           double& pr_corr_m, double& udre_var_m2) const {
    if (prn < 1U || prn > 32U || rx_tow_sec <= 0.0) return false;
    std::lock_guard<std::mutex> lk(mtx_);
    bool found = false;
    double best_var = 1e9, best_pr = 0.0, best_dx = 0.0, best_dy = 0.0, best_dz = 0.0;
    for (const auto& kv : geos_) {
        double dx = 0.0, dy = 0.0, dz = 0.0, pr = 0.0, uvar = 0.0;
        if (l1if_c_waas_eval_geo_gps_corr(&kv.second.c, prn, iode, rx_tow_sec, &dx, &dy, &dz, &pr, &uvar) &&
            uvar < best_var) {
            best_dx = dx; best_dy = dy; best_dz = dz; best_pr = pr; best_var = uvar; found = true;
        }
    }
    if (!found) return false;
    sv_x += best_dx; sv_y += best_dy; sv_z += best_dz;
    pr_corr_m = best_pr; udre_var_m2 = best_var;
    return true;
}

bool WaasCorrections::evaluate_gps_beta2(uint8_t prn, int iode, double rx_tow_sec,
                                         double rx_lat_deg, double rx_lon_deg,
                                         double az_deg, double el_deg, WaasBeta2Eval& out) const {
    out = WaasBeta2Eval{};
    if (prn < 1U || prn > 32U || rx_tow_sec <= 0.0) return false;
    std::lock_guard<std::mutex> lk(mtx_);
    double best_var = 1e12;
    for (const auto& kv : geos_) {
        WaasBeta2Eval cand{};
        if (WaasIntegrity::evaluate_geo_beta2(kv.second, prn, iode, rx_tow_sec,
                                              rx_lat_deg, rx_lon_deg, az_deg, el_deg, cand)) {
            double tot = cand.sigma_flt_var_m2 + cand.sigma_uire_var_m2;
            if (tot < best_var) { best_var = tot; out = cand; }
        }
    }
    return out.valid;
}

bool WaasCorrections::evaluate_sbas_beta2(uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                                          double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                          double az_deg, double el_deg, WaasBeta2Eval& out) const {
    out = WaasBeta2Eval{};
    if (prn < 120U || prn > 158U || mt9_ura >= 15U || rx_tow_sec <= 0.0) return false;
    std::lock_guard<std::mutex> lk(mtx_);
    double best_var = 1e12;
    for (const auto& kv : geos_) {
        WaasBeta2Eval cand{};
        if (WaasIntegrity::evaluate_sbas_beta2(kv.second, prn, mt9_toa, mt9_ura, rx_tow_sec,
                                               rx_lat_deg, rx_lon_deg, az_deg, el_deg, cand)) {
            double tot = cand.sigma_flt_var_m2 + cand.sigma_uire_var_m2;
            if (tot < best_var) { best_var = tot; out = cand; }
        }
    }
    return out.valid;
}

bool WaasCorrections::get_degradation_params(int geo_prn, WaasDegradationParams& out) const {
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = geos_.find(geo_prn);
    if (it == geos_.end() || !it->second.c.mt10.valid) return false;
    out = from_c_deg(it->second.c.mt10);
    return true;
}

bool WaasCorrections::get_cov_matrix(int geo_prn, uint8_t prn, WaasCovMatrix& out) const {
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = geos_.find(geo_prn);
    if (it == geos_.end()) return false;
    l1if_c_waas_cov_t c{};
    if (!l1if_c_waas_get_cov_matrix(&it->second.c, prn, &c)) return false;
    out.valid = c.valid; out.iodp = c.iodp; out.scale_exp = c.scale_exp;
    std::memcpy(out.e, c.e, sizeof(out.e));
    out.t_rec = c.t_rec;
    return true;
}

double WaasCorrections::get_region_delta_udre(int geo_prn, double lat_deg, double lon_deg,
                                              double rx_tow_sec, bool& has_active) const {
    std::lock_guard<std::mutex> lk(mtx_);
    has_active = false;
    auto it = geos_.find(geo_prn);
    if (it == geos_.end()) return 1.0;
    return l1if_c_waas_resolve_mt27_delta_udre(
        it->second.c.mt27, it->second.c.mt27_count, lat_deg, lon_deg, rx_tow_sec, &has_active);
}
