#include "WaasCorrections.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
constexpr double C_MPS = 299792458.0;
} // namespace

WaasCorrections& WaasCorrections::instance() { static WaasCorrections inst; return inst; }

void WaasCorrections::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    ref_tow_sec_ = 0.0; mt1_cnt_ = fast_cnt_ = ltc_cnt_ = 0;
    mt10_cnt_ = mt26_cnt_ = mt27_cnt_ = mt28_cnt_ = 0; last_applied_ = 0;
    geos_.clear();
}

void WaasCorrections::set_reference_tow(double gps_tow_sec) {
    if (gps_tow_sec <= 0.0) return;
    std::lock_guard<std::mutex> lk(mtx_); ref_tow_sec_ = gps_tow_sec;
}

void WaasCorrections::record_epoch_applied(int n_applied) {
    std::lock_guard<std::mutex> lk(mtx_); last_applied_ = n_applied;
}

std::string WaasCorrections::status_summary() const {
    std::lock_guard<std::mutex> lk(mtx_);
    size_t max_ltc = 0, max_mt18 = 0;
    for (const auto& kv : geos_) {
        if (kv.second.ltc.size() > max_ltc) max_ltc = kv.second.ltc.size();
        size_t bcnt = 0;
        for (const auto& bm : kv.second.mt18) { if (bm.valid) bcnt++; }
        if (bcnt > max_mt18) max_mt18 = bcnt;
    }
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "geos=%zu mt1=%u fast=%u ltc=%u ltc_svs=%zu mt10=%u mt18_b=%zu mt26=%u mt27=%u mt28=%u applied=%d",
                  geos_.size(), mt1_cnt_, fast_cnt_, ltc_cnt_, max_ltc,
                  mt10_cnt_, max_mt18, mt26_cnt_, mt27_cnt_, mt28_cnt_, last_applied_);
    return std::string(buf);
}

void WaasCorrections::update_fast_slot(WaasGeoState& geo, int slot, double prc_m,
                                       uint8_t udrei, uint8_t iodf, double rx_tow_sec) {
    if (slot < 1 || slot > 51) return;
    WaasFastCorr& fc = geo.fast[slot];
    double rrc = 0.0;
    double dt_rrc = 0.0;
    if (fc.valid && fc.t_of > 0.0 && rx_tow_sec > 0.0 && iodf != 3U && fc.iodf != 3U) {
        double dt = WaasIntegrity::wrap_week(rx_tow_sec - fc.t_of);
        if (dt >= 4.0 && dt <= 30.0 && fc.ai != 0U) {
            rrc = std::clamp((prc_m - fc.prc_m) / dt, -0.04, 0.04);
            dt_rrc = dt;
        }
    }
    fc.prc_m   = prc_m;
    fc.rrc_mps = rrc;
    fc.dt_rrc  = dt_rrc;
    fc.t_of    = rx_tow_sec;
    fc.udrei   = udrei;
    fc.iodf    = iodf;
    fc.valid   = (udrei < 14U);
}

void WaasCorrections::parse_ltc_half(WaasGeoState& geo, const uint8_t* bits, uint8_t inv,
                                     int start_bit, double rx_tow_sec) {
    if (!geo.has_mask) return;
    uint32_t vel_code = WaasIntegrity::get_bits(bits, inv, start_bit, 1);
    if (vel_code == 0U) {
        if (WaasIntegrity::get_bits(bits, inv, start_bit + 103, 2) != geo.iodp) return;
        for (int k = 0; k < 2; ++k) {
            int b = start_bit + 1 + k * 51;
            uint32_t slot = WaasIntegrity::get_bits(bits, inv, b, 6);
            if (slot == 0U || slot > 51U) continue;
            uint8_t prn = geo.slot_to_prn[slot];
            if (prn < 1U || prn > 32U) continue;
            WaasLongTermCorr ltc{};
            ltc.valid    = true;
            ltc.vel_code = 0;
            ltc.iode     = static_cast<uint8_t>(WaasIntegrity::get_bits(bits, inv, b + 6, 8));
            ltc.dx_m     = WaasIntegrity::get_signed(bits, inv, b + 14, 9) * 0.125;
            ltc.dy_m     = WaasIntegrity::get_signed(bits, inv, b + 23, 9) * 0.125;
            ltc.dz_m     = WaasIntegrity::get_signed(bits, inv, b + 32, 9) * 0.125;
            ltc.daf0_s   = WaasIntegrity::get_signed(bits, inv, b + 41, 10) * std::ldexp(1.0, -31);
            ltc.t_rec    = rx_tow_sec;
            geo.ltc[prn] = ltc;
        }
    } else {
        int b = start_bit + 1;
        uint32_t slot = WaasIntegrity::get_bits(bits, inv, b, 6);
        uint32_t iodp = WaasIntegrity::get_bits(bits, inv, b + 103, 2);
        if (slot == 0U || slot > 51U || iodp != geo.iodp) return;
        uint8_t prn = geo.slot_to_prn[slot];
        if (prn < 1U || prn > 32U) return;
        WaasLongTermCorr ltc{};
        ltc.valid    = true;
        ltc.vel_code = 1;
        ltc.iode     = static_cast<uint8_t>(WaasIntegrity::get_bits(bits, inv, b + 6, 8));
        ltc.dx_m     = WaasIntegrity::get_signed(bits, inv, b + 14, 11) * 0.125;
        ltc.dy_m     = WaasIntegrity::get_signed(bits, inv, b + 25, 11) * 0.125;
        ltc.dz_m     = WaasIntegrity::get_signed(bits, inv, b + 36, 11) * 0.125;
        ltc.daf0_s   = WaasIntegrity::get_signed(bits, inv, b + 47, 11) * std::ldexp(1.0, -31);
        ltc.dvx_mps  = WaasIntegrity::get_signed(bits, inv, b + 58, 8)  * std::ldexp(1.0, -11);
        ltc.dvy_mps  = WaasIntegrity::get_signed(bits, inv, b + 66, 8)  * std::ldexp(1.0, -11);
        ltc.dvz_mps  = WaasIntegrity::get_signed(bits, inv, b + 74, 8)  * std::ldexp(1.0, -11);
        ltc.daf1_sps = WaasIntegrity::get_signed(bits, inv, b + 82, 8)  * std::ldexp(1.0, -39);
        ltc.t0_tod   = static_cast<double>(WaasIntegrity::get_bits(bits, inv, b + 90, 13)) * 16.0;
        ltc.t_rec    = rx_tow_sec;
        geo.ltc[prn] = ltc;
    }
}

void WaasCorrections::ingest_message(int geo_prn, uint8_t msg_type,
                                     const uint8_t* bits250, uint8_t inv,
                                     double rx_tow_sec) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (rx_tow_sec <= 0.0 && ref_tow_sec_ > 0.0) rx_tow_sec = std::round(ref_tow_sec_);
    WaasGeoState& geo = geos_[geo_prn];

    if (msg_type == 0U) { geo.mt0_tow = rx_tow_sec; return; }
    if (msg_type == 10U || msg_type == 18U || msg_type == 26U || msg_type == 27U || msg_type == 28U) {
        if (WaasIntegrity::ingest_integrity_msg(geo, msg_type, bits250, inv, rx_tow_sec)) {
            if (msg_type == 10U) mt10_cnt_++;
            else if (msg_type == 26U) mt26_cnt_++;
            else if (msg_type == 27U) mt27_cnt_++;
            else if (msg_type == 28U) mt28_cnt_++;
        }
        return;
    }
    if (msg_type == 1U) {
        uint8_t new_iodp = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 224, 2));
        geo.slot_to_prn.fill(0);
        int slot = 1;
        for (int i = 0; i < 210 && slot <= 51; ++i) {
            if (((bits250[14 + i] ^ inv) & 1U) != 0U) {
                uint8_t prn = (i < 37 || (i >= 119 && i < 158)) ? static_cast<uint8_t>(i + 1) : 0U;
                geo.slot_to_prn[slot++] = prn;
            }
        }
        if (geo.has_mask && new_iodp != geo.iodp) {
            geo.fast.fill(WaasFastCorr{});
            geo.ltc.clear();
            geo.mt28.fill(WaasCovMatrix{});
        }
        geo.iodp = new_iodp;
        geo.has_mask = true;
        mt1_cnt_++;
        return;
    }
    if (!geo.has_mask) return;

    if (msg_type >= 2U && msg_type <= 5U) {
        uint8_t iodf = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 14, 2));
        if (WaasIntegrity::get_bits(bits250, inv, 16, 2) != geo.iodp) return;
        int base_slot = (msg_type - 2U) * 13 + 1;
        for (int k = 0; k < 13 && (base_slot + k) <= 51; ++k) {
            double prc_m = WaasIntegrity::get_signed(bits250, inv, 18 + k * 12, 12) * 0.125;
            uint8_t udrei = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 174 + k * 4, 4));
            update_fast_slot(geo, base_slot + k, prc_m, udrei, iodf, rx_tow_sec);
        }
        fast_cnt_++;
    } else if (msg_type == 6U) {
        for (int s = 1; s <= 51; ++s) {
            uint8_t iodf_blk = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 14 + ((s - 1) / 13) * 2, 2));
            uint8_t udrei = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 22 + (s - 1) * 4, 4));
            if (iodf_blk == 3U || iodf_blk == geo.fast[s].iodf) {
                geo.fast[s].udrei = udrei;
                geo.fast[s].valid = (udrei < 14U) && (geo.fast[s].t_of > 0.0);
            }
        }
    } else if (msg_type == 7U) {
        if (WaasIntegrity::get_bits(bits250, inv, 18, 2) != geo.iodp) return;
        geo.t_lat   = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 14, 4));
        geo.mt7_tow = rx_tow_sec;
        for (int s = 1; s <= 51; ++s) {
            geo.fast[s].ai = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 22 + (s - 1) * 4, 4));
        }
    } else if (msg_type == 24U) {
        uint8_t iodp = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 110, 2));
        uint8_t blk  = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 112, 2));
        uint8_t iodf = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 114, 2));
        if (iodp == geo.iodp) {
            int base_slot = blk * 13 + 1;
            for (int k = 0; k < 6 && (base_slot + k) <= 51; ++k) {
                double prc_m = WaasIntegrity::get_signed(bits250, inv, 14 + k * 12, 12) * 0.125;
                uint8_t udrei = static_cast<uint8_t>(WaasIntegrity::get_bits(bits250, inv, 86 + k * 4, 4));
                update_fast_slot(geo, base_slot + k, prc_m, udrei, iodf, rx_tow_sec);
            }
        }
        parse_ltc_half(geo, bits250, inv, 120, rx_tow_sec);
        fast_cnt_++; ltc_cnt_++;
    } else if (msg_type == 25U) {
        parse_ltc_half(geo, bits250, inv, 14, rx_tow_sec);
        parse_ltc_half(geo, bits250, inv, 120, rx_tow_sec);
        ltc_cnt_++;
    }
}

bool WaasCorrections::apply_gps_correction(uint8_t prn, int iode, double rx_tow_sec,
                                           double& sv_x, double& sv_y, double& sv_z,
                                           double& pr_corr_m, double& udre_var_m2) const {
    if (prn < 1U || prn > 32U || rx_tow_sec <= 0.0) return false;
    std::lock_guard<std::mutex> lk(mtx_);
    bool found = false;
    double best_var = 1e9, best_pr = 0.0, best_dx = 0.0, best_dy = 0.0, best_dz = 0.0;

    for (const auto& kv : geos_) {
        const WaasGeoState& geo = kv.second;
        if (!geo.has_mask) continue;
        if (geo.mt0_tow > 0.0 && std::fabs(WaasIntegrity::wrap_week(rx_tow_sec - geo.mt0_tow)) < 60.0) continue;
        int slot = 0;
        for (int s = 1; s <= 51; ++s) { if (geo.slot_to_prn[s] == prn) { slot = s; break; } }
        if (slot == 0) continue;

        const WaasFastCorr& fc = geo.fast[slot];
        if (!fc.valid || fc.udrei >= 14U || fc.t_of <= 0.0) continue;
        double dt_mt7 = (geo.mt7_tow > 0.0) ? WaasIntegrity::wrap_week(rx_tow_sec - geo.mt7_tow) : 1e9;
        bool has_mt7 = (dt_mt7 >= -2.0 && dt_mt7 <= WaasIntegrity::PA_MT7_TIMEOUT_S);
        double dt_fc = WaasIntegrity::wrap_week(rx_tow_sec - fc.t_of);
        if (dt_fc < -2.0 || dt_fc > WaasIntegrity::fast_corr_timeout_s(fc.ai, fc.iodf, has_mt7, false)) continue;

        double var = WaasIntegrity::udrei_to_var_m2(fc.udrei);
        if (var >= best_var) continue;
        auto it = geo.ltc.find(prn);
        if (it == geo.ltc.end() || !it->second.valid) continue;
        const WaasLongTermCorr& ltc = it->second;
        double ltc_age = WaasIntegrity::wrap_week(rx_tow_sec - ltc.t_rec);
        if (((iode >= 0) && ltc.iode != static_cast<uint8_t>(iode)) || ltc_age < -2.0 || ltc_age > 240.0) continue;

        double dt_lt = 0.0;
        if (ltc.vel_code == 1U) {
            double tod = std::fmod(rx_tow_sec, 86400.0);
            if (tod < 0.0) tod += 86400.0;
            dt_lt = tod - ltc.t0_tod;
            if (dt_lt >  43200.0) dt_lt -= 86400.0;
            if (dt_lt < -43200.0) dt_lt += 86400.0;
        }
        best_dx  = ltc.dx_m + ltc.dvx_mps * dt_lt;
        best_dy  = ltc.dy_m + ltc.dvy_mps * dt_lt;
        best_dz  = ltc.dz_m + ltc.dvz_mps * dt_lt;
        best_pr  = fc.prc_m + fc.rrc_mps * std::max(0.0, dt_fc) + (ltc.daf0_s + ltc.daf1_sps * dt_lt) * C_MPS;
        best_var = var;
        found    = true;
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
    if (it == geos_.end() || !it->second.mt10.valid) return false;
    out = it->second.mt10; return true;
}

bool WaasCorrections::get_cov_matrix(int geo_prn, uint8_t prn, WaasCovMatrix& out) const {
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = geos_.find(geo_prn);
    if (it == geos_.end() || !it->second.has_mask) return false;
    for (int s = 1; s <= 51; ++s) {
        if (it->second.slot_to_prn[s] == prn && it->second.mt28[s].valid) { out = it->second.mt28[s]; return true; }
    }
    return false;
}

double WaasCorrections::get_region_delta_udre(int geo_prn, double lat_deg, double lon_deg,
                                              double rx_tow_sec, bool& has_active) const {
    std::lock_guard<std::mutex> lk(mtx_);
    has_active = false;
    auto it = geos_.find(geo_prn);
    return (it == geos_.end()) ? 1.0 : WaasIntegrity::resolve_mt27_delta_udre(it->second.mt27, lat_deg, lon_deg, rx_tow_sec, has_active);
}
