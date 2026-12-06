#include "WaasCorrections.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
constexpr double C_MPS = 299792458.0;

double wrap_week(double dt) {
    if (dt >  302400.0) dt -= 604800.0;
    if (dt < -302400.0) dt += 604800.0;
    return dt;
}
} // namespace

WaasCorrections& WaasCorrections::instance() {
    static WaasCorrections inst;
    return inst;
}

void WaasCorrections::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    ref_tow_sec_ = 0.0;
    mt1_cnt_ = fast_cnt_ = ltc_cnt_ = 0;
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
    size_t max_ltc = 0;
    for (const auto& kv : geos_) {
        if (kv.second.ltc.size() > max_ltc) max_ltc = kv.second.ltc.size();
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf), "geos=%zu mt1=%u fast=%u ltc=%u ltc_svs=%zu applied=%d",
                  geos_.size(), mt1_cnt_, fast_cnt_, ltc_cnt_, max_ltc, last_applied_);
    return std::string(buf);
}

uint32_t WaasCorrections::get_bits(const uint8_t* bits, uint8_t inv, int start, int len) {
    uint32_t val = 0;
    for (int i = 0; i < len; ++i) {
        val = (val << 1) | ((bits[start + i] ^ inv) & 1U);
    }
    return val;
}

int32_t WaasCorrections::get_signed(const uint8_t* bits, uint8_t inv, int start, int len) {
    uint32_t u = get_bits(bits, inv, start, len);
    if (u & (1U << (len - 1))) {
        u |= (~0U << len);
    }
    return static_cast<int32_t>(u);
}

double WaasCorrections::udrei_to_var_m2(uint8_t udrei) {
    static constexpr double kTable[14] = {
        0.0520, 0.0924, 0.1444, 0.2830, 0.4678, 0.8315, 1.2992,
        1.8709, 2.5465, 3.3260, 5.1968, 20.7870, 230.9661, 2078.695
    };
    return (udrei < 14U) ? kTable[udrei] : 9999.0;
}

void WaasCorrections::update_fast_slot(GeoState& geo, int slot, double prc_m,
                                       uint8_t udrei, uint8_t iodf, double rx_tow_sec) {
    if (slot < 1 || slot > 51) return;
    WaasFastCorr& fc = geo.fast[slot];
    double rrc = 0.0;
    if (fc.valid && fc.t_of > 0.0 && rx_tow_sec > 0.0) {
        double dt = wrap_week(rx_tow_sec - fc.t_of);
        if (dt >= 4.0 && dt <= 30.0 && fc.ai != 0U) {
            rrc = std::clamp((prc_m - fc.prc_m) / dt, -0.04, 0.04);
        }
    }
    fc.prc_m   = prc_m;
    fc.rrc_mps = rrc;
    fc.t_of    = rx_tow_sec;
    fc.udrei   = udrei;
    fc.iodf    = iodf;
    fc.valid   = (udrei < 14U);
}

void WaasCorrections::parse_ltc_half(GeoState& geo, const uint8_t* bits, uint8_t inv,
                                     int start_bit, double rx_tow_sec) {
    if (!geo.has_mask) return;
    uint32_t vel_code = get_bits(bits, inv, start_bit, 1);
    if (vel_code == 0U) {
        uint32_t iodp = get_bits(bits, inv, start_bit + 103, 2);
        if (iodp != geo.iodp) return;
        for (int k = 0; k < 2; ++k) {
            int b = start_bit + 1 + k * 51;
            uint32_t slot = get_bits(bits, inv, b, 6);
            if (slot == 0U || slot > 51U) continue;
            uint8_t prn = geo.slot_to_prn[slot];
            if (prn < 1U || prn > 32U) continue;
            WaasLongTermCorr ltc{};
            ltc.valid    = true;
            ltc.vel_code = 0;
            ltc.iode     = (uint8_t)get_bits(bits, inv, b + 6, 8);
            ltc.dx_m     = get_signed(bits, inv, b + 14, 9) * 0.125;
            ltc.dy_m     = get_signed(bits, inv, b + 23, 9) * 0.125;
            ltc.dz_m     = get_signed(bits, inv, b + 32, 9) * 0.125;
            ltc.daf0_s   = get_signed(bits, inv, b + 41, 10) * std::ldexp(1.0, -31);
            ltc.t_rec    = rx_tow_sec;
            geo.ltc[prn] = ltc;
        }
    } else {
        int b = start_bit + 1;
        uint32_t slot = get_bits(bits, inv, b, 6);
        uint32_t iodp = get_bits(bits, inv, b + 103, 2);
        if (slot == 0U || slot > 51U || iodp != geo.iodp) return;
        uint8_t prn = geo.slot_to_prn[slot];
        if (prn < 1U || prn > 32U) return;
        WaasLongTermCorr ltc{};
        ltc.valid    = true;
        ltc.vel_code = 1;
        ltc.iode     = (uint8_t)get_bits(bits, inv, b + 6, 8);
        ltc.dx_m     = get_signed(bits, inv, b + 14, 11) * 0.125;
        ltc.dy_m     = get_signed(bits, inv, b + 25, 11) * 0.125;
        ltc.dz_m     = get_signed(bits, inv, b + 36, 11) * 0.125;
        ltc.daf0_s   = get_signed(bits, inv, b + 47, 11) * std::ldexp(1.0, -31);
        ltc.dvx_mps  = get_signed(bits, inv, b + 58, 8)  * std::ldexp(1.0, -11);
        ltc.dvy_mps  = get_signed(bits, inv, b + 66, 8)  * std::ldexp(1.0, -11);
        ltc.dvz_mps  = get_signed(bits, inv, b + 74, 8)  * std::ldexp(1.0, -11);
        ltc.daf1_sps = get_signed(bits, inv, b + 82, 8)  * std::ldexp(1.0, -39);
        ltc.t0_tod   = (double)get_bits(bits, inv, b + 90, 13) * 16.0;
        ltc.t_rec    = rx_tow_sec;
        geo.ltc[prn] = ltc;
    }
}

void WaasCorrections::ingest_message(int geo_prn, uint8_t msg_type,
                                     const uint8_t* bits250, uint8_t inv,
                                     double rx_tow_sec) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (rx_tow_sec <= 0.0 && ref_tow_sec_ > 0.0) {
        rx_tow_sec = std::round(ref_tow_sec_);
    }
    GeoState& geo = geos_[geo_prn];

    if (msg_type == 0U) {
        geo.mt0_tow = rx_tow_sec;
        return;
    }
    if (msg_type == 1U) {
        uint8_t new_iodp = (uint8_t)get_bits(bits250, inv, 224, 2);
        geo.slot_to_prn.fill(0);
        int slot = 1;
        for (int i = 0; i < 210 && slot <= 51; ++i) {
            if (((bits250[14 + i] ^ inv) & 1U) != 0U) {
                uint8_t prn = 0;
                if (i < 37) prn = (uint8_t)(i + 1);
                else if (i >= 119 && i < 158) prn = (uint8_t)(i + 1);
                geo.slot_to_prn[slot++] = prn;
            }
        }
        if (geo.has_mask && new_iodp != geo.iodp) {
            geo.fast.fill(WaasFastCorr{});
            geo.ltc.clear();
        }
        geo.iodp = new_iodp;
        geo.has_mask = true;
        mt1_cnt_++;
        return;
    }
    if (!geo.has_mask) return;

    if (msg_type >= 2U && msg_type <= 5U) {
        uint8_t iodf = (uint8_t)get_bits(bits250, inv, 14, 2);
        uint8_t iodp = (uint8_t)get_bits(bits250, inv, 16, 2);
        if (iodp != geo.iodp) return;
        int base_slot = (msg_type - 2U) * 13 + 1;
        for (int k = 0; k < 13; ++k) {
            int slot = base_slot + k;
            if (slot > 51) break;
            double prc_m = get_signed(bits250, inv, 18 + k * 12, 12) * 0.125;
            uint8_t udrei = (uint8_t)get_bits(bits250, inv, 174 + k * 4, 4);
            update_fast_slot(geo, slot, prc_m, udrei, iodf, rx_tow_sec);
        }
        fast_cnt_++;
    } else if (msg_type == 7U) {
        uint8_t iodp = (uint8_t)get_bits(bits250, inv, 18, 2);
        if (iodp != geo.iodp) return;
        for (int slot = 1; slot <= 51; ++slot) {
            geo.fast[slot].ai = (uint8_t)get_bits(bits250, inv, 22 + (slot - 1) * 4, 4);
        }
    } else if (msg_type == 24U) {
        uint8_t iodp = (uint8_t)get_bits(bits250, inv, 110, 2);
        uint8_t blk  = (uint8_t)get_bits(bits250, inv, 112, 2);
        uint8_t iodf = (uint8_t)get_bits(bits250, inv, 114, 2);
        if (iodp == geo.iodp) {
            int base_slot = blk * 13 + 1;
            for (int k = 0; k < 6; ++k) {
                int slot = base_slot + k;
                if (slot > 51) break;
                double prc_m = get_signed(bits250, inv, 14 + k * 12, 12) * 0.125;
                uint8_t udrei = (uint8_t)get_bits(bits250, inv, 86 + k * 4, 4);
                update_fast_slot(geo, slot, prc_m, udrei, iodf, rx_tow_sec);
            }
        }
        parse_ltc_half(geo, bits250, inv, 120, rx_tow_sec);
        fast_cnt_++;
        ltc_cnt_++;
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
    double best_var = 1e9;
    double best_pr = 0.0;
    double best_dx = 0.0, best_dy = 0.0, best_dz = 0.0;

    for (const auto& kv : geos_) {
        const GeoState& geo = kv.second;
        if (!geo.has_mask) continue;
        if (geo.mt0_tow > 0.0 && std::fabs(wrap_week(rx_tow_sec - geo.mt0_tow)) < 60.0) continue;

        int slot = 0;
        for (int s = 1; s <= 51; ++s) {
            if (geo.slot_to_prn[s] == prn) { slot = s; break; }
        }
        if (slot == 0) continue;

        const WaasFastCorr& fc = geo.fast[slot];
        if (!fc.valid || fc.udrei >= 14U || fc.t_of <= 0.0) continue;
        double dt_fc = wrap_week(rx_tow_sec - fc.t_of);
        if (dt_fc < -2.0 || dt_fc > 18.0) continue;

        double var = udrei_to_var_m2(fc.udrei);
        if (var >= best_var) continue;

        double pr_c = fc.prc_m + fc.rrc_mps * std::max(0.0, dt_fc);
        double dx = 0.0, dy = 0.0, dz = 0.0;

        auto it = geo.ltc.find(prn);
        if (it == geo.ltc.end() || !it->second.valid) continue;
        const WaasLongTermCorr& ltc = it->second;
        double ltc_age = wrap_week(rx_tow_sec - ltc.t_rec);
        bool iode_ok = (iode < 0) || (ltc.iode == (uint8_t)iode);
        if (!iode_ok || ltc_age < -2.0 || ltc_age > 240.0) continue;

        double dt_lt = 0.0;
        if (ltc.vel_code == 1U) {
            double tod = std::fmod(rx_tow_sec, 86400.0);
            if (tod < 0.0) tod += 86400.0;
            dt_lt = tod - ltc.t0_tod;
            if (dt_lt >  43200.0) dt_lt -= 86400.0;
            if (dt_lt < -43200.0) dt_lt += 86400.0;
        }
        dx = ltc.dx_m + ltc.dvx_mps * dt_lt;
        dy = ltc.dy_m + ltc.dvy_mps * dt_lt;
        dz = ltc.dz_m + ltc.dvz_mps * dt_lt;
        pr_c += (ltc.daf0_s + ltc.daf1_sps * dt_lt) * C_MPS;

        best_var = var;
        best_pr  = pr_c;
        best_dx  = dx;
        best_dy  = dy;
        best_dz  = dz;
        found    = true;
    }

    if (!found) return false;
    sv_x += best_dx;
    sv_y += best_dy;
    sv_z += best_dz;
    pr_corr_m   = best_pr;
    udre_var_m2 = best_var;
    return true;
}
