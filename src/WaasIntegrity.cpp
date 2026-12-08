#include "WaasIntegrity.hpp"
#include <algorithm>
#include <cmath>

namespace {
double cross2d(double px, double py, double ax, double ay, double bx, double by) {
    return (px - bx) * (ay - by) - (ax - bx) * (py - by);
}
} // namespace

double WaasIntegrity::wrap_week(double dt) {
    if (dt >  302400.0) dt -= 604800.0;
    if (dt < -302400.0) dt += 604800.0;
    return dt;
}

uint32_t WaasIntegrity::get_bits(const uint8_t* bits, uint8_t inv, int start, int len) {
    uint32_t val = 0;
    for (int i = 0; i < len; ++i) val = (val << 1) | ((bits[start + i] ^ inv) & 1U);
    return val;
}

int32_t WaasIntegrity::get_signed(const uint8_t* bits, uint8_t inv, int start, int len) {
    uint32_t u = get_bits(bits, inv, start, len);
    if (u & (1U << (len - 1))) u |= (~0U << len);
    return static_cast<int32_t>(u);
}

double WaasIntegrity::udrei_to_var_m2(uint8_t udrei) {
    static constexpr double kTbl[14] = {
        0.0520, 0.0924, 0.1444, 0.2830, 0.4678, 0.8315, 1.2992,
        1.8709, 2.5465, 3.3260, 5.1968, 20.7870, 230.9661, 2078.695
    };
    return (udrei < 14U) ? kTbl[udrei] : 9999.0;
}

double WaasIntegrity::ai_to_accel_mps2(uint8_t ai) {
    static constexpr double kTbl[16] = {
        0.00000, 0.00005, 0.00009, 0.00012, 0.00015, 0.00020, 0.00030, 0.00045,
        0.00060, 0.00090, 0.00150, 0.00210, 0.00270, 0.00330, 0.00460, 0.00580
    };
    return kTbl[(ai < 16U) ? ai : 15U];
}

double WaasIntegrity::fast_corr_timeout_s(uint8_t ai, uint8_t iodf, bool has_mt7, bool pa_mode) {
    static constexpr double kPa[16] = {
        120.0, 120.0, 102.0,  90.0, 90.0, 78.0, 66.0, 54.0,
         42.0,  30.0,  30.0,  18.0, 18.0, 18.0, 12.0, 12.0
    };
    static constexpr double kNpa[16] = {
        180.0, 180.0, 153.0, 135.0, 135.0, 117.0, 99.0, 81.0,
         63.0,  45.0,  45.0,  27.0,  27.0,  27.0, 18.0, 18.0
    };
    if (!has_mt7 || iodf == 3U) return pa_mode ? 12.0 : 18.0;
    uint8_t idx = (ai < 16U) ? ai : 15U;
    return pa_mode ? kPa[idx] : kNpa[idx];
}

double WaasIntegrity::mt27_delta_udre_scale(uint8_t idx) {
    static constexpr double kTbl[16] = {
        1.0, 1.1, 1.25, 1.5, 2.0, 3.0, 4.0, 5.0,
        6.0, 8.0, 10.0, 20.0, 30.0, 40.0, 50.0, 100.0
    };
    return kTbl[(idx < 16U) ? idx : 15U];
}

double WaasIntegrity::givei_to_var_m2(uint8_t givei) {
    static constexpr double kTbl[15] = {
        0.0084, 0.0333, 0.0749, 0.1331, 0.2079, 0.2994, 0.4075, 0.5322,
        0.6735, 0.8315, 1.1974, 1.8709, 3.3260, 20.7870, 187.0826
    };
    return (givei < 15U) ? kTbl[givei] : 9999.0;
}

WaasDegradationParams WaasIntegrity::decode_mt10(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    WaasDegradationParams d{};
    d.b_rrc        = get_bits(bits250, inv, 14, 10) * 0.002;
    d.c_ltc_lsb    = get_bits(bits250, inv, 24, 10) * 0.002;
    d.c_ltc_v1     = get_bits(bits250, inv, 34, 10) * 0.00005;
    d.i_ltc_v1     = static_cast<double>(get_bits(bits250, inv, 44, 9));
    d.c_ltc_v0     = get_bits(bits250, inv, 53, 10) * 0.002;
    d.tau_ltc      = static_cast<double>(get_bits(bits250, inv, 63, 9));
    d.c_geo_lsb    = get_bits(bits250, inv, 72, 10) * 0.0005;
    d.c_geo_v      = get_bits(bits250, inv, 82, 10) * 0.00005;
    d.i_geo        = static_cast<double>(get_bits(bits250, inv, 92, 9));
    d.c_er         = get_bits(bits250, inv, 101, 6) * 0.5;
    d.c_iono_step  = get_bits(bits250, inv, 107, 10) * 0.001;
    d.i_iono       = static_cast<double>(get_bits(bits250, inv, 117, 9));
    d.c_iono_ramp  = get_bits(bits250, inv, 126, 10) * 0.000005;
    d.rss_udre     = (get_bits(bits250, inv, 136, 1) != 0U);
    d.rss_iono     = (get_bits(bits250, inv, 137, 1) != 0U);
    d.c_covariance = get_bits(bits250, inv, 138, 10) * 0.1;
    d.t_rec        = rx_tow_sec;
    d.valid        = true;
    return d;
}

WaasIonoBandMask WaasIntegrity::decode_mt18(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    WaasIonoBandMask bm{};
    bm.num_bands = static_cast<uint8_t>(get_bits(bits250, inv, 14, 4));
    bm.band      = static_cast<uint8_t>(get_bits(bits250, inv, 18, 4));
    bm.iodi      = static_cast<uint8_t>(get_bits(bits250, inv, 22, 2));
    for (int i = 0; i < 201; ++i) {
        bm.mask[i] = static_cast<uint8_t>((bits250[24 + i] ^ inv) & 1U);
    }
    bm.t_rec = rx_tow_sec;
    bm.valid = (bm.band <= 10U);
    return bm;
}

WaasIonoBlock WaasIntegrity::decode_mt26(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    WaasIonoBlock blk{};
    blk.band  = static_cast<uint8_t>(get_bits(bits250, inv, 14, 4));
    blk.block = static_cast<uint8_t>(get_bits(bits250, inv, 18, 4));
    for (int k = 0; k < 15; ++k) {
        int b = 22 + k * 13;
        uint32_t d_raw = get_bits(bits250, inv, b, 9);
        uint8_t  g     = static_cast<uint8_t>(get_bits(bits250, inv, b + 9, 4));
        blk.delay_m[k] = (d_raw == 511U) ? -1.0 : (static_cast<double>(d_raw) * 0.125);
        blk.givei[k]   = (d_raw == 511U) ? 15U : g;
    }
    blk.iodi  = static_cast<uint8_t>(get_bits(bits250, inv, 217, 2));
    blk.t_rec = rx_tow_sec;
    blk.valid = true;
    return blk;
}

WaasServiceMsg WaasIntegrity::decode_mt27(const uint8_t* bits250, uint8_t inv, double rx_tow_sec) {
    WaasServiceMsg m{};
    m.iods               = static_cast<uint8_t>(get_bits(bits250, inv, 14, 3));
    m.num_msgs           = static_cast<uint8_t>(get_bits(bits250, inv, 17, 3) + 1U);
    m.msg_num            = static_cast<uint8_t>(get_bits(bits250, inv, 20, 3) + 1U);
    uint8_t nr           = static_cast<uint8_t>(get_bits(bits250, inv, 23, 3));
    m.num_regions        = (nr > 5U) ? 5U : nr;
    m.priority_code      = static_cast<uint8_t>(get_bits(bits250, inv, 26, 2));
    m.delta_udre_in_idx  = static_cast<uint8_t>(get_bits(bits250, inv, 28, 4));
    m.delta_udre_out_idx = static_cast<uint8_t>(get_bits(bits250, inv, 32, 4));
    for (uint8_t k = 0; k < m.num_regions; ++k) {
        int b = 36 + static_cast<int>(k) * 35;
        m.regions[k].lat1_deg = static_cast<int16_t>(get_signed(bits250, inv, b + 0, 8));
        m.regions[k].lon1_deg = static_cast<int16_t>(get_signed(bits250, inv, b + 8, 9));
        m.regions[k].lat2_deg = static_cast<int16_t>(get_signed(bits250, inv, b + 17, 8));
        m.regions[k].lon2_deg = static_cast<int16_t>(get_signed(bits250, inv, b + 25, 9));
        m.regions[k].shape    = static_cast<uint8_t>(get_bits(bits250, inv, b + 34, 1));
    }
    m.t_rec = rx_tow_sec;
    m.valid = true;
    return m;
}

int WaasIntegrity::decode_mt28_block(const uint8_t* bits250, uint8_t inv,
                                     int block_idx, double rx_tow_sec,
                                     WaasCovMatrix& out_cov) {
    if (block_idx < 0 || block_idx > 1) return 0;
    uint8_t iodp = static_cast<uint8_t>(get_bits(bits250, inv, 14, 2));
    int b = 16 + block_idx * 105;
    int slot = static_cast<int>(get_bits(bits250, inv, b, 6));
    if (slot < 1 || slot > 51) return 0;
    out_cov = WaasCovMatrix{};
    out_cov.valid     = true;
    out_cov.iodp      = iodp;
    out_cov.scale_exp = static_cast<uint8_t>(get_bits(bits250, inv, b + 6, 3));
    out_cov.e[0][0]   = static_cast<double>(get_bits(bits250, inv, b + 9, 9));
    out_cov.e[1][1]   = static_cast<double>(get_bits(bits250, inv, b + 18, 9));
    out_cov.e[2][2]   = static_cast<double>(get_bits(bits250, inv, b + 27, 9));
    out_cov.e[3][3]   = static_cast<double>(get_bits(bits250, inv, b + 36, 9));
    out_cov.e[0][1]   = static_cast<double>(get_signed(bits250, inv, b + 45, 10));
    out_cov.e[0][2]   = static_cast<double>(get_signed(bits250, inv, b + 55, 10));
    out_cov.e[0][3]   = static_cast<double>(get_signed(bits250, inv, b + 65, 10));
    out_cov.e[1][2]   = static_cast<double>(get_signed(bits250, inv, b + 75, 10));
    out_cov.e[1][3]   = static_cast<double>(get_signed(bits250, inv, b + 85, 10));
    out_cov.e[2][3]   = static_cast<double>(get_signed(bits250, inv, b + 95, 10));
    out_cov.t_rec     = rx_tow_sec;
    return slot;
}

double WaasIntegrity::compute_mt28_delta_udre(const WaasCovMatrix& cov,
                                              double los_x, double los_y, double los_z,
                                              double c_cov) {
    if (!cov.valid) return 1.0;
    const double scale = std::ldexp(1.0, static_cast<int>(cov.scale_exp) - 5);
    const double l[4]  = {los_x, los_y, los_z, 1.0};
    double norm_sq = 0.0;
    for (int r = 0; r < 4; ++r) {
        double vr = 0.0;
        for (int c = r; c < 4; ++c) vr += (cov.e[r][c] * scale) * l[c];
        norm_sq += vr * vr;
    }
    return std::sqrt(std::max(0.0, norm_sq)) + std::max(0.0, c_cov) * scale;
}

bool WaasIntegrity::point_in_region(const WaasServiceRegion& reg, double lat_deg, double lon_deg) {
    if (reg.shape == 1U) {
        double lat_lo = std::min(reg.lat1_deg, reg.lat2_deg);
        double lat_hi = std::max(reg.lat1_deg, reg.lat2_deg);
        if (lat_deg < lat_lo || lat_deg > lat_hi) return false;
        if (reg.lon1_deg <= reg.lon2_deg) return (lon_deg >= reg.lon1_deg && lon_deg <= reg.lon2_deg);
        if ((reg.lon1_deg - reg.lon2_deg) > 180) return (lon_deg >= reg.lon1_deg || lon_deg <= reg.lon2_deg);
        return (lon_deg >= reg.lon2_deg && lon_deg <= reg.lon1_deg);
    }
    double d1 = cross2d(lon_deg, lat_deg, reg.lon1_deg, reg.lat1_deg, reg.lon2_deg, reg.lat2_deg);
    double d2 = cross2d(lon_deg, lat_deg, reg.lon2_deg, reg.lat2_deg, reg.lon2_deg, reg.lat1_deg);
    double d3 = cross2d(lon_deg, lat_deg, reg.lon2_deg, reg.lat1_deg, reg.lon1_deg, reg.lat1_deg);
    return !((d1 < 0.0 || d2 < 0.0 || d3 < 0.0) && (d1 > 0.0 || d2 > 0.0 || d3 > 0.0));
}

double WaasIntegrity::resolve_mt27_delta_udre(const std::vector<WaasServiceMsg>& msgs,
                                              double lat_deg, double lon_deg,
                                              double rx_tow_sec, bool& has_active) {
    has_active = false;
    bool inside_any = false;
    int best_in_prio = -1, best_out_prio = -1;
    uint8_t best_in_idx = 0, best_out_idx = 0;
    for (const auto& m : msgs) {
        if (!m.valid) continue;
        double age = wrap_week(rx_tow_sec - m.t_rec);
        if (age < -2.0 || age > PA_MT27_TIMEOUT_S) continue;
        has_active = true;
        int prio = static_cast<int>(m.priority_code);
        if (prio > best_out_prio || (prio == best_out_prio && m.delta_udre_out_idx > best_out_idx)) {
            best_out_prio = prio;
            best_out_idx  = m.delta_udre_out_idx;
        }
        for (uint8_t k = 0; k < m.num_regions; ++k) {
            if (point_in_region(m.regions[k], lat_deg, lon_deg)) {
                inside_any = true;
                if (prio > best_in_prio || (prio == best_in_prio && m.delta_udre_in_idx > best_in_idx)) {
                    best_in_prio = prio;
                    best_in_idx  = m.delta_udre_in_idx;
                }
            }
        }
    }
    if (!has_active) return 1.0;
    return mt27_delta_udre_scale(inside_any ? best_in_idx : best_out_idx);
}

bool WaasIntegrity::ingest_integrity_msg(WaasGeoState& geo, uint8_t msg_type,
                                         const uint8_t* bits250, uint8_t inv,
                                         double rx_tow_sec) {
    if (msg_type == 10U) {
        geo.mt10 = decode_mt10(bits250, inv, rx_tow_sec);
        return true;
    }
    if (msg_type == 18U) {
        WaasIonoBandMask bm = decode_mt18(bits250, inv, rx_tow_sec);
        if (!bm.valid) return false;
        geo.mt18[bm.band] = bm;
        return true;
    }
    if (msg_type == 26U) {
        WaasIonoBlock blk = decode_mt26(bits250, inv, rx_tow_sec);
        geo.mt26[static_cast<uint16_t>((blk.band << 4) | blk.block)] = blk;
        return true;
    }
    if (msg_type == 27U) {
        WaasServiceMsg sm = decode_mt27(bits250, inv, rx_tow_sec);
        if (!geo.mt27.empty() && geo.mt27[0].iods != sm.iods) geo.mt27.clear();
        for (auto& existing : geo.mt27) {
            if (existing.msg_num == sm.msg_num) { existing = sm; return true; }
        }
        geo.mt27.push_back(sm);
        return true;
    }
    if (msg_type == 28U) {
        if (!geo.has_mask || get_bits(bits250, inv, 14, 2) != geo.iodp) return false;
        for (int b = 0; b < 2; ++b) {
            WaasCovMatrix cov{};
            int slot = decode_mt28_block(bits250, inv, b, rx_tow_sec, cov);
            if (slot >= 1 && slot <= 51) geo.mt28[slot] = cov;
        }
        return true;
    }
    return false;
}
