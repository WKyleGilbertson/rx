#include "WaasIntegrity.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double C_MPS   = 299792458.0;
constexpr double PI_VAL  = 3.14159265358979323846;
constexpr double DEG2RAD = PI_VAL / 180.0;
constexpr double RE_IONO = 6378136.3;
constexpr double HI_IONO = 350000.0;

int wrap_lon_int(int lon_deg) {
    while (lon_deg >= 180) lon_deg -= 360;
    while (lon_deg < -180) lon_deg += 360;
    return lon_deg;
}

int igp_index_in_band(int band, int lat_deg, int lon_deg) {
    lon_deg = wrap_lon_int(lon_deg);
    if (band >= 0 && band <= 8) {
        int lon_start = -180 + band * 40;
        if (lon_deg < lon_start || lon_deg > lon_start + 35) return -1;
        if ((lon_deg - lon_start) % 5 != 0) return -1;
        int idx = 0;
        for (int c = 0; c < 8; ++c) {
            int clon = lon_start + c * 5;
            bool has_s85    = (((clon + 140) % 90 + 90) % 90 == 0);
            bool has_mid_hi = ((c & 1) == 0);
            bool has_n85    = (((clon + 180) % 90 + 90) % 90 == 0);
            if (clon != lon_deg) {
                idx += 23 + (has_mid_hi ? 4 : 0) + (has_s85 ? 1 : 0) + (has_n85 ? 1 : 0);
                continue;
            }
            if (has_s85) {
                if (lat_deg == -85) return idx;
                idx++;
            }
            if (has_mid_hi) {
                if (lat_deg == -75) return idx;
                if (lat_deg == -65) return idx + 1;
                idx += 2;
            }
            if (lat_deg >= -55 && lat_deg <= 55 && (lat_deg + 55) % 5 == 0) {
                return idx + (lat_deg + 55) / 5;
            }
            idx += 23;
            if (has_mid_hi) {
                if (lat_deg == 65) return idx;
                if (lat_deg == 75) return idx + 1;
                idx += 2;
            }
            if (has_n85 && lat_deg == 85) return idx;
            return -1;
        }
        return -1;
    }
    if (band == 9) {
        if (lat_deg == 60 && (lon_deg + 180) % 5 == 0)  return (lon_deg + 180) / 5;
        if (lat_deg == 65 && (lon_deg + 180) % 10 == 0) return 72  + (lon_deg + 180) / 10;
        if (lat_deg == 70 && (lon_deg + 180) % 10 == 0) return 108 + (lon_deg + 180) / 10;
        if (lat_deg == 75 && (lon_deg + 180) % 10 == 0) return 144 + (lon_deg + 180) / 10;
        if (lat_deg == 85 && (lon_deg + 180) % 30 == 0) return 180 + (lon_deg + 180) / 30;
        return -1;
    }
    if (band == 10) {
        if (lat_deg == -60 && (lon_deg + 180) % 5 == 0)  return (lon_deg + 180) / 5;
        if (lat_deg == -65 && (lon_deg + 180) % 10 == 0) return 72  + (lon_deg + 180) / 10;
        if (lat_deg == -70 && (lon_deg + 180) % 10 == 0) return 108 + (lon_deg + 180) / 10;
        if (lat_deg == -75 && (lon_deg + 180) % 10 == 0) return 144 + (lon_deg + 180) / 10;
        if (lat_deg == -85 && lon_deg >= -170 && lon_deg <= 160 && (lon_deg + 170) % 30 == 0) {
            return 180 + (lon_deg + 170) / 30;
        }
        return -1;
    }
    return -1;
}

struct IgpSample {
    bool    in_mask    = false;
    bool    monitored  = false;
    bool    do_not_use = false;
    double  delay_m    = 0.0;
    uint8_t givei      = 15;
    double  age_s      = 0.0;
};

IgpSample lookup_igp(const WaasGeoState& geo, int lat_deg, int lon_deg, double rx_tow_sec) {
    IgpSample out{};
    lon_deg = wrap_lon_int(lon_deg);
    int cand_bands[2] = {(lon_deg + 180) / 40, -1};
    if (cand_bands[0] < 0) cand_bands[0] = 0;
    if (cand_bands[0] > 8) cand_bands[0] = 8;
    if (lat_deg >= 60) cand_bands[1] = 9;
    else if (lat_deg <= -60) cand_bands[1] = 10;

    for (int ci = 0; ci < 2; ++ci) {
        int b = cand_bands[ci];
        if (b < 0 || b > 10) continue;
        const WaasIonoBandMask& bm = geo.mt18[b];
        if (!bm.valid) continue;
        double dt_m18 = WaasIntegrity::wrap_week(rx_tow_sec - bm.t_rec);
        if (dt_m18 < -2.0 || dt_m18 > WaasIntegrity::PA_MT18_TIMEOUT_S) continue;

        int bit_idx = igp_index_in_band(b, lat_deg, lon_deg);
        if (bit_idx < 0 || bit_idx >= 201 || bm.mask[bit_idx] == 0U) continue;

        out.in_mask = true;
        int ones = 0;
        for (int i = 0; i < bit_idx; ++i) ones += (bm.mask[i] != 0U) ? 1 : 0;
        int blk_id = ones / 15;
        int slot_k = ones % 15;
        auto it = geo.mt26.find(static_cast<uint16_t>((b << 4) | blk_id));
        if (it == geo.mt26.end() || !it->second.valid || it->second.iodi != bm.iodi) continue;
        const WaasIonoBlock& blk = it->second;
        double dt_i = WaasIntegrity::wrap_week(rx_tow_sec - blk.t_rec);
        if (dt_i < -2.0 || dt_i > WaasIntegrity::PA_MT26_TIMEOUT_S) continue;

        if (blk.delay_m[slot_k] < 0.0) {
            out.do_not_use = true;
            out.monitored  = false;
            return out;
        }
        if (blk.givei[slot_k] < 15U) {
            out.monitored = true;
            out.delay_m   = blk.delay_m[slot_k];
            out.givei     = blk.givei[slot_k];
            out.age_s     = std::max(0.0, dt_i);
            return out;
        }
    }
    return out;
}

bool eval_igp_cell(const WaasGeoState& geo, double rx_tow_sec,
                   double ipp_lat, double ipp_lon,
                   int lat1, int lat2, int lon1, int lon2,
                   double& out_vert_delay_m, double& out_uive_var_m2, double& out_age_s,
                   bool& cell_selected) {
    cell_selected = false;
    double dlat = static_cast<double>(lat2 - lat1);
    double dlon = static_cast<double>(lon2 - lon1);
    if (dlat <= 0.0 || dlon <= 0.0) return false;

    double lon_rel = ipp_lon - static_cast<double>(lon1);
    while (lon_rel < -180.0) lon_rel += 360.0;
    while (lon_rel >= 180.0) lon_rel -= 360.0;
    double x_pp = std::clamp(lon_rel / dlon, 0.0, 1.0);
    double y_pp = std::clamp((ipp_lat - static_cast<double>(lat1)) / dlat, 0.0, 1.0);

    // DO-229E Fig. A-19/A-20 corner numbering: v1=SE, v2=NE, v3=NW, v4=SW
    IgpSample c[4] = {
        lookup_igp(geo, lat1, lon2, rx_tow_sec),
        lookup_igp(geo, lat2, lon2, rx_tow_sec),
        lookup_igp(geo, lat2, lon1, rx_tow_sec),
        lookup_igp(geo, lat1, lon1, rx_tow_sec)
    };

    int n_mask = 0;
    for (int k = 0; k < 4; ++k) n_mask += c[k].in_mask ? 1 : 0;
    if (n_mask < 3) return false;

    auto tri_contains = [&](int miss) -> bool {
        if (miss == 3) return (x_pp + y_pp >= 1.0 - 1e-9);
        if (miss == 0) return (y_pp >= x_pp - 1e-9);
        if (miss == 1) return (x_pp + y_pp <= 1.0 + 1e-9);
        return (x_pp >= y_pp - 1e-9);
    };

    if (n_mask == 3) {
        int miss_mask = -1;
        for (int k = 0; k < 4; ++k) if (!c[k].in_mask) miss_mask = k;
        if (!tri_contains(miss_mask)) return false;
    }

    cell_selected = true;
    for (int k = 0; k < 4; ++k) {
        if (c[k].in_mask && c[k].do_not_use) return false;
    }

    int n_mon = 0;
    int miss_mon = -1;
    for (int k = 0; k < 4; ++k) {
        if (c[k].in_mask && c[k].monitored) n_mon++;
        else miss_mon = k;
    }
    if (n_mon < 3) return false;

    double w[4] = {0.0, 0.0, 0.0, 0.0};
    if (n_mon == 4) {
        w[0] = x_pp * (1.0 - y_pp);
        w[1] = x_pp * y_pp;
        w[2] = (1.0 - x_pp) * y_pp;
        w[3] = (1.0 - x_pp) * (1.0 - y_pp);
    } else {
        if (!tri_contains(miss_mon)) return false;
        if (miss_mon == 3) {
            w[0] = 1.0 - y_pp; w[1] = x_pp + y_pp - 1.0; w[2] = 1.0 - x_pp;
        } else if (miss_mon == 0) {
            w[1] = x_pp; w[2] = y_pp - x_pp; w[3] = 1.0 - y_pp;
        } else if (miss_mon == 1) {
            w[0] = x_pp; w[2] = y_pp; w[3] = 1.0 - x_pp - y_pp;
        } else {
            w[0] = x_pp - y_pp; w[1] = y_pp; w[3] = 1.0 - x_pp;
        }
    }

    double v_delay = 0.0, uive_var = 0.0, max_age = 0.0;
    const WaasDegradationParams& deg = geo.mt10;
    for (int k = 0; k < 4; ++k) {
        if (w[k] <= 0.0) continue;
        double gv    = WaasIntegrity::givei_to_var_m2(c[k].givei);
        double dt_k  = c[k].age_s;
        double eps_i = deg.c_iono_ramp * dt_k +
                       ((deg.i_iono > 0.0) ? (deg.c_iono_step * std::floor(dt_k / deg.i_iono)) : 0.0);
        double igp_v = deg.rss_iono ? (gv + eps_i * eps_i)
                                    : std::pow(std::sqrt(std::max(0.0, gv)) + eps_i, 2.0);
        v_delay  += w[k] * c[k].delay_m;
        uive_var += w[k] * igp_v;
        if (dt_k > max_age) max_age = dt_k;
    }
    out_vert_delay_m = v_delay;
    out_uive_var_m2  = uive_var;
    out_age_s        = max_age;
    return true;
}

double wrap_day(double dt) {
    if (dt >  43200.0) dt -= 86400.0;
    if (dt < -43200.0) dt += 86400.0;
    return dt;
}

bool solve_4x4_local(const double A[4][4], const double b[4], double x[4]) {
    double M[4][5];
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) M[r][c] = A[r][c];
        M[r][4] = b[r];
    }
    for (int k = 0; k < 4; ++k) {
        int piv = k;
        double best = std::fabs(M[k][k]);
        for (int r = k + 1; r < 4; ++r) {
            if (std::fabs(M[r][k]) > best) { best = std::fabs(M[r][k]); piv = r; }
        }
        if (best < 1e-12) return false;
        if (piv != k) {
            for (int c = k; c <= 4; ++c) std::swap(M[k][c], M[piv][c]);
        }
        for (int r = k + 1; r < 4; ++r) {
            double f = M[r][k] / M[k][k];
            for (int c = k; c <= 4; ++c) M[r][c] -= f * M[k][c];
        }
    }
    for (int r = 3; r >= 0; --r) {
        double s = M[r][4];
        for (int c = r + 1; c < 4; ++c) s -= M[r][c] * x[c];
        x[r] = s / M[r][r];
    }
    return true;
}
} // namespace

double WaasIntegrity::compute_sigma_flt_var(double udre_var_m2, double delta_udre,
                                            const WaasDegradationParams& deg,
                                            uint8_t ai, uint8_t iodf, double t_lat_s,
                                            double dt_fc_s, double dt_rrc_s,
                                            uint8_t vel_code, double dt_ltc_rec_s,
                                            double t_tod_s, double t0_tod_s) {
    double dt_fc  = std::max(0.0, dt_fc_s);
    double a_i    = ai_to_accel_mps2(ai);
    double eps_fc = (ai > 0U) ? (0.5 * a_i * (dt_fc + t_lat_s) * (dt_fc + t_lat_s)) : 0.0;
    double eps_rrc = 0.0;
    if (ai > 0U && iodf != 3U && dt_rrc_s > 0.0) {
        eps_rrc = (0.25 * a_i * dt_rrc_s + deg.b_rrc / dt_rrc_s) * dt_fc;
    }
    double eps_ltc = 0.0;
    if (vel_code == 1U) {
        double dt0  = wrap_day(t_tod_s - t0_tod_s);
        double over = std::max({0.0, -dt0, dt0 - deg.i_ltc_v1});
        eps_ltc = deg.c_ltc_lsb + deg.c_ltc_v1 * over;
    } else if (deg.tau_ltc > 0.0) {
        eps_ltc = deg.c_ltc_v0 * std::floor(std::max(0.0, dt_ltc_rec_s) / deg.tau_ltc);
    }
    double s_udre = std::sqrt(std::max(0.0, udre_var_m2)) * std::max(0.0, delta_udre);
    if (deg.rss_udre) {
        return s_udre * s_udre + eps_fc * eps_fc + eps_rrc * eps_rrc + eps_ltc * eps_ltc;
    }
    double s_tot = s_udre + eps_fc + eps_rrc + eps_ltc;
    return s_tot * s_tot;
}

double WaasIntegrity::compute_sigma_uire_var(double uive_var_m2, double el_deg,
                                             const WaasDegradationParams& deg,
                                             double dt_iono_s) {
    double el_rad  = std::max(el_deg, 5.0) * DEG2RAD;
    double sin_zp  = 0.9479801 * std::cos(el_rad);
    double f_pp_sq = 1.0 / std::max(0.1, 1.0 - sin_zp * sin_zp);
    double dt      = std::max(0.0, dt_iono_s);
    double eps_iono = deg.c_iono_ramp * dt +
                      ((deg.i_iono > 0.0) ? (deg.c_iono_step * std::floor(dt / deg.i_iono)) : 0.0);
    if (deg.rss_iono) return f_pp_sq * (uive_var_m2 + eps_iono * eps_iono);
    double s_uive = std::sqrt(std::max(0.0, uive_var_m2)) + eps_iono;
    return f_pp_sq * s_uive * s_uive;
}

void WaasIntegrity::compute_ipp(double rx_lat_deg, double rx_lon_deg,
                                double az_deg, double el_deg,
                                double& ipp_lat_deg, double& ipp_lon_deg) {
    double phi_u  = rx_lat_deg * DEG2RAD;
    double lam_u  = rx_lon_deg * DEG2RAD;
    double az_r   = az_deg * DEG2RAD;
    double el_r   = std::max(el_deg, 5.0) * DEG2RAD;
    double ratio  = RE_IONO / (RE_IONO + HI_IONO);
    double psi_pp = (0.5 * PI_VAL) - el_r - std::asin(std::clamp(ratio * std::cos(el_r), -1.0, 1.0));
    double sp_pp  = std::clamp(std::sin(phi_u) * std::cos(psi_pp) +
                               std::cos(phi_u) * std::sin(psi_pp) * std::cos(az_r), -1.0, 1.0);
    double phi_pp = std::asin(sp_pp);
    double cp_pp  = std::max(1e-9, std::cos(phi_pp));
    double dlam   = std::asin(std::clamp(std::sin(psi_pp) * std::sin(az_r) / cp_pp, -1.0, 1.0));

    bool polar_flip = false;
    if (rx_lat_deg > 70.0 && std::tan(psi_pp) * std::cos(az_r) > std::tan(0.5 * PI_VAL - phi_u)) {
        polar_flip = true;
    } else if (rx_lat_deg < -70.0 && std::tan(psi_pp) * std::cos(az_r + PI_VAL) > std::tan(0.5 * PI_VAL + phi_u)) {
        polar_flip = true;
    }
    double lam_pp = polar_flip ? (lam_u + PI_VAL - dlam) : (lam_u + dlam);
    ipp_lat_deg = phi_pp / DEG2RAD;
    ipp_lon_deg = lam_pp / DEG2RAD;
    while (ipp_lon_deg >= 180.0) ipp_lon_deg -= 360.0;
    while (ipp_lon_deg < -180.0) ipp_lon_deg += 360.0;
}

bool WaasIntegrity::interpolate_iono_ipp(const WaasGeoState& geo, double rx_tow_sec,
                                         double rx_lat_deg, double rx_lon_deg,
                                         double az_deg, double el_deg,
                                         double& out_vert_delay_m, double& out_uive_var_m2,
                                         double& out_age_s) {
    double ipp_lat = 0.0, ipp_lon = 0.0;
    compute_ipp(rx_lat_deg, rx_lon_deg, az_deg, el_deg, ipp_lat, ipp_lon);
    if (std::fabs(ipp_lat) > 75.0) return false;

    struct Cell { int lat1, lat2, lon1, lon2; };
    Cell cells[4];
    int n_cells = 0;

    int lat5  = static_cast<int>(std::floor(ipp_lat / 5.0)) * 5;
    int lon5  = static_cast<int>(std::floor(ipp_lon / 5.0)) * 5;
    int lon10 = static_cast<int>(std::floor(ipp_lon / 10.0)) * 10;

    if (std::fabs(ipp_lat) < 60.0) {
        cells[n_cells++] = {lat5, lat5 + 5, lon5, lon5 + 5};
        int lat10 = static_cast<int>(std::floor(ipp_lat / 10.0)) * 10;
        cells[n_cells++] = {lat10, lat10 + 10, lon10, lon10 + 10};
        int lat10_odd = static_cast<int>(std::floor((ipp_lat - 5.0) / 10.0)) * 10 + 5;
        cells[n_cells++] = {lat10_odd, lat10_odd + 10, lon10, lon10 + 10};
    } else {
        cells[n_cells++] = {lat5, lat5 + 5, lon10, lon10 + 10};
        int lat10_odd = static_cast<int>(std::floor((ipp_lat - 5.0) / 10.0)) * 10 + 5;
        cells[n_cells++] = {lat10_odd, lat10_odd + 10, lon10, lon10 + 10};
    }

    for (int i = 0; i < n_cells; ++i) {
        bool selected = false;
        if (eval_igp_cell(geo, rx_tow_sec, ipp_lat, ipp_lon,
                          cells[i].lat1, cells[i].lat2, cells[i].lon1, cells[i].lon2,
                          out_vert_delay_m, out_uive_var_m2, out_age_s, selected)) {
            return true;
        }
        if (selected) return false;
    }
    return false;
}

bool WaasIntegrity::evaluate_geo_beta2(const WaasGeoState& geo, uint8_t prn, int iode,
                                       double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                       double az_deg, double el_deg, WaasBeta2Eval& out) {
    out = WaasBeta2Eval{};
    if (!geo.has_mask || !geo.mt10.valid) return false;
    if (geo.mt0_tow > 0.0 && std::fabs(wrap_week(rx_tow_sec - geo.mt0_tow)) < 60.0) return false;
    double dt_mt10 = wrap_week(rx_tow_sec - geo.mt10.t_rec);
    if (dt_mt10 < -2.0 || dt_mt10 > PA_MT10_TIMEOUT_S) return false;

    int slot = 0;
    for (int s = 1; s <= 51; ++s) { if (geo.slot_to_prn[s] == prn) { slot = s; break; } }
    if (slot == 0) return false;

    const WaasFastCorr& fc = geo.fast[slot];
    if (!fc.valid || fc.udrei >= 14U || fc.t_of <= 0.0) return false;
    double dt_mt7  = (geo.mt7_tow > 0.0) ? wrap_week(rx_tow_sec - geo.mt7_tow) : 1e9;
    bool   has_mt7 = (dt_mt7 >= -2.0 && dt_mt7 <= PA_MT7_TIMEOUT_S);
    uint8_t ai_eff = has_mt7 ? fc.ai : 15U;
    double dt_fc   = wrap_week(rx_tow_sec - fc.t_of);
    if (dt_fc < -2.0 || dt_fc > fast_corr_timeout_s(ai_eff, fc.iodf, has_mt7, true)) return false;

    auto it = geo.ltc.find(prn);
    if (it == geo.ltc.end() || !it->second.valid) return false;
    const WaasLongTermCorr& ltc = it->second;
    double ltc_age = wrap_week(rx_tow_sec - ltc.t_rec);
    bool   iode_ok = (iode < 0) || (ltc.iode == static_cast<uint8_t>(iode));
    if (!iode_ok || ltc_age < -2.0 || ltc_age > PA_LTC_TIMEOUT_S) return false;

    // DO-229E §A.4.4.16 Eq. A-48: 4-D user-to-satellite LOS unit vector in WGS-84 ECEF
    double az_r  = az_deg * DEG2RAD, el_r = el_deg * DEG2RAD;
    double los_e = std::cos(el_r) * std::sin(az_r);
    double los_n = std::cos(el_r) * std::cos(az_r);
    double los_u = std::sin(el_r);
    double phi_u = rx_lat_deg * DEG2RAD, lam_u = rx_lon_deg * DEG2RAD;
    double sp = std::sin(phi_u), cp = std::cos(phi_u), sl = std::sin(lam_u), cl = std::cos(lam_u);
    double los_x = -sl * los_e - sp * cl * los_n + cp * cl * los_u;
    double los_y =  cl * los_e - sp * sl * los_n + cp * sl * los_u;
    double los_z =               cp      * los_n + sp      * los_u;

    const WaasCovMatrix& cov = geo.mt28[slot];
    double dt_cov = cov.valid ? wrap_week(rx_tow_sec - cov.t_rec) : 1e9;
    bool   cov_ok = (cov.valid && cov.iodp == geo.iodp && dt_cov >= -2.0 && dt_cov <= PA_MT28_TIMEOUT_S);
    bool   has_mt27 = false;
    double reg_dudre = resolve_mt27_delta_udre(geo.mt27, rx_lat_deg, rx_lon_deg, rx_tow_sec, has_mt27);
    if (!cov_ok && !has_mt27) return false;
    double delta_udre = cov_ok
        ? compute_mt28_delta_udre(cov, los_x, los_y, los_z, geo.mt10.c_covariance)
        : reg_dudre;

    // DO-229E §A.4.4.10: IPP-based MT 18 / MT 26 bilinear (or 3-point) ionospheric interpolation
    double vert_iono_m = 0.0, uive_var = 0.0, dt_iono_sel = 0.0;
    if (!interpolate_iono_ipp(geo, rx_tow_sec, rx_lat_deg, rx_lon_deg,
                              az_deg, el_deg, vert_iono_m, uive_var, dt_iono_sel)) {
        return false;
    }

    double tod = std::fmod(rx_tow_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double dt_lt = (ltc.vel_code == 1U) ? wrap_day(tod - ltc.t0_tod) : 0.0;
    out.dx_m = ltc.dx_m + ltc.dvx_mps * dt_lt;
    out.dy_m = ltc.dy_m + ltc.dvy_mps * dt_lt;
    out.dz_m = ltc.dz_m + ltc.dvz_mps * dt_lt;
    out.pr_corr_m = fc.prc_m + fc.rrc_mps * std::max(0.0, dt_fc) +
                    (ltc.daf0_s + ltc.daf1_sps * dt_lt) * C_MPS;
    double sin_zp = 0.9479801 * std::cos(std::max(el_deg, 5.0) * DEG2RAD);
    double f_pp   = 1.0 / std::sqrt(std::max(0.1, 1.0 - sin_zp * sin_zp));
    out.iono_delay_m = vert_iono_m * f_pp;
    out.delta_udre   = delta_udre;
    out.sigma_flt_var_m2 = compute_sigma_flt_var(
        udrei_to_var_m2(fc.udrei), delta_udre, geo.mt10, ai_eff, fc.iodf,
        has_mt7 ? static_cast<double>(geo.t_lat) : 0.0,
        dt_fc, fc.dt_rrc, ltc.vel_code, ltc_age, tod, ltc.t0_tod);
    out.sigma_uire_var_m2 = compute_sigma_uire_var(uive_var, el_deg, geo.mt10, 0.0);
    out.valid = true;
    return true;
}

bool WaasIntegrity::evaluate_sbas_beta2(const WaasGeoState& geo, uint8_t prn,
                                        uint32_t mt9_toa, uint8_t mt9_ura,
                                        double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                        double az_deg, double el_deg, WaasBeta2Eval& out) {
    out = WaasBeta2Eval{};
    if (prn < 120U || prn > 158U || mt9_ura >= 15U) return false;
    if (!geo.has_mask || !geo.mt10.valid) return false;
    if (geo.mt0_tow > 0.0 && std::fabs(wrap_week(rx_tow_sec - geo.mt0_tow)) < 60.0) return false;
    double dt_mt10 = wrap_week(rx_tow_sec - geo.mt10.t_rec);
    if (dt_mt10 < -2.0 || dt_mt10 > PA_MT10_TIMEOUT_S) return false;

    double tod = std::fmod(rx_tow_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double dt_geo = wrap_day(tod - static_cast<double>(mt9_toa));
    if (std::fabs(dt_geo) > PA_MT9_TIMEOUT_S) return false;

    int slot = 0;
    for (int s = 1; s <= 51; ++s) { if (geo.slot_to_prn[s] == prn) { slot = s; break; } }
    if (slot == 0) return false;

    const WaasFastCorr& fc = geo.fast[slot];
    if (!fc.valid || fc.udrei >= 14U || fc.t_of <= 0.0) return false;
    double dt_mt7  = (geo.mt7_tow > 0.0) ? wrap_week(rx_tow_sec - geo.mt7_tow) : 1e9;
    bool   has_mt7 = (dt_mt7 >= -2.0 && dt_mt7 <= PA_MT7_TIMEOUT_S);
    uint8_t ai_eff = has_mt7 ? fc.ai : 15U;
    double dt_fc   = wrap_week(rx_tow_sec - fc.t_of);
    if (dt_fc < -2.0 || dt_fc > fast_corr_timeout_s(ai_eff, fc.iodf, has_mt7, true)) return false;

    double az_r  = az_deg * DEG2RAD, el_r = el_deg * DEG2RAD;
    double los_e = std::cos(el_r) * std::sin(az_r);
    double los_n = std::cos(el_r) * std::cos(az_r);
    double los_u = std::sin(el_r);
    double phi_u = rx_lat_deg * DEG2RAD, lam_u = rx_lon_deg * DEG2RAD;
    double sp = std::sin(phi_u), cp = std::cos(phi_u), sl = std::sin(lam_u), cl = std::cos(lam_u);
    double los_x = -sl * los_e - sp * cl * los_n + cp * cl * los_u;
    double los_y =  cl * los_e - sp * sl * los_n + cp * sl * los_u;
    double los_z =               cp      * los_n + sp      * los_u;

    const WaasCovMatrix& cov = geo.mt28[slot];
    double dt_cov = cov.valid ? wrap_week(rx_tow_sec - cov.t_rec) : 1e9;
    bool   cov_ok = (cov.valid && cov.iodp == geo.iodp && dt_cov >= -2.0 && dt_cov <= PA_MT28_TIMEOUT_S);
    bool   has_mt27 = false;
    double reg_dudre = resolve_mt27_delta_udre(geo.mt27, rx_lat_deg, rx_lon_deg, rx_tow_sec, has_mt27);
    if (!cov_ok && !has_mt27) return false;
    double delta_udre = cov_ok
        ? compute_mt28_delta_udre(cov, los_x, los_y, los_z, geo.mt10.c_covariance)
        : reg_dudre;

    double vert_iono_m = 0.0, uive_var = 0.0, dt_iono_sel = 0.0;
    if (!interpolate_iono_ipp(geo, rx_tow_sec, rx_lat_deg, rx_lon_deg,
                              az_deg, el_deg, vert_iono_m, uive_var, dt_iono_sel)) {
        return false;
    }

    out.pr_corr_m = fc.prc_m + fc.rrc_mps * std::max(0.0, dt_fc);
    double sin_zp = 0.9479801 * std::cos(std::max(el_deg, 5.0) * DEG2RAD);
    double f_pp   = 1.0 / std::sqrt(std::max(0.1, 1.0 - sin_zp * sin_zp));
    out.iono_delay_m = vert_iono_m * f_pp;
    out.delta_udre   = delta_udre;

    double dt_fc_p = std::max(0.0, dt_fc);
    double t_lat_s = has_mt7 ? static_cast<double>(geo.t_lat) : 0.0;
    double a_i     = ai_to_accel_mps2(ai_eff);
    double eps_fc  = (ai_eff > 0U) ? (0.5 * a_i * (dt_fc_p + t_lat_s) * (dt_fc_p + t_lat_s)) : 0.0;
    double eps_rrc = 0.0;
    if (ai_eff > 0U && fc.iodf != 3U && fc.dt_rrc > 0.0) {
        eps_rrc = (0.25 * a_i * fc.dt_rrc + geo.mt10.b_rrc / fc.dt_rrc) * dt_fc_p;
    }
    double over_geo = std::max({0.0, -dt_geo, dt_geo - geo.mt10.i_geo});
    double eps_geo  = geo.mt10.c_geo_lsb + geo.mt10.c_geo_v * over_geo;
    double s_udre   = std::sqrt(std::max(0.0, udrei_to_var_m2(fc.udrei))) * std::max(0.0, delta_udre);
    if (geo.mt10.rss_udre) {
        out.sigma_flt_var_m2 = s_udre * s_udre + eps_fc * eps_fc + eps_rrc * eps_rrc + eps_geo * eps_geo;
    } else {
        double s_tot = s_udre + eps_fc + eps_rrc + eps_geo;
        out.sigma_flt_var_m2 = s_tot * s_tot;
    }
    out.sigma_uire_var_m2 = compute_sigma_uire_var(uive_var, el_deg, geo.mt10, 0.0);
    out.valid = true;
    return true;
}

WaasProtectionLevels WaasIntegrity::evaluate_alert_limits(
    double hpl_sbas_m, double vpl_sbas_m,
    bool beta2_data_active, bool beta1_data_active, bool beta3_requested) {
    WaasProtectionLevels pl{};
    if (!beta2_data_active && !beta1_data_active) return pl;
    pl.hpl_sbas_m = hpl_sbas_m;
    pl.vpl_sbas_m = vpl_sbas_m;
    pl.valid = std::isfinite(hpl_sbas_m) && std::isfinite(vpl_sbas_m) &&
               (hpl_sbas_m > 0.0) && (vpl_sbas_m > 0.0);
    if (!pl.valid) return pl;

    pl.hpl_sbas_valid = (hpl_sbas_m <= HAL_BETA2_M);
    if (!pl.hpl_sbas_valid) {
        pl.phase_of_flight = PHASE_ENROUTE;
        return pl;
    }
    if (beta2_data_active && beta3_requested &&
        hpl_sbas_m <= HAL_BETA3_M && vpl_sbas_m <= VAL_BETA3_M) {
        pl.vpl_sbas_valid  = true;
        pl.beta2_valid     = true;
        pl.beta3_valid     = true;
        pl.phase_of_flight = PHASE_LPV;
    } else if (beta2_data_active && vpl_sbas_m <= VAL_BETA2_M) {
        pl.vpl_sbas_valid  = true;
        pl.beta2_valid     = true;
        pl.phase_of_flight = PHASE_LNAV_VNAV;
    } else {
        pl.phase_of_flight = PHASE_LNAV;
    }
    return pl;
}

WaasProtectionLevels WaasIntegrity::compute_protection_levels(
    const std::vector<double>& sv_x, const std::vector<double>& sv_y,
    const std::vector<double>& sv_z, const std::vector<double>& sigma_m,
    double rx_x, double rx_y, double rx_z, double lat_deg, double lon_deg,
    bool beta2_data_active, bool beta1_data_active, bool beta3_requested) {
    WaasProtectionLevels pl{};
    const size_t N = sv_x.size();
    if ((!beta2_data_active && !beta1_data_active) || N < 4 || sigma_m.size() != N) return pl;

    double phi = lat_deg * DEG2RAD, lam = lon_deg * DEG2RAD;
    double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    double gtwg[4][4] = {{0}};
    for (size_t i = 0; i < N; ++i) {
        double dx = sv_x[i] - rx_x, dy = sv_y[i] - rx_y, dz = sv_z[i] - rx_z;
        double r  = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (r < 1.0) continue;
        double e = (-sl * dx + cl * dy) / r;
        double n = (-sp * cl * dx - sp * sl * dy + cp * dz) / r;
        double u = ( cp * cl * dx + cp * sl * dy + sp * dz) / r;
        double g[4] = {-e, -n, -u, 1.0};
        double w    = 1.0 / std::max(1e-4, sigma_m[i] * sigma_m[i]);
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col)
                gtwg[row][col] += w * g[row] * g[col];
    }
    double cov[4][4] = {{0}};
    for (int col = 0; col < 4; ++col) {
        double rhs[4] = {0, 0, 0, 0}, sol[4] = {0, 0, 0, 0};
        rhs[col] = 1.0;
        if (!solve_4x4_local(gtwg, rhs, sol)) return pl;
        for (int row = 0; row < 4; ++row) cov[row][col] = sol[row];
    }
    double d_e2 = cov[0][0], d_n2 = cov[1][1], d_en = cov[0][1], d_u2 = cov[2][2];
    if (d_e2 <= 0.0 || d_n2 <= 0.0 || d_u2 <= 0.0) return pl;

    double h_sum  = 0.5 * (d_e2 + d_n2);
    double h_diff = 0.5 * (d_e2 - d_n2);
    double d_maj  = std::sqrt(h_sum + std::sqrt(h_diff * h_diff + d_en * d_en));
    return evaluate_alert_limits(KH_PA * d_maj, KV_PA * std::sqrt(d_u2),
                                 beta2_data_active, beta1_data_active, beta3_requested);
}
