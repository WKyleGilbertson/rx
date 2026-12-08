#include "WaasIntegrity.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double C_MPS   = 299792458.0;
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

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

    double az_r  = az_deg * DEG2RAD, el_r = el_deg * DEG2RAD;
    double los_e = std::cos(el_r) * std::sin(az_r);
    double los_n = std::cos(el_r) * std::cos(az_r);
    double los_u = std::sin(el_r);

    const WaasCovMatrix& cov = geo.mt28[slot];
    double dt_cov = cov.valid ? wrap_week(rx_tow_sec - cov.t_rec) : 1e9;
    bool   cov_ok = (cov.valid && cov.iodp == geo.iodp && dt_cov >= -2.0 && dt_cov <= PA_MT28_TIMEOUT_S);
    bool   has_mt27 = false;
    double reg_dudre = resolve_mt27_delta_udre(geo.mt27, rx_lat_deg, rx_lon_deg, rx_tow_sec, has_mt27);
    if (!cov_ok && !has_mt27) return false;
    double delta_udre = cov_ok ? compute_mt28_delta_udre(cov, los_e, los_n, los_u, 0.0) : reg_dudre;

    bool   has_iono = false;
    double uive_var = 0.0, dt_iono_sel = 0.0;
    for (const auto& kv : geo.mt26) {
        const WaasIonoBlock& blk = kv.second;
        if (!blk.valid) continue;
        double dt_i = wrap_week(rx_tow_sec - blk.t_rec);
        if (dt_i < -2.0 || dt_i > PA_MT26_TIMEOUT_S) continue;
        for (int k = 0; k < 15; ++k) {
            if (blk.givei[k] < 15U && blk.delay_m[k] >= 0.0) {
                double v = givei_to_var_m2(blk.givei[k]);
                if (!has_iono || v > uive_var) { uive_var = v; dt_iono_sel = dt_i; has_iono = true; }
            }
        }
    }
    if (!has_iono) return false;

    double tod = std::fmod(rx_tow_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double dt_lt = (ltc.vel_code == 1U) ? wrap_day(tod - ltc.t0_tod) : 0.0;
    out.dx_m = ltc.dx_m + ltc.dvx_mps * dt_lt;
    out.dy_m = ltc.dy_m + ltc.dvy_mps * dt_lt;
    out.dz_m = ltc.dz_m + ltc.dvz_mps * dt_lt;
    out.pr_corr_m = fc.prc_m + fc.rrc_mps * std::max(0.0, dt_fc) +
                    (ltc.daf0_s + ltc.daf1_sps * dt_lt) * C_MPS;
    out.delta_udre = delta_udre;
    out.sigma_flt_var_m2 = compute_sigma_flt_var(
        udrei_to_var_m2(fc.udrei), delta_udre, geo.mt10, ai_eff, fc.iodf,
        has_mt7 ? static_cast<double>(geo.t_lat) : 0.0,
        dt_fc, fc.dt_rrc, ltc.vel_code, ltc_age, tod, ltc.t0_tod);
    out.sigma_uire_var_m2 = compute_sigma_uire_var(uive_var, el_deg, geo.mt10, dt_iono_sel);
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
