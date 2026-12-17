#include "waas_protection_c.h"
#include "ephemeris_math_c.h"
#include <math.h>
#include <string.h>

#define L1IF_PI_VAL  3.14159265358979323846
#define L1IF_DEG2RAD (L1IF_PI_VAL / 180.0)

double l1if_c_waas_compute_sigma_flt_var(double udre_var_m2, double delta_udre, const l1if_c_waas_deg_t *deg,
                                         uint8_t ai, uint8_t iodf, double t_lat_s, double dt_fc_s, double dt_rrc_s,
                                         uint8_t vel_code, double dt_ltc_rec_s, double t_tod_s, double t0_tod_s) {
    if (!deg) return 0.0;
    double dt_fc  = (dt_fc_s > 0.0) ? dt_fc_s : 0.0;
    double a_i    = l1if_c_waas_ai_to_accel_mps2(ai);
    double eps_fc = (ai > 0U) ? (0.5 * a_i * (dt_fc + t_lat_s) * (dt_fc + t_lat_s)) : 0.0;
    double eps_rrc = (ai > 0U && iodf != 3U && dt_rrc_s > 0.0)
                     ? ((0.25 * a_i * dt_rrc_s + deg->b_rrc / dt_rrc_s) * dt_fc) : 0.0;
    double eps_ltc = 0.0;
    if (vel_code == 1U) {
        double dt0 = l1if_c_waas_wrap_day(t_tod_s - t0_tod_s);
        double over = (-dt0 > 0.0) ? -dt0 : 0.0;
        if (dt0 - deg->i_ltc_v1 > over) over = dt0 - deg->i_ltc_v1;
        eps_ltc = deg->c_ltc_lsb + deg->c_ltc_v1 * over;
    } else if (deg->tau_ltc > 0.0) {
        eps_ltc = deg->c_ltc_v0 * floor(((dt_ltc_rec_s > 0.0) ? dt_ltc_rec_s : 0.0) / deg->tau_ltc);
    }
    double s_udre = sqrt((udre_var_m2 > 0.0) ? udre_var_m2 : 0.0) * ((delta_udre > 0.0) ? delta_udre : 0.0);
    if (deg->rss_udre) return s_udre * s_udre + eps_fc * eps_fc + eps_rrc * eps_rrc + eps_ltc * eps_ltc;
    double s_tot = s_udre + eps_fc + eps_rrc + eps_ltc;
    return s_tot * s_tot;
}

double l1if_c_waas_compute_sigma_uire_var(double uive_var_m2, double el_deg, const l1if_c_waas_deg_t *deg, double dt_iono_s) {
    if (!deg) return 0.0;
    double el_rad  = ((el_deg > 5.0) ? el_deg : 5.0) * L1IF_DEG2RAD;
    double sin_zp  = 0.9479801 * cos(el_rad);
    double denom   = 1.0 - sin_zp * sin_zp;
    double f_pp_sq = 1.0 / ((denom > 0.1) ? denom : 0.1);
    double dt      = (dt_iono_s > 0.0) ? dt_iono_s : 0.0;
    double eps_iono = deg->c_iono_ramp * dt + ((deg->i_iono > 0.0) ? (deg->c_iono_step * floor(dt / deg->i_iono)) : 0.0);
    if (deg->rss_iono) return f_pp_sq * (uive_var_m2 + eps_iono * eps_iono);
    double s_uive = sqrt((uive_var_m2 > 0.0) ? uive_var_m2 : 0.0) + eps_iono;
    return f_pp_sq * s_uive * s_uive;
}

typedef struct {
    int slot;
    bool has_mt7;
    uint8_t ai_eff;
    double dt_fc;
    double delta_udre;
    double vert_iono_m;
    double uive_var;
    double f_pp;
} beta2_prep_t;

static bool prep_beta2_common_c(const l1if_c_waas_geo_state_t *geo, uint8_t prn, double rx_tow_sec,
                                double rx_lat_deg, double rx_lon_deg, double az_deg, double el_deg,
                                beta2_prep_t *p) {
    if (!geo->has_mask || !geo->mt10.valid) return false;
    if (geo->mt0_tow > 0.0 && fabs(l1if_c_waas_wrap_week(rx_tow_sec - geo->mt0_tow)) < 60.0) return false;
    double dt_mt10 = l1if_c_waas_wrap_week(rx_tow_sec - geo->mt10.t_rec);
    if (dt_mt10 < -2.0 || dt_mt10 > L1IF_WAAS_PA_MT10_TIMEOUT_S) return false;

    int slot = 0;
    for (int s = 1; s <= 51; ++s) { if (geo->slot_to_prn[s] == prn) { slot = s; break; } }
    if (slot == 0) return false;

    const l1if_c_waas_fast_corr_t *fc = &geo->fast[slot];
    if (!fc->valid || fc->udrei >= 14U || fc->t_of <= 0.0) return false;
    double dt_mt7 = (geo->mt7_tow > 0.0) ? l1if_c_waas_wrap_week(rx_tow_sec - geo->mt7_tow) : 1e9;
    bool has_mt7 = (dt_mt7 >= -2.0 && dt_mt7 <= L1IF_WAAS_PA_MT7_TIMEOUT_S);
    uint8_t ai_eff = has_mt7 ? fc->ai : 15U;
    double dt_fc = l1if_c_waas_wrap_week(rx_tow_sec - fc->t_of);
    if (dt_fc < -2.0 || dt_fc > l1if_c_waas_fast_corr_timeout_s(ai_eff, fc->iodf, has_mt7, true)) return false;

    double az_r = az_deg * L1IF_DEG2RAD, el_r = el_deg * L1IF_DEG2RAD;
    double los_e = cos(el_r) * sin(az_r), los_n = cos(el_r) * cos(az_r), los_u = sin(el_r);
    double phi_u = rx_lat_deg * L1IF_DEG2RAD, lam_u = rx_lon_deg * L1IF_DEG2RAD;
    double sp = sin(phi_u), cp = cos(phi_u), sl = sin(lam_u), cl = cos(lam_u);
    double los_x = -sl * los_e - sp * cl * los_n + cp * cl * los_u;
    double los_y =  cl * los_e - sp * sl * los_n + cp * sl * los_u;
    double los_z =               cp      * los_n + sp      * los_u;

    const l1if_c_waas_cov_t *cov = &geo->mt28[slot];
    double dt_cov = cov->valid ? l1if_c_waas_wrap_week(rx_tow_sec - cov->t_rec) : 1e9;
    bool cov_ok = (cov->valid && cov->iodp == geo->iodp && dt_cov >= -2.0 && dt_cov <= L1IF_WAAS_PA_MT28_TIMEOUT_S);
    bool has_mt27 = false;
    double reg_dudre = l1if_c_waas_resolve_mt27_delta_udre(geo->mt27, geo->mt27_count, rx_lat_deg, rx_lon_deg, rx_tow_sec, &has_mt27);
    if (!cov_ok && !has_mt27) return false;

    double vert_iono_m = 0.0, uive_var = 0.0, dt_iono_sel = 0.0;
    if (!l1if_c_waas_interpolate_iono_ipp(geo, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg,
                                          &vert_iono_m, &uive_var, &dt_iono_sel)) return false;

    double sin_zp = 0.9479801 * cos(((el_deg > 5.0) ? el_deg : 5.0) * L1IF_DEG2RAD);
    double denom = 1.0 - sin_zp * sin_zp;
    p->slot = slot;
    p->has_mt7 = has_mt7;
    p->ai_eff = ai_eff;
    p->dt_fc = dt_fc;
    p->delta_udre = cov_ok ? l1if_c_waas_compute_mt28_delta_udre(cov, los_x, los_y, los_z, geo->mt10.c_covariance) : reg_dudre;
    p->vert_iono_m = vert_iono_m;
    p->uive_var = uive_var;
    p->f_pp = 1.0 / sqrt((denom > 0.1) ? denom : 0.1);
    return true;
}

bool l1if_c_waas_evaluate_geo_beta2(const l1if_c_waas_geo_state_t *geo, uint8_t prn, int iode,
                                    double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                    double az_deg, double el_deg, l1if_c_waas_beta2_eval_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->delta_udre = 1.0;
    if (!geo || prn < 1U || prn > 32U) return false;

    const l1if_c_waas_ltc_t *ltc = &geo->ltc[prn];
    if (!ltc->valid) return false;
    double ltc_age = l1if_c_waas_wrap_week(rx_tow_sec - ltc->t_rec);
    if (((iode >= 0) && ltc->iode != (uint8_t)iode) || ltc_age < -2.0 || ltc_age > L1IF_WAAS_PA_LTC_TIMEOUT_S) return false;

    beta2_prep_t p;
    if (!prep_beta2_common_c(geo, prn, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg, &p)) return false;
    const l1if_c_waas_fast_corr_t *fc = &geo->fast[p.slot];

    double tod = fmod(rx_tow_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double dt_lt = (ltc->vel_code == 1U) ? l1if_c_waas_wrap_day(tod - ltc->t0_tod) : 0.0;
    out->dx_m = ltc->dx_m + ltc->dvx_mps * dt_lt;
    out->dy_m = ltc->dy_m + ltc->dvy_mps * dt_lt;
    out->dz_m = ltc->dz_m + ltc->dvz_mps * dt_lt;
    out->pr_corr_m = fc->prc_m + fc->rrc_mps * ((p.dt_fc > 0.0) ? p.dt_fc : 0.0) +
                     (ltc->daf0_s + ltc->daf1_sps * dt_lt) * L1IF_C_MPS;
    out->iono_delay_m = p.vert_iono_m * p.f_pp;
    out->delta_udre = p.delta_udre;
    out->sigma_flt_var_m2 = l1if_c_waas_compute_sigma_flt_var(
        l1if_c_waas_udrei_to_var_m2(fc->udrei), p.delta_udre, &geo->mt10, p.ai_eff, fc->iodf,
        p.has_mt7 ? (double)geo->t_lat : 0.0, p.dt_fc, fc->dt_rrc, ltc->vel_code, ltc_age, tod, ltc->t0_tod);
    out->sigma_uire_var_m2 = l1if_c_waas_compute_sigma_uire_var(p.uive_var, el_deg, &geo->mt10, 0.0);
    out->valid = true;
    return true;
}

bool l1if_c_waas_evaluate_sbas_beta2(const l1if_c_waas_geo_state_t *geo, uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                                     double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                     double az_deg, double el_deg, l1if_c_waas_beta2_eval_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->delta_udre = 1.0;
    if (!geo || prn < 120U || prn > 158U || mt9_ura >= 15U) return false;

    double tod = fmod(rx_tow_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double dt_geo = l1if_c_waas_wrap_day(tod - (double)mt9_toa);
    if (fabs(dt_geo) > L1IF_WAAS_PA_MT9_TIMEOUT_S) return false;

    beta2_prep_t p;
    if (!prep_beta2_common_c(geo, prn, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg, &p)) return false;
    const l1if_c_waas_fast_corr_t *fc = &geo->fast[p.slot];

    double dt_fc_p = (p.dt_fc > 0.0) ? p.dt_fc : 0.0;
    out->pr_corr_m = fc->prc_m + fc->rrc_mps * dt_fc_p;
    out->iono_delay_m = p.vert_iono_m * p.f_pp;
    out->delta_udre = p.delta_udre;

    double t_lat_s = p.has_mt7 ? (double)geo->t_lat : 0.0;
    double a_i = l1if_c_waas_ai_to_accel_mps2(p.ai_eff);
    double eps_fc = (p.ai_eff > 0U) ? (0.5 * a_i * (dt_fc_p + t_lat_s) * (dt_fc_p + t_lat_s)) : 0.0;
    double eps_rrc = (p.ai_eff > 0U && fc->iodf != 3U && fc->dt_rrc > 0.0)
                     ? ((0.25 * a_i * fc->dt_rrc + geo->mt10.b_rrc / fc->dt_rrc) * dt_fc_p) : 0.0;
    double over_geo = (-dt_geo > 0.0) ? -dt_geo : 0.0;
    if (dt_geo - geo->mt10.i_geo > over_geo) over_geo = dt_geo - geo->mt10.i_geo;
    double eps_geo = geo->mt10.c_geo_lsb + geo->mt10.c_geo_v * over_geo;
    double uvar = l1if_c_waas_udrei_to_var_m2(fc->udrei);
    double s_udre = sqrt((uvar > 0.0) ? uvar : 0.0) * ((p.delta_udre > 0.0) ? p.delta_udre : 0.0);
    if (geo->mt10.rss_udre) {
        out->sigma_flt_var_m2 = s_udre * s_udre + eps_fc * eps_fc + eps_rrc * eps_rrc + eps_geo * eps_geo;
    } else {
        double s_tot = s_udre + eps_fc + eps_rrc + eps_geo;
        out->sigma_flt_var_m2 = s_tot * s_tot;
    }
    out->sigma_uire_var_m2 = l1if_c_waas_compute_sigma_uire_var(p.uive_var, el_deg, &geo->mt10, 0.0);
    out->valid = true;
    return true;
}

void l1if_c_waas_evaluate_alert_limits(double hpl_sbas_m, double vpl_sbas_m,
                                       bool beta2_data_active, bool beta1_data_active, bool beta3_requested,
                                       l1if_c_waas_pl_t *out_pl) {
    if (!out_pl) return;
    memset(out_pl, 0, sizeof(*out_pl));
    if (!beta2_data_active && !beta1_data_active) return;
    out_pl->hpl_sbas_m = hpl_sbas_m;
    out_pl->vpl_sbas_m = vpl_sbas_m;
    out_pl->valid = isfinite(hpl_sbas_m) && isfinite(vpl_sbas_m) && (hpl_sbas_m > 0.0) && (vpl_sbas_m > 0.0);
    if (!out_pl->valid) return;

    out_pl->hpl_sbas_valid = (hpl_sbas_m <= L1IF_WAAS_HAL_BETA2_M);
    if (!out_pl->hpl_sbas_valid) { out_pl->phase_of_flight = L1IF_WAAS_PHASE_ENROUTE; return; }
    if (beta2_data_active && beta3_requested && hpl_sbas_m <= L1IF_WAAS_HAL_BETA3_M && vpl_sbas_m <= L1IF_WAAS_VAL_BETA3_M) {
        out_pl->vpl_sbas_valid = true; out_pl->beta2_valid = true; out_pl->beta3_valid = true;
        out_pl->phase_of_flight = L1IF_WAAS_PHASE_LPV;
    } else if (beta2_data_active && vpl_sbas_m <= L1IF_WAAS_VAL_BETA2_M) {
        out_pl->vpl_sbas_valid = true; out_pl->beta2_valid = true;
        out_pl->phase_of_flight = L1IF_WAAS_PHASE_LNAV_VNAV;
    } else {
        out_pl->phase_of_flight = L1IF_WAAS_PHASE_LNAV;
    }
}

void l1if_c_waas_compute_protection_levels(const double *sv_x, const double *sv_y, const double *sv_z,
                                           const double *sigma_m, size_t n,
                                           double rx_x, double rx_y, double rx_z, double lat_deg, double lon_deg,
                                           bool beta2_data_active, bool beta1_data_active, bool beta3_requested,
                                           l1if_c_waas_pl_t *out_pl) {
    if (!out_pl) return;
    memset(out_pl, 0, sizeof(*out_pl));
    if ((!beta2_data_active && !beta1_data_active) || n < 4 || !sv_x || !sv_y || !sv_z || !sigma_m) return;

    double phi = lat_deg * L1IF_DEG2RAD, lam = lon_deg * L1IF_DEG2RAD;
    double sp = sin(phi), cp = cos(phi), sl = sin(lam), cl = cos(lam);
    double gtwg[4][4] = {{0.0}};
    for (size_t i = 0; i < n; ++i) {
        double dx = sv_x[i] - rx_x, dy = sv_y[i] - rx_y, dz = sv_z[i] - rx_z;
        double r = sqrt(dx * dx + dy * dy + dz * dz);
        if (r < 1.0) continue;
        double e = (-sl * dx + cl * dy) / r;
        double n_v = (-sp * cl * dx - sp * sl * dy + cp * dz) / r;
        double u = ( cp * cl * dx + cp * sl * dy + sp * dz) / r;
        double g[4] = {-e, -n_v, -u, 1.0};
        double s2 = sigma_m[i] * sigma_m[i];
        double w = 1.0 / ((s2 > 1e-4) ? s2 : 1e-4);
        for (int row = 0; row < 4; ++row)
            for (int col = 0; col < 4; ++col) gtwg[row][col] += w * g[row] * g[col];
    }
    double cov[4][4] = {{0.0}};
    for (int col = 0; col < 4; ++col) {
        double rhs[4] = {0.0, 0.0, 0.0, 0.0}, sol[4] = {0.0, 0.0, 0.0, 0.0};
        rhs[col] = 1.0;
        if (!l1if_c_solve_4x4(gtwg, rhs, sol)) return;
        for (int row = 0; row < 4; ++row) cov[row][col] = sol[row];
    }
    double d_e2 = cov[0][0], d_n2 = cov[1][1], d_en = cov[0][1], d_u2 = cov[2][2];
    if (d_e2 <= 0.0 || d_n2 <= 0.0 || d_u2 <= 0.0) return;

    double h_sum = 0.5 * (d_e2 + d_n2), h_diff = 0.5 * (d_e2 - d_n2);
    double d_maj = sqrt(h_sum + sqrt(h_diff * h_diff + d_en * d_en));
    l1if_c_waas_evaluate_alert_limits(L1IF_WAAS_KH_PA * d_maj, L1IF_WAAS_KV_PA * sqrt(d_u2),
                                      beta2_data_active, beta1_data_active, beta3_requested, out_pl);
}
