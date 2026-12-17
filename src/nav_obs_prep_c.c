#include "nav_pvt_c.h"
#include "constellation_c.h"
#include "l1ifutil.h"
#include "obs_preprocessor_c.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static char g_drop_diag[256];

const char *l1if_c_obs_drop_diag(void) {
    return g_drop_diag;
}

void l1if_c_gps_to_math_ephem(const l1if_c_gps_ephem_t *src, l1if_c_ephem_t *dst) {
    memset(dst, 0, sizeof(*dst));
    if (!src) return;
    dst->toc = src->toc; dst->af0 = src->af0; dst->af1 = src->af1; dst->af2 = src->af2;
    dst->tgd = src->tgd; dst->toe = src->toe; dst->ecc = src->ecc; dst->sqrta = src->sqrta;
    dst->m0 = src->m0; dst->crs = src->crs; dst->cuc = src->cuc; dst->dn = src->dn;
    dst->cus = src->cus; dst->i0 = src->i0; dst->omega0 = src->omega0; dst->omega = src->omega;
    dst->omegaDot = src->omega_dot; dst->iDot = src->i_dot;
    dst->cic = src->cic; dst->cis = src->cis; dst->crc = src->crc;
}

void l1if_c_waas_to_math_ephem(const l1if_c_waas_geo_ephem_t *src, l1if_c_waas_ephem_t *dst) {
    memset(dst, 0, sizeof(*dst));
    if (!src) return;
    dst->toa = src->toa; dst->x = src->x; dst->y = src->y; dst->z = src->z;
    dst->vx = src->vx; dst->vy = src->vy; dst->vz = src->vz;
    dst->af0 = src->af0; dst->af1 = src->af1;
}

double l1if_c_compute_atmos_delay_m(double sv_x, double sv_y, double sv_z,
                                    double rx_x, double rx_y, double rx_z,
                                    double t_gps_sec) {
    double norm_rx = sqrt(rx_x * rx_x + rx_y * rx_y + rx_z * rx_z);
    if (norm_rx < 6000000.0) return 0.0;
    double lat = 0.0, lon = 0.0, alt = 0.0, az = 0.0, el = 0.0;
    l1if_c_ecef_to_lla(rx_x, rx_y, rx_z, &lat, &lon, &alt);
    l1if_c_compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, lat, lon, &az, &el);
    if (el < 2.0) return 0.0;

    double tropo_m = l1if_c_saastamoinen_tropo_delay(el, alt);
    l1if_c_iono_page_t page;
    l1if_c_constellation_get_iono(&page);
    l1if_c_iono_t iono;
    iono.is_valid = page.is_valid;
    for (int i = 0; i < 4; ++i) {
        iono.alpha[i] = page.alpha[i];
        iono.beta[i]  = page.beta[i];
    }
    return tropo_m + l1if_c_klobuchar_iono_delay(lat, lon, az, el, t_gps_sec, &iono);
}

static void erase_prep_sv(l1if_c_prep_epoch_t *p, size_t idx) {
    if (idx >= p->n) return;
    for (size_t i = idx; i + 1U < p->n; ++i) {
        p->clean_obs[i] = p->clean_obs[i + 1U];
        p->sv_x[i] = p->sv_x[i + 1U];
        p->sv_y[i] = p->sv_y[i + 1U];
        p->sv_z[i] = p->sv_z[i + 1U];
        p->pr_m[i] = p->pr_m[i + 1U];
    }
    p->n--;
}

void l1if_c_obs_prepare(const l1if_c_sat_obs_t *obs, size_t n_obs,
                        const l1if_c_pvt_sol_t *last_fix,
                        l1if_c_nav_ekf_t *ekf,
                        double last_nom_tow,
                        double last_clk_bias_m,
                        l1if_c_prep_epoch_t *prep) {
    if (!prep) return;
    memset(prep, 0, sizeof(*prep));
    if (!obs || !last_fix || !ekf) return;
    if (n_obs > L1IF_PVT_MAX_OBS) n_obs = L1IF_PVT_MAX_OBS;
    prep->num_sats = (int)n_obs;
    if (n_obs < 4U) return;

    double tx_list[L1IF_PVT_MAX_OBS];
    size_t n_tx = 0U;
    for (size_t i = 0; i < n_obs; ++i) {
        if (!obs[i].is_sbas) tx_list[n_tx++] = obs[i].tx_time_sec;
    }
    if (n_tx == 0U) {
        for (size_t i = 0; i < n_obs; ++i) tx_list[n_tx++] = obs[i].tx_time_sec;
    }
    double med_tx = l1if_c_median_wrapped_tow(tx_list, n_tx, tx_list[0]);

    l1if_c_sat_obs_t coarse[L1IF_PVT_MAX_OBS];
    size_t m_coarse = 0U;
    for (size_t i = 0; i < n_obs; ++i) {
        if (!obs[i].is_sbas) {
            if (fabs(l1if_c_wrap_week_crossover(obs[i].tx_time_sec - med_tx)) < 0.022) {
                coarse[m_coarse++] = obs[i];
            }
        } else {
            coarse[m_coarse++] = obs[i];
        }
    }
    if (m_coarse < 4U) return;

    prep->has_prior_pos = (fabs(last_fix->x_ecef) > 1000.0 || fabs(last_fix->y_ecef) > 1000.0);
    prep->xu  = ekf->initialized ? ekf->x[0] : (prep->has_prior_pos ? last_fix->x_ecef : 0.0);
    prep->yu  = ekf->initialized ? ekf->x[1] : (prep->has_prior_pos ? last_fix->y_ecef : 0.0);
    prep->zu  = ekf->initialized ? ekf->x[2] : (prep->has_prior_pos ? last_fix->z_ecef : 0.0);
    prep->cdt = ekf->initialized ? ekf->x[3] : (last_fix->valid ? last_fix->clock_bias_m : last_clk_bias_m);

    double c_svx[L1IF_PVT_MAX_OBS] = {0}, c_svy[L1IF_PVT_MAX_OBS] = {0};
    double c_svz[L1IF_PVT_MAX_OBS] = {0}, c_clk[L1IF_PVT_MAX_OBS] = {0};
    double c_rx_gps[L1IF_PVT_MAX_OBS] = {0}, gps_rx_list[L1IF_PVT_MAX_OBS];
    size_t n_gps_rx = 0U;

    for (size_t i = 0; i < m_coarse; ++i) {
        if (!coarse[i].is_sbas) {
            l1if_c_ephem_t me;
            l1if_c_gps_to_math_ephem(&coarse[i].eph, &me);
            l1if_c_compute_sat_pos_clock(&me, coarse[i].tx_time_sec,
                                         &c_svx[i], &c_svy[i], &c_svz[i], &c_clk[i]);
            double rho = l1if_c_sagnac_range_m(c_svx[i], c_svy[i], c_svz[i], prep->xu, prep->yu, prep->zu);
            double atmos_m = l1if_c_compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                          prep->xu, prep->yu, prep->zu, coarse[i].tx_time_sec);
            c_rx_gps[i] = (coarse[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / L1IF_C_MPS);
            gps_rx_list[n_gps_rx++] = c_rx_gps[i];
        }
    }
    if (n_gps_rx < 4U) return;
    double med_rx_gps = l1if_c_median_wrapped_tow(gps_rx_list, n_gps_rx, gps_rx_list[0]);

    for (size_t i = 0; i < m_coarse; ++i) {
        if (coarse[i].is_sbas) {
            if (!l1if_c_waas_mt9_age_valid(med_rx_gps, coarse[i].waas_eph.toa)) {
                c_rx_gps[i] = med_rx_gps + 100.0;
                continue;
            }
            l1if_c_waas_ephem_t mw;
            l1if_c_waas_to_math_ephem(&coarse[i].waas_eph, &mw);
            l1if_c_compute_waas_pos_clock(&mw, med_rx_gps - 0.125,
                                          &c_svx[i], &c_svy[i], &c_svz[i], &c_clk[i]);
            double rho = l1if_c_sagnac_range_m(c_svx[i], c_svy[i], c_svz[i], prep->xu, prep->yu, prep->zu);
            double atmos_m = l1if_c_compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                          prep->xu, prep->yu, prep->zu, coarse[i].tx_time_sec);
            double expected_tx = med_rx_gps - ((rho + atmos_m) / L1IF_C_MPS) + c_clk[i];
            double n_ms = round((expected_tx + coarse[i].sub_ms * 0.001) * 1000.0);
            coarse[i].tx_time_sec = (n_ms - coarse[i].sub_ms) * 0.001;
            l1if_c_compute_waas_pos_clock(&mw, coarse[i].tx_time_sec,
                                          &c_svx[i], &c_svy[i], &c_svz[i], &c_clk[i]);
            c_rx_gps[i] = (coarse[i].tx_time_sec - c_clk[i]) + ((rho + atmos_m) / L1IF_C_MPS);
        }
    }

    double t_rx_grid = round(med_rx_gps * 5.0) * 0.200;
    prep->latch_offset_ms = l1if_c_wrap_week_crossover(t_rx_grid - med_rx_gps) * 1000.0;
    if (t_rx_grid >= 604800.0) t_rx_grid -= 604800.0;
    if (t_rx_grid < 0.0)       t_rx_grid += 604800.0;

    if (last_nom_tow > 0.0) {
        double prev_rx_gps = last_nom_tow - (last_clk_bias_m / L1IF_C_MPS);
        double dt_gps = l1if_c_wrap_week_crossover(med_rx_gps - prev_rx_gps);
        if (fabs(dt_gps) < 60.0) {
            double n_hw_epochs = round(dt_gps / L1IF_HW_EPOCH_SEC);
            prep->t_rx_nom = last_nom_tow + (n_hw_epochs * L1IF_HW_EPOCH_SEC);
            double prev_bias_sec = last_clk_bias_m / L1IF_C_MPS;
            if (prev_bias_sec >= 0.0005) {
                prep->t_rx_nom -= 0.001;
                prep->step_shift_m = -0.001 * L1IF_C_MPS;
                prep->cdt += prep->step_shift_m;
            } else if (prev_bias_sec <= -0.0005) {
                prep->t_rx_nom += 0.001;
                prep->step_shift_m = +0.001 * L1IF_C_MPS;
                prep->cdt += prep->step_shift_m;
            }
            if (prep->t_rx_nom >= 604800.0) prep->t_rx_nom -= 604800.0;
            if (prep->t_rx_nom < 0.0)       prep->t_rx_nom += 604800.0;
        } else {
            prep->t_rx_nom = med_rx_gps;
            prep->cdt = 0.0;
        }
    } else {
        prep->t_rx_nom = med_rx_gps;
        prep->cdt = 0.0;
    }
    prep->rx_tow_sec = (fabs(prep->latch_offset_ms) < 1.5) ? t_rx_grid : prep->t_rx_nom;

    double prior_age_sec = (last_nom_tow > 0.0)
                               ? fabs(l1if_c_wrap_week_crossover(prep->t_rx_nom - last_nom_tow))
                               : 999.0;
    if (ekf->initialized && prior_age_sec > 10.0) l1if_c_nav_ekf_reset(ekf);
    prep->prior_age_any = (prep->has_prior_pos && last_fix->rx_tow_sec > 0.0)
                              ? fabs(l1if_c_wrap_week_crossover(prep->t_rx_nom - last_fix->rx_tow_sec))
                              : 999.0;
    prep->has_live_prior = (ekf->initialized && prior_age_sec < 2.5);
    double age_clamped = (prep->prior_age_any < 60.0) ? prep->prior_age_any : 60.0;
    double dyn_raw = 150.0 + 300.0 * age_clamped;
    double dynamic_gate_m = prep->has_prior_pos ? ((dyn_raw < 25000.0) ? dyn_raw : 25000.0) : 7500000.0;
    double gate_sec = (prep->has_live_prior ? 150.0 : dynamic_gate_m) / L1IF_C_MPS;
    g_drop_diag[0] = '\0';
    size_t diag_len = 0U;

    for (size_t i = 0; i < m_coarse; ++i) {
        double sat_gate = coarse[i].is_sbas ? (90.0 / L1IF_C_MPS) : gate_sec;
        double rx_diff = c_rx_gps[i] - med_rx_gps;
        if (!coarse[i].is_sbas && prep->has_prior_pos && fabs(rx_diff) >= sat_gate) {
            double err_ms = round(rx_diff * 1000.0);
            if (fabs(err_ms) >= 1.0 && fabs(err_ms) <= 10.0) {
                double snapped_diff = rx_diff - (err_ms * 0.001);
                if (fabs(snapped_diff) < sat_gate) {
                    coarse[i].tx_time_sec -= err_ms * 0.001;
                    c_rx_gps[i] -= err_ms * 0.001;
                    rx_diff = snapped_diff;
                }
            }
        }
        if (fabs(rx_diff) < sat_gate && prep->n < L1IF_PVT_MAX_OBS) {
            size_t k = prep->n++;
            prep->clean_obs[k] = coarse[i];
            prep->sv_x[k] = c_svx[i];
            prep->sv_y[k] = c_svy[i];
            prep->sv_z[k] = c_svz[i];
            double atmos_m = l1if_c_compute_atmos_delay_m(c_svx[i], c_svy[i], c_svz[i],
                                                          prep->xu, prep->yu, prep->zu, coarse[i].tx_time_sec);
            prep->pr_m[k] = ((prep->t_rx_nom - coarse[i].tx_time_sec) + c_clk[i]) * L1IF_C_MPS - atmos_m;
        } else if (diag_len + 1U < sizeof(g_drop_diag)) {
            int wn = snprintf(g_drop_diag + diag_len, sizeof(g_drop_diag) - diag_len,
                              "%s%u(%+.2fms)", diag_len == 0U ? "" : ",",
                              (unsigned)coarse[i].prn, rx_diff * 1000.0);
            if (wn > 0) diag_len += ((size_t)wn < sizeof(g_drop_diag) - diag_len)
                                        ? (size_t)wn : (sizeof(g_drop_diag) - diag_len - 1U);
        }
    }

    if (ekf->initialized && prep->n >= 5U && last_fix->pdop < 12.0) {
        double inno[L1IF_PVT_MAX_OBS], gps_inno[L1IF_PVT_MAX_OBS];
        size_t n_gi = 0U;
        for (size_t i = 0; i < prep->n; ++i) {
            double rho_ekf = l1if_c_sagnac_range_m(prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
                                                   ekf->x[0], ekf->x[1], ekf->x[2]);
            inno[i] = prep->pr_m[i] - rho_ekf;
            if (!prep->clean_obs[i].is_sbas) gps_inno[n_gi++] = inno[i];
        }
        if (n_gi > 0U) {
            double med_clk_m = l1if_c_median_double(gps_inno, n_gi);
            int disagree_cnt = 0;
            for (size_t i = 0; i < prep->n; ++i) {
                if (!prep->clean_obs[i].is_sbas && fabs(inno[i] - med_clk_m) > 12.0) disagree_cnt++;
            }
            if (disagree_cnt <= 1) {
                int cur_gps_cnt = 0;
                for (size_t i = 0; i < prep->n; ++i) if (!prep->clean_obs[i].is_sbas) cur_gps_cnt++;
                for (int i = (int)prep->n - 1; i >= 0; --i) {
                    double step_err_m = fabs(inno[i] - med_clk_m);
                    double step_limit = prep->clean_obs[i].is_sbas ? 12.0 : 18.0;
                    bool can_drop = prep->clean_obs[i].is_sbas ? (prep->n > 4U) : (cur_gps_cnt > 4);
                    if (step_err_m > step_limit && can_drop) {
                        if (!prep->clean_obs[i].is_sbas) cur_gps_cnt--;
                        erase_prep_sv(prep, (size_t)i);
                    }
                }
            }
        }
    }

    double ref_lat = 0.0, ref_lon = 0.0, ref_alt = 0.0;
    l1if_c_ecef_to_lla(prep->xu, prep->yu, prep->zu, &ref_lat, &ref_lon, &ref_alt);

    if ((prep->has_live_prior || ekf->initialized) && prep->n > 4U) {
        for (int i = (int)prep->n - 1; i >= 0; --i) {
            double az_d = 0.0, el_d = 45.0;
            l1if_c_compute_az_el(prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
                                 prep->xu, prep->yu, prep->zu, ref_lat, ref_lon, &az_d, &el_d);
            if (el_d < 5.0 && prep->n > 4U) {
                int gps_left = 0;
                for (size_t j = 0; j < prep->n; ++j) if (!prep->clean_obs[j].is_sbas) gps_left++;
                if (prep->clean_obs[i].is_sbas || gps_left > 4) erase_prep_sv(prep, (size_t)i);
            }
        }
    }

    l1if_c_obs_apply_waas_and_weights(prep, ref_lat, ref_lon);
}
