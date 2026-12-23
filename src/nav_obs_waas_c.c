#include "nav_pvt_c.h"
#include "constellation_c.h"
#include "obs_preprocessor_c.h"
#include "waas_store_c.h"
#include <math.h>
#include <string.h>
#ifdef __cplusplus
#include <atomic>
static std::atomic<uint8_t> g_obs_waas_mode{L1IF_WAAS_MODE_BETA0};
void l1if_c_obs_set_waas_mode(uint8_t mode) { g_obs_waas_mode.store(mode); }
uint8_t l1if_c_obs_get_waas_mode(void) { return g_obs_waas_mode.load(); }
#else
#include <stdatomic.h>
static _Atomic uint8_t g_obs_waas_mode = L1IF_WAAS_MODE_BETA0;
void l1if_c_obs_set_waas_mode(uint8_t mode) { atomic_store(&g_obs_waas_mode, mode); }
uint8_t l1if_c_obs_get_waas_mode(void) { return atomic_load(&g_obs_waas_mode); }
#endif

static void erase_sv_at(l1if_c_prep_epoch_t *p, size_t idx) {
    for (size_t i = idx; i + 1U < p->n; ++i) {
        p->clean_obs[i] = p->clean_obs[i + 1U];
        p->sv_x[i] = p->sv_x[i + 1U];
        p->sv_y[i] = p->sv_y[i + 1U];
        p->sv_z[i] = p->sv_z[i + 1U];
        p->pr_m[i] = p->pr_m[i + 1U];
    }
    p->n--;
}

static double klobuchar_at_sv(const l1if_c_prep_epoch_t *p, size_t i) {
    double r_rx = sqrt(p->xu * p->xu + p->yu * p->yu + p->zu * p->zu);
    if (r_rx < 6000000.0) return 0.0;
    double lat_p = 0.0, lon_p = 0.0, alt_p = 0.0, az_p = 0.0, el_p = 0.0;
    l1if_c_ecef_to_lla(p->xu, p->yu, p->zu, &lat_p, &lon_p, &alt_p);
    l1if_c_compute_az_el(p->sv_x[i], p->sv_y[i], p->sv_z[i],
                         p->xu, p->yu, p->zu, lat_p, lon_p, &az_p, &el_p);
    if (el_p < 2.0) return 0.0;
    l1if_c_iono_page_t page;
    l1if_c_constellation_get_iono(&page);
    l1if_c_iono_t iono;
    iono.is_valid = page.is_valid;
    for (int k = 0; k < 4; ++k) { iono.alpha[k] = page.alpha[k]; iono.beta[k] = page.beta[k]; }
    return l1if_c_klobuchar_iono_delay(lat_p, lon_p, az_p, el_p, p->clean_obs[i].tx_time_sec, &iono);
}

void l1if_c_obs_apply_waas_and_weights(l1if_c_prep_epoch_t *prep,
                                       double ref_lat, double ref_lon) {
    if (!prep) return;
    int gps_clean_cnt = 0;
    for (size_t i = 0; i < prep->n; ++i) {
        if (!prep->clean_obs[i].is_sbas) gps_clean_cnt++;
    }
    uint8_t wmode = l1if_c_obs_get_waas_mode();
    prep->waas_mode = wmode;
    bool strip_sbas = (wmode == L1IF_WAAS_MODE_OFF) ||
                      (wmode == L1IF_WAAS_MODE_BETA0 && gps_clean_cnt >= 5);
    if (strip_sbas) {
        for (int i = (int)prep->n - 1; i >= 0; --i) {
            if (prep->clean_obs[i].is_sbas) erase_sv_at(prep, (size_t)i);
        }
    }

    size_t n = prep->n;
    prep->num_sats = (int)n;
    prep->num_waas = 0;
    for (size_t i = 0; i < n; ++i) if (prep->clean_obs[i].is_sbas) prep->num_waas++;
    prep->clean_gps_sats = (int)n - prep->num_waas;
    prep->waas_beta1_active = false;
    prep->waas_beta2_active = false;
    if (n < 4U || prep->clean_gps_sats < 4) return;

    double udre_var[L1IF_PVT_MAX_OBS];
    double beta2_flt_var[L1IF_PVT_MAX_OBS];
    double beta2_uire_var[L1IF_PVT_MAX_OBS];
    for (size_t i = 0; i < L1IF_PVT_MAX_OBS; ++i) {
        udre_var[i] = -1.0;
        beta2_flt_var[i] = -1.0;
        beta2_uire_var[i] = -1.0;
    }
    int applied_gps = 0;

    if ((wmode == L1IF_WAAS_MODE_BETA2 || wmode == L1IF_WAAS_MODE_BETA3) &&
        prep->clean_gps_sats >= 4) {
        l1if_c_waas_beta2_eval_t evals[L1IF_PVT_MAX_OBS];
        memset(evals, 0, sizeof(evals));
        int matched = 0;
        for (size_t i = 0; i < n; ++i) {
            double az_d = 0.0, el_d = 45.0;
            l1if_c_compute_az_el(prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
                                 prep->xu, prep->yu, prep->zu, ref_lat, ref_lon, &az_d, &el_d);
            if (prep->clean_obs[i].is_sbas) {
                if (prep->clean_obs[i].waas_eph.is_valid) {
                    l1if_c_waas_store_eval_sbas_beta2(
                        (uint8_t)prep->clean_obs[i].prn,
                        prep->clean_obs[i].waas_eph.toa, prep->clean_obs[i].waas_eph.ura,
                        prep->t_rx_nom, ref_lat, ref_lon, az_d, el_d, &evals[i]);
                }
            } else if (l1if_c_waas_store_eval_gps_beta2(
                           (uint8_t)prep->clean_obs[i].prn, -1, prep->t_rx_nom,
                           ref_lat, ref_lon, az_d, el_d, &evals[i])) {
                matched++;
            }
        }
        if (matched >= 4) {
            l1if_c_sat_obs_t k_obs[L1IF_PVT_MAX_OBS];
            double k_x[L1IF_PVT_MAX_OBS], k_y[L1IF_PVT_MAX_OBS], k_z[L1IF_PVT_MAX_OBS];
            double k_pr[L1IF_PVT_MAX_OBS], k_flt[L1IF_PVT_MAX_OBS], k_uire[L1IF_PVT_MAX_OBS];
            size_t kn = 0U;
            int kept_waas = 0;
            for (size_t i = 0; i < n; ++i) {
                if (!evals[i].valid) continue;
                if (prep->clean_obs[i].is_sbas) kept_waas++;
                double iono_swap_m = klobuchar_at_sv(prep, i) - evals[i].iono_delay_m;
                k_obs[kn]  = prep->clean_obs[i];
                k_x[kn]    = prep->sv_x[i] + evals[i].dx_m;
                k_y[kn]    = prep->sv_y[i] + evals[i].dy_m;
                k_z[kn]    = prep->sv_z[i] + evals[i].dz_m;
                k_pr[kn]   = prep->pr_m[i] + evals[i].pr_corr_m + iono_swap_m;
                k_flt[kn]  = evals[i].sigma_flt_var_m2;
                k_uire[kn] = evals[i].sigma_uire_var_m2;
                kn++;
            }
            if (kn >= 5U || prep->clean_gps_sats <= 4) {
                for (size_t i = 0; i < kn; ++i) {
                    prep->clean_obs[i] = k_obs[i];
                    prep->sv_x[i] = k_x[i]; prep->sv_y[i] = k_y[i]; prep->sv_z[i] = k_z[i];
                    prep->pr_m[i] = k_pr[i];
                    beta2_flt_var[i] = k_flt[i]; beta2_uire_var[i] = k_uire[i];
                    udre_var[i] = -1.0;
                }
                prep->n = n = kn;
                prep->num_sats = (int)kn;
                prep->num_waas = kept_waas;
                prep->clean_gps_sats = matched;
                prep->waas_beta2_active = true;
                prep->waas_beta1_active = true;
                applied_gps = matched + kept_waas;
            }
        }
    }

    if (!prep->waas_beta2_active && (wmode >= L1IF_WAAS_MODE_BETA1) &&
        prep->clean_gps_sats >= 4) {
        double tx_x[L1IF_PVT_MAX_OBS], tx_y[L1IF_PVT_MAX_OBS], tx_z[L1IF_PVT_MAX_OBS];
        double tx_pr[L1IF_PVT_MAX_OBS] = {0}, tx_var[L1IF_PVT_MAX_OBS];
        bool tx_ok[L1IF_PVT_MAX_OBS] = {false};
        int matched = 0;
        for (size_t i = 0; i < n; ++i) {
            tx_x[i] = prep->sv_x[i]; tx_y[i] = prep->sv_y[i]; tx_z[i] = prep->sv_z[i];
            tx_var[i] = -1.0;
            if (prep->clean_obs[i].is_sbas) continue;
            if (l1if_c_waas_store_apply_gps_corr(
                    (uint8_t)prep->clean_obs[i].prn, -1, prep->t_rx_nom,
                    &tx_x[i], &tx_y[i], &tx_z[i], &tx_pr[i], &tx_var[i])) {
                tx_ok[i] = true;
                matched++;
            }
        }
        if (matched >= 4) {
            l1if_c_sat_obs_t k_obs[L1IF_PVT_MAX_OBS];
            double k_x[L1IF_PVT_MAX_OBS], k_y[L1IF_PVT_MAX_OBS], k_z[L1IF_PVT_MAX_OBS];
            double k_pr[L1IF_PVT_MAX_OBS], k_udre[L1IF_PVT_MAX_OBS];
            size_t kn = 0U;
            int kept_waas = 0;
            for (size_t i = 0; i < n; ++i) {
                if (prep->clean_obs[i].is_sbas) {
                    k_obs[kn] = prep->clean_obs[i];
                    k_x[kn] = prep->sv_x[i]; k_y[kn] = prep->sv_y[i]; k_z[kn] = prep->sv_z[i];
                    k_pr[kn] = prep->pr_m[i]; k_udre[kn] = -1.0;
                    kept_waas++; kn++;
                } else if (tx_ok[i]) {
                    k_obs[kn] = prep->clean_obs[i];
                    k_x[kn] = tx_x[i]; k_y[kn] = tx_y[i]; k_z[kn] = tx_z[i];
                    k_pr[kn] = prep->pr_m[i] + tx_pr[i]; k_udre[kn] = tx_var[i];
                    kn++;
                }
            }
            if (kn >= 5U || prep->clean_gps_sats <= 4) {
                for (size_t i = 0; i < kn; ++i) {
                    prep->clean_obs[i] = k_obs[i];
                    prep->sv_x[i] = k_x[i]; prep->sv_y[i] = k_y[i]; prep->sv_z[i] = k_z[i];
                    prep->pr_m[i] = k_pr[i]; udre_var[i] = k_udre[i];
                    beta2_flt_var[i] = -1.0; beta2_uire_var[i] = -1.0;
                }
                prep->n = n = kn;
                prep->num_sats = (int)kn;
                prep->num_waas = kept_waas;
                prep->clean_gps_sats = matched;
                prep->waas_beta1_active = true;
                applied_gps = matched;
            }
        }
    }
    l1if_c_waas_store_record_applied(applied_gps);

    for (size_t i = 0; i < n; ++i) {
        prep->w_sat[i] = 1.0;
        prep->sigma_sat[i] = 3.0;
        l1if_c_compute_obs_weight(
            prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
            prep->xu, prep->yu, prep->zu, ref_lat, ref_lon,
            prep->clean_obs[i].is_sbas, prep->clean_obs[i].cn0_dbhz,
            prep->clean_obs[i].adr_valid, prep->clean_obs[i].lock_time_ms,
            prep->waas_beta2_active, beta2_flt_var[i], beta2_uire_var[i], udre_var[i],
            &prep->sigma_sat[i], &prep->w_sat[i]);
    }
    prep->valid = true;
}
