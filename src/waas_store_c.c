#include "waas_store_c.h"
#include "waas_corrections_c.h"
#include "waas_protection_c.h"
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    int geo_prn[L1IF_WAAS_STORE_MAX_GEOS];
    bool used[L1IF_WAAS_STORE_MAX_GEOS];
    l1if_c_waas_geo_state_t geos[L1IF_WAAS_STORE_MAX_GEOS];
    double ref_tow_sec;
    uint32_t mt1_cnt;
    uint32_t fast_cnt;
    uint32_t ltc_cnt;
    uint32_t mt10_cnt;
    uint32_t mt26_cnt;
    uint32_t mt27_cnt;
    uint32_t mt28_cnt;
    int last_applied;
} l1if_c_waas_store_t;

static pthread_mutex_t g_waas_mtx = PTHREAD_MUTEX_INITIALIZER;
static l1if_c_waas_store_t g_waas_store;

static l1if_c_waas_geo_state_t *find_or_alloc_geo_locked(int geo_prn) {
    int free_idx = -1;
    for (int i = 0; i < L1IF_WAAS_STORE_MAX_GEOS; ++i) {
        if (g_waas_store.used[i] && g_waas_store.geo_prn[i] == geo_prn) {
            return &g_waas_store.geos[i];
        }
        if (!g_waas_store.used[i] && free_idx < 0) free_idx = i;
    }
    if (free_idx < 0) return NULL;
    g_waas_store.used[free_idx] = true;
    g_waas_store.geo_prn[free_idx] = geo_prn;
    l1if_c_waas_geo_state_init(&g_waas_store.geos[free_idx]);
    return &g_waas_store.geos[free_idx];
}

void l1if_c_waas_store_reset(void) {
    pthread_mutex_lock(&g_waas_mtx);
    memset(&g_waas_store, 0, sizeof(g_waas_store));
    pthread_mutex_unlock(&g_waas_mtx);
}

void l1if_c_waas_store_set_ref_tow(double gps_tow_sec) {
    if (gps_tow_sec <= 0.0) return;
    pthread_mutex_lock(&g_waas_mtx);
    g_waas_store.ref_tow_sec = gps_tow_sec;
    pthread_mutex_unlock(&g_waas_mtx);
}

void l1if_c_waas_store_record_applied(int n_applied) {
    pthread_mutex_lock(&g_waas_mtx);
    g_waas_store.last_applied = n_applied;
    pthread_mutex_unlock(&g_waas_mtx);
}

int l1if_c_waas_store_get_last_applied(void) {
    pthread_mutex_lock(&g_waas_mtx);
    int v = g_waas_store.last_applied;
    pthread_mutex_unlock(&g_waas_mtx);
    return v;
}

size_t l1if_c_waas_store_status_summary(char *out, size_t cap) {
    if (!out || cap == 0U) return 0U;
    pthread_mutex_lock(&g_waas_mtx);
    size_t geo_cnt = 0U, max_ltc = 0U, max_mt18 = 0U;
    for (int i = 0; i < L1IF_WAAS_STORE_MAX_GEOS; ++i) {
        if (!g_waas_store.used[i]) continue;
        geo_cnt++;
        size_t ltc_n = 0U, mt18_n = 0U;
        l1if_c_waas_geo_counts(&g_waas_store.geos[i], &ltc_n, &mt18_n);
        if (ltc_n > max_ltc) max_ltc = ltc_n;
        if (mt18_n > max_mt18) max_mt18 = mt18_n;
    }
    int n = snprintf(out, cap,
                     "geos=%zu mt1=%u fast=%u ltc=%u ltc_svs=%zu mt10=%u mt18_b=%zu mt26=%u mt27=%u mt28=%u applied=%d",
                     geo_cnt, g_waas_store.mt1_cnt, g_waas_store.fast_cnt, g_waas_store.ltc_cnt,
                     max_ltc, g_waas_store.mt10_cnt, max_mt18, g_waas_store.mt26_cnt,
                     g_waas_store.mt27_cnt, g_waas_store.mt28_cnt, g_waas_store.last_applied);
    pthread_mutex_unlock(&g_waas_mtx);
    if (n <= 0) { out[0] = '\0'; return 0U; }
    return ((size_t)n < cap) ? (size_t)n : (cap - 1U);
}

void l1if_c_waas_store_ingest(int geo_prn, uint8_t msg_type,
                              const uint8_t *bits250, uint8_t inv,
                              double rx_tow_sec) {
    if (!bits250) return;
    pthread_mutex_lock(&g_waas_mtx);
    if (rx_tow_sec <= 0.0 && g_waas_store.ref_tow_sec > 0.0) {
        rx_tow_sec = round(g_waas_store.ref_tow_sec);
    }
    l1if_c_waas_geo_state_t *geo = find_or_alloc_geo_locked(geo_prn);
    if (geo) {
        uint32_t inc = l1if_c_waas_ingest_message(geo, msg_type, bits250, inv, rx_tow_sec);
        if (inc & L1IF_WAAS_INC_MT1)  g_waas_store.mt1_cnt++;
        if (inc & L1IF_WAAS_INC_FAST) g_waas_store.fast_cnt++;
        if (inc & L1IF_WAAS_INC_LTC)  g_waas_store.ltc_cnt++;
        if (inc & L1IF_WAAS_INC_MT10) g_waas_store.mt10_cnt++;
        if (inc & L1IF_WAAS_INC_MT26) g_waas_store.mt26_cnt++;
        if (inc & L1IF_WAAS_INC_MT27) g_waas_store.mt27_cnt++;
        if (inc & L1IF_WAAS_INC_MT28) g_waas_store.mt28_cnt++;
    }
    pthread_mutex_unlock(&g_waas_mtx);
}

bool l1if_c_waas_store_apply_gps_corr(uint8_t prn, int iode, double rx_tow_sec,
                                      double *sv_x, double *sv_y, double *sv_z,
                                      double *out_pr_corr_m, double *out_udre_var_m2) {
    if (prn < 1U || prn > 32U || rx_tow_sec <= 0.0 || !sv_x || !sv_y || !sv_z ||
        !out_pr_corr_m || !out_udre_var_m2) {
        return false;
    }
    pthread_mutex_lock(&g_waas_mtx);
    bool found = false;
    double best_var = 1e9, best_pr = 0.0, best_dx = 0.0, best_dy = 0.0, best_dz = 0.0;
    for (int i = 0; i < L1IF_WAAS_STORE_MAX_GEOS; ++i) {
        if (!g_waas_store.used[i]) continue;
        double dx = 0.0, dy = 0.0, dz = 0.0, pr = 0.0, uvar = 0.0;
        if (l1if_c_waas_eval_geo_gps_corr(&g_waas_store.geos[i], prn, iode, rx_tow_sec,
                                          &dx, &dy, &dz, &pr, &uvar) && uvar < best_var) {
            best_dx = dx; best_dy = dy; best_dz = dz; best_pr = pr; best_var = uvar;
            found = true;
        }
    }
    pthread_mutex_unlock(&g_waas_mtx);
    if (!found) return false;
    *sv_x += best_dx;
    *sv_y += best_dy;
    *sv_z += best_dz;
    *out_pr_corr_m = best_pr;
    *out_udre_var_m2 = best_var;
    return true;
}

bool l1if_c_waas_store_eval_gps_beta2(uint8_t prn, int iode, double rx_tow_sec,
                                      double rx_lat_deg, double rx_lon_deg,
                                      double az_deg, double el_deg,
                                      l1if_c_waas_beta2_eval_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (prn < 1U || prn > 32U || rx_tow_sec <= 0.0) return false;
    pthread_mutex_lock(&g_waas_mtx);
    double best_var = 1e12;
    for (int i = 0; i < L1IF_WAAS_STORE_MAX_GEOS; ++i) {
        if (!g_waas_store.used[i]) continue;
        l1if_c_waas_beta2_eval_t cand;
        if (l1if_c_waas_evaluate_geo_beta2(&g_waas_store.geos[i], prn, iode, rx_tow_sec,
                                           rx_lat_deg, rx_lon_deg, az_deg, el_deg, &cand)) {
            double tot = cand.sigma_flt_var_m2 + cand.sigma_uire_var_m2;
            if (tot < best_var) { best_var = tot; *out = cand; }
        }
    }
    pthread_mutex_unlock(&g_waas_mtx);
    return out->valid;
}

bool l1if_c_waas_store_eval_sbas_beta2(uint8_t prn, uint32_t mt9_toa, uint8_t mt9_ura,
                                       double rx_tow_sec,
                                       double rx_lat_deg, double rx_lon_deg,
                                       double az_deg, double el_deg,
                                       l1if_c_waas_beta2_eval_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (prn < 120U || prn > 158U || mt9_ura >= 15U || rx_tow_sec <= 0.0) return false;
    pthread_mutex_lock(&g_waas_mtx);
    double best_var = 1e12;
    for (int i = 0; i < L1IF_WAAS_STORE_MAX_GEOS; ++i) {
        if (!g_waas_store.used[i]) continue;
        l1if_c_waas_beta2_eval_t cand;
        if (l1if_c_waas_evaluate_sbas_beta2(&g_waas_store.geos[i], prn, mt9_toa, mt9_ura,
                                            rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg, &cand)) {
            double tot = cand.sigma_flt_var_m2 + cand.sigma_uire_var_m2;
            if (tot < best_var) { best_var = tot; *out = cand; }
        }
    }
    pthread_mutex_unlock(&g_waas_mtx);
    return out->valid;
}
