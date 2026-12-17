#include "constellation_c.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    l1if_c_gps_ephem_t gps_eph[L1IF_CONSTELLATION_MAX_GPS + 1];
    l1if_c_waas_geo_ephem_t sbas_eph[L1IF_CONSTELLATION_MAX_SBAS];
    l1if_c_almanac_t almanac[L1IF_CONSTELLATION_MAX_GPS + 1];
    l1if_c_iono_page_t iono;
    l1if_c_utc_page_t utc;
    bool initialized;
} l1if_c_constellation_store_t;

static pthread_mutex_t g_mtx = PTHREAD_MUTEX_INITIALIZER;
static l1if_c_constellation_store_t g_store;

static void ensure_init_locked(void) {
    if (g_store.initialized) return;
    memset(g_store.gps_eph, 0, sizeof(g_store.gps_eph));
    memset(g_store.sbas_eph, 0, sizeof(g_store.sbas_eph));
    memset(g_store.almanac, 0, sizeof(g_store.almanac));
    for (int i = 0; i < L1IF_CONSTELLATION_MAX_SBAS; ++i) g_store.sbas_eph[i].ura = 15U;
    for (int i = 0; i <= L1IF_CONSTELLATION_MAX_GPS; ++i) g_store.almanac[i].health = 0xFFU;
    memset(&g_store.iono, 0, sizeof(g_store.iono));
    memset(&g_store.utc, 0, sizeof(g_store.utc));
    g_store.utc.dt_ls = 18;
    g_store.utc.dt_lsf = 18;
    g_store.initialized = true;
}

void l1if_c_constellation_reset(void) {
    pthread_mutex_lock(&g_mtx);
    g_store.initialized = false;
    ensure_init_locked();
    pthread_mutex_unlock(&g_mtx);
}

void l1if_c_constellation_commit_ephem(int prn, const l1if_c_gps_ephem_t *eph) {
    if (!eph || prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    g_store.gps_eph[prn] = *eph;
    pthread_mutex_unlock(&g_mtx);
}

bool l1if_c_constellation_has_ephem(int prn) {
    if (prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool ok = g_store.gps_eph[prn].is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

bool l1if_c_constellation_get_ephem(int prn, l1if_c_gps_ephem_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    *out = g_store.gps_eph[prn];
    bool ok = out->is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

void l1if_c_constellation_commit_sbas_ephem(int prn, const l1if_c_waas_geo_ephem_t *eph) {
    if (!eph || prn < L1IF_CONSTELLATION_SBAS_MIN || prn > L1IF_CONSTELLATION_SBAS_MAX) return;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    g_store.sbas_eph[prn - L1IF_CONSTELLATION_SBAS_MIN] = *eph;
    pthread_mutex_unlock(&g_mtx);
}

bool l1if_c_constellation_has_sbas_ephem(int prn) {
    if (prn < L1IF_CONSTELLATION_SBAS_MIN || prn > L1IF_CONSTELLATION_SBAS_MAX) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool ok = g_store.sbas_eph[prn - L1IF_CONSTELLATION_SBAS_MIN].is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

bool l1if_c_constellation_get_sbas_ephem(int prn, l1if_c_waas_geo_ephem_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->ura = 15U;
    if (prn < L1IF_CONSTELLATION_SBAS_MIN || prn > L1IF_CONSTELLATION_SBAS_MAX) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    *out = g_store.sbas_eph[prn - L1IF_CONSTELLATION_SBAS_MIN];
    bool ok = out->is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

bool l1if_c_constellation_commit_almanac(int prn, const l1if_c_almanac_t *alm) {
    if (!alm || prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool is_new = !g_store.almanac[prn].is_valid;
    g_store.almanac[prn] = *alm;
    pthread_mutex_unlock(&g_mtx);
    return is_new;
}

int l1if_c_constellation_get_almanac_count(void) {
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    int cnt = 0;
    for (int p = 1; p <= L1IF_CONSTELLATION_MAX_GPS; ++p) {
        if (g_store.almanac[p].is_valid) cnt++;
    }
    pthread_mutex_unlock(&g_mtx);
    return cnt;
}

bool l1if_c_constellation_has_almanac(int prn) {
    if (prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool ok = g_store.almanac[prn].is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

bool l1if_c_constellation_get_almanac(int prn, l1if_c_almanac_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->health = 0xFFU;
    if (prn < 1 || prn > L1IF_CONSTELLATION_MAX_GPS) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    *out = g_store.almanac[prn];
    bool ok = out->is_valid;
    pthread_mutex_unlock(&g_mtx);
    return ok;
}

bool l1if_c_constellation_commit_iono(const l1if_c_iono_page_t *iono) {
    if (!iono) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool first = !g_store.iono.is_valid;
    g_store.iono = *iono;
    pthread_mutex_unlock(&g_mtx);
    return first;
}

void l1if_c_constellation_get_iono(l1if_c_iono_page_t *out) {
    if (!out) return;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    *out = g_store.iono;
    pthread_mutex_unlock(&g_mtx);
}

bool l1if_c_constellation_commit_utc(const l1if_c_utc_page_t *utc) {
    if (!utc) return false;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    bool first = !g_store.utc.is_valid;
    g_store.utc = *utc;
    pthread_mutex_unlock(&g_mtx);
    return first;
}

void l1if_c_constellation_get_utc(l1if_c_utc_page_t *out) {
    if (!out) return;
    pthread_mutex_lock(&g_mtx);
    ensure_init_locked();
    *out = g_store.utc;
    pthread_mutex_unlock(&g_mtx);
}

void l1if_c_constellation_print_ephem_check(int prn) {
    l1if_c_gps_ephem_t e;
    if (!l1if_c_constellation_get_ephem(prn, &e)) {
        printf("\n[DB] PRN %d: No valid ephemeris available to print.\n", prn);
        return;
    }

    printf("\n====================================================\n");
    printf("         EPHEMERIS SANITY CHECK: PRN %02d\n", e.prn);
    printf("====================================================\n");
    printf(" [CLOCK]\n");
    printf("   Week Number : %u\n", e.week_number);
    printf("   TOC (Time)  : %u sec\n", e.toc);
    printf("   af0 (Bias)  : %e sec\n", e.af0);
    printf("   af1 (Drift) : %e sec/sec\n", e.af1);
    printf("\n [ORBIT]\n");
    printf("   Eccentricity (ecc) : %f  <-- Should be ~0.01\n", e.ecc);
    printf("   Sqrt(A)            : %f  <-- Should be ~5153\n", e.sqrta);
    printf("   Inclination (i0)   : %f rad <-- Should be ~0.95\n", e.i0);
    printf("   Long. Node (Omega0): %f rad\n", e.omega0);
    printf("   Arg. Perigee (omega): %e rad\n", e.omega);
    printf("   Mean Anomaly (M0)  : %e rad\n", e.m0);
    printf("====================================================\n");
}
