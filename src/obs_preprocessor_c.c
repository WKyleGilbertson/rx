#include "obs_preprocessor_c.h"
#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double max_d(double a, double b) {
    return (a > b) ? a : b;
}

static int cmp_double(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

double l1if_c_sagnac_range_m(double sv_x, double sv_y, double sv_z,
                             double rx_x, double rx_y, double rx_z) {
    double dx0 = sv_x - rx_x, dy0 = sv_y - rx_y, dz0 = sv_z - rx_z;
    double r0  = sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0);
    double theta = L1IF_OMEGA_E_DOT * (r0 / L1IF_C_MPS);
    double x_rot =  sv_x * cos(theta) + sv_y * sin(theta);
    double y_rot = -sv_x * sin(theta) + sv_y * cos(theta);
    return sqrt((x_rot - rx_x) * (x_rot - rx_x) +
                (y_rot - rx_y) * (y_rot - rx_y) +
                (sv_z  - rx_z) * (sv_z  - rx_z));
}

double l1if_c_median_wrapped_tow(const double *vals, size_t n, double ref) {
    if (!vals || n == 0) return ref;
    double tmp[64];
    double *buf = (n <= 64) ? tmp : (double *)malloc(n * sizeof(double));
    if (!buf) return ref;
    for (size_t i = 0; i < n; ++i) {
        buf[i] = l1if_c_wrap_week_crossover(vals[i] - ref);
    }
    qsort(buf, n, sizeof(double), cmp_double);
    double med = ref + buf[n / 2];
    if (buf != tmp) free(buf);
    if (med >= 604800.0) med -= 604800.0;
    if (med < 0.0)       med += 604800.0;
    return med;
}

double l1if_c_median_double(const double *vals, size_t n) {
    if (!vals || n == 0) return 0.0;
    double tmp[64];
    double *buf = (n <= 64) ? tmp : (double *)malloc(n * sizeof(double));
    if (!buf) return vals[0];
    for (size_t i = 0; i < n; ++i) buf[i] = vals[i];
    qsort(buf, n, sizeof(double), cmp_double);
    double med = buf[n / 2];
    if (buf != tmp) free(buf);
    return med;
}

bool l1if_c_waas_mt9_age_valid(double med_rx_gps, unsigned int toa) {
    double tod = fmod(med_rx_gps - 0.125, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    double mt9_age = tod - (double)toa;
    if (mt9_age >  43200.0) mt9_age -= 86400.0;
    if (mt9_age < -43200.0) mt9_age += 86400.0;
    return fabs(mt9_age) <= 360.0;
}

void l1if_c_compute_obs_weight(double sv_x, double sv_y, double sv_z,
                               double xu, double yu, double zu,
                               double ref_lat, double ref_lon,
                               bool is_sbas, double cn0_dbhz,
                               bool adr_valid, uint32_t lock_time_ms,
                               bool has_beta2, double beta2_flt_var,
                               double beta2_uire_var, double udre_var,
                               double *out_sigma_m, double *out_weight) {
    double az_d = 0.0, el_d = 45.0;
    l1if_c_compute_az_el(sv_x, sv_y, sv_z, xu, yu, zu, ref_lat, ref_lon, &az_d, &el_d);
    double el_clamped = max_d(el_d, 5.0);
    double el_rad     = el_clamped * (M_PI / 180.0);
    double sin_el     = sin(el_rad);
    double cos_el     = cos(el_rad);

    double sigma_mp = 0.13 + 0.53 * exp(-el_clamped / 10.0);
    if (el_clamped < 15.0) sigma_mp += 0.60 * (15.0 - el_clamped);

    double cn0 = clamp_d(cn0_dbhz, 30.0, 55.0);
    double var_noise = 0.0625 * pow(10.0, (45.0 - cn0) / 10.0);
    if (cn0 < 41.0) var_noise *= pow(10.0, (41.0 - cn0) / 5.0);

    double var_warmup = 0.0;
    if (adr_valid && lock_time_ms < 30000U) {
        double lock_sec = max_d(1.0, (double)lock_time_ms * 0.001);
        var_warmup = 1.5 * ((30.0 / lock_sec) - 1.0);
    }
    double var_air   = (sigma_mp * sigma_mp) + var_noise + var_warmup;
    double var_tropo = (0.12 * 1.001) * (0.12 * 1.001) / (0.002001 + sin_el * sin_el);

    double var_uire = 0.0;
    double var_flt  = 0.0;
    if (has_beta2 && beta2_flt_var > 0.0 && beta2_uire_var > 0.0) {
        var_flt  = beta2_flt_var;
        var_uire = beta2_uire_var;
    } else {
        double sin_z_prime = 0.9479801 * cos_el;
        double f_pp_sq     = 1.0 / max_d(0.1, 1.0 - sin_z_prime * sin_z_prime);
        var_uire = 2.25 * f_pp_sq;
        var_flt  = (udre_var > 0.0) ? udre_var : (is_sbas ? 12.0 : 4.0);
    }

    double var_total = var_flt + var_uire + var_tropo + var_air;
    if (out_sigma_m) *out_sigma_m = sqrt(var_total);
    if (out_weight)    *out_weight    = 1.0 / max_d(0.5, var_total);
}
