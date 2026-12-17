#include "ephemeris_math_c.h"
#include "obs_preprocessor_c.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

void test_sagnac_and_medians() {
    // Sagnac range sanity check (earth rotation shifts range slightly vs Euclidean)
    const double r_sag = l1if_c_sagnac_range_m(20000000.0, 15000000.0, 10000000.0,
                                               6378137.0, 0.0, 0.0);
    assert(r_sag > 2.0e7 && r_sag < 2.5e7);

    // l1if_c_median_wrapped_tow: NULL, n == 0, n > 64 cap, +week wrap, -week wrap
    assert(l1if_c_median_wrapped_tow(nullptr, 5U, 1234.0) == 1234.0);
    const double single[1] = {100.0};
    assert(l1if_c_median_wrapped_tow(single, 0U, 555.0) == 555.0);

    // med >= 604800.0 wraps back to [0, ...)
    const double hi_wrap[3] = {1.0, 2.0, 3.0};
    const double med_hi = l1if_c_median_wrapped_tow(hi_wrap, 3U, 604799.0);
    assert(std::fabs(med_hi - 2.0) < 1e-9);

    // med < 0.0 wraps up to < 604800.0
    const double lo_wrap[3] = {604797.0, 604798.0, 604799.0};
    const double med_lo = l1if_c_median_wrapped_tow(lo_wrap, 3U, 1.0);
    assert(std::fabs(med_lo - 604798.0) < 1e-9);

    // Clamp n > 64 in l1if_c_median_wrapped_tow
    double big_tow[70];
    for (int i = 0; i < 70; ++i) big_tow[i] = 1000.0 + static_cast<double>(70 - i);
    const double med_big_tow = l1if_c_median_wrapped_tow(big_tow, 70U, 1000.0);
    assert(med_big_tow >= 1030.0 && med_big_tow <= 1045.0);

    // l1if_c_median_double: NULL, n == 0, duplicates, unsorted, n > 64 cap
    assert(l1if_c_median_double(nullptr, 4U) == 0.0);
    assert(l1if_c_median_double(single, 0U) == 0.0);
    assert(l1if_c_median_double(single, 1U) == 100.0);
    const double dup_vals[5] = {5.0, 2.0, 2.0, 9.0, 1.0};
    assert(l1if_c_median_double(dup_vals, 5U) == 2.0);
    double big_dbl[70];
    for (int i = 0; i < 70; ++i) big_dbl[i] = static_cast<double>(64 - i);
    assert(l1if_c_median_double(big_dbl, 70U) == 33.0);
}

void test_waas_mt9_age_valid() {
    // Nominal valid and invalid age
    assert(l1if_c_waas_mt9_age_valid(10000.0, 9950U));
    assert(!l1if_c_waas_mt9_age_valid(10000.0, 9500U));

    // tod < 0.0 wraparound (med_rx_gps < 0.125 s => tod = 86399.925 s)
    assert(l1if_c_waas_mt9_age_valid(0.05, 86390U));

    // mt9_age > +43200 s wrap (tod = 86380, toa = 20 => age = -40 s)
    assert(l1if_c_waas_mt9_age_valid(86380.125, 20U));

    // mt9_age < -43200 s wrap (tod = 20, toa = 86380 => age = +40 s)
    assert(l1if_c_waas_mt9_age_valid(20.125, 86380U));

    // Stale across midnight rollover
    assert(!l1if_c_waas_mt9_age_valid(86380.125, 500U));
}

void test_compute_obs_weight_branches() {
    double xu = 0.0, yu = 0.0, zu = 0.0;
    const double lat = 40.0, lon = -105.0;
    l1if_c_lla_to_ecef(lat, lon, 1600.0, &xu, &yu, &zu);

    // Overhead SV (~90 deg elevation) and near-horizon SV (< 5 deg elevation)
    double sv_hi_x = xu * 4.0, sv_hi_y = yu * 4.0, sv_hi_z = zu * 4.0;
    double sv_lo_x = 0.0, sv_lo_y = 0.0, sv_lo_z = 0.0;
    l1if_c_lla_to_ecef(lat + 30.0, lon, 20000000.0, &sv_lo_x, &sv_lo_y, &sv_lo_z);
    // Construct a very low elevation (< 5 deg) SV near local tangent plane
    const double phi = lat * (3.14159265358979323846 / 180.0);
    const double lam = lon * (3.14159265358979323846 / 180.0);
    const double ex = -std::sin(lam), ey = std::cos(lam), ez = 0.0;
    const double ux = std::cos(phi) * std::cos(lam), uy = std::cos(phi) * std::sin(lam), uz = std::sin(phi);
    sv_lo_x = xu + 2.0e7 * ex + 5.0e5 * ux;
    sv_lo_y = yu + 2.0e7 * ey + 5.0e5 * uy;
    sv_lo_z = zu + 2.0e7 * ez + 5.0e5 * uz;

    double sig = 0.0, w = 0.0;

    // C/N0 < 30 (clamped to 30, < 41 boost), low elevation (< 15), adr_valid == false, fallback GPS
    l1if_c_compute_obs_weight(sv_lo_x, sv_lo_y, sv_lo_z, xu, yu, zu, lat, lon,
                              false, 25.0, false, 0U, false, 0.0, 0.0, 0.0, &sig, &w);
    assert(sig > 5.0 && w > 0.0 && w < 0.1);

    // C/N0 > 55 (clamped to 55), high elevation, adr_valid == true, lock_time_ms < 30000 (< 1000 & mid)
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              false, 60.0, true, 500U, false, 0.0, 0.0, 0.0, &sig, &w);
    const double sig_warm = sig;
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              false, 50.0, true, 15000U, false, 0.0, 0.0, 0.0, &sig, &w);
    assert(sig < sig_warm);

    // Mature lock (>= 30000 ms), Beta-2 valid with tiny variances (< 0.5 floor on weight)
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              false, 52.0, true, 40000U, true, 0.05, 0.05, 0.0, &sig, &w);
    assert(sig > 0.0 && std::fabs(w - 2.0) < 1e-9);

    // Beta-2 partial-invalid guards: beta2_flt_var <= 0, and beta2_uire_var <= 0
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              false, 45.0, true, 40000U, true, 0.0, 0.5, 2.0, &sig, &w);
    assert(sig > 1.0 && w > 0.0);
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              true, 45.0, true, 40000U, true, 0.5, 0.0, 0.0, &sig, &w);
    assert(sig > 3.0 && w > 0.0);

    // NULL output pointer guards
    l1if_c_compute_obs_weight(sv_hi_x, sv_hi_y, sv_hi_z, xu, yu, zu, lat, lon,
                              true, 45.0, false, 0U, false, 0.0, 0.0, 1.5, nullptr, nullptr);
}

} // namespace

int main() {
    test_sagnac_and_medians();
    test_waas_mt9_age_valid();
    test_compute_obs_weight_branches();

    std::printf("[PASS] test_obs_preprocessor_ext\n");
    return 0;
}
