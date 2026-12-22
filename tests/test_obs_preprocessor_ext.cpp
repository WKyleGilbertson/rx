#include "constellation_c.h"
#include "ephemeris_math_c.h"
#include "nav_ekf_c.h"
#include "nav_pvt_c.h"
#include "obs_preprocessor_c.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

extern "C" void l1if_c_obs_apply_waas_and_weights(l1if_c_prep_epoch_t *prep,
                                                  double ref_lat, double ref_lon) {
    if (!prep) return;
    prep->num_sats = static_cast<int>(prep->n);
    prep->num_waas = 0;
    for (size_t i = 0; i < prep->n; ++i) {
        if (prep->clean_obs[i].is_sbas) prep->num_waas++;
    }
    prep->clean_gps_sats = prep->num_sats - prep->num_waas;
    if (prep->n < 4U || prep->clean_gps_sats < 4) return;
    for (size_t i = 0; i < prep->n; ++i) {
        l1if_c_compute_obs_weight(
            prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
            prep->xu, prep->yu, prep->zu, ref_lat, ref_lon,
            prep->clean_obs[i].is_sbas, prep->clean_obs[i].cn0_dbhz,
            prep->clean_obs[i].adr_valid, prep->clean_obs[i].lock_time_ms,
            false, -1.0, -1.0, -1.0, &prep->sigma_sat[i], &prep->w_sat[i]);
    }
    prep->valid = true;
}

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

l1if_c_sat_obs_t make_c_gps_obs(int prn, double az_deg, double el_deg,
                                double rx_x, double rx_y, double rx_z,
                                double lat_deg, double lon_deg, double t_rx,
                                double pr_fault_m = 0.0) {
    const double d2r = 3.14159265358979323846 / 180.0;
    const double phi = lat_deg * d2r, lam = lon_deg * d2r;
    const double az = az_deg * d2r, el = el_deg * d2r;
    const double ec = std::cos(el) * std::sin(az), nc = std::cos(el) * std::cos(az), uc = std::sin(el);
    const double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    const double ux = -sl * ec - sp * cl * nc + cp * cl * uc;
    const double uy =  cl * ec - sp * sl * nc + cp * sl * uc;
    const double uz =            cp * nc      + sp * uc;
    const double gps_r = 26561603.0;
    const double b = rx_x * ux + rx_y * uy + rx_z * uz;
    const double c = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - gps_r * gps_r;
    const double rng = -b + std::sqrt(b * b - c);
    const double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    l1if_c_gps_ephem_t e{};
    e.prn = prn; e.is_valid = true; e.is_verified = true; e.week_number = 2400U;
    e.toc = static_cast<uint32_t>(t_rx); e.toe = static_cast<uint32_t>(t_rx);
    e.sqrta = std::sqrt(gps_r); e.i0 = 3.14159265358979323846 * 0.5;
    e.m0 = std::asin(std::clamp(pz / gps_r, -1.0, 1.0));
    e.omega0 = std::atan2(py, px) + L1IF_OMEGA_E_DOT * static_cast<double>(e.toe);

    l1if_c_ephem_t me{};
    l1if_c_gps_to_math_ephem(&e, &me);
    double t_tx = t_rx - 0.070;
    for (int k = 0; k < 5; ++k) {
        double sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0;
        l1if_c_compute_sat_pos_clock(&me, t_tx, &sx, &sy, &sz, &clk);
        double rho = l1if_c_sagnac_range_m(sx, sy, sz, rx_x, rx_y, rx_z);
        double atm = l1if_c_compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx);
        t_tx = t_rx - (rho + atm) / L1IF_C_MPS + clk;
    }

    l1if_c_sat_obs_t so{};
    so.prn = prn; so.tx_time_sec = t_tx - (pr_fault_m / L1IF_C_MPS);
    so.cn0_dbhz = 45.0; so.lock_time_ms = 60000U; so.adr_valid = true; so.eph = e;
    return so;
}

bool prep_has_prn(const l1if_c_prep_epoch_t& p, int prn) {
    for (size_t i = 0; i < p.n; ++i) if (p.clean_obs[i].prn == prn) return true;
    return false;
}

double prep_sigma_for_prn(const l1if_c_prep_epoch_t& p, int prn) {
    for (size_t i = 0; i < p.n; ++i) if (p.clean_obs[i].prn == prn) return p.sigma_sat[i];
    return -1.0;
}

void test_nav_obs_prep_high_pdop_and_5sv_retention() {
    const double lat = 39.9778, lon = -105.1319, alt = 1626.0, t_rx = 200000.0;
    l1if_c_iono_page_t empty_iono{};
    l1if_c_constellation_commit_iono(&empty_iono);

    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    l1if_c_lla_to_ecef(lat, lon, alt, &rx_x, &rx_y, &rx_z);

    // Build 5 healthy GPS SVs: PRNs 1..4 in N/S plane, PRN 5 due East at 15 deg el
    l1if_c_sat_obs_t obs5[5] = {
        make_c_gps_obs(1,   0.0, 50.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(2,   0.0, 75.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(3, 180.0, 70.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(4, 180.0, 45.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(5,  90.0, 15.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
    };

    // Shift EKF +45 m East so PRNs 1..4 agree on med_clk_m while healthy PRN 5 diverges > 18 m
    const double lam = lon * (3.14159265358979323846 / 180.0);
    const double bias_x = rx_x + 45.0 * (-std::sin(lam));
    const double bias_y = rx_y + 45.0 * ( std::cos(lam));
    l1if_c_ekf_seed_t seed{};
    seed.x_ecef = bias_x; seed.y_ecef = bias_y; seed.z_ecef = rx_z;
    seed.rx_tow_sec = t_rx - 0.200;
    l1if_c_nav_ekf_t ekf{};
    l1if_c_nav_ekf_init(&ekf, &seed);

    l1if_c_pvt_sol_t fix{};
    fix.valid = true; fix.x_ecef = bias_x; fix.y_ecef = bias_y; fix.z_ecef = rx_z;
    fix.lat_deg = lat; fix.lon_deg = lon; fix.alt_m = alt;
    fix.rx_tow_sec = t_rx - 0.200;

    // 1. High PDOP (>= 6.0): pre-fit step detector must NOT drop healthy PRN 5
    l1if_c_prep_epoch_t prep{};
    fix.pdop = 6.0;
    l1if_c_obs_prepare(obs5, 5U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 5 && prep_has_prn(prep, 5));

    fix.pdop = 8.5;
    l1if_c_obs_prepare(obs5, 5U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 5 && prep_has_prn(prep, 5));

    // Low PDOP (< 6.0) with true +45 m fault on PRN 5 at unbiased EKF: step detector still rejects PRN 5
    seed.x_ecef = rx_x; seed.y_ecef = rx_y; seed.z_ecef = rx_z;
    l1if_c_nav_ekf_init(&ekf, &seed);
    fix.x_ecef = rx_x; fix.y_ecef = rx_y; fix.z_ecef = rx_z; fix.pdop = 2.0;
    l1if_c_sat_obs_t obs5_fault[5] = {
        obs5[0], obs5[1], obs5[2], obs5[3],
        make_c_gps_obs(5, 90.0, 45.0, rx_x, rx_y, rx_z, lat, lon, t_rx, +45.0)
    };
    l1if_c_obs_prepare(obs5_fault, 5U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 4 && !prep_has_prn(prep, 5));

    // 2. 5-deg elevation cull: keep 5 GPS SVs when marginal (relying on DO-229E weighting)
    l1if_c_sat_obs_t obs5_lo[5] = {
        obs5[0], obs5[1], obs5[2], obs5[3],
        make_c_gps_obs(5, 90.0, 3.0, rx_x, rx_y, rx_z, lat, lon, t_rx)
    };
    l1if_c_obs_prepare(obs5_lo, 5U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 5 && prep_has_prn(prep, 5));
    assert(prep_sigma_for_prn(prep, 5) > prep_sigma_for_prn(prep, 2));

    // 6 GPS SVs with 1 below 5 deg: culls the low-el SV down to 5 GPS
    l1if_c_sat_obs_t obs6_one_lo[6] = {
        obs5[0], obs5[1], obs5[2], obs5[3],
        make_c_gps_obs(5,  90.0,  3.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(6, 270.0, 50.0, rx_x, rx_y, rx_z, lat, lon, t_rx)
    };
    l1if_c_obs_prepare(obs6_one_lo, 6U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 5 && !prep_has_prn(prep, 5) && prep_has_prn(prep, 6));

    // 6 GPS SVs with 2 below 5 deg: culls only 1, preserving 5-GPS floor
    l1if_c_sat_obs_t obs6_two_lo[6] = {
        obs5[0], obs5[1], obs5[2], obs5[3],
        make_c_gps_obs(5,  90.0, 3.0, rx_x, rx_y, rx_z, lat, lon, t_rx),
        make_c_gps_obs(6, 270.0, 3.5, rx_x, rx_y, rx_z, lat, lon, t_rx)
    };
    l1if_c_obs_prepare(obs6_two_lo, 6U, &fix, &ekf, t_rx - 0.200, 0.0, &prep);
    assert(prep.valid && prep.clean_gps_sats == 5);
}

} // namespace

int main() {
    test_sagnac_and_medians();
    test_waas_mt9_age_valid();
    test_compute_obs_weight_branches();
    test_nav_obs_prep_high_pdop_and_5sv_retention();

    std::printf("[PASS] test_obs_preprocessor_ext\n");
    return 0;
}
