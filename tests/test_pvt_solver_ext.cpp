#include "ephemeris_math_c.h"
#include "pvt_solver_c.h"
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdio>

namespace {

void test_snap_waas_tx() {
    const double rx_est = 200000.0;
    const double rho_hat = 38000000.0;
    const double atmos_m = 12.0;
    const double sub_ms = 0.35;
    const double clk_old = 1.0e-6;
    const double clk_new = 1.2e-6;

    // First compute expected snapped tx with out_new_tx and out_pr_delta_m populated
    double new_tx = 0.0, pr_delta = 0.0;
    const double old_wrong = rx_est - 0.100; // far from true ~0.1267 s travel time => snaps!
    const double snapped = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, old_wrong,
                                                   sub_ms, clk_old, clk_new, &new_tx, &pr_delta);
    assert(std::fabs(snapped - new_tx) < 1e-12);
    assert(std::fabs(snapped - old_wrong) > 1e-3);
    const double exp_delta = ((old_wrong - new_tx) + (clk_new - clk_old)) * L1IF_C_MPS;
    assert(std::fabs(pr_delta - exp_delta) < 1e-3);

    // Snap path with NULL output pointers
    const double snapped_null = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, old_wrong,
                                                        sub_ms, clk_old, clk_new, nullptr, nullptr);
    assert(std::fabs(snapped_null - snapped) < 1e-12);

    // No-snap path (old_tx already equals snapped value) with non-NULL and NULL output pointers
    pr_delta = 999.0;
    const double kept = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, snapped,
                                                sub_ms, clk_old, clk_new, &new_tx, &pr_delta);
    assert(std::fabs(kept - snapped) < 1e-12 && pr_delta == 0.0);
    const double kept_null = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, snapped,
                                                     sub_ms, clk_old, clk_new, nullptr, nullptr);
    assert(std::fabs(kept_null - snapped) < 1e-12);
}

void test_wls_normal_eq_and_dops_edge_cases() {
    double HT_H[4][4]{}, HT_dy[4]{};
    const double sx[5] = {2.5e7, 1.5e7, 1.5e7, 1.5e7, 0.0};
    const double sy[5] = {0.0, 2.0e7, -1.0e7, -1.0e7, 0.0};
    const double sz[5] = {0.0, 0.0, 1.7e7, -1.7e7, 0.0};
    const double pr[5] = {2.5e7, 2.5e7, 2.5e7, 2.5e7, 0.0};
    const double w[5]  = {1.0, 1.0, 1.0, 1.0, 1.0};

    // NULL and n == 0 guards on l1if_c_pvt_accum_wls_normal_eq
    l1if_c_pvt_accum_wls_normal_eq(nullptr, sy, sz, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, nullptr, sz, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, nullptr, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, nullptr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, nullptr, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, w, 0U, 0, 0, 0, 0, HT_H, HT_dy);
    assert(HT_H[3][3] == 0.0);

    // Colocated 5th SV (rho_hat < 1.0) skipped cleanly; 4 valid SVs accumulated
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, w, 5U, 0.0, 0.0, 0.0, 0.0, HT_H, HT_dy);
    assert(std::fabs(HT_H[3][3] - 4.0) < 1e-9);

    // DOP guards: NULL, n == 0, singular (<4 SVs), degenerate high-DOP (tr_xyz >= 10000), valid + NULL outputs
    double pdop = 0.0, hdop = 0.0, vdop = 0.0;
    assert(!l1if_c_pvt_compute_dops(nullptr, sy, sz, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, nullptr, sz, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, nullptr, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, sz, 0U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, sz, 3U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));

    // Nearly identical SVs -> solvable but tr_xyz >= 10000.0 rejected
    const double dx_bad[4] = {2.0e7, 2.0e7, 2.0e7, 2.0e7 + 5.0e4};
    const double dy_bad[4] = {0.0,   1.0e5, 0.0,   5.0e4};
    const double dz_bad[4] = {0.0,   0.0,   1.0e5, 5.0e4};
    assert(!l1if_c_pvt_compute_dops(dx_bad, dy_bad, dz_bad, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));

    // Valid geometry with colocated 5th SV (r < 1.0 skipped) + both non-NULL and NULL output pointers
    assert(l1if_c_pvt_compute_dops(sx, sy, sz, 5U, 0.0, 0.0, 0.0, 0.0, 0.0, &pdop, &hdop, &vdop));
    assert(pdop > 0.0 && hdop > 0.0 && vdop > 0.0);
    assert(l1if_c_pvt_compute_dops(sx, sy, sz, 4U, 0.0, 0.0, 0.0, 0.0, 0.0, nullptr, nullptr, nullptr));
}

void test_raim_eval_waas_and_gps_clamps() {
    const double sx[4] = {2.5e7, 1.5e7, 1.5e7, 1.5e7};
    const double sy[4] = {0.0, 2.0e7, -1.0e7, -1.0e7};
    const double sz[4] = {0.0, 0.0, 1.7e7, -1.7e7};
    double pr[4]{};
    for (int i = 0; i < 4; ++i) {
        double r = std::sqrt(sx[i]*sx[i] + sy[i]*sy[i] + sz[i]*sz[i]);
        pr[i] = r;
    }
    pr[2] += 25.0; // Inject 25 m fault on SV index 2

    const double w[4] = {1.0, 1.0, 1.0, 1.0};
    // Exercise clamp_d low (< lo), mid, and high (> hi) for both WAAS Beta-2 and GPS limits
    const double sig[4] = {0.5, 2.5, 10.0, 20.0};
    double max_norm = 0.0, wsse = 0.0;
    size_t worst = 99U;

    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, true, &max_norm, &wsse, &worst);
    assert(worst == 2U && max_norm > 1.0 && wsse > 500.0);

    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, false, &max_norm, &wsse, &worst);
    assert(worst == 2U && max_norm >= 1.0);

    // NULL optional outputs
    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, false, nullptr, nullptr, nullptr);
}

} // namespace

int main() {
    test_snap_waas_tx();
    test_wls_normal_eq_and_dops_edge_cases();
    test_raim_eval_waas_and_gps_clamps();

    std::printf("[PASS] test_pvt_solver_ext\n");
    return 0;
}
