#include "ephemeris_math_c.h"
#include "waas_integrity_c.h"
#include "waas_protection_c.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

int band2_igp_idx(int lat, int lon) {
    int c = (lon + 100) / 5;
    int idx = 0;
    for (int k = 0; k < c; ++k) {
        int clon = -100 + k * 5;
        bool mid = ((k & 1) == 0);
        bool n85 = (((clon + 180) % 90 + 90) % 90 == 0);
        idx += 23 + (mid ? 4 : 0) + (n85 ? 1 : 0);
    }
    if ((c & 1) == 0) idx += 2;
    return idx + (lat + 55) / 5;
}

void init_valid_beta2_geo(l1if_c_waas_geo_state_t* geo, double tow) {
    l1if_c_waas_geo_state_init(geo);
    geo->has_mask = true;
    geo->iodp = 1U;
    geo->t_lat = 2U;
    geo->mt7_tow = tow - 5.0;
    geo->slot_to_prn[1] = 7U;
    geo->slot_to_prn[2] = 131U;

    geo->mt10.valid = true;
    geo->mt10.t_rec = tow - 10.0;
    geo->mt10.b_rrc = 0.02;
    geo->mt10.c_ltc_lsb = 0.01;
    geo->mt10.c_ltc_v1 = 0.001;
    geo->mt10.i_ltc_v1 = 60.0;
    geo->mt10.c_ltc_v0 = 0.02;
    geo->mt10.tau_ltc = 30.0;
    geo->mt10.c_geo_lsb = 0.01;
    geo->mt10.c_geo_v = 0.001;
    geo->mt10.i_geo = 60.0;
    geo->mt10.c_iono_step = 0.01;
    geo->mt10.i_iono = 30.0;
    geo->mt10.c_iono_ramp = 0.0005;
    geo->mt10.rss_udre = true;
    geo->mt10.rss_iono = false;
    geo->mt10.c_covariance = 0.2;

    for (int s = 1; s <= 2; ++s) {
        geo->fast[s].valid = true;
        geo->fast[s].prc_m = 1.5;
        geo->fast[s].rrc_mps = 0.002;
        geo->fast[s].dt_rrc = 6.0;
        geo->fast[s].t_of = tow - 4.0;
        geo->fast[s].udrei = 4U;
        geo->fast[s].iodf = 1U;
        geo->fast[s].ai = 3U;

        geo->mt28[s].valid = true;
        geo->mt28[s].iodp = 1U;
        geo->mt28[s].scale_exp = 5U;
        geo->mt28[s].e[0][0] = 1.0;
        geo->mt28[s].e[1][1] = 1.0;
        geo->mt28[s].e[2][2] = 1.0;
        geo->mt28[s].e[3][3] = 1.0;
        geo->mt28[s].t_rec = tow - 5.0;
    }

    geo->ltc[7].valid = true;
    geo->ltc[7].iode = 42U;
    geo->ltc[7].vel_code = 1U;
    geo->ltc[7].dx_m = 0.4;
    geo->ltc[7].dvx_mps = 0.001;
    geo->ltc[7].t0_tod = std::fmod(tow, 86400.0) - 20.0;
    geo->ltc[7].t_rec = tow - 10.0;

    // Populate band 2 5x5 cell [35,40] x [-100,-95]
    auto& bm = geo->mt18[2];
    bm.valid = true; bm.band = 2U; bm.iodi = 1U; bm.t_rec = tow - 20.0;
    int bits[4] = {band2_igp_idx(35, -100), band2_igp_idx(40, -100),
                   band2_igp_idx(35, -95),  band2_igp_idx(40, -95)};
    auto& b26 = geo->mt26[2][0];
    b26.valid = true; b26.band = 2U; b26.block = 0U; b26.iodi = 1U; b26.t_rec = tow - 10.0;
    for (int k = 0; k < 4; ++k) {
        bm.mask[bits[k]] = 1U;
        b26.delay_m[k] = 2.0;
        b26.givei[k] = 4U;
    }
}

void test_sigma_flt_and_uire_variants() {
    l1if_c_waas_deg_t deg{};
    deg.b_rrc = 0.02; deg.c_ltc_lsb = 0.01; deg.c_ltc_v1 = 0.002; deg.i_ltc_v1 = 50.0;
    deg.c_ltc_v0 = 0.03; deg.tau_ltc = 30.0;
    deg.c_iono_step = 0.01; deg.i_iono = 30.0; deg.c_iono_ramp = 0.001;

    assert(l1if_c_waas_compute_sigma_flt_var(1.0, 1.0, nullptr, 1U, 1U, 1.0, 5.0, 6.0, 0U, 10.0, 100.0, 90.0) == 0.0);
    assert(l1if_c_waas_compute_sigma_uire_var(1.0, 45.0, nullptr, 10.0) == 0.0);

    // vel_code=1: dt0 < 0, 0 <= dt0 <= i_ltc_v1, dt0 > i_ltc_v1; linear (rss_udre=false) vs rss_udre=true
    deg.rss_udre = false;
    double v_lin = l1if_c_waas_compute_sigma_flt_var(1.0, 1.2, &deg, 3U, 1U, 1.0, 5.0, 6.0, 1U, 10.0, 80.0, 100.0);
    assert(v_lin > 1.0);
    double v_over = l1if_c_waas_compute_sigma_flt_var(1.0, 1.2, &deg, 3U, 3U, 1.0, -1.0, 0.0, 1U, 10.0, 200.0, 100.0);
    assert(v_over > 1.0);
    deg.rss_udre = true;
    double v_rss = l1if_c_waas_compute_sigma_flt_var(0.0, 0.0, &deg, 0U, 1U, 0.0, 5.0, 0.0, 1U, 10.0, 120.0, 100.0);
    assert(v_rss > 0.0);

    // vel_code=0 with tau_ltc == 0 and tau_ltc > 0 (dt_ltc_rec_s <= 0)
    deg.tau_ltc = 0.0;
    assert(l1if_c_waas_compute_sigma_flt_var(1.0, 1.0, &deg, 3U, 1U, 1.0, 5.0, 0.0, 0U, -2.0, 100.0, 90.0) > 0.0);
    deg.tau_ltc = 30.0;
    assert(l1if_c_waas_compute_sigma_flt_var(1.0, 1.0, &deg, 3U, 1U, 1.0, 5.0, 6.0, 0U, -2.0, 100.0, 90.0) > 0.0);

    // UIRE: low el clamp, rss_iono=true vs false, i_iono=0, dt_iono <= 0, uive_var <= 0
    deg.rss_iono = true;
    deg.i_iono = 0.0;
    assert(l1if_c_waas_compute_sigma_uire_var(0.5, 2.0, &deg, -1.0) > 0.0);
    deg.rss_iono = false;
    deg.i_iono = 30.0;
    assert(l1if_c_waas_compute_sigma_uire_var(0.0, 45.0, &deg, 65.0) > 0.0);
}

void test_geo_and_sbas_beta2_guards() {
    const double tow = 200000.0;
    l1if_c_waas_geo_state_t geo{};
    l1if_c_waas_beta2_eval_t ev{};
    init_valid_beta2_geo(&geo, tow);

    // GPS Beta-2 null/PRN/LTC/IODE/age guards
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, nullptr));
    assert(!l1if_c_waas_evaluate_geo_beta2(nullptr, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 0U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 33U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 99, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.ltc[7].valid = false;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    init_valid_beta2_geo(&geo, tow);
    geo.ltc[7].t_rec = tow + 10.0; // future LTC
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));

    // prep_beta2_common_c guards: !has_mask, !mt10.valid, MT0 active vs expired, MT10 future/stale, PRN missing
    init_valid_beta2_geo(&geo, tow);
    geo.has_mask = false;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    init_valid_beta2_geo(&geo, tow);
    geo.mt10.valid = false;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    init_valid_beta2_geo(&geo, tow);
    geo.mt0_tow = tow - 30.0; // active MT0 blocks
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt0_tow = tow - 120.0; // expired MT0 allows
    assert(l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt10.t_rec = tow + 10.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt10.t_rec = tow - 300.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    init_valid_beta2_geo(&geo, tow);
    geo.ltc[9].valid = true; geo.ltc[9].t_rec = tow - 5.0; // PRN 9 not in mask
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 9U, -1, tow, 37.5, -97.5, 0.0, 90.0, &ev));

    // FC guards (udrei>=14, t_of<=0, dt_fc<-2, no MT7, stale MT7, future MT7), MT28 vs MT27 fallback, low el
    init_valid_beta2_geo(&geo, tow);
    geo.fast[1].udrei = 14U;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.fast[1].udrei = 4U; geo.fast[1].t_of = 0.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.fast[1].t_of = tow + 5.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.fast[1].t_of = tow + 1.0; // dt_fc = -1.0 (allowed, clamped to 0)
    geo.mt7_tow = 0.0;            // no MT7 -> ai_eff = 15, t_lat = 0
    assert(l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 23.27, -97.5, 0.0, 3.0, &ev));
    geo.mt7_tow = tow + 10.0;     // future MT7 -> has_mt7 false
    assert(l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt7_tow = tow - 300.0;    // stale MT7 -> has_mt7 false
    assert(l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));

    // MT28 invalid/iodp mismatch/future/stale -> fails without MT27, succeeds with MT27 fallback
    init_valid_beta2_geo(&geo, tow);
    geo.mt28[1].valid = false;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt28[1].valid = true; geo.mt28[1].iodp = 2U;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt28[1].iodp = 1U; geo.mt28[1].t_rec = tow + 10.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt28[1].t_rec = tow - 300.0;
    assert(!l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt27_count = 1U;
    geo.mt27[0].valid = true; geo.mt27[0].t_rec = tow - 5.0; geo.mt27[0].delta_udre_out_idx = 3U;
    assert(l1if_c_waas_evaluate_geo_beta2(&geo, 7U, 42, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(std::fabs(ev.delta_udre - 1.5) < 1e-9);

    // SBAS Beta-2 guards & rss_udre=false, ai_eff=0, dt_fc<=0, dt_geo<0, dt_geo>i_geo, iodf=3, dt_rrc=0
    init_valid_beta2_geo(&geo, tow);
    const uint32_t tod_u = static_cast<uint32_t>(std::fmod(tow, 86400.0));
    assert(!l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u, 2U, tow, 37.5, -97.5, 0.0, 90.0, nullptr));
    assert(!l1if_c_waas_evaluate_sbas_beta2(nullptr, 131U, tod_u, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_sbas_beta2(&geo, 32U, tod_u, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_sbas_beta2(&geo, 159U, tod_u, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u, 15U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(!l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u - 400U, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));

    geo.mt10.rss_udre = false;
    assert(l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u + 30U, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    assert(ev.valid && ev.sigma_flt_var_m2 > 0.0);
    geo.fast[2].ai = 0U; geo.fast[2].iodf = 3U; geo.fast[2].dt_rrc = 0.0; geo.fast[2].t_of = tow + 1.0;
    geo.mt7_tow = 0.0; // no MT7 -> t_lat = 0, ai_eff = 15
    assert(l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u - 100U, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
    geo.mt7_tow = tow - 5.0; geo.fast[2].ai = 0U;
    assert(l1if_c_waas_evaluate_sbas_beta2(&geo, 131U, tod_u - 100U, 2U, tow, 37.5, -97.5, 0.0, 90.0, &ev));
}

void test_alert_limits_and_protection_levels() {
    l1if_c_waas_pl_t pl{};
    l1if_c_waas_evaluate_alert_limits(20.0, 20.0, true, false, true, nullptr);
    l1if_c_waas_evaluate_alert_limits(20.0, 20.0, false, false, true, &pl);
    assert(!pl.valid);
    l1if_c_waas_evaluate_alert_limits(NAN, 20.0, true, false, true, &pl);
    assert(!pl.valid);
    l1if_c_waas_evaluate_alert_limits(20.0, INFINITY, true, false, true, &pl);
    assert(!pl.valid);
    l1if_c_waas_evaluate_alert_limits(0.0, 20.0, true, false, true, &pl);
    assert(!pl.valid);
    l1if_c_waas_evaluate_alert_limits(20.0, -1.0, true, false, true, &pl);
    assert(!pl.valid);

    // Beta-1 only -> LNAV (not beta2/beta3)
    l1if_c_waas_evaluate_alert_limits(20.0, 20.0, false, true, true, &pl);
    assert(pl.valid && pl.hpl_sbas_valid && !pl.beta2_valid && pl.phase_of_flight == L1IF_WAAS_PHASE_LNAV);

    // Protection level guards: NULL, <4, colocated SV (r < 1), singular geometry, tiny sigma clamp
    double sx[5] = {2.5e7, 1.5e7, 1.5e7, 1.5e7, 0.0};
    double sy[5] = {0.0, 2.0e7, -1.0e7, -1.0e7, 0.0};
    double sz[5] = {0.0, 0.0, 1.7e7, -1.7e7, 0.0};
    double sig[5] = {1e-5, 1.0, 1.0, 1.0, 1.0};
    l1if_c_waas_compute_protection_levels(sx, sy, sz, sig, 4U, 0, 0, 0, 0, 0, true, false, true, nullptr);
    l1if_c_waas_compute_protection_levels(sx, sy, sz, sig, 3U, 0, 0, 0, 0, 0, true, false, true, &pl);
    assert(!pl.valid);
    l1if_c_waas_compute_protection_levels(nullptr, sy, sz, sig, 4U, 0, 0, 0, 0, 0, true, false, true, &pl);
    l1if_c_waas_compute_protection_levels(sx, nullptr, sz, sig, 4U, 0, 0, 0, 0, 0, true, false, true, &pl);
    l1if_c_waas_compute_protection_levels(sx, sy, nullptr, sig, 4U, 0, 0, 0, 0, 0, true, false, true, &pl);
    l1if_c_waas_compute_protection_levels(sx, sy, sz, nullptr, 4U, 0, 0, 0, 0, 0, true, false, true, &pl);
    l1if_c_waas_compute_protection_levels(sx, sy, sz, sig, 4U, 0, 0, 0, 0, 0, false, false, false, &pl);

    // Colocated 5th SV (r < 1) skipped + tiny sigma clamped to 1e-4
    l1if_c_waas_compute_protection_levels(sx, sy, sz, sig, 5U, 0, 0, 0, 0, 0, true, false, true, &pl);
    assert(pl.valid && pl.beta3_valid);

    // Singular geometry (4 identical SVs -> solve_4x4 fails)
    double same_x[4] = {2e7, 2e7, 2e7, 2e7};
    double same_y[4] = {1e7, 1e7, 1e7, 1e7};
    double same_z[4] = {1e7, 1e7, 1e7, 1e7};
    l1if_c_waas_compute_protection_levels(same_x, same_y, same_z, sig, 4U, 0, 0, 0, 0, 0, true, false, true, &pl);
    assert(!pl.valid);
}

} // namespace

int main() {
    test_sigma_flt_and_uire_variants();
    test_geo_and_sbas_beta2_guards();
    test_alert_limits_and_protection_levels();

    std::printf("[PASS] test_waas_protection_ext\n");
    return 0;
}
