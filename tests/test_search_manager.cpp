#include "search_manager_c.h"
#include "ephemeris_math_c.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static l1if_c_ephem_t make_circular_eph(double m0_rad, double omega0_rad) {
    l1if_c_ephem_t e{};
    e.sqrta = 5153.6; e.ecc = 0.005; e.i0 = 0.96;
    e.omega0 = omega0_rad; e.omega = 0.2; e.m0 = m0_rad;
    e.omegaDot = -8.0e-9; e.toe = 300000U; e.toc = 300000U;
    return e;
}

static void test_tiered_pcs_scheduler() {
    assert(l1if_c_search_select_scan_scope(nullptr) == L1IF_PCS_SCOPE_NONE);

    /* Missing/stale Almanac -> Scope 2 (Wide Fallback) */
    l1if_c_pcs_sched_in_t in{};
    in.has_almanac = false; in.has_rx_pos = true; in.tracked_gps = 2; in.gps_slot_cap = 8;
    in.elapsed_sec = 5;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.elapsed_sec = 6;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);

    in.has_almanac = true; in.almanac_stale = true; in.tracked_gps = 5; in.elapsed_sec = 11;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.elapsed_sec = 12;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);
    in.tracked_gps = 7; in.elapsed_sec = 30;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);
    in.tracked_gps = 8;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);

    /* Fresh Almanac: Scope 0 when >= 7 GPS and no misses (topping off slot 8) */
    in = {};
    in.has_almanac = true; in.has_rx_pos = true; in.tracked_gps = 7; in.gps_slot_cap = 8;
    in.eligible_alm_cands = 3; in.elapsed_sec = 11;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.elapsed_sec = 12;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_FAST_ALM);

    /* Scope 1 on Scope 0 miss even with >= 7 GPS, or whenever tracked GPS < 7 */
    in.scope0_miss_cands = 1;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_DEEP_ALM);
    in.tracked_gps = 6; in.scope0_miss_cands = 0; in.elapsed_sec = 12;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_DEEP_ALM);
    in.tracked_gps = 4; in.elapsed_sec = 6;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_DEEP_ALM);
    /* Full 6/6 cap (<7 GPS, no open slot, no swap): gentler 45s warm-backup Scope 1 */
    in.tracked_gps = 6; in.gps_slot_cap = 6; in.swap_candidate_ready = false; in.elapsed_sec = 44;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.elapsed_sec = 45;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_DEEP_ALM);

    /* Full 8/8 GPS: idle unless proactive swap candidate is ready */
    in.tracked_gps = 8; in.gps_slot_cap = 8; in.swap_candidate_ready = false; in.elapsed_sec = 100;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.swap_candidate_ready = true; in.elapsed_sec = 24;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.elapsed_sec = 25;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_FAST_ALM);

    /* Exhausted predicted Almanac candidates -> Scope 2 fallback only if <7 & <cap */
    in.eligible_alm_cands = 0; in.tracked_gps = 5; in.gps_slot_cap = 7; in.elapsed_sec = 20;
    in.wide_elapsed_sec = 59;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);
    in.wide_elapsed_sec = 60;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);
    in.tracked_gps = 3; in.wide_elapsed_sec = 15;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);
    in.tracked_gps = 7; in.gps_slot_cap = 8; in.wide_elapsed_sec = 120;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_NONE);

    /* Bounds clamping on gps_slot_cap */
    in.has_almanac = false; in.tracked_gps = 0; in.gps_slot_cap = 0; in.elapsed_sec = 10;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);
    in.gps_slot_cap = 20; in.tracked_gps = 7; in.elapsed_sec = 30;
    assert(l1if_c_search_select_scan_scope(&in) == L1IF_PCS_SCOPE_WIDE);

    /* Per-candidate scope escalation & scope parameters */
    assert(l1if_c_search_cand_scope(L1IF_PCS_SCOPE_WIDE, 8, 0) == L1IF_PCS_SCOPE_WIDE);
    assert(l1if_c_search_cand_scope(L1IF_PCS_SCOPE_FAST_ALM, 7, 0) == L1IF_PCS_SCOPE_FAST_ALM);
    assert(l1if_c_search_cand_scope(L1IF_PCS_SCOPE_FAST_ALM, 6, 0) == L1IF_PCS_SCOPE_DEEP_ALM);
    assert(l1if_c_search_cand_scope(L1IF_PCS_SCOPE_FAST_ALM, 8, 1) == L1IF_PCS_SCOPE_DEEP_ALM);

    auto c0 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_FAST_ALM, 5, 32);
    assert(c0.scope == L1IF_PCS_SCOPE_FAST_ALM && c0.half_span_hz == 500.0 && c0.integration_ms == 5);
    auto c0_cap = l1if_c_search_scope_params(L1IF_PCS_SCOPE_FAST_ALM, 10, 32);
    assert(c0_cap.integration_ms == 6);
    auto c1 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, 5, 32);
    assert(c1.scope == L1IF_PCS_SCOPE_DEEP_ALM && c1.half_span_hz == 250.0 && c1.integration_ms == 20);
    auto c1_usr = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, 24, 32);
    assert(c1_usr.integration_ms == 24);
    auto c1_small = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, 1, 1);
    assert(c1_small.integration_ms == 2);
    auto c1_mid = l1if_c_search_scope_params(L1IF_PCS_SCOPE_DEEP_ALM, 5, 16);
    assert(c1_mid.integration_ms == 16);
    auto c2 = l1if_c_search_scope_params(L1IF_PCS_SCOPE_WIDE, 20, 32);
    assert(c2.scope == L1IF_PCS_SCOPE_WIDE && c2.half_span_hz == 10000.0 && c2.integration_ms == 5);

    /* Legacy trigger helper */
    assert(l1if_c_search_should_trigger_scan(true, false, 3, 6));
    assert(!l1if_c_search_should_trigger_scan(true, false, 5, 10));
    assert(l1if_c_search_should_trigger_scan(true, false, 6, 30));
    assert(l1if_c_search_should_trigger_scan(false, true, 4, 8));
    assert(l1if_c_search_should_trigger_scan(false, true, 6, 15));
    assert(!l1if_c_search_should_trigger_scan(false, true, 7, 30));
    assert(l1if_c_search_should_trigger_scan(false, false, 7, 20));
}

static void test_geom_scoring_and_cooldown_backoff() {
    double sc_low = 0.0, sc_rise_gap = 0.0, sc_set_dup = 0.0;
    const double trk_az[2] = { 10.0, 20.0 };
    assert(!l1if_c_search_score_candidate_geom(9.9, 190.0, 0.005, trk_az, 2, &sc_low));
    assert(l1if_c_search_score_candidate_geom(35.0, 195.0, 0.004, trk_az, 2, &sc_rise_gap));
    assert(l1if_c_search_score_candidate_geom(50.0, 15.0, -0.004, trk_az, 2, &sc_set_dup));
    assert(sc_rise_gap > sc_set_dup); /* 35 + 15 + 0.25*175 = 93.75 vs 50 + 0 + 0.25*5 = 51.25 */
    assert(l1if_c_search_score_candidate_geom(25.0, 350.0, 0.0, trk_az, 2, nullptr));
    assert(l1if_c_search_score_candidate_geom(25.0, 100.0, 0.0, nullptr, 0, &sc_low));

    /* Exponential cooldown backoff */
    assert(l1if_c_search_miss_cooldown_ms(0) == 0LL);
    assert(l1if_c_search_miss_cooldown_ms(1) == 15000LL);
    assert(l1if_c_search_miss_cooldown_ms(2) == 30000LL);
    assert(l1if_c_search_miss_cooldown_ms(3) == 60000LL);
    assert(l1if_c_search_miss_cooldown_ms(4) == 120000LL);
    assert(l1if_c_search_miss_cooldown_ms(5) == 240000LL);
    assert(l1if_c_search_miss_cooldown_ms(8) == 240000LL);
    assert(!l1if_c_search_prn_in_cooldown(0, 1, 50000));
    assert(l1if_c_search_prn_in_cooldown(10000, 0, 39999));
    assert(!l1if_c_search_prn_in_cooldown(10000, 0, 40000));
    assert(l1if_c_search_prn_in_cooldown(10000, 1, 24999));
    assert(!l1if_c_search_prn_in_cooldown(10000, 1, 25000));
    assert(!l1if_c_search_prn_in_cooldown(10000, 2, 5000));

    /* Targeted scoring & sorting */
    double sc = 0.0;
    int min_b = 0, max_b = 0;
    assert(!l1if_c_search_score_targeted_cand(9.5, 0.0, 0.0, true, &sc, &min_b, &max_b));
    assert(l1if_c_search_score_targeted_cand(30.0, 12000.0, 0.0, false, &sc, &min_b, &max_b));
    assert(max_b == 20 && sc > 40.0);
    assert(l1if_c_search_score_targeted_cand(30.0, -12000.0, 0.0, true, nullptr, &min_b, nullptr));
    assert(min_b == -20);

    l1if_c_scan_candidate_t scs[3] = {};
    scs[0].prn = 1; scs[0].score = 20.0;
    scs[1].prn = 2; scs[1].score = 80.0;
    scs[2].prn = 3; scs[2].score = 50.0;
    l1if_c_search_sort_scan_cands(nullptr, 3);
    l1if_c_search_sort_scan_cands(scs, 3);
    assert(scs[0].prn == 2 && scs[1].prn == 3 && scs[2].prn == 1);

    l1if_c_mined_candidate_t mcs[3] = {};
    mcs[0].prn = 4; mcs[0].score = 15.0;
    mcs[1].prn = 5; mcs[1].score = 90.0;
    mcs[2].prn = 6; mcs[2].score = 40.0;
    l1if_c_search_sort_mined_cands(nullptr, 3);
    l1if_c_search_sort_mined_cands(mcs, 3);
    assert(mcs[0].prn == 5 && mcs[1].prn == 6 && mcs[2].prn == 4);
}

static void test_proactive_setting_sv_swap() {
    l1if_c_tracked_sv_info_t ch[L1IF_SEARCH_MAX_CH]{};
    for (int i = 0; i < 7; ++i) {
        ch[i] = { static_cast<uint8_t>(i + 1), true, 90000U, true, 40.0, 0.002 };
    }
    ch[7] = { 135U, true, 90000U, true, 39.0, 0.0 };

    /* Two setting low-el SVs: CH 2 at 11.2 deg, CH 4 at 8.5 deg -> pick lowest (CH 4) */
    ch[2].el_deg = 11.2; ch[2].el_rate_dps = -0.003;
    ch[4].el_deg = 8.5;  ch[4].el_rate_dps = -0.004;
    ch[1].el_deg = 9.0;  ch[1].el_rate_dps = +0.004; /* rising -> never swap! */
    ch[3].el_deg = 7.0;  ch[3].el_rate_dps = -0.003; ch[3].tracked_ms = 20000U; /* young -> protect */

    assert(l1if_c_search_select_swap_victim(nullptr, 7, 7, false, true, 25.0, 100, 0) == -1);
    /* Hard floor 6: swaps at cap=6 when pvt_svs >= 6, blocked below 6 */
    assert(l1if_c_search_select_swap_victim(ch, 5, 6, false, true, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 5, 5, false, true, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 6, 6, false, true, 25.0, 100, 0) == 4);
    /* WAAS BETA0..BETA3 (7 GPS / 1 WAAS, cap=7) and WAAS OFF (cap=8): require pvt_svs >= gps_slot_cap */
    assert(l1if_c_search_select_swap_victim(ch, 6, 7, false, true, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, true, 18.5, 100, 0) == 4);
    assert(l1if_c_search_select_swap_victim(ch, 7, 8, false, true, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 8, 8, false, true, 25.0, 100, 50) == 4);
    /* Guard checks: free slot, no riser, low riser, cooldown < 30s, margin < 8 deg */
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, true,  true, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, false, 25.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, true, 16.0, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, true, 25.0, 100, 80) == -1);
    ch[4].active = false;
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, true, 18.5, 100, 0) == -1);
    assert(l1if_c_search_select_swap_victim(ch, 7, 7, false, true, 20.0, 100, 0) == 2);
}

static void test_core_prediction_and_slot_policies() {
    /* Eval TOW & freshness */
    double t1 = l1if_c_search_resolve_eval_tow(1766100000.0, 18, true,
                                               l1if_c_search_resolve_eval_tow(1766100000.0, 18, false, 0.0) + 5.0);
    assert(t1 > 0.0);
    assert(l1if_c_search_resolve_eval_tow(315964700.0, 0, true, 604790.0) >= 0.0);
    assert(l1if_c_search_eph_is_fresh(10000U, 0.0));
    assert(l1if_c_search_eph_is_fresh(10000U, 20000.0));
    assert(!l1if_c_search_eph_is_fresh(10000U, 30000.0));

    assert(l1if_c_search_alm_is_fresh(0U, 10000U, 340U, 10000.0));
    assert(l1if_c_search_alm_is_fresh(340U, 100000U, 340U, 200000.0));
    assert(!l1if_c_search_alm_is_fresh(338U, 100000U, 340U, 200000.0));
    assert(l1if_c_search_alm_is_fresh(1023U, 500000U, 1U, 10000.0) == false); /* > 7d across rollover */
    assert(l1if_c_search_alm_is_fresh(1023U, 500000U, 1024U, 10000.0));     /* week rollover fresh */
    assert(!l1if_c_search_alm_is_fresh(1020U, 100000U, 1U, 10000.0));       /* rolled stale */
    assert(!l1if_c_search_alm_is_fresh(5U, 100000U, 1022U, 10000.0));       /* future stale */

    /* Prediction with el_rate */
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    l1if_c_lla_to_ecef(40.0, -105.0, 1630.0, &rx_x, &rx_y, &rx_z);
    l1if_c_ephem_t eph = make_circular_eph(0.5, 1.2);
    double az = 0.0, el = 0.0, rate = 0.0, dop = 0.0;
    assert(!l1if_c_search_predict_az_el_rate_doppler(nullptr, 300000.0, rx_x, rx_y, rx_z, 40.0, -105.0, 0.0, &az, &el, &rate, &dop));
    assert(l1if_c_search_predict_az_el_rate_doppler(&eph, 300000.0, rx_x, rx_y, rx_z, 40.0, -105.0, 50.0, &az, &el, &rate, &dop));
    assert(std::isfinite(rate) && std::isfinite(dop));
    assert(l1if_c_search_predict_az_el_doppler(&eph, 300000.0, rx_x, rx_y, rx_z, 40.0, -105.0, 50.0, &az, &el, &dop));
    /* Zero range guard */
    double sx = 0.0, sy = 0.0, sz = 0.0, sc = 0.0;
    l1if_c_compute_sat_pos_clock(&eph, 300000.0, &sx, &sy, &sz, &sc);
    assert(!l1if_c_search_predict_az_el_doppler(&eph, 300000.0, sx, sy, sz, 0.0, 0.0, 0.0, &az, &el, &dop));

    /* Window cycle & GPS slot cap */
    assert(l1if_c_search_next_ms_window(2) == 3 && l1if_c_search_next_ms_window(3) == 5);
    assert(l1if_c_search_next_ms_window(5) == 10 && l1if_c_search_next_ms_window(10) == 16);
    assert(l1if_c_search_next_ms_window(16) == 20 && l1if_c_search_next_ms_window(20) == 2);
    assert(l1if_c_search_gps_slot_cap(0, 8) == 8 && l1if_c_search_gps_slot_cap(1, 6) == 7);
    assert(l1if_c_search_gps_slot_cap(2, 4) == 7 && l1if_c_search_gps_slot_cap(2, 5) == 7);
    assert(l1if_c_search_gps_slot_cap(4, 7) == 7);

    /* WAAS slot policy (7 GPS CH 0..6 + 1 WAAS CH 7), degraded eviction, handoff selection, code propagation */
    uint8_t prns[8] = {1, 2, 3, 4, 5, 6, 131, 133};
    bool act[8] = {true, true, true, true, true, true, true, true};
    int ech = -1; uint8_t eprn = 0;
    assert(l1if_c_search_check_waas_slot_policy(0, nullptr, act, 6, &ech, &eprn) == L1IF_SEARCH_EVICT_NONE);
    assert(l1if_c_search_check_waas_slot_policy(0, prns, act, 6, &ech, &eprn) == L1IF_SEARCH_EVICT_WAAS_OFF && ech == 6);
    prns[6] = 7; prns[7] = 8;
    assert(l1if_c_search_check_waas_slot_policy(0, prns, act, 8, &ech, &eprn) == L1IF_SEARCH_EVICT_NONE);
    assert(l1if_c_search_check_waas_slot_policy(1, prns, act, 8, &ech, &eprn) == L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS && ech == 7);
    assert(l1if_c_search_check_waas_slot_policy(4, prns, act, 8, &ech, &eprn) == L1IF_SEARCH_EVICT_GPS_CH7_FOR_WAAS && ech == 7);
    assert(l1if_c_search_check_waas_slot_policy(2, prns, act, 4, &ech, &eprn) == L1IF_SEARCH_EVICT_NONE);
    prns[7] = 133;
    assert(l1if_c_search_check_waas_slot_policy(2, prns, act, 7, &ech, &eprn) == L1IF_SEARCH_EVICT_NONE);
    assert(l1if_c_search_check_waas_slot_policy(4, prns, act, 7, &ech, &eprn) == L1IF_SEARCH_EVICT_NONE);
    prns[6] = 131;
    assert(l1if_c_search_check_waas_slot_policy(1, prns, act, 6, &ech, &eprn) == L1IF_SEARCH_EVICT_WAAS_NON_CH7 && ech == 6 && eprn == 131);
    assert(l1if_c_search_check_waas_slot_policy(4, prns, act, 6, &ech, &eprn) == L1IF_SEARCH_EVICT_WAAS_NON_CH7 && ech == 6 && eprn == 131);

    bool bm = false;
    assert(!l1if_c_search_eval_gps_degraded_evict(30000U, true, 3.0, -500.0, 0.0, true, 20, &bm));
    assert(l1if_c_search_eval_gps_degraded_evict(50000U, true, 4.5, 0.0, 0.0, false, 0, &bm) && bm);
    assert(l1if_c_search_eval_gps_degraded_evict(50000U, true, 8.0, 0.0, 0.0, false, 15, &bm) && bm);
    assert(l1if_c_search_eval_gps_degraded_evict(50000U, true, 8.8, -500.0, 0.0, true, 0, &bm) && bm);
    assert(l1if_c_search_eval_gps_degraded_evict(70000U, true, 25.0, 0.0, 0.0, true, 15, &bm) && !bm);
    assert(!l1if_c_search_eval_gps_degraded_evict(70000U, true, 25.0, 0.0, 0.0, false, 15, nullptr));

    bool cfree[8] = {false, false, false, false, false, true, true, true};
    assert(l1if_c_search_select_handoff_channel(10, 0, nullptr, 5, 0) == -1);
    assert(l1if_c_search_select_handoff_channel(131, 0, cfree, 5, 0) == -1);
    assert(l1if_c_search_select_handoff_channel(131, 1, cfree, 5, 0) == 7);
    assert(l1if_c_search_select_handoff_channel(131, 4, cfree, 5, 0) == 7);
    assert(l1if_c_search_select_handoff_channel(131, 4, cfree, 5, 1) == -1);
    cfree[7] = false;
    assert(l1if_c_search_select_handoff_channel(131, 2, cfree, 5, 0) == -1);
    assert(l1if_c_search_select_handoff_channel(131, 2, cfree, 5, 1) == -1);
    assert(l1if_c_search_select_handoff_channel(131, 1, cfree, 5, 1) == -1);
    assert(l1if_c_search_select_handoff_channel(10, 2, cfree, 5, 1) == 5);
    cfree[5] = false;
    assert(l1if_c_search_select_handoff_channel(10, 2, cfree, 6, 1) == 6);
    cfree[6] = false;
    assert(l1if_c_search_select_handoff_channel(10, 2, cfree, 7, 1) == -1);
    cfree[7] = true;
    assert(l1if_c_search_select_handoff_channel(10, 2, cfree, 7, 0) == -1);
    assert(l1if_c_search_select_handoff_channel(10, 0, cfree, 7, 0) == 7);

    double shift = 0.0;
    double pchip = l1if_c_search_propagate_code_phase(2.0, -50000.0, 2.0, &shift);
    assert(pchip >= 0.0 && pchip < 1023.0 && shift < 0.0);
    double pchip2 = l1if_c_search_propagate_code_phase(500.0, 2000.0, 1.0, nullptr);
    assert(pchip2 > 500.0 && pchip2 < 540.0);
}

int main() {
    test_tiered_pcs_scheduler();
    test_geom_scoring_and_cooldown_backoff();
    test_proactive_setting_sv_swap();
    test_core_prediction_and_slot_policies();
    std::printf("[PASS] test_search_manager (tiered PCS, geometry scoring, backoff, setting-SV swap)\n");
    return 0;
}
