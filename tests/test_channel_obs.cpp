#include "channel_obs_c.h"
#include "channel_sync_c.h"
#include "l1ifutil.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

l1if_c_chan_state_t make_ready_state(bool is_sbas) {
    l1if_c_chan_state_t st{};
    l1if_c_chan_init(&st);
    st.chan_pli = 0.92f;
    st.ema_cn0 = 44.0f;
    st.ema_doppler = -850.5f;
    st.hatch_count = is_sbas ? 12000 : 5000;
    st.hatch_sub_ms = 0.25;
    st.ms_in_current_bit = 5;
    st.adr_cycles = 12345.625;
    st.adr_lock_ms = is_sbas ? 12000U : 5000U;
    st.adr_valid = true;
    st.adr_cycle_slip = true;
    st.eph_logged = true;
    st.bit_sync_done = true;
    return st;
}

void test_unwrap_and_median() {
    // hatch_count == 0 uses raw_sub_ms directly
    const uint16_t quarter_idx = static_cast<uint16_t>(L1IF_SAMPLES_PER_MS_D * 0.25);
    double s0 = l1if_c_chan_unwrap_hatch_sub_ms(quarter_idx, 0, 0.90);
    assert(std::fabs(s0 - static_cast<double>(quarter_idx) / L1IF_SAMPLES_PER_MS_D) < 1e-9);

    // hatch_count > 0 without wraparound
    double s1 = l1if_c_chan_unwrap_hatch_sub_ms(quarter_idx, 100, 0.30);
    assert(std::fabs(s1 - 0.30) < 1e-9);

    // Positive wrap: sub_ms - raw_sub_ms > 0.5 => sub_ms - 1.0
    double s_pos = l1if_c_chan_unwrap_hatch_sub_ms(0U, 100, 0.92);
    assert(std::fabs(s_pos - (-0.08)) < 1e-9);

    // Negative wrap: sub_ms - raw_sub_ms < -0.5 => sub_ms + 1.0
    const uint16_t high_idx = static_cast<uint16_t>(L1IF_SAMPLES_PER_MS_D * 0.90);
    double s_neg = l1if_c_chan_unwrap_hatch_sub_ms(high_idx, 100, 0.05);
    assert(std::fabs(s_neg - 1.05) < 1e-9);

    // Median guards: NULL and n == 0
    assert(l1if_c_chan_compute_median(nullptr, 5U) == 0.0);
    const double one[1] = {42.5};
    assert(l1if_c_chan_compute_median(one, 0U) == 0.0);
    assert(l1if_c_chan_compute_median(one, 1U) == 42.5);

    // Insertion sort paths: already sorted, reverse sorted (j hits 0), partial shift (j > 0)
    const double sorted[3] = {1.0, 2.0, 3.0};
    assert(l1if_c_chan_compute_median(sorted, 3U) == 2.0);
    const double rev[5] = {9.0, 7.0, 5.0, 3.0, 1.0};
    assert(l1if_c_chan_compute_median(rev, 5U) == 5.0);
    const double mixed[5] = {1.0, 8.0, 4.0, 6.0, 2.0};
    assert(l1if_c_chan_compute_median(mixed, 5U) == 4.0);

    // Clamp n > 32 to first 32 elements (1..32 -> tmp[16] == 17.0)
    double big[40];
    for (size_t i = 0; i < 40U; ++i) big[i] = static_cast<double>(32 - static_cast<int>(i));
    assert(l1if_c_chan_compute_median(big, 40U) == 17.0);
}

void test_ref_gps_candidate() {
    l1if_c_chan_state_t st = make_ready_state(false);
    double out_tx = 0.0;
    const uint16_t idx = static_cast<uint16_t>(L1IF_SAMPLES_PER_MS_D * 0.25);

    // Pointer, state, and PRN guards
    assert(!l1if_c_chan_ref_gps_candidate(nullptr, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, &out_tx));
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, nullptr));
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_WIDE, idx, true, 5000.0, &out_tx));
    assert(!l1if_c_chan_ref_gps_candidate(&st, 33U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, &out_tx));
    assert(!l1if_c_chan_ref_gps_candidate(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, &out_tx));

    // PLI, C/N0, sync, and bit_tx_sec gates
    st.chan_pli = 0.84f;
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, &out_tx));
    st.chan_pli = 0.90f;
    st.ema_cn0 = 37.9f;
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 5000.0, &out_tx));
    st.ema_cn0 = 42.0f;
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, false, 5000.0, &out_tx));
    assert(!l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 1000.0, &out_tx));

    // Nominal valid GPS reference candidate
    assert(l1if_c_chan_ref_gps_candidate(&st, 5U, L1IF_CHAN_STATE_NARROW, idx, true, 200000.0, &out_tx));
    const double expected = 200000.0 + (4.0 - 0.25) * 0.001;
    assert(std::fabs(out_tx - expected) < 1e-9);
}

void test_build_sbas_obs() {
    l1if_c_chan_state_t st = make_ready_state(true);
    l1if_c_chan_obs_t obs{};
    const uint16_t idx = static_cast<uint16_t>(L1IF_SAMPLES_PER_MS_D * 0.25);

    // Invalid pointer, state, and PRN guards
    assert(!l1if_c_chan_build_sbas_obs(nullptr, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, &obs));
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, nullptr));
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_WIDE, idx, 90000.0, 3600U, &obs));
    assert(!l1if_c_chan_build_sbas_obs(&st, 32U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, &obs));

    // MQM gate failures for SBAS: PLI < 0.65, CN0 < 34.0, hatch_count < 10000
    st.chan_pli = 0.64f;
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, &obs));
    st.chan_pli = 0.80f;
    st.ema_cn0 = 33.5f;
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, &obs));
    st.ema_cn0 = 40.0f;
    st.hatch_count = 9999;
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3600U, &obs));
    st.hatch_count = 12000;

    // Invalid reference TOW <= 1000.0
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 1000.0, 1000U, &obs));

    // Stale WAAS ephemeris (|dt_waas| > 360 s)
    assert(!l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 4000U, &obs));

    // Nominal SBAS observation (tod = 3600, waas_toa = 3550 -> dt = +50 s)
    assert(l1if_c_chan_build_sbas_obs(&st, 131U, L1IF_CHAN_STATE_NARROW, idx, 90000.0, 3550U, &obs));
    assert(obs.prn == 131U && obs.is_sbas && obs.adr_valid && obs.cycle_slip);
    assert(!st.adr_cycle_slip);
    assert(std::fabs(obs.sub_ms - 0.25) < 1e-9);
    assert(std::fabs(obs.tx_time_sec - (90000.0 - 0.055)) < 0.001);

    // Midnight rollover: dt_waas > 43200 (tod = 86350, waas_toa = 20 => dt = -70 s)
    assert(l1if_c_chan_build_sbas_obs(&st, 133U, L1IF_CHAN_STATE_NARROW, idx, 86400.0 + 86350.0, 20U, &obs));
    assert(obs.prn == 133U && obs.is_sbas && !obs.cycle_slip);

    // Midnight rollover: dt_waas < -43200 (tod = 30, waas_toa = 86370 => dt = +60 s)
    assert(l1if_c_chan_build_sbas_obs(&st, 138U, L1IF_CHAN_STATE_NARROW, idx, 86400.0 + 30.0, 86370U, &obs));
    assert(obs.prn == 138U && obs.is_sbas);
}

void test_build_gps_obs() {
    l1if_c_chan_state_t st = make_ready_state(false);
    l1if_c_chan_obs_t obs{};
    bool need_resync = true, eph_expired = true;
    const uint16_t idx = static_cast<uint16_t>(L1IF_SAMPLES_PER_MS_D * 0.25);

    // Guards (including NULL optional output pointers)
    assert(!l1if_c_chan_build_gps_obs(nullptr, 10U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, &obs, nullptr, nullptr));
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, nullptr, &need_resync, &eph_expired));
    assert(!need_resync && !eph_expired);
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_PULL_IN, idx, 5000.0, 5000U, &obs, &need_resync, &eph_expired));
    assert(!l1if_c_chan_build_gps_obs(&st, 120U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, &obs, &need_resync, &eph_expired));

    // MQM gate failures for GPS: PLI < 0.60, CN0 < 33.0, hatch_count < 3000
    st.chan_pli = 0.59f;
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, &obs, &need_resync, &eph_expired));
    st.chan_pli = 0.90f;
    st.ema_cn0 = 32.5f;
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, &obs, &need_resync, &eph_expired));
    st.ema_cn0 = 44.0f;
    st.hatch_count = 2999;
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 5000.0, 5000U, &obs, &need_resync, &eph_expired));
    st.hatch_count = 5000;

    // Nominal valid GPS observation + cycle_slip clear
    assert(l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 200000.0, 200000U, &obs, &need_resync, &eph_expired));
    assert(obs.prn == 10U && !obs.is_sbas && obs.cycle_slip && !st.adr_cycle_slip);
    assert(!need_resync && !eph_expired);

    // Stale decoder detection: 1st & 2nd identical bit_tx_sec pass; 3rd triggers soft resync
    assert(l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 200000.0, 200000U, &obs, &need_resync, &eph_expired));
    assert(l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 200000.0, 200000U, &obs, &need_resync, &eph_expired));
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 200000.0, 200000U, &obs, &need_resync, &eph_expired));
    assert(need_resync && !eph_expired && !st.bit_sync_done && st.stale_decoder_count == 0);

    // Repeat stale trigger with out_need_soft_resync == nullptr
    st = make_ready_state(false);
    st.last_seen_bit_tx = 200000.0;
    st.stale_decoder_count = 2;
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 200000.0, 200000U, &obs, nullptr, nullptr));
    assert(!st.bit_sync_done);

    // Week rollover wrap: tx_sec >= 604800.0 wraps to [0, ...) and dt_toe < -302400 wraps
    st = make_ready_state(false);
    st.ms_in_current_bit = 10;
    st.hatch_sub_ms = 0.0;
    assert(l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, 0U, 604799.995, 604700U, &obs, &need_resync, &eph_expired));
    assert(obs.tx_time_sec >= 0.0 && obs.tx_time_sec < 1.0);

    // Week rollover wrap: tx_sec < 0.0 wraps to < 604800.0 and dt_toe > 302400 wraps
    st = make_ready_state(false);
    st.ms_in_current_bit = 0;
    st.hatch_sub_ms = 0.25;
    assert(l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 0.0005, 100U, &obs, &need_resync, &eph_expired));
    assert(obs.tx_time_sec > 604799.0 && obs.tx_time_sec < 604800.0);

    // Ephemeris age gate expired (|dt_toe| > 10800 s), with non-NULL and NULL out_eph_expired
    st = make_ready_state(false);
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 220000.0, 200000U, &obs, &need_resync, &eph_expired));
    assert(eph_expired && !need_resync && !st.eph_logged);
    st = make_ready_state(false);
    assert(!l1if_c_chan_build_gps_obs(&st, 10U, L1IF_CHAN_STATE_NARROW, idx, 220000.0, 200000U, &obs, nullptr, nullptr));
    assert(!st.eph_logged);
}

void test_filter_obs_outliers() {
    double txs[9] = {1000.000, 1000.001, 1000.002, 1000.003, 999.900, 1006.001, 994.001, 1000.035, 1000.120};
    bool is_sbas[9] = {false, false, false, false, true, false, false, false, false};
    bool keep[9]{};
    bool resync[9]{};
    double med = -1.0;

    // Null pointer guards
    l1if_c_chan_filter_obs_outliers(nullptr, is_sbas, 4U, keep, resync, &med);
    l1if_c_chan_filter_obs_outliers(txs, nullptr, 4U, keep, resync, &med);
    l1if_c_chan_filter_obs_outliers(txs, is_sbas, 4U, nullptr, resync, &med);
    l1if_c_chan_filter_obs_outliers(txs, is_sbas, 4U, keep, nullptr, &med);

    // n == 0 and n < 4 early return (with non-NULL and NULL out_median_tx)
    l1if_c_chan_filter_obs_outliers(txs, is_sbas, 0U, keep, resync, &med);
    assert(med == 0.0);
    l1if_c_chan_filter_obs_outliers(txs, is_sbas, 3U, keep, resync, nullptr);
    assert(keep[0] && keep[1] && keep[2] && !resync[0]);

    // Mixed GPS + SBAS:
    //  - nominal GPS within 0.022 s (idx 0..3)
    //  - SBAS exempt from GPS outlier drop (idx 4, far from median)
    //  - +6.0 s subframe boundary slip corrected (idx 5)
    //  - -6.0 s subframe boundary slip corrected (idx 6)
    //  - moderate outlier 0.032 s -> dropped without resync (idx 7)
    //  - large outlier 0.117 s -> dropped with resync (idx 8)
    l1if_c_chan_filter_obs_outliers(txs, is_sbas, 9U, keep, resync, &med);
    assert(std::fabs(med - 1000.003) < 1e-6);
    for (int i = 0; i < 4; ++i) assert(keep[i] && !resync[i]);
    assert(keep[4] && !resync[4] && std::fabs(txs[4] - 999.900) < 1e-9);
    assert(keep[5] && !resync[5] && std::fabs(txs[5] - 1000.001) < 1e-9);
    assert(keep[6] && !resync[6] && std::fabs(txs[6] - 1000.001) < 1e-9);
    assert(!keep[7] && !resync[7]);
    assert(!keep[8] && resync[8]);

    // All-SBAS array (n_gps == 0 fallback to median of tx_sec) + NULL out_median_tx
    double sbas_tx[4] = {500.0, 500.01, 500.02, 500.03};
    bool all_sbas[4] = {true, true, true, true};
    l1if_c_chan_filter_obs_outliers(sbas_tx, all_sbas, 4U, keep, resync, nullptr);
    for (int i = 0; i < 4; ++i) assert(keep[i] && !resync[i]);

    // n > 32 GPS entries to exercise n_gps < 32U loop cap
    double many_tx[35];
    bool many_sbas[35];
    bool many_keep[35];
    bool many_resync[35];
    for (int i = 0; i < 35; ++i) {
        many_tx[i] = 2000.0 + 0.0001 * i;
        many_sbas[i] = false;
    }
    l1if_c_chan_filter_obs_outliers(many_tx, many_sbas, 35U, many_keep, many_resync, &med);
    assert(med >= 2000.0 && med <= 2000.0035);
    for (int i = 0; i < 35; ++i) assert(many_keep[i] && !many_resync[i]);
}

} // namespace

int main() {
    test_unwrap_and_median();
    test_ref_gps_candidate();
    test_build_sbas_obs();
    test_build_gps_obs();
    test_filter_obs_outliers();

    std::printf("[PASS] test_channel_obs\n");
    return 0;
}
