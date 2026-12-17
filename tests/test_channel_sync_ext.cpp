#include "channel_sync_c.h"
#include "l1ifutil.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

l1if_c_chan_epoch_in_t make_in(uint8_t prn, uint8_t state, uint32_t seq, uint32_t trk_ms,
                               uint16_t ep_idx, float pli, float cn0, int32_t ip, int32_t qp = 0) {
    l1if_c_chan_epoch_in_t ch{};
    ch.prn = prn; ch.state = state; ch.assign_seq = seq; ch.tracked_ms = trk_ms;
    ch.epoch_idx = ep_idx; ch.pli = pli; ch.c_n0_db_hz = cn0;
    ch.i_prompt = ip; ch.q_prompt = qp;
    return ch;
}

void test_init_reset_and_gap_guards() {
    l1if_c_chan_init(nullptr);
    l1if_c_chan_sync_on_startup(nullptr);
    l1if_c_chan_soft_resync(nullptr);
    l1if_c_chan_reset(nullptr);

    l1if_c_chan_state_t st{};
    l1if_c_chan_init(&st);
    st.eviction_pending = true;
    l1if_c_chan_sync_on_startup(&st);
    assert(st.chan_pli == 1.0f && !st.eviction_pending);

    uint64_t prev = 0ULL;
    assert(!l1if_c_chan_check_telemetry_gap(nullptr, 10ULL, nullptr));
    assert(!l1if_c_chan_check_telemetry_gap(&prev, 10ULL, nullptr));
    assert(!l1if_c_chan_check_telemetry_gap(&prev, 11ULL, nullptr));
    assert(l1if_c_chan_check_telemetry_gap(&prev, 20ULL, nullptr));
    uint64_t dropped = 0ULL;
    assert(l1if_c_chan_check_telemetry_gap(&prev, 25ULL, &dropped) && dropped == 4ULL);
}

void test_sbas_2ms_symbol_sync_and_gps_sync_edges() {
    l1if_c_chan_state_t st{};
    l1if_c_chan_sync_events_t ev{};
    l1if_c_chan_init(&st);

    // step_1ms NULL guards, IDLE->active->IDLE reset, and non-NARROW early return
    auto ch_gps = make_in(7U, L1IF_CHAN_STATE_NARROW, 1U, 100U, 0U, 0.90f, 44.0f, 1500);
    l1if_c_chan_step_1ms(nullptr, &ch_gps, &ev);
    l1if_c_chan_step_1ms(&st, nullptr, &ev);
    l1if_c_chan_step_1ms(&st, &ch_gps, nullptr);

    auto ch_pull = make_in(7U, L1IF_CHAN_STATE_PULL_IN, 1U, 100U, 0U, 0.90f, 44.0f, 1500);
    l1if_c_chan_step_1ms(&st, &ch_pull, &ev);
    assert(ev.need_decoder_reset && st.last_prn == 7U);

    auto ch_idle = make_in(0U, L1IF_CHAN_STATE_IDLE, 1U, 0U, 0U, 0.0f, 0.0f, 0);
    l1if_c_chan_step_1ms(&st, &ch_idle, &ev);
    assert(ev.need_decoder_reset && st.last_prn == 0U);

    // SBAS PRN 131: low PLI/CN0 skipped, 400-epoch noise tie resets, then lock on bin 0 & emit symbols
    auto ch_sbas = make_in(131U, L1IF_CHAN_STATE_NARROW, 2U, 500U, 1000U, 0.20f, 40.0f, 1200);
    l1if_c_chan_step_1ms(&st, &ch_sbas, &ev); // low PLI
    ch_sbas.pli = 0.80f; ch_sbas.c_n0_db_hz = 29.0f;
    l1if_c_chan_step_1ms(&st, &ch_sbas, &ev); // low CN0 (also exercises !phase_lock_valid while !adr_valid)

    ch_sbas.c_n0_db_hz = 42.0f;
    // 400 constant epochs -> max_flips < 40 -> reset histogram
    for (int i = 0; i < 400; ++i) l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
    assert(!st.bit_sync_done && st.bit_epochs == 0);

    // 400 alternating every 1 ms -> b0 == b1 (tie, max_flips <= min_flips * 3) -> reset histogram
    for (int i = 0; i < 400; ++i) {
        ch_sbas.i_prompt = (i & 1) ? 1200 : -1200;
        l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
    }
    assert(!st.bit_sync_done && st.bit_epochs == 0);

    // 400 epochs with flips strictly on bin 0 -> locks bin 0 (b0 > b1)
    int32_t sym = 1200;
    bool locked_b0 = false;
    for (int i = 0; i < 400; ++i) {
        if ((i % 2) == 0) sym = -sym;
        ch_sbas.i_prompt = sym;
        l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
        if (ev.need_waas_decoder_create) locked_b0 = true;
    }
    assert(locked_b0 && st.bit_sync_done && st.bit_boundary_offset == 0);

    // Post-lock symbol emission + 2-epoch jump (ep_diff > 8184) and 0-epoch jump (ep_diff < -8184)
    ch_sbas.epoch_idx = 12000U; // ep_diff = +11000 > 8184 => ca_epochs_this_irq = 2
    l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
    assert(ev.num_waas_syms >= 1 && st.sbas_sym_count >= 1);
    ch_sbas.epoch_idx = 100U;   // ep_diff = -11900 < -8184 => ca_epochs_this_irq = 0
    l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
    assert(ev.num_waas_syms == 0);

    // SBAS lock on bin 1 (b1 > b0)
    l1if_c_chan_soft_resync(&st);
    st.prev_ip = 1200;
    sym = 1200;
    for (int i = 0; i < 400; ++i) {
        if ((i % 2) == 1) sym = -sym;
        ch_sbas.i_prompt = sym;
        l1if_c_chan_step_1ms(&st, &ch_sbas, &ev);
    }
    assert(st.bit_sync_done && st.bit_boundary_offset == 1);

    // GPS bit-sync failure edges: low PLI/CN0, < 12 flips, and > 40 flips on one bin
    l1if_c_chan_init(&st);
    auto ch_g = make_in(9U, L1IF_CHAN_STATE_NARROW, 3U, 100U, 0U, 0.10f, 40.0f, 1500);
    l1if_c_chan_step_1ms(&st, &ch_g, &ev); // low PLI
    ch_g.pli = 0.85f; ch_g.c_n0_db_hz = 25.0f;
    l1if_c_chan_step_1ms(&st, &ch_g, &ev); // low CN0
    ch_g.c_n0_db_hz = 44.0f;
    for (int i = 0; i < 1000; ++i) l1if_c_chan_step_1ms(&st, &ch_g, &ev); // 0 flips (< 12)
    assert(!st.bit_sync_done && st.bit_epochs == 0);
    int32_t gsym = 1500;
    for (int i = 0; i < 1000; ++i) {
        if ((i % 20) == 0) gsym = -gsym; // 50 flips (> 40)
        ch_g.i_prompt = gsym;
        l1if_c_chan_step_1ms(&st, &ch_g, &ev);
    }
    assert(!st.bit_sync_done && st.bit_epochs == 0);
}

void test_ui_lifecycle_eviction_and_emas() {
    l1if_c_chan_state_t st{};
    l1if_c_chan_init(&st);
    bool need_reset = false;
    auto ch = make_in(12U, L1IF_CHAN_STATE_NARROW, 1U, 100U, 4096U, 0.90f, 42.0f, 1000, 200);

    // Lifecycle NULL guards, IDLE with NULL/non-NULL reset, PRN/seq change (tracked_ms <= 250 and > 250)
    assert(!l1if_c_chan_handle_ui_lifecycle(nullptr, &ch, &need_reset));
    assert(!l1if_c_chan_handle_ui_lifecycle(&st, nullptr, &need_reset));
    auto ch_idle = make_in(0U, L1IF_CHAN_STATE_IDLE, 0U, 0U, 0U, 0.0f, 0.0f, 0);
    assert(!l1if_c_chan_handle_ui_lifecycle(&st, &ch_idle, nullptr));
    assert(!l1if_c_chan_handle_ui_lifecycle(&st, &ch_idle, &need_reset) && need_reset);
    assert(l1if_c_chan_handle_ui_lifecycle(&st, &ch, &need_reset) && need_reset);
    ch.assign_seq = 2U; ch.tracked_ms = 500U;
    assert(l1if_c_chan_handle_ui_lifecycle(&st, &ch, nullptr));
    st.eviction_pending = true;
    assert(!l1if_c_chan_handle_ui_lifecycle(&st, &ch, &need_reset));
    st.eviction_pending = false;

    // Eviction guards: NULL, PULL_IN, WIDE, SEARCHING, elapsed<=0, bad_signal (unlocked & locked), NaN, recovery, eviction
    l1if_c_chan_evict_result_t res{};
    l1if_c_chan_eval_eviction(nullptr, &ch, false, false, &res);
    l1if_c_chan_eval_eviction(&st, nullptr, false, false, &res);
    ch.state = L1IF_CHAN_STATE_PULL_IN;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, nullptr);
    assert(st.chan_pli == 1.0f && st.chan_fault_count == 0);
    ch.state = L1IF_CHAN_STATE_WIDE;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res);
    ch.state = L1IF_CHAN_STATE_SEARCHING;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res);

    // NARROW: tracked_ms <= first_seen, unlocked low PLI/CN0, locked low PLI/CN0, NaN CN0, recovery, SBAS timeout, mask
    ch.state = L1IF_CHAN_STATE_NARROW;
    ch.tracked_ms = 100U; // <= first_seen_tracked_ms (500) => elapsed = 0
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res);
    ch.tracked_ms = 20000U; st.chan_pli = 0.05f;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res); // unlocked bad_signal (pli < 0.12)
    assert(st.chan_fault_count == 2);
    st.chan_pli = 0.90f; st.ema_cn0 = 25.0f; ch.c_n0_db_hz = 25.0f;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res); // unlocked bad_signal (cn0 < 28)
    l1if_c_chan_eval_eviction(&st, &ch, false, true, &res);  // locked bad_signal (cn0 < 27.5)
    st.ema_cn0 = 42.0f; ch.c_n0_db_hz = 42.0f; st.chan_pli = 0.10f;
    l1if_c_chan_eval_eviction(&st, &ch, false, true, &res);  // locked bad_signal (pli < 0.15)
    st.chan_pli = 0.90f; ch.c_n0_db_hz = NAN;
    l1if_c_chan_eval_eviction(&st, &ch, false, true, &res);  // isnan(cn0)
    assert(st.chan_fault_count == 10);
    st.ema_cn0 = 42.0f; ch.c_n0_db_hz = 42.0f;
    l1if_c_chan_eval_eviction(&st, &ch, false, true, &res);  // recovery decrements
    assert(st.chan_fault_count == 9);

    // Trigger eviction via fault_count > 250 (with out_res == nullptr)
    st.chan_fault_count = 252;
    l1if_c_chan_eval_eviction(&st, &ch, false, true, nullptr);
    assert(st.eviction_pending);

    // Trigger eviction via SBAS failed_to_sync (> 120000 ms) and is_masked
    st.eviction_pending = false; st.first_seen_tracked_ms = 250U;
    ch.prn = 131U; ch.tracked_ms = 125000U;
    l1if_c_chan_eval_eviction(&st, &ch, false, false, &res);
    assert(res.should_evict && res.failed_to_sync);
    st.eviction_pending = false; ch.prn = 12U; ch.tracked_ms = 1000U;
    l1if_c_chan_eval_eviction(&st, &ch, true, true, &res);
    assert(res.should_evict && !res.failed_to_sync);

    // UI EMAs: NULL guards, ema_i==0 && ema_q!=0, 15-epoch cadence, small mag clamp to 100.0
    l1if_c_chan_init(&st);
    l1if_c_chan_update_ui_emas(nullptr, &ch);
    l1if_c_chan_update_ui_emas(&st, nullptr);
    ch.i_prompt = 0; ch.q_prompt = 10; ch.doppler_hz = 100.0f;
    l1if_c_chan_update_ui_emas(&st, &ch); // initializes ema_i=0, ema_q=10, display_mag clamped to 100
    assert(st.display_mag == 100.0f);
    for (int i = 0; i < 16; ++i) l1if_c_chan_update_ui_emas(&st, &ch); // hits ui_update_counter >= 15
    assert(st.display_mag == 100.0f);
}

} // namespace

int main() {
    test_init_reset_and_gap_guards();
    test_sbas_2ms_symbol_sync_and_gps_sync_edges();
    test_ui_lifecycle_eviction_and_emas();

    std::printf("[PASS] test_channel_sync_ext\n");
    return 0;
}
