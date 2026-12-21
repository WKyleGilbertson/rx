#include "channel_sync_c.h"
#include "l1if_hal.h"
#include "spc.h"
#include "tracking_ipc.h"
#include "trkchan.h"

#include <cassert>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

static_assert(sizeof(ChannelControlCommand) == 32U, "ChannelControlCommand size mismatch");
static_assert(sizeof(ChannelObservables) == 72U, "ChannelObservables size mismatch");
static_assert(sizeof(TrackingEpochSnapshot) == 592U, "TrackingEpochSnapshot size mismatch");

double ca_corr(double tau_chips) { double a = std::fabs(tau_chips); return (a < 1.0) ? (1.0 - a) : 0.0; }

spc_channel_data make_1ms_dump(double amp_1ms, double noise_1ms, uint8_t spacing,
                               double code_err_chips, double phase_rad, int bit_sign,
                               uint16_t epoch_idx) {
    spc_channel_data d{};
    double s = static_cast<double>(spc_clamp_spacing(spacing)) / static_cast<double>(SPC_CLOCKS_PER_CHIP);
    double sig = amp_1ms * static_cast<double>(bit_sign);
    double rp = ca_corr(code_err_chips), re = ca_corr(code_err_chips - s), rl = ca_corr(code_err_chips + s);
    d.ip = static_cast<int32_t>(std::llround(sig * rp * std::cos(phase_rad)));
    d.qp = static_cast<int32_t>(std::llround(sig * rp * std::sin(phase_rad)));
    d.ie = static_cast<int32_t>(std::llround(sig * re * std::cos(phase_rad)));
    d.qe = static_cast<int32_t>(std::llround(sig * re * std::sin(phase_rad)));
    d.il = static_cast<int32_t>(std::llround(sig * rl * std::cos(phase_rad)));
    d.ql = static_cast<int32_t>(std::llround(sig * rl * std::sin(phase_rad)));
    d.in = static_cast<int32_t>(std::llround(noise_1ms * 0.70710678));
    d.qn = static_cast<int32_t>(std::llround(noise_1ms * 0.70710678));
    d.epoch_idx = epoch_idx;
    return d;
}

void test_validation_and_clamping() {
    assert(hal_spc_clamp_spacing(0U) == SPC_SPACING_MIN && hal_spc_clamp_spacing(1U) == 1U);
    assert(hal_spc_clamp_spacing(2U) == 2U && hal_spc_clamp_spacing(8U) == 8U);
    assert(hal_spc_clamp_spacing(9U) == SPC_SPACING_MAX && hal_spc_clamp_spacing(255U) == SPC_SPACING_MAX);
    assert(hal_spc_clamp_nms(0U) == 0U && spc_nms_to_ms(0U) == 1U && spc_nms_to_ms(1U) == 2U);
    assert(spc_nms_to_ms(2U) == 5U && spc_nms_to_ms(3U) == 10U && hal_spc_clamp_nms(99U) == 3U);
    assert(spc_clamp_nms_for_prn(12U, SPC_NMS_10MS) == SPC_NMS_10MS);
    assert(spc_clamp_nms_for_prn(131U, SPC_NMS_10MS) == SPC_NMS_1MS);
    assert(spc_clamp_nms_for_prn(135U, SPC_NMS_5MS) == SPC_NMS_1MS);

    channel_config_t cfg{};
    cfg.channel_idx = 3U; cfg.ctrl_strobe = 0xFFU; cfg.spacing = 0U; cfg.nms = 9U;
    cfg.g1_seed = 0xFFFFU; cfg.g2_seed = 0xABCDU; cfg.code_phase = 2048U;
    assert(hal_spc_validate_config(&cfg));
    assert(cfg.ctrl_strobe == SPC_STROBE_ARM_ALL && cfg.spacing == SPC_SPACING_MIN && cfg.nms == SPC_NMS_MAX);
    assert(cfg.g1_seed == 0x03FFU && cfg.g2_seed == 0x03CDU && cfg.code_phase == (2048U % L1IF_CA_CHIPS));

    channel_config_t bad_cfg = cfg, applied{};
    bad_cfg.channel_idx = SPC_NUM_CHANNELS;
    assert(!hal_spc_validate_config(&bad_cfg));
    errno = 0; assert(hal_spc_config_channel(-1, &bad_cfg, nullptr) == -1 && errno == EINVAL);
    errno = 0; assert(hal_spc_set_channel_mode(-1, 2U, 2U, SPC_NMS_1MS, &applied) == -1 && errno == EBADF);
    assert(applied.ctrl_strobe == SPC_STROBE_CONFIG && applied.spacing == 2U && applied.nms == SPC_NMS_1MS);
}

void test_sw_coherent_sum_dll_and_cn0_invariance() {
    const uint8_t spacings[4] = { 1U, 2U, 4U, 8U };
    for (int idx = 0; idx < 4; ++idx) {
        uint8_t sp = spacings[idx], nms = static_cast<uint8_t>(idx), pdi_ms = spc_nms_to_ms(nms);
        channel_tracker_t trk{};
        trk_chan_init_cfg(&trk, 100.0f, 5U, sp, nms);
        trk.tracked_ms = 500ULL; trk.use_fll = false; trk.spacing = sp;
        trk.nms = nms; trk.filtered_pli = 0.95f; trk.edge_locked = true;
        channel_nco_update_t held_nco = trk.last_upd;
        for (int ms = 0; ms < pdi_ms; ++ms) {
            spc_channel_data d = make_1ms_dump(10000.0, 0.0, sp, 0.02, 0.0, 1, 1000U);
            channel_nco_update_t u = trk_chan_process_epoch(&trk, &d, 0U);
            if (ms + 1 < pdi_ms) {
                assert(!trk_chan_pdi_updated(&trk) && u.carr_freq == held_nco.carr_freq && u.code_freq == held_nco.code_freq);
            } else {
                assert(trk_chan_pdi_updated(&trk) && trk.prev_pi == static_cast<int64_t>(pdi_ms) * 9800LL);
                assert(std::fabs(static_cast<double>(trk.old_code_error) - 0.02) < 0.0015);
            }
        }
    }

    const double true_cn0_dbhz = 40.0, noise_1ms = 2000.0, amp_1ms = noise_1ms * std::sqrt(10.0);
    for (uint8_t nms = 0U; nms <= 3U; ++nms) {
        uint8_t sp = (nms == 0U) ? 8U : ((nms == 1U) ? 4U : ((nms == 2U) ? 2U : 1U));
        uint8_t pdi_ms = spc_nms_to_ms(nms);
        channel_tracker_t trk{};
        trk_chan_init_cfg(&trk, 0.0f, 7U, sp, nms);
        trk.tracked_ms = 500ULL; trk.use_fll = false; trk.spacing = sp;
        trk.nms = nms; trk.filtered_pli = 0.95f; trk.edge_locked = true;
        int updated_cnt = 0;
        for (int ms = 0; ms < 600; ++ms) {
            spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, sp, 0.0, 0.0, 1, 2000U);
            d.ip = static_cast<int32_t>(std::llround(std::sqrt(amp_1ms * amp_1ms + noise_1ms * noise_1ms / pdi_ms)));
            (void)trk_chan_process_epoch(&trk, &d, 0U);
            if (trk_chan_pdi_updated(&trk)) updated_cnt++;
        }
        assert(updated_cnt == 600 / pdi_ms && std::fabs(trk_chan_get_cn0_dbhz(&trk) - true_cn0_dbhz) < 0.25);
    }
}

void test_gps_alternating_20ms_bits_and_slip_drop() {
    channel_tracker_t trk{};
    trk_chan_init_cfg(&trk, 500.0f, 12U, SPC_SPACING_NARROW, SPC_NMS_10MS);
    const double noise_1ms = 2000.0, amp_1ms = 20000.0;
    const int64_t amp_i = 20000LL;
    int bit_sign = 1, bit_idx = 0, pdi_ups = 0, pdi10_windows = 0;
    bool saw_narrow = false;

    for (int ms = 0; ms < 4600; ++ms) {
        if (ms >= 3 && ((ms - 3) % 20) == 7) {
            if (!trk_chan_is_edge_locked(&trk)) { if ((++bit_idx % 3) != 0) bit_sign = -bit_sign; }
            else bit_sign = -bit_sign;
        }
        uint8_t cur_sp = trk_chan_get_spacing(&trk), cur_nms = trk_chan_get_nms(&trk);
        if (ms < 250) assert(cur_sp == SPC_SPACING_DEFAULT && cur_nms == SPC_NMS_1MS);
        spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, cur_sp, 0.0, 0.0, bit_sign, 4000U);
        (void)trk_chan_process_epoch(&trk, &d, 0U);

        if (trk_chan_pdi_updated(&trk) && cur_nms > SPC_NMS_1MS) {
            assert(std::llabs(trk.prev_pi) == static_cast<int64_t>(spc_nms_to_ms(cur_nms)) * amp_i);
            if (cur_nms == SPC_NMS_10MS) pdi10_windows++;
        }
        uint8_t new_sp = 0U, new_nms = 0U, reason = 0U;
        if (trk_chan_take_config_update(&trk, &new_sp, &new_nms, &reason)) {
            assert(reason != TRK_CFG_REASON_SLIP_DROP);
            if (reason == TRK_CFG_REASON_NARROW) { trk_chan_confirm_hw_spacing(&trk, new_sp); saw_narrow = true; }
            else if (reason == TRK_CFG_REASON_PDI_UP) { assert(trk.edge_phase == trk.edge_bin && new_nms == cur_nms + 1U); pdi_ups++; }
        }
    }
    assert(saw_narrow && trk_chan_is_edge_locked(&trk) && pdi_ups == 3 && pdi10_windows >= 40);

    bool dropped = false;
    for (int ms = 0; ms < 25; ++ms) {
        spc_channel_data slip = make_1ms_dump(amp_1ms, noise_1ms, trk.spacing, 0.0, 1.50, 1, 4000U);
        (void)trk_chan_process_epoch(&trk, &slip, 0U);
        uint8_t sp = 0U, nm = 0U, rsn = 0U;
        if (trk_chan_take_config_update(&trk, &sp, &nm, &rsn)) {
            assert(nm == SPC_NMS_1MS && rsn == TRK_CFG_REASON_SLIP_DROP);
            dropped = true; break;
        }
    }
    assert(dropped && trk_chan_get_nms(&trk) == SPC_NMS_1MS && !trk_chan_is_edge_locked(&trk));
}

void test_rollover_ridethrough_gps() {
    const double noise_1ms = 2000.0, amp_1ms = 18000.0;
    const int64_t amp_i = 18000LL;
    const struct { uint8_t prn, nms, period, bin; } cases[3] = {
        { 12U, SPC_NMS_2MS, 20U, 7U }, { 12U, SPC_NMS_5MS, 20U, 7U },
        { 12U, SPC_NMS_10MS, 20U, 7U },
    };
    for (const auto& tc : cases) {
        channel_tracker_t trk{};
        trk_chan_init_cfg(&trk, 0.0f, tc.prn, SPC_SPACING_NARROW, tc.nms);
        trk.tracked_ms = 2000ULL; trk.use_fll = false; trk.spacing = SPC_SPACING_NARROW;
        trk.nms = tc.nms; trk.filtered_pli = 0.99f; trk.current_cn0_dbhz = 45.0f;
        trk.edge_locked = true; trk.edge_bin = tc.bin; trk.edge_phase = tc.bin;
        trk.prev_epoch_idx = 3000U; trk.has_prev_epoch_idx = true;

        uint8_t pdi_ms = spc_nms_to_ms(tc.nms);
        int ca_tick = tc.bin, post_windows = 0;
        bool injected = false;
        uint16_t cur_ep_idx = 3000U;
        for (int step = 0; step < 120; ++step) {
            bool do_roll = (!injected && trk.acc_count == 1U && step >= 20);
            if (do_roll) { injected = true; cur_ep_idx = 14000U; ca_tick += 2; }
            else if (cur_ep_idx == 14000U) cur_ep_idx = 13999U;

            int sign = ((((ca_tick - tc.bin) / tc.period) & 1) == 0) ? 1 : -1;
            channel_nco_update_t pre_upd = trk.last_upd;
            bool was_waiting = trk.pdi_align_wait;
            spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, trk.spacing, 0.0, 0.0, sign, cur_ep_idx);
            channel_nco_update_t u = trk_chan_process_epoch(&trk, &d, 0U);
            if (do_roll) assert(trk.pdi_align_wait && !trk_chan_pdi_updated(&trk));
            if (was_waiting && trk.pdi_align_wait) assert(u.carr_freq == pre_upd.carr_freq && u.code_freq == pre_upd.code_freq);

            uint8_t sp = 0U, nm = 0U, rsn = 0U;
            assert(!trk_chan_take_config_update(&trk, &sp, &nm, &rsn));
            assert(trk_chan_get_nms(&trk) == tc.nms && trk_chan_is_edge_locked(&trk));
            if (injected && !do_roll && trk_chan_pdi_updated(&trk)) {
                assert(std::llabs(trk.prev_pi) == static_cast<int64_t>(pdi_ms) * amp_i);
                post_windows++;
            }
            if (!do_roll) ca_tick += 1;
        }
        assert(injected && post_windows >= 8);
    }
}

void test_sbas_1ms_pdi_narrow_spacing_and_1ms_nav() {
    const double noise_1ms = 2000.0, amp_1ms = 16000.0;
    for (int parity = 0; parity < 2; ++parity) {
        channel_tracker_t trk{};
        trk_chan_init_cfg(&trk, 0.0f, 135U, SPC_SPACING_NARROW, SPC_NMS_10MS);
        assert(trk.max_nms == SPC_NMS_1MS);
        int sym_sign = 1;
        bool saw_narrow = false;
        for (int ms = 0; ms < 2000; ++ms) {
            if (((ms + parity) % 2) == 0) sym_sign = -sym_sign;
            spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, trk.spacing, 0.0, 0.0, sym_sign, 3000U);
            (void)trk_chan_process_epoch(&trk, &d, 1U);
            assert(trk_chan_get_nms(&trk) == SPC_NMS_1MS && trk_chan_pdi_updated(&trk));
            uint8_t sp = 0U, nm = 0U, rsn = 0U;
            if (trk_chan_take_config_update(&trk, &sp, &nm, &rsn)) {
                assert(nm == SPC_NMS_1MS && rsn == TRK_CFG_REASON_NARROW && sp == SPC_SPACING_NARROW);
                trk_chan_confirm_hw_spacing(&trk, sp);
                saw_narrow = true;
            }
        }
        assert(saw_narrow && trk_chan_get_spacing(&trk) == SPC_SPACING_NARROW && trk_chan_get_nms(&trk) == SPC_NMS_1MS);
    }

    l1if_c_chan_state_t st{};
    l1if_c_chan_init(&st);
    st.last_prn = 7U; st.last_assign_seq = 1U; st.bit_sync_done = true;
    const int8_t seq[4] = { +1, -1, +1, -1 };
    int decoded = 0;
    for (int b = 0; b < 4; ++b) {
        for (int ms = 0; ms < 20; ++ms) {
            l1if_c_chan_epoch_in_t in{};
            in.prn = 7U; in.state = L1IF_CHAN_STATE_NARROW; in.spacing = SPC_SPACING_NARROW;
            in.nms = SPC_NMS_10MS; in.assign_seq = 1U; in.tracked_ms = static_cast<uint32_t>(2000 + b * 20 + ms);
            in.epoch_idx = 5000U; in.pli = 0.95f; in.c_n0_db_hz = 44.0f; in.i_prompt = seq[b] * 5000;
            l1if_c_chan_sync_events_t ev{};
            l1if_c_chan_step_1ms(&st, &in, &ev);
            if (ev.num_gps_bits > 0) { assert(ev.gps_bits[0] == seq[decoded]); decoded++; }
        }
    }
    assert(decoded == 3);
}

void test_cn0_in_qn_spike_immunity() {
    const double noise_1ms = 2000.0, amp_1ms = noise_1ms * std::sqrt(31.6227766);
    for (uint8_t nms : { SPC_NMS_1MS, SPC_NMS_10MS }) {
        channel_tracker_t trk{};
        trk_chan_init_cfg(&trk, 0.0f, 10U, SPC_SPACING_NARROW, nms);
        trk.tracked_ms = 500ULL; trk.use_fll = false; trk.spacing = SPC_SPACING_NARROW;
        trk.nms = nms; trk.filtered_pli = 0.98f; trk.edge_locked = true;
        int warm_ms = (nms == SPC_NMS_10MS) ? 400 : 200;
        for (int ms = 0; ms < warm_ms; ++ms) {
            spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, trk.spacing, 0.0, 0.0, 1, 2000U);
            (void)trk_chan_process_epoch(&trk, &d, 0U);
        }
        float pre_cn0 = trk_chan_get_cn0_dbhz(&trk);
        uint8_t pdi_ms = spc_nms_to_ms(nms);
        for (int ms = 0; ms < pdi_ms; ++ms) {
            spc_channel_data d = make_1ms_dump(amp_1ms, noise_1ms, trk.spacing, 0.0, 0.0, 1, 2000U);
            if (ms == 0) { d.in = 500000; d.qn = 500000; }
            (void)trk_chan_process_epoch(&trk, &d, 0U);
            uint8_t sp = 0U, nm = 0U, rsn = 0U;
            assert(!trk_chan_take_config_update(&trk, &sp, &nm, &rsn));
        }
        float post_cn0 = trk_chan_get_cn0_dbhz(&trk);
        assert(post_cn0 > 0.0f && std::fabs(post_cn0 - pre_cn0) < 1.5f && trk_chan_get_nms(&trk) == nms);
    }
}

} // namespace

int main() {
    test_validation_and_clamping();
    test_sw_coherent_sum_dll_and_cn0_invariance();
    test_gps_alternating_20ms_bits_and_slip_drop();
    test_rollover_ridethrough_gps();
    test_sbas_1ms_pdi_narrow_spacing_and_1ms_nav();
    test_cn0_in_qn_spike_immunity();
    std::printf("[PASS] test_trkchan (GPS PDI 1/2/5/10ms + rollover ride-through, SBAS 1ms/sp=2, IN/QN spike)\n");
    return 0;
}
