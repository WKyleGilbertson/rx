#include "ChannelManager.hpp"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "l1ifutil.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

// Host unit test stub: NavDecoder/NavAlmanac call EepromStorage::queue_subframe
EepromStorage::EepromStorage() : running_(false) {}
EepromStorage::~EepromStorage() = default;
EepromStorage& EepromStorage::getInstance() { static EepromStorage s; return s; }
void EepromStorage::queue_subframe(int, int, int, const uint32_t[10]) {}

namespace {

uint32_t encode_gps_word(uint32_t data24, int& d29, int& d30, bool zero_tail) {
    auto calc_parity = [](uint32_t d24, int ld29, int ld30, uint32_t p[6]) {
        uint32_t D[25];
        for (int i = 1; i <= 24; ++i) D[i] = (d24 >> (24 - i)) & 1U;
        p[0] = (uint32_t)ld29 ^ D[1] ^ D[2] ^ D[3] ^ D[5] ^ D[6] ^ D[10] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[17] ^ D[18] ^ D[20] ^ D[23];
        p[1] = (uint32_t)ld30 ^ D[2] ^ D[3] ^ D[4] ^ D[6] ^ D[7] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[18] ^ D[19] ^ D[21] ^ D[24];
        p[2] = (uint32_t)ld29 ^ D[1] ^ D[3] ^ D[4] ^ D[5] ^ D[7] ^ D[8] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[19] ^ D[20] ^ D[22];
        p[3] = (uint32_t)ld30 ^ D[2] ^ D[4] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[20] ^ D[21] ^ D[23];
        p[4] = (uint32_t)ld30 ^ D[1] ^ D[3] ^ D[5] ^ D[6] ^ D[7] ^ D[9] ^ D[10] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[18] ^ D[21] ^ D[22] ^ D[24];
        p[5] = (uint32_t)ld29 ^ D[3] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[10] ^ D[11] ^ D[13] ^ D[15] ^ D[19] ^ D[22] ^ D[23] ^ D[24];
    };

    uint32_t payload = data24 & 0xFFFFFFU;
    uint32_t p[6] = {0};
    if (zero_tail) {
        for (uint32_t t = 0; t < 4; ++t) {
            uint32_t cand = (payload & 0xFFFFFCU) | t;
            calc_parity(cand, d29, d30, p);
            if (p[4] == 0U && p[5] == 0U) {
                payload = cand;
                break;
            }
        }
    } else {
        calc_parity(payload, d29, d30, p);
    }

    const uint32_t tx_data = d30 ? (~payload & 0xFFFFFFU) : payload;
    const uint32_t pbits = (p[0] << 5) | (p[1] << 4) | (p[2] << 3) | (p[3] << 2) | (p[4] << 1) | p[5];
    d29 = static_cast<int>(p[4]);
    d30 = static_cast<int>(p[5]);
    return (tx_data << 6) | pbits;
}

std::vector<int8_t> build_nav_bitstream(uint32_t start_tow_count, int num_subframes) {
    std::vector<int8_t> bits;
    bits.reserve(static_cast<size_t>(num_subframes) * 300U + 2U);
    bits.push_back(-1);
    bits.push_back(-1);

    int d29 = 0, d30 = 0;
    for (int sf = 0; sf < num_subframes; ++sf) {
        const uint32_t tow_cnt = (start_tow_count + static_cast<uint32_t>(sf)) % 100800U;
        const uint32_t sf_id = 4U; // Subframe 4 with data_id=0 preserves injected ephemeris
        for (int w = 0; w < 10; ++w) {
            uint32_t d24 = 0U;
            if (w == 0)      d24 = (0x8BU << 16);
            else if (w == 1) d24 = ((tow_cnt & 0x1FFFFU) << 7) | (sf_id << 2);
            else             d24 = 0x05A5A0U;
            const uint32_t w30 = encode_gps_word(d24, d29, d30, w == 1 || w == 9);
            for (int b = 29; b >= 0; --b) {
                bits.push_back(((w30 >> b) & 1U) ? 1 : -1);
            }
        }
    }
    return bits;
}

double wrap_sub_ms(double v) {
    v = std::fmod(v, 1.0);
    if (v < 0.0) v += 1.0;
    return v;
}

double wrapped_diff_ms(double a, double b) {
    double d = a - b;
    if (d > 0.5)  d -= 1.0;
    if (d < -0.5) d += 1.0;
    return d;
}

TrackingEpochSnapshot make_chan_snap(uint64_t epoch_ms, uint8_t prn, uint32_t assign_seq,
                                     uint32_t tracked_ms, int32_t ip, float pli = 0.90f,
                                     float doppler = 0.0f, uint16_t epoch_idx = 0) {
    TrackingEpochSnapshot s{};
    s.epoch_counter_ms = epoch_ms;
    auto& ch = s.channels[0];
    ch.prn = prn; ch.state = TrackingState::NARROW_TRACKING;
    ch.pli = pli; ch.c_n0_db_hz = 45.0f; ch.doppler_hz = doppler;
    ch.epoch_idx = epoch_idx; ch.tracked_ms = tracked_ms;
    ch.assign_seq = assign_seq; ch.i_prompt = ip;
    return s;
}

void test_gps_20ms_bit_sync_histogram_lock() {
    ChannelManager cm;
    const std::set<uint8_t> masked;
    std::map<uint8_t, std::chrono::steady_clock::time_point> cooldowns;
    ipc_queue_t cmd_q;
    uint32_t latest_week = 0;
    int active = 0, free_ch = -1;
    std::string last_log;
    auto log_cb = [&](const std::string& msg) { last_log = msg; };

    uint64_t sys_ms = 1;
    TrackingEpochSnapshot snap{};

    // 1. Uniform random-like transitions across all bins must NOT falsely lock bit sync
    for (int ms = 0; ms < 1000; ++ms) {
        snap = make_chan_snap(sys_ms++, 7, 1, static_cast<uint32_t>(ms + 1),
                              ((ms % 3) == 0) ? 1200 : -1200);
        cm.process_1ms_epoch(snap, log_cb);
    }
    auto ui = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                                   active, free_ch, latest_week, log_cb, log_cb);
    assert(!ui[0].bit_synced && ui[0].state_str == "PLL-LK");

    // 2. Clean 20 ms transitions anchored at non-zero bin 13 must lock exactly at bin 13
    const int target_bin = 13;
    int8_t cur_bit = -1;
    for (int ms = 0; ms < 1000; ++ms) {
        if ((ms % 20) == target_bin && ((ms / 20) % 5) != 0) cur_bit = static_cast<int8_t>(-cur_bit);
        snap = make_chan_snap(sys_ms++, 7, 2, static_cast<uint32_t>(1001 + ms), cur_bit * 1500);
        cm.process_1ms_epoch(snap, log_cb);
        if (ms == 998) {
            ui = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                                      active, free_ch, latest_week, log_cb, log_cb);
            assert(!ui[0].bit_synced);
        }
    }
    assert(last_log.find("BIT SYNC LOCKED PRN 7 | Bin: 13") != std::string::npos);
    ui = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                              active, free_ch, latest_week, log_cb, log_cb);
    assert(ui[0].bit_synced && ui[0].state_str == "BITSYN");

    // 3. Feed valid TLM+HOW bits aligned to bin 13 -> NavDecoder achieves subframe sync
    const auto bits = build_nav_bitstream(33334U, 1);
    for (int ms = 0; ms < 1300; ++ms) {
        const size_t bidx = static_cast<size_t>((ms + (20 - target_bin)) / 20);
        const int8_t bval = (bidx < bits.size()) ? bits[bidx] : -1;
        snap = make_chan_snap(sys_ms++, 7, 2, static_cast<uint32_t>(2001 + ms), bval * 1500);
        cm.process_1ms_epoch(snap, log_cb);
    }
    ui = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                              active, free_ch, latest_week, log_cb, log_cb);
    assert(ui[0].state_str == "SUBFRM" && ui[0].parity_pass >= 2);
}

void test_hatch_100s_convergence_and_cycle_slip_reset() {
    Ephemeris eph{};
    eph.prn = 8;
    eph.isValid = true;
    eph.isVerified = true;
    eph.weekNumber = 350U;
    eph.toe = 200000U;
    ConstellationManager::getInstance().commitEphemeris(8, eph);

    ChannelManager cm;
    const std::set<uint8_t> masked;
    std::map<uint8_t, std::chrono::steady_clock::time_point> cooldowns;
    ipc_queue_t cmd_q;
    uint32_t latest_week = 0;
    int active = 0, free_ch = -1;
    std::string last_log;
    auto log_cb = [&](const std::string& msg) { last_log = msg; };

    const double irq_ms = static_cast<double>(L1IF_HW_EPOCH_TICKS) / L1IF_SAMPLES_PER_MS_D;
    const double doppler_hz = 1250.0;
    const double step_sub_ms = (irq_ms - 1.0) + (doppler_hz / 1575420000.0);

    // 25 subframes = 150 seconds of valid continuous IS-GPS-200 nav bits
    const auto nav_bits = build_nav_bitstream(33334U, 25);
    double sub_ms_true = 0.4200;
    uint64_t sys_ms = 1;
    uint32_t nav_ms = 0;
    TrackingEpochSnapshot snap{};

    auto push_epoch = [&](float pli, double noise_samples, int8_t ip_sign) {
        double raw_sub = wrap_sub_ms(sub_ms_true + noise_samples / L1IF_SAMPLES_PER_MS_D);
        uint16_t ep_idx = static_cast<uint16_t>(
            std::llround(raw_sub * L1IF_SAMPLES_PER_MS_D) % static_cast<long long>(L1IF_HW_EPOCH_TICKS));
        const uint64_t ep = sys_ms++;
        snap = make_chan_snap(ep, 8, 10, static_cast<uint32_t>(sys_ms),
                              ip_sign * 1800, pli, static_cast<float>(doppler_hz), ep_idx);
        cm.process_1ms_epoch(snap, log_cb);
        sub_ms_true = wrap_sub_ms(sub_ms_true - step_sub_ms);
    };

    // Phase 1: 1000 ms to lock bit-sync at bin 0 (~30 flips in [12,40]; hot-start injects PRN 8 eph)
    int8_t sync_bit = -1;
    for (int ms = 0; ms < 1000; ++ms) {
        if ((ms % 20) == 0 && ((ms / 20) % 5) != 0) {
            sync_bit = static_cast<int8_t>(-sync_bit);
        }
        push_epoch(0.90f, ((ms % 2) == 0) ? 16.0 : -16.0, sync_bit);
    }
    cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                         active, free_ch, latest_week, log_cb, log_cb);

    auto run_nav_ms = [&](int count_ms, float pli, double amp_samples) {
        for (int i = 0; i < count_ms; ++i) {
            const size_t bidx = static_cast<size_t>(nav_ms / 20U);
            const int8_t bval = nav_bits[bidx % nav_bits.size()];
            const double jitter = ((i % 2) == 0) ? amp_samples : -amp_samples;
            push_epoch(pli, jitter, bval);
            nav_ms++;
        }
    };

    // Warmup gate: at 2500 ms total (< 3000 ms), Hatch filter must block PVT obs output
    run_nav_ms(1500, 0.90f, 16.0);
    assert(cm.collect_pvt_observations(snap, log_cb).empty());

    // Run to 100,000+ ms (100 s) with +/-16 sample (+/-1 chip) zero-mean code jitter
    run_nav_ms(98500, 0.90f, 16.0);

    // Inject a +80 sample (+0.00489 ms) raw perturbation on the 100 s epoch and verify attenuation
    const double truth_at_query = sub_ms_true;
    push_epoch(0.90f, +80.0, nav_bits[(nav_ms / 20U) % nav_bits.size()]);
    nav_ms++;
    auto obs_100s = cm.collect_pvt_observations(snap, log_cb);
    assert(obs_100s.size() == 1);
    assert(obs_100s[0].adr_valid && !obs_100s[0].cycle_slip);
    assert(obs_100s[0].lock_time_ms >= 100000U);
    const double expected_adr = doppler_hz * static_cast<double>(obs_100s[0].lock_time_ms - 1U) * 0.001;
    assert(std::fabs(obs_100s[0].carrier_phase_cycles - expected_adr) < 1e-2);
    assert(std::fabs(wrapped_diff_ms(obs_100s[0].sub_ms, truth_at_query)) < 5e-5);

    // Cycle-slip Part A: PLI drop (< 0.55) resets Hatch & ADR and latches cycle_slip
    run_nav_ms(1, 0.20f, 0.0);
    run_nav_ms(500, 0.90f, 8.0);
    assert(cm.collect_pvt_observations(snap, log_cb).empty());

    run_nav_ms(2500, 0.90f, 8.0);
    auto obs_slip = cm.collect_pvt_observations(snap, log_cb);
    assert(obs_slip.size() == 1);
    assert(obs_slip[0].adr_valid && obs_slip[0].cycle_slip);
    assert(obs_slip[0].lock_time_ms == 3000U);

    // Cycle-slip flag clears after read
    run_nav_ms(20, 0.90f, 8.0);
    auto obs_after = cm.collect_pvt_observations(snap, log_cb);
    assert(obs_after.size() == 1 && !obs_after[0].cycle_slip);

    // Cycle-slip Part B: > 0.05 ms code-carrier divergence resets Hatch smoother
    sub_ms_true = wrap_sub_ms(sub_ms_true + 0.10);
    run_nav_ms(100, 0.90f, 0.0);
    assert(cm.collect_pvt_observations(snap, log_cb).empty());
    run_nav_ms(2900, 0.90f, 0.0);
    const double truth_shifted = wrap_sub_ms(sub_ms_true + step_sub_ms);
    auto obs_div = cm.collect_pvt_observations(snap, log_cb);
    assert(obs_div.size() == 1);
    assert(std::fabs(wrapped_diff_ms(obs_div[0].sub_ms, truth_shifted)) < 5e-4);

    // Telemetry gap triggers soft resync
    sys_ms += 15;
    push_epoch(0.90f, 0.0, 1);
    assert(last_log.find("TELEMETRY GAP") != std::string::npos);
    auto ui_gap = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                                       active, free_ch, latest_week, log_cb, log_cb);
    assert(!ui_gap[0].bit_synced);
}

} // namespace

int main() {
    test_gps_20ms_bit_sync_histogram_lock();
    test_hatch_100s_convergence_and_cycle_slip_reset();

    std::printf("[PASS] test_channel_sync\n");
    return 0;
}
