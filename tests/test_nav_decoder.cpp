#include "ChannelManager.hpp"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "NavDecoder.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>

// Host unit test stub: NavDecoder/NavAlmanac call EepromStorage::queue_subframe
EepromStorage::EepromStorage() : running_(false) {}
EepromStorage::~EepromStorage() = default;
EepromStorage& EepromStorage::getInstance() {
    static EepromStorage s;
    return s;
}
void EepromStorage::queue_subframe(int, int, int, const uint32_t[10]) {}

namespace {

constexpr double GPS_PI = 3.1415926535898;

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
        bool solved = false;
        for (uint32_t t = 0; t < 4; ++t) {
            uint32_t cand = (payload & 0xFFFFFCU) | t;
            calc_parity(cand, d29, d30, p);
            if (p[4] == 0U && p[5] == 0U) {
                payload = cand;
                solved = true;
                break;
            }
        }
        assert(solved);
    } else {
        calc_parity(payload, d29, d30, p);
    }

    const uint32_t tx_data = d30 ? (~payload & 0xFFFFFFU) : payload;
    const uint32_t pbits = (p[0] << 5) | (p[1] << 4) | (p[2] << 3) | (p[3] << 2) | (p[4] << 1) | p[5];
    d29 = static_cast<int>(p[4]);
    d30 = static_cast<int>(p[5]);
    return (tx_data << 6) | pbits;
}

void feed_word(NavDecoder& dec, uint32_t w30, bool invert) {
    for (int b = 29; b >= 0; --b) {
        int8_t bit = ((w30 >> b) & 1U) ? 1 : -1;
        dec.process_bit(invert ? static_cast<int8_t>(-bit) : bit);
    }
}

void feed_subframe(NavDecoder& dec, const std::array<uint32_t, 10>& words,
                   int& d29, int& d30, bool invert) {
    for (int w = 0; w < 10; ++w) {
        const bool ztail = (w == 1 || w == 9);
        const uint32_t w30 = encode_gps_word(words[w], d29, d30, ztail);
        feed_word(dec, w30, invert);
    }
}

std::array<uint32_t, 10> build_sf1(uint32_t tow_count, uint32_t week_mod1024,
                                   uint8_t iodc_lsb, uint32_t toc_sec, double af0_sec) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_count & 0x1FFFFU) << 7) | (1U << 2);
    w[2] = (week_mod1024 & 0x3FFU) << 14;
    w[6] = 0U;
    w[7] = (static_cast<uint32_t>(iodc_lsb) << 16) | ((toc_sec / 16U) & 0xFFFFU);
    w[8] = 0U;
    const int32_t af0_raw = static_cast<int32_t>(std::llround(af0_sec * std::pow(2.0, 31)));
    w[9] = (static_cast<uint32_t>(af0_raw) & 0x3FFFFFU) << 2;
    return w;
}

std::array<uint32_t, 10> build_sf2(uint32_t tow_count, uint8_t iode,
                                   uint32_t toe_sec, double sqrta, double ecc) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_count & 0x1FFFFU) << 7) | (2U << 2);
    w[2] = (static_cast<uint32_t>(iode) << 16);
    const uint32_t e_raw = static_cast<uint32_t>(std::llround(ecc * std::pow(2.0, 33)));
    const uint32_t sa_raw = static_cast<uint32_t>(std::llround(sqrta * std::pow(2.0, 19)));
    w[5] = (e_raw >> 24) & 0xFFU;
    w[6] = e_raw & 0xFFFFFFU;
    w[7] = (sa_raw >> 24) & 0xFFU;
    w[8] = sa_raw & 0xFFFFFFU;
    w[9] = ((toe_sec / 16U) & 0xFFFFU) << 8;
    return w;
}

std::array<uint32_t, 10> build_sf3(uint32_t tow_count, uint8_t iode, double i0_rad) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_count & 0x1FFFFU) << 7) | (3U << 2);
    const int32_t i0_raw = static_cast<int32_t>(std::llround((i0_rad / GPS_PI) * std::pow(2.0, 31)));
    const uint32_t i0_u = static_cast<uint32_t>(i0_raw);
    w[4] = (i0_u >> 24) & 0xFFU;
    w[5] = i0_u & 0xFFFFFFU;
    w[9] = (static_cast<uint32_t>(iode) << 16);
    return w;
}

void test_dual_copy_staging_and_iode_mismatch() {
    NavDecoder dec(12);
    int raw_frames = 0;
    dec.set_raw_frame_callback([&](uint8_t prn, uint8_t len, double, const uint8_t*) {
        assert(prn == 12 && len == 30U);
        raw_frames++;
    });

    int d29 = 0, d30 = 0;
    // Two leading zero bits establish prev_d29 = 0, prev_d30 = 0 in the 62-bit search window
    dec.process_bit(-1);
    dec.process_bit(-1);

    // Mismatched IODE (SF1=42, SF2=42, SF3=99) must NOT commit ephemeris
    feed_subframe(dec, build_sf1(33600, 350, 42, 201600, -1.25e-4), d29, d30, false);
    feed_subframe(dec, build_sf2(33601, 42, 201600, 5153.625, 0.0085), d29, d30, false);
    feed_subframe(dec, build_sf3(33602, 99, 0.96), d29, d30, false);
    assert(dec.is_synced() && raw_frames == 3);
    assert(dec.has_sf1() && dec.has_sf2() && dec.has_sf3());
    assert(!dec.has_ephemeris());

    // First complete matching IODE/IODC set (42): valid, but PROVISIONAL (isVerified == false)
    feed_subframe(dec, build_sf3(33603, 42, 0.96), d29, d30, false);
    assert(dec.has_ephemeris());
    const Ephemeris e1 = dec.get_ephemeris();
    assert(e1.isValid && !e1.isVerified);
    assert(e1.weekNumber == 350U && e1.toc == 201600U && e1.toe == 201600U);
    assert(std::fabs(e1.sqrta - 5153.625) < 1e-4);
    assert(std::fabs(e1.ecc - 0.0085) < 1e-7);
    assert(std::fabs(e1.af0 - (-1.25e-4)) < 1e-7);

    // New IODE/TOE (43 / 208800) before verification replaces provisional eph, still unverified
    feed_subframe(dec, build_sf1(33604, 350, 43, 208800, -1.20e-4), d29, d30, false);
    feed_subframe(dec, build_sf2(33605, 43, 208800, 5153.750, 0.0086), d29, d30, false);
    feed_subframe(dec, build_sf3(33606, 43, 0.96), d29, d30, false);
    assert(dec.has_ephemeris());
    assert(dec.get_ephemeris().toe == 208800U);
    assert(!dec.get_ephemeris().isVerified);

    // Second matching copy of IODE=43 / TOE=208800 promotes isVerified -> true
    feed_subframe(dec, build_sf1(33607, 350, 43, 208800, -1.20e-4), d29, d30, false);
    feed_subframe(dec, build_sf2(33608, 43, 208800, 5153.750, 0.0086), d29, d30, false);
    feed_subframe(dec, build_sf3(33609, 43, 0.96), d29, d30, false);
    assert(dec.has_ephemeris() && dec.get_ephemeris().isVerified);
}

void test_inverted_polarity_and_costas_slip() {
    NavDecoder dec(19);
    int d29 = 0, d30 = 0;
    // Start fully inverted (180-deg BPSK lock)
    dec.process_bit(1);
    dec.process_bit(1);

    feed_subframe(dec, build_sf1(1000, 400, 77, 7200, 5.0e-5), d29, d30, true);
    feed_subframe(dec, build_sf2(1001, 77, 7200, 5153.5, 0.005), d29, d30, true);
    feed_subframe(dec, build_sf3(1002, 77, 0.95), d29, d30, true);
    assert(dec.is_synced() && dec.has_ephemeris() && !dec.get_ephemeris().isVerified);

    // Mid-stream 180-deg Costas phase slip back to normal polarity
    feed_subframe(dec, build_sf1(1003, 400, 77, 7200, 5.0e-5), d29, d30, false);
    feed_subframe(dec, build_sf2(1004, 77, 7200, 5153.5, 0.005), d29, d30, false);
    feed_subframe(dec, build_sf3(1005, 77, 0.95), d29, d30, false);
    assert(dec.is_synced() && dec.get_ephemeris().isVerified);

    // Three consecutive bad-parity words must drop frame sync
    for (int bad = 0; bad < 3; ++bad) {
        const uint32_t valid_w = encode_gps_word(0x123456U, d29, d30, false);
        feed_word(dec, valid_w ^ 0x000001U, false);
    }
    assert(!dec.is_synced() && dec.get_parity_fail_count() >= 3);
}

void test_week_boundary_tow_wrap() {
    NavDecoder dec(5);
    int d29 = 0, d30 = 0;
    dec.process_bit(-1);
    dec.process_bit(-1);

    // TOW count 0 => subframe spans [604794, 604800) s and wraps to 0.0 s at Word 10
    const auto sf1 = build_sf1(0, 1023, 11, 0, 0.0);
    for (int w = 0; w < 2; ++w) {
        feed_word(dec, encode_gps_word(sf1[w], d29, d30, w == 1), false);
    }
    assert(dec.is_synced() && dec.get_tow() == 0U);
    assert(std::fabs(dec.get_current_bit_tx_time_sec() - 604795.2) < 1e-9);

    for (int w = 2; w < 10; ++w) {
        feed_word(dec, encode_gps_word(sf1[w], d29, d30, w == 9), false);
    }
    assert(std::fabs(dec.get_current_bit_tx_time_sec() - 0.0) < 1e-9);
}

void test_monotonic_gps_week_rollover_protection() {
    ChannelManager cm;
    uint32_t latest_gps_week = 0;
    uint64_t sys_ms = 1;
    uint32_t assign_seq = 1;
    const std::set<uint8_t> masked;
    std::map<uint8_t, std::chrono::steady_clock::time_point> cooldowns;
    ipc_queue_t cmd_q;
    auto noop = [](const std::string&) {};

    auto apply_week = [&](uint8_t prn, uint32_t week) {
        Ephemeris e{};
        e.prn = prn;
        e.isValid = true;
        e.isVerified = true;
        e.weekNumber = week;
        e.toe = 200000U;
        ConstellationManager::getInstance().commitEphemeris(prn, e);

        // 1000 ms of clean 20 ms nav bit transitions (~30 flips in [12,40]) locks bit-sync and injects stored eph
        assign_seq++;
        int8_t cur_bit = -1;
        TrackingEpochSnapshot snap{};
        for (int ms = 0; ms < 1000; ++ms) {
            if ((ms % 20) == 0 && ((ms / 20) % 5) != 0) {
                cur_bit = static_cast<int8_t>(-cur_bit);
            }
            snap = {};
            snap.epoch_counter_ms = sys_ms++;
            auto& ch = snap.channels[0];
            ch.prn = prn;
            ch.state = TrackingState::NARROW_TRACKING;
            ch.pli = 0.90f;
            ch.c_n0_db_hz = 45.0f;
            ch.tracked_ms = static_cast<uint32_t>(ms + 1);
            ch.assign_seq = assign_seq;
            ch.i_prompt = cur_bit * 1000;
            cm.process_1ms_epoch(snap, noop);
        }

        int active = 0, free_ch = -1;
        auto ui = cm.update_and_get_ui(snap, masked, cooldowns, &cmd_q,
                                       active, free_ch, latest_gps_week, noop, noop);
        assert(ui[0].eph_locked);
    };

    apply_week(1, 1022U);
    assert(latest_gps_week == 1022U);

    apply_week(2, 1023U);
    assert(latest_gps_week == 1023U);

    // Stale backward week must be rejected
    apply_week(3, 1021U);
    assert(latest_gps_week == 1023U);

    // 10-bit rollover forward (1023 -> 1) must be accepted
    apply_week(4, 1U);
    assert(latest_gps_week == 1U);

    // Pre-rollover stale week (1023) after crossing rollover must be rejected
    apply_week(5, 1023U);
    assert(latest_gps_week == 1U);

    // Uninitialized week 0 must never clobber latest_gps_week
    apply_week(6, 0U);
    assert(latest_gps_week == 1U);
}

} // namespace

int main() {
    test_dual_copy_staging_and_iode_mismatch();
    test_inverted_polarity_and_costas_slip();
    test_week_boundary_tow_wrap();
    test_monotonic_gps_week_rollover_protection();

    std::printf("[PASS] test_nav_decoder\n");
    return 0;
}
