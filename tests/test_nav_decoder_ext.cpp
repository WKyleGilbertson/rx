#include "nav_decoder_c.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

uint32_t encode_word(uint32_t data24, int& d29, int& d30, bool zero_tail) {
    auto calc_p = [](uint32_t d24, int l29, int l30, uint32_t p[6]) {
        uint32_t D[25];
        for (int i = 1; i <= 24; ++i) D[i] = (d24 >> (24 - i)) & 1U;
        p[0] = (uint32_t)l29 ^ D[1] ^ D[2] ^ D[3] ^ D[5] ^ D[6] ^ D[10] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[17] ^ D[18] ^ D[20] ^ D[23];
        p[1] = (uint32_t)l30 ^ D[2] ^ D[3] ^ D[4] ^ D[6] ^ D[7] ^ D[11] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[18] ^ D[19] ^ D[21] ^ D[24];
        p[2] = (uint32_t)l29 ^ D[1] ^ D[3] ^ D[4] ^ D[5] ^ D[7] ^ D[8] ^ D[12] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[19] ^ D[20] ^ D[22];
        p[3] = (uint32_t)l30 ^ D[2] ^ D[4] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[13] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[20] ^ D[21] ^ D[23];
        p[4] = (uint32_t)l30 ^ D[1] ^ D[3] ^ D[5] ^ D[6] ^ D[7] ^ D[9] ^ D[10] ^ D[14] ^ D[15] ^ D[16] ^ D[17] ^ D[18] ^ D[21] ^ D[22] ^ D[24];
        p[5] = (uint32_t)l29 ^ D[3] ^ D[5] ^ D[6] ^ D[8] ^ D[9] ^ D[10] ^ D[11] ^ D[13] ^ D[15] ^ D[19] ^ D[22] ^ D[23] ^ D[24];
    };
    uint32_t pay = data24 & 0xFFFFFFU, p[6] = {0};
    if (zero_tail) {
        for (uint32_t t = 0; t < 4U; ++t) {
            uint32_t cand = (pay & 0xFFFFFCU) | t;
            calc_p(cand, d29, d30, p);
            if (p[4] == 0U && p[5] == 0U) { pay = cand; break; }
        }
    } else {
        calc_p(pay, d29, d30, p);
    }
    uint32_t tx = d30 ? (~pay & 0xFFFFFFU) : pay;
    uint32_t pb = (p[0] << 5) | (p[1] << 4) | (p[2] << 3) | (p[3] << 2) | (p[4] << 1) | p[5];
    d29 = static_cast<int>(p[4]);
    d30 = static_cast<int>(p[5]);
    return (tx << 6) | pb;
}

void feed_w30(l1if_c_nav_decoder_t* dec, uint32_t w30, l1if_c_nav_step_result_t* last_res, bool use_res = true) {
    for (int b = 29; b >= 0; --b) {
        int8_t bit = ((w30 >> b) & 1U) ? 1 : -1;
        l1if_c_nav_step_result_t r{};
        l1if_c_nav_decoder_process_bit(dec, bit, use_res ? &r : nullptr);
        if (use_res && last_res && (r.sync_locked_now || r.subframe_completed)) *last_res = r;
    }
}

void test_guards_parity_and_tx_wrap() {
    l1if_c_nav_decoder_init(nullptr, 1);
    l1if_c_nav_decoder_reset_sync(nullptr);
    l1if_c_nav_decoder_clear_ephemeris(nullptr);
    l1if_c_nav_decoder_inject_ephemeris(nullptr, nullptr);
    l1if_c_nav_decoder_process_bit(nullptr, 1, nullptr);
    assert(l1if_c_nav_decoder_tx_time_sec(nullptr) == 0.0);

    uint32_t w[10]{};
    uint8_t raw[30]{};
    l1if_c_nav_pack_raw_subframe(nullptr, raw);
    l1if_c_nav_pack_raw_subframe(w, nullptr);
    l1if_c_nav_decoder_decode_subframe(nullptr, 1, nullptr, nullptr);
    l1if_c_nav_decoder_ingest_stored_subframe(nullptr, 1, w, nullptr, nullptr);

    l1if_c_nav_decoder_t dec{};
    l1if_c_nav_decoder_init(&dec, 11);
    l1if_c_nav_decoder_inject_ephemeris(&dec, nullptr);
    l1if_c_nav_decoder_ingest_stored_subframe(&dec, 1, nullptr, nullptr, nullptr);
    assert(l1if_c_nav_decoder_tx_time_sec(&dec) == 0.0);
    dec.frame_sync = true;
    assert(l1if_c_nav_decoder_tx_time_sec(&dec) == 0.0); // start_tow < 0
    dec.current_subframe_start_tow = 604794.0;
    dec.word_counter = 10;
    dec.subframe_bit_idx = 5; // 604794 + 305*0.02 = 604800.1 -> wraps to 0.1
    assert(std::fabs(l1if_c_nav_decoder_tx_time_sec(&dec) - 0.1) < 1e-9);

    l1if_c_gps_ephem_t e{};
    e.prn = 11; e.toe = 7200U;
    l1if_c_nav_decoder_inject_ephemeris(&dec, &e);
    assert(dec.ephemeris.is_valid);
    l1if_c_nav_decoder_clear_ephemeris(&dec);
    assert(!dec.ephemeris.is_valid);

    // Flip each of the 6 parity bits individually to hit all branches of l1if_c_nav_is_parity_valid
    int d29 = 0, d30 = 0;
    uint32_t good = encode_word(0x123456U, d29, d30, false);
    assert(l1if_c_nav_is_parity_valid(good, 0, 0));
    for (int pb = 0; pb < 6; ++pb) assert(!l1if_c_nav_is_parity_valid(good ^ (1U << pb), 0, 0));
}

void test_decode_subframe_verification_and_stored_ingest() {
    l1if_c_nav_decoder_t dec{};
    l1if_c_nav_decoder_init(&dec, 14);
    auto make_sfs = [](uint8_t iode, uint32_t toe, double sqrta, double af0) {
        std::array<std::array<uint32_t, 10>, 3> s{};
        s[0][1] = (1000U << 7) | (1U << 2);
        s[0][2] = (400U << 14);
        s[0][7] = (static_cast<uint32_t>(iode) << 16) | ((toe / 16U) & 0xFFFFU);
        int32_t af0_r = static_cast<int32_t>(std::llround(af0 * std::pow(2.0, 31)));
        s[0][9] = (static_cast<uint32_t>(af0_r) & 0x3FFFFFU) << 2;
        s[1][1] = (1001U << 7) | (2U << 2);
        s[1][2] = (static_cast<uint32_t>(iode) << 16);
        uint32_t sa_r = static_cast<uint32_t>(std::llround(sqrta * std::pow(2.0, 19)));
        s[1][7] = (sa_r >> 24) & 0xFFU; s[1][8] = sa_r & 0xFFFFFFU;
        s[1][9] = ((toe / 16U) & 0xFFFFU) << 8;
        s[2][1] = (1002U << 7) | (3U << 2);
        s[2][9] = (static_cast<uint32_t>(iode) << 16);
        return s;
    };

    // Subframe 5 and unsupported subframe 6 via stored ingest (both NULL and non-NULL outputs)
    uint32_t sf5[10]{};
    bool need_alm = false;
    l1if_c_eph_event_t ev = L1IF_C_EPH_EVENT_NONE;
    l1if_c_nav_decoder_ingest_stored_subframe(&dec, 5, sf5, &need_alm, &ev);
    assert(need_alm && ev == L1IF_C_EPH_EVENT_NONE);
    l1if_c_nav_decoder_ingest_stored_subframe(&dec, 5, sf5, nullptr, nullptr);
    l1if_c_nav_decoder_ingest_stored_subframe(&dec, 6, sf5, &need_alm, &ev);
    assert(!need_alm);

    // 1. First lock with toe == 0 -> provisional
    auto set0 = make_sfs(10U, 0U, 5153.5, 1.0e-5);
    for (int k = 0; k < 3; ++k) l1if_c_nav_decoder_ingest_stored_subframe(&dec, k + 1, set0[k].data(), &need_alm, &ev);
    assert(dec.ephemeris.is_valid && !dec.ephemeris.is_verified && ev == L1IF_C_EPH_EVENT_FIRST_LOCK);

    // 2. Same toe==0, different sqrta (new iode=11 avoids commit on SF1) -> matches_prior false (sqrta branch)
    auto set1 = make_sfs(11U, 0U, 5154.0, 1.0e-5);
    for (int k = 0; k < 3; ++k) l1if_c_nav_decoder_ingest_stored_subframe(&dec, k + 1, set1[k].data(), &need_alm, &ev);
    assert(!dec.ephemeris.is_verified && ev == L1IF_C_EPH_EVENT_NONE);

    // 3. Same toe==0 & sqrta, different af0 (new iode=12) -> matches_prior false (af0 branch)
    auto set2 = make_sfs(12U, 0U, 5154.0, 5.0e-5);
    for (int k = 0; k < 3; ++k) l1if_c_nav_decoder_ingest_stored_subframe(&dec, k + 1, set2[k].data(), &need_alm, &ev);
    assert(!dec.ephemeris.is_verified);

    // 4. Matching copy -> promoted to verified (and commit with NULL out_eph_event)
    for (int k = 0; k < 3; ++k) l1if_c_nav_decoder_ingest_stored_subframe(&dec, k + 1, set2[k].data(), nullptr, nullptr);
    assert(dec.ephemeris.is_verified);
}

void test_search_rejections_and_synced_faults() {
    l1if_c_nav_decoder_t dec{};
    l1if_c_nav_decoder_init(&dec, 22);
    l1if_c_nav_step_result_t res{};

    auto push_search_pair = [&](uint32_t w1_d24, bool corrupt_w1, uint32_t w2_d24, bool ztail_w2, bool corrupt_w2, bool use_res) {
        l1if_c_nav_decoder_reset_sync(&dec);
        l1if_c_nav_decoder_process_bit(&dec, -1, nullptr);
        l1if_c_nav_decoder_process_bit(&dec, -1, nullptr);
        int d29 = 0, d30 = 0;
        uint32_t w1 = encode_word(w1_d24, d29, d30, false);
        if (corrupt_w1) w1 ^= 1U;
        uint32_t w2 = encode_word(w2_d24, d29, d30, ztail_w2);
        if (corrupt_w2) w2 ^= 1U;
        feed_w30(&dec, w1, &res, use_res);
        feed_w30(&dec, w2, &res, use_res);
    };

    // Search-mode rejections: bad W1 parity, bad W2 parity, non-zero W2 d29/d30, invalid sf_id (0 & 6)
    push_search_pair(0x8B0000U, true,  (100U << 7) | (1U << 2), true,  false, true);
    assert(!dec.frame_sync);
    push_search_pair(0x8B0000U, false, (100U << 7) | (1U << 2), true,  true,  true);
    assert(!dec.frame_sync);
    // Find a W2 data value without zero-tail that produces w2_d29 != 0 and one with w2_d29 == 0, w2_d30 == 1
    for (uint32_t k = 0; k < 16U; ++k) {
        int a = 0, b = 0;
        encode_word(0x8B0000U, a, b, false);
        encode_word((100U << 7) | (1U << 2) | k, a, b, false);
        if (a != b) push_search_pair(0x8B0000U, false, (100U << 7) | (1U << 2) | k, false, false, true);
    }
    assert(!dec.frame_sync);
    // Use a W1 whose d30 == 1 (exercises w1_d30 ? (~w2>>6) : (w2>>6)) with invalid sf_id 0 and 6
    uint32_t w1_d30_1 = 0x8B0000U;
    for (uint32_t t = 0; t < 64U; ++t) {
        int a = 0, b = 0;
        encode_word(0x8B0000U | t, a, b, false);
        if (b == 1) { w1_d30_1 = 0x8B0000U | t; break; }
    }
    push_search_pair(w1_d30_1, false, (100U << 7) | (0U << 2), true, false, true);
    assert(!dec.frame_sync);
    push_search_pair(w1_d30_1, false, (100U << 7) | (6U << 2), true, false, true);
    assert(!dec.frame_sync);

    // Lock with out_res == nullptr, complete SF4 page 56 (maps page_id->25), then mid-word Costas slip,
    // then SF5 completion with out_res == nullptr, then synced bad preamble & bad sf_id (0, 6) & tow==0
    push_search_pair(w1_d30_1, false, (100U << 7) | (4U << 2), true, false, false);
    assert(dec.frame_sync && dec.subframe_id == 4);
    int d29 = dec.d29_star, d30 = dec.d30_star;
    for (int w = 2; w < 10; ++w) {
        uint32_t d24 = (w == 2) ? ((1U << 22) | (56U << 16)) : 0x05A5A0U;
        feed_w30(&dec, encode_word(d24, d29, d30, w == 9), &res, true);
    }
    assert(res.subframe_completed && res.page_id == 25 && res.need_almanac_decode);

    // Next subframe (SF5, tow == 0) with out_res == nullptr
    feed_w30(&dec, encode_word(0x8B0000U, d29, d30, false), nullptr, false);
    feed_w30(&dec, encode_word((0U << 7) | (5U << 2), d29, d30, true), nullptr, false);
    assert(dec.frame_sync && dec.tow == 0U && dec.subframe_id == 5);
    for (int w = 2; w < 10; ++w) {
        feed_w30(&dec, encode_word(0x05A5A0U, d29, d30, w == 9), nullptr, false);
    }
    assert(dec.frame_sync && dec.word_counter == 0);

    // Synced Word 1 with bad preamble (0x55 != 0x8B) drops sync
    feed_w30(&dec, encode_word(0x550000U, d29, d30, false), &res, true);
    assert(!dec.frame_sync);

    // Synced Word 2 with sf_id == 0 and sf_id == 6 drops sync
    const uint32_t bad_sfs[2] = {0U, 6U};
    for (uint32_t bad_sf : bad_sfs) {
        push_search_pair(0x8B0000U, false, (200U << 7) | (1U << 2), true, false, true);
        d29 = dec.d29_star; d30 = dec.d30_star;
        for (int w = 2; w < 10; ++w) feed_w30(&dec, encode_word(0U, d29, d30, w == 9), nullptr, false);
        feed_w30(&dec, encode_word(0x8B0000U, d29, d30, false), nullptr, false);
        feed_w30(&dec, encode_word((201U << 7) | (bad_sf << 2), d29, d30, true), nullptr, false);
        assert(!dec.frame_sync);
    }
}

} // namespace

int main() {
    test_guards_parity_and_tx_wrap();
    test_decode_subframe_verification_and_stored_ingest();
    test_search_rejections_and_synced_faults();

    std::printf("[PASS] test_nav_decoder_ext\n");
    return 0;
}
