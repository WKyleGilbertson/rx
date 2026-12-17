#include "WaasDecoder.hpp"
#include "waas_decoder_c.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

void set_bits(uint8_t* bits, int start, int len, uint32_t val) {
    for (int i = 0; i < len; ++i) {
        bits[start + i] = static_cast<uint8_t>((val >> (len - 1 - i)) & 1U);
    }
}

uint32_t compute_crc24q(const uint8_t* bits226) {
    uint32_t crc = 0;
    for (int i = 0; i < 226; ++i) {
        uint32_t b = bits226[i] & 1U;
        uint32_t msb = (crc >> 23) & 1U;
        crc = ((crc << 1) & 0xFFFFFFU) ^ ((msb ^ b) ? 0x864CFBU : 0U);
    }
    return crc;
}

void build_waas_frame(uint8_t frame[250], uint8_t preamble, uint8_t mt, uint8_t ura = 2U) {
    std::memset(frame, 0, 250U);
    set_bits(frame, 0, 8, preamble);
    set_bits(frame, 8, 6, mt);
    if (mt == 9U) {
        set_bits(frame, 14, 8, 0U);
        set_bits(frame, 22, 13, 3000U);                  // t0 = 48000 s
        set_bits(frame, 35, 4, ura);
        set_bits(frame, 39, 30, static_cast<uint32_t>(-300000000)); // X = -24,000,000.0 m
        set_bits(frame, 69, 30, static_cast<uint32_t>(-400000000)); // Y = -32,000,000.0 m
        set_bits(frame, 99, 25, static_cast<uint32_t>(25000));      // Z = +10,000.0 m
    }
    set_bits(frame, 226, 24, compute_crc24q(frame));
}

void pack_frame_bytes(const uint8_t bits[250], uint8_t out[32]) {
    std::memset(out, 0, 32U);
    for (int i = 0; i < 250; ++i) {
        if (bits[i] & 1U) out[i >> 3] |= static_cast<uint8_t>(1U << (7 - (i & 7)));
    }
}

void feed_conv_bits(l1if_c_waas_decoder_t* dec, int& state, const uint8_t* bits, int n,
                    int32_t amp, l1if_c_waas_frame_event_t* last_ev, int* emitted_count) {
    for (int i = 0; i < n; ++i) {
        int sr = (static_cast<int>(bits[i] & 1U) << 6) | state;
        int g1 = __builtin_popcount(sr & 0x79) % 2;
        int g2 = __builtin_popcount(sr & 0x5B) % 2;
        l1if_c_waas_frame_event_t ev{};
        if (l1if_c_waas_decoder_process_soft_symbol(dec, g1 ? -amp : amp, last_ev ? &ev : nullptr)) {
            if (last_ev) *last_ev = ev;
            if (emitted_count) (*emitted_count)++;
        }
        if (l1if_c_waas_decoder_process_soft_symbol(dec, g2 ? -amp : amp, last_ev ? &ev : nullptr)) {
            if (last_ev) *last_ev = ev;
            if (emitted_count) (*emitted_count)++;
        }
        state = (static_cast<int>(bits[i] & 1U) << 5) | (state >> 1);
    }
}

void test_cpp_wrapper_mt9_viterbi() {
    uint8_t frame[250];
    build_waas_frame(frame, 0x53U, 9U, 2U);

    assert(WaasDecoder::check_crc24(frame, 0));
    frame[100] ^= 1U;
    assert(!WaasDecoder::check_crc24(frame, 0));
    frame[100] ^= 1U;

    WaasDecoder dec(135);
    int state = 0;
    auto feed_bit = [&](uint8_t bit) {
        int sr = (static_cast<int>(bit) << 6) | state;
        int g1 = __builtin_popcount(sr & 0x79) % 2;
        int g2 = __builtin_popcount(sr & 0x5B) % 2;
        dec.process_soft_symbol(g1 ? -6400 : 6400);
        dec.process_soft_symbol(g2 ? -6400 : 6400);
        state = (static_cast<int>(bit) << 5) | (state >> 1);
    };
    for (int i = 0; i < 250; ++i) feed_bit(frame[i]);
    for (int i = 0; i < 80; ++i)  feed_bit(0);

    assert(dec.is_synced() && dec.has_ephemeris());
    const WaasEphemeris& e = dec.get_ephemeris();
    assert(e.toa == 48000U && e.ura == 2U);
    assert(std::fabs(e.x - (-24000000.0)) < 1e-6);
    assert(std::fabs(e.y - (-32000000.0)) < 1e-6);
    assert(std::fabs(e.z - 10000.0) < 1e-6);
}

void test_c11_guards_and_helpers() {
    l1if_c_waas_decoder_init(nullptr, 131);
    l1if_c_waas_decoder_reset_sync(nullptr);
    assert(!l1if_c_waas_check_crc24(nullptr, 0U));
    assert(!l1if_c_waas_decoder_process_soft_symbol(nullptr, 6400, nullptr));
    l1if_c_waas_frame_event_t ev{};
    assert(!l1if_c_waas_decoder_process_soft_symbol(nullptr, 6400, &ev));

    l1if_c_waas_geo_ephem_t eph{};
    l1if_c_waas_decode_mt9(nullptr, 0U, &eph);
    uint8_t frame[250];
    build_waas_frame(frame, 0x53U, 9U, 15U);
    l1if_c_waas_decode_mt9(frame, 0U, nullptr);
    l1if_c_waas_decode_mt9(frame, 0U, &eph);
    assert(!eph.is_valid && eph.ura == 15U);

    // Signed bits edge lengths: len == 0, len == 32, positive & negative
    assert(l1if_c_waas_get_signed_bits(frame, 0U, 0, 0) == 0);
    assert(l1if_c_waas_get_signed_bits(frame, 0U, 0, 32) != 0);
    assert(l1if_c_waas_get_signed_bits(frame, 0U, 39, 30) == -300000000);
    assert(l1if_c_waas_get_signed_bits(frame, 0U, 99, 25) == 25000);

    // tx_time_sec guards: NULL, unlocked, zero TOW, active TOW
    l1if_c_waas_decoder_t dec{};
    l1if_c_waas_decoder_init(&dec, 131);
    assert(l1if_c_waas_decoder_tx_time_sec(nullptr) == 0.0);
    assert(l1if_c_waas_decoder_tx_time_sec(&dec) == 0.0);
    dec.sync_locked = true;
    assert(l1if_c_waas_decoder_tx_time_sec(&dec) == 0.0);
    dec.current_msg_start_tow = 1000.0;
    dec.bits_since_lock = 25;
    assert(std::fabs(l1if_c_waas_decoder_tx_time_sec(&dec) - 1000.1) < 1e-9);
}

void test_ingest_raw_frame_and_mt_dispatch() {
    l1if_c_waas_decoder_t dec{};
    l1if_c_waas_decoder_init(&dec, 131);
    l1if_c_waas_frame_event_t ev{};
    uint8_t bits[250], raw[32];
    build_waas_frame(bits, 0x9AU, 1U);
    pack_frame_bytes(bits, raw);

    // Guards: NULL dec, NULL data, short frame_len, bad CRC, NULL out_ev
    assert(!l1if_c_waas_decoder_ingest_raw_frame(nullptr, raw, 32U, 500.0, &ev));
    assert(!l1if_c_waas_decoder_ingest_raw_frame(&dec, nullptr, 32U, 500.0, &ev));
    assert(!l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 31U, 500.0, &ev));
    raw[10] ^= 0x80U;
    assert(!l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 32U, 500.0, &ev));
    raw[10] ^= 0x80U;
    assert(l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 32U, 0.0, nullptr));
    assert(dec.sync_locked && dec.current_msg_start_tow == 0.0);

    // Exercise every branch of is_correction_msg_type + MT 9 + non-correction MTs
    const uint8_t corr_mts[] = {0U, 1U, 2U, 5U, 7U, 10U, 18U, 24U, 26U, 28U};
    for (uint8_t mt : corr_mts) {
        build_waas_frame(bits, 0x53U, mt);
        pack_frame_bytes(bits, raw);
        assert(l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 32U, 1200.0, &ev));
        assert(ev.frame_valid && ev.msg_type == mt && ev.forward_to_corrections && !ev.mt9_decoded);
    }

    const uint8_t non_corr_mts[] = {8U, 17U, 23U, 29U, 63U};
    for (uint8_t mt : non_corr_mts) {
        build_waas_frame(bits, 0xC6U, mt);
        pack_frame_bytes(bits, raw);
        assert(l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 32U, 1201.0, &ev));
        assert(ev.frame_valid && ev.msg_type == mt && !ev.forward_to_corrections && !ev.mt9_decoded);
    }

    build_waas_frame(bits, 0x53U, 9U, 2U);
    pack_frame_bytes(bits, raw);
    assert(l1if_c_waas_decoder_ingest_raw_frame(&dec, raw, 32U, 1202.0, &ev));
    assert(ev.frame_valid && ev.mt9_decoded && !ev.forward_to_corrections && dec.eph.is_valid);
}

void test_viterbi_multiframe_inverted_and_loss_of_lock() {
    l1if_c_waas_decoder_t dec{};
    l1if_c_waas_decoder_init(&dec, 138);
    l1if_c_waas_frame_event_t ev{};
    int emitted = 0, state = 0;

    uint8_t f_bad_pre[250], f1[250], f2[250], f3[250], f_corrupt[250], flush[80]{};
    // Fake preamble 0x53 with corrupted CRC before lock
    build_waas_frame(f_bad_pre, 0x53U, 2U);
    f_bad_pre[120] ^= 1U;
    build_waas_frame(f1, 0x9AU, 2U);
    build_waas_frame(f2, 0xC6U, 10U);
    build_waas_frame(f3, 0x53U, 26U);
    build_waas_frame(f_corrupt, 0x9AU, 2U);
    f_corrupt[100] ^= 1U;

    // Inverted channel (-6400): bad preamble fails CRC, then f1 locks with inv=1 and preamble=0x9A
    feed_conv_bits(&dec, state, f_bad_pre, 250, -6400, &ev, &emitted);
    assert(!dec.sync_locked && emitted == 0);
    feed_conv_bits(&dec, state, f1, 250, -6400, &ev, &emitted);
    feed_conv_bits(&dec, state, f2, 250, -6400, &ev, &emitted);
    assert(dec.sync_locked && dec.locked_inv == 1U && emitted == 1 && ev.preamble == 0x9AU);

    // Enable TOW tracking and verify post-lock frame advances current_msg_start_tow by +1.0 s
    dec.current_msg_start_tow = 5000.0;
    feed_conv_bits(&dec, state, f3, 250, -6400, &ev, &emitted);
    assert(emitted == 2 && ev.msg_type == 10U && std::fabs(dec.current_msg_start_tow - 5001.0) < 1e-9);

    // Post-lock frame with current_msg_start_tow == 0.0 (no increment) and 3 consecutive CRC fails -> unlock
    dec.current_msg_start_tow = 0.0;
    feed_conv_bits(&dec, state, f_corrupt, 250, -6400, &ev, &emitted);
    assert(emitted == 3 && ev.msg_type == 26U && dec.current_msg_start_tow == 0.0);
    feed_conv_bits(&dec, state, f_corrupt, 250, -6400, &ev, &emitted);
    assert(dec.sync_locked && dec.crc_fail_count == 1);
    feed_conv_bits(&dec, state, f_corrupt, 250, -6400, &ev, &emitted);
    assert(dec.sync_locked && dec.crc_fail_count == 2);
    feed_conv_bits(&dec, state, flush, 80, -6400, &ev, &emitted);
    assert(!dec.sync_locked && dec.crc_fail_count == 3 && dec.consec_crc_fails == 0);

    // Also verify lock on 0xC6 preamble with normal polarity & NULL out_ev
    l1if_c_waas_decoder_reset_sync(&dec);
    state = 0;
    feed_conv_bits(&dec, state, f2, 250, 6400, nullptr, nullptr);
    feed_conv_bits(&dec, state, flush, 80, 6400, nullptr, nullptr);
    assert(dec.sync_locked && dec.locked_inv == 0U);
}

} // namespace

int main() {
    test_cpp_wrapper_mt9_viterbi();
    test_c11_guards_and_helpers();
    test_ingest_raw_frame_and_mt_dispatch();
    test_viterbi_multiframe_inverted_and_loss_of_lock();

    std::printf("[PASS] test_waas_decoder\n");
    return 0;
}
