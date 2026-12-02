#include "WaasDecoder.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

static void set_bits(uint8_t* bits, int start, int len, uint32_t val) {
    for (int i = 0; i < len; ++i) {
        bits[start + i] = (uint8_t)((val >> (len - 1 - i)) & 1U);
    }
}

static uint32_t compute_crc24q(const uint8_t* bits226) {
    uint32_t crc = 0;
    for (int i = 0; i < 226; ++i) {
        uint32_t b = bits226[i] & 1U;
        uint32_t msb = (crc >> 23) & 1U;
        crc = ((crc << 1) & 0xFFFFFFU) ^ ((msb ^ b) ? 0x864CFBU : 0U);
    }
    return crc;
}

int main() {
    uint8_t frame[250];
    std::memset(frame, 0, sizeof(frame));

    set_bits(frame, 0, 8, 0x53U);       // Preamble
    set_bits(frame, 8, 6, 9U);          // MT 9
    set_bits(frame, 14, 8, 0U);         // Reserved / IODN
    set_bits(frame, 22, 13, 3000U);     // t0 = 48000 s
    set_bits(frame, 35, 4, 2U);         // URA = 2 (< 15 => valid)
    set_bits(frame, 39, 30, (uint32_t)(-300000000)); // X = -24,000,000.0 m
    set_bits(frame, 69, 30, (uint32_t)(-400000000)); // Y = -32,000,000.0 m
    set_bits(frame, 99, 25, (uint32_t)(25000));      // Z = +10,000.0 m

    uint32_t crc = compute_crc24q(frame);
    set_bits(frame, 226, 24, crc);

    assert(WaasDecoder::check_crc24(frame, 0));
    frame[100] ^= 1U;
    assert(!WaasDecoder::check_crc24(frame, 0));
    frame[100] ^= 1U;

    // Convolutionally encode (G1=171 oct, G2=133 oct) + 80 flush bits
    WaasDecoder dec(135);
    int state = 0;
    auto feed_bit = [&](uint8_t bit) {
        int sr = ((int)bit << 6) | state;
        int g1 = __builtin_popcount(sr & 0x79) % 2;
        int g2 = __builtin_popcount(sr & 0x5B) % 2;
        dec.process_soft_symbol(g1 ? -6400 : 6400);
        dec.process_soft_symbol(g2 ? -6400 : 6400);
        state = ((int)bit << 5) | (state >> 1);
    };

    for (int i = 0; i < 250; ++i) feed_bit(frame[i]);
    for (int i = 0; i < 80; ++i)  feed_bit(0);

    assert(dec.is_synced());
    assert(dec.has_ephemeris());
    const WaasEphemeris& e = dec.get_ephemeris();
    assert(e.toa == 48000U);
    assert(e.ura == 2U);
    assert(std::fabs(e.x - (-24000000.0)) < 1e-6);
    assert(std::fabs(e.y - (-32000000.0)) < 1e-6);
    assert(std::fabs(e.z - 10000.0) < 1e-6);

    std::printf("[PASS] test_waas_decoder\n");
    return 0;
}
