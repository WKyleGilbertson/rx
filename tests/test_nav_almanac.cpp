#include "nav_almanac_c.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

constexpr double GPS_PI = 3.1415926535898;

uint32_t mask_signed(int32_t v, int bits) {
    return static_cast<uint32_t>(v) & ((1U << bits) - 1U);
}

std::array<uint32_t, 10> encode_almanac_words(
    uint8_t data_id, uint8_t sv_id, uint16_t ecc_raw, uint8_t toa_raw,
    int16_t di_raw, int16_t omega_dot_raw, uint8_t health, uint32_t sqrta_raw,
    int32_t omega0_raw, int32_t omega_raw, int32_t m0_raw,
    int16_t af0_raw, int16_t af1_raw)
{
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = (5U << 2);
    w[2] = (static_cast<uint32_t>(data_id & 0x03U) << 22) |
           (static_cast<uint32_t>(sv_id & 0x3FU) << 16) |
           static_cast<uint32_t>(ecc_raw);
    w[3] = (static_cast<uint32_t>(toa_raw) << 16) | mask_signed(di_raw, 16);
    w[4] = (mask_signed(omega_dot_raw, 16) << 8) | static_cast<uint32_t>(health);
    w[5] = sqrta_raw & 0xFFFFFFU;
    w[6] = mask_signed(omega0_raw, 24);
    w[7] = mask_signed(omega_raw, 24);
    w[8] = mask_signed(m0_raw, 24);

    const uint32_t af0_u = mask_signed(af0_raw, 11);
    const uint32_t af0_msb = (af0_u >> 3) & 0xFFU;
    const uint32_t af0_lsb = af0_u & 0x07U;
    const uint32_t af1_u = mask_signed(af1_raw, 11);
    w[9] = (af0_msb << 16) | (af1_u << 5) | (af0_lsb << 2);
    return w;
}

std::array<uint32_t, 10> encode_iono_utc_words(
    const int8_t alpha[4], const int8_t beta[4],
    int32_t a1_raw, int32_t a0_raw,
    uint8_t tot_raw, uint8_t wnt, int8_t dt_ls,
    uint8_t wn_lsf, uint8_t dn, int8_t dt_lsf)
{
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = (4U << 2);
    w[2] = (1U << 22) | (56U << 16) |
           (mask_signed(alpha[0], 8) << 8) | mask_signed(alpha[1], 8);
    w[3] = (mask_signed(alpha[2], 8) << 16) |
           (mask_signed(alpha[3], 8) << 8) |
           mask_signed(beta[0], 8);
    w[4] = (mask_signed(beta[1], 8) << 16) |
           (mask_signed(beta[2], 8) << 8) |
           mask_signed(beta[3], 8);
    w[5] = mask_signed(a1_raw, 24);

    const uint32_t a0_u = static_cast<uint32_t>(a0_raw);
    w[6] = (a0_u >> 8) & 0xFFFFFFU;
    w[7] = ((a0_u & 0xFFU) << 16) |
           (static_cast<uint32_t>(tot_raw) << 8) |
           static_cast<uint32_t>(wnt);
    w[8] = (mask_signed(dt_ls, 8) << 16) |
           (static_cast<uint32_t>(wn_lsf) << 8) |
           static_cast<uint32_t>(dn);
    w[9] = (mask_signed(dt_lsf, 8) << 16);
    return w;
}

void test_extend_sign() {
    // Boundary bit widths: <= 0 and >= 32 pass through unchanged
    assert(l1if_c_extend_sign(0x000000FFU, 0) == 255);
    assert(l1if_c_extend_sign(0x000000FFU, -4) == 255);
    assert(l1if_c_extend_sign(0x80000000U, 32) == static_cast<int32_t>(0x80000000U));
    assert(l1if_c_extend_sign(0xFFFFFFFEU, 33) == -2);

    // Positive & negative values across 8, 11, 16, and 24-bit widths
    assert(l1if_c_extend_sign(0x7FU, 8) == 127);
    assert(l1if_c_extend_sign(0x80U, 8) == -128);
    assert(l1if_c_extend_sign(0x3FFU, 11) == 1023);
    assert(l1if_c_extend_sign(0x7FFU, 11) == -1);
    assert(l1if_c_extend_sign(0x400U, 11) == -1024);
    assert(l1if_c_extend_sign(0x7FFFU, 16) == 32767);
    assert(l1if_c_extend_sign(0x8000U, 16) == -32768);
    assert(l1if_c_extend_sign(0x7FFFFFU, 24) == 8388607);
    assert(l1if_c_extend_sign(0x800000U, 24) == -8388608);
}

void test_decode_almanac_guards_and_bounds() {
    l1if_c_almanac_t alm{};
    const uint32_t valid_sa = static_cast<uint32_t>(std::llround(5153.625 * std::pow(2.0, 11)));
    const auto w_valid = encode_almanac_words(1U, 12U, 100U, 10U, 0, 0, 0U, valid_sa, 0, 0, 0, 0, 0);

    // NULL pointer guards
    assert(!l1if_c_decode_almanac_word(nullptr, 350U, &alm));
    assert(!l1if_c_decode_almanac_word(w_valid.data(), 350U, nullptr));

    // Invalid data_id (!= 1), sv_id < 1, sv_id > 32
    const auto w_bad_did = encode_almanac_words(0U, 12U, 100U, 10U, 0, 0, 0U, valid_sa, 0, 0, 0, 0, 0);
    const auto w_sv0 = encode_almanac_words(1U, 0U, 100U, 10U, 0, 0, 0U, valid_sa, 0, 0, 0, 0, 0);
    const auto w_sv33 = encode_almanac_words(1U, 33U, 100U, 10U, 0, 0, 0U, valid_sa, 0, 0, 0, 0, 0);
    assert(!l1if_c_decode_almanac_word(w_bad_did.data(), 350U, &alm));
    assert(!l1if_c_decode_almanac_word(w_sv0.data(), 350U, &alm));
    assert(!l1if_c_decode_almanac_word(w_sv33.data(), 350U, &alm));

    // sqrta out of range: <= 2500.0 and >= 7000.0
    const uint32_t low_sa = static_cast<uint32_t>(std::llround(2500.0 * std::pow(2.0, 11)));
    const uint32_t high_sa = static_cast<uint32_t>(std::llround(7000.0 * std::pow(2.0, 11)));
    const auto w_low = encode_almanac_words(1U, 1U, 50U, 5U, 0, 0, 0U, low_sa, 0, 0, 0, 0, 0);
    const auto w_high = encode_almanac_words(1U, 32U, 50U, 5U, 0, 0, 0U, high_sa, 0, 0, 0, 0, 0);
    assert(!l1if_c_decode_almanac_word(w_low.data(), 350U, &alm) && !alm.is_valid);
    assert(!l1if_c_decode_almanac_word(w_high.data(), 350U, &alm) && !alm.is_valid);
}

void test_decode_almanac_positive_and_negative_fields() {
    l1if_c_almanac_t alm{};
    const uint32_t sa_raw = static_cast<uint32_t>(std::llround(5153.625 * std::pow(2.0, 11)));

    // Negative signed fields (PRN 1)
    const auto w_neg = encode_almanac_words(
        1U, 1U, 0x2A50U, 72U, -1024, -400, 0x00U, sa_raw,
        -1234567, -2345678, -3456789, -511, -17);
    assert(l1if_c_decode_almanac_word(w_neg.data(), 412U, &alm));
    assert(alm.is_valid && alm.prn == 1 && alm.week == 412U && alm.health == 0x00U);
    assert(alm.toa == 72U * 4096U);
    assert(std::fabs(alm.ecc - static_cast<double>(0x2A50U) * std::pow(2.0, -21)) < 1e-12);
    assert(std::fabs(alm.i0 - ((0.30 * GPS_PI) + (-1024.0 * std::pow(2.0, -19) * GPS_PI))) < 1e-12);
    assert(std::fabs(alm.omega_dot - (-400.0 * std::pow(2.0, -38) * GPS_PI)) < 1e-15);
    assert(std::fabs(alm.sqrta - 5153.625) < 1e-9);
    assert(std::fabs(alm.omega0 - (-1234567.0 * std::pow(2.0, -23) * GPS_PI)) < 1e-12);
    assert(std::fabs(alm.omega - (-2345678.0 * std::pow(2.0, -23) * GPS_PI)) < 1e-12);
    assert(std::fabs(alm.m0 - (-3456789.0 * std::pow(2.0, -23) * GPS_PI)) < 1e-12);
    assert(std::fabs(alm.af0 - (-511.0 * std::pow(2.0, -20))) < 1e-12);
    assert(std::fabs(alm.af1 - (-17.0 * std::pow(2.0, -38))) < 1e-15);

    // Positive signed fields (PRN 32, unhealthy flag set)
    const auto w_pos = encode_almanac_words(
        1U, 32U, 0x0100U, 15U, 512, 250, 0x3FU, sa_raw,
        654321, 765432, 876543, 300, 12);
    assert(l1if_c_decode_almanac_word(w_pos.data(), 413U, &alm));
    assert(alm.is_valid && alm.prn == 32 && alm.week == 413U && alm.health == 0x3FU);
    assert(std::fabs(alm.af0 - (300.0 * std::pow(2.0, -20))) < 1e-12);
    assert(std::fabs(alm.af1 - (12.0 * std::pow(2.0, -38))) < 1e-15);
}

void test_decode_iono_utc_words() {
    l1if_c_iono_page_t iono{};
    l1if_c_utc_page_t utc{};
    const int8_t a[4] = {12, -5, 8, -16};
    const int8_t b[4] = {45, -32, 64, -96};
    const auto w = encode_iono_utc_words(a, b, -12345, -98765432, 90U, 185U, 18, 200U, 6U, 19);

    // NULL pointer guards
    l1if_c_decode_iono_utc_words(nullptr, &iono, &utc);
    assert(!iono.is_valid && !utc.is_valid);
    l1if_c_decode_iono_utc_words(w.data(), nullptr, &utc);
    assert(!utc.is_valid);
    l1if_c_decode_iono_utc_words(w.data(), &iono, nullptr);
    assert(!iono.is_valid);

    // Full Subframe 4 Page 18 decode
    l1if_c_decode_iono_utc_words(w.data(), &iono, &utc);
    assert(iono.is_valid && utc.is_valid);
    assert(std::fabs(iono.alpha[0] - 12.0 * std::pow(2.0, -30)) < 1e-15);
    assert(std::fabs(iono.alpha[1] - (-5.0) * std::pow(2.0, -27)) < 1e-15);
    assert(std::fabs(iono.alpha[2] - 8.0 * std::pow(2.0, -24)) < 1e-15);
    assert(std::fabs(iono.alpha[3] - (-16.0) * std::pow(2.0, -24)) < 1e-15);
    assert(std::fabs(iono.beta[0] - 45.0 * std::pow(2.0, 11)) < 1e-9);
    assert(std::fabs(iono.beta[1] - (-32.0) * std::pow(2.0, 14)) < 1e-9);
    assert(std::fabs(iono.beta[2] - 64.0 * std::pow(2.0, 16)) < 1e-9);
    assert(std::fabs(iono.beta[3] - (-96.0) * std::pow(2.0, 16)) < 1e-9);
    assert(std::fabs(utc.a1 - (-12345.0) * std::pow(2.0, -50)) < 1e-20);
    assert(std::fabs(utc.a0 - (-98765432.0) * std::pow(2.0, -30)) < 1e-12);
    assert(utc.tot == 90 * 4096);
    assert(utc.wn_t == 185 && utc.dt_ls == 18 && utc.wn_lsf == 200 && utc.dn == 6 && utc.dt_lsf == 19);

    // Negative leap-second values verify signed 8-bit decoding
    const auto w_neg_ls = encode_iono_utc_words(a, b, 42, 123456, 10U, 10U, -2, 12U, 3U, -3);
    l1if_c_decode_iono_utc_words(w_neg_ls.data(), &iono, &utc);
    assert(utc.dt_ls == -2 && utc.dt_lsf == -3 && utc.a0 > 0.0 && utc.a1 > 0.0);
}

} // namespace

int main() {
    test_extend_sign();
    test_decode_almanac_guards_and_bounds();
    test_decode_almanac_positive_and_negative_fields();
    test_decode_iono_utc_words();

    std::printf("[PASS] test_nav_almanac\n");
    return 0;
}
