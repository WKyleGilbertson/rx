#include "WaasCorrections.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

static constexpr double C_MPS = 299792458.0;

static void set_bits(uint8_t* bits, int start, int len, uint32_t val) {
    for (int i = 0; i < len; ++i) {
        bits[start + i] = (uint8_t)((val >> (len - 1 - i)) & 1U);
    }
}

static void set_signed(uint8_t* bits, int start, int len, int32_t val) {
    uint32_t mask = (len >= 32) ? 0xFFFFFFFFU : ((1U << len) - 1U);
    set_bits(bits, start, len, (uint32_t)val & mask);
}

static void init_frame(uint8_t* f, uint8_t mt) {
    std::memset(f, 0, 250);
    set_bits(f, 0, 8, 0x53U);
    set_bits(f, 8, 6, mt);
}

int main() {
    auto& wc = WaasCorrections::instance();
    wc.reset();
    const double tow0 = 100000.0;
    wc.set_reference_tow(tow0);

    // 1. MT 1: PRN mask -> slot 1 = PRN 5, slot 2 = PRN 12, IODP = 1
    uint8_t mt1[250];
    init_frame(mt1, 1);
    mt1[14 + (5 - 1)]  = 1;
    mt1[14 + (12 - 1)] = 1;
    set_bits(mt1, 224, 2, 1U); // IODP = 1
    wc.ingest_message(135, 1, mt1, 0, tow0);

    // 2. MT 2: Fast corrections (IODF=1, IODP=1)
    //    slot 1 (PRN 5):  PRC = +20 * 0.125 = +2.5 m, UDREI = 4
    //    slot 2 (PRN 12): PRC = +8  * 0.125 = +1.0 m, UDREI = 14 (Not Monitored)
    uint8_t mt2[250];
    init_frame(mt2, 2);
    set_bits(mt2, 14, 2, 1U); // IODF
    set_bits(mt2, 16, 2, 1U); // IODP
    set_signed(mt2, 18 + 0 * 12, 12, 20);
    set_signed(mt2, 18 + 1 * 12, 12, 8);
    set_bits(mt2, 174 + 0 * 4, 4, 4U);
    set_bits(mt2, 174 + 1 * 4, 4, 14U);
    wc.ingest_message(135, 2, mt2, 0, tow0);

    // 3. MT 25 (vel_code=0 in first half): slot 1 (PRN 5), IODE=42, IODP=1
    //    dx = +8*0.125 = +1.0 m, dy = -16*0.125 = -2.0 m, dz = +4*0.125 = +0.5 m
    //    daf0 = +16 * 2^-31 s
    uint8_t mt25_v0[250];
    init_frame(mt25_v0, 25);
    const int b0 = 14;
    set_bits(mt25_v0, b0 + 0, 1, 0U);      // vel_code = 0
    set_bits(mt25_v0, b0 + 1, 6, 1U);      // slot 1 -> PRN 5
    set_bits(mt25_v0, b0 + 7, 8, 42U);     // IODE = 42
    set_signed(mt25_v0, b0 + 15, 9, 8);    // dx = +1.0 m
    set_signed(mt25_v0, b0 + 24, 9, -16);  // dy = -2.0 m
    set_signed(mt25_v0, b0 + 33, 9, 4);    // dz = +0.5 m
    set_signed(mt25_v0, b0 + 42, 10, 16);  // daf0 = +16 * 2^-31 s
    set_bits(mt25_v0, b0 + 103, 2, 1U);    // IODP = 1
    wc.ingest_message(135, 25, mt25_v0, 0, tow0);

    // Verify PRN 5 applies cleanly with matching IODE
    double sx = 1000.0, sy = 2000.0, sz = 3000.0, pr_c = 0.0, uvar = -1.0;
    assert(wc.apply_gps_correction(5, 42, tow0 + 2.0, sx, sy, sz, pr_c, uvar));
    assert(std::fabs(sx - 1001.0) < 1e-6);
    assert(std::fabs(sy - 1998.0) < 1e-6);
    assert(std::fabs(sz - 3000.5) < 1e-6);
    double expected_pr = 2.5 + (16.0 * std::ldexp(1.0, -31) * C_MPS);
    assert(std::fabs(pr_c - expected_pr) < 1e-4);
    assert(std::fabs(uvar - WaasCorrections::udrei_to_var_m2(4)) < 1e-9);

    // Verify IODE mismatch rejects PRN 5
    assert(!wc.apply_gps_correction(5, 99, tow0 + 2.0, sx, sy, sz, pr_c, uvar));

    // Verify UDREI == 14 (Not Monitored) rejects PRN 12
    assert(!wc.apply_gps_correction(12, -1, tow0 + 2.0, sx, sy, sz, pr_c, uvar));

    // 4. MT 25 (vel_code=1, inverted polarity inv=1): slot 1 (PRN 5), IODE=43, IODP=1
    //    t0 = (100000 % 86400) = 13600 s -> raw t0 = 850
    //    dx = +2.0 m, dvx = +16 * 2^-11 m/s -> at dt = +64 s, total dx = +2.0 + 0.5 = +2.5 m
    uint8_t mt25_v1[250];
    init_frame(mt25_v1, 25);
    set_bits(mt25_v1, b0 + 0, 1, 1U);      // vel_code = 1
    set_bits(mt25_v1, b0 + 1, 6, 1U);      // slot 1 -> PRN 5
    set_bits(mt25_v1, b0 + 7, 8, 43U);     // IODE = 43
    set_signed(mt25_v1, b0 + 15, 11, 16);  // dx = +2.0 m
    set_signed(mt25_v1, b0 + 26, 11, 0);   // dy = 0
    set_signed(mt25_v1, b0 + 37, 11, 0);   // dz = 0
    set_signed(mt25_v1, b0 + 48, 11, 0);   // daf0 = 0
    set_signed(mt25_v1, b0 + 59, 8, 16);   // dvx = 16 * 2^-11 m/s
    set_signed(mt25_v1, b0 + 67, 8, 0);
    set_signed(mt25_v1, b0 + 75, 8, 0);
    set_signed(mt25_v1, b0 + 83, 8, 0);
    set_bits(mt25_v1, b0 + 91, 13, 850U);  // t0 = 13600 s
    set_bits(mt25_v1, b0 + 104, 2, 1U);    // IODP = 1
    for (int i = 0; i < 250; ++i) mt25_v1[i] ^= 1U; // invert entire frame
    wc.ingest_message(135, 25, mt25_v1, 1, tow0 + 60.0);
    wc.ingest_message(135, 2, mt2, 0, tow0 + 60.0); // refresh fast corr

    sx = 1000.0; sy = 2000.0; sz = 3000.0; pr_c = 0.0; uvar = -1.0;
    assert(wc.apply_gps_correction(5, 43, tow0 + 64.0, sx, sy, sz, pr_c, uvar));
    assert(std::fabs(sx - 1002.5) < 1e-6);

    // 5. MT 0 (Do Not Use) locks out GEO 135 immediately
    uint8_t mt0[250];
    init_frame(mt0, 0);
    wc.ingest_message(135, 0, mt0, 0, tow0 + 65.0);
    assert(!wc.apply_gps_correction(5, 43, tow0 + 66.0, sx, sy, sz, pr_c, uvar));

    std::printf("[PASS] test_waas_corrections\n");
    return 0;
}
