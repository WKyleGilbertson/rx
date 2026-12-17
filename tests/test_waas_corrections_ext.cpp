#include "waas_corrections_c.h"
#include "waas_integrity_c.h"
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

void build_mt1(uint8_t bits[250], uint8_t iodp, bool fill_many, bool include_non_gps) {
    std::memset(bits, 0, 250U);
    if (fill_many) {
        // Set 60 bits in mask -> tests slot <= 51 cap and non-GPS/non-SBAS PRN mapping
        for (int i = 0; i < 60; ++i) bits[14 + i] = 1U;
    } else {
        bits[14 + 0] = 1U;   // slot 1 -> PRN 1
        bits[14 + 6] = 1U;   // slot 2 -> PRN 7
        bits[14 + 130] = 1U; // slot 3 -> SBAS PRN 131
        if (include_non_gps) {
            bits[14 + 50] = 1U;  // slot 4 -> reserved (prn = 0)
            bits[14 + 170] = 1U; // slot 5 -> >158 (prn = 0)
        }
    }
    set_bits(bits, 224, 2, iodp);
}

void test_ingest_mt1_mt2_5_mt6_mt7_mt24_mt25() {
    l1if_c_waas_geo_state_t geo{};
    l1if_c_waas_geo_state_init(&geo);
    uint8_t bits[250]{};

    // NULL and pre-mask guards, integrity-failure pass-through, unsupported MT
    assert(l1if_c_waas_ingest_message(nullptr, 1U, bits, 0U, 100.0) == 0U);
    assert(l1if_c_waas_ingest_message(&geo, 1U, nullptr, 0U, 100.0) == 0U);
    assert(l1if_c_waas_ingest_message(&geo, 2U, bits, 0U, 100.0) == 0U);
    set_bits(bits, 18, 4, 15U); // invalid MT18 band -> integrity returns false
    assert(l1if_c_waas_ingest_message(&geo, 18U, bits, 0U, 100.0) == 0U);

    // MT1 with >51 bits exercises slot cap & i>=37 prn=0; then reload with IODP change -> cache purge!
    build_mt1(bits, 1U, true, false);
    assert(l1if_c_waas_ingest_message(&geo, 1U, bits, 0U, 100.0) == L1IF_WAAS_INC_MT1);
    assert(geo.has_mask && geo.iodp == 1U && geo.slot_to_prn[51] == 0U);
    // Same IODP keeps existing fast/ltc; different IODP purges
    build_mt1(bits, 1U, false, true);
    assert(l1if_c_waas_ingest_message(&geo, 1U, bits, 0U, 101.0) == L1IF_WAAS_INC_MT1);
    build_mt1(bits, 2U, false, true);
    assert(l1if_c_waas_ingest_message(&geo, 1U, bits, 0U, 102.0) == L1IF_WAAS_INC_MT1);
    assert(geo.iodp == 2U && geo.slot_to_prn[1] == 1U && geo.slot_to_prn[3] == 0U && geo.slot_to_prn[4] == 131U);

    // Unsupported MT after mask
    assert(l1if_c_waas_ingest_message(&geo, 99U, bits, 0U, 102.0) == 0U);

    // MT7: IODP mismatch vs match
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 18, 2, 1U); // mismatch
    assert(l1if_c_waas_ingest_message(&geo, 7U, bits, 0U, 103.0) == 0U);
    set_bits(bits, 14, 4, 2U); // t_lat=2
    set_bits(bits, 18, 2, 2U); // iodp=2
    set_bits(bits, 22, 4, 3U); // slot 1 ai=3
    set_bits(bits, 26, 4, 0U); // slot 2 ai=0
    assert(l1if_c_waas_ingest_message(&geo, 7U, bits, 0U, 103.0) == 0U);
    assert(geo.fast[1].ai == 3U && geo.fast[2].ai == 0U);

    // MT2: IODP mismatch; then MT5 (base_slot=40 -> stops at 51); then MT2 RRC clamp (+0.04 & -0.04) & edge cases
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 2, 1U); set_bits(bits, 16, 2, 0U); // wrong iodp
    assert(l1if_c_waas_ingest_message(&geo, 2U, bits, 0U, 104.0) == 0U);

    set_bits(bits, 16, 2, 2U); // right iodp
    assert(l1if_c_waas_ingest_message(&geo, 5U, bits, 0U, 104.0) == L1IF_WAAS_INC_FAST);

    // First MT2 at t=0.0 (rx_tow_sec <= 0), then t=110.0, t=112.0 (dt < 4), t=120.0 (+large jump -> +0.04),
    // t=130.0 (-large jump -> -0.04), t=140.0 with iodf=3, t=150.0 after iodf=3, t=200.0 (dt > 30)
    auto send_mt2 = [&](uint8_t iodf, int prc1_raw, int prc2_raw, uint8_t udrei, double tow) {
        std::memset(bits, 0, sizeof(bits));
        set_bits(bits, 14, 2, iodf);
        set_bits(bits, 16, 2, 2U);
        set_bits(bits, 18, 12, static_cast<uint32_t>(prc1_raw) & 0xFFFU);
        set_bits(bits, 30, 12, static_cast<uint32_t>(prc2_raw) & 0xFFFU);
        set_bits(bits, 174, 4, udrei);
        set_bits(bits, 178, 4, udrei);
        assert(l1if_c_waas_ingest_message(&geo, 2U, bits, 0U, tow) == L1IF_WAAS_INC_FAST);
    };
    send_mt2(1U, 0, 0, 4U, 0.0);
    send_mt2(1U, 0, 0, 4U, 110.0);
    send_mt2(1U, 8, 8, 4U, 112.0);   // dt=2 < 4 => rrc=0
    send_mt2(1U, 100, 100, 4U, 120.0); // dt=8, big +prc => rrc clamped to +0.04 on slot1, ai==0 on slot2
    assert(std::fabs(geo.fast[1].rrc_mps - 0.04) < 1e-9 && geo.fast[2].rrc_mps == 0.0);
    send_mt2(1U, -100, 0, 4U, 130.0); // big -prc => rrc clamped to -0.04
    assert(std::fabs(geo.fast[1].rrc_mps - (-0.04)) < 1e-9);
    send_mt2(3U, 0, 0, 4U, 140.0);    // iodf==3
    send_mt2(1U, 8, 0, 4U, 150.0);    // prev fc->iodf==3
    send_mt2(1U, 16, 0, 4U, 200.0);   // dt=50 > 30

    // MT6: iodf_blk == 3 updates, iodf_blk matching updates, mismatch skips, udrei=14 invalidates
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 2, 1U); // matches block 0 (slots 1..13, iodf=1)
    set_bits(bits, 16, 2, 3U); // wildcard block 1
    set_bits(bits, 18, 2, 2U); // mismatch block 2
    set_bits(bits, 22, 4, 14U); // slot 1 -> udrei=14 (invalidates)
    set_bits(bits, 26, 4, 5U);  // slot 2 -> udrei=5 (valid)
    assert(l1if_c_waas_ingest_message(&geo, 6U, bits, 0U, 205.0) == 0U);
    assert(!geo.fast[1].valid && geo.fast[2].valid && geo.fast[2].udrei == 5U);

    // MT24: IODP match (blk=0 and blk=3) + IODP mismatch + LTC half at bit 120 (vel_code=0 & vel_code=1)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 110, 2, 2U); set_bits(bits, 112, 2, 3U); set_bits(bits, 114, 2, 1U); // blk=3 -> base_slot=40
    // LTC vel_code=0 at bit 120 with slot=55 (>51) and slot=4 (SBAS PRN 131 -> prn>32)
    set_bits(bits, 120, 1, 0U);
    set_bits(bits, 121, 6, 55U);
    set_bits(bits, 172, 6, 4U);
    set_bits(bits, 223, 2, 2U); // iodp=2
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 210.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));

    // MT24 with mismatched IODP for fast part + vel_code=1 LTC edge cases (slot=0, slot=55, wrong iodp, SBAS slot, valid GPS)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 110, 2, 0U); // fast iodp mismatch
    set_bits(bits, 120, 1, 1U); set_bits(bits, 121, 6, 0U); set_bits(bits, 224, 2, 2U); // slot=0
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 211.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));
    set_bits(bits, 121, 6, 55U); // slot > 51
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 211.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));
    set_bits(bits, 121, 6, 1U); set_bits(bits, 224, 2, 0U); // iodp mismatch
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 211.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));
    set_bits(bits, 121, 6, 4U); set_bits(bits, 224, 2, 2U); // SBAS PRN 131 (> 32)
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 211.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));
    set_bits(bits, 121, 6, 3U); // unmapped PRN 0 (< 1)
    assert(l1if_c_waas_ingest_message(&geo, 24U, bits, 0U, 211.0) == (L1IF_WAAS_INC_FAST | L1IF_WAAS_INC_LTC));
    // Valid vel_code=1 for slot 2 (PRN 7) via MT25; and vel_code=0 with slot 3 (PRN 0) in other half
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 1, 0U); set_bits(bits, 15, 6, 3U); set_bits(bits, 66, 6, 1U); set_bits(bits, 117, 2, 2U);
    set_bits(bits, 120, 1, 1U); set_bits(bits, 121, 6, 2U); set_bits(bits, 127, 8, 42U); set_bits(bits, 224, 2, 2U);
    assert(l1if_c_waas_ingest_message(&geo, 25U, bits, 0U, 212.0) == L1IF_WAAS_INC_LTC);
    assert(geo.ltc[1].valid && geo.ltc[7].valid && geo.ltc[7].vel_code == 1U);
}

void test_eval_gps_corr_cov_and_counts() {
    l1if_c_waas_geo_state_t geo{};
    l1if_c_waas_geo_state_init(&geo);
    double dx, dy, dz, prc, uvar;

    // Guards: NULL geo, !has_mask, PRN 0/33, rx_tow <= 0
    assert(!l1if_c_waas_eval_geo_gps_corr(nullptr, 1U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 1U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.has_mask = true; geo.iodp = 1U; geo.slot_to_prn[1] = 7U;
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 0U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 33U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 0.0, &dx, &dy, &dz, &prc, &uvar));

    // MT0 active vs expired, slot==0, FC guards, MT7 future/stale/missing, LTC missing/IODE/future/stale
    geo.mt0_tow = 90.0;
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.mt0_tow = 10.0; // expired (>60 s)
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 8U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar)); // slot==0
    geo.fast[1].valid = true; geo.fast[1].udrei = 14U; geo.fast[1].t_of = 95.0;
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.fast[1].udrei = 4U; geo.fast[1].t_of = 0.0;
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.fast[1].t_of = 105.0; // dt_fc = -5 < -2
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.fast[1].t_of = 101.0; // dt_fc = -1 (valid, clamped to 0)
    geo.mt7_tow = 110.0;      // future MT7 -> has_mt7 false
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, -1, 100.0, &dx, &dy, &dz, &prc, &uvar)); // !ltc->valid
    geo.ltc[7].valid = true; geo.ltc[7].iode = 10U; geo.ltc[7].t_rec = 110.0; // future LTC
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, 10, 100.0, &dx, &dy, &dz, &prc, &uvar));
    geo.ltc[7].t_rec = 95.0; geo.ltc[7].vel_code = 1U; geo.ltc[7].t0_tod = 80.0;
    assert(!l1if_c_waas_eval_geo_gps_corr(&geo, 7U, 99, 100.0, &dx, &dy, &dz, &prc, &uvar)); // IODE mismatch
    assert(l1if_c_waas_eval_geo_gps_corr(&geo, 7U, 10, 100.0, &dx, &dy, &dz, &prc, &uvar));

    // l1if_c_waas_get_cov_matrix guards & found/not-found
    l1if_c_waas_cov_t cov{};
    assert(!l1if_c_waas_get_cov_matrix(nullptr, 7U, &cov));
    assert(!l1if_c_waas_get_cov_matrix(&geo, 7U, nullptr));
    geo.has_mask = false;
    assert(!l1if_c_waas_get_cov_matrix(&geo, 7U, &cov));
    geo.has_mask = true;
    assert(!l1if_c_waas_get_cov_matrix(&geo, 7U, &cov)); // mt28[1].valid == false
    geo.mt28[1].valid = true;
    assert(l1if_c_waas_get_cov_matrix(&geo, 7U, &cov));
    assert(!l1if_c_waas_get_cov_matrix(&geo, 9U, &cov));

    // l1if_c_waas_geo_counts: NULL geo, NULL outputs, and populated counts
    size_t n_ltc = 99U, n_mt18 = 99U;
    l1if_c_waas_geo_counts(nullptr, &n_ltc, &n_mt18);
    assert(n_ltc == 0U && n_mt18 == 0U);
    geo.mt18[2].valid = true; geo.mt18[9].valid = true;
    l1if_c_waas_geo_counts(&geo, &n_ltc, &n_mt18);
    assert(n_ltc == 1U && n_mt18 == 2U);
    l1if_c_waas_geo_counts(&geo, nullptr, nullptr);
}

} // namespace

int main() {
    test_ingest_mt1_mt2_5_mt6_mt7_mt24_mt25();
    test_eval_gps_corr_cov_and_counts();

    std::printf("[PASS] test_waas_corrections_ext\n");
    return 0;
}
