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

void test_tables_and_wrap_helpers() {
    l1if_c_waas_geo_state_init(nullptr);

    // Week and day rollover wraps
    assert(std::fabs(l1if_c_waas_wrap_week(400000.0) - (400000.0 - 604800.0)) < 1e-9);
    assert(std::fabs(l1if_c_waas_wrap_week(-400000.0) - (-400000.0 + 604800.0)) < 1e-9);
    assert(std::fabs(l1if_c_waas_wrap_day(50000.0) - (50000.0 - 86400.0)) < 1e-9);
    assert(std::fabs(l1if_c_waas_wrap_day(-50000.0) - (-50000.0 + 86400.0)) < 1e-9);

    // sbits edge lengths (0 and 32)
    uint8_t bits[64]{};
    set_bits(bits, 0, 32, 0x80000001U);
    assert(l1if_c_waas_sbits(bits, 0U, 0, 0) == 0);
    assert(l1if_c_waas_sbits(bits, 0U, 0, 32) == static_cast<int32_t>(0x80000001U));

    // Table boundary / out-of-range lookups
    assert(l1if_c_waas_udrei_to_var_m2(14U) == 9999.0);
    assert(l1if_c_waas_udrei_to_var_m2(15U) == 9999.0);
    assert(std::fabs(l1if_c_waas_ai_to_accel_mps2(20U) - 0.00580) < 1e-9);
    assert(l1if_c_waas_mt27_delta_udre_scale(20U) == 100.0);
    assert(l1if_c_waas_givei_to_var_m2(15U) == 9999.0);

    // Fast-correction timeouts: PA vs NPA, !has_mt7, iodf==3, ai >= 16
    assert(l1if_c_waas_fast_corr_timeout_s(3U, 1U, false, true) == 12.0);
    assert(l1if_c_waas_fast_corr_timeout_s(3U, 1U, false, false) == 18.0);
    assert(l1if_c_waas_fast_corr_timeout_s(3U, 3U, true, true) == 12.0);
    assert(l1if_c_waas_fast_corr_timeout_s(3U, 3U, true, false) == 18.0);
    assert(l1if_c_waas_fast_corr_timeout_s(20U, 1U, true, true) == 12.0);
    assert(l1if_c_waas_fast_corr_timeout_s(20U, 1U, true, false) == 18.0);
}

void test_decoders_and_mt28_guards() {
    uint8_t bits[250]{};
    l1if_c_waas_deg_t mt10{};
    l1if_c_waas_iono_mask_t mt18{};
    l1if_c_waas_iono_block_t mt26{};
    l1if_c_waas_service_msg_t mt27{};
    l1if_c_waas_cov_t cov{};

    // NULL pointer guards on all decoders
    l1if_c_waas_decode_mt10(nullptr, 0U, 100.0, &mt10);
    l1if_c_waas_decode_mt10(bits, 0U, 100.0, nullptr);
    l1if_c_waas_decode_mt18(nullptr, 0U, 100.0, &mt18);
    l1if_c_waas_decode_mt18(bits, 0U, 100.0, nullptr);
    l1if_c_waas_decode_mt26(nullptr, 0U, 100.0, &mt26);
    l1if_c_waas_decode_mt26(bits, 0U, 100.0, nullptr);
    l1if_c_waas_decode_mt27(nullptr, 0U, 100.0, &mt27);
    l1if_c_waas_decode_mt27(bits, 0U, 100.0, nullptr);

    // MT26 Do-Not-Use slot (d_raw == 511 -> delay_m = -1.0, givei = 15)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 4, 2U);   // band 2
    set_bits(bits, 18, 4, 0U);   // block 0
    set_bits(bits, 22, 9, 511U); // slot 0 DNU
    set_bits(bits, 31, 4, 3U);
    l1if_c_waas_decode_mt26(bits, 0U, 100.0, &mt26);
    assert(mt26.delay_m[0] < 0.0 && mt26.givei[0] == 15U);

    // MT27 num_regions > 5 clamp (nr = 7 -> 5)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 23, 3, 7U);
    l1if_c_waas_decode_mt27(bits, 0U, 100.0, &mt27);
    assert(mt27.num_regions == 5U);

    // MT28 block decode guards: NULL, block_idx out-of-range, slot == 0, slot > 51
    assert(l1if_c_waas_decode_mt28_block(nullptr, 0U, 0, 100.0, &cov) == 0);
    assert(l1if_c_waas_decode_mt28_block(bits, 0U, 0, 100.0, nullptr) == 0);
    assert(l1if_c_waas_decode_mt28_block(bits, 0U, -1, 100.0, &cov) == 0);
    assert(l1if_c_waas_decode_mt28_block(bits, 0U, 2, 100.0, &cov) == 0);
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 16, 6, 0U);
    assert(l1if_c_waas_decode_mt28_block(bits, 0U, 0, 100.0, &cov) == 0);
    set_bits(bits, 16, 6, 55U);
    assert(l1if_c_waas_decode_mt28_block(bits, 0U, 0, 100.0, &cov) == 0);

    // MT28 delta_udre guards: NULL, invalid, zero-matrix (norm_sq == 0) & c_cov <= 0
    assert(l1if_c_waas_compute_mt28_delta_udre(nullptr, 1, 0, 0, 0.1) == 1.0);
    cov.valid = false;
    assert(l1if_c_waas_compute_mt28_delta_udre(&cov, 1, 0, 0, 0.1) == 1.0);
    std::memset(&cov, 0, sizeof(cov));
    cov.valid = true; cov.scale_exp = 5U;
    assert(l1if_c_waas_compute_mt28_delta_udre(&cov, 1, 0, 0, -0.5) == 0.0);
}

void test_mt27_regions_and_priority_resolution() {
    assert(!l1if_c_waas_point_in_region(nullptr, 40.0, -100.0));

    // Rectangle normal (lat1 < lat2, lon1 <= lon2) & swapped lat (lat1 > lat2)
    l1if_c_waas_region_t r{45, -110, 30, -90, 1U};
    assert(l1if_c_waas_point_in_region(&r, 35.0, -100.0));
    assert(!l1if_c_waas_point_in_region(&r, 20.0, -100.0));
    assert(!l1if_c_waas_point_in_region(&r, 50.0, -100.0));
    assert(!l1if_c_waas_point_in_region(&r, 35.0, -120.0));
    assert(!l1if_c_waas_point_in_region(&r, 35.0, -80.0));

    // Rectangle dateline-crossing (lon1 - lon2 > 180)
    l1if_c_waas_region_t r_dl{10, 170, 50, -170, 1U};
    assert(l1if_c_waas_point_in_region(&r_dl, 30.0, 175.0));
    assert(l1if_c_waas_point_in_region(&r_dl, 30.0, -175.0));
    assert(!l1if_c_waas_point_in_region(&r_dl, 30.0, 0.0));

    // Rectangle reversed lon without dateline wrap (lon1 > lon2, diff <= 180)
    l1if_c_waas_region_t r_rev{10, -80, 50, -100, 1U};
    assert(l1if_c_waas_point_in_region(&r_rev, 30.0, -90.0));
    assert(!l1if_c_waas_point_in_region(&r_rev, 30.0, -110.0));
    assert(!l1if_c_waas_point_in_region(&r_rev, 30.0, -70.0));

    // Triangle (shape == 0): inside + outside across all 3 edges to cover all sign combinations
    l1if_c_waas_region_t tri{0, 0, 20, 20, 0U};
    assert(l1if_c_waas_point_in_region(&tri, 5.0, 15.0));
    assert(!l1if_c_waas_point_in_region(&tri, 15.0, 5.0));  // above diagonal
    assert(!l1if_c_waas_point_in_region(&tri, 5.0, 25.0));  // right of vertical leg
    assert(!l1if_c_waas_point_in_region(&tri, -5.0, 10.0)); // below base
    assert(!l1if_c_waas_point_in_region(&tri, 25.0, 25.0)); // upper-right exterior

    // MT27 resolution: NULL msgs, NULL out_has_active, invalid/future/stale msgs, priority & tie-breaks
    bool active = true;
    assert(l1if_c_waas_resolve_mt27_delta_udre(nullptr, 2U, 35.0, -100.0, 1000.0, &active) == 1.0 && !active);
    assert(l1if_c_waas_resolve_mt27_delta_udre(nullptr, 2U, 35.0, -100.0, 1000.0, nullptr) == 1.0);

    l1if_c_waas_service_msg_t msgs[6]{};
    msgs[0].valid = false;
    msgs[1].valid = true; msgs[1].t_rec = 1010.0; // future (age < -2)
    msgs[2].valid = true; msgs[2].t_rec = 100.0;  // stale (age > 864)
    msgs[3].valid = true; msgs[3].t_rec = 990.0; msgs[3].priority_code = 2U;
    msgs[3].delta_udre_in_idx = 2U; msgs[3].delta_udre_out_idx = 2U;
    msgs[3].num_regions = 1U; msgs[3].regions[0] = r;
    // Same priority, higher in/out idx -> wins tie-break
    msgs[4] = msgs[3]; msgs[4].delta_udre_in_idx = 4U; msgs[4].delta_udre_out_idx = 4U;
    // Lower priority & same-priority-lower-idx -> loses
    msgs[5] = msgs[3]; msgs[5].priority_code = 1U; msgs[5].delta_udre_in_idx = 6U; msgs[5].delta_udre_out_idx = 6U;

    double d_in = l1if_c_waas_resolve_mt27_delta_udre(msgs, 6U, 35.0, -100.0, 1000.0, &active);
    assert(active && std::fabs(d_in - 2.0) < 1e-9);
    // Test same-priority lower idx as well
    msgs[5].priority_code = 2U; msgs[5].delta_udre_in_idx = 1U; msgs[5].delta_udre_out_idx = 1U;
    double d_out = l1if_c_waas_resolve_mt27_delta_udre(msgs, 6U, 0.0, 0.0, 1000.0, nullptr);
    assert(std::fabs(d_out - 2.0) < 1e-9);
    // Test num_regions clamped at 5 loop guard
    msgs[3].num_regions = 7U;
    assert(l1if_c_waas_resolve_mt27_delta_udre(&msgs[3], 1U, 35.0, -100.0, 1000.0, &active) > 1.0);
}

void test_ingest_integrity_dispatch_edge_cases() {
    l1if_c_waas_geo_state_t geo{};
    l1if_c_waas_geo_state_init(&geo);
    uint8_t bits[250]{};

    assert(!l1if_c_waas_ingest_integrity_msg(nullptr, 10U, bits, 0U, 100.0));
    assert(!l1if_c_waas_ingest_integrity_msg(&geo, 10U, nullptr, 0U, 100.0));
    assert(!l1if_c_waas_ingest_integrity_msg(&geo, 99U, bits, 0U, 100.0));

    // MT18 invalid band (> 10)
    set_bits(bits, 18, 4, 12U);
    assert(!l1if_c_waas_ingest_integrity_msg(&geo, 18U, bits, 0U, 100.0));

    // MT26 invalid band (> 10)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 4, 12U);
    assert(l1if_c_waas_ingest_integrity_msg(&geo, 26U, bits, 0U, 100.0));

    // MT27: insert 8 distinct msg_nums, overwrite existing msg_num, overflow 9th (count stays 8), change IODS resets
    for (uint32_t m = 0; m < 8U; ++m) {
        std::memset(bits, 0, sizeof(bits));
        set_bits(bits, 14, 3, 1U); // iods = 1
        set_bits(bits, 20, 3, m);  // msg_num = m + 1
        assert(l1if_c_waas_ingest_integrity_msg(&geo, 27U, bits, 0U, 100.0));
    }
    assert(geo.mt27_count == 8U);
    // Overwrite msg_num 2 (m=1)
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 3, 1U); set_bits(bits, 20, 3, 1U);
    assert(l1if_c_waas_ingest_integrity_msg(&geo, 27U, bits, 0U, 105.0));
    // Force full array with unmatched msg_num to exercise mt27_count < 8 false branch
    geo.mt27[7].msg_num = 99U;
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 3, 1U); set_bits(bits, 20, 3, 7U);
    assert(l1if_c_waas_ingest_integrity_msg(&geo, 27U, bits, 0U, 106.0) && geo.mt27_count == 8U);
    // New IODS resets mt27_count to 1
    set_bits(bits, 14, 3, 2U);
    assert(l1if_c_waas_ingest_integrity_msg(&geo, 27U, bits, 0U, 110.0) && geo.mt27_count == 1U);

    // MT28: !has_mask, IODP mismatch, and valid IODP with invalid slot
    std::memset(bits, 0, sizeof(bits));
    set_bits(bits, 14, 2, 1U);
    assert(!l1if_c_waas_ingest_integrity_msg(&geo, 28U, bits, 0U, 100.0));
    geo.has_mask = true; geo.iodp = 2U;
    assert(!l1if_c_waas_ingest_integrity_msg(&geo, 28U, bits, 0U, 100.0));
    geo.iodp = 1U;
    set_bits(bits, 16, 6, 0U);
    set_bits(bits, 121, 6, 55U);
    assert(l1if_c_waas_ingest_integrity_msg(&geo, 28U, bits, 0U, 100.0));
}

} // namespace

int main() {
    test_tables_and_wrap_helpers();
    test_decoders_and_mt28_guards();
    test_mt27_regions_and_priority_resolution();
    test_ingest_integrity_dispatch_edge_cases();

    std::printf("[PASS] test_waas_integrity_ext\n");
    return 0;
}
