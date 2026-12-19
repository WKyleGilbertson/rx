#include "search_manager_c.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static void test_pcs_cache_lifecycle() {
    l1if_c_pcs_cache_t cache;
    l1if_c_pcs_cache_reset(nullptr);
    l1if_c_pcs_cache_reset(&cache);

    /* Guard checks on null / PRN 0 / empty entry */
    l1if_c_pcs_hit_t hit{};
    l1if_c_pcs_cache_record_hit(nullptr, 10U, 100.0f, 9.5f, 0U, 1000LL);
    l1if_c_pcs_cache_record_hit(&cache, 0U, 100.0f, 9.5f, 0U, 1000LL);
    l1if_c_pcs_cache_clear_prn(nullptr, 10U);
    l1if_c_pcs_cache_clear_prn(&cache, 0U);
    assert(!l1if_c_pcs_cache_get(nullptr, 10U, 1000LL, &hit));
    assert(!l1if_c_pcs_cache_get(&cache, 0U, 1000LL, &hit));
    assert(!l1if_c_pcs_cache_get(&cache, 10U, 1000LL, &hit));

    /* Record S0, S1, S2 hits and verify scope clamping (>2 -> 2) */
    l1if_c_pcs_cache_record_hit(&cache, 7U, -1250.5f, 10.2f, 0U, 50000LL);
    l1if_c_pcs_cache_record_hit(&cache, 19U, 2100.0f, 14.8f, 1U, 60000LL);
    l1if_c_pcs_cache_record_hit(&cache, 133U, -45.0f, 8.7f, 9U, 70000LL);

    assert(l1if_c_pcs_cache_get(&cache, 7U, 50000LL, &hit));
    assert(hit.valid && hit.scope == 0U && std::fabs(hit.doppler_hz - (-1250.5f)) < 1e-4f);
    assert(std::fabs(hit.pcs_snr - 10.2f) < 1e-4f && hit.detected_ms == 50000LL);

    /* NULL out_hit is allowed as presence query */
    assert(l1if_c_pcs_cache_get(&cache, 19U, 60000LL, nullptr));

    assert(l1if_c_pcs_cache_get(&cache, 133U, 70000LL, &hit));
    assert(hit.scope == 2U && std::fabs(hit.pcs_snr - 8.7f) < 1e-4f);

    /* TTL boundary: valid at 119,999 ms, expired at 120,000 ms, rejected on negative dt */
    assert(l1if_c_pcs_cache_get(&cache, 7U, 50000LL + L1IF_PCS_CACHE_TTL_MS - 1LL, &hit));
    assert(!l1if_c_pcs_cache_get(&cache, 7U, 50000LL + L1IF_PCS_CACHE_TTL_MS, &hit));
    assert(!l1if_c_pcs_cache_get(&cache, 7U, 50000LL + L1IF_PCS_CACHE_TTL_MS + 5000LL, &hit));
    assert(!l1if_c_pcs_cache_get(&cache, 7U, 49999LL, &hit));

    /* Fresh miss clears only that PRN */
    l1if_c_pcs_cache_clear_prn(&cache, 19U);
    assert(!l1if_c_pcs_cache_get(&cache, 19U, 61000LL, &hit));
    assert(l1if_c_pcs_cache_get(&cache, 7U, 61000LL, &hit));

    /* Overwriting refreshes timestamp and fields */
    l1if_c_pcs_cache_record_hit(&cache, 7U, 300.0f, 12.1f, 2U, 200000LL);
    assert(l1if_c_pcs_cache_get(&cache, 7U, 310000LL, &hit));
    assert(hit.scope == 2U && std::fabs(hit.doppler_hz - 300.0f) < 1e-4f);
}

static void test_sky_sv_apply_pcs() {
    l1if_c_pcs_cache_t cache;
    l1if_c_pcs_cache_reset(&cache);
    l1if_c_pcs_cache_record_hit(&cache, 12U, -1875.25f, 11.6f, 1U, 100000LL);
    l1if_c_pcs_cache_record_hit(&cache, 5U, 950.0f, 9.8f, 0U, 100000LL);

    l1if_sky_sv_t sv{};
    assert(!l1if_c_sky_sv_apply_pcs(nullptr, &cache, 105000LL));
    assert(!l1if_c_sky_sv_apply_pcs(&sv, nullptr, 105000LL));

    /* Tracked SV must never receive HAS_PCS or linear PCS SNR */
    std::memset(&sv, 0, sizeof(sv));
    sv.prn = 5U;
    sv.flags = (uint8_t)(L1IF_SKY_FLAG_HAS_ALM | L1IF_SKY_FLAG_HAS_EPH | L1IF_SKY_FLAG_TRACKED);
    assert(!l1if_c_sky_sv_apply_pcs(&sv, &cache, 105000LL));
    assert((sv.flags & L1IF_SKY_FLAG_HAS_PCS) == 0U);
    assert(sv.pcs_snr == 0.0f && sv.pcs_doppler_hz == 0.0f);

    /* Untracked SV with no hit returns false */
    std::memset(&sv, 0, sizeof(sv));
    sv.prn = 22U;
    sv.flags = L1IF_SKY_FLAG_HAS_ALM;
    assert(!l1if_c_sky_sv_apply_pcs(&sv, &cache, 105000LL));
    assert((sv.flags & L1IF_SKY_FLAG_HAS_PCS) == 0U);

    /* Untracked SV with fresh hit gets HAS_PCS + scope + Doppler + linear SNR */
    std::memset(&sv, 0, sizeof(sv));
    sv.prn = 12U;
    sv.flags = L1IF_SKY_FLAG_HAS_ALM;
    sv.el_deg = 34.0f;
    sv.az_deg = 210.0f;
    assert(l1if_c_sky_sv_apply_pcs(&sv, &cache, 150000LL));
    assert((sv.flags & L1IF_SKY_FLAG_HAS_ALM) != 0U);
    assert((sv.flags & L1IF_SKY_FLAG_HAS_PCS) != 0U);
    assert(sv.pcs_scope == 1U);
    assert(std::fabs(sv.pcs_doppler_hz - (-1875.25f)) < 1e-4f);
    assert(std::fabs(sv.pcs_snr - 11.6f) < 1e-4f);

    /* Expired hit (> 120 s) is not applied */
    std::memset(&sv, 0, sizeof(sv));
    sv.prn = 12U;
    sv.flags = L1IF_SKY_FLAG_HAS_ALM;
    assert(!l1if_c_sky_sv_apply_pcs(&sv, &cache, 100000LL + L1IF_PCS_CACHE_TTL_MS));
    assert((sv.flags & L1IF_SKY_FLAG_HAS_PCS) == 0U);
}

int main() {
    test_pcs_cache_lifecycle();
    test_sky_sv_apply_pcs();
    std::printf("[PASS] test_pcs_cache (static PCS cache, 120s TTL, miss clear, SKY_MAP apply)\n");
    return 0;
}
