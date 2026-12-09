#include "WaasCorrections.hpp"
#include "WaasIntegrity.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr double RX_LAT = 40.0;
constexpr double RX_LON = -105.0;
constexpr double T0     = 100000.0;

void set_bits(uint8_t* bits, int start, int len, uint32_t val) {
    for (int i = 0; i < len; ++i) {
        bits[start + i] = static_cast<uint8_t>((val >> (len - 1 - i)) & 1U);
    }
}

void init_frame(uint8_t* bits, uint8_t msg_type) {
    std::memset(bits, 0, 250);
    set_bits(bits, 0, 8, 0x53U);
    set_bits(bits, 8, 6, msg_type);
}

void send_mt1(int geo_prn, const std::vector<uint8_t>& prns, uint8_t iodp, double t) {
    uint8_t f[250];
    init_frame(f, 1);
    for (uint8_t prn : prns) {
        if (prn >= 1U && prn <= 210U) f[14 + (prn - 1U)] = 1U;
    }
    set_bits(f, 224, 2, iodp);
    WaasCorrections::instance().ingest_message(geo_prn, 1, f, 0, t);
}

void send_mt7(int geo_prn, uint8_t t_lat, uint8_t iodp, const std::vector<uint8_t>& ais, double t) {
    uint8_t f[250];
    init_frame(f, 7);
    set_bits(f, 14, 4, t_lat);
    set_bits(f, 18, 2, iodp);
    for (size_t i = 0; i < ais.size() && i < 51; ++i) {
        set_bits(f, 22 + static_cast<int>(i) * 4, 4, ais[i]);
    }
    WaasCorrections::instance().ingest_message(geo_prn, 7, f, 0, t);
}

void send_mt2_slot(int geo_prn, int slot, uint8_t iodf, uint8_t iodp,
                   int16_t prc_raw, uint8_t udrei, double t) {
    uint8_t f[250];
    init_frame(f, 2);
    set_bits(f, 14, 2, iodf);
    set_bits(f, 16, 2, iodp);
    for (int k = 0; k < 13; ++k) {
        int s = k + 1;
        uint32_t prc_u = (s == slot) ? (static_cast<uint32_t>(prc_raw) & 0xFFFU) : 0U;
        uint8_t  u     = (s == slot) ? udrei : 15U;
        set_bits(f, 18 + k * 12, 12, prc_u);
        set_bits(f, 174 + k * 4, 4, u);
    }
    WaasCorrections::instance().ingest_message(geo_prn, 2, f, 0, t);
}

void send_mt10(int geo_prn, double t) {
    uint8_t f[250];
    init_frame(f, 10);
    set_bits(f, 14, 10, 50U);   // b_rrc
    set_bits(f, 24, 10, 10U);   // c_ltc_lsb
    set_bits(f, 34, 10, 20U);   // c_ltc_v1
    set_bits(f, 44, 9, 120U);   // i_ltc_v1
    set_bits(f, 53, 10, 25U);   // c_ltc_v0
    set_bits(f, 63, 9, 60U);    // i_ltc_v0
    set_bits(f, 72, 10, 10U);   // c_geo_lsb
    set_bits(f, 82, 10, 5U);    // c_geo_v
    set_bits(f, 92, 9, 120U);   // i_geo
    set_bits(f, 107, 10, 50U);  // c_iono_step
    set_bits(f, 117, 9, 300U);  // i_iono
    set_bits(f, 126, 10, 40U);  // c_iono_ramp
    set_bits(f, 136, 1, 1U);    // rss_udre
    set_bits(f, 137, 1, 0U);    // rss_iono
    set_bits(f, 138, 10, 0U);   // c_covariance
    WaasCorrections::instance().ingest_message(geo_prn, 10, f, 0, t);
}

void send_mt18_mt26_conus(int geo_prn, uint8_t givei, uint16_t delay_raw, double t) {
    // Band 1: 115W, 110W, 105W for 30N..50N (15 IGPs -> block 0)
    uint8_t f1[250];
    init_frame(f1, 18);
    set_bits(f1, 14, 4, 2U); set_bits(f1, 18, 4, 1U); set_bits(f1, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f1[24 + 145 + k] = 1U; f1[24 + 170 + k] = 1U; f1[24 + 195 + k] = 1U; }
    WaasCorrections::instance().ingest_message(geo_prn, 18, f1, 0, t);

    // Band 2: 100W, 95W, 90W for 30N..50N (15 IGPs -> block 0)
    uint8_t f2[250];
    init_frame(f2, 18);
    set_bits(f2, 14, 4, 2U); set_bits(f2, 18, 4, 2U); set_bits(f2, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f2[24 + 19 + k] = 1U; f2[24 + 44 + k] = 1U; f2[24 + 69 + k] = 1U; }
    WaasCorrections::instance().ingest_message(geo_prn, 18, f2, 0, t);

    for (uint32_t band : {1U, 2U}) {
        uint8_t f26[250];
        init_frame(f26, 26);
        set_bits(f26, 14, 4, band); set_bits(f26, 18, 4, 0U);
        for (int k = 0; k < 15; ++k) {
            set_bits(f26, 22 + k * 13, 9, delay_raw);
            set_bits(f26, 22 + k * 13 + 9, 4, givei);
        }
        set_bits(f26, 217, 2, 1U);
        WaasCorrections::instance().ingest_message(geo_prn, 26, f26, 0, t);
    }
}

void send_mt28_diag(int geo_prn, uint8_t iodp, uint8_t slot, uint8_t scale_exp, uint32_t diag, double t) {
    uint8_t f[250];
    init_frame(f, 28);
    set_bits(f, 14, 2, iodp);
    int b = 16;
    set_bits(f, b + 0, 6, slot);
    set_bits(f, b + 6, 3, scale_exp);
    set_bits(f, b + 9, 9, diag);   // e00
    set_bits(f, b + 18, 9, diag);  // e11
    set_bits(f, b + 27, 9, diag);  // e22
    set_bits(f, b + 36, 9, diag);  // e33
    WaasCorrections::instance().ingest_message(geo_prn, 28, f, 0, t);
}

void seed_valid_geo_state(uint8_t geo_prn, uint8_t udrei, double t) {
    auto& wc = WaasCorrections::instance();
    wc.reset();
    wc.set_reference_tow(t);
    send_mt1(geo_prn, {geo_prn}, 1, t);
    send_mt7(geo_prn, 2, 1, {1}, t);
    send_mt2_slot(geo_prn, 1, 1, 1, 16, udrei, t);  // PRC = +2.0 m
    send_mt10(geo_prn, t);
    send_mt18_mt26_conus(geo_prn, 3, 24, t);        // GIVEI=3, vert delay=3.0 m
    send_mt28_diag(geo_prn, 1, 1, 5, 1, t);         // scale=2^0=1, I4 covariance
}

void test_valid_geo_pa_path() {
    seed_valid_geo_state(135, 4, T0);
    uint32_t mt9_toa = static_cast<uint32_t>(std::fmod(T0, 86400.0));
    WaasBeta2Eval ev{};
    bool ok = WaasCorrections::instance().evaluate_sbas_beta2(
        135, mt9_toa, 2, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev);
    assert(ok && ev.valid);
    assert(std::fabs(ev.pr_corr_m - 2.0) < 1e-6);
    assert(ev.iono_delay_m > 3.0 && ev.iono_delay_m < 8.0);
    assert(ev.delta_udre > 1.0 && ev.delta_udre < 2.0);
    assert(ev.sigma_flt_var_m2 > 0.0 && ev.sigma_uire_var_m2 > 0.0);
}

void test_reject_ura15_and_bad_prn() {
    seed_valid_geo_state(135, 4, T0);
    uint32_t mt9_toa = static_cast<uint32_t>(std::fmod(T0, 86400.0));
    WaasBeta2Eval ev{};
    // DO-229E: URA = 15 means Do Not Use for ranging
    assert(!WaasCorrections::instance().evaluate_sbas_beta2(
        135, mt9_toa, 15, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
    assert(!ev.valid);
    // Out-of-range PRNs (GPS PRN 10 and PRN 159) must be rejected
    assert(!WaasCorrections::instance().evaluate_sbas_beta2(
        10, mt9_toa, 2, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
    assert(!WaasCorrections::instance().evaluate_sbas_beta2(
        159, mt9_toa, 2, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
}

void test_reject_udrei_ge_14() {
    uint32_t mt9_toa = static_cast<uint32_t>(std::fmod(T0, 86400.0));
    WaasBeta2Eval ev{};
    for (uint8_t bad_udrei : {static_cast<uint8_t>(14), static_cast<uint8_t>(15)}) {
        seed_valid_geo_state(135, bad_udrei, T0);
        assert(!WaasCorrections::instance().evaluate_sbas_beta2(
            135, mt9_toa, 2, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
        assert(!ev.valid);
    }
}

void test_reject_stale_mt9_and_mt0_alert() {
    seed_valid_geo_state(135, 4, T0);
    double tod = std::fmod(T0, 86400.0);
    WaasBeta2Eval ev{};
    // Stale MT 9: |dt_geo| = 245 s > PA_MT9_TIMEOUT_S (240 s)
    uint32_t stale_toa = static_cast<uint32_t>(tod - 245.0);
    assert(!WaasCorrections::instance().evaluate_sbas_beta2(
        135, stale_toa, 2, T0 + 1.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
    assert(!ev.valid);

    // Fresh MT 9 passes, then MT 0 alert immediately invalidates within 60 s
    uint32_t fresh_toa = static_cast<uint32_t>(tod);
    assert(WaasCorrections::instance().evaluate_sbas_beta2(
        135, fresh_toa, 2, T0 + 1.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
    uint8_t mt0[250];
    init_frame(mt0, 0);
    WaasCorrections::instance().ingest_message(135, 0, mt0, 0, T0 + 1.5);
    assert(!WaasCorrections::instance().evaluate_sbas_beta2(
        135, fresh_toa, 2, T0 + 2.0, RX_LAT, RX_LON, 180.0, 40.0, ev));
}

} // namespace

int main() {
    test_valid_geo_pa_path();
    test_reject_ura15_and_bad_prn();
    test_reject_udrei_ge_14();
    test_reject_stale_mt9_and_mt0_alert();
    std::printf("[PASS] test_waas_sbas_geo\n");
    return 0;
}
