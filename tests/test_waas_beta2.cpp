#include "EphemerisMath.hpp"
#include "ObsPreprocessor.hpp"
#include "PvtSolver.hpp"
#include "WaasCorrections.hpp"
#include "WaasIntegrity.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr double RX_LAT = 39.9778, RX_LON = -105.1319, RX_ALT = 1626.0;
constexpr double T0 = 200000.0, GPS_R = 26561603.0;

void set_bits(uint8_t* f, int s, int n, uint32_t v) { for (int i = 0; i < n; ++i) f[s + i] = static_cast<uint8_t>((v >> (n - 1 - i)) & 1U); }
void set_signed(uint8_t* f, int s, int n, int32_t v) { set_bits(f, s, n, static_cast<uint32_t>(v) & ((n >= 32) ? 0xFFFFFFFFU : ((1U << n) - 1U))); }
void init_frame(uint8_t* f, uint8_t mt) { std::memset(f, 0, 250); set_bits(f, 0, 8, 0x53U); set_bits(f, 8, 6, mt); }

void send_mt1(int geo, const std::vector<int>& prns, uint8_t iodp, double t) {
    uint8_t f[250]; init_frame(f, 1);
    for (int p : prns) f[14 + (p - 1)] = 1;
    set_bits(f, 224, 2, iodp);
    WaasCorrections::instance().ingest_message(geo, 1, f, 0, t);
}

void send_mt2(int geo, size_t n_slots, uint8_t iodf, uint8_t iodp, uint8_t udrei, double t) {
    uint8_t f[250]; init_frame(f, 2);
    set_bits(f, 14, 2, iodf); set_bits(f, 16, 2, iodp);
    for (size_t k = 0; k < n_slots; ++k) {
        set_signed(f, 18 + static_cast<int>(k) * 12, 12, 0);
        set_bits(f, 174 + static_cast<int>(k) * 4, 4, udrei);
    }
    WaasCorrections::instance().ingest_message(geo, 2, f, 0, t);
}

void send_mt7(int geo, uint8_t t_lat, uint8_t iodp, const std::vector<uint8_t>& ais, double t) {
    uint8_t f[250]; init_frame(f, 7);
    set_bits(f, 14, 4, t_lat); set_bits(f, 18, 2, iodp);
    for (size_t k = 0; k < ais.size(); ++k) set_bits(f, 22 + static_cast<int>(k) * 4, 4, ais[k]);
    WaasCorrections::instance().ingest_message(geo, 7, f, 0, t);
}

void send_mt10(int geo, double t, uint8_t inv = 0) {
    uint8_t f[250]; init_frame(f, 10);
    set_bits(f, 14, 10, 50U);  set_bits(f, 24, 10, 10U);  set_bits(f, 34, 10, 20U);
    set_bits(f, 44, 9, 120U);  set_bits(f, 53, 10, 25U);  set_bits(f, 63, 9, 60U);
    set_bits(f, 107, 10, 50U); set_bits(f, 117, 9, 300U); set_bits(f, 126, 10, 40U);
    set_bits(f, 136, 1, 1U);   set_bits(f, 137, 1, 0U);   set_bits(f, 138, 10, 5U);
    if (inv) for (int i = 0; i < 250; ++i) f[i] ^= 1U;
    WaasCorrections::instance().ingest_message(geo, 10, f, inv, t);
}

void send_mt25_zero(int geo, size_t n_slots, uint8_t iodp, double t) {
    for (size_t s = 0; s < n_slots; ++s) {
        uint8_t f[250]; init_frame(f, 25);
        set_bits(f, 14, 1, 0U); set_bits(f, 15, 6, static_cast<uint32_t>(s + 1));
        set_bits(f, 21, 8, 10U); set_bits(f, 117, 2, iodp);
        WaasCorrections::instance().ingest_message(geo, 25, f, 0, t);
    }
}

void send_mt18_conus(int geo, double t) {
    // Band 1: 115W (bits 145..149), 110W (bits 170..174), 105W (bits 195..199) for 30N..50N (15 IGPs -> block 0)
    uint8_t f1[250]; init_frame(f1, 18);
    set_bits(f1, 14, 4, 2U); set_bits(f1, 18, 4, 1U); set_bits(f1, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f1[24 + 145 + k] = 1; f1[24 + 170 + k] = 1; f1[24 + 195 + k] = 1; }
    WaasCorrections::instance().ingest_message(geo, 18, f1, 0, t);
    // Band 2: 100W (bits 19..23), 95W (bits 44..48), 90W (bits 69..73) for 30N..50N (15 IGPs -> block 0)
    uint8_t f2[250]; init_frame(f2, 18);
    set_bits(f2, 14, 4, 2U); set_bits(f2, 18, 4, 2U); set_bits(f2, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f2[24 + 19 + k] = 1; f2[24 + 44 + k] = 1; f2[24 + 69 + k] = 1; }
    WaasCorrections::instance().ingest_message(geo, 18, f2, 0, t);
}

void send_mt26(int geo, uint8_t givei, double t) {
    send_mt18_conus(geo, t);
    for (uint32_t band : {1U, 2U}) {
        uint8_t f[250]; init_frame(f, 26);
        set_bits(f, 14, 4, band); set_bits(f, 18, 4, 0U);
        for (int k = 0; k < 15; ++k) { set_bits(f, 22 + k * 13, 9, 24U); set_bits(f, 22 + k * 13 + 9, 4, givei); }
        set_bits(f, 217, 2, 1U);
        WaasCorrections::instance().ingest_message(geo, 26, f, 0, t);
    }
}

void send_mt28_diag(int geo, uint8_t iodp, int s0, int s1, uint8_t exp, uint32_t diag, double t) {
    uint8_t f[250]; init_frame(f, 28);
    set_bits(f, 14, 2, iodp);
    int slots[2] = {s0, s1};
    for (int bi = 0; bi < 2; ++bi) {
        if (slots[bi] <= 0) continue;
        int b = 16 + bi * 105;
        set_bits(f, b, 6, static_cast<uint32_t>(slots[bi])); set_bits(f, b + 6, 3, exp);
        set_bits(f, b + 9, 9, diag);  set_bits(f, b + 18, 9, diag);
        set_bits(f, b + 27, 9, diag); set_bits(f, b + 36, 9, diag);
    }
    WaasCorrections::instance().ingest_message(geo, 28, f, 0, t);
}

double sagnac_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    double th = EphemerisMath::OMEGA_E_DOT * (std::sqrt(dx * dx + dy * dy + dz * dz) / EphemerisMath::C_MPS);
    double xr = sx * std::cos(th) + sy * std::sin(th), yr = -sx * std::sin(th) + sy * std::cos(th);
    return std::sqrt((xr - rx) * (xr - rx) + (yr - ry) * (yr - ry) + (sz - rz) * (sz - rz));
}

SatObservation make_gps_obs(int prn, double az_deg, double el_deg, double t_rx,
                            double rx_x, double rx_y, double rx_z) {
    double phi = RX_LAT * M_PI / 180.0, lam = RX_LON * M_PI / 180.0;
    double az = az_deg * M_PI / 180.0, el = el_deg * M_PI / 180.0;
    double ec = std::cos(el) * std::sin(az), nc = std::cos(el) * std::cos(az), uc = std::sin(el);
    double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    double ux = -sl * ec - sp * cl * nc + cp * cl * uc;
    double uy =  cl * ec - sp * sl * nc + cp * sl * uc;
    double uz =            cp * nc      + sp * uc;
    double b = rx_x * ux + rx_y * uy + rx_z * uz;
    double c = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - GPS_R * GPS_R;
    double rng = -b + std::sqrt(b * b - c);
    double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    Ephemeris e{};
    e.prn = prn; e.isValid = true; e.isVerified = true; e.weekNumber = 2400;
    e.toc = static_cast<uint32_t>(T0); e.toe = static_cast<uint32_t>(T0);
    e.sqrta = std::sqrt(GPS_R); e.i0 = M_PI * 0.5;
    e.m0 = std::asin(std::clamp(pz / GPS_R, -1.0, 1.0));
    e.omega0 = std::atan2(py, px) + EphemerisMath::OMEGA_E_DOT * static_cast<double>(e.toe);

    double t_tx = t_rx - 0.070;
    for (int k = 0; k < 6; ++k) {
        double sx = 0, sy = 0, sz = 0, clk = 0;
        EphemerisMath::compute_sat_pos_clock(e, t_tx, sx, sy, sz, clk);
        double rho = sagnac_range(sx, sy, sz, rx_x, rx_y, rx_z);
        double atm = EphemerisMath::compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx);
        t_tx = t_rx - (rho + atm) / EphemerisMath::C_MPS + clk;
    }
    SatObservation so{};
    so.prn = prn; so.tx_time_sec = t_tx; so.cn0_dbhz = 46.0;
    so.lock_time_ms = 60000U; so.adr_valid = true; so.eph = e;
    return so;
}

void test_mt10_mt27_mt28_decode() {
    auto& wc = WaasCorrections::instance();
    wc.reset(); wc.set_reference_tow(T0);

    // 1. MT 10 inverted-polarity decode
    send_mt10(135, T0, 1);
    WaasDegradationParams deg{};
    assert(wc.get_degradation_params(135, deg));
    assert(std::fabs(deg.b_rrc - 0.100) < 1e-9 && std::fabs(deg.c_ltc_lsb - 0.020) < 1e-9);
    assert(std::fabs(deg.c_ltc_v1 - 0.001) < 1e-9 && std::fabs(deg.i_ltc_v1 - 120.0) < 1e-9);
    assert(std::fabs(deg.tau_ltc - 60.0) < 1e-9 && std::fabs(deg.c_iono_step - 0.050) < 1e-9);
    assert(std::fabs(deg.i_iono - 300.0) < 1e-9 && std::fabs(deg.c_iono_ramp - 0.0002) < 1e-9);
    assert(deg.rss_udre && !deg.rss_iono && std::fabs(deg.c_covariance - 0.5) < 1e-9);

    // 2. MT 28 upper-triangular E matrix & exact LOS delta_UDRE = sqrt(l_hat^T * R^T * R * l_hat)
    send_mt1(135, {1, 2, 3, 4, 5, 6}, 1, T0);
    uint8_t mt28[250]; init_frame(mt28, 28);
    set_bits(mt28, 14, 2, 1U);
    int b = 16;
    set_bits(mt28, b, 6, 1U); set_bits(mt28, b + 6, 3, 3U); // slot 1, scale = 2^-2 = 0.25
    set_bits(mt28, b + 9, 9, 16U);  set_bits(mt28, b + 18, 9, 12U);
    set_bits(mt28, b + 27, 9, 8U);  set_bits(mt28, b + 36, 9, 4U);
    set_signed(mt28, b + 45, 10, -4); set_signed(mt28, b + 55, 10, 2);
    set_signed(mt28, b + 65, 10, -6); set_signed(mt28, b + 75, 10, 3);
    set_signed(mt28, b + 85, 10, -2); set_signed(mt28, b + 95, 10, 1);
    wc.ingest_message(135, 28, mt28, 0, T0);

    WaasCovMatrix cov{};
    assert(wc.get_cov_matrix(135, 1, cov));
    const double le = 0.3, ln = -0.4, lu = std::sqrt(1.0 - le * le - ln * ln);
    double v0 = 0.25 * (16.0 * le - 4.0 * ln + 2.0 * lu - 6.0);
    double v1 = 0.25 * (12.0 * ln + 3.0 * lu - 2.0);
    double v2 = 0.25 * (8.0 * lu + 1.0), v3 = 0.25 * 4.0;
    double expected = std::sqrt(v0 * v0 + v1 * v1 + v2 * v2 + v3 * v3);
    assert(std::fabs(WaasIntegrity::compute_mt28_delta_udre(cov, le, ln, lu) - expected) < 1e-12);

    // 3. MT 27 regional polygons (rectangle + higher-priority triangle)
    uint8_t m27a[250]; init_frame(m27a, 27);
    set_bits(m27a, 14, 3, 2U); set_bits(m27a, 17, 3, 1U); set_bits(m27a, 20, 3, 0U);
    set_bits(m27a, 23, 3, 1U); set_bits(m27a, 26, 2, 1U); set_bits(m27a, 28, 4, 3U); set_bits(m27a, 32, 4, 7U);
    set_signed(m27a, 36, 8, 25); set_signed(m27a, 44, 9, -125);
    set_signed(m27a, 53, 8, 50); set_signed(m27a, 61, 9, -70); set_bits(m27a, 70, 1, 1U);
    wc.ingest_message(135, 27, m27a, 0, T0);

    uint8_t m27b[250]; init_frame(m27b, 27);
    set_bits(m27b, 14, 3, 2U); set_bits(m27b, 17, 3, 1U); set_bits(m27b, 20, 3, 1U);
    set_bits(m27b, 23, 3, 1U); set_bits(m27b, 26, 2, 3U); set_bits(m27b, 28, 4, 1U); set_bits(m27b, 32, 4, 9U);
    set_signed(m27b, 36, 8, 35); set_signed(m27b, 44, 9, -110);
    set_signed(m27b, 53, 8, 45); set_signed(m27b, 61, 9, -100); set_bits(m27b, 70, 1, 0U);
    wc.ingest_message(135, 27, m27b, 0, T0);

    bool act = false;
    assert(std::fabs(wc.get_region_delta_udre(135, 38.0, -102.0, T0 + 10.0, act) - 1.1) < 1e-9 && act);
    assert(std::fabs(wc.get_region_delta_udre(135, 42.0,  -90.0, T0 + 10.0, act) - 1.5) < 1e-9 && act);
    assert(std::fabs(wc.get_region_delta_udre(135, 10.0, -140.0, T0 + 10.0, act) - 8.0) < 1e-9 && act);
}

void test_pa_timeouts_and_tta() {
    auto& wc = WaasCorrections::instance();
    wc.reset(); wc.set_reference_tow(T0);
    send_mt1(135, {1, 2}, 1, T0);
    send_mt7(135, 2, 1, {0, 8}, T0);
    send_mt2(135, 2, 1, 1, 2, T0);
    send_mt10(135, T0); send_mt25_zero(135, 2, 1, T0);
    send_mt26(135, 4, T0); send_mt28_diag(135, 1, 1, 2, 5, 1, T0);

    WaasBeta2Eval ev{};
    // Fast correction PA timeouts by MT 7 ai & IODF (DO-229E Table 2-2: ai=0 -> 120 s, ai=8 -> 42 s)
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 119.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 120.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(wc.evaluate_gps_beta2(2, 10, T0 + 41.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(2, 10, T0 + 42.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
    send_mt2(135, 2, 3, 1, 2, T0 + 42.0); // IODF=3 enforces 12 s PA limit
    assert(wc.evaluate_gps_beta2(2, 10, T0 + 53.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(2, 10, T0 + 54.2, RX_LAT, RX_LON, 45.0, 45.0, ev));

    // 240 s PA long-term timeout (DO-229E Table A-21)
    send_mt10(135, T0 + 230.0); send_mt7(135, 2, 1, {0, 8}, T0 + 230.0);
    send_mt28_diag(135, 1, 1, 2, 5, 1, T0 + 230.0);
    send_mt2(135, 2, 1, 1, 2, T0 + 235.0);
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 239.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    send_mt2(135, 2, 1, 1, 2, T0 + 240.0);
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 240.2, RX_LAT, RX_LON, 45.0, 45.0, ev));

    // 600 s MT 26 iono timeout (DO-229E Table A-21)
    send_mt25_zero(135, 2, 1, T0 + 590.0); send_mt10(135, T0 + 590.0);
    send_mt7(135, 2, 1, {0, 8}, T0 + 590.0); send_mt28_diag(135, 1, 1, 2, 5, 1, T0 + 590.0);
    send_mt2(135, 2, 1, 1, 2, T0 + 598.0);
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 599.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 600.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
}

void seed_full_beta2(double t, uint8_t udrei, uint8_t cov_exp, uint32_t cov_diag) {
    auto& wc = WaasCorrections::instance();
    wc.reset(); wc.set_reference_tow(t);
    send_mt1(135, {1, 2, 3, 4, 5, 6}, 1, t);
    send_mt7(135, 2, 1, {0, 0, 0, 0, 0, 0}, t);
    send_mt2(135, 6, 1, 1, udrei, t);
    send_mt10(135, t); send_mt25_zero(135, 6, 1, t); send_mt26(135, 3, t);
    send_mt28_diag(135, 1, 1, 2, cov_exp, cov_diag, t);
    send_mt28_diag(135, 1, 3, 4, cov_exp, cov_diag, t);
    send_mt28_diag(135, 1, 5, 6, cov_exp, cov_diag, t);
}

void test_beta2_protection_levels_and_gating() {
    double rx_x = 0, rx_y = 0, rx_z = 0;
    EphemerisMath::lla_to_ecef(RX_LAT, RX_LON, RX_ALT, rx_x, rx_y, rx_z);
    PvtSolution guess{};
    guess.x_ecef = rx_x + 10.0; guess.y_ecef = rx_y - 10.0; guess.z_ecef = rx_z + 5.0;

    auto make_obs6 = [&](double t_ep) {
        return std::vector<SatObservation>{
            make_gps_obs(1,   0.0, 45.0, t_ep, rx_x, rx_y, rx_z),
            make_gps_obs(2,  60.0, 55.0, t_ep, rx_x, rx_y, rx_z),
            make_gps_obs(3, 120.0, 35.0, t_ep, rx_x, rx_y, rx_z),
            make_gps_obs(4, 180.0, 65.0, t_ep, rx_x, rx_y, rx_z),
            make_gps_obs(5, 240.0, 40.0, t_ep, rx_x, rx_y, rx_z),
            make_gps_obs(6, 300.0, 50.0, t_ep, rx_x, rx_y, rx_z),
        };
    };

    // 0. IPP bilinear isolation: distant Band 0 GIVEI=14 must NOT inflate local Colorado UIVE
    {
        PvtSolver::reset_ekf(); ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
        seed_full_beta2(T0, 2, 2, 8);
        uint8_t f18_b0[250]; init_frame(f18_b0, 18);
        set_bits(f18_b0, 14, 4, 3U); set_bits(f18_b0, 18, 4, 0U); set_bits(f18_b0, 22, 2, 1U);
        for (int k = 0; k < 15; ++k) f18_b0[24 + k] = 1;
        WaasCorrections::instance().ingest_message(135, 18, f18_b0, 0, T0);
        uint8_t f26_b0[250]; init_frame(f26_b0, 26);
        set_bits(f26_b0, 14, 4, 0U); set_bits(f26_b0, 18, 4, 0U);
        for (int k = 0; k < 15; ++k) { set_bits(f26_b0, 22 + k * 13, 9, 24U); set_bits(f26_b0, 22 + k * 13 + 9, 4, 14U); }
        set_bits(f26_b0, 217, 2, 1U);
        WaasCorrections::instance().ingest_message(135, 26, f26_b0, 0, T0);
        WaasBeta2Eval ev_iso{};
        assert(WaasCorrections::instance().evaluate_gps_beta2(1, 10, T0, RX_LAT, RX_LON, 45.0, 45.0, ev_iso));
        assert(ev_iso.sigma_uire_var_m2 < 1.0); // Local GIVEI=3 (~0.21 m^2), NOT Band 0 GIVEI=14 (187 m^2)
    }

    // 1. Nominal Beta-2 (LNAV/VNAV): HAL <= 556 m, VAL <= 50 m
    PvtSolver::reset_ekf(); ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
    seed_full_beta2(T0, 2, 2, 8);
    PvtSolution sol = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol.valid && sol.hpl_sbas_valid && sol.vpl_sbas_valid && sol.beta2_valid);
    assert(sol.hpl_sbas_m > 1.0 && sol.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol.vpl_sbas_m > 1.0 && sol.vpl_sbas_m <= WaasIntegrity::VAL_BETA2_M);

    // 2. VAL exceeded (> 50 m) while HAL <= 556 m -> fails down cleanly to Beta-1 horizontal
    PvtSolver::reset_ekf(); seed_full_beta2(T0, 12, 2, 8);
    PvtSolution sol_val = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_val.valid && sol_val.vpl_sbas_m > WaasIntegrity::VAL_BETA2_M);
    assert(sol_val.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol_val.hpl_sbas_valid && !sol_val.vpl_sbas_valid && !sol_val.beta2_valid);

    // 3. HAL exceeded (> 556 m) -> both HPL & VPL gated false
    PvtSolver::reset_ekf(); seed_full_beta2(T0, 13, 7, 16);
    PvtSolution sol_hal = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_hal.valid && sol_hal.hpl_sbas_m > WaasIntegrity::HAL_BETA2_M);
    assert(!sol_hal.hpl_sbas_valid && !sol_hal.vpl_sbas_valid && !sol_hal.beta2_valid);

    // 4. GEO MT 0 alert fails down to intrinsic GPS/FDE within 0.2 s (<= 6.2 s TTA)
    PvtSolver::reset_ekf(); seed_full_beta2(T0, 2, 2, 8);
    PvtSolution sol_ok = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_ok.valid && sol_ok.beta2_valid);
    uint8_t mt0[250]; init_frame(mt0, 0);
    WaasCorrections::instance().ingest_message(135, 0, mt0, 0, T0 + 0.1);
    PvtSolution sol_alert = PvtSolver::solve(make_obs6(T0 + 0.2), sol_ok);
    assert(sol_alert.valid && !sol_alert.beta2_valid && !sol_alert.vpl_sbas_valid && !sol_alert.hpl_sbas_valid);
    assert(sol_alert.hpl_sbas_m == 0.0 && sol_alert.vpl_sbas_m == 0.0);
    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
}

} // namespace

int main() {
    ConstellationManager::getInstance().commitIono(IonoParams{});
    test_mt10_mt27_mt28_decode();
    test_pa_timeouts_and_tta();
    test_beta2_protection_levels_and_gating();
    std::printf("[PASS] test_waas_beta2\n");
    return 0;
}
