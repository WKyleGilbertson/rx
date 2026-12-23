#include "EphemerisMath.hpp"
#include "ObsPreprocessor.hpp"
#include "PvtSolver.hpp"
#include "WaasBeta2Fixture.hpp"
#include "WaasCorrections.hpp"
#include "WaasIntegrity.hpp"
#include "waas_store_c.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

using namespace WaasBeta2Fixture;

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

    // 2. MT 28 upper-triangular E matrix & exact LOS delta_UDRE
    send_mt1(135, {1, 2, 3, 4, 5, 6}, 1, T0);
    uint8_t mt28[250]; init_frame(mt28, 28);
    set_bits(mt28, 14, 2, 1U);
    int b = 16;
    set_bits(mt28, b, 6, 1U); set_bits(mt28, b + 6, 3, 3U);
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
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 119.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 120.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(wc.evaluate_gps_beta2(2, 10, T0 + 41.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(2, 10, T0 + 42.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
    send_mt2(135, 2, 3, 1, 2, T0 + 42.0);
    assert(wc.evaluate_gps_beta2(2, 10, T0 + 53.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(2, 10, T0 + 54.2, RX_LAT, RX_LON, 45.0, 45.0, ev));

    send_mt10(135, T0 + 230.0); send_mt7(135, 2, 1, {0, 8}, T0 + 230.0);
    send_mt28_diag(135, 1, 1, 2, 5, 1, T0 + 230.0);
    send_mt2(135, 2, 1, 1, 2, T0 + 235.0);
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 239.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    send_mt2(135, 2, 1, 1, 2, T0 + 240.0);
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 240.2, RX_LAT, RX_LON, 45.0, 45.0, ev));

    send_mt25_zero(135, 2, 1, T0 + 590.0); send_mt10(135, T0 + 590.0);
    send_mt7(135, 2, 1, {0, 8}, T0 + 590.0); send_mt28_diag(135, 1, 1, 2, 5, 1, T0 + 590.0);
    send_mt2(135, 2, 1, 1, 2, T0 + 598.0);
    assert(wc.evaluate_gps_beta2(1, 10, T0 + 599.0, RX_LAT, RX_LON, 45.0, 45.0, ev));
    assert(!wc.evaluate_gps_beta2(1, 10, T0 + 600.2, RX_LAT, RX_LON, 45.0, 45.0, ev));
}

void test_beta2_protection_levels_and_gating(double rx_x, double rx_y, double rx_z) {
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
    const std::vector<int> all6 = {1, 2, 3, 4, 5, 6};

    // 0. IPP bilinear isolation: distant Band 0 GIVEI=14 must NOT inflate local UIVE
    {
        PvtSolver::reset_ekf(); ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
        seed_beta2_prns(all6, T0, 2, 2, 8);
        uint8_t f18[250]; init_frame(f18, 18);
        set_bits(f18, 14, 4, 3U); set_bits(f18, 18, 4, 0U); set_bits(f18, 22, 2, 1U);
        for (int k = 0; k < 15; ++k) f18[24 + k] = 1;
        ingest_both(135, 18, f18, 0, T0);
        uint8_t f26[250]; init_frame(f26, 26);
        set_bits(f26, 14, 4, 0U); set_bits(f26, 18, 4, 0U);
        for (int k = 0; k < 15; ++k) { set_bits(f26, 22 + k * 13, 9, 24U); set_bits(f26, 22 + k * 13 + 9, 4, 14U); }
        set_bits(f26, 217, 2, 1U);
        ingest_both(135, 26, f26, 0, T0);
        WaasBeta2Eval ev{};
        assert(WaasCorrections::instance().evaluate_gps_beta2(1, 10, T0, RX_LAT, RX_LON, 45.0, 45.0, ev));
        assert(ev.sigma_uire_var_m2 < 1.0);
    }

    // 1. Nominal Beta-2 (LNAV/VNAV): HAL <= 556 m, VAL <= 50 m
    PvtSolver::reset_ekf(); ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
    seed_beta2_prns(all6, T0, 2, 2, 8);
    PvtSolution sol = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol.valid && sol.hpl_sbas_valid && sol.vpl_sbas_valid && sol.beta2_valid);
    assert(sol.hpl_sbas_m > 1.0 && sol.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol.vpl_sbas_m > 1.0 && sol.vpl_sbas_m <= WaasIntegrity::VAL_BETA2_M);

    // 2. VAL exceeded (> 50 m) -> fail down cleanly to Beta-1 horizontal
    PvtSolver::reset_ekf(); seed_beta2_prns(all6, T0, 12, 2, 8);
    PvtSolution sol_val = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_val.valid && sol_val.vpl_sbas_m > WaasIntegrity::VAL_BETA2_M);
    assert(sol_val.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol_val.hpl_sbas_valid && !sol_val.vpl_sbas_valid && !sol_val.beta2_valid);

    // 3. HAL exceeded (> 556 m) -> both HPL & VPL gated false
    PvtSolver::reset_ekf(); seed_beta2_prns(all6, T0, 13, 7, 16);
    PvtSolution sol_hal = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_hal.valid && sol_hal.hpl_sbas_m > WaasIntegrity::HAL_BETA2_M);
    assert(!sol_hal.hpl_sbas_valid && !sol_hal.vpl_sbas_valid && !sol_hal.beta2_valid);

    // 4. GEO MT 0 alert fails down to intrinsic GPS/FDE within 0.2 s
    PvtSolver::reset_ekf(); seed_beta2_prns(all6, T0, 2, 2, 8);
    PvtSolution sol_ok = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_ok.valid && sol_ok.beta2_valid);
    uint8_t mt0[250]; init_frame(mt0, 0);
    ingest_both(135, 0, mt0, 0, T0 + 0.1);
    PvtSolution sol_alert = PvtSolver::solve(make_obs6(T0 + 0.2), sol_ok);
    assert(sol_alert.valid && !sol_alert.beta2_valid && !sol_alert.vpl_sbas_valid && !sol_alert.hpl_sbas_valid);
    assert(sol_alert.hpl_sbas_m == 0.0 && sol_alert.vpl_sbas_m == 0.0);
}

void test_beta2_coverage_pruning_floor(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix{};
    fix.valid = true; fix.x_ecef = rx_x; fix.y_ecef = rx_y; fix.z_ecef = rx_z;
    fix.lat_deg = RX_LAT; fix.lon_deg = RX_LON; fix.alt_m = RX_ALT;
    fix.pdop = 2.0; fix.rx_tow_sec = T0 - 0.2;
    NavEkf ekf; ekf.init(fix);

    const std::vector<SatObservation> obs6 = {
        make_gps_obs(1,   0.0, 45.0, T0, rx_x, rx_y, rx_z),
        make_gps_obs(2,  60.0, 55.0, T0, rx_x, rx_y, rx_z),
        make_gps_obs(3, 120.0, 35.0, T0, rx_x, rx_y, rx_z),
        make_gps_obs(4, 180.0, 65.0, T0, rx_x, rx_y, rx_z),
        make_gps_obs(5, 240.0, 40.0, T0, rx_x, rx_y, rx_z),
        make_gps_obs(6, 300.0, 50.0, T0, rx_x, rx_y, rx_z),
    };

    // 1. 6 GPS SVs with only 4 valid BETA2 evals -> fall back to 6 uncorrected GPS (no 4-SV starvation)
    ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
    seed_beta2_prns({1, 2, 3, 4}, T0);
    PreparedEpoch p4 = ObsPreprocessor::prepare(obs6, fix, ekf, T0 - 0.2, 0.0);
    assert(p4.valid && !p4.waas_beta2_active && !p4.waas_beta1_active && p4.num_sats == 6 && p4.clean_gps_sats == 6);
    assert(WaasCorrections::instance().get_last_applied() == 0);
    l1if_c_prep_epoch_t c4 = run_c_waas_weights(obs6, rx_x, rx_y, rx_z, L1IF_WAAS_MODE_BETA2);
    assert(c4.valid && !c4.waas_beta2_active && !c4.waas_beta1_active && c4.num_sats == 6 && c4.clean_gps_sats == 6);
    assert(l1if_c_waas_store_get_last_applied() == 0);

    // 2. BETA1 mode with 6 GPS SVs and only 4 valid BETA1 evals -> fall back to 6 uncorrected GPS
    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
    PreparedEpoch pb1 = ObsPreprocessor::prepare(obs6, fix, ekf, T0 - 0.2, 0.0);
    assert(pb1.valid && !pb1.waas_beta1_active && pb1.num_sats == 6 && pb1.clean_gps_sats == 6);
    l1if_c_prep_epoch_t cb1 = run_c_waas_weights(obs6, rx_x, rx_y, rx_z, L1IF_WAAS_MODE_BETA1);
    assert(cb1.valid && !cb1.waas_beta1_active && cb1.num_sats == 6 && cb1.clean_gps_sats == 6);

    // 3. 6 GPS SVs with 5 valid BETA2 evals -> activates BETA2 on 5 GPS SVs
    ObsPreprocessor::set_waas_mode(WaasMode::BETA2);
    seed_beta2_prns({1, 2, 3, 4, 5}, T0);
    PreparedEpoch p5 = ObsPreprocessor::prepare(obs6, fix, ekf, T0 - 0.2, 0.0);
    assert(p5.valid && p5.waas_beta2_active && p5.waas_beta1_active && p5.num_sats == 5 && p5.clean_gps_sats == 5);
    l1if_c_prep_epoch_t c5 = run_c_waas_weights(obs6, rx_x, rx_y, rx_z, L1IF_WAAS_MODE_BETA2);
    assert(c5.valid && c5.waas_beta2_active && c5.waas_beta1_active && c5.num_sats == 5 && c5.clean_gps_sats == 5);

    // 4. 4 GPS SVs + 1 WAAS GEO (and 4 GPS-only) still activates BETA2
    seed_beta2_prns({1, 2, 3, 4, 135}, T0);
    std::vector<SatObservation> obs4g1w(obs6.begin(), obs6.begin() + 4);
    obs4g1w.push_back(make_geo_obs(135, T0, rx_x, rx_y, rx_z));
    PreparedEpoch pgw = ObsPreprocessor::prepare(obs4g1w, fix, ekf, T0 - 0.2, 0.0);
    assert(pgw.valid && pgw.waas_beta2_active && pgw.num_sats == 5 && pgw.clean_gps_sats == 4 && pgw.num_waas == 1);
    l1if_c_prep_epoch_t cgw = run_c_waas_weights(obs4g1w, rx_x, rx_y, rx_z, L1IF_WAAS_MODE_BETA2);
    assert(cgw.valid && cgw.waas_beta2_active && cgw.num_sats == 5 && cgw.clean_gps_sats == 4 && cgw.num_waas == 1);

    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
    l1if_c_obs_set_waas_mode(L1IF_WAAS_MODE_OFF);
}

} // namespace

int main() {
    ConstellationManager::getInstance().commitIono(IonoParams{});
    double rx_x = 0, rx_y = 0, rx_z = 0;
    EphemerisMath::lla_to_ecef(RX_LAT, RX_LON, RX_ALT, rx_x, rx_y, rx_z);
    test_mt10_mt27_mt28_decode();
    test_pa_timeouts_and_tta();
    test_beta2_protection_levels_and_gating(rx_x, rx_y, rx_z);
    test_beta2_coverage_pruning_floor(rx_x, rx_y, rx_z);
    std::printf("[PASS] test_waas_beta2\n");
    return 0;
}
