#include "EphemerisMath.hpp"
#include "ObsPreprocessor.hpp"
#include "PvtSolver.hpp"
#include "WaasCorrections.hpp"
#include "WaasIntegrity.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr double RX_LAT = 39.9778, RX_LON = -105.1319, RX_ALT = 1626.0;
constexpr double T0 = 200000.0, GPS_R = 26561603.0;

void set_bits(uint8_t* f, int s, int n, uint32_t v) {
    for (int i = 0; i < n; ++i) f[s + i] = static_cast<uint8_t>((v >> (n - 1 - i)) & 1U);
}
void set_signed(uint8_t* f, int s, int n, int32_t v) {
    set_bits(f, s, n, static_cast<uint32_t>(v) & ((n >= 32) ? 0xFFFFFFFFU : ((1U << n) - 1U)));
}
void init_frame(uint8_t* f, uint8_t mt) {
    std::memset(f, 0, 250); set_bits(f, 0, 8, 0x53U); set_bits(f, 8, 6, mt);
}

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

void send_mt6(int geo, uint8_t iodf0, const std::vector<uint8_t>& udreis, double t) {
    uint8_t f[250]; init_frame(f, 6);
    set_bits(f, 14, 2, iodf0);
    for (size_t k = 0; k < udreis.size(); ++k) set_bits(f, 22 + static_cast<int>(k) * 4, 4, udreis[k]);
    WaasCorrections::instance().ingest_message(geo, 6, f, 0, t);
}

void send_mt7(int geo, uint8_t t_lat, uint8_t iodp, const std::vector<uint8_t>& ais, double t) {
    uint8_t f[250]; init_frame(f, 7);
    set_bits(f, 14, 4, t_lat); set_bits(f, 18, 2, iodp);
    for (size_t k = 0; k < ais.size(); ++k) set_bits(f, 22 + static_cast<int>(k) * 4, 4, ais[k]);
    WaasCorrections::instance().ingest_message(geo, 7, f, 0, t);
}

void send_mt10(int geo, double t) {
    uint8_t f[250]; init_frame(f, 10);
    set_bits(f, 14, 10, 50U);  set_bits(f, 24, 10, 10U);  set_bits(f, 34, 10, 20U);
    set_bits(f, 44, 9, 120U);  set_bits(f, 53, 10, 25U);  set_bits(f, 63, 9, 60U);
    set_bits(f, 107, 10, 50U); set_bits(f, 117, 9, 300U); set_bits(f, 126, 10, 40U);
    set_bits(f, 136, 1, 1U);   set_bits(f, 137, 1, 0U);   set_bits(f, 138, 10, 5U);
    WaasCorrections::instance().ingest_message(geo, 10, f, 0, t);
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
    uint8_t f1[250]; init_frame(f1, 18);
    set_bits(f1, 14, 4, 2U); set_bits(f1, 18, 4, 1U); set_bits(f1, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f1[24 + 145 + k] = 1; f1[24 + 170 + k] = 1; f1[24 + 195 + k] = 1; }
    WaasCorrections::instance().ingest_message(geo, 18, f1, 0, t);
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
        for (int k = 0; k < 15; ++k) {
            set_bits(f, 22 + k * 13, 9, 24U);
            set_bits(f, 22 + k * 13 + 9, 4, givei);
        }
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

void seed_full_beta3(double t, uint8_t udrei, uint8_t givei, uint8_t cov_exp, uint32_t cov_diag) {
    auto& wc = WaasCorrections::instance();
    wc.reset(); wc.set_reference_tow(t);
    send_mt1(135, {1, 2, 3, 4, 5, 6}, 1, t);
    send_mt7(135, 2, 1, {0, 0, 0, 0, 0, 0}, t);
    send_mt2(135, 6, 1, 1, udrei, t);
    send_mt10(135, t); send_mt25_zero(135, 6, 1, t); send_mt26(135, givei, t);
    send_mt28_diag(135, 1, 1, 2, cov_exp, cov_diag, t);
    send_mt28_diag(135, 1, 3, 4, cov_exp, cov_diag, t);
    send_mt28_diag(135, 1, 5, 6, cov_exp, cov_diag, t);
}

void test_alert_limit_gating_and_faildown() {
    // 1. LPV-200 pass: HPL < 40 m, VPL < 35 m -> phase_of_flight = 4 (LPV)
    auto lpv = WaasIntegrity::evaluate_alert_limits(24.0, 28.5, true, true, true);
    assert(lpv.valid && lpv.hpl_sbas_valid && lpv.vpl_sbas_valid && lpv.beta2_valid && lpv.beta3_valid);
    assert(lpv.phase_of_flight == WaasIntegrity::PHASE_LPV);

    // 2. VPL_SBAS = 42.0 m (> 35.0 m VAL_BETA3, <= 50.0 m VAL_BETA2) -> fail-down to LNAV/VNAV (3)
    auto lnav_vnav = WaasIntegrity::evaluate_alert_limits(24.0, 42.0, true, true, true);
    assert(lnav_vnav.valid && lnav_vnav.hpl_sbas_valid && lnav_vnav.vpl_sbas_valid);
    assert(!lnav_vnav.beta3_valid && lnav_vnav.beta2_valid);
    assert(lnav_vnav.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);

    // 3. VPL_SBAS = 42.0 m with PA vertical iono/cov timed out (beta2_data=false, beta1_data=true) -> LNAV (2)
    auto lnav_to = WaasIntegrity::evaluate_alert_limits(24.0, 42.0, false, true, true);
    assert(lnav_to.valid && lnav_to.hpl_sbas_valid && !lnav_to.vpl_sbas_valid);
    assert(!lnav_to.beta3_valid && !lnav_to.beta2_valid);
    assert(lnav_to.phase_of_flight == WaasIntegrity::PHASE_LNAV);

    // 4. VPL_SBAS > 50.0 m while HPL_SBAS <= 556.0 m -> fail-down to LNAV (2)
    auto lnav_vpl = WaasIntegrity::evaluate_alert_limits(38.0, 55.0, true, true, true);
    assert(lnav_vpl.valid && lnav_vpl.hpl_sbas_valid && !lnav_vpl.vpl_sbas_valid);
    assert(!lnav_vpl.beta3_valid && !lnav_vpl.beta2_valid);
    assert(lnav_vpl.phase_of_flight == WaasIntegrity::PHASE_LNAV);

    // 5. HPL_SBAS > 556.0 m -> En-Route fallback (0), all SBAS flags cleared
    auto enrt = WaasIntegrity::evaluate_alert_limits(600.0, 42.0, true, true, true);
    assert(enrt.valid && !enrt.hpl_sbas_valid && !enrt.vpl_sbas_valid && !enrt.beta2_valid && !enrt.beta3_valid);
    assert(enrt.phase_of_flight == WaasIntegrity::PHASE_ENROUTE);
}

void test_beta3_end_to_end_and_tta() {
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

    // 1. Nominal Class Beta-3 LPV-200 pass (HPL < 40 m, VPL < 35 m -> phase_of_flight = 4)
    PvtSolver::reset_ekf(); ObsPreprocessor::set_waas_mode(WaasMode::BETA3);
    seed_full_beta3(T0, 2, 3, 2, 8);
    PvtSolution sol = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol.valid && sol.hpl_sbas_valid && sol.vpl_sbas_valid && sol.beta2_valid && sol.beta3_valid);
    assert(sol.hpl_sbas_m > 1.0 && sol.hpl_sbas_m < WaasIntegrity::HAL_BETA3_M);
    assert(sol.vpl_sbas_m > 1.0 && sol.vpl_sbas_m < WaasIntegrity::VAL_BETA3_M);
    assert(sol.phase_of_flight == WaasIntegrity::PHASE_LPV);

    // 2. VPL_SBAS ~ 42 m (in (35 m, 50 m]) while HPL <= 556 m -> clean fail-down to LNAV/VNAV (3)
    PvtSolver::reset_ekf(); seed_full_beta3(T0, 7, 3, 2, 8);
    PvtSolution sol_vnav = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_vnav.valid && sol_vnav.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol_vnav.vpl_sbas_m > WaasIntegrity::VAL_BETA3_M && sol_vnav.vpl_sbas_m <= WaasIntegrity::VAL_BETA2_M);
    assert(sol_vnav.hpl_sbas_valid && sol_vnav.vpl_sbas_valid && sol_vnav.beta2_valid && !sol_vnav.beta3_valid);
    assert(sol_vnav.phase_of_flight == WaasIntegrity::PHASE_LNAV_VNAV);

    // 3. PA vertical iono (MT 26) timeout (> 600 s) -> clean fail-down to LNAV (2) without dropping 3D fix
    PvtSolver::reset_ekf(); seed_full_beta3(T0, 2, 3, 2, 8);
    const double t_to = T0 + 601.0;
    send_mt7(135, 2, 1, {0, 0, 0, 0, 0, 0}, t_to - 2.0);
    send_mt2(135, 6, 1, 1, 2, t_to - 1.0);
    send_mt10(135, t_to - 2.0); send_mt25_zero(135, 6, 1, t_to - 2.0);
    send_mt28_diag(135, 1, 1, 2, 2, 8, t_to - 2.0);
    send_mt28_diag(135, 1, 3, 4, 2, 8, t_to - 2.0);
    send_mt28_diag(135, 1, 5, 6, 2, 8, t_to - 2.0);
    PvtSolution sol_lnav = PvtSolver::solve(make_obs6(t_to), guess);
    assert(sol_lnav.valid && sol_lnav.hpl_sbas_m <= WaasIntegrity::HAL_BETA2_M);
    assert(sol_lnav.hpl_sbas_valid && !sol_lnav.vpl_sbas_valid && !sol_lnav.beta2_valid && !sol_lnav.beta3_valid);
    assert(sol_lnav.phase_of_flight == WaasIntegrity::PHASE_LNAV);

    // 4. 6.2 s TTA alert on UDREI = 15 (single SV excluded immediately within 0.2 s <= 6.2 s)
    PvtSolver::reset_ekf(); seed_full_beta3(T0, 2, 3, 2, 8);
    PvtSolution sol_ok = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_ok.valid && sol_ok.beta3_valid && sol_ok.phase_of_flight == WaasIntegrity::PHASE_LPV);
    send_mt6(135, 1, {15, 2, 2, 2, 2, 2}, T0 + 0.1);
    const double dt_tta = 0.2;
    assert(dt_tta <= WaasIntegrity::TTA_SEC);
    PvtSolution sol_u15_1 = PvtSolver::solve(make_obs6(T0 + dt_tta), sol_ok);
    assert(sol_u15_1.valid);
    assert(std::find(sol_u15_1.used_prns.begin(), sol_u15_1.used_prns.end(), 1) == sol_u15_1.used_prns.end());

    // 5. 6.2 s TTA alert on UDREI = 14 (Not Monitored) across 3 SVs (< 4 monitored -> En-Route 0)
    send_mt6(135, 1, {14, 14, 14, 2, 2, 2}, T0 + 0.3);
    PvtSolution sol_u14 = PvtSolver::solve(make_obs6(T0 + 0.4), sol_u15_1);
    assert(sol_u14.valid && !sol_u14.beta3_valid && !sol_u14.beta2_valid);
    assert(!sol_u14.hpl_sbas_valid && !sol_u14.vpl_sbas_valid);
    assert(sol_u14.phase_of_flight == WaasIntegrity::PHASE_ENROUTE);

    // 6. 6.2 s TTA alert on MT 0 (GEO Do Not Use) -> immediate En-Route (0), 3D fix preserved
    PvtSolver::reset_ekf(); seed_full_beta3(T0, 2, 3, 2, 8);
    PvtSolution sol_ok2 = PvtSolver::solve(make_obs6(T0), guess);
    assert(sol_ok2.valid && sol_ok2.beta3_valid && sol_ok2.phase_of_flight == WaasIntegrity::PHASE_LPV);
    uint8_t mt0[250]; init_frame(mt0, 0);
    WaasCorrections::instance().ingest_message(135, 0, mt0, 0, T0 + 0.1);
    PvtSolution sol_mt0 = PvtSolver::solve(make_obs6(T0 + 0.2), sol_ok2);
    assert(sol_mt0.valid && !sol_mt0.beta3_valid && !sol_mt0.beta2_valid);
    assert(!sol_mt0.vpl_sbas_valid && !sol_mt0.hpl_sbas_valid);
    assert(sol_mt0.phase_of_flight == WaasIntegrity::PHASE_ENROUTE);
    assert(sol_mt0.hpl_sbas_m == 0.0 && sol_mt0.vpl_sbas_m == 0.0);

    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
}

} // namespace

int main() {
    ConstellationManager::getInstance().commitIono(IonoParams{});
    test_alert_limit_gating_and_faildown();
    test_beta3_end_to_end_and_tta();
    std::printf("[PASS] test_waas_beta3\n");
    return 0;
}
