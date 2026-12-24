#include "constellation_c.h"
#include "ephemeris_math_c.h"
#include "nav_engine_c.h"
#include "nav_pvt_c.h"
#include "obs_preprocessor_c.h"
#include "pvt_solver_c.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

extern "C" {
uint8_t l1if_c_obs_get_waas_mode(void) { return L1IF_WAAS_MODE_OFF; }
int64_t l1if_c_mono_sec(void) { return 100; }
void l1if_c_nav_engine_dbg_log(const char *, void *) {}
void l1if_c_nav_engine_ui_log(const char *, void *) {}
void l1if_c_nav_engine_emit_debug_msg(l1if_c_nav_engine_t *, uint8_t, uint8_t, const char *) {}
bool hal_time_discipline_pps_and_rtc(int, hal_pps_discipliner_t *, uint32_t, double, double, double, double, int, uint64_t, uint64_t, double *) { return false; }
bool hal_nvram_save(struct HotStartNavState) { return false; }
void l1if_c_net_broadcast_pvt_json(l1if_c_net_if_t *, int, double, double, double, double, double, double, double, double, double, int, uint32_t, uint16_t) {}
void l1if_c_net_broadcast_pvt_bin(l1if_c_net_if_t *, const l1if_nav_pvt_bin_t *, uint64_t) {}
void l1if_c_net_broadcast_sync_obs(l1if_c_net_if_t *, const l1if_sync_obs_t *, uint64_t) {}
bool l1if_c_binlog_write_record(l1if_c_binary_logger_t *, uint8_t, uint64_t, const void *, uint16_t) { return false; }
void l1if_c_obs_apply_waas_and_weights(l1if_c_prep_epoch_t *prep, double ref_lat, double ref_lon) {
    if (!prep) return;
    prep->num_sats = static_cast<int>(prep->n);
    prep->num_waas = 0;
    for (size_t i = 0; i < prep->n; ++i) if (prep->clean_obs[i].is_sbas) prep->num_waas++;
    prep->clean_gps_sats = prep->num_sats - prep->num_waas;
    if (prep->n < 4U || prep->clean_gps_sats < 4) return;
    for (size_t i = 0; i < prep->n; ++i) {
        l1if_c_compute_obs_weight(
            prep->sv_x[i], prep->sv_y[i], prep->sv_z[i],
            prep->xu, prep->yu, prep->zu, ref_lat, ref_lon,
            prep->clean_obs[i].is_sbas, prep->clean_obs[i].cn0_dbhz,
            prep->clean_obs[i].adr_valid, prep->clean_obs[i].lock_time_ms,
            false, -1.0, -1.0, -1.0, &prep->sigma_sat[i], &prep->w_sat[i]);
    }
    prep->valid = true;
}
}

namespace {

void test_snap_waas_tx() {
    const double rx_est = 200000.0, rho_hat = 38000000.0, atmos_m = 12.0, sub_ms = 0.35;
    const double clk_old = 1.0e-6, clk_new = 1.2e-6, old_wrong = rx_est - 0.100;
    double new_tx = 0.0, pr_delta = 0.0;
    const double snapped = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, old_wrong, sub_ms, clk_old, clk_new, &new_tx, &pr_delta);
    assert(std::fabs(snapped - new_tx) < 1e-12 && std::fabs(snapped - old_wrong) > 1e-3);
    assert(std::fabs(pr_delta - ((old_wrong - new_tx) + (clk_new - clk_old)) * L1IF_C_MPS) < 1e-3);
    assert(std::fabs(l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, old_wrong, sub_ms, clk_old, clk_new, nullptr, nullptr) - snapped) < 1e-12);
    pr_delta = 999.0;
    const double kept = l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, snapped, sub_ms, clk_old, clk_new, &new_tx, &pr_delta);
    assert(std::fabs(kept - snapped) < 1e-12 && pr_delta == 0.0);
    assert(std::fabs(l1if_c_pvt_snap_waas_tx(rx_est, rho_hat, atmos_m, snapped, sub_ms, clk_old, clk_new, nullptr, nullptr) - snapped) < 1e-12);
}

void test_wls_normal_eq_and_dops_edge_cases() {
    double HT_H[4][4]{}, HT_dy[4]{};
    const double sx[5] = {2.5e7, 1.5e7, 1.5e7, 1.5e7, 0.0};
    const double sy[5] = {0.0, 2.0e7, -1.0e7, -1.0e7, 0.0};
    const double sz[5] = {0.0, 0.0, 1.7e7, -1.7e7, 0.0};
    const double pr[5] = {2.5e7, 2.5e7, 2.5e7, 2.5e7, 0.0};
    const double w[5]  = {1.0, 1.0, 1.0, 1.0, 1.0};

    // NULL and n == 0 guards on l1if_c_pvt_accum_wls_normal_eq
    l1if_c_pvt_accum_wls_normal_eq(nullptr, sy, sz, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, nullptr, sz, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, nullptr, pr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, nullptr, w, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, nullptr, 4U, 0, 0, 0, 0, HT_H, HT_dy);
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, w, 0U, 0, 0, 0, 0, HT_H, HT_dy);
    assert(HT_H[3][3] == 0.0);

    // Colocated 5th SV (rho_hat < 1.0) skipped cleanly; 4 valid SVs accumulated
    l1if_c_pvt_accum_wls_normal_eq(sx, sy, sz, pr, w, 5U, 0.0, 0.0, 0.0, 0.0, HT_H, HT_dy);
    assert(std::fabs(HT_H[3][3] - 4.0) < 1e-9);

    // DOP guards: NULL, n == 0, singular (<4 SVs), degenerate high-DOP (tr_xyz >= 10000), valid + NULL outputs
    double pdop = 0.0, hdop = 0.0, vdop = 0.0;
    assert(!l1if_c_pvt_compute_dops(nullptr, sy, sz, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, nullptr, sz, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, nullptr, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, sz, 0U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));
    assert(!l1if_c_pvt_compute_dops(sx, sy, sz, 3U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));

    // Nearly identical SVs -> solvable but tr_xyz >= 10000.0 rejected
    const double dx_bad[4] = {2.0e7, 2.0e7, 2.0e7, 2.0e7 + 5.0e4};
    const double dy_bad[4] = {0.0,   1.0e5, 0.0,   5.0e4};
    const double dz_bad[4] = {0.0,   0.0,   1.0e5, 5.0e4};
    assert(!l1if_c_pvt_compute_dops(dx_bad, dy_bad, dz_bad, 4U, 0, 0, 0, 0, 0, &pdop, &hdop, &vdop));

    // Valid geometry with colocated 5th SV (r < 1.0 skipped) + both non-NULL and NULL output pointers
    assert(l1if_c_pvt_compute_dops(sx, sy, sz, 5U, 0.0, 0.0, 0.0, 0.0, 0.0, &pdop, &hdop, &vdop));
    assert(pdop > 0.0 && hdop > 0.0 && vdop > 0.0);
    assert(l1if_c_pvt_compute_dops(sx, sy, sz, 4U, 0.0, 0.0, 0.0, 0.0, 0.0, nullptr, nullptr, nullptr));
}

void test_raim_eval_waas_and_gps_clamps() {
    const double sx[4] = {2.5e7, 1.5e7, 1.5e7, 1.5e7}, sy[4] = {0.0, 2.0e7, -1.0e7, -1.0e7}, sz[4] = {0.0, 0.0, 1.7e7, -1.7e7};
    double pr[4]{};
    for (int i = 0; i < 4; ++i) pr[i] = std::sqrt(sx[i]*sx[i] + sy[i]*sy[i] + sz[i]*sz[i]);
    pr[2] += 25.0;
    const double w[4] = {1.0, 1.0, 1.0, 1.0}, sig[4] = {0.5, 2.5, 10.0, 20.0};
    double max_norm = 0.0, wsse = 0.0;
    size_t worst = 99U;
    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, true, &max_norm, &wsse, &worst);
    assert(worst == 2U && max_norm > 1.0 && wsse > 500.0);
    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, false, &max_norm, &wsse, &worst);
    assert(worst == 2U && max_norm >= 1.0);
    l1if_c_pvt_eval_raim(sx, sy, sz, pr, w, sig, 4U, 0, 0, 0, 0, false, nullptr, nullptr, nullptr);
}

l1if_c_sat_obs_t make_c_gps_obs(int prn, double az_deg, double el_deg,
                                double rx_x, double rx_y, double rx_z,
                                double lat_deg, double lon_deg, double t_rx,
                                uint32_t toe_sec, double pr_fault_m = 0.0) {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kGpsR = 26561603.0;
    constexpr double kL1Lambda = L1IF_C_MPS / 1575420000.0;
    const double d2r = kPi / 180.0;
    const double phi = lat_deg * d2r, lam = lon_deg * d2r;
    const double az = az_deg * d2r, el = el_deg * d2r;
    const double ec = std::cos(el) * std::sin(az), nc = std::cos(el) * std::cos(az), uc = std::sin(el);
    const double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    const double ux = -sl * ec - sp * cl * nc + cp * cl * uc;
    const double uy =  cl * ec - sp * sl * nc + cp * sl * uc;
    const double uz =            cp * nc      + sp * uc;
    const double b = rx_x * ux + rx_y * uy + rx_z * uz;
    const double c = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - kGpsR * kGpsR;
    const double rng = -b + std::sqrt(b * b - c);
    const double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    l1if_c_gps_ephem_t e{};
    e.prn = prn; e.is_valid = true; e.is_verified = true; e.week_number = 2400;
    e.toc = toe_sec; e.toe = toe_sec; e.sqrta = std::sqrt(kGpsR); e.i0 = kPi * 0.5;
    e.m0 = std::asin(std::clamp(pz / kGpsR, -1.0, 1.0));
    e.omega0 = std::atan2(py, px) + L1IF_OMEGA_E_DOT * static_cast<double>(toe_sec);

    l1if_c_ephem_t me{};
    l1if_c_gps_to_math_ephem(&e, &me);
    double t_tx = t_rx - 0.070, sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0;
    for (int k = 0; k < 6; ++k) {
        l1if_c_compute_sat_pos_clock(&me, t_tx, &sx, &sy, &sz, &clk);
        const double rho = l1if_c_sagnac_range_m(sx, sy, sz, rx_x, rx_y, rx_z);
        const double atm = l1if_c_compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx);
        t_tx = t_rx - (rho + atm) / L1IF_C_MPS + clk;
    }
    const double t_tx_obs = t_tx - (pr_fault_m / L1IF_C_MPS);
    double xm = 0.0, ym = 0.0, zm = 0.0, cm = 0.0, xp = 0.0, yp = 0.0, zp = 0.0, cp_clk = 0.0;
    l1if_c_compute_sat_pos_clock(&me, t_tx_obs, &sx, &sy, &sz, &clk);
    l1if_c_compute_sat_pos_clock(&me, t_tx_obs - 0.05, &xm, &ym, &zm, &cm);
    l1if_c_compute_sat_pos_clock(&me, t_tx_obs + 0.05, &xp, &yp, &zp, &cp_clk);
    const double vxs = (xp - xm) * 10.0, vys = (yp - ym) * 10.0, vzs = (zp - zm) * 10.0;
    const double sv_clk_dot_mps = ((cp_clk - cm) * 10.0) * L1IF_C_MPS;
    const double dx0 = sx - rx_x, dy0 = sy - rx_y, dz0 = sz - rx_z;
    const double th = L1IF_OMEGA_E_DOT * (std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0) / L1IF_C_MPS);
    const double cth = std::cos(th), sth = std::sin(th);
    const double dx = (sx * cth + sy * sth) - rx_x, dy = (-sx * sth + sy * cth) - rx_y, dz = sz - rx_z;
    const double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double sv_los_vel = (dx * (vxs * cth + vys * sth) + dy * (-vxs * sth + vys * cth) + dz * vzs) / rho;

    l1if_c_sat_obs_t so{};
    so.prn = prn; so.tx_time_sec = t_tx_obs;
    so.doppler_hz = -(sv_los_vel - sv_clk_dot_mps) / kL1Lambda;
    so.cn0_dbhz = 46.0; so.lock_time_ms = 60000U; so.adr_valid = true; so.eph = e;
    return so;
}

void fill_ring_obs(l1if_c_sat_obs_t *out, size_t n, double rx_x, double rx_y, double rx_z,
                   double lat, double lon, double t_ep, uint32_t toe) {
    static const double az[6] = {0.0, 60.0, 120.0, 180.0, 240.0, 300.0}, el[6] = {45.0, 55.0, 35.0, 65.0, 40.0, 50.0};
    for (size_t i = 0; i < n; ++i)
        out[i] = make_c_gps_obs(static_cast<int>(i + 1U), az[i], el[i], rx_x, rx_y, rx_z, lat, lon, t_ep, toe);
}

void fill_tetra_obs(l1if_c_sat_obs_t out[4], double rx_x, double rx_y, double rx_z,
                    double lat, double lon, double t_ep, uint32_t toe, double fault0_m = 0.0) {
    static const double az[4] = {0.0, 120.0, 240.0, 60.0}, el[4] = {20.0, 20.0, 20.0, 85.0};
    for (int i = 0; i < 4; ++i)
        out[i] = make_c_gps_obs(i + 1, az[i], el[i], rx_x, rx_y, rx_z, lat, lon, t_ep, toe, i == 0 ? fault0_m : 0.0);
}

void test_pvt_loop_4sv_pdop_rejection_streak() {
    constexpr double kLat = 39.9778, kLon = -105.1319, kAlt = 1626.0, kT0 = 200000.0;
    constexpr uint32_t kToe = 200000U;
    l1if_c_iono_page_t empty_iono{};
    l1if_c_constellation_commit_iono(&empty_iono);
    l1if_c_pvt_reset_ekf();
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    l1if_c_lla_to_ecef(kLat, kLon, kAlt, &rx_x, &rx_y, &rx_z);

    static l1if_c_nav_engine_t eng{};
    std::memset(&eng.last_pvt, 0, sizeof(eng.last_pvt));
    l1if_c_lpv_hysteresis_reset(&eng.lpv_hyst);
    eng.consecutive_pvt_rejections = 0; eng.replay_mode = true; eng.latest_gps_week = 2400U;
    eng.last_pvt.x_ecef = rx_x + 15.0; eng.last_pvt.y_ecef = rx_y - 10.0; eng.last_pvt.z_ecef = rx_z + 5.0;

    // 1. Seed EKF with a 6-SV low-PDOP fix
    l1if_c_sat_obs_t obs6[6]{};
    fill_ring_obs(obs6, 6U, rx_x, rx_y, rx_z, kLat, kLon, kT0, kToe);
    l1if_c_nav_engine_process_5hz_pvt(&eng, obs6, 6U, 200ULL, 6);
    assert(eng.last_pvt.valid && eng.last_pvt.pdop < 4.0 && eng.consecutive_pvt_rejections == 0);

    // 2. 4-SV weak geometry with 8.5 <= PDOP <= 9.2 must NOT increment consecutive_pvt_rejections
    for (int ep = 1; ep <= 45; ++ep) {
        const double t_ep = kT0 + static_cast<double>(ep) * 0.2;
        const l1if_c_sat_obs_t obs4_hi[4] = {
            make_c_gps_obs(1,   0.0, 45.0, rx_x, rx_y, rx_z, kLat, kLon, t_ep, kToe),
            make_c_gps_obs(2, 120.0, 45.0, rx_x, rx_y, rx_z, kLat, kLon, t_ep, kToe),
            make_c_gps_obs(3, 240.0, 45.0, rx_x, rx_y, rx_z, kLat, kLon, t_ep, kToe),
            make_c_gps_obs(4,  60.0, 32.0, rx_x, rx_y, rx_z, kLat, kLon, t_ep, kToe),
        };
        if (ep == 1) {
            l1if_c_pvt_sol_t probe{};
            l1if_c_pvt_solve(obs4_hi, 4U, &eng.last_pvt, &probe);
            assert(!probe.valid && probe.num_sats == 4 && probe.pdop >= 8.5 && probe.pdop <= 9.2);
        }
        l1if_c_nav_engine_process_5hz_pvt(&eng, obs4_hi, 4U, 200ULL * static_cast<uint64_t>(ep + 1), 4);
        assert(eng.consecutive_pvt_rejections == 0 && eng.last_pvt.valid);
    }

    // 3. Low-PDOP 4-SV fault (+40 m on PRN 1) still rejects against live EKF and increments streak
    for (int ep = 1; ep <= 3; ++ep) {
        const double t_ep = kT0 + 9.0 + static_cast<double>(ep) * 0.2;
        l1if_c_sat_obs_t obs4_fault[4]{};
        fill_tetra_obs(obs4_fault, rx_x, rx_y, rx_z, kLat, kLon, t_ep, kToe, +40.0);
        if (ep == 1) {
            l1if_c_pvt_sol_t probe{};
            l1if_c_pvt_solve(obs4_fault, 4U, &eng.last_pvt, &probe);
            assert(!probe.valid && probe.num_sats == 4 && probe.pdop < 4.0);
        }
        l1if_c_nav_engine_process_5hz_pvt(&eng, obs4_fault, 4U, 200ULL * static_cast<uint64_t>(ep + 46), 4);
        assert(eng.consecutive_pvt_rejections == ep);
    }
}

void test_ekf_reseed_after_60s_gap() {
    constexpr double kLat = 39.9778, kLon = -105.1319, kAlt = 1626.0, kT0 = 200000.0;
    constexpr uint32_t kToe = 200000U;
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    l1if_c_lla_to_ecef(kLat, kLon, kAlt, &rx_x, &rx_y, &rx_z);
    l1if_c_pvt_reset_ekf();

    // 1. Cold-start 4-SV fix (!g_ekf.initialized) must be rejected
    l1if_c_pvt_sol_t guess{}, sol{}, seed_fix{}, reseed{};
    guess.x_ecef = rx_x + 15.0; guess.y_ecef = rx_y - 10.0; guess.z_ecef = rx_z + 5.0;
    l1if_c_sat_obs_t obs4[4]{}, obs6[6]{}, obs5[5]{};
    fill_tetra_obs(obs4, rx_x, rx_y, rx_z, kLat, kLon, kT0, kToe);
    l1if_c_pvt_solve(obs4, 4U, &guess, &sol);
    assert(!sol.valid && sol.num_sats == 4 && sol.pdop < 4.0);

    // 2. Seed EKF with 6-SV fix, then jump >60s so EKF resets (!g_ekf.initialized)
    fill_ring_obs(obs6, 6U, rx_x, rx_y, rx_z, kLat, kLon, kT0, kToe);
    l1if_c_pvt_solve(obs6, 6U, &guess, &seed_fix);
    assert(seed_fix.valid && seed_fix.pdop < 4.0);

    const double t_gap = kT0 + 75.0;
    fill_tetra_obs(obs4, rx_x, rx_y, rx_z, kLat, kLon, t_gap, kToe, +200.0);
    l1if_c_pvt_solve(obs4, 4U, &seed_fix, &sol);
    assert(!sol.valid && sol.num_sats == 4 && sol.pdop < 4.0);
    fill_tetra_obs(obs4, rx_x, rx_y, rx_z, kLat, kLon, t_gap + 0.2, kToe);
    l1if_c_pvt_solve(obs4, 4U, &seed_fix, &sol);
    assert(!sol.valid && sol.num_sats == 4 && sol.pdop < 4.0);

    // 3. 5-SV fix with pdop < 6.0 cleanly initializes EKF after the >60s gap
    fill_ring_obs(obs5, 5U, rx_x, rx_y, rx_z, kLat, kLon, t_gap + 0.4, kToe);
    l1if_c_pvt_solve(obs5, 5U, &seed_fix, &reseed);
    assert(reseed.valid && reseed.vel_valid && reseed.num_sats == 5 && reseed.pdop < 6.0);
    assert(std::hypot(std::hypot(reseed.x_ecef - rx_x, reseed.y_ecef - rx_y), reseed.z_ecef - rx_z) < 0.5);

    // 4. Subsequent clean 4-SV fix succeeds, proving EKF was initialized by the 5-SV re-seed
    fill_tetra_obs(obs4, rx_x, rx_y, rx_z, kLat, kLon, t_gap + 0.6, kToe);
    l1if_c_pvt_solve(obs4, 4U, &reseed, &sol);
    assert(sol.valid && sol.num_sats == 4);
    assert(std::hypot(std::hypot(sol.x_ecef - rx_x, sol.y_ecef - rx_y), sol.z_ecef - rx_z) < 0.5);
}

} // namespace

int main() {
    test_snap_waas_tx();
    test_wls_normal_eq_and_dops_edge_cases();
    test_raim_eval_waas_and_gps_clamps();
    test_pvt_loop_4sv_pdop_rejection_streak();
    test_ekf_reseed_after_60s_gap();
    std::printf("[PASS] test_pvt_solver_ext\n");
    return 0;
}
