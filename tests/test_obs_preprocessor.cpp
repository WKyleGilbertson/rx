#include "ObsPreprocessor.hpp"
#include "WaasCorrections.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

constexpr double RX_LAT = 39.9778, RX_LON = -105.1319, RX_ALT = 1626.0;
constexpr double T_RX = 200000.0, GPS_R = 26561603.0, GEO_R = 42164000.0;

double sagnac_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    double th = EphemerisMath::OMEGA_E_DOT * (std::sqrt(dx * dx + dy * dy + dz * dz) / EphemerisMath::C_MPS);
    double xr = sx * std::cos(th) + sy * std::sin(th), yr = -sx * std::sin(th) + sy * std::cos(th);
    return std::sqrt((xr - rx) * (xr - rx) + (yr - ry) * (yr - ry) + (sz - rz) * (sz - rz));
}

SatObservation make_gps_obs(int prn, double az_deg, double el_deg,
                            double rx_x, double rx_y, double rx_z,
                            double cn0_dbhz = 45.0, double pr_fault_m = 0.0,
                            double tx_slip_sec = 0.0, uint32_t lock_ms = 60000U) {
    double phi = RX_LAT * M_PI / 180.0, lam = RX_LON * M_PI / 180.0;
    double az = az_deg * M_PI / 180.0, el = el_deg * M_PI / 180.0;
    double e_c = std::cos(el) * std::sin(az), n_c = std::cos(el) * std::cos(az), u_c = std::sin(el);
    double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    double ux = -sl * e_c - sp * cl * n_c + cp * cl * u_c;
    double uy =  cl * e_c - sp * sl * n_c + cp * sl * u_c;
    double uz =             cp * n_c      + sp * u_c;
    double b = rx_x * ux + rx_y * uy + rx_z * uz;
    double c = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - GPS_R * GPS_R;
    double rng = -b + std::sqrt(b * b - c);
    double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    Ephemeris e{};
    e.prn = prn; e.isValid = true; e.isVerified = true; e.weekNumber = 2400;
    e.toc = static_cast<uint32_t>(T_RX); e.toe = static_cast<uint32_t>(T_RX);
    e.sqrta = std::sqrt(GPS_R); e.i0 = M_PI * 0.5;
    e.m0 = std::asin(std::clamp(pz / GPS_R, -1.0, 1.0));
    e.omega0 = std::atan2(py, px) + EphemerisMath::OMEGA_E_DOT * static_cast<double>(e.toe);

    double t_tx = T_RX - 0.070;
    for (int k = 0; k < 5; ++k) {
        double sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0;
        EphemerisMath::compute_sat_pos_clock(e, t_tx, sx, sy, sz, clk);
        double rho = sagnac_range(sx, sy, sz, rx_x, rx_y, rx_z);
        double atm = EphemerisMath::compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx);
        t_tx = T_RX - (rho + atm) / EphemerisMath::C_MPS + clk;
    }

    SatObservation so{};
    so.prn = prn; so.tx_time_sec = t_tx - (pr_fault_m / EphemerisMath::C_MPS) + tx_slip_sec;
    so.cn0_dbhz = cn0_dbhz; so.lock_time_ms = lock_ms; so.adr_valid = true; so.eph = e;
    return so;
}

SatObservation make_waas_obs(int prn, double rx_x, double rx_y, double rx_z, double mt9_age_sec = 30.0) {
    double lon = -107.0 * M_PI / 180.0;
    double gx = GEO_R * std::cos(lon), gy = GEO_R * std::sin(lon), gz = 0.0;
    double tod = std::fmod(T_RX - 0.125 - mt9_age_sec, 86400.0);
    if (tod < 0.0) tod += 86400.0;

    WaasEphemeris we{};
    we.isValid = true; we.toa = static_cast<uint32_t>(std::round(tod)); we.ura = 2;
    we.x = gx; we.y = gy; we.z = gz;

    double rho = sagnac_range(gx, gy, gz, rx_x, rx_y, rx_z);
    double atm = EphemerisMath::compute_atmos_delay_m(gx, gy, gz, rx_x, rx_y, rx_z, T_RX - 0.125);
    double expected_tx = T_RX - (rho + atm) / EphemerisMath::C_MPS;

    SatObservation so{};
    so.prn = prn; so.tx_time_sec = expected_tx;
    so.sub_ms = std::ceil(expected_tx * 1000.0) - (expected_tx * 1000.0);
    so.cn0_dbhz = 42.0; so.lock_time_ms = 60000U; so.adr_valid = true;
    so.is_sbas = true; so.waas_eph = we;
    return so;
}

void set_bits(uint8_t* bits, int start, int len, uint32_t val) {
    for (int i = 0; i < len; ++i) bits[start + i] = static_cast<uint8_t>((val >> (len - 1 - i)) & 1U);
}

void set_signed(uint8_t* bits, int start, int len, int32_t val) {
    uint32_t mask = (len >= 32) ? 0xFFFFFFFFU : ((1U << len) - 1U);
    set_bits(bits, start, len, static_cast<uint32_t>(val) & mask);
}

void init_waas_frame(uint8_t* f, uint8_t mt) {
    std::memset(f, 0, 250);
    set_bits(f, 0, 8, 0x53U);
    set_bits(f, 8, 6, mt);
}

void seed_waas_corrections(const std::vector<int>& prns, uint8_t udrei) {
    auto& wc = WaasCorrections::instance();
    wc.reset();
    wc.set_reference_tow(T_RX);

    uint8_t mt1[250]; init_waas_frame(mt1, 1);
    for (int p : prns) mt1[14 + (p - 1)] = 1;
    set_bits(mt1, 224, 2, 1U);
    wc.ingest_message(135, 1, mt1, 0, T_RX);

    uint8_t mt2[250]; init_waas_frame(mt2, 2);
    set_bits(mt2, 14, 2, 1U); set_bits(mt2, 16, 2, 1U);
    for (size_t s = 0; s < prns.size(); ++s) {
        set_signed(mt2, 18 + static_cast<int>(s) * 12, 12, 8);
        set_bits(mt2, 174 + static_cast<int>(s) * 4, 4, udrei);
    }
    wc.ingest_message(135, 2, mt2, 0, T_RX);

    for (size_t s = 0; s < prns.size(); ++s) {
        uint8_t mt25[250]; init_waas_frame(mt25, 25);
        int b0 = 14;
        set_bits(mt25, b0 + 0, 1, 0U);
        set_bits(mt25, b0 + 1, 6, static_cast<uint32_t>(s + 1));
        set_bits(mt25, b0 + 7, 8, 10U);
        set_signed(mt25, b0 + 15, 9, 4); set_signed(mt25, b0 + 24, 9, -4);
        set_signed(mt25, b0 + 33, 9, 2); set_signed(mt25, b0 + 42, 10, 0);
        set_bits(mt25, b0 + 103, 2, 1U);
        wc.ingest_message(135, 25, mt25, 0, T_RX);
    }
}

PvtSolution make_prior_fix(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix{};
    fix.valid = true; fix.x_ecef = rx_x; fix.y_ecef = rx_y; fix.z_ecef = rx_z;
    fix.lat_deg = RX_LAT; fix.lon_deg = RX_LON; fix.alt_m = RX_ALT;
    fix.pdop = 2.0; fix.rx_tow_sec = T_RX - 0.200;
    return fix;
}

bool has_prn(const PreparedEpoch& prep, int prn) {
    for (const auto& o : prep.clean_obs) if (o.prn == prn) return true;
    return false;
}

double sigma_for_prn(const PreparedEpoch& prep, int prn) {
    for (size_t i = 0; i < prep.clean_obs.size(); ++i)
        if (prep.clean_obs[i].prn == prn) return prep.sigma_sat[i];
    return -1.0;
}

std::vector<SatObservation> make_base_gps4(double rx_x, double rx_y, double rx_z) {
    return {
        make_gps_obs(1,   0.0, 45.0, rx_x, rx_y, rx_z),
        make_gps_obs(2,  90.0, 55.0, rx_x, rx_y, rx_z),
        make_gps_obs(3, 180.0, 65.0, rx_x, rx_y, rx_z),
        make_gps_obs(4, 270.0, 35.0, rx_x, rx_y, rx_z),
    };
}

void test_gating_and_elevation_mask(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix = make_prior_fix(rx_x, rx_y, rx_z);
    NavEkf ekf; ekf.init(fix);
    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
    WaasCorrections::instance().reset();

    // 1a. Elevation mask (< 5 deg) retains 5 GPS SVs (variance-weighted), culls only when > 5 GPS
    auto obs = make_base_gps4(rx_x, rx_y, rx_z);
    obs.push_back(make_gps_obs(5, 45.0, 3.0, rx_x, rx_y, rx_z));
    PreparedEpoch prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && has_prn(prep, 5));
    assert(sigma_for_prn(prep, 5) > sigma_for_prn(prep, 3));

    auto obs6 = obs;
    obs6.push_back(make_gps_obs(6, 135.0, 50.0, rx_x, rx_y, rx_z));
    prep = ObsPreprocessor::prepare(obs6, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && !has_prn(prep, 5) && has_prn(prep, 6));

    std::vector<SatObservation> obs_min = {obs[0], obs[1], obs[2], obs[4]};
    prep = ObsPreprocessor::prepare(obs_min, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 4 && has_prn(prep, 5));

    // 1b. Bit-sync +/- 1..10 ms slip auto-snaps; > 22 ms gross outlier is dropped
    obs[4] = make_gps_obs(5, 45.0, 40.0, rx_x, rx_y, rx_z, 45.0, 0.0, +0.003);
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && has_prn(prep, 5));

    obs[4] = make_gps_obs(5, 45.0, 40.0, rx_x, rx_y, rx_z, 45.0, 0.0, +0.030);
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 4 && !has_prn(prep, 5));

    // 1c. WAAS MT 9 staleness gate (> 360 s rejected; <= 360 s accepted in BETA1, stripped in OFF)
    obs.resize(4);
    obs.push_back(make_waas_obs(135, rx_x, rx_y, rx_z, 500.0));
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.num_waas == 0 && !has_prn(prep, 135));

    obs.back() = make_waas_obs(135, rx_x, rx_y, rx_z, 30.0);
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.num_waas == 1 && has_prn(prep, 135));

    ObsPreprocessor::set_waas_mode(WaasMode::OFF);
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.num_waas == 0 && !has_prn(prep, 135));
}

void test_waas_beta1_retention_and_fallback(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix = make_prior_fix(rx_x, rx_y, rx_z);
    NavEkf ekf; ekf.init(fix);
    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);

    auto obs = make_base_gps4(rx_x, rx_y, rx_z);
    obs.push_back(make_gps_obs(5, 45.0, 50.0, rx_x, rx_y, rx_z));
    obs.push_back(make_waas_obs(135, rx_x, rx_y, rx_z, 30.0));

    // >= 4 matched GPS SVs: prunes uncorrected PRN 5, retains PRNs 1..4 + GEO 135
    seed_waas_corrections({1, 2, 3, 4}, 2);
    PreparedEpoch prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 4 && prep.num_waas == 1 && prep.num_sats == 5);
    assert(WaasCorrections::instance().get_last_applied() == 4);
    assert(!has_prn(prep, 5) && has_prn(prep, 1) && has_prn(prep, 4) && has_prn(prep, 135));

    // < 4 matched GPS SVs: falls back cleanly without dropping the 5-GPS fleet
    seed_waas_corrections({1, 2, 3}, 2);
    prep = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && prep.num_waas == 1 && prep.num_sats == 6);
    assert(WaasCorrections::instance().get_last_applied() == 0 && has_prn(prep, 5));
}

void test_prefit_step_detector(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix = make_prior_fix(rx_x, rx_y, rx_z);
    NavEkf ekf; ekf.init(fix);
    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
    WaasCorrections::instance().reset();

    // 5 GPS SVs, single +45 m fault on PRN 5 -> rejected when PDOP < 6.0, immune when PDOP >= 6.0
    auto obs5 = make_base_gps4(rx_x, rx_y, rx_z);
    obs5.push_back(make_gps_obs(5, 45.0, 50.0, rx_x, rx_y, rx_z, 45.0, +45.0));
    PreparedEpoch prep = ObsPreprocessor::prepare(obs5, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 4 && !has_prn(prep, 5));

    fix.pdop = 6.0;
    prep = ObsPreprocessor::prepare(obs5, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && has_prn(prep, 5));

    fix.pdop = 8.5;
    prep = ObsPreprocessor::prepare(obs5, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 5 && has_prn(prep, 5));
    fix.pdop = 2.0;

    // 4 GPS SVs + 1 GEO (total 5 enters detector), +45 m fault on PRN 4 -> 4-GPS min protected
    auto obs4 = make_base_gps4(rx_x, rx_y, rx_z);
    obs4[3] = make_gps_obs(4, 270.0, 35.0, rx_x, rx_y, rx_z, 45.0, +45.0);
    obs4.push_back(make_waas_obs(135, rx_x, rx_y, rx_z, 30.0));
    prep = ObsPreprocessor::prepare(obs4, fix, ekf, T_RX - 0.200, 0.0);
    assert(prep.valid && prep.clean_gps_sats == 4 && has_prn(prep, 4));
}

void test_appendix_j_weighting(double rx_x, double rx_y, double rx_z) {
    PvtSolution fix = make_prior_fix(rx_x, rx_y, rx_z);
    NavEkf ekf; ekf.init(fix);
    ObsPreprocessor::set_waas_mode(WaasMode::BETA1);
    WaasCorrections::instance().reset();

    std::vector<SatObservation> obs = {
        make_gps_obs(1,   0.0, 10.0, rx_x, rx_y, rx_z, 45.0, 0.0, 0.0, 60000U),
        make_gps_obs(2,  90.0, 30.0, rx_x, rx_y, rx_z, 45.0, 0.0, 0.0, 60000U),
        make_gps_obs(3, 180.0, 60.0, rx_x, rx_y, rx_z, 45.0, 0.0, 0.0, 60000U),
        make_gps_obs(4, 270.0, 80.0, rx_x, rx_y, rx_z, 45.0, 0.0, 0.0, 60000U),
        make_gps_obs(5, 270.0, 80.0, rx_x, rx_y, rx_z, 35.0, 0.0, 0.0, 60000U),
        make_gps_obs(6, 270.0, 80.0, rx_x, rx_y, rx_z, 45.0, 0.0, 0.0,  3000U),
    };
    PreparedEpoch base = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(base.valid && base.clean_gps_sats == 6);

    double s10 = sigma_for_prn(base, 1), s30 = sigma_for_prn(base, 2);
    double s60 = sigma_for_prn(base, 3), s80 = sigma_for_prn(base, 4);
    assert(s10 > s30 && s30 > s60 && s60 > s80 && s80 > 0.0);
    assert(s80 > 2.0 && s80 < 4.0 && s10 > 4.5 && s10 < 9.5);
    assert(sigma_for_prn(base, 5) > s80 && sigma_for_prn(base, 6) > s80);
    for (size_t i = 0; i < base.clean_obs.size(); ++i)
        assert(std::fabs(base.w_sat[i] - 1.0 / std::max(0.5, base.sigma_sat[i] * base.sigma_sat[i])) < 1e-12);

    seed_waas_corrections({1, 2, 3, 4, 5}, 2);
    PreparedEpoch corr = ObsPreprocessor::prepare(obs, fix, ekf, T_RX - 0.200, 0.0);
    assert(corr.valid && corr.clean_gps_sats == 5);
    double s80_udre = sigma_for_prn(corr, 4);
    assert(s80_udre > 0.0 && (s80_udre * s80_udre) < (s80 * s80));
}

} // namespace

int main() {
    ConstellationManager::getInstance().commitIono(IonoParams{});
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    EphemerisMath::lla_to_ecef(RX_LAT, RX_LON, RX_ALT, rx_x, rx_y, rx_z);

    test_gating_and_elevation_mask(rx_x, rx_y, rx_z);
    test_waas_beta1_retention_and_fallback(rx_x, rx_y, rx_z);
    test_prefit_step_detector(rx_x, rx_y, rx_z);
    test_appendix_j_weighting(rx_x, rx_y, rx_z);

    std::printf("[PASS] test_obs_preprocessor\n");
    return 0;
}
