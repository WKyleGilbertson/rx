#include "WaasBeta2Fixture.hpp"
#include "EphemerisMath.hpp"
#include "WaasCorrections.hpp"
#include "waas_store_c.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace WaasBeta2Fixture {

namespace {
constexpr double GPS_R = 26561603.0;
constexpr double GEO_R = 42164000.0;

double sagnac_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    double th = EphemerisMath::OMEGA_E_DOT *
                (std::sqrt(dx * dx + dy * dy + dz * dz) / EphemerisMath::C_MPS);
    double xr = sx * std::cos(th) + sy * std::sin(th);
    double yr = -sx * std::sin(th) + sy * std::cos(th);
    return std::sqrt((xr - rx) * (xr - rx) + (yr - ry) * (yr - ry) + (sz - rz) * (sz - rz));
}

void send_mt18_conus(int geo, double t) {
    uint8_t f1[250]; init_frame(f1, 18);
    set_bits(f1, 14, 4, 2U); set_bits(f1, 18, 4, 1U); set_bits(f1, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f1[24 + 145 + k] = 1; f1[24 + 170 + k] = 1; f1[24 + 195 + k] = 1; }
    ingest_both(geo, 18, f1, 0, t);

    uint8_t f2[250]; init_frame(f2, 18);
    set_bits(f2, 14, 4, 2U); set_bits(f2, 18, 4, 2U); set_bits(f2, 22, 2, 1U);
    for (int k = 0; k < 5; ++k) { f2[24 + 19 + k] = 1; f2[24 + 44 + k] = 1; f2[24 + 69 + k] = 1; }
    ingest_both(geo, 18, f2, 0, t);
}
} // namespace

void set_bits(uint8_t* f, int s, int n, uint32_t v) {
    for (int i = 0; i < n; ++i) f[s + i] = static_cast<uint8_t>((v >> (n - 1 - i)) & 1U);
}

void set_signed(uint8_t* f, int s, int n, int32_t v) {
    set_bits(f, s, n, static_cast<uint32_t>(v) & ((n >= 32) ? 0xFFFFFFFFU : ((1U << n) - 1U)));
}

void init_frame(uint8_t* f, uint8_t mt) {
    std::memset(f, 0, 250);
    set_bits(f, 0, 8, 0x53U);
    set_bits(f, 8, 6, mt);
}

void ingest_both(int geo, uint8_t mt, const uint8_t* f, uint8_t inv, double t) {
    WaasCorrections::instance().ingest_message(geo, mt, f, inv, t);
    l1if_c_waas_store_ingest(geo, mt, f, inv, t);
}

void send_mt1(int geo, const std::vector<int>& prns, uint8_t iodp, double t) {
    uint8_t f[250]; init_frame(f, 1);
    for (int p : prns) f[14 + (p - 1)] = 1;
    set_bits(f, 224, 2, iodp);
    ingest_both(geo, 1, f, 0, t);
}

void send_mt2(int geo, size_t n_slots, uint8_t iodf, uint8_t iodp, uint8_t udrei, double t) {
    uint8_t f[250]; init_frame(f, 2);
    set_bits(f, 14, 2, iodf); set_bits(f, 16, 2, iodp);
    for (size_t k = 0; k < n_slots; ++k) {
        set_signed(f, 18 + static_cast<int>(k) * 12, 12, 0);
        set_bits(f, 174 + static_cast<int>(k) * 4, 4, udrei);
    }
    ingest_both(geo, 2, f, 0, t);
}

void send_mt7(int geo, uint8_t t_lat, uint8_t iodp, const std::vector<uint8_t>& ais, double t) {
    uint8_t f[250]; init_frame(f, 7);
    set_bits(f, 14, 4, t_lat); set_bits(f, 18, 2, iodp);
    for (size_t k = 0; k < ais.size(); ++k) set_bits(f, 22 + static_cast<int>(k) * 4, 4, ais[k]);
    ingest_both(geo, 7, f, 0, t);
}

void send_mt10(int geo, double t, uint8_t inv) {
    uint8_t f[250]; init_frame(f, 10);
    set_bits(f, 14, 10, 50U);  set_bits(f, 24, 10, 10U);  set_bits(f, 34, 10, 20U);
    set_bits(f, 44, 9, 120U);  set_bits(f, 53, 10, 25U);  set_bits(f, 63, 9, 60U);
    set_bits(f, 107, 10, 50U); set_bits(f, 117, 9, 300U); set_bits(f, 126, 10, 40U);
    set_bits(f, 136, 1, 1U);   set_bits(f, 137, 1, 0U);   set_bits(f, 138, 10, 5U);
    if (inv) for (int i = 0; i < 250; ++i) f[i] ^= 1U;
    ingest_both(geo, 10, f, inv, t);
}

void send_mt25_zero(int geo, size_t n_slots, uint8_t iodp, double t) {
    for (size_t s = 0; s < n_slots; ++s) {
        uint8_t f[250]; init_frame(f, 25);
        set_bits(f, 14, 1, 0U); set_bits(f, 15, 6, static_cast<uint32_t>(s + 1));
        set_bits(f, 21, 8, 10U); set_bits(f, 117, 2, iodp);
        ingest_both(geo, 25, f, 0, t);
    }
}

void send_mt26(int geo, uint8_t givei, double t) {
    send_mt18_conus(geo, t);
    for (uint32_t band : {1U, 2U}) {
        uint8_t f[250]; init_frame(f, 26);
        set_bits(f, 14, 4, band); set_bits(f, 18, 4, 0U);
        for (int k = 0; k < 15; ++k) { set_bits(f, 22 + k * 13, 9, 24U); set_bits(f, 22 + k * 13 + 9, 4, givei); }
        set_bits(f, 217, 2, 1U);
        ingest_both(geo, 26, f, 0, t);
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
    ingest_both(geo, 28, f, 0, t);
}

void seed_beta2_prns(const std::vector<int>& prns, double t,
                     uint8_t udrei, uint8_t cov_exp, uint32_t cov_diag) {
    WaasCorrections::instance().reset(); WaasCorrections::instance().set_reference_tow(t);
    l1if_c_waas_store_reset(); l1if_c_waas_store_set_ref_tow(t);
    send_mt1(135, prns, 1, t);
    send_mt7(135, 2, 1, std::vector<uint8_t>(prns.size(), 0U), t);
    send_mt2(135, prns.size(), 1, 1, udrei, t);
    send_mt10(135, t);
    size_t gps_slots = 0U;
    for (int p : prns) if (p <= 32) gps_slots++;
    send_mt25_zero(135, gps_slots, 1, t);
    send_mt26(135, 3, t);
    for (size_t s = 1; s <= prns.size(); s += 2) {
        int s1 = (s + 1 <= prns.size()) ? static_cast<int>(s + 1) : 0;
        send_mt28_diag(135, 1, static_cast<int>(s), s1, cov_exp, cov_diag, t);
    }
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

SatObservation make_geo_obs(int prn, double t_rx, double rx_x, double rx_y, double rx_z) {
    double lon = -107.0 * M_PI / 180.0;
    double gx = GEO_R * std::cos(lon), gy = GEO_R * std::sin(lon), gz = 0.0;
    double tod = std::fmod(t_rx - 0.125 - 30.0, 86400.0);
    if (tod < 0.0) tod += 86400.0;
    WaasEphemeris we{};
    we.isValid = true; we.toa = static_cast<uint32_t>(std::round(tod));
    we.ura = 2; we.x = gx; we.y = gy; we.z = gz;
    double rho = sagnac_range(gx, gy, gz, rx_x, rx_y, rx_z);
    double atm = EphemerisMath::compute_atmos_delay_m(gx, gy, gz, rx_x, rx_y, rx_z, t_rx - 0.125);
    double tx = t_rx - (rho + atm) / EphemerisMath::C_MPS;
    SatObservation so{};
    so.prn = prn; so.tx_time_sec = tx;
    so.sub_ms = std::ceil(tx * 1000.0) - (tx * 1000.0);
    so.cn0_dbhz = 42.0; so.lock_time_ms = 60000U;
    so.adr_valid = true; so.is_sbas = true; so.waas_eph = we;
    return so;
}

l1if_c_prep_epoch_t run_c_waas_weights(const std::vector<SatObservation>& obs,
                                       double rx_x, double rx_y, double rx_z, uint8_t wmode) {
    l1if_c_prep_epoch_t p{};
    p.xu = rx_x; p.yu = rx_y; p.zu = rx_z; p.t_rx_nom = T0; p.n = obs.size();
    for (size_t i = 0; i < obs.size(); ++i) {
        p.clean_obs[i].prn = obs[i].prn; p.clean_obs[i].is_sbas = obs[i].is_sbas;
        p.clean_obs[i].tx_time_sec = obs[i].tx_time_sec; p.clean_obs[i].cn0_dbhz = obs[i].cn0_dbhz;
        p.clean_obs[i].lock_time_ms = obs[i].lock_time_ms; p.clean_obs[i].adr_valid = obs[i].adr_valid;
        if (obs[i].is_sbas) {
            p.clean_obs[i].waas_eph.is_valid = obs[i].waas_eph.isValid;
            p.clean_obs[i].waas_eph.toa = obs[i].waas_eph.toa;
            p.clean_obs[i].waas_eph.ura = obs[i].waas_eph.ura;
            p.sv_x[i] = obs[i].waas_eph.x; p.sv_y[i] = obs[i].waas_eph.y; p.sv_z[i] = obs[i].waas_eph.z;
        } else {
            double clk = 0.0;
            EphemerisMath::compute_sat_pos_clock(obs[i].eph, obs[i].tx_time_sec,
                                                 p.sv_x[i], p.sv_y[i], p.sv_z[i], clk);
        }
        p.pr_m[i] = (T0 - obs[i].tx_time_sec) * L1IF_C_MPS;
    }
    l1if_c_obs_set_waas_mode(wmode);
    l1if_c_obs_apply_waas_and_weights(&p, RX_LAT, RX_LON);
    return p;
}

} // namespace WaasBeta2Fixture
