#include "NavReplayFixture.hpp"
#include "EphemerisMath.hpp"
#include "NavDecoder.h"
#include "NavTypes.hpp"
#include "PvtSolver.hpp"
#include "l1if_proto.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>

namespace NavReplayFixture {
namespace {

constexpr double GPS_R     = 26561603.0;
constexpr double GPS_PI    = 3.1415926535898;
constexpr double L1_LAMBDA = PvtSolver::C_MPS / 1575420000.0;

double sagnac_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    const double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    const double th = EphemerisMath::OMEGA_E_DOT *
                      (std::sqrt(dx * dx + dy * dy + dz * dz) / EphemerisMath::C_MPS);
    const double xr = sx * std::cos(th) + sy * std::sin(th);
    const double yr = -sx * std::sin(th) + sy * std::cos(th);
    return std::sqrt((xr - rx) * (xr - rx) + (yr - ry) * (yr - ry) + (sz - rz) * (sz - rz));
}

double wrap_pi(double a) {
    while (a >  GPS_PI) a -= 2.0 * GPS_PI;
    while (a < -GPS_PI) a += 2.0 * GPS_PI;
    return a;
}

l1if_raw_nav_frame_t pack_gps_sf(uint8_t prn, double rx_tow, const std::array<uint32_t, 10>& w) {
    l1if_raw_nav_frame_t f{};
    f.prn = prn;
    f.frame_len = 30U;
    f.rx_tow_sec = rx_tow;
    for (int i = 0; i < 10; ++i) {
        f.data[i * 3 + 0] = static_cast<uint8_t>((w[i] >> 16) & 0xFFU);
        f.data[i * 3 + 1] = static_cast<uint8_t>((w[i] >> 8) & 0xFFU);
        f.data[i * 3 + 2] = static_cast<uint8_t>(w[i] & 0xFFU);
    }
    return f;
}

std::array<uint32_t, 10> make_sf1(uint32_t tow_cnt, uint32_t week, uint8_t iode, uint32_t toc) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_cnt & 0x1FFFFU) << 7) | (1U << 2);
    w[2] = (week & 0x3FFU) << 14;
    w[7] = (static_cast<uint32_t>(iode) << 16) | ((toc / 16U) & 0xFFFFU);
    return w;
}

std::array<uint32_t, 10> make_sf2(uint32_t tow_cnt, uint8_t iode, uint32_t toe, double sqrta, double m0_rad) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_cnt & 0x1FFFFU) << 7) | (2U << 2);
    w[2] = (static_cast<uint32_t>(iode) << 16);
    const uint32_t m0_u = static_cast<uint32_t>(static_cast<int32_t>(std::llround((m0_rad / GPS_PI) * std::pow(2.0, 31))));
    w[3] = (m0_u >> 24) & 0xFFU;
    w[4] = m0_u & 0xFFFFFFU;
    const uint32_t sa_raw = static_cast<uint32_t>(std::llround(sqrta * std::pow(2.0, 19)));
    w[7] = (sa_raw >> 24) & 0xFFU;
    w[8] = sa_raw & 0xFFFFFFU;
    w[9] = ((toe / 16U) & 0xFFFFU) << 8;
    return w;
}

std::array<uint32_t, 10> make_sf3(uint32_t tow_cnt, uint8_t iode, double omega0_rad, double i0_rad) {
    std::array<uint32_t, 10> w{};
    w[0] = (0x8BU << 16);
    w[1] = ((tow_cnt & 0x1FFFFU) << 7) | (3U << 2);
    const uint32_t om_u = static_cast<uint32_t>(static_cast<int32_t>(std::llround((omega0_rad / GPS_PI) * std::pow(2.0, 31))));
    w[2] = (om_u >> 24) & 0xFFU;
    w[3] = om_u & 0xFFFFFFU;
    const uint32_t i0_u = static_cast<uint32_t>(static_cast<int32_t>(std::llround((i0_rad / GPS_PI) * std::pow(2.0, 31))));
    w[4] = (i0_u >> 24) & 0xFFU;
    w[5] = i0_u & 0xFFFFFFU;
    w[9] = (static_cast<uint32_t>(iode) << 16);
    return w;
}

struct SynthSv {
    int prn;
    double az_deg, el_deg;
    std::array<uint32_t, 10> sf1, sf2, sf3;
    Ephemeris decoded;
};

SynthSv build_synth_sv(int prn, double az_deg, double el_deg,
                       double rx_x, double rx_y, double rx_z, uint32_t week, uint32_t toe) {
    const double phi = RX_LAT * M_PI / 180.0, lam = RX_LON * M_PI / 180.0;
    const double az  = az_deg * M_PI / 180.0, el  = el_deg * M_PI / 180.0;
    const double e_c = std::cos(el) * std::sin(az), n_c = std::cos(el) * std::cos(az), u_c = std::sin(el);
    const double sp = std::sin(phi), cp = std::cos(phi), sl = std::sin(lam), cl = std::cos(lam);
    const double ux = -sl * e_c - sp * cl * n_c + cp * cl * u_c;
    const double uy =  cl * e_c - sp * sl * n_c + cp * sl * u_c;
    const double uz =             cp * n_c      + sp * u_c;
    const double b   = rx_x * ux + rx_y * uy + rx_z * uz;
    const double c   = (rx_x * rx_x + rx_y * rx_y + rx_z * rx_z) - GPS_R * GPS_R;
    const double rng = -b + std::sqrt(b * b - c);
    const double px = rx_x + rng * ux, py = rx_y + rng * uy, pz = rx_z + rng * uz;

    const double m0 = wrap_pi(std::asin(std::clamp(pz / GPS_R, -1.0, 1.0)));
    const double omega0 = wrap_pi(std::atan2(py, px) + EphemerisMath::OMEGA_E_DOT * static_cast<double>(toe));

    SynthSv sv{};
    sv.prn = prn; sv.az_deg = az_deg; sv.el_deg = el_deg;
    const uint32_t tow_cnt = toe / 6U;
    const uint8_t iode = static_cast<uint8_t>(10 + prn);
    sv.sf1 = make_sf1(tow_cnt, week, iode, toe);
    sv.sf2 = make_sf2(tow_cnt + 1U, iode, toe, std::sqrt(GPS_R), m0);
    sv.sf3 = make_sf3(tow_cnt + 2U, iode, omega0, GPS_PI * 0.5);

    NavDecoder dec(prn);
    dec.ingest_stored_subframe(1, sv.sf1.data());
    dec.ingest_stored_subframe(2, sv.sf2.data());
    dec.ingest_stored_subframe(3, sv.sf3.data());
    assert(dec.has_ephemeris());
    sv.decoded = dec.get_ephemeris();
    return sv;
}

} // namespace

void append_bin_record(std::vector<uint8_t>& out, uint8_t pkt_type,
                       uint32_t unix_sec, uint32_t sample_tick, uint32_t& seq,
                       const void* payload, uint16_t payload_len) {
    RFE_Header_t hdr{};
    hdr.pkt_type    = pkt_type;
    hdr.fs_rate     = 16368000U;
    hdr.unix_time   = unix_sec;
    hdr.sample_tick = sample_tick;
    hdr.seq_num     = seq++;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "L1IF-TEST-01");
    hdr.payload_len = payload_len;

    const size_t start = out.size();
    out.resize(start + sizeof(hdr) + payload_len + sizeof(uint32_t));
    std::memcpy(out.data() + start, &hdr, sizeof(hdr));
    std::memcpy(out.data() + start + sizeof(hdr), payload, payload_len);
    const uint32_t crc = l1if_crc32q(out.data() + start, sizeof(hdr) + payload_len);
    std::memcpy(out.data() + start + sizeof(hdr) + payload_len, &crc, sizeof(crc));
}

void write_bytes(const std::string& path, const std::vector<uint8_t>& data) {
    std::ofstream fp(path, std::ios::binary | std::ios::trunc);
    assert(fp.is_open());
    fp.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    assert(fp.good());
}

std::vector<uint8_t> build_synthetic_fixture(double rx_x, double rx_y, double rx_z) {
    constexpr uint32_t kWeek = 401U;
    constexpr uint32_t kToe  = 200000U;
    constexpr uint32_t kUnixBase = 1790000000U;
    const double drift_mps = (120.0 * 1e-9) * PvtSolver::C_MPS;

    const std::vector<SynthSv> svs = {
        build_synth_sv(1,   0.0, 45.0, rx_x, rx_y, rx_z, kWeek, kToe),
        build_synth_sv(2,  60.0, 55.0, rx_x, rx_y, rx_z, kWeek, kToe),
        build_synth_sv(3, 120.0, 35.0, rx_x, rx_y, rx_z, kWeek, kToe),
        build_synth_sv(4, 180.0, 65.0, rx_x, rx_y, rx_z, kWeek, kToe),
        build_synth_sv(5, 240.0, 40.0, rx_x, rx_y, rx_z, kWeek, kToe),
        build_synth_sv(6, 300.0, 50.0, rx_x, rx_y, rx_z, kWeek, kToe),
    };

    std::vector<uint8_t> buf;
    uint32_t seq = 1;

    l1if_sensor_status_t st{};
    st.epoch_counter_ms = 1000ULL;
    st.waas_mode = static_cast<uint8_t>(WaasMode::OFF);
    append_bin_record(buf, PKT_TYPE_SENSOR_STATUS, kUnixBase, 0U, seq, &st, static_cast<uint16_t>(sizeof(st)));

    l1if_debug_msg_t dbg{};
    dbg.level = L1IF_DBG_LEVEL_INFO;
    std::snprintf(dbg.text, sizeof(dbg.text), "Synthetic replay fixture");
    dbg.text_len = static_cast<uint16_t>(std::strlen(dbg.text));
    append_bin_record(buf, PKT_TYPE_DEBUG_MSG, kUnixBase, 0U, seq, &dbg, static_cast<uint16_t>(sizeof(dbg)));

    for (int pass = 0; pass < 2; ++pass) {
        for (const auto& sv : svs) {
            auto f1 = pack_gps_sf(static_cast<uint8_t>(sv.prn), static_cast<double>(kToe), sv.sf1);
            auto f2 = pack_gps_sf(static_cast<uint8_t>(sv.prn), static_cast<double>(kToe + 6U), sv.sf2);
            auto f3 = pack_gps_sf(static_cast<uint8_t>(sv.prn), static_cast<double>(kToe + 12U), sv.sf3);
            append_bin_record(buf, PKT_TYPE_RAW_NAV_FRAME, kUnixBase, 0U, seq, &f1, static_cast<uint16_t>(sizeof(f1)));
            append_bin_record(buf, PKT_TYPE_RAW_NAV_FRAME, kUnixBase, 0U, seq, &f2, static_cast<uint16_t>(sizeof(f2)));
            append_bin_record(buf, PKT_TYPE_RAW_NAV_FRAME, kUnixBase, 0U, seq, &f3, static_cast<uint16_t>(sizeof(f3)));
        }
    }

    for (int ep = 0; ep < 10; ++ep) {
        const double t_rx = static_cast<double>(kToe) + static_cast<double>(ep) * 0.200;
        l1if_sync_obs_t obs{};
        obs.gps_week = kWeek;
        obs.rx_tow_sec = t_rx;
        obs.num_svs = static_cast<uint8_t>(svs.size());

        for (size_t i = 0; i < svs.size(); ++i) {
            const Ephemeris& e = svs[i].decoded;
            double t_tx = t_rx - 0.070, sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0;
            for (int k = 0; k < 6; ++k) {
                EphemerisMath::compute_sat_pos_clock(e, t_tx, sx, sy, sz, clk);
                const double rho = sagnac_range(sx, sy, sz, rx_x, rx_y, rx_z);
                const double atm = EphemerisMath::compute_atmos_delay_m(sx, sy, sz, rx_x, rx_y, rx_z, t_tx);
                t_tx = t_rx - (rho + atm) / EphemerisMath::C_MPS + clk;
            }
            double xm = 0.0, ym = 0.0, zm = 0.0, cm = 0.0, xp = 0.0, yp = 0.0, zp = 0.0, cp = 0.0;
            EphemerisMath::compute_sat_pos_clock(e, t_tx, sx, sy, sz, clk);
            EphemerisMath::compute_sat_pos_clock(e, t_tx - 0.05, xm, ym, zm, cm);
            EphemerisMath::compute_sat_pos_clock(e, t_tx + 0.05, xp, yp, zp, cp);
            const double vx = (xp - xm) * 10.0, vy = (yp - ym) * 10.0, vz = (zp - zm) * 10.0;
            const double clk_dot_mps = ((cp - cm) * 10.0) * PvtSolver::C_MPS;
            const double dx0 = sx - rx_x, dy0 = sy - rx_y, dz0 = sz - rx_z;
            const double th = PvtSolver::OMEGA_E_DOT * (std::sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0) / PvtSolver::C_MPS);
            const double cth = std::cos(th), sth = std::sin(th);
            const double dx = (sx * cth + sy * sth) - rx_x;
            const double dy = (-sx * sth + sy * cth) - rx_y;
            const double dz = sz - rx_z;
            const double rho = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double los_v = (dx * (vx * cth + vy * sth) + dy * (-vx * sth + vy * cth) + dz * vz) / rho;

            auto& d = obs.svs[i];
            d.prn           = static_cast<uint8_t>(e.prn);
            d.flags         = L1IF_OBS_FLAG_ADR_VALID | L1IF_OBS_FLAG_USED_IN_PVT;
            d.el_deg        = static_cast<float>(svs[i].el_deg);
            d.az_deg        = static_cast<float>(svs[i].az_deg);
            d.cn0_dbhz      = 46.0f;
            d.lock_time_ms  = 60000U;
            d.pseudorange_m = PvtSolver::wrap_week_crossover(t_rx - t_tx) * PvtSolver::C_MPS;
            d.doppler_hz    = static_cast<float>(-(los_v - clk_dot_mps + drift_mps) / L1_LAMBDA);
        }
        const uint32_t u_sec = kUnixBase + static_cast<uint32_t>(ep / 5);
        const uint32_t s_tick = static_cast<uint32_t>((ep % 5) * 200U) * 16368U;
        append_bin_record(buf, PKT_TYPE_SYNC_OBS, u_sec, s_tick, seq, &obs, static_cast<uint16_t>(sizeof(obs)));
    }
    return buf;
}

} // namespace NavReplayFixture
