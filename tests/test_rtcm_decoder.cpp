#include "RtcmDecoder.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <vector>

namespace {

class BitWriter {
public:
    void put_u(uint64_t val, int nbits) {
        for (int i = nbits - 1; i >= 0; --i) {
            if ((bit_len_ & 7U) == 0U) bytes_.push_back(0U);
            if ((val >> i) & 1ULL) {
                bytes_[bit_len_ >> 3] |= static_cast<uint8_t>(1U << (7U - (bit_len_ & 7U)));
            }
            ++bit_len_;
        }
    }
    void put_s(int64_t val, int nbits) { put_u(static_cast<uint64_t>(val), nbits); }
    const std::vector<uint8_t>& payload() const { return bytes_; }

private:
    std::vector<uint8_t> bytes_;
    size_t bit_len_ = 0;
};

std::vector<uint8_t> wrap_rtcm_frame(const std::vector<uint8_t>& payload) {
    const size_t len = payload.size();
    assert(len <= RtcmDecoder::MAX_PAYLOAD_LEN);
    std::vector<uint8_t> f;
    f.reserve(6 + len);
    f.push_back(RtcmDecoder::PREAMBLE);
    f.push_back(static_cast<uint8_t>((len >> 8) & 0x03U));
    f.push_back(static_cast<uint8_t>(len & 0xFFU));
    f.insert(f.end(), payload.begin(), payload.end());
    const uint32_t crc = RtcmDecoder::crc24q(f.data(), f.size());
    f.push_back(static_cast<uint8_t>((crc >> 16) & 0xFFU));
    f.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFU));
    f.push_back(static_cast<uint8_t>(crc & 0xFFU));
    return f;
}

std::vector<uint8_t> build_arp_frame(uint16_t mt, uint16_t stid,
                                     double x_m, double y_m, double z_m, double ant_h_m) {
    BitWriter bw;
    bw.put_u(mt, 12); bw.put_u(stid, 12); bw.put_u(0, 6);
    bw.put_u(1, 1); bw.put_u(0, 1); bw.put_u(1, 1); bw.put_u(1, 1);
    bw.put_s(static_cast<int64_t>(std::llround(x_m * 1e4)), 38);
    bw.put_u(1, 1); bw.put_u(0, 1);
    bw.put_s(static_cast<int64_t>(std::llround(y_m * 1e4)), 38);
    bw.put_u(2, 2);
    bw.put_s(static_cast<int64_t>(std::llround(z_m * 1e4)), 38);
    if (mt == 1006) bw.put_u(static_cast<uint64_t>(std::llround(ant_h_m * 1e4)), 16);
    return wrap_rtcm_frame(bw.payload());
}

void write_msm_hdr(BitWriter& bw, uint16_t mt, uint16_t stid, uint32_t tow_ms,
                   bool mmb, uint8_t iods, uint64_t sat_mask, uint32_t sig_mask,
                   uint64_t cell_mask, int cell_bits) {
    bw.put_u(mt, 12); bw.put_u(stid, 12); bw.put_u(tow_ms, 30);
    bw.put_u(mmb ? 1U : 0U, 1); bw.put_u(iods, 3); bw.put_u(0, 7);
    bw.put_u(1, 2); bw.put_u(2, 2); bw.put_u(1, 1); bw.put_u(4, 3);
    bw.put_u(sat_mask, 64); bw.put_u(sig_mask, 32); bw.put_u(cell_mask, cell_bits);
}

void ecef_to_wgs84_lla(double x, double y, double z,
                       double& lat_deg, double& lon_deg, double& alt_m) {
    constexpr double A = 6378137.0, F = 1.0 / 298.257223563, E2 = F * (2.0 - F);
    constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
    const double p = std::hypot(x, y);
    double lon = std::atan2(y, x), lat = std::atan2(z, p * (1.0 - E2)), alt = 0.0;
    for (int i = 0; i < 10; ++i) {
        double s = std::sin(lat), n = A / std::sqrt(1.0 - E2 * s * s);
        alt = p / std::cos(lat) - n;
        lat = std::atan2(z, p * (1.0 - E2 * n / (n + alt)));
    }
    lat_deg = lat * RAD2DEG; lon_deg = lon * RAD2DEG; alt_m = alt;
}

void test_crc_and_resync() {
    auto valid = build_arp_frame(1005, 77, -1280225.6640, -4716732.0860, 4086733.7230, 0.0);
    auto bad = valid;
    bad[5] ^= 0x01U;

    RtcmDecoder dec;
    assert(dec.feed_bytes(bad.data(), bad.size()) == 0U);
    assert(dec.stats().frames_ok == 0U && dec.stats().crc_fail == 1U && !dec.has_station_arp());

    // Junk + invalid reserved bits + false 0xD3 header overlapping real frame
    std::vector<uint8_t> stream = {
        0x00, 0xFF, 0xAA, 0xD3, 0xFC, 0x05, 0x11, 0x22, 0xD3, 0x00, 0x10, 0x99, 0x88
    };
    stream.insert(stream.end(), valid.begin(), valid.end());
    stream.push_back(0xDE); stream.push_back(0xAD);

    dec.reset();
    size_t got = 0;
    for (uint8_t b : stream) {
        if (dec.feed_byte(b) == 1005U) ++got;
    }
    assert(got == 1U && dec.stats().frames_ok == 1U && dec.stats().mt1005_count == 1U);
    assert(dec.stats().crc_fail >= 1U && dec.has_station_arp());
    assert(dec.last_station_arp().station_id == 77U);
    assert(std::fabs(dec.last_station_arp().ecef_x_m - (-1280225.6640)) < 1e-6);
}

void test_mt1005_and_mt1006() {
    RtcmDecoder dec;
    int hits = 0;
    dec.set_arp_callback([&](const RtcmStationArp& a) { ++hits; assert(a.valid); });

    auto f1005 = build_arp_frame(1005, 42, -1280100.1234, -4716500.5678, 4086900.9012, 0.0);
    assert(dec.feed_bytes(f1005.data(), f1005.size()) == 1U);
    const auto& a5 = dec.last_station_arp();
    assert(a5.msg_type == 1005U && a5.station_id == 42U && a5.quarter_cyc_ind == 2U);
    assert(a5.gps_ind && !a5.glo_ind && a5.gal_ind && a5.ref_station_ind && a5.single_osc_ind);
    assert(!a5.has_ant_height && a5.ant_height_m == 0.0);
    assert(std::fabs(a5.ecef_x_m - (-1280100.1234)) < 1e-6);
    assert(std::fabs(a5.ecef_y_m - (-4716500.5678)) < 1e-6);
    assert(std::fabs(a5.ecef_z_m - ( 4086900.9012)) < 1e-6);

    auto f1006 = build_arp_frame(1006, 1234, -1280225.6640, -4716732.0860, 4086733.7230, 1.8250);
    assert(dec.feed_bytes(f1006.data(), f1006.size()) == 1U);
    const auto& a6 = dec.last_station_arp();
    assert(a6.msg_type == 1006U && a6.station_id == 1234U && a6.has_ant_height);
    assert(std::fabs(a6.ant_height_m - 1.8250) < 1e-6);
    assert(std::fabs(a6.ecef_x_m - (-1280225.6640)) < 1e-6 && hits == 2);
}

void test_mt1074_msm4() {
    // 4 GPS SVs (PRN 5, 12, 19, 27) x 2 signals (sig 2 = L1 C/A, sig 16 = L2C), all 8 cells active
    BitWriter bw;
    uint64_t sat_m = (1ULL << (64 - 5)) | (1ULL << (64 - 12)) | (1ULL << (64 - 19)) | (1ULL << (64 - 27));
    uint32_t sig_m = (1U << (32 - 2)) | (1U << (32 - 16));
    write_msm_hdr(bw, 1074, 101, 123456000U, true, 3, sat_m, sig_m, 0xFFU, 8);

    // DF397 (PRN 27 invalid=255), DF398
    bw.put_u(72, 8); bw.put_u(75, 8); bw.put_u(78, 8); bw.put_u(255, 8);
    bw.put_u(512, 10); bw.put_u(256, 10); bw.put_u(128, 10); bw.put_u(0, 10);

    // 8 cells: PRN 5 valid, PRN 12 invalid PR, PRN 19 invalid CP, PRN 27 invalid rough range
    const int32_t pr_f[8] = {  1234, 100, -16384, 100,    250, 100, 50, 50 };
    const int32_t cp_f[8] = { -56789, 200,   300, 200, -2097152, 200, 50, 50 };
    const uint8_t lk[8]   = { 9, 8, 7, 6, 5, 4, 3, 2 };
    const uint8_t hc[8]   = { 1, 0, 0, 0, 0, 0, 0, 0 };
    const uint8_t cnr[8]  = { 44, 40, 42, 39, 41, 38, 35, 34 };
    for (int i = 0; i < 8; ++i) bw.put_s(pr_f[i], 15);
    for (int i = 0; i < 8; ++i) bw.put_s(cp_f[i], 22);
    for (int i = 0; i < 8; ++i) bw.put_u(lk[i], 4);
    for (int i = 0; i < 8; ++i) bw.put_u(hc[i], 1);
    for (int i = 0; i < 8; ++i) bw.put_u(cnr[i], 6);

    auto frame = wrap_rtcm_frame(bw.payload());
    RtcmDecoder dec;
    assert(dec.feed_bytes(frame.data(), frame.size()) == 1U && dec.has_gps_epoch());
    const auto& ep = dec.last_gps_epoch();
    assert(ep.msg_type == 1074U && ep.station_id == 101U && std::fabs(ep.tow_sec - 123456.0) < 1e-9);
    assert(ep.multiple_msg && ep.iods == 3U && ep.div_free_smooth && ep.smooth_interval == 4U);
    assert(ep.obs.size() == 1U && dec.stats().skipped_cells == 3U);

    const double rough_m = (72.0 + 512.0 / 1024.0) * RtcmDecoder::RANGE_MS_M;
    const double exp_pr  = rough_m + 1234.0 * (RtcmDecoder::RANGE_MS_M / 16777216.0);
    const double exp_cp  = (rough_m - 56789.0 * (RtcmDecoder::RANGE_MS_M / 536870912.0)) /
                           RtcmDecoder::L1_WAVELENGTH_M;
    const auto& o = ep.obs[0];
    assert(o.prn == 5U && o.signal_id == 2U && !o.has_doppler);
    assert(std::fabs(o.pseudorange_m - exp_pr) < 1e-6);
    assert(std::fabs(o.carrier_phase_cycles - exp_cp) < 1e-6);
    assert(o.lock_time_ind == 9U && o.half_cycle_ambig && std::fabs(o.cn0_dbhz - 44.0f) < 1e-5f);
}

void test_mt1077_msm7() {
    // 3 GPS SVs (PRN 3, 17, 31) x 2 signals (sig 2 = L1 C/A, sig 23 = L5), all 6 cells active
    BitWriter bw;
    uint64_t sat_m = (1ULL << (64 - 3)) | (1ULL << (64 - 17)) | (1ULL << (64 - 31));
    uint32_t sig_m = (1U << (32 - 2)) | (1U << (32 - 23));
    write_msm_hdr(bw, 1077, 202, 339230000U, false, 0, sat_m, sig_m, 0x3FU, 6);

    bw.put_u(76, 8); bw.put_u(68, 8); bw.put_u(80, 8);
    bw.put_u(0, 4);  bw.put_u(0, 4);  bw.put_u(0, 4);
    bw.put_u(100, 10); bw.put_u(200, 10); bw.put_u(300, 10);
    bw.put_s(305, 14); bw.put_s(-8192, 14); bw.put_s(-400, 14); // PRN 17 invalid rough rate

    const int32_t  pr_f[6] = {  50000, 10, -12000, 10,     1000, 10 };
    const int32_t  cp_f[6] = { -80000, 20,  24000, 20, -8388608, 20 }; // PRN 31 L1 invalid CP
    const uint16_t lk[6]   = { 611, 500, 617, 500, 400, 300 };
    const uint8_t  hc[6]   = { 0, 0, 1, 0, 0, 0 };
    const uint16_t cnr[6]  = { 722, 640, 805, 640, 600, 600 };
    const int32_t  rr_f[6] = { 2617, 0, 500, 0, 100, 0 };
    for (int i = 0; i < 6; ++i) bw.put_s(pr_f[i], 20);
    for (int i = 0; i < 6; ++i) bw.put_s(cp_f[i], 24);
    for (int i = 0; i < 6; ++i) bw.put_u(lk[i], 10);
    for (int i = 0; i < 6; ++i) bw.put_u(hc[i], 1);
    for (int i = 0; i < 6; ++i) bw.put_u(cnr[i], 10);
    for (int i = 0; i < 6; ++i) bw.put_s(rr_f[i], 15);

    auto frame = wrap_rtcm_frame(bw.payload());
    RtcmDecoder dec;
    assert(dec.feed_bytes(frame.data(), frame.size()) == 1U);
    const auto& ep = dec.last_gps_epoch();
    assert(ep.msg_type == 1077U && !ep.multiple_msg && ep.obs.size() == 2U);
    assert(dec.stats().skipped_cells == 1U);

    const double r3_m   = (76.0 + 100.0 / 1024.0) * RtcmDecoder::RANGE_MS_M;
    const double exp_pr = r3_m + 50000.0 * (RtcmDecoder::RANGE_MS_M / 536870912.0);
    const double exp_cp = (r3_m - 80000.0 * (RtcmDecoder::RANGE_MS_M / 2147483648.0)) /
                          RtcmDecoder::L1_WAVELENGTH_M;
    const double exp_rr = 305.2617;
    const double exp_dp = -exp_rr / RtcmDecoder::L1_WAVELENGTH_M;
    assert(ep.obs[0].prn == 3U && ep.obs[0].has_doppler);
    assert(std::fabs(ep.obs[0].pseudorange_m - exp_pr) < 1e-6);
    assert(std::fabs(ep.obs[0].carrier_phase_cycles - exp_cp) < 1e-6);
    assert(std::fabs(ep.obs[0].phase_range_rate_mps - exp_rr) < 1e-6);
    assert(std::fabs(ep.obs[0].doppler_hz - exp_dp) < 1e-4);
    assert(ep.obs[0].lock_time_ind == 611U && !ep.obs[0].half_cycle_ambig);
    assert(std::fabs(ep.obs[0].cn0_dbhz - 45.125f) < 1e-5f);
    assert(ep.obs[1].prn == 17U && !ep.obs[1].has_doppler && ep.obs[1].half_cycle_ambig);
    assert(ep.obs[1].lock_time_ind == 617U);
}

void test_live_bldr_fixture() {
    std::ifstream fp("logs/rtcm_bldr_sample.rtcm3", std::ios::binary);
    if (!fp.is_open()) {
        std::printf("[*] Optional fixture logs/rtcm_bldr_sample.rtcm3 not present; skipping\n");
        return;
    }
    RtcmDecoder dec;
    RtcmStationArp arp;
    std::vector<RtcmGpsEpoch> epochs;
    dec.set_arp_callback([&](const RtcmStationArp& a) { arp = a; });
    dec.set_epoch_callback([&](const RtcmGpsEpoch& e) {
        if (e.msg_type == 1077U) epochs.push_back(e);
    });
    char ch = 0;
    while (fp.get(ch)) (void)dec.feed_byte(static_cast<uint8_t>(ch));

    assert(dec.stats().crc_fail == 0U && dec.stats().mt1006_count >= 1U);
    assert(arp.valid && arp.msg_type == 1006U && arp.has_ant_height);
    assert(epochs.size() >= 30U && dec.stats().mt1077_count >= 30U);

    double lat_deg = 0.0, lon_deg = 0.0, alt_m = 0.0;
    ecef_to_wgs84_lla(arp.ecef_x_m, arp.ecef_y_m, arp.ecef_z_m, lat_deg, lon_deg, alt_m);
    assert(lat_deg > 39.9 && lat_deg < 40.3);
    assert(lon_deg > -105.5 && lon_deg < -104.9);
    assert(alt_m > 1300.0 && alt_m < 2000.0);

    for (const auto& ep : epochs) {
        assert(ep.obs.size() >= 5U);
        for (const auto& o : ep.obs) {
            assert(o.prn >= 1U && o.prn <= 32U && o.signal_id == RtcmDecoder::GPS_SIG_L1_CA);
            assert(o.pseudorange_m > 15e6 && o.pseudorange_m < 30e6);
            assert(o.carrier_phase_cycles > 7e7 && o.carrier_phase_cycles < 1.6e8);
            assert(o.has_doppler && std::fabs(o.doppler_hz) < 6000.0 && o.cn0_dbhz > 20.0f);
        }
    }

    std::printf("  [bldr fixture] MT 1006 stid=%u ECEF=(%.4f, %.4f, %.4f) m ant_h=%.4f m "
                "-> LLA=(%.6f deg, %.6f deg, %.3f m)\n",
                arp.station_id, arp.ecef_x_m, arp.ecef_y_m, arp.ecef_z_m, arp.ant_height_m,
                lat_deg, lon_deg, alt_m);
    const auto& ep0 = epochs[0];
    std::printf("  [bldr fixture] %zu MT 1077 epochs | first TOW=%.3f s mmb=%d SVs=%zu:\n",
                epochs.size(), ep0.tow_sec, ep0.multiple_msg ? 1 : 0, ep0.obs.size());
    for (const auto& o : ep0.obs) {
        std::printf("    PRN %2u: PR=%12.3f m  CP=%13.3f cyc  Dop=%+9.3f Hz  lock=%4u  hc=%d  C/N0=%5.2f\n",
                    o.prn, o.pseudorange_m, o.carrier_phase_cycles, o.doppler_hz,
                    o.lock_time_ind, o.half_cycle_ambig ? 1 : 0, o.cn0_dbhz);
    }
}

} // namespace

int main() {
    test_crc_and_resync();
    test_mt1005_and_mt1006();
    test_mt1074_msm4();
    test_mt1077_msm7();
    test_live_bldr_fixture();
    std::printf("[PASS] test_rtcm_decoder\n");
    return 0;
}
