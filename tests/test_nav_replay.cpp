#include "EepromStorage.hpp"
#include "EphemerisMath.hpp"
#include "NavReplay.hpp"
#include "NavReplayFixture.hpp"
#include "l1if_proto.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <unistd.h>
#include <vector>

// Host unit test stub: NavDecoder/NavAlmanac link EepromStorage::queue_subframe
EepromStorage::EepromStorage() : running_(false) {}
EepromStorage::~EepromStorage() = default;
EepromStorage& EepromStorage::getInstance() {
    static EepromStorage s;
    return s;
}
void EepromStorage::queue_subframe(int, int, int, const uint32_t[10]) {}

namespace {

double vec3_dist(double ax, double ay, double az, double bx, double by, double bz) {
    const double dx = ax - bx, dy = ay - by, dz = az - bz;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void run_error_cases(const std::string& tmp_path, const std::vector<uint8_t>& valid_buf) {
    NavReplaySession session;
    NavReplayStats st{};

    // 1. Missing file
    assert(session.replay_file(tmp_path + ".does_not_exist", &st) != 0);

    // 2. Payload 1-bit CRC-32Q corruption
    auto bad_crc = valid_buf;
    bad_crc[sizeof(RFE_Header_t)] ^= 0x01U;
    NavReplayFixture::write_bytes(tmp_path, bad_crc);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);

    // 3. Header 1-bit CRC-32Q corruption
    auto bad_hdr_crc = valid_buf;
    bad_hdr_crc[5] ^= 0x80U;
    NavReplayFixture::write_bytes(tmp_path, bad_hdr_crc);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);

    // 4. Unknown packet type (with valid CRC so framing check catches it)
    std::vector<uint8_t> bad_type;
    uint32_t seq = 1;
    uint32_t dummy = 0x12345678U;
    NavReplayFixture::append_bin_record(bad_type, 0xEEU, 1U, 0U, seq, &dummy, static_cast<uint16_t>(sizeof(dummy)));
    NavReplayFixture::write_bytes(tmp_path, bad_type);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);

    // 5. Mismatched payload_len for known packet type
    std::vector<uint8_t> bad_len;
    NavReplayFixture::append_bin_record(bad_len, PKT_TYPE_SYNC_OBS, 1U, 0U, seq, &dummy, static_cast<uint16_t>(sizeof(dummy)));
    NavReplayFixture::write_bytes(tmp_path, bad_len);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);

    // 6. Truncated header and truncated payload/CRC
    auto trunc_hdr = valid_buf;
    trunc_hdr.resize(12U);
    NavReplayFixture::write_bytes(tmp_path, trunc_hdr);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);

    auto trunc_body = valid_buf;
    trunc_body.resize(valid_buf.size() - 10U);
    NavReplayFixture::write_bytes(tmp_path, trunc_body);
    session.reset();
    assert(session.replay_file(tmp_path, &st) != 0);
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc >= 2) {
        NavReplaySession session;
        NavReplayStats stats{};
        const int rc = session.replay_file(argv[1], &stats);
        if (rc != 0) {
            std::fprintf(stderr, "[-] Replay failed (%d): %s\n", rc, stats.error_msg.c_str());
            return rc;
        }
        std::printf("[PASS] test_nav_replay CLI (%s: records=%llu raw_nav=%llu sync_obs=%llu fixes=%llu/%llu)\n",
                    argv[1],
                    static_cast<unsigned long long>(stats.records_total),
                    static_cast<unsigned long long>(stats.raw_nav_pkts),
                    static_cast<unsigned long long>(stats.sync_obs_pkts),
                    static_cast<unsigned long long>(stats.pvt_fixes),
                    static_cast<unsigned long long>(stats.pvt_epochs));
        return 0;
    }

    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    EphemerisMath::lla_to_ecef(NavReplayFixture::RX_LAT, NavReplayFixture::RX_LON,
                               NavReplayFixture::RX_ALT, rx_x, rx_y, rx_z);

    const std::string tmp_path = "/tmp/l1if_test_nav_replay_" + std::to_string(getpid()) + ".bin";
    const std::vector<uint8_t> fixture = NavReplayFixture::build_synthetic_fixture(rx_x, rx_y, rx_z);
    NavReplayFixture::write_bytes(tmp_path, fixture);

    NavReplaySession s1, s2;
    NavReplayStats st1{}, st2{};
    assert(s1.replay_file(tmp_path, &st1) == 0);
    assert(st1.records_total == 48U);
    assert(st1.status_pkts == 1U && st1.other_pkts == 1U);
    assert(st1.raw_nav_pkts == 36U && st1.sync_obs_pkts == 10U);
    assert(st1.pvt_epochs == 10U && st1.pvt_fixes == 10U);
    assert(st1.last_pvt.valid && st1.last_pvt.vel_valid && !st1.last_pvt.provisional);
    assert(st1.last_pvt.num_sats == 6 && st1.last_gps_week == 401U);
    const double err_m = vec3_dist(st1.last_pvt.x_ecef, st1.last_pvt.y_ecef, st1.last_pvt.z_ecef, rx_x, rx_y, rx_z);
    assert(err_m < 5.0);
    assert(std::fabs(st1.last_pvt.lat_deg - NavReplayFixture::RX_LAT) < 1e-4);
    assert(std::fabs(st1.last_pvt.lon_deg - NavReplayFixture::RX_LON) < 1e-4);

    // Determinism: second replay produces bit-for-bit identical PVT output
    assert(s2.replay_file(tmp_path, &st2) == 0);
    assert(st2.records_total == st1.records_total && st2.pvt_fixes == st1.pvt_fixes);
    assert(st2.last_pvt.x_ecef == st1.last_pvt.x_ecef);
    assert(st2.last_pvt.y_ecef == st1.last_pvt.y_ecef);
    assert(st2.last_pvt.z_ecef == st1.last_pvt.z_ecef);
    assert(st2.last_pvt.clock_bias_m == st1.last_pvt.clock_bias_m);
    assert(st2.last_pvt.rx_tow_sec == st1.last_pvt.rx_tow_sec);

    run_error_cases(tmp_path, fixture);
    std::remove(tmp_path.c_str());

    std::printf("[PASS] test_nav_replay (48 recs, 10/10 fixes, err=%.3f m, deterministic + CRC/framing errors verified)\n",
                err_m);
    return 0;
}
