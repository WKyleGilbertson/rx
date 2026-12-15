#include "RtkSidecar.hpp"
#include "EphemerisMath.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

namespace {

size_t expected_bin_payload(uint8_t pt) {
    switch (pt) {
        case PKT_TYPE_NAV_PVT_BIN:   return sizeof(l1if_nav_pvt_bin_t);
        case PKT_TYPE_SENSOR_STATUS: return sizeof(l1if_sensor_status_t);
        case PKT_TYPE_SYNC_OBS:      return sizeof(l1if_sync_obs_t);
        case PKT_TYPE_UI_CHANNELS:   return sizeof(l1if_ui_channels_t);
        case PKT_TYPE_RAW_NAV_FRAME: return sizeof(l1if_raw_nav_frame_t);
        case PKT_TYPE_SKY_MAP:       return sizeof(l1if_sky_map_t);
        case PKT_TYPE_DEBUG_MSG:     return sizeof(l1if_debug_msg_t);
        case PKT_TYPE_RTK_PVT:       return sizeof(l1if_rtk_pvt_t);
        default:                     return 0;
    }
}

} // namespace

int run_rtk_replay(const std::string& nav_bin_path, const std::string& rtcm_path,
                   const std::string& log_path) {
    std::ifstream rfp(rtcm_path, std::ios::binary);
    std::ifstream nfp(nav_bin_path, std::ios::binary);
    if (!rfp.is_open() || !nfp.is_open()) {
        std::fprintf(stderr, "[-] Failed to open replay inputs (%s, %s)\n",
                     nav_bin_path.c_str(), rtcm_path.c_str());
        return 1;
    }

    RtcmDecoder rtcm;
    RtcmBaseStation base_arp{};
    std::vector<RtcmEpoch> base_epochs;
    rtcm.set_arp_callback([&](const RtcmBaseStation& a) { base_arp = a; });
    rtcm.set_epoch_callback([&](const RtcmEpoch& e) { base_epochs.push_back(e); });
    std::vector<uint8_t> rbuf((std::istreambuf_iterator<char>(rfp)), std::istreambuf_iterator<char>());
    rtcm.feed_bytes(rbuf.data(), rbuf.size());

    std::vector<uint8_t> nbuf((std::istreambuf_iterator<char>(nfp)), std::istreambuf_iterator<char>());
    FILE* log_fp = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "wb");
    uint32_t log_seq = 0;

    RtkEphemerisBank eph_bank;
    RtkSolver solver;
    size_t pos = 0, epochs_proc = 0, float_cnt = 0, fixed_cnt = 0;
    double last_base_tow = -1.0;
    std::vector<std::array<double, 3>> enu_fixed, enu_float;

    while (pos + sizeof(RFE_Header_t) + 4U <= nbuf.size()) {
        const size_t exp_len = expected_bin_payload(nbuf[pos]);
        if (exp_len > 0) {
            RFE_Header_t hdr{};
            std::memcpy(&hdr, nbuf.data() + pos, sizeof(hdr));
            const size_t total = sizeof(hdr) + hdr.payload_len + 4U;
            if (hdr.payload_len == exp_len && pos + total <= nbuf.size()) {
                uint32_t rx_crc = 0;
                std::memcpy(&rx_crc, nbuf.data() + pos + sizeof(hdr) + hdr.payload_len, 4U);
                if (rx_crc == l1if_crc32q(nbuf.data() + pos, sizeof(hdr) + hdr.payload_len)) {
                    const uint8_t* pl = nbuf.data() + pos + sizeof(hdr);
                    if (hdr.pkt_type == PKT_TYPE_RAW_NAV_FRAME) {
                        l1if_raw_nav_frame_t raw{};
                        std::memcpy(&raw, pl, sizeof(raw));
                        eph_bank.ingest_raw_nav(raw);
                    } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS && base_arp.valid && !base_epochs.empty()) {
                        l1if_sync_obs_t obs{};
                        std::memcpy(&obs, pl, sizeof(obs));
                        const RtcmEpoch* best_b = nullptr;
                        double best_dt = 0.050001; // Align 5 Hz rover to exact 1 Hz base epochs
                        for (const auto& be : base_epochs) {
                            const double dt = std::fabs(EphemerisMath::wrap_week_crossover(obs.rx_tow_sec - be.tow_sec));
                            if (dt < best_dt) { best_dt = dt; best_b = &be; }
                        }
                        if (best_b && std::fabs(best_b->tow_sec - last_base_tow) > 1e-3) {
                            const IonoParams iono = eph_bank.iono_params();
                            if (iono.isValid) solver.set_iono_params(iono);
                            const auto robs = sync_obs_to_rover_obs(obs);
                            const auto svs  = RtkSolver::compute_sat_states(obs.rx_tow_sec, eph_bank.snapshot(), base_arp, *best_b);
                            const RtkSolution sol = solver.process_epoch(obs.rx_tow_sec, robs, *best_b, base_arp, svs);
                            last_base_tow = best_b->tow_sec;
                            ++epochs_proc;
                            if (sol.valid && sol.status == RtkStatus::FIXED) {
                                ++fixed_cnt;
                                enu_fixed.push_back({sol.baseline_enu_m[0], sol.baseline_enu_m[1], sol.baseline_enu_m[2]});
                            } else if (sol.valid && sol.status == RtkStatus::FLOAT) {
                                ++float_cnt;
                                enu_float.push_back({sol.baseline_enu_m[0], sol.baseline_enu_m[1], sol.baseline_enu_m[2]});
                            }
                            if (log_fp && sol.valid) {
                                write_rtk_bin_record(log_fp, make_rtk_pvt_packet(sol, base_arp.station_id, best_b->tow_sec), log_seq);
                            }
                        }
                    }
                    pos += total;
                    continue;
                }
            }
        }
        ++pos;
    }
    if (log_fp) std::fclose(log_fp);

    const auto& pts = !enu_fixed.empty() ? enu_fixed : enu_float;
    double mean[3] = {0.0, 0.0, 0.0}, sig[3] = {0.0, 0.0, 0.0};
    if (!pts.empty()) {
        for (const auto& p : pts) for (int i = 0; i < 3; ++i) mean[i] += p[i];
        for (int i = 0; i < 3; ++i) mean[i] /= static_cast<double>(pts.size());
        for (const auto& p : pts) for (int i = 0; i < 3; ++i) sig[i] += (p[i] - mean[i]) * (p[i] - mean[i]);
        for (int i = 0; i < 3; ++i) sig[i] = std::sqrt(sig[i] / static_cast<double>(pts.size()));
    }
    std::printf("[RTK REPLAY] base_epochs=%zu eph_svs=%zu | aligned=%zu FLOAT=%zu FIXED=%zu\n",
                base_epochs.size(), eph_bank.valid_count(), epochs_proc, float_cnt, fixed_cnt);
    if (!pts.empty()) {
        std::printf("  Mean ENU (%s): (%+.3f, %+.3f, %+.3f) m | 1-sigma: (%.3f, %.3f, %.3f) m\n",
                    !enu_fixed.empty() ? "FIXED" : "FLOAT",
                    mean[0], mean[1], mean[2], sig[0], sig[1], sig[2]);
    }
    return 0;
}
