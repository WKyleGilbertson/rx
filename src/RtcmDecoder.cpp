#include "RtcmDecoder.hpp"
#include <cstring>

namespace {
constexpr uint32_t CRC24Q_POLY         = 0x1864CFBU;
constexpr uint8_t  MSM_ROUGH_RNG_INVAL = 255U;
constexpr int32_t  MSM4_PR_INVAL       = -(1 << 14);
constexpr int32_t  MSM4_CP_INVAL       = -(1 << 21);
constexpr int32_t  MSM7_PR_INVAL       = -(1 << 19);
constexpr int32_t  MSM7_CP_INVAL       = -(1 << 23);
constexpr int32_t  MSM7_RR_ROUGH_INVAL = -(1 << 13);
constexpr int32_t  MSM7_RR_FINE_INVAL  = -(1 << 14);

constexpr double SCALE_ROUGH_MOD = 1.0 / 1024.0;
constexpr double SCALE_MSM4_PR   = RtcmDecoder::RANGE_MS_M / 16777216.0;    // 2^-24 ms
constexpr double SCALE_MSM4_CP   = RtcmDecoder::RANGE_MS_M / 536870912.0;   // 2^-29 ms
constexpr double SCALE_MSM7_PR   = RtcmDecoder::RANGE_MS_M / 536870912.0;   // 2^-29 ms
constexpr double SCALE_MSM7_CP   = RtcmDecoder::RANGE_MS_M / 2147483648.0;  // 2^-31 ms
constexpr double SCALE_ARP_M     = 1e-4;
constexpr double SCALE_RR_FINE   = 1e-4;
constexpr float  SCALE_MSM7_CNR  = 0.0625f; // 2^-4 dB-Hz
} // namespace

void RtcmDecoder::reset() {
    buf_len_    = 0;
    has_arp_    = false;
    has_epoch_  = false;
    last_arp_   = RtcmStationArp{};
    last_epoch_ = RtcmGpsEpoch{};
    stats_      = RtcmDecoderStats{};
}

uint32_t RtcmDecoder::crc24q(const uint8_t* data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]) << 16;
        for (int b = 0; b < 8; ++b) {
            crc <<= 1;
            if (crc & 0x1000000U) crc ^= CRC24Q_POLY;
        }
    }
    return crc & 0xFFFFFFU;
}

uint64_t RtcmDecoder::get_bits_u64(const uint8_t* buf, size_t bit_pos, int num_bits) {
    uint64_t val = 0;
    for (int i = 0; i < num_bits; ++i) {
        size_t p = bit_pos + static_cast<size_t>(i);
        uint8_t bit = static_cast<uint8_t>((buf[p >> 3] >> (7U - (p & 7U))) & 1U);
        val = (val << 1) | bit;
    }
    return val;
}

int64_t RtcmDecoder::get_bits_s64(const uint8_t* buf, size_t bit_pos, int num_bits) {
    uint64_t u = get_bits_u64(buf, bit_pos, num_bits);
    if (num_bits <= 0 || num_bits >= 64) return static_cast<int64_t>(u);
    const uint64_t sign_bit = uint64_t{1} << (num_bits - 1);
    if (u & sign_bit) {
        u |= ~((uint64_t{1} << num_bits) - 1U);
    }
    return static_cast<int64_t>(u);
}

void RtcmDecoder::drop_front(size_t count) {
    if (count >= buf_len_) {
        buf_len_ = 0;
        return;
    }
    std::memmove(frame_buf_.data(), frame_buf_.data() + count, buf_len_ - count);
    buf_len_ -= count;
}

uint16_t RtcmDecoder::feed_byte(uint8_t byte) {
    if (buf_len_ == 0 && byte != PREAMBLE) return 0;
    if (buf_len_ >= frame_buf_.size()) drop_front(1);
    frame_buf_[buf_len_++] = byte;
    return try_consume_buffer();
}

size_t RtcmDecoder::feed_bytes(const uint8_t* data, size_t len) {
    const uint64_t start_ok = stats_.frames_ok;
    for (size_t i = 0; i < len; ++i) (void)feed_byte(data[i]);
    return static_cast<size_t>(stats_.frames_ok - start_ok);
}

uint16_t RtcmDecoder::try_consume_buffer() {
    uint16_t last_mt = 0;
    while (buf_len_ > 0) {
        if (frame_buf_[0] != PREAMBLE) {
            size_t skip = 1;
            while (skip < buf_len_ && frame_buf_[skip] != PREAMBLE) ++skip;
            drop_front(skip);
            continue;
        }
        if (buf_len_ < 3) break;
        if ((frame_buf_[1] & 0xFCU) != 0U) {
            drop_front(1);
            continue;
        }
        const size_t payload_len = (static_cast<size_t>(frame_buf_[1] & 0x03U) << 8) | frame_buf_[2];
        const size_t total_len   = 3U + payload_len + 3U;
        if (buf_len_ < total_len) break;

        const uint32_t calc_crc = crc24q(frame_buf_.data(), 3U + payload_len);
        const uint32_t rx_crc   = (static_cast<uint32_t>(frame_buf_[3U + payload_len]) << 16) |
                                  (static_cast<uint32_t>(frame_buf_[4U + payload_len]) << 8)  |
                                   static_cast<uint32_t>(frame_buf_[5U + payload_len]);
        if (calc_crc != rx_crc) {
            stats_.crc_fail++;
            drop_front(1);
            continue;
        }

        stats_.frames_ok++;
        if (payload_len >= 2) {
            const uint16_t msg_type = static_cast<uint16_t>(get_bits_u64(frame_buf_.data() + 3, 0, 12));
            dispatch_frame(msg_type, frame_buf_.data() + 3, payload_len);
            last_mt = msg_type;
        }
        drop_front(total_len);
    }
    return last_mt;
}

void RtcmDecoder::dispatch_frame(uint16_t msg_type, const uint8_t* payload, size_t payload_len) {
    if (raw_cb_) raw_cb_(msg_type, payload, payload_len);
    if (msg_type == 1005 || msg_type == 1006) {
        RtcmStationArp arp;
        if (decode_station_arp(msg_type, payload, payload_len, arp)) {
            if (msg_type == 1005) stats_.mt1005_count++;
            else                  stats_.mt1006_count++;
            last_arp_ = arp;
            has_arp_  = true;
            if (arp_cb_) arp_cb_(last_arp_);
        }
    } else if (msg_type == 1074 || msg_type == 1077) {
        RtcmGpsEpoch ep;
        if (decode_gps_msm(msg_type, payload, payload_len, ep)) {
            if (msg_type == 1074) stats_.mt1074_count++;
            else                  stats_.mt1077_count++;
            last_epoch_ = std::move(ep);
            has_epoch_  = true;
            if (epoch_cb_) epoch_cb_(last_epoch_);
        }
    } else {
        stats_.other_mt_count++;
    }
}

bool RtcmDecoder::decode_station_arp(uint16_t msg_type, const uint8_t* payload, size_t payload_len,
                                     RtcmStationArp& out) const {
    const size_t min_bits = (msg_type == 1006) ? 168U : 152U;
    if (payload_len * 8U < min_bits) return false;

    out.msg_type        = msg_type;
    out.station_id      = static_cast<uint16_t>(get_bits_u64(payload, 12, 12));
    out.itrf_year       = static_cast<uint8_t>(get_bits_u64(payload, 24, 6));
    out.gps_ind         = get_bits_u64(payload, 30, 1) != 0U;
    out.glo_ind         = get_bits_u64(payload, 31, 1) != 0U;
    out.gal_ind         = get_bits_u64(payload, 32, 1) != 0U;
    out.ref_station_ind = get_bits_u64(payload, 33, 1) != 0U;
    out.ecef_x_m        = static_cast<double>(get_bits_s64(payload, 34, 38)) * SCALE_ARP_M;
    out.single_osc_ind  = get_bits_u64(payload, 72, 1) != 0U;
    out.ecef_y_m        = static_cast<double>(get_bits_s64(payload, 74, 38)) * SCALE_ARP_M;
    out.quarter_cyc_ind = static_cast<uint8_t>(get_bits_u64(payload, 112, 2));
    out.ecef_z_m        = static_cast<double>(get_bits_s64(payload, 114, 38)) * SCALE_ARP_M;
    out.has_ant_height  = (msg_type == 1006);
    out.ant_height_m    = out.has_ant_height
                          ? static_cast<double>(get_bits_u64(payload, 152, 16)) * SCALE_ARP_M
                          : 0.0;
    out.valid = true;
    return true;
}

bool RtcmDecoder::decode_gps_msm(uint16_t msg_type, const uint8_t* payload, size_t payload_len,
                                 RtcmGpsEpoch& out) {
    const size_t total_bits = payload_len * 8U;
    if (total_bits < 169U) return false;
    const bool is_msm7 = (msg_type == 1077);

    out.msg_type         = msg_type;
    out.station_id       = static_cast<uint16_t>(get_bits_u64(payload, 12, 12));
    out.tow_sec          = static_cast<double>(get_bits_u64(payload, 24, 30)) * 0.001;
    out.multiple_msg     = get_bits_u64(payload, 54, 1) != 0U;
    out.iods             = static_cast<uint8_t>(get_bits_u64(payload, 55, 3));
    out.clk_steering_ind = static_cast<uint8_t>(get_bits_u64(payload, 65, 2));
    out.ext_clk_ind      = static_cast<uint8_t>(get_bits_u64(payload, 67, 2));
    out.div_free_smooth  = get_bits_u64(payload, 69, 1) != 0U;
    out.smooth_interval  = static_cast<uint8_t>(get_bits_u64(payload, 70, 3));

    const uint64_t sat_mask = get_bits_u64(payload, 73, 64);
    const uint32_t sig_mask = static_cast<uint32_t>(get_bits_u64(payload, 137, 32));

    std::array<uint8_t, 64> sat_ids{};
    std::array<uint8_t, 32> sig_ids{};
    size_t nsat = 0, nsig = 0;
    for (uint8_t i = 0; i < 64; ++i) {
        if ((sat_mask >> (63U - i)) & 1ULL) sat_ids[nsat++] = static_cast<uint8_t>(i + 1U);
    }
    for (uint8_t i = 0; i < 32; ++i) {
        if ((sig_mask >> (31U - i)) & 1U) sig_ids[nsig++] = static_cast<uint8_t>(i + 1U);
    }
    if (nsat == 0 || nsig == 0 || nsat * nsig > 64U) return false;

    size_t pos = 169U;
    if (pos + nsat * nsig > total_bits) return false;

    std::array<uint8_t, 64> cell_sat{}, cell_sig{};
    size_t ncell = 0;
    for (size_t s = 0; s < nsat; ++s) {
        for (size_t g = 0; g < nsig; ++g) {
            if (get_bits_u64(payload, pos++, 1) != 0U) {
                cell_sat[ncell] = static_cast<uint8_t>(s);
                cell_sig[ncell] = static_cast<uint8_t>(g);
                ++ncell;
            }
        }
    }

    const size_t need_bits = nsat * (is_msm7 ? 36U : 18U) + ncell * (is_msm7 ? 80U : 48U);
    if (pos + need_bits > total_bits) return false;

    std::array<uint8_t, 64>  rng_int{};
    std::array<uint16_t, 64> rng_mod{};
    std::array<int32_t, 64>  rr_rough{};
    for (size_t s = 0; s < nsat; ++s) { rng_int[s] = static_cast<uint8_t>(get_bits_u64(payload, pos, 8)); pos += 8U; }
    if (is_msm7) pos += 4U * nsat; // Extended satellite info (reserved for GPS)
    for (size_t s = 0; s < nsat; ++s) { rng_mod[s] = static_cast<uint16_t>(get_bits_u64(payload, pos, 10)); pos += 10U; }
    if (is_msm7) {
        for (size_t s = 0; s < nsat; ++s) { rr_rough[s] = static_cast<int32_t>(get_bits_s64(payload, pos, 14)); pos += 14U; }
    }

    std::array<int32_t, 64>  pr_fine{}, cp_fine{}, rr_fine{};
    std::array<uint16_t, 64> lock_ind{}, cnr_raw{};
    std::array<uint8_t, 64>  half_cyc{};
    const int pr_w = is_msm7 ? 20 : 15, cp_w = is_msm7 ? 24 : 22;
    const int lk_w = is_msm7 ? 10 : 4,  cn_w = is_msm7 ? 10 : 6;
    for (size_t c = 0; c < ncell; ++c) { pr_fine[c]  = static_cast<int32_t>(get_bits_s64(payload, pos, pr_w));  pos += static_cast<size_t>(pr_w); }
    for (size_t c = 0; c < ncell; ++c) { cp_fine[c]  = static_cast<int32_t>(get_bits_s64(payload, pos, cp_w));  pos += static_cast<size_t>(cp_w); }
    for (size_t c = 0; c < ncell; ++c) { lock_ind[c] = static_cast<uint16_t>(get_bits_u64(payload, pos, lk_w)); pos += static_cast<size_t>(lk_w); }
    for (size_t c = 0; c < ncell; ++c) { half_cyc[c] = static_cast<uint8_t>(get_bits_u64(payload, pos, 1));     pos += 1U; }
    for (size_t c = 0; c < ncell; ++c) { cnr_raw[c]  = static_cast<uint16_t>(get_bits_u64(payload, pos, cn_w)); pos += static_cast<size_t>(cn_w); }
    if (is_msm7) {
        for (size_t c = 0; c < ncell; ++c) { rr_fine[c] = static_cast<int32_t>(get_bits_s64(payload, pos, 15)); pos += 15U; }
    }

    const int32_t pr_inval = is_msm7 ? MSM7_PR_INVAL : MSM4_PR_INVAL;
    const int32_t cp_inval = is_msm7 ? MSM7_CP_INVAL : MSM4_CP_INVAL;
    const double  pr_scale = is_msm7 ? SCALE_MSM7_PR : SCALE_MSM4_PR;
    const double  cp_scale = is_msm7 ? SCALE_MSM7_CP : SCALE_MSM4_CP;

    out.obs.clear();
    out.obs.reserve(nsat);
    for (size_t c = 0; c < ncell; ++c) {
        const uint8_t si = cell_sat[c], prn = sat_ids[si], sig = sig_ids[cell_sig[c]];
        if (sig != GPS_SIG_L1_CA || prn < 1U || prn > 32U) continue;
        if (rng_int[si] == MSM_ROUGH_RNG_INVAL || pr_fine[c] == pr_inval || cp_fine[c] == cp_inval) {
            stats_.skipped_cells++;
            continue;
        }
        const double rough_m = (static_cast<double>(rng_int[si]) +
                                static_cast<double>(rng_mod[si]) * SCALE_ROUGH_MOD) * RANGE_MS_M;
        RtcmGpsObs o;
        o.prn                  = prn;
        o.signal_id            = sig;
        o.pseudorange_m        = rough_m + static_cast<double>(pr_fine[c]) * pr_scale;
        o.carrier_phase_cycles = (rough_m + static_cast<double>(cp_fine[c]) * cp_scale) / L1_WAVELENGTH_M;
        o.lock_time_ind        = lock_ind[c];
        o.half_cycle_ambig     = (half_cyc[c] != 0U);
        o.cn0_dbhz             = is_msm7 ? (static_cast<float>(cnr_raw[c]) * SCALE_MSM7_CNR)
                                         : static_cast<float>(cnr_raw[c]);
        if (is_msm7 && rr_rough[si] != MSM7_RR_ROUGH_INVAL && rr_fine[c] != MSM7_RR_FINE_INVAL) {
            o.phase_range_rate_mps = static_cast<double>(rr_rough[si]) +
                                     static_cast<double>(rr_fine[c]) * SCALE_RR_FINE;
            o.doppler_hz           = -o.phase_range_rate_mps / L1_WAVELENGTH_M;
            o.has_doppler          = true;
        }
        out.obs.push_back(o);
    }

    out.valid = true;
    return true;
}
