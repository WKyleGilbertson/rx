#include "NavReplay.hpp"
#include "ConstellationManager.hpp"
#include "EepromStorage.hpp"
#include "ObsPreprocessor.hpp"
#include "WaasCorrections.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

constexpr size_t kMaxFrameBytes = 1472U;

struct EepromWriteGuard {
    bool prev;
    EepromWriteGuard() : prev(EepromStorage::writes_enabled()) { EepromStorage::set_writes_enabled(false); }
    ~EepromWriteGuard() { EepromStorage::set_writes_enabled(prev); }
};

uint64_t derive_epoch_ms(const RFE_Header_t& hdr, double fallback_tow_sec) {
    if (hdr.unix_time > 0U) {
        return (static_cast<uint64_t>(hdr.unix_time) * 1000ULL) +
               (static_cast<uint64_t>(hdr.sample_tick) / static_cast<uint64_t>(RxConf::SAMPLES_PER_MS));
    }
    if (fallback_tow_sec > 0.0) return static_cast<uint64_t>(std::llround(fallback_tow_sec * 1000.0));
    return static_cast<uint64_t>(hdr.seq_num) * 200ULL;
}

} // namespace

NavReplaySession::NavReplaySession() { reset(); }

void NavReplaySession::reset() {
    for (int prn = 1; prn <= 32; ++prn) gps_decoders_[static_cast<size_t>(prn)] = std::make_unique<NavDecoder>(prn);
    waas_decoders_.clear();
    chan_mgr_.soft_resync_all();
    lpv_hyst_.reset();
    last_pvt_ = {}; latest_gps_week_ = 0; target_epoch_mod200_ = 0;
    last_epoch_ms_ = 0; consecutive_pvt_rejections_ = 0;
    PvtSolver::reset_ekf();
    WaasCorrections::instance().reset();
    ConstellationManager::getInstance().reset();
    ObsPreprocessor::set_waas_mode(WaasMode::BETA0);
}

size_t NavReplaySession::expected_payload_len(uint8_t pkt_type) {
    switch (pkt_type) {
        case PKT_TYPE_TRK_SNAP:      return sizeof(TrackingEpochSnapshot);
        case PKT_TYPE_NAV_PVT_BIN:   return sizeof(l1if_nav_pvt_bin_t);
        case PKT_TYPE_SENSOR_STATUS: return sizeof(l1if_sensor_status_t);
        case PKT_TYPE_SYNC_OBS:      return sizeof(l1if_sync_obs_t);
        case PKT_TYPE_UI_CHANNELS:   return sizeof(l1if_ui_channels_t);
        case PKT_TYPE_RAW_NAV_FRAME: return sizeof(l1if_raw_nav_frame_t);
        case PKT_TYPE_SKY_MAP:       return sizeof(l1if_sky_map_t);
        case PKT_TYPE_DEBUG_MSG:     return sizeof(l1if_debug_msg_t);
        case PKT_TYPE_RTK_PVT:       return sizeof(l1if_rtk_pvt_t);
        case PKT_TYPE_REQ_QUERY:     return sizeof(l1if_req_query_t);
        default:                     return 0U;
    }
}

void NavReplaySession::handle_raw_nav(const l1if_raw_nav_frame_t& raw, const NavReplayHooks* hooks) {
    if (raw.prn >= 1U && raw.prn <= 32U && raw.frame_len == 30U) {
        uint32_t words[10];
        for (int w = 0; w < 10; ++w) {
            words[w] = (static_cast<uint32_t>(raw.data[w * 3 + 0]) << 16) |
                       (static_cast<uint32_t>(raw.data[w * 3 + 1]) << 8)  |
                        static_cast<uint32_t>(raw.data[w * 3 + 2]);
        }
        const int sf_id = static_cast<int>((words[1] >> 2) & 0x07U);
        if (sf_id >= 1 && sf_id <= 5) {
            auto& dec = gps_decoders_[raw.prn];
            dec->ingest_stored_subframe(sf_id, words);
            if (dec->has_ephemeris()) {
                const Ephemeris& eph = dec->get_ephemeris();
                ConstellationManager::getInstance().commitEphemeris(raw.prn, eph);
                if (eph.weekNumber > 0U) {
                    latest_gps_week_ = eph.weekNumber;
                    if (hooks && hooks->on_gps_week) hooks->on_gps_week(latest_gps_week_);
                }
            }
        }
    } else if (raw.prn >= 120U && raw.frame_len == 32U) {
        auto& wdec = waas_decoders_[raw.prn];
        if (!wdec) wdec = std::make_unique<WaasDecoder>(static_cast<int>(raw.prn));
        wdec->ingest_raw_frame(raw.data, raw.frame_len, raw.rx_tow_sec);
    }
}

void NavReplaySession::handle_sync_obs(const RFE_Header_t& hdr,
                                       const l1if_sync_obs_t& obs,
                                       NavReplayStats& stats,
                                       const NavReplayHooks* hooks) {
    if (obs.gps_week > 0U) {
        latest_gps_week_ = obs.gps_week;
        if (hooks && hooks->on_gps_week) hooks->on_gps_week(latest_gps_week_);
    }
    if (obs.rx_tow_sec > 0.0) WaasCorrections::instance().set_reference_tow(obs.rx_tow_sec);

    const uint64_t epoch_ms = derive_epoch_ms(hdr, obs.rx_tow_sec);
    last_epoch_ms_ = epoch_ms;
    if (hooks && hooks->on_epoch_ms) hooks->on_epoch_ms(epoch_ms);

    std::vector<SatObservation> pvt_obs;
    const int sv_cnt = std::min<int>(obs.num_svs, static_cast<int>(L1IF_PROTO_MAX_CH));
    pvt_obs.reserve(static_cast<size_t>(sv_cnt));

    for (int i = 0; i < sv_cnt; ++i) {
        const auto& sv = obs.svs[i];
        if (sv.prn == 0U || sv.pseudorange_m <= 0.0) continue;
        const bool is_sbas = ((sv.flags & L1IF_OBS_FLAG_IS_SBAS) != 0U) || (sv.prn >= 120U);

        double tx_sec = obs.rx_tow_sec - (sv.pseudorange_m / PvtSolver::C_MPS);
        if (tx_sec < 0.0)       tx_sec += 604800.0;
        if (tx_sec >= 604800.0) tx_sec -= 604800.0;

        SatObservation so{};
        so.prn = static_cast<int>(sv.prn); so.tx_time_sec = tx_sec;
        so.sub_ms = std::ceil(tx_sec * 1000.0) - (tx_sec * 1000.0);
        so.doppler_hz = static_cast<double>(sv.doppler_hz); so.cn0_dbhz = static_cast<double>(sv.cn0_dbhz);
        so.carrier_phase_cycles = sv.carrier_phase_cycles; so.lock_time_ms = sv.lock_time_ms;
        so.adr_valid = ((sv.flags & L1IF_OBS_FLAG_ADR_VALID) != 0U);
        so.cycle_slip = ((sv.flags & L1IF_OBS_FLAG_CYC_SLIP) != 0U);
        so.is_sbas = is_sbas;

        if (is_sbas) {
            auto it = waas_decoders_.find(sv.prn);
            if (it == waas_decoders_.end() || !it->second->has_ephemeris()) continue;
            so.waas_eph = it->second->get_ephemeris();
            pvt_obs.push_back(so);
        } else if (sv.prn <= 32U) {
            const auto& dec = gps_decoders_[sv.prn];
            if (dec && dec->has_ephemeris()) so.eph = dec->get_ephemeris();
            else if (ConstellationManager::getInstance().hasValidEphemeris(sv.prn)) so.eph = ConstellationManager::getInstance().getEphemeris(sv.prn);
            else continue;
            pvt_obs.push_back(so);
        }
    }

    stats.pvt_epochs++;
    if (hooks && hooks->on_pvt_epoch) hooks->on_pvt_epoch(pvt_obs, epoch_ms, sv_cnt);
    else run_default_pvt(pvt_obs, epoch_ms, stats);
}

void NavReplaySession::handle_trk_snap(const TrackingEpochSnapshot& snap,
                                       NavReplayStats& stats,
                                       const NavReplayHooks* hooks) {
    last_epoch_ms_ = snap.epoch_counter_ms;
    if (hooks && hooks->on_epoch_ms) hooks->on_epoch_ms(snap.epoch_counter_ms);
    if (hooks && hooks->on_trk_snap) { hooks->on_trk_snap(snap); return; }

    auto log_cb = (hooks && hooks->log_cb) ? hooks->log_cb : [](const std::string&) {};
    chan_mgr_.process_1ms_epoch(snap, log_cb);
    if ((snap.epoch_counter_ms % 200ULL) == target_epoch_mod200_) {
        std::vector<SatObservation> pvt_obs = chan_mgr_.collect_pvt_observations(snap, log_cb);
        stats.pvt_epochs++;
        run_default_pvt(pvt_obs, snap.epoch_counter_ms, stats);
    }
}

void NavReplaySession::run_default_pvt(const std::vector<SatObservation>& pvt_obs,
                                       uint64_t latched_epoch_ms, NavReplayStats& stats) {
    if (pvt_obs.size() < 4U) {
        lpv_hyst_.reset_hold(); last_pvt_.num_sats = static_cast<int>(pvt_obs.size()); return;
    }
    PvtSolution cand = PvtSolver::solve(pvt_obs, last_pvt_);
    if (!cand.valid) {
        lpv_hyst_.reset_hold();
        int gps_cnt = 0;
        for (const auto& o : pvt_obs) if (!o.is_sbas) gps_cnt++;
        bool pure_pdop_reject = ((cand.pdop >= 10.0 || (cand.num_sats == 4 && cand.pdop > 8.0)) && cand.pdop < 99.0);
        if (gps_cnt >= 4 && !pure_pdop_reject) consecutive_pvt_rejections_++;
        if (!last_pvt_.valid) last_pvt_.num_sats = static_cast<int>(pvt_obs.size());
        if (consecutive_pvt_rejections_ >= 40) {
            last_pvt_.valid = false; last_pvt_.vel_valid = false;
            last_pvt_.used_prns.clear(); last_pvt_.num_sats = static_cast<int>(pvt_obs.size());
            PvtSolver::reset_ekf(); lpv_hyst_.reset(); consecutive_pvt_rejections_ = 0;
        }
        return;
    }
    consecutive_pvt_rejections_ = 0;
    lpv_hyst_.apply(cand, ObsPreprocessor::get_waas_mode());
    const bool first_fix = !(last_pvt_.valid && last_pvt_.rx_tow_sec > 0.0);
    if (std::fabs(cand.latch_offset_ms) >= 1.5) {
        const int64_t shift_ms = std::llround(cand.latch_offset_ms);
        target_epoch_mod200_ = static_cast<uint64_t>((((static_cast<int64_t>(latched_epoch_ms) + shift_ms) % 200) + 200) % 200);
    }
    if (cand.vel_valid && std::fabs(cand.clock_drift_ppb) < 5000.0) {
        if (!first_fix) cand.clock_drift_ppb = 0.85 * last_pvt_.clock_drift_ppb + 0.15 * cand.clock_drift_ppb;
    } else { cand.clock_drift_ppb = last_pvt_.clock_drift_ppb; }
    if (latest_gps_week_ > 0U && last_pvt_.valid && last_pvt_.rx_tow_sec > 600000.0 && cand.rx_tow_sec < 4800.0) {
        latest_gps_week_ = (latest_gps_week_ + 1U) & 0x3FFU;
    }
    last_pvt_ = cand; stats.pvt_fixes++; stats.last_pvt = last_pvt_; stats.last_gps_week = latest_gps_week_;
}

void NavReplaySession::process_packet(const RFE_Header_t& hdr, const uint8_t* payload,
                                      NavReplayStats& stats, const NavReplayHooks* hooks) {
    stats.records_total++;
    if (hdr.pkt_type == PKT_TYPE_RAW_NAV_FRAME) {
        stats.raw_nav_pkts++;
        l1if_raw_nav_frame_t raw{}; std::memcpy(&raw, payload, sizeof(raw));
        handle_raw_nav(raw, hooks);
    } else if (hdr.pkt_type == PKT_TYPE_SYNC_OBS) {
        stats.sync_obs_pkts++;
        l1if_sync_obs_t obs{}; std::memcpy(&obs, payload, sizeof(obs));
        handle_sync_obs(hdr, obs, stats, hooks);
    } else if (hdr.pkt_type == PKT_TYPE_TRK_SNAP) {
        stats.trk_snap_pkts++;
        TrackingEpochSnapshot snap{}; std::memcpy(&snap, payload, sizeof(snap));
        handle_trk_snap(snap, stats, hooks);
    } else if (hdr.pkt_type == PKT_TYPE_SENSOR_STATUS) {
        stats.status_pkts++;
        l1if_sensor_status_t st{}; std::memcpy(&st, payload, sizeof(st));
        last_epoch_ms_ = st.epoch_counter_ms;
        if (hooks && hooks->on_epoch_ms) hooks->on_epoch_ms(st.epoch_counter_ms);
        if (st.waas_mode <= static_cast<uint8_t>(WaasMode::BETA3)) {
            const auto wm = static_cast<WaasMode>(st.waas_mode);
            ObsPreprocessor::set_waas_mode(wm);
            if (hooks && hooks->on_waas_mode) hooks->on_waas_mode(wm);
        }
    } else if (hdr.pkt_type == PKT_TYPE_NAV_PVT_BIN) {
        stats.nav_pvt_pkts++;
        l1if_nav_pvt_bin_t p{}; std::memcpy(&p, payload, sizeof(p));
        if (latest_gps_week_ == 0U && p.gps_week > 0U) {
            latest_gps_week_ = p.gps_week;
            if (hooks && hooks->on_gps_week) hooks->on_gps_week(latest_gps_week_);
        }
    } else {
        stats.other_pkts++;
    }
}

int NavReplaySession::replay_file(const std::string& path, NavReplayStats* out_stats, const NavReplayHooks* hooks) {
    EepromWriteGuard eeprom_guard;
    reset();
    NavReplayStats stats{};
    auto finish = [&](int rc, const std::string& err) -> int {
        stats.error_msg = err;
        if (stats.last_gps_week == 0U) stats.last_gps_week = latest_gps_week_;
        if (out_stats) *out_stats = stats;
        return rc;
    };
    std::FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) return finish(1, "Failed to open replay file: " + path);
    auto fail = [&](int rc, const std::string& err) -> int { std::fclose(fp); return finish(rc, err); };
    uint8_t frame[kMaxFrameBytes];
    uint64_t offset = 0;

    for (;;) {
        const size_t nh = std::fread(frame, 1U, sizeof(RFE_Header_t), fp);
        if (nh == 0U) {
            if (std::ferror(fp)) return fail(2, "I/O read error at offset " + std::to_string(offset));
            break;
        }
        if (nh != sizeof(RFE_Header_t)) return fail(3, "Truncated header at offset " + std::to_string(offset));

        RFE_Header_t hdr{}; std::memcpy(&hdr, frame, sizeof(hdr));
        const size_t exp_len = expected_payload_len(hdr.pkt_type);
        if (exp_len == 0U || hdr.payload_len != exp_len ||
            sizeof(RFE_Header_t) + static_cast<size_t>(hdr.payload_len) + sizeof(uint32_t) > kMaxFrameBytes) {
            char msg[160];
            std::snprintf(msg, sizeof(msg), "Corrupt framing at rec %llu off %llu (type=0x%02X len=%u exp=%zu)",
                          static_cast<unsigned long long>(stats.records_total), static_cast<unsigned long long>(offset),
                          static_cast<unsigned>(hdr.pkt_type), static_cast<unsigned>(hdr.payload_len), exp_len);
            return fail(4, msg);
        }

        const size_t rem = static_cast<size_t>(hdr.payload_len) + sizeof(uint32_t);
        if (std::fread(frame + sizeof(RFE_Header_t), 1U, rem, fp) != rem) {
            return fail(5, "Truncated payload/CRC at offset " + std::to_string(offset));
        }

        const size_t body_len = sizeof(RFE_Header_t) + static_cast<size_t>(hdr.payload_len);
        uint32_t rx_crc = 0; std::memcpy(&rx_crc, frame + body_len, sizeof(rx_crc));
        const uint32_t calc_crc = l1if_crc32q(frame, body_len);
        if (rx_crc != calc_crc) {
            char msg[160];
            std::snprintf(msg, sizeof(msg), "CRC-32Q mismatch at rec %llu off %llu (type=0x%02X rx=0x%08X calc=0x%08X)",
                          static_cast<unsigned long long>(stats.records_total), static_cast<unsigned long long>(offset),
                          static_cast<unsigned>(hdr.pkt_type), rx_crc, calc_crc);
            return fail(6, msg);
        }

        process_packet(hdr, frame + sizeof(RFE_Header_t), stats, hooks);
        offset += body_len + sizeof(uint32_t);
    }

    std::fclose(fp);
    return finish(0, {});
}
