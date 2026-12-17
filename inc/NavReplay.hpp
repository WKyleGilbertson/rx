#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include "ChannelManager.hpp"
#include "NavDecoder.h"
#include "NavPvtLoop.hpp"
#include "NavTypes.hpp"
#include "PvtSolver.hpp"
#include "WaasDecoder.hpp"
#include "l1if_proto.h"

struct NavReplayStats {
    uint64_t records_total = 0;
    uint64_t trk_snap_pkts = 0;
    uint64_t sync_obs_pkts = 0;
    uint64_t raw_nav_pkts  = 0;
    uint64_t nav_pvt_pkts  = 0;
    uint64_t status_pkts   = 0;
    uint64_t other_pkts    = 0;
    uint64_t pvt_epochs    = 0;
    uint64_t pvt_fixes     = 0;
    uint32_t last_gps_week = 0;
    PvtSolution last_pvt{};
    std::string error_msg;
};

struct NavReplayHooks {
    std::function<void(const std::vector<SatObservation>&, uint64_t, int)> on_pvt_epoch;
    std::function<void(const TrackingEpochSnapshot&)> on_trk_snap;
    std::function<void(uint32_t)> on_gps_week;
    std::function<void(WaasMode)> on_waas_mode;
    std::function<void(uint64_t)> on_epoch_ms;
    std::function<void(const std::string&)> log_cb;
};

class NavReplaySession {
public:
    NavReplaySession();
    ~NavReplaySession() = default;

    void reset();

    static size_t expected_payload_len(uint8_t pkt_type);

    int replay_file(const std::string& path,
                    NavReplayStats* out_stats = nullptr,
                    const NavReplayHooks* hooks = nullptr);

    void process_packet(const RFE_Header_t& hdr,
                        const uint8_t* payload,
                        NavReplayStats& stats,
                        const NavReplayHooks* hooks = nullptr);

    const PvtSolution& last_pvt() const { return last_pvt_; }
    uint32_t latest_gps_week() const { return latest_gps_week_; }

private:
    void handle_raw_nav(const l1if_raw_nav_frame_t& raw, const NavReplayHooks* hooks);
    void handle_sync_obs(const RFE_Header_t& hdr,
                         const l1if_sync_obs_t& obs,
                         NavReplayStats& stats,
                         const NavReplayHooks* hooks);
    void handle_trk_snap(const TrackingEpochSnapshot& snap,
                         NavReplayStats& stats,
                         const NavReplayHooks* hooks);
    void run_default_pvt(const std::vector<SatObservation>& pvt_obs,
                         uint64_t latched_epoch_ms,
                         NavReplayStats& stats);

    std::array<std::unique_ptr<NavDecoder>, 33> gps_decoders_;
    std::unordered_map<uint8_t, std::unique_ptr<WaasDecoder>> waas_decoders_;
    ChannelManager chan_mgr_;
    LpvHysteresisFilter lpv_hyst_{};
    PvtSolution last_pvt_{};
    uint32_t latest_gps_week_ = 0;
    uint64_t target_epoch_mod200_ = 0;
    uint64_t last_epoch_ms_ = 0;
    int consecutive_pvt_rejections_ = 0;
};
