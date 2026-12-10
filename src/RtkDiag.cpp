#include "RtkSidecar.hpp"
#include "EphemerisMath.hpp"
#include <algorithm>
#include <cstdio>

namespace {

const char* sv_drop_str(RtkSvDrop st) {
    switch (st) {
        case RtkSvDrop::KEPT:       return "kept";
        case RtkSvDrop::NO_EPH:     return "dropped(no_eph)";
        case RtkSvDrop::NO_BASE:    return "dropped(no_base)";
        case RtkSvDrop::LOW_EL:     return "dropped(low_el)";
        case RtkSvDrop::HALF_CYCLE: return "dropped(half_cycle)";
        case RtkSvDrop::OUTLIER:    return "dropped(outlier)";
    }
    return "dropped(unknown)";
}

const char* sol_state_str(RtkStatus st) {
    if (st == RtkStatus::FIXED) return "FIXED";
    if (st == RtkStatus::FLOAT) return "FLOAT";
    return "NONE";
}

} // namespace

void print_rtk_epoch_diag(const l1if_sync_obs_t& obs, const RtcmEpoch& base_ep,
                          const std::vector<RtkSatState>& sat_states,
                          const RtkSolver& solver, const RtkSolution& sol,
                          size_t eph_count, bool aligned, bool has_arp) {
    const double dt_ms = EphemerisMath::wrap_week_crossover(obs.rx_tow_sec - base_ep.tow_sec) * 1000.0;
    const char* note = !has_arp ? " (WAIT_ARP)" : (aligned ? "" : " (UNALIGNED >50ms)");
    std::printf("[DIAG] rover_tow=%.3f base_tow=%.3f dt_ms=%+.1f | state=%s kept=%d eph=%zu base_sv=%zu%s\n",
                obs.rx_tow_sec, base_ep.tow_sec, dt_ms,
                sol_state_str(sol.status), sol.num_common_sv, eph_count, base_ep.obs.size(), note);

    const int cnt = std::min<int>(obs.num_svs, L1IF_PROTO_MAX_CH);
    for (int i = 0; i < cnt; ++i) {
        const auto& sv_obs = obs.svs[i];
        const RtcmGpsObs* bo = nullptr;
        for (const auto& b : base_ep.obs) {
            if (b.prn == sv_obs.prn && b.signal_id == RtcmDecoder::GPS_SIG_L1_CA) { bo = &b; break; }
        }
        const RtkSatState* sv = nullptr;
        for (const auto& s : sat_states) {
            if (s.valid && s.prn == sv_obs.prn) { sv = &s; break; }
        }

        const int has_eph  = (sv != nullptr) ? 1 : 0;
        const int in_base  = (bo != nullptr) ? 1 : 0;
        const double el    = sv ? sv->el_deg : static_cast<double>(sv_obs.el_deg);
        const int rover_hc = (sv_obs.flags & L1IF_OBS_FLAG_HALF_CYC) ? 1 : 0;
        const int base_hc  = (bo && bo->half_cycle_ambig) ? 1 : 0;
        const bool r_slip  = (sv_obs.flags & L1IF_OBS_FLAG_CYC_SLIP) != 0U;
        const int slip     = (r_slip || (aligned && solver.last_sv_slip(sv_obs.prn))) ? 1 : 0;

        const char* status = !has_arp ? "dropped(no_arp)" : "dropped(unaligned)";
        if (sv_obs.prn < 1U || sv_obs.prn > 32U || (sv_obs.flags & L1IF_OBS_FLAG_IS_SBAS) != 0U) {
            status = "dropped(sbas)";
        } else if ((sv_obs.flags & L1IF_OBS_FLAG_ADR_VALID) == 0U) {
            status = "dropped(no_adr)";
        } else if (sv_obs.pseudorange_m < 1e6) {
            status = "dropped(bad_pr)";
        } else if (has_arp && aligned) {
            status = sv_drop_str(solver.last_sv_status(sv_obs.prn));
        }

        if (bo) {
            std::printf("  PRN=%3u has_eph=%d in_base=%d el=%5.1f rover_pr=%12.2f base_pr=%12.2f "
                        "rover_hc=%d base_hc=%d slip=%d -> %s\n",
                        sv_obs.prn, has_eph, in_base, el, sv_obs.pseudorange_m, bo->pseudorange_m,
                        rover_hc, base_hc, slip, status);
        } else {
            std::printf("  PRN=%3u has_eph=%d in_base=%d el=%5.1f rover_pr=%12.2f base_pr=%12s "
                        "rover_hc=%d base_hc=%d slip=%d -> %s\n",
                        sv_obs.prn, has_eph, in_base, el, sv_obs.pseudorange_m, "---",
                        rover_hc, base_hc, slip, status);
        }
    }
    std::fflush(stdout);
}

void print_rtk_diag_status(bool has_arp, bool has_ep, size_t eph_count, const RtcmDecoderStats& st) {
    std::printf(" | arp=%d ep=%d eph=%zu rtcm(1005=%llu,1006=%llu,1074=%llu,1077=%llu,oth=%llu,crc=%llu)",
                has_arp ? 1 : 0, has_ep ? 1 : 0, eph_count,
                static_cast<unsigned long long>(st.mt1005_count),
                static_cast<unsigned long long>(st.mt1006_count),
                static_cast<unsigned long long>(st.mt1074_count),
                static_cast<unsigned long long>(st.mt1077_count),
                static_cast<unsigned long long>(st.other_mt_count),
                static_cast<unsigned long long>(st.crc_fail));
}
