#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include "RtkLambda.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
void ecef_delta_to_enu(double dx, double dy, double dz,
                       double ref_lat_deg, double ref_lon_deg, double enu[3]) {
    const double sp = std::sin(ref_lat_deg * DEG2RAD), cp = std::cos(ref_lat_deg * DEG2RAD);
    const double sl = std::sin(ref_lon_deg * DEG2RAD), cl = std::cos(ref_lon_deg * DEG2RAD);
    enu[0] = -sl * dx + cl * dy;
    enu[1] = -sp * cl * dx - sp * sl * dy + cp * dz;
    enu[2] =  cp * cl * dx + cp * sl * dy + sp * dz;
}
} // namespace

RtkSolver::RtkSolver(const RtkConfig& cfg) : cfg_(cfg) {}

void RtkSolver::reset() {
    initialized_ = false; last_tow_sec_ = -1.0; ref_prn_ = 0;
    prev_sd_clk_m_ = 0.0; has_prev_sd_clk_ = false;
    fix_confirm_cnt_ = 0; in_fixed_ = false;
    active_prns_.clear(); x_.clear(); P_.clear();
    prev_base_lock_.fill(0); has_prev_base_lock_.fill(false);
    sv_fixed_.fill(false);
}

size_t RtkSolver::select_ref_idx(const std::vector<MatchedSat>& sats) {
    size_t ref_idx = 0;
    double best_el = -1.0;
    for (size_t i = 0; i < sats.size(); ++i)
        if (!sats[i].slip && sats[i].el_deg > best_el) { best_el = sats[i].el_deg; ref_idx = i; }
    if (best_el < 0.0)
        for (size_t i = 0; i < sats.size(); ++i)
            if (sats[i].el_deg > best_el) { best_el = sats[i].el_deg; ref_idx = i; }
    return ref_idx;
}

size_t RtkSolver::select_ref_idx_for_epoch(const std::vector<MatchedSat>& sats) const {
    auto is_tracked = [&](uint8_t prn) {
        if (prn == ref_prn_) return true;
        return std::find(active_prns_.begin(), active_prns_.end(), prn) != active_prns_.end();
    };
    if (in_fixed_) {
        size_t best_i = sats.size();
        double best_el = -1.0;
        for (size_t i = 0; i < sats.size(); ++i) {
            if (!sats[i].slip && sv_fixed_[sats[i].prn] && is_tracked(sats[i].prn) &&
                sats[i].el_deg > best_el) {
                best_el = sats[i].el_deg; best_i = i;
            }
        }
        if (best_i < sats.size()) return best_i;
    }
    if (initialized_) {
        size_t best_i = sats.size();
        double best_el = -1.0;
        for (size_t i = 0; i < sats.size(); ++i) {
            if (!sats[i].slip && is_tracked(sats[i].prn) && sats[i].el_deg > best_el) {
                best_el = sats[i].el_deg; best_i = i;
            }
        }
        if (best_i < sats.size()) return best_i;
    }
    return select_ref_idx(sats);
}

RtkSolution RtkSolver::process_epoch(double rover_tow_sec, const std::vector<RtkRoverObs>& rover_obs,
                                     const RtcmEpoch& base_epoch, const RtcmBaseStation& base_arp,
                                     const std::vector<RtkSatState>& sat_states) {
    RtkSolution sol;
    sol.tow_sec = rover_tow_sec;
    cur_tow_sec_ = rover_tow_sec;
    if (!base_arp.valid || !base_epoch.valid) return sol;
    const double dt_align = EphemerisMath::wrap_week_crossover(rover_tow_sec - base_epoch.tow_sec);
    if (std::fabs(dt_align) > cfg_.max_age_diff_sec) return sol;

    last_sv_status_.fill(RtkSvDrop::OUTLIER);
    last_sv_slip_.fill(false);
    std::vector<MatchedSat> sats;
    for (const auto& r : rover_obs) {
        if (r.prn < 1U || r.prn > 32U) continue;
        if (cfg_.reject_half_cycle && r.half_cycle_amb) { last_sv_status_[r.prn] = RtkSvDrop::HALF_CYCLE; continue; }
        const RtcmGpsObs* bo = nullptr;
        for (const auto& b : base_epoch.obs)
            if (b.prn == r.prn && b.signal_id == RtcmDecoder::GPS_SIG_L1_CA) { bo = &b; break; }
        if (!bo) { last_sv_status_[r.prn] = RtkSvDrop::NO_BASE; continue; }
        if (cfg_.reject_half_cycle && bo->half_cycle_ambig) { last_sv_status_[r.prn] = RtkSvDrop::HALF_CYCLE; continue; }
        const RtkSatState* sv = nullptr;
        for (const auto& s : sat_states) if (s.valid && s.prn == r.prn) { sv = &s; break; }
        if (!sv) { last_sv_status_[r.prn] = RtkSvDrop::NO_EPH; continue; }
        if (sv->el_deg < cfg_.el_mask_deg) { last_sv_status_[r.prn] = RtkSvDrop::LOW_EL; continue; }
        const bool base_drop = has_prev_base_lock_[r.prn] && (bo->lock_time_ind < prev_base_lock_[r.prn]);
        prev_base_lock_[r.prn] = bo->lock_time_ind;
        has_prev_base_lock_[r.prn] = true;
        const bool slip = r.cycle_slip || base_drop;
        last_sv_slip_[r.prn] = slip;
        sats.push_back(MatchedSat{
            r.prn, r.pseudorange_m - bo->pseudorange_m,
            r.carrier_phase_cyc - bo->carrier_phase_cycles,
            sv->ecef_x_m, sv->ecef_y_m, sv->ecef_z_m,
            sv->vel_ecef[0], sv->vel_ecef[1], sv->vel_ecef[2],
            sv->ecef_x_m, sv->ecef_y_m, sv->ecef_z_m, sv->el_deg, slip
        });
    }

    screen_code_outliers(sats, base_arp);
    for (const auto& s : sats) last_sv_status_[s.prn] = RtkSvDrop::KEPT;
    sol.num_common_sv = static_cast<int>(sats.size());
    if (sats.size() < 4U) { if (initialized_) reset(); return sol; }

    for (auto& s : sats) {
        s.svr_x = s.sv_x + s.sv_vx * dt_align;
        s.svr_y = s.sv_y + s.sv_vy * dt_align;
        s.svr_z = s.sv_z + s.sv_vz * dt_align;
    }
    const bool was_init = initialized_;
    const double prev_pos[3] = { was_init ? x_[0] : 0.0, was_init ? x_[1] : 0.0, was_init ? x_[2] : 0.0 };
    if (!initialized_ && !seed_position_wls(sats, select_ref_idx(sats), base_arp)) return sol;

    auto calc_med_sd_clk = [&]() {
        std::vector<double> sc;
        sc.reserve(sats.size());
        for (const auto& s : sats)
            sc.push_back(s.sd_pr_m - (geom_range(s.svr_x, s.svr_y, s.svr_z, x_[0], x_[1], x_[2]) -
                                      geom_range(s.sv_x, s.sv_y, s.sv_z, base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m)));
        std::sort(sc.begin(), sc.end());
        return sc[sc.size() / 2U];
    };
    double sd_clk_m = calc_med_sd_clk();
    if (has_prev_sd_clk_ && std::fabs(sd_clk_m - prev_sd_clk_m_) > 150000.0)
        for (auto& s : sats) { s.slip = true; last_sv_slip_[s.prn] = true; }

    size_t ref_idx = select_ref_idx_for_epoch(sats);
    const double dt_epoch = (last_tow_sec_ >= 0.0)
        ? std::max(0.0, EphemerisMath::wrap_week_crossover(rover_tow_sec - last_tow_sec_)) : 0.0;
    std::vector<bool> is_fresh, ekf_slipped;
    bool ref_lost = false, full_reset = false;
    reconcile_states(sats, ref_idx, dt_epoch, is_fresh, ref_lost);
    const double code_rms_lim = was_init ? cfg_.max_float_jump_m : cfg_.max_seed_code_rms_m;
    const bool ekf_ok = ekf_dd_update(sats, ref_idx, base_arp, ekf_slipped, code_rms_lim);
    double bl_m = ekf_ok ? geom_range(x_[0], x_[1], x_[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m) : 1e12;
    const double jump_m = (ekf_ok && was_init) ? geom_range(x_[0], x_[1], x_[2], prev_pos[0], prev_pos[1], prev_pos[2]) : 0.0;
    if (!ekf_ok || !std::isfinite(bl_m) || bl_m > cfg_.max_baseline_m ||
        (was_init && (!std::isfinite(jump_m) || jump_m > cfg_.max_float_jump_m))) {
        reset();
        ref_idx = select_ref_idx(sats);
        if (!seed_position_wls(sats, ref_idx, base_arp)) return sol;
        full_reset = true;
        reconcile_states(sats, ref_idx, 0.0, is_fresh, ref_lost);
        if (!ekf_dd_update(sats, ref_idx, base_arp, ekf_slipped, cfg_.max_seed_code_rms_m)) { reset(); return sol; }
        bl_m = geom_range(x_[0], x_[1], x_[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        if (!std::isfinite(bl_m) || bl_m > cfg_.max_baseline_m) { reset(); return sol; }
        sd_clk_m = calc_med_sd_clk();
    }
    last_tow_sec_ = rover_tow_sec;
    prev_sd_clk_m_ = sd_clk_m;
    has_prev_sd_clk_ = true;

    const size_t m = active_prns_.size(), n = 3 + m;
    double pos[3] = { x_[0], x_[1], x_[2] };
    sol.float_sigma_3d_m = std::sqrt(std::max(0.0, P_[0] + P_[n + 1] + P_[2 * n + 2]));
    sol.status = RtkStatus::FLOAT;
    sol.ref_prn = ref_prn_;

    // Per-SV slip retention: clear only slipped/newly-added/absent PRNs unless global clear applies.
    std::array<bool, 33> present{};
    present[ref_prn_] = true;
    for (uint8_t p : active_prns_) present[p] = true;
    for (size_t p = 1; p <= 32; ++p) if (!present[p]) sv_fixed_[p] = false;

    std::vector<size_t> unslipped_idx;
    unslipped_idx.reserve(m);
    for (size_t i = 0; i < m; ++i) {
        if (is_fresh[i] || ekf_slipped[i]) sv_fixed_[active_prns_[i]] = false;
        else unslipped_idx.push_back(i);
    }
    if (ref_lost || full_reset || (in_fixed_ && !sv_fixed_[ref_prn_])) {
        fix_confirm_cnt_ = 0; in_fixed_ = false; sv_fixed_.fill(false);
    }
    size_t retained_fixed_sats = sv_fixed_[ref_prn_] ? 1U : 0U;
    for (size_t idx : unslipped_idx) if (sv_fixed_[active_prns_[idx]]) ++retained_fixed_sats;
    if (in_fixed_ && retained_fixed_sats < 5U) {
        fix_confirm_cnt_ = 0; in_fixed_ = false; sv_fixed_.fill(false);
    }

    if (static_cast<int>(sats.size()) < cfg_.min_sats_fix || m < 5U || unslipped_idx.size() < 4U) {
        fix_confirm_cnt_ = 0; in_fixed_ = false; sv_fixed_.fill(false);
    } else {
        std::vector<size_t> fix_idx;
        std::vector<double> fix_a, fix_Q, amb_el(m, 0.0);
        for (size_t i = 0; i < m; ++i)
            for (const auto& s : sats) if (s.prn == active_prns_[i]) { amb_el[i] = s.el_deg; break; }
        RtkLambdaResult fix_lam;
        bool ar_ok = false;
        double best_ratio = 0.0;
        auto try_sub = [&](const std::vector<size_t>& idx) -> bool {
            const size_t k = idx.size();
            std::vector<double> a_s(k, 0.0), Q_s(k * k, 0.0);
            for (size_t i = 0; i < k; ++i) {
                a_s[i] = x_[3 + idx[i]];
                for (size_t j = 0; j < k; ++j) Q_s[i * k + j] = P_[(3 + idx[i]) * n + (3 + idx[j])];
            }
            RtkLambdaResult res;
            if (!RtkLambda::resolve(a_s, Q_s, res)) return false;
            best_ratio = std::max(best_ratio, res.ratio);
            if (res.ratio < cfg_.ratio_threshold) return false;
            fix_idx = idx; fix_a = std::move(a_s); fix_Q = std::move(Q_s); fix_lam = std::move(res);
            return true;
        };
        ar_ok = try_sub(unslipped_idx);
        if (!ar_ok && in_fixed_) {
            std::vector<size_t> fixed_sub;
            for (size_t idx : unslipped_idx) if (sv_fixed_[active_prns_[idx]]) fixed_sub.push_back(idx);
            if (fixed_sub.size() >= 4U && fixed_sub.size() < unslipped_idx.size()) ar_ok = try_sub(fixed_sub);
        }
        if (!ar_ok && unslipped_idx.size() > 4U) {
            std::vector<size_t> ord = unslipped_idx;
            std::stable_sort(ord.begin(), ord.end(), [&](size_t a, size_t b) {
                if (sv_fixed_[active_prns_[a]] != sv_fixed_[active_prns_[b]])
                    return sv_fixed_[active_prns_[a]];
                return amb_el[a] > amb_el[b];
            });
            for (size_t sub_m = ord.size() - 1; sub_m >= 4U && !ar_ok; --sub_m)
                ar_ok = try_sub(std::vector<size_t>(ord.begin(), ord.begin() + static_cast<std::ptrdiff_t>(sub_m)));
        }
        if (ar_ok) {
            sol.ratio = fix_lam.ratio;
            const int need = std::max(cfg_.min_fix_hold_epochs, 1);
            fix_confirm_cnt_ = std::min(fix_confirm_cnt_ + 1, need);
            if (in_fixed_ || fix_confirm_cnt_ >= need) {
                const size_t fm = fix_idx.size();
                std::vector<double> Laa, da(fm, 0.0), w;
                if (chol_factor(fm, fix_Q, Laa)) {
                    for (size_t i = 0; i < fm; ++i) da[i] = fix_a[i] - fix_lam.z1[i];
                    chol_solve_vec(fm, Laa, da, w);
                    double tr_fix = 0.0;
                    for (size_t r = 0; r < 3; ++r) {
                        std::vector<double> qxa_r(fm, 0.0), qinv_qxa;
                        for (size_t c = 0; c < fm; ++c) {
                            qxa_r[c] = P_[r * n + (3 + fix_idx[c])];
                            pos[r] -= qxa_r[c] * w[c];
                        }
                        chol_solve_vec(fm, Laa, qxa_r, qinv_qxa);
                        double red = 0.0;
                        for (size_t c = 0; c < fm; ++c) red += qxa_r[c] * qinv_qxa[c];
                        tr_fix += std::max(0.0, P_[r * n + r] - red);
                    }
                    sol.fixed_sigma_3d_m = std::sqrt(tr_fix);
                    sol.status = RtkStatus::FIXED;
                    in_fixed_ = true;
                    sv_fixed_.fill(false);
                    sv_fixed_[ref_prn_] = true;
                    for (size_t idx : fix_idx) sv_fixed_[active_prns_[idx]] = true;
                } else {
                    fix_confirm_cnt_ = 0; in_fixed_ = false; sv_fixed_.fill(false);
                }
            }
        } else {
            sol.ratio = best_ratio; fix_confirm_cnt_ = 0; in_fixed_ = false; sv_fixed_.fill(false);
        }
    }

    sol.rover_ecef_m[0] = pos[0]; sol.rover_ecef_m[1] = pos[1]; sol.rover_ecef_m[2] = pos[2];
    EphemerisMath::ecef_to_lla(pos[0], pos[1], pos[2], sol.rover_lat_deg, sol.rover_lon_deg, sol.rover_alt_m);
    double base_lat = 0.0, base_lon = 0.0, base_alt = 0.0;
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                               base_lat, base_lon, base_alt);
    ecef_delta_to_enu(pos[0] - base_arp.ecef_x_m, pos[1] - base_arp.ecef_y_m, pos[2] - base_arp.ecef_z_m,
                      base_lat, base_lon, sol.baseline_enu_m);
    sol.valid = true;
    return sol;
}
