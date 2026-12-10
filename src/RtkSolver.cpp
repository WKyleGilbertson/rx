#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include "RtkLambda.hpp"
#include <algorithm>
#include <cmath>

namespace {

constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

void ecef_delta_to_enu(double dx, double dy, double dz, double ref_lat_deg, double ref_lon_deg, double enu[3]) {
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
    prev_sd_clk_m_ = 0.0; clk_wrap_sec_ = 0.0; has_prev_sd_clk_ = false;
    active_prns_.clear(); x_.clear(); P_.clear();
    prev_base_lock_.fill(0); has_prev_base_lock_.fill(false); has_prev_sv_pos_.fill(false);
}

bool RtkSolver::chol_factor(size_t n, const std::vector<double>& A, std::vector<double>& L) {
    L.assign(n * n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            double s = 0.5 * (A[i * n + j] + A[j * n + i]);
            for (size_t k = 0; k < j; ++k) s -= L[i * n + k] * L[j * n + k];
            if (i == j) { if (!std::isfinite(s) || s <= 1e-15) return false; L[i * n + j] = std::sqrt(s); }
            else L[i * n + j] = s / L[j * n + j];
        }
    }
    return true;
}

void RtkSolver::chol_solve_vec(size_t n, const std::vector<double>& L,
                               const std::vector<double>& b, std::vector<double>& x) {
    std::vector<double> y(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double s = b[i]; for (size_t k = 0; k < i; ++k) s -= L[i * n + k] * y[k];
        y[i] = s / L[i * n + i];
    }
    x.assign(n, 0.0);
    for (size_t i = n; i-- > 0;) {
        double s = y[i]; for (size_t k = i + 1; k < n; ++k) s -= L[k * n + i] * x[k];
        x[i] = s / L[i * n + i];
    }
}

double RtkSolver::geom_range(double sx, double sy, double sz, double rx, double ry, double rz) {
    const double dx = sx - rx, dy = sy - ry, dz = sz - rz;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double RtkSolver::sd_var(double sigma0, double el_deg) {
    const double s = std::max(std::sin(el_deg * DEG2RAD), 0.1);
    return sigma0 * sigma0 * (1.0 + 1.0 / (s * s));
}

std::vector<RtkSatState> RtkSolver::compute_sat_states(
    double rx_tow_sec, const std::vector<Ephemeris>& eph_list,
    const RtcmBaseStation& base_arp, const RtcmEpoch& base_epoch) {
    std::vector<RtkSatState> out;
    double base_lat = 0.0, base_lon = 0.0, base_alt = 0.0;
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m, base_lat, base_lon, base_alt);
    for (const auto& e : eph_list) {
        if (!e.isValid || e.prn < 1 || e.prn > 32) continue;
        double flight = 0.075;
        for (const auto& b : base_epoch.obs) {
            if (b.prn == static_cast<uint8_t>(e.prn) && b.signal_id == RtcmDecoder::GPS_SIG_L1_CA &&
                b.pseudorange_m > 1.5e7 && b.pseudorange_m < 3.5e7) {
                flight = b.pseudorange_m / EphemerisMath::C_MPS; break;
            }
        }
        double sx = 0.0, sy = 0.0, sz = 0.0, clk = 0.0, az = 0.0;
        EphemerisMath::compute_sat_pos_clock(e, rx_tow_sec - flight, sx, sy, sz, clk);
        const double th = EphemerisMath::OMEGA_E_DOT * flight, ct = std::cos(th), st = std::sin(th);
        RtkSatState st_sv{ static_cast<uint8_t>(e.prn), sx * ct + sy * st, -sx * st + sy * ct, sz, 0.0, true };
        EphemerisMath::compute_az_el(st_sv.ecef_x_m, st_sv.ecef_y_m, st_sv.ecef_z_m,
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m, base_lat, base_lon, az, st_sv.el_deg);
        out.push_back(st_sv);
    }
    return out;
}

size_t RtkSolver::select_ref_idx(const std::vector<MatchedSat>& sats) {
    size_t ref_idx = 0; double best_el = -1.0;
    for (size_t i = 0; i < sats.size(); ++i)
        if (!sats[i].slip && sats[i].el_deg > best_el) { best_el = sats[i].el_deg; ref_idx = i; }
    if (best_el < 0.0)
        for (size_t i = 0; i < sats.size(); ++i)
            if (sats[i].el_deg > best_el) { best_el = sats[i].el_deg; ref_idx = i; }
    return ref_idx;
}

void RtkSolver::screen_code_outliers(std::vector<MatchedSat>& sats,
                                     const RtcmBaseStation& base_arp) const {
    if (sats.size() < 4U) return;
    auto calc_res = [&](const double* rx) {
        std::vector<double> res(sats.size(), 0.0);
        for (size_t i = 0; i < sats.size(); ++i) {
            const auto& s = sats[i];
            const double sd_g = rx ? (geom_range(s.sv_x, s.sv_y, s.sv_z, rx[0], rx[1], rx[2]) -
                geom_range(s.sv_x, s.sv_y, s.sv_z, base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m)) : 0.0;
            res[i] = s.sd_pr_m - sd_g;
        }
        return res;
    };
    auto pick_anchor = [&](const std::vector<double>& res) {
        size_t best_i = 0, best_cnt = 0; double best_el = -1.0;
        for (size_t i = 0; i < res.size(); ++i) {
            if (!std::isfinite(res[i])) continue;
            size_t cnt = 0;
            for (double v : res) if (std::isfinite(v) && std::fabs(v - res[i]) <= 50000.0) ++cnt;
            if (cnt > best_cnt || (cnt == best_cnt && sats[i].el_deg > best_el)) {
                best_cnt = cnt; best_el = sats[i].el_deg; best_i = i;
            }
        }
        return best_cnt > 0 ? res[best_i] : 0.0;
    };

    std::vector<double> sd_res = calc_res(initialized_ ? x_.data() : nullptr);
    double anchor = pick_anchor(sd_res);
    constexpr double MS_M = 0.001 * EphemerisMath::C_MPS;
    std::vector<bool> healed(sats.size(), false);
    for (size_t i = 0; i < sats.size(); ++i) {
        if (!std::isfinite(sd_res[i])) continue;
        const double diff = sd_res[i] - anchor;
        if (std::fabs(diff) > 10.5 * MS_M) continue;
        const long long k = std::llround(diff / MS_M);
        if (k != 0 && k >= -10 && k <= 10 &&
            std::fabs(diff - static_cast<double>(k) * MS_M) < cfg_.max_baseline_m) {
            const double shift = static_cast<double>(k) * MS_M;
            sats[i].sd_pr_m -= shift; sd_res[i] -= shift; healed[i] = true;
        }
    }

    bool geom_known = initialized_;
    if (!initialized_) {
        std::vector<MatchedSat> raw_in, all_in;
        for (size_t i = 0; i < sats.size(); ++i) {
            if (!std::isfinite(sd_res[i]) || std::fabs(sd_res[i] - anchor) > cfg_.max_dd_code_res_m) continue;
            all_in.push_back(sats[i]);
            if (!healed[i]) raw_in.push_back(sats[i]);
        }
        const auto& ws = (raw_in.size() >= 4U) ? raw_in : all_in;
        double approx_rx[3] = { 0.0, 0.0, 0.0 };
        if (ws.size() >= 4U && solve_dd_code_wls(ws, select_ref_idx(ws), base_arp, approx_rx)) {
            sd_res = calc_res(approx_rx); anchor = pick_anchor(sd_res); geom_known = true;
        }
    }

    std::vector<MatchedSat> clean; std::vector<double> clean_res;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (!std::isfinite(sd_res[i])) continue;
        const double r_err = std::fabs(sd_res[i] - anchor);
        if (healed[i] && (!geom_known || r_err > 1000.0)) continue;
        if (r_err <= cfg_.max_dd_code_res_m) { clean.push_back(sats[i]); clean_res.push_back(sd_res[i]); }
    }
    if (clean.size() >= 4U) {
        const size_t ref_i = select_ref_idx(clean);
        const double ref_res = clean_res[ref_i];
        std::vector<MatchedSat> dd_clean;
        for (size_t i = 0; i < clean.size(); ++i)
            if (i == ref_i || std::fabs(clean_res[i] - ref_res) <= cfg_.max_dd_code_res_m)
                dd_clean.push_back(clean[i]);
        clean = std::move(dd_clean);
    }
    sats = std::move(clean);
}

RtkSolution RtkSolver::process_epoch(double rover_tow_sec,
                                     const std::vector<RtkRoverObs>& rover_obs,
                                     const RtcmEpoch& base_epoch,
                                     const RtcmBaseStation& base_arp,
                                     const std::vector<RtkSatState>& sat_states) {
    RtkSolution sol;
    sol.tow_sec = rover_tow_sec;
    if (!base_arp.valid || !base_epoch.valid) return sol;

    const double dt_align = EphemerisMath::wrap_week_crossover(rover_tow_sec - base_epoch.tow_sec);
    if (std::fabs(dt_align) > cfg_.max_age_diff_sec) return sol;

    last_sv_status_.fill(RtkSvDrop::OUTLIER); last_sv_slip_.fill(false);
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
        prev_base_lock_[r.prn] = bo->lock_time_ind; has_prev_base_lock_[r.prn] = true;
        const bool slip = r.cycle_slip || base_drop;
        last_sv_slip_[r.prn] = slip;
        sats.push_back(MatchedSat{ r.prn, r.pseudorange_m - bo->pseudorange_m,
            r.carrier_phase_cyc - bo->carrier_phase_cycles, sv->ecef_x_m, sv->ecef_y_m, sv->ecef_z_m,
            sv->el_deg, slip });
    }

    screen_code_outliers(sats, base_arp);
    for (const auto& s : sats) last_sv_status_[s.prn] = RtkSvDrop::KEPT;
    sol.num_common_sv = static_cast<int>(sats.size());
    if (sats.size() < 4U) return sol;

    const size_t ref_idx = select_ref_idx(sats);
    const double dt_epoch = (last_tow_sec_ >= 0.0)
                            ? std::max(0.0, EphemerisMath::wrap_week_crossover(rover_tow_sec - last_tow_sec_))
                            : 0.0;
    if (!initialized_ && !seed_position_wls(sats, ref_idx, base_arp)) return sol;
    std::vector<double> sd_clks; sd_clks.reserve(sats.size());
    for (const auto& s : sats) {
        const double sd_g = geom_range(s.sv_x, s.sv_y, s.sv_z, x_[0], x_[1], x_[2]) -
                            geom_range(s.sv_x, s.sv_y, s.sv_z, base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        sd_clks.push_back(s.sd_pr_m - sd_g);
    }
    std::sort(sd_clks.begin(), sd_clks.end());
    const double sd_clk_m = sd_clks[sd_clks.size() / 2U];
    if (has_prev_sd_clk_ && std::fabs(sd_clk_m - prev_sd_clk_m_) > 150000.0) {
        constexpr double MS_M = 0.001 * EphemerisMath::C_MPS;
        clk_wrap_sec_ += static_cast<double>(std::llround((sd_clk_m - prev_sd_clk_m_) / MS_M)) * 0.001;
        for (auto& s : sats) { s.slip = true; last_sv_slip_[s.prn] = true; }
    }
    if (dt_epoch > 0.05 && std::fabs(clk_wrap_sec_) > 1e-6) {
        for (auto& s : sats) {
            if (!has_prev_sv_pos_[s.prn]) continue;
            const auto& pp = prev_sv_pos_[s.prn];
            const double rdot = (geom_range(s.sv_x, s.sv_y, s.sv_z, x_[0], x_[1], x_[2]) -
                                 geom_range(pp[0], pp[1], pp[2], x_[0], x_[1], x_[2])) / dt_epoch;
            s.sd_cp_cyc += rdot * clk_wrap_sec_ / L1_LAMBDA_M;
        }
    }
    reconcile_states(sats, ref_idx, dt_epoch);
    if (!ekf_dd_update(sats, ref_idx, base_arp)) return sol;
    const double float_bl_m = geom_range(x_[0], x_[1], x_[2],
                                         base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
    if (!std::isfinite(float_bl_m) || float_bl_m > cfg_.max_baseline_m) { reset(); return sol; }
    last_tow_sec_ = rover_tow_sec; prev_sd_clk_m_ = sd_clk_m; has_prev_sd_clk_ = true;
    for (const auto& s : sats) { prev_sv_pos_[s.prn] = {s.sv_x, s.sv_y, s.sv_z}; has_prev_sv_pos_[s.prn] = true; }

    const size_t m = active_prns_.size(), n = 3 + m;
    double pos[3] = { x_[0], x_[1], x_[2] };
    sol.float_sigma_3d_m = std::sqrt(std::max(0.0, P_[0] + P_[n + 1] + P_[2 * n + 2]));
    sol.status = RtkStatus::FLOAT; sol.ref_prn = ref_prn_;
    if (static_cast<int>(sats.size()) >= cfg_.min_sats_fix && m >= 4U) {
        std::vector<double> a_flt(m, 0.0), Q_aa(m * m, 0.0);
        for (size_t i = 0; i < m; ++i) {
            a_flt[i] = x_[3 + i];
            for (size_t j = 0; j < m; ++j) Q_aa[i * m + j] = P_[(3 + i) * n + (3 + j)];
        }
        RtkLambdaResult lam;
        if (RtkLambda::resolve(a_flt, Q_aa, lam)) {
            sol.ratio = lam.ratio;
            if (lam.ratio >= cfg_.ratio_threshold) {
                std::vector<double> Laa, da(m, 0.0), w;
                if (chol_factor(m, Q_aa, Laa)) {
                    for (size_t i = 0; i < m; ++i) da[i] = a_flt[i] - lam.z1[i];
                    chol_solve_vec(m, Laa, da, w);
                    for (size_t r = 0; r < 3; ++r)
                        for (size_t c = 0; c < m; ++c) pos[r] -= P_[r * n + (3 + c)] * w[c];
                    double tr_fix = 0.0;
                    for (size_t r = 0; r < 3; ++r) {
                        std::vector<double> qxa_r(m, 0.0), qinv_qxa;
                        for (size_t c = 0; c < m; ++c) qxa_r[c] = P_[r * n + (3 + c)];
                        chol_solve_vec(m, Laa, qxa_r, qinv_qxa);
                        double red = 0.0;
                        for (size_t c = 0; c < m; ++c) red += qxa_r[c] * qinv_qxa[c];
                        tr_fix += std::max(0.0, P_[r * n + r] - red);
                    }
                    sol.fixed_sigma_3d_m = std::sqrt(tr_fix); sol.status = RtkStatus::FIXED;
                }
            }
        }
    }
    sol.rover_ecef_m[0] = pos[0]; sol.rover_ecef_m[1] = pos[1]; sol.rover_ecef_m[2] = pos[2];
    EphemerisMath::ecef_to_lla(pos[0], pos[1], pos[2], sol.rover_lat_deg, sol.rover_lon_deg, sol.rover_alt_m);
    double base_lat = 0.0, base_lon = 0.0, base_alt = 0.0;
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m, base_lat, base_lon, base_alt);
    ecef_delta_to_enu(pos[0] - base_arp.ecef_x_m, pos[1] - base_arp.ecef_y_m, pos[2] - base_arp.ecef_z_m,
                      base_lat, base_lon, sol.baseline_enu_m);
    sol.valid = true; return sol;
}
