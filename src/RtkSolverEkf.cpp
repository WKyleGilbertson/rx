#include "RtkSolver.hpp"
#include <algorithm>
#include <cmath>

bool RtkSolver::solve_dd_code_wls(const std::vector<MatchedSat>& sats, size_t ref_idx,
                                  const RtcmBaseStation& base_arp, double rx[3]) const {
    const size_t m = sats.size() - 1;
    if (m < 3) return false;
    rx[0] = base_arp.ecef_x_m; rx[1] = base_arp.ecef_y_m; rx[2] = base_arp.ecef_z_m;
    const auto& ref = sats[ref_idx];
    const double rho_b_ref = geom_range(ref.sv_x, ref.sv_y, ref.sv_z,
                                        base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
    for (int iter = 0; iter < 6; ++iter) {
        std::vector<double> H(m * 3, 0.0), v(m, 0.0), R(m * m, 0.0);
        const double rho_r_ref = geom_range(ref.svr_x, ref.svr_y, ref.svr_z, rx[0], rx[1], rx[2]);
        const double ur[3] = { (ref.svr_x - rx[0]) / rho_r_ref,
                               (ref.svr_y - rx[1]) / rho_r_ref,
                               (ref.svr_z - rx[2]) / rho_r_ref };
        const double vq = sd_var(cfg_.code_sigma_m, ref.el_deg);
        size_t row = 0;
        for (size_t i = 0; i < sats.size(); ++i) {
            if (i == ref_idx) continue;
            const auto& s = sats[i];
            const double rho_r = geom_range(s.svr_x, s.svr_y, s.svr_z, rx[0], rx[1], rx[2]);
            const double rho_b = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                            base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
            H[row * 3 + 0] = ur[0] - (s.svr_x - rx[0]) / rho_r;
            H[row * 3 + 1] = ur[1] - (s.svr_y - rx[1]) / rho_r;
            H[row * 3 + 2] = ur[2] - (s.svr_z - rx[2]) / rho_r;
            v[row] = (s.sd_pr_m - ref.sd_pr_m) - ((rho_r - rho_b) - (rho_r_ref - rho_b_ref));
            for (size_t c = 0; c < m; ++c) R[row * m + c] = vq;
            R[row * m + row] += sd_var(cfg_.code_sigma_m, s.el_deg);
            ++row;
        }
        std::vector<double> Lr, Rinv_v, N(9, 0.0), rhs(3, 0.0), dx;
        if (!chol_factor(m, R, Lr)) return false;
        chol_solve_vec(m, Lr, v, Rinv_v);
        for (size_t col = 0; col < 3; ++col) {
            std::vector<double> hcol(m, 0.0), rinv_h;
            for (size_t r = 0; r < m; ++r) hcol[r] = H[r * 3 + col];
            chol_solve_vec(m, Lr, hcol, rinv_h);
            for (size_t r = 0; r < m; ++r) {
                rhs[col] += H[r * 3 + col] * Rinv_v[r];
                for (size_t c2 = 0; c2 < 3; ++c2) N[col * 3 + c2] += H[r * 3 + c2] * rinv_h[r];
            }
        }
        std::vector<double> Ln;
        if (!chol_factor(3, N, Ln)) return false;
        chol_solve_vec(3, Ln, rhs, dx);
        if (!std::isfinite(dx[0]) || !std::isfinite(dx[1]) || !std::isfinite(dx[2])) return false;
        rx[0] += dx[0]; rx[1] += dx[1]; rx[2] += dx[2];
        if (dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2] < 1e-6) break;
    }
    const double bdx = rx[0] - base_arp.ecef_x_m;
    const double bdy = rx[1] - base_arp.ecef_y_m;
    const double bdz = rx[2] - base_arp.ecef_z_m;
    const double bl_m = std::sqrt(bdx * bdx + bdy * bdy + bdz * bdz);
    return std::isfinite(bl_m) && bl_m < cfg_.max_baseline_m;
}

bool RtkSolver::seed_position_wls(const std::vector<MatchedSat>& sats, size_t ref_idx,
                                  const RtcmBaseStation& base_arp) {
    double rx[3] = { 0.0, 0.0, 0.0 };
    if (!solve_dd_code_wls(sats, ref_idx, base_arp, rx)) return false;
    const size_t m = sats.size() - 1;
    const auto& ref = sats[ref_idx];
    const double rho_b_ref = geom_range(ref.sv_x, ref.sv_y, ref.sv_z,
                                        base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);

    const double rho_r_ref = geom_range(ref.svr_x, ref.svr_y, ref.svr_z, rx[0], rx[1], rx[2]);
    double ss = 0.0;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (i == ref_idx) continue;
        const auto& s = sats[i];
        const double rho_r = geom_range(s.svr_x, s.svr_y, s.svr_z, rx[0], rx[1], rx[2]);
        const double rho_b = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                        base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        const double res = (s.sd_pr_m - ref.sd_pr_m) - ((rho_r - rho_b) - (rho_r_ref - rho_b_ref));
        ss += res * res;
    }
    const double rms_m = std::sqrt(ss / static_cast<double>(m));
    if (!std::isfinite(rms_m) || rms_m >= cfg_.max_seed_code_rms_m) return false;

    x_.assign(3, 0.0);
    x_[0] = rx[0]; x_[1] = rx[1]; x_[2] = rx[2];
    P_.assign(9, 0.0);
    const double p0 = cfg_.init_pos_sigma_m * cfg_.init_pos_sigma_m;
    P_[0] = p0; P_[4] = p0; P_[8] = p0;
    active_prns_.clear();
    initialized_ = true;
    return true;
}

void RtkSolver::reconcile_states(const std::vector<MatchedSat>& sats, size_t ref_idx, double dt_sec) {
    const auto& ref = sats[ref_idx];
    const uint8_t new_ref = ref.prn;
    const size_t n_old = x_.size();
    const size_t m_new = sats.size() - 1;
    const size_t n_new = 3 + m_new;

    auto find_old_col = [&](uint8_t prn) -> int {
        for (size_t i = 0; i < active_prns_.size(); ++i)
            if (active_prns_[i] == prn) return static_cast<int>(3 + i);
        return -1;
    };

    const bool same_ref = (ref_prn_ == new_ref && !ref.slip);
    const int new_ref_old_col = (!same_ref && !ref.slip) ? find_old_col(new_ref) : -1;
    const bool can_handoff = (new_ref_old_col >= 0);

    std::vector<double> T(n_new * n_old, 0.0);
    for (size_t i = 0; i < 3; ++i) T[i * n_old + i] = 1.0;

    std::vector<uint8_t> new_prns;
    std::vector<bool>    is_fresh(m_new, false);
    std::vector<double>  fresh_val(m_new, 0.0);
    new_prns.reserve(m_new);

    size_t k = 0;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (i == ref_idx) continue;
        const auto& s = sats[i];
        new_prns.push_back(s.prn);
        const size_t row = 3 + k;
        if (!s.slip && same_ref) {
            const int oc = find_old_col(s.prn);
            if (oc >= 0) T[row * n_old + static_cast<size_t>(oc)] = 1.0;
            else         is_fresh[k] = true;
        } else if (!s.slip && can_handoff) {
            if (s.prn == ref_prn_) {
                T[row * n_old + static_cast<size_t>(new_ref_old_col)] = -1.0;
            } else {
                const int oc = find_old_col(s.prn);
                if (oc >= 0) {
                    T[row * n_old + static_cast<size_t>(oc)]              =  1.0;
                    T[row * n_old + static_cast<size_t>(new_ref_old_col)] = -1.0;
                } else is_fresh[k] = true;
            }
        } else is_fresh[k] = true;
        if (is_fresh[k]) fresh_val[k] = (s.sd_cp_cyc - ref.sd_cp_cyc) - (s.sd_pr_m - ref.sd_pr_m) / L1_LAMBDA_M;
        ++k;
    }

    std::vector<double> x_new(n_new, 0.0), TP(n_new * n_old, 0.0), P_new(n_new * n_new, 0.0);
    for (size_t r = 0; r < n_new; ++r) {
        for (size_t c = 0; c < n_old; ++c) x_new[r] += T[r * n_old + c] * x_[c];
        for (size_t c = 0; c < n_old; ++c) {
            double s = 0.0;
            for (size_t t = 0; t < n_old; ++t) s += T[r * n_old + t] * P_[t * n_old + c];
            TP[r * n_old + c] = s;
        }
    }
    for (size_t r = 0; r < n_new; ++r) {
        for (size_t c = 0; c <= r; ++c) {
            double s = 0.0;
            for (size_t t = 0; t < n_old; ++t) s += TP[r * n_old + t] * T[c * n_old + t];
            P_new[r * n_new + c] = s;
            P_new[c * n_new + r] = s;
        }
    }

    const double q_pos = cfg_.pos_process_noise_mps * cfg_.pos_process_noise_mps * std::max(dt_sec, 0.0);
    for (size_t i = 0; i < 3; ++i) P_new[i * n_new + i] += q_pos;
    const double p_amb = cfg_.init_amb_sigma_cyc * cfg_.init_amb_sigma_cyc;
    for (size_t j = 0; j < m_new; ++j) {
        if (is_fresh[j]) {
            x_new[3 + j] = fresh_val[j];
            P_new[(3 + j) * n_new + (3 + j)] = p_amb;
        }
    }

    x_           = std::move(x_new);
    P_           = std::move(P_new);
    active_prns_ = std::move(new_prns);
    ref_prn_     = new_ref;
}

bool RtkSolver::ekf_dd_update(const std::vector<MatchedSat>& sats, size_t ref_idx,
                              const RtcmBaseStation& base_arp, bool& had_slip, double max_code_rms) {
    had_slip = false;
    const size_t m = active_prns_.size();
    const size_t n = 3 + m;
    const size_t p = 2 * m;
    std::vector<double> H(p * n, 0.0), v(p, 0.0), R(p * p, 0.0);

    const auto& ref = sats[ref_idx];
    const double rr_ref = geom_range(ref.svr_x, ref.svr_y, ref.svr_z, x_[0], x_[1], x_[2]);
    const double rb_ref = geom_range(ref.sv_x, ref.sv_y, ref.sv_z,
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
    const double ur[3]  = { (ref.svr_x - x_[0]) / rr_ref,
                            (ref.svr_y - x_[1]) / rr_ref,
                            (ref.svr_z - x_[2]) / rr_ref };
    const double bl_km  = std::min(50.0, std::max(0.0,
        geom_range(x_[0], x_[1], x_[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m) * 1e-3));
    auto iono_var = [&](double el_deg) {
        constexpr double D2R = 3.14159265358979323846 / 180.0;
        const double sig = cfg_.baseline_iono_ppm * 1e-3 * bl_km / std::max(std::sin(el_deg * D2R), 0.25);
        return sig * sig;
    };
    const double vp_ref = sd_var(cfg_.code_sigma_m, ref.el_deg);
    const double vl_ref = sd_var(cfg_.carrier_sigma_m, ref.el_deg);
    const double p_amb  = cfg_.init_amb_sigma_cyc * cfg_.init_amb_sigma_cyc;

    size_t k = 0; double code_ss = 0.0;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (i == ref_idx) continue;
        const auto& s = sats[i];
        const double rr = geom_range(s.svr_x, s.svr_y, s.svr_z, x_[0], x_[1], x_[2]);
        const double rb = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        const double dd_geom = (rr - rb) - (rr_ref - rb_ref);
        const double h0 = ur[0] - (s.svr_x - x_[0]) / rr;
        const double h1 = ur[1] - (s.svr_y - x_[1]) / rr;
        const double h2 = ur[2] - (s.svr_z - x_[2]) / rr;

        H[k * n + 0] = h0; H[k * n + 1] = h1; H[k * n + 2] = h2;
        v[k] = (s.sd_pr_m - ref.sd_pr_m) - dd_geom;
        if (!std::isfinite(v[k]) || std::fabs(v[k]) > cfg_.max_dd_code_innov_m) return false;
        code_ss += v[k] * v[k];

        const size_t rk = m + k;
        H[rk * n + 0] = h0; H[rk * n + 1] = h1; H[rk * n + 2] = h2;
        H[rk * n + (3 + k)] = L1_LAMBDA_M;
        double cp_v = L1_LAMBDA_M * (s.sd_cp_cyc - ref.sd_cp_cyc) - (dd_geom + L1_LAMBDA_M * x_[3 + k]);
        if (!std::isfinite(cp_v)) return false;
        if (std::fabs(cp_v) > 2.5) {
            const size_t idx = 3 + k;
            x_[idx] = (s.sd_cp_cyc - ref.sd_cp_cyc) - dd_geom / L1_LAMBDA_M;
            for (size_t j = 0; j < n; ++j) { P_[idx * n + j] = 0.0; P_[j * n + idx] = 0.0; }
            P_[idx * n + idx] = p_amb;
            cp_v = 0.0; had_slip = true;
        }
        v[rk] = cp_v;

        const double vi_s = iono_var(s.el_deg);
        for (size_t j = 0; j < m; ++j) { R[k * p + j] = vp_ref; R[rk * p + (m + j)] = vl_ref; }
        R[k * p + k]   += sd_var(cfg_.code_sigma_m, s.el_deg) + 4.0 * vi_s;
        R[rk * p + rk] += sd_var(cfg_.carrier_sigma_m, s.el_deg) + vi_s;
        ++k;
    }
    if (m > 0U && std::sqrt(code_ss / static_cast<double>(m)) > max_code_rms) return false;

    std::vector<double> HP(p * n, 0.0), S = R;
    for (size_t r = 0; r < p; ++r) {
        for (size_t c = 0; c < n; ++c) {
            double acc = 0.0;
            for (size_t t = 0; t < n; ++t) acc += H[r * n + t] * P_[t * n + c];
            HP[r * n + c] = acc;
        }
    }
    for (size_t r = 0; r < p; ++r) {
        for (size_t c = 0; c <= r; ++c) {
            double acc = 0.0;
            for (size_t t = 0; t < n; ++t) acc += HP[r * n + t] * H[c * n + t];
            S[r * p + c] += acc;
            if (r != c) S[c * p + r] = S[r * p + c];
        }
    }

    std::vector<double> Ls;
    if (!chol_factor(p, S, Ls)) return false;

    std::vector<double> K(n * p, 0.0), hp_col(p, 0.0), kt_col;
    for (size_t col = 0; col < n; ++col) {
        for (size_t r = 0; r < p; ++r) hp_col[r] = HP[r * n + col];
        chol_solve_vec(p, Ls, hp_col, kt_col);
        for (size_t r = 0; r < p; ++r) K[col * p + r] = kt_col[r];
    }

    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j < p; ++j) x_[i] += K[i * p + j] * v[j];

    // Joseph covariance update: P = (I - K*H)*P*(I - K*H)^T + K*R*K^T
    std::vector<double> IKH(n * n, 0.0), A(n * n, 0.0), KR(n * p, 0.0), Pn(n * n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        IKH[i * n + i] = 1.0;
        for (size_t j = 0; j < n; ++j)
            for (size_t t = 0; t < p; ++t) IKH[i * n + j] -= K[i * p + t] * H[t * n + j];
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j)
            for (size_t t = 0; t < n; ++t) A[i * n + j] += IKH[i * n + t] * P_[t * n + j];
        for (size_t j = 0; j < p; ++j)
            for (size_t t = 0; t < p; ++t) KR[i * p + j] += K[i * p + t] * R[t * p + j];
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            double acc = 0.0;
            for (size_t t = 0; t < n; ++t) acc += A[i * n + t] * IKH[j * n + t];
            for (size_t t = 0; t < p; ++t) acc += KR[i * p + t] * K[j * p + t];
            Pn[i * n + j] = acc; Pn[j * n + i] = acc;
        }
    }
    P_ = std::move(Pn);
    return true;
}
