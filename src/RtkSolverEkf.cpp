#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
} // namespace

double RtkSolver::saastamoinen_tropo_m(double el_deg, double h_m) {
    if (el_deg < 2.0) return 0.0;
    const double h = std::clamp(h_m, -500.0, 15000.0);
    // Standard atmosphere (P0 = 1013.25 hPa, T0 = 288.15 K, RH = 50%)
    const double f     = 1.0 - 2.2557e-5 * h;
    const double p_hpa = 1013.25 * std::pow(f, 5.2568);
    const double t_k   = 288.15 - 0.0065 * h;
    const double e_hpa = 0.50 * 6.108 * std::exp((17.15 * t_k - 4684.0) / (t_k - 38.45));
    const double z_hyd = 0.0022768 * p_hpa;
    const double z_wet = 0.002277 * (1255.0 / t_k + 0.05) * e_hpa;
    const double el_rad = std::min(el_deg, 89.999) * DEG2RAD;
    const double sin_el = std::sin(el_rad);
    const double tan_el = std::tan(el_rad);
    const double map = 1.0 / (sin_el + 0.00143 / (tan_el + 0.0445));
    return (z_hyd + z_wet) * map;
}

RtkSolver::AtmoRef RtkSolver::make_atmo_ref(const MatchedSat& ref, const double rx[3],
                                            const RtcmBaseStation& base_arp) const {
    AtmoRef a{};
    EphemerisMath::ecef_to_lla(rx[0], rx[1], rx[2], a.r_lat, a.r_lon, a.r_alt);
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                               a.b_lat, a.b_lon, a.b_alt);
    double r_az = 0.0, r_el = 0.0, b_az = 0.0, b_el = 0.0;
    EphemerisMath::compute_az_el(ref.svr_x, ref.svr_y, ref.svr_z, rx[0], rx[1], rx[2],
                                 a.r_lat, a.r_lon, r_az, r_el);
    EphemerisMath::compute_az_el(ref.sv_x, ref.sv_y, ref.sv_z, base_arp.ecef_x_m,
                                 base_arp.ecef_y_m, base_arp.ecef_z_m,
                                 a.b_lat, a.b_lon, b_az, b_el);
    a.sd_tropo_ref = saastamoinen_tropo_m(r_el, a.r_alt) - saastamoinen_tropo_m(b_el, a.b_alt);
    if (iono_.isValid) {
        a.sd_iono_ref =
            EphemerisMath::klobuchar_iono_delay(a.r_lat, a.r_lon, r_az, r_el, cur_tow_sec_, iono_) -
            EphemerisMath::klobuchar_iono_delay(a.b_lat, a.b_lon, b_az, b_el, cur_tow_sec_, iono_);
    }
    return a;
}

void RtkSolver::compute_dd_atmo(const MatchedSat& s, const double rx[3],
                                const RtcmBaseStation& base_arp, const AtmoRef& aref,
                                double& dd_tropo, double& dd_iono) const {
    double r_az = 0.0, r_el = 0.0, b_az = 0.0, b_el = 0.0;
    EphemerisMath::compute_az_el(s.svr_x, s.svr_y, s.svr_z, rx[0], rx[1], rx[2],
                                 aref.r_lat, aref.r_lon, r_az, r_el);
    EphemerisMath::compute_az_el(s.sv_x, s.sv_y, s.sv_z, base_arp.ecef_x_m,
                                 base_arp.ecef_y_m, base_arp.ecef_z_m,
                                 aref.b_lat, aref.b_lon, b_az, b_el);
    const double sd_tropo = saastamoinen_tropo_m(r_el, aref.r_alt) -
                            saastamoinen_tropo_m(b_el, aref.b_alt);
    double sd_iono = 0.0;
    if (iono_.isValid) {
        sd_iono =
            EphemerisMath::klobuchar_iono_delay(aref.r_lat, aref.r_lon, r_az, r_el, cur_tow_sec_, iono_) -
            EphemerisMath::klobuchar_iono_delay(aref.b_lat, aref.b_lon, b_az, b_el, cur_tow_sec_, iono_);
    }
    dd_tropo = sd_tropo - aref.sd_tropo_ref;
    dd_iono  = sd_iono  - aref.sd_iono_ref;
}

void RtkSolver::reconcile_states(const std::vector<MatchedSat>& sats, size_t ref_idx, double dt_sec,
                                 std::vector<bool>& is_fresh, bool& ref_lost) {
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
    ref_lost = (!same_ref && !can_handoff);

    std::vector<double> T(n_new * n_old, 0.0);
    for (size_t i = 0; i < 3; ++i) T[i * n_old + i] = 1.0;

    std::vector<uint8_t> new_prns;
    is_fresh.assign(m_new, false);
    std::vector<double> fresh_val(m_new, 0.0);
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
                } else {
                    is_fresh[k] = true;
                }
            }
        } else {
            is_fresh[k] = true;
        }
        if (is_fresh[k]) {
            fresh_val[k] = (s.sd_cp_cyc - ref.sd_cp_cyc) - (s.sd_pr_m - ref.sd_pr_m) / L1_LAMBDA_M;
        }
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
                              const RtcmBaseStation& base_arp, std::vector<bool>& ekf_slipped,
                              double max_code_rms) {
    const size_t m = active_prns_.size();
    const size_t n = 3 + m;
    const size_t p = 2 * m;
    ekf_slipped.assign(m, false);
    std::vector<double> H(p * n, 0.0), v(p, 0.0), R(p * p, 0.0);

    const auto& ref = sats[ref_idx];
    const double rr_ref = geom_range(ref.svr_x, ref.svr_y, ref.svr_z, x_[0], x_[1], x_[2]);
    const double rb_ref = geom_range(ref.sv_x, ref.sv_y, ref.sv_z,
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
    const double ur[3]  = { (ref.svr_x - x_[0]) / rr_ref,
                            (ref.svr_y - x_[1]) / rr_ref,
                            (ref.svr_z - x_[2]) / rr_ref };
    const AtmoRef aref  = make_atmo_ref(ref, x_.data(), base_arp);
    const double bl_km  = std::min(50.0, std::max(0.0,
        geom_range(x_[0], x_[1], x_[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m) * 1e-3));
    auto iono_var = [&](double el_deg) {
        const double sig = cfg_.baseline_iono_ppm * 1e-3 * bl_km / std::max(std::sin(el_deg * DEG2RAD), 0.25);
        return sig * sig;
    };
    const double vp_ref = sd_var(cfg_.code_sigma_m, ref.el_deg);
    const double vl_ref = sd_var(cfg_.carrier_sigma_m, ref.el_deg);
    const double p_amb  = cfg_.init_amb_sigma_cyc * cfg_.init_amb_sigma_cyc;

    size_t k = 0;
    double code_ss = 0.0;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (i == ref_idx) continue;
        const auto& s = sats[i];
        const double rr = geom_range(s.svr_x, s.svr_y, s.svr_z, x_[0], x_[1], x_[2]);
        const double rb = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        const double dd_geom = (rr - rb) - (rr_ref - rb_ref);
        double dd_tropo = 0.0, dd_iono = 0.0;
        compute_dd_atmo(s, x_.data(), base_arp, aref, dd_tropo, dd_iono);
        const double dd_code_model = dd_geom + dd_tropo + dd_iono;
        const double dd_cp_model   = dd_geom + dd_tropo - dd_iono;
        const double h0 = ur[0] - (s.svr_x - x_[0]) / rr;
        const double h1 = ur[1] - (s.svr_y - x_[1]) / rr;
        const double h2 = ur[2] - (s.svr_z - x_[2]) / rr;

        H[k * n + 0] = h0; H[k * n + 1] = h1; H[k * n + 2] = h2;
        v[k] = (s.sd_pr_m - ref.sd_pr_m) - dd_code_model;
        if (!std::isfinite(v[k]) || std::fabs(v[k]) > cfg_.max_dd_code_innov_m) return false;
        code_ss += v[k] * v[k];

        const size_t rk = m + k;
        H[rk * n + 0] = h0; H[rk * n + 1] = h1; H[rk * n + 2] = h2;
        H[rk * n + (3 + k)] = L1_LAMBDA_M;
        double cp_v = L1_LAMBDA_M * (s.sd_cp_cyc - ref.sd_cp_cyc) - (dd_cp_model + L1_LAMBDA_M * x_[3 + k]);
        if (!std::isfinite(cp_v)) return false;
        if (std::fabs(cp_v) > 2.5) {
            const size_t idx = 3 + k;
            x_[idx] = (s.sd_cp_cyc - ref.sd_cp_cyc) - dd_cp_model / L1_LAMBDA_M;
            for (size_t j = 0; j < n; ++j) { P_[idx * n + j] = 0.0; P_[j * n + idx] = 0.0; }
            P_[idx * n + idx] = p_amb;
            cp_v = 0.0;
            ekf_slipped[k] = true;
            last_sv_slip_[s.prn] = true;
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
