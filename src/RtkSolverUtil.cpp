#include "RtkSolver.hpp"
#include "EphemerisMath.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
} // namespace

bool RtkSolver::chol_factor(size_t n, const std::vector<double>& A, std::vector<double>& L) {
    L.assign(n * n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            double s = 0.5 * (A[i * n + j] + A[j * n + i]);
            for (size_t k = 0; k < j; ++k) s -= L[i * n + k] * L[j * n + k];
            if (i == j) {
                if (!std::isfinite(s) || s <= 1e-15) return false;
                L[i * n + j] = std::sqrt(s);
            } else {
                L[i * n + j] = s / L[j * n + j];
            }
        }
    }
    return true;
}

void RtkSolver::chol_solve_vec(size_t n, const std::vector<double>& L,
                               const std::vector<double>& b, std::vector<double>& x) {
    std::vector<double> y(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double s = b[i];
        for (size_t k = 0; k < i; ++k) s -= L[i * n + k] * y[k];
        y[i] = s / L[i * n + i];
    }
    x.assign(n, 0.0);
    for (size_t i = n; i-- > 0;) {
        double s = y[i];
        for (size_t k = i + 1; k < n; ++k) s -= L[k * n + i] * x[k];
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
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                               base_lat, base_lon, base_alt);
    for (const auto& e : eph_list) {
        if (!e.isValid || e.prn < 1 || e.prn > 32) continue;
        double flight = 0.075;
        for (const auto& b : base_epoch.obs) {
            if (b.prn == static_cast<uint8_t>(e.prn) && b.signal_id == RtcmDecoder::GPS_SIG_L1_CA &&
                b.pseudorange_m > 1.5e7 && b.pseudorange_m < 3.5e7) {
                flight = b.pseudorange_m / EphemerisMath::C_MPS;
                break;
            }
        }
        auto eval_sagnac = [&](double t_rx, double p[3]) {
            double x = 0.0, y = 0.0, z = 0.0, clk = 0.0;
            EphemerisMath::compute_sat_pos_clock(e, t_rx - flight, x, y, z, clk);
            const double th = EphemerisMath::OMEGA_E_DOT * flight;
            const double ct = std::cos(th), st = std::sin(th);
            p[0] = x * ct + y * st;
            p[1] = -x * st + y * ct;
            p[2] = z;
        };
        constexpr double DT = 0.05;
        double p0[3], pm[3], pp[3], az = 0.0;
        eval_sagnac(rx_tow_sec, p0);
        eval_sagnac(rx_tow_sec - DT, pm);
        eval_sagnac(rx_tow_sec + DT, pp);
        RtkSatState st_sv{
            static_cast<uint8_t>(e.prn), p0[0], p0[1], p0[2],
            { (pp[0] - pm[0]) / (2.0 * DT), (pp[1] - pm[1]) / (2.0 * DT), (pp[2] - pm[2]) / (2.0 * DT) },
            0.0, true
        };
        EphemerisMath::compute_az_el(p0[0], p0[1], p0[2],
                                     base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                                     base_lat, base_lon, az, st_sv.el_deg);
        out.push_back(st_sv);
    }
    return out;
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
        size_t best_i = 0, best_cnt = 0;
        double best_el = -1.0;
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
    std::vector<MatchedSat> clean;
    std::vector<double> clean_res;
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
        const AtmoRef aref = make_atmo_ref(ref, rx, base_arp);
        const double vq = sd_var(cfg_.code_sigma_m, ref.el_deg);
        size_t row = 0;
        for (size_t i = 0; i < sats.size(); ++i) {
            if (i == ref_idx) continue;
            const auto& s = sats[i];
            const double rho_r = geom_range(s.svr_x, s.svr_y, s.svr_z, rx[0], rx[1], rx[2]);
            const double rho_b = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                            base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
            double dd_tropo = 0.0, dd_iono = 0.0;
            compute_dd_atmo(s, rx, base_arp, aref, dd_tropo, dd_iono);
            H[row * 3 + 0] = ur[0] - (s.svr_x - rx[0]) / rho_r;
            H[row * 3 + 1] = ur[1] - (s.svr_y - rx[1]) / rho_r;
            H[row * 3 + 2] = ur[2] - (s.svr_z - rx[2]) / rho_r;
            v[row] = (s.sd_pr_m - ref.sd_pr_m) -
                     (((rho_r - rho_b) - (rho_r_ref - rho_b_ref)) + dd_tropo + dd_iono);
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
    const double bl_m = geom_range(rx[0], rx[1], rx[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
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
    const AtmoRef aref = make_atmo_ref(ref, rx, base_arp);
    double ss = 0.0;
    for (size_t i = 0; i < sats.size(); ++i) {
        if (i == ref_idx) continue;
        const auto& s = sats[i];
        const double rho_r = geom_range(s.svr_x, s.svr_y, s.svr_z, rx[0], rx[1], rx[2]);
        const double rho_b = geom_range(s.sv_x, s.sv_y, s.sv_z,
                                        base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        double dd_tropo = 0.0, dd_iono = 0.0;
        compute_dd_atmo(s, rx, base_arp, aref, dd_tropo, dd_iono);
        const double res = (s.sd_pr_m - ref.sd_pr_m) -
                           (((rho_r - rho_b) - (rho_r_ref - rho_b_ref)) + dd_tropo + dd_iono);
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
