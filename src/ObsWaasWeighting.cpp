#include "ObsPreprocessor.hpp"
#include "EphemerisMath.hpp"
#include "WaasCorrections.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>

static std::atomic<WaasMode> g_waas_mode{WaasMode::BETA0};

void ObsPreprocessor::set_waas_mode(WaasMode mode) { g_waas_mode.store(mode); }
WaasMode ObsPreprocessor::get_waas_mode() { return g_waas_mode.load(); }

void ObsPreprocessor::apply_waas_and_weights(PreparedEpoch& prep, double ref_lat, double ref_lon) {
    // WAAS mode policy: OFF strips all SBAS; BETA0 uses GEOs only if < 5 GPS; BETA1/BETA2/BETA3 keep GEOs
    int gps_clean_cnt = 0;
    for (const auto& co : prep.clean_obs) {
        if (!co.is_sbas) gps_clean_cnt++;
    }
    WaasMode wmode = g_waas_mode.load();
    prep.waas_mode = wmode;
    bool strip_sbas = (wmode == WaasMode::OFF) ||
                      (wmode == WaasMode::BETA0 && gps_clean_cnt >= 5);
    if (strip_sbas) {
        for (int i = (int)prep.clean_obs.size() - 1; i >= 0; --i) {
            if (prep.clean_obs[i].is_sbas) {
                prep.clean_obs.erase(prep.clean_obs.begin() + i);
                prep.sv_x.erase(prep.sv_x.begin() + i);
                prep.sv_y.erase(prep.sv_y.begin() + i);
                prep.sv_z.erase(prep.sv_z.begin() + i);
                prep.pr_m.erase(prep.pr_m.begin() + i);
            }
        }
    }

    size_t N = prep.clean_obs.size();
    prep.num_sats = (int)N;
    prep.num_waas = 0;
    for (size_t i = 0; i < N; ++i) {
        if (prep.clean_obs[i].is_sbas) prep.num_waas++;
    }
    prep.clean_gps_sats    = (int)N - prep.num_waas;
    prep.waas_beta1_active = false;
    prep.waas_beta2_active = false;
    if (N < 4 || prep.clean_gps_sats < 4) return;

    std::vector<double> udre_var(N, -1.0);
    std::vector<double> beta2_flt_var(N, -1.0);
    std::vector<double> beta2_uire_var(N, -1.0);
    int applied_gps = 0;

    // 1. DO-229E Class Beta-2/3 (LNAV/VNAV & LPV-200): strict Table A-21 timeouts + MT 10/26/27/28 variance
    if ((wmode == WaasMode::BETA2 || wmode == WaasMode::BETA3) && prep.clean_gps_sats >= 4) {
        std::vector<WaasBeta2Eval> evals(N);
        int matched = 0;
        for (size_t i = 0; i < N; ++i) {
            double az_d = 0.0, el_d = 45.0;
            PvtSolver::compute_az_el(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                     prep.xu, prep.yu, prep.zu, ref_lat, ref_lon, az_d, el_d);
            if (prep.clean_obs[i].is_sbas) {
                if (prep.clean_obs[i].waas_eph.isValid) {
                    WaasCorrections::instance().evaluate_sbas_beta2(
                        static_cast<uint8_t>(prep.clean_obs[i].prn),
                        prep.clean_obs[i].waas_eph.toa, prep.clean_obs[i].waas_eph.ura,
                        prep.t_rx_nom, ref_lat, ref_lon, az_d, el_d, evals[i]);
                }
            } else if (WaasCorrections::instance().evaluate_gps_beta2(
                    static_cast<uint8_t>(prep.clean_obs[i].prn), -1, prep.t_rx_nom,
                    ref_lat, ref_lon, az_d, el_d, evals[i])) {
                matched++;
            }
        }
        if (matched >= 4) {
            std::vector<SatObservation> kept_obs;
            std::vector<double> kept_x, kept_y, kept_z, kept_pr, kept_flt, kept_uire;
            kept_obs.reserve(N); kept_x.reserve(N); kept_y.reserve(N); kept_z.reserve(N);
            kept_pr.reserve(N); kept_flt.reserve(N); kept_uire.reserve(N);
            int kept_waas = 0;
            for (size_t i = 0; i < N; ++i) {
                if (evals[i].valid) {
                    if (prep.clean_obs[i].is_sbas) kept_waas++;
                    double iono_swap_m = 0.0;
                    if (wmode == WaasMode::BETA2 || wmode == WaasMode::BETA3) {
                        double klob_m = 0.0;
                        double r_rx = std::sqrt(prep.xu * prep.xu + prep.yu * prep.yu + prep.zu * prep.zu);
                        if (r_rx >= 6000000.0) {
                            double lat_p = 0.0, lon_p = 0.0, alt_p = 0.0;
                            EphemerisMath::ecef_to_lla(prep.xu, prep.yu, prep.zu, lat_p, lon_p, alt_p);
                            double az_p = 0.0, el_p = 0.0;
                            EphemerisMath::compute_az_el(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                                         prep.xu, prep.yu, prep.zu, lat_p, lon_p, az_p, el_p);
                            if (el_p >= 2.0) {
                                klob_m = EphemerisMath::klobuchar_iono_delay(
                                    lat_p, lon_p, az_p, el_p, prep.clean_obs[i].tx_time_sec,
                                    ConstellationManager::getInstance().getIono());
                            }
                        }
                        // Remove Klobuchar applied in ObsPreprocessor::prepare() and subtract WAAS slant iono
                        iono_swap_m = klob_m - evals[i].iono_delay_m;
                    }
                    kept_obs.push_back(prep.clean_obs[i]);
                    kept_x.push_back(prep.sv_x[i] + evals[i].dx_m);
                    kept_y.push_back(prep.sv_y[i] + evals[i].dy_m);
                    kept_z.push_back(prep.sv_z[i] + evals[i].dz_m);
                    kept_pr.push_back(prep.pr_m[i] + evals[i].pr_corr_m + iono_swap_m);
                    kept_flt.push_back(evals[i].sigma_flt_var_m2);
                    kept_uire.push_back(evals[i].sigma_uire_var_m2);
                }
            }
            prep.clean_obs         = std::move(kept_obs);
            prep.sv_x              = std::move(kept_x);
            prep.sv_y              = std::move(kept_y);
            prep.sv_z              = std::move(kept_z);
            prep.pr_m              = std::move(kept_pr);
            beta2_flt_var          = std::move(kept_flt);
            beta2_uire_var         = std::move(kept_uire);
            udre_var.assign(prep.clean_obs.size(), -1.0);
            N                      = prep.clean_obs.size();
            prep.num_sats          = (int)N;
            prep.num_waas          = kept_waas;
            prep.clean_gps_sats    = matched;
            prep.waas_beta2_active = true;
            prep.waas_beta1_active = true;
            applied_gps            = matched + kept_waas;
        }
    }

    // 2. DO-229E Class Beta-1 (also fail-down target when Beta-2/3 PA integrity is unavailable)
    if (!prep.waas_beta2_active && (wmode >= WaasMode::BETA1) &&
        prep.clean_gps_sats >= 4) {
        std::vector<double> tx_x = prep.sv_x, tx_y = prep.sv_y, tx_z = prep.sv_z;
        std::vector<double> tx_pr(N, 0.0), tx_var(N, -1.0);
        std::vector<bool> tx_ok(N, false);
        int matched = 0;
        for (size_t i = 0; i < N; ++i) {
            if (prep.clean_obs[i].is_sbas) continue;
            if (WaasCorrections::instance().apply_gps_correction(
                    static_cast<uint8_t>(prep.clean_obs[i].prn), -1, prep.t_rx_nom,
                    tx_x[i], tx_y[i], tx_z[i], tx_pr[i], tx_var[i])) {
                tx_ok[i] = true;
                matched++;
            }
        }
        if (matched >= 4) {
            std::vector<SatObservation> kept_obs;
            std::vector<double> kept_x, kept_y, kept_z, kept_pr, kept_udre;
            kept_obs.reserve(N); kept_x.reserve(N); kept_y.reserve(N); kept_z.reserve(N);
            kept_pr.reserve(N); kept_udre.reserve(N);
            int kept_waas = 0;
            for (size_t i = 0; i < N; ++i) {
                if (prep.clean_obs[i].is_sbas) {
                    kept_obs.push_back(prep.clean_obs[i]);
                    kept_x.push_back(prep.sv_x[i]); kept_y.push_back(prep.sv_y[i]); kept_z.push_back(prep.sv_z[i]);
                    kept_pr.push_back(prep.pr_m[i]); kept_udre.push_back(-1.0);
                    kept_waas++;
                } else if (tx_ok[i]) {
                    kept_obs.push_back(prep.clean_obs[i]);
                    kept_x.push_back(tx_x[i]); kept_y.push_back(tx_y[i]); kept_z.push_back(tx_z[i]);
                    kept_pr.push_back(prep.pr_m[i] + tx_pr[i]); kept_udre.push_back(tx_var[i]);
                }
            }
            prep.clean_obs         = std::move(kept_obs);
            prep.sv_x              = std::move(kept_x);
            prep.sv_y              = std::move(kept_y);
            prep.sv_z              = std::move(kept_z);
            prep.pr_m              = std::move(kept_pr);
            udre_var               = std::move(kept_udre);
            beta2_flt_var.assign(prep.clean_obs.size(), -1.0);
            beta2_uire_var.assign(prep.clean_obs.size(), -1.0);
            N                      = prep.clean_obs.size();
            prep.num_sats          = (int)N;
            prep.num_waas          = kept_waas;
            prep.clean_gps_sats    = matched;
            prep.waas_beta1_active = true;
            applied_gps            = matched;
        }
    }
    WaasCorrections::instance().record_epoch_applied(applied_gps);

    // 3. DO-229E §2.1.2.2.2.2 & Appendix J: Full Observation Variance
    //    sigma_i^2 = sigma_flt^2 + sigma_UIRE^2 + sigma_air^2 + sigma_tropo^2
    prep.w_sat.assign(N, 1.0);
    prep.sigma_sat.assign(N, 3.0);
    for (size_t i = 0; i < N; ++i) {
        double az_d = 0.0, el_d = 45.0;
        PvtSolver::compute_az_el(prep.sv_x[i], prep.sv_y[i], prep.sv_z[i],
                                 prep.xu, prep.yu, prep.zu, ref_lat, ref_lon, az_d, el_d);
        double el_clamped = std::max(el_d, 5.0);
        double el_rad     = el_clamped * (M_PI / 180.0);
        double sin_el     = std::sin(el_rad);
        double cos_el     = std::cos(el_rad);

        double sigma_mp = 0.13 + 0.53 * std::exp(-el_clamped / 10.0);
        if (el_clamped < 15.0) sigma_mp += 0.60 * (15.0 - el_clamped);

        double cn0 = std::clamp(prep.clean_obs[i].cn0_dbhz, 30.0, 55.0);
        double var_noise = 0.0625 * std::pow(10.0, (45.0 - cn0) / 10.0);
        if (cn0 < 41.0) var_noise *= std::pow(10.0, (41.0 - cn0) / 5.0);

        double var_warmup = 0.0;
        if (prep.clean_obs[i].adr_valid && prep.clean_obs[i].lock_time_ms < 30000U) {
            double lock_sec = std::max(1.0, (double)prep.clean_obs[i].lock_time_ms * 0.001);
            var_warmup = 1.5 * ((30.0 / lock_sec) - 1.0);
        }
        double var_air   = (sigma_mp * sigma_mp) + var_noise + var_warmup;
        double var_tropo = (0.12 * 1.001) * (0.12 * 1.001) / (0.002001 + sin_el * sin_el);

        double var_uire = 0.0;
        double var_flt  = 0.0;
        if (prep.waas_beta2_active && beta2_flt_var[i] > 0.0 && beta2_uire_var[i] > 0.0) {
            var_flt  = beta2_flt_var[i];
            var_uire = beta2_uire_var[i];
        } else {
            double sin_z_prime = 0.9479801 * cos_el;
            double f_pp_sq     = 1.0 / std::max(0.1, 1.0 - sin_z_prime * sin_z_prime);
            var_uire = 2.25 * f_pp_sq;
            var_flt  = (udre_var[i] > 0.0) ? udre_var[i] : (prep.clean_obs[i].is_sbas ? 12.0 : 4.0);
        }

        double var_total  = var_flt + var_uire + var_tropo + var_air;
        prep.sigma_sat[i] = std::sqrt(var_total);
        prep.w_sat[i]     = 1.0 / std::max(0.5, var_total);
    }

    prep.valid = true;
}
