#include "WaasIntegrity.hpp"
#include "waas_protection_c.h"

namespace {

l1if_c_waas_deg_t to_c_deg(const WaasDegradationParams& d) {
    l1if_c_waas_deg_t c{};
    c.valid        = d.valid;
    c.b_rrc        = d.b_rrc;
    c.c_ltc_lsb    = d.c_ltc_lsb;
    c.c_ltc_v1     = d.c_ltc_v1;
    c.i_ltc_v1     = d.i_ltc_v1;
    c.c_ltc_v0     = d.c_ltc_v0;
    c.tau_ltc      = d.tau_ltc;
    c.c_geo_lsb    = d.c_geo_lsb;
    c.c_geo_v      = d.c_geo_v;
    c.i_geo        = d.i_geo;
    c.c_er         = d.c_er;
    c.c_iono_step  = d.c_iono_step;
    c.i_iono       = d.i_iono;
    c.c_iono_ramp  = d.c_iono_ramp;
    c.rss_udre     = d.rss_udre;
    c.rss_iono     = d.rss_iono;
    c.c_covariance = d.c_covariance;
    c.t_rec        = d.t_rec;
    return c;
}

WaasBeta2Eval from_c_beta2(const l1if_c_waas_beta2_eval_t& c) {
    WaasBeta2Eval out{};
    out.valid             = c.valid;
    out.pr_corr_m         = c.pr_corr_m;
    out.dx_m              = c.dx_m;
    out.dy_m              = c.dy_m;
    out.dz_m              = c.dz_m;
    out.iono_delay_m      = c.iono_delay_m;
    out.delta_udre        = c.delta_udre;
    out.sigma_flt_var_m2  = c.sigma_flt_var_m2;
    out.sigma_uire_var_m2 = c.sigma_uire_var_m2;
    return out;
}

WaasProtectionLevels from_c_pl(const l1if_c_waas_pl_t& c) {
    WaasProtectionLevels pl{};
    pl.valid           = c.valid;
    pl.hpl_sbas_m      = c.hpl_sbas_m;
    pl.vpl_sbas_m      = c.vpl_sbas_m;
    pl.hpl_sbas_valid  = c.hpl_sbas_valid;
    pl.vpl_sbas_valid  = c.vpl_sbas_valid;
    pl.beta2_valid     = c.beta2_valid;
    pl.beta3_valid     = c.beta3_valid;
    pl.phase_of_flight = c.phase_of_flight;
    return pl;
}

} // namespace

double WaasIntegrity::compute_sigma_flt_var(double udre_var_m2, double delta_udre,
                                            const WaasDegradationParams& deg,
                                            uint8_t ai, uint8_t iodf, double t_lat_s,
                                            double dt_fc_s, double dt_rrc_s,
                                            uint8_t vel_code, double dt_ltc_rec_s,
                                            double t_tod_s, double t0_tod_s) {
    l1if_c_waas_deg_t c_deg = to_c_deg(deg);
    return l1if_c_waas_compute_sigma_flt_var(
        udre_var_m2, delta_udre, &c_deg, ai, iodf, t_lat_s,
        dt_fc_s, dt_rrc_s, vel_code, dt_ltc_rec_s, t_tod_s, t0_tod_s);
}

double WaasIntegrity::compute_sigma_uire_var(double uive_var_m2, double el_deg,
                                             const WaasDegradationParams& deg,
                                             double dt_iono_s) {
    l1if_c_waas_deg_t c_deg = to_c_deg(deg);
    return l1if_c_waas_compute_sigma_uire_var(uive_var_m2, el_deg, &c_deg, dt_iono_s);
}

void WaasIntegrity::compute_ipp(double rx_lat_deg, double rx_lon_deg,
                                double az_deg, double el_deg,
                                double& ipp_lat_deg, double& ipp_lon_deg) {
    l1if_c_waas_compute_ipp(rx_lat_deg, rx_lon_deg, az_deg, el_deg, &ipp_lat_deg, &ipp_lon_deg);
}

bool WaasIntegrity::interpolate_iono_ipp(const WaasGeoState& geo, double rx_tow_sec,
                                         double rx_lat_deg, double rx_lon_deg,
                                         double az_deg, double el_deg,
                                         double& out_vert_delay_m, double& out_uive_var_m2,
                                         double& out_age_s) {
    return l1if_c_waas_interpolate_iono_ipp(
        &geo.c, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg,
        &out_vert_delay_m, &out_uive_var_m2, &out_age_s);
}

bool WaasIntegrity::evaluate_geo_beta2(const WaasGeoState& geo, uint8_t prn, int iode,
                                       double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                       double az_deg, double el_deg, WaasBeta2Eval& out) {
    l1if_c_waas_beta2_eval_t c{};
    bool ok = l1if_c_waas_evaluate_geo_beta2(
        &geo.c, prn, iode, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg, &c);
    out = from_c_beta2(c);
    return ok;
}

bool WaasIntegrity::evaluate_sbas_beta2(const WaasGeoState& geo, uint8_t prn,
                                        uint32_t mt9_toa, uint8_t mt9_ura,
                                        double rx_tow_sec, double rx_lat_deg, double rx_lon_deg,
                                        double az_deg, double el_deg, WaasBeta2Eval& out) {
    l1if_c_waas_beta2_eval_t c{};
    bool ok = l1if_c_waas_evaluate_sbas_beta2(
        &geo.c, prn, mt9_toa, mt9_ura, rx_tow_sec, rx_lat_deg, rx_lon_deg, az_deg, el_deg, &c);
    out = from_c_beta2(c);
    return ok;
}

WaasProtectionLevels WaasIntegrity::evaluate_alert_limits(
    double hpl_sbas_m, double vpl_sbas_m,
    bool beta2_data_active, bool beta1_data_active, bool beta3_requested) {
    l1if_c_waas_pl_t c{};
    l1if_c_waas_evaluate_alert_limits(
        hpl_sbas_m, vpl_sbas_m, beta2_data_active, beta1_data_active, beta3_requested, &c);
    return from_c_pl(c);
}

WaasProtectionLevels WaasIntegrity::compute_protection_levels(
    const std::vector<double>& sv_x, const std::vector<double>& sv_y,
    const std::vector<double>& sv_z, const std::vector<double>& sigma_m,
    double rx_x, double rx_y, double rx_z, double lat_deg, double lon_deg,
    bool beta2_data_active, bool beta1_data_active, bool beta3_requested) {
    if (sv_x.size() != sv_y.size() || sv_x.size() != sv_z.size() || sv_x.size() != sigma_m.size()) {
        return WaasProtectionLevels{};
    }
    l1if_c_waas_pl_t c{};
    l1if_c_waas_compute_protection_levels(
        sv_x.empty() ? nullptr : sv_x.data(),
        sv_y.empty() ? nullptr : sv_y.data(),
        sv_z.empty() ? nullptr : sv_z.data(),
        sigma_m.empty() ? nullptr : sigma_m.data(),
        sv_x.size(), rx_x, rx_y, rx_z, lat_deg, lon_deg,
        beta2_data_active, beta1_data_active, beta3_requested, &c);
    return from_c_pl(c);
}
