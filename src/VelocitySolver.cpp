#include "VelocitySolver.hpp"
#include "velocity_solver_c.h"
#include <cstring>

namespace {

l1if_c_ephem_t to_c_ephem(const Ephemeris& e) {
    l1if_c_ephem_t out{};
    out.toc = e.toc; out.af0 = e.af0; out.af1 = e.af1; out.af2 = e.af2; out.tgd = e.tgd;
    out.toe = e.toe; out.ecc = e.ecc; out.sqrta = e.sqrta; out.m0 = e.m0;
    out.crs = e.crs; out.cuc = e.cuc; out.dn = e.dn; out.cus = e.cus;
    out.i0 = e.i0; out.omega0 = e.omega0; out.omega = e.omega; out.omegaDot = e.omegaDot;
    out.iDot = e.iDot; out.cic = e.cic; out.cis = e.cis; out.crc = e.crc;
    return out;
}

l1if_c_waas_ephem_t to_c_waas(const WaasEphemeris& e) {
    l1if_c_waas_ephem_t out{};
    out.toa = e.toa; out.x = e.x; out.y = e.y; out.z = e.z;
    out.vx = e.vx; out.vy = e.vy; out.vz = e.vz; out.af0 = e.af0; out.af1 = e.af1;
    return out;
}

void build_c_obs(const PreparedEpoch& prep,
                 std::vector<l1if_c_vel_obs_t>& c_obs,
                 std::vector<l1if_c_ephem_t>& c_ephs,
                 std::vector<l1if_c_waas_ephem_t>& c_waas) {
    const size_t n = prep.clean_obs.size();
    c_obs.resize(n);
    c_ephs.resize(n);
    c_waas.resize(n);
    for (size_t i = 0; i < n; ++i) {
        c_ephs[i] = to_c_ephem(prep.clean_obs[i].eph);
        c_waas[i] = to_c_waas(prep.clean_obs[i].waas_eph);
        c_obs[i].is_sbas = prep.clean_obs[i].is_sbas;
        c_obs[i].tx_time_sec = prep.clean_obs[i].tx_time_sec;
        c_obs[i].doppler_hz = prep.clean_obs[i].doppler_hz;
        c_obs[i].sv_x = prep.sv_x[i];
        c_obs[i].sv_y = prep.sv_y[i];
        c_obs[i].sv_z = prep.sv_z[i];
        c_obs[i].w_sat = prep.w_sat[i];
        c_obs[i].eph = &c_ephs[i];
        c_obs[i].waas_eph = &c_waas[i];
    }
}

l1if_c_nav_ekf_t to_c_ekf(const NavEkf& ekf) {
    l1if_c_nav_ekf_t out{};
    out.initialized = ekf.initialized;
    out.last_tow_sec = ekf.last_tow_sec;
    std::memcpy(out.x, ekf.x, sizeof(out.x));
    std::memcpy(out.P, ekf.P, sizeof(out.P));
    return out;
}

void from_c_ekf(const l1if_c_nav_ekf_t& in, NavEkf& ekf) {
    ekf.initialized = in.initialized;
    ekf.last_tow_sec = in.last_tow_sec;
    std::memcpy(ekf.x, in.x, sizeof(ekf.x));
    std::memcpy(ekf.P, in.P, sizeof(ekf.P));
}

} // namespace

VelocityWlsState VelocitySolver::solve_wls(const PreparedEpoch& prep,
                                           double xu, double yu, double zu,
                                           PvtSolution& sol) {
    const size_t n = prep.clean_obs.size();
    VelocityWlsState vst;
    vst.z_vel.assign(n, 0.0);
    vst.hx_v.assign(n, 0.0);
    vst.hy_v.assign(n, 0.0);
    vst.hz_v.assign(n, 0.0);
    if (n == 0) return vst;

    std::vector<l1if_c_vel_obs_t> c_obs;
    std::vector<l1if_c_ephem_t> c_ephs;
    std::vector<l1if_c_waas_ephem_t> c_waas;
    build_c_obs(prep, c_obs, c_ephs, c_waas);

    l1if_c_vel_wls_out_t out{};
    l1if_c_vel_solve_wls(c_obs.data(), n, xu, yu, zu,
                         vst.z_vel.data(), vst.hx_v.data(),
                         vst.hy_v.data(), vst.hz_v.data(), &out);
    vst.gps_vel_sats = out.gps_vel_sats;
    if (out.vel_valid) {
        sol.vx_ecef = out.vx_ecef;
        sol.vy_ecef = out.vy_ecef;
        sol.vz_ecef = out.vz_ecef;
        sol.clock_drift_ppb = out.clock_drift_ppb;
        sol.vel_valid = true;
    }
    return vst;
}

void VelocitySolver::update_ekf_range_rates(const PreparedEpoch& prep,
                                            const VelocityWlsState& vst,
                                            NavEkf& ekf) {
    const size_t n = prep.clean_obs.size();
    if (n == 0 || vst.gps_vel_sats < 4) return;

    std::vector<l1if_c_vel_obs_t> c_obs;
    std::vector<l1if_c_ephem_t> c_ephs;
    std::vector<l1if_c_waas_ephem_t> c_waas;
    build_c_obs(prep, c_obs, c_ephs, c_waas);

    l1if_c_nav_ekf_t c_ekf = to_c_ekf(ekf);
    l1if_c_vel_update_ekf_range_rates(c_obs.data(), n, vst.gps_vel_sats,
                                      vst.z_vel.data(), vst.hx_v.data(),
                                      vst.hy_v.data(), vst.hz_v.data(), &c_ekf);
    from_c_ekf(c_ekf, ekf);
}

void VelocitySolver::update_enu_velocity(PvtSolution& sol) {
    l1if_c_vel_compute_enu(sol.lat_deg, sol.lon_deg,
                           sol.vx_ecef, sol.vy_ecef, sol.vz_ecef,
                           &sol.v_east_mps, &sol.v_north_mps, &sol.v_up_mps,
                           &sol.speed_mps, &sol.heading_deg);
}
