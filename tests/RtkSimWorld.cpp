#include "RtkSimWorld.hpp"
#include "EphemerisMath.hpp"
#include <cmath>

namespace {
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
} // namespace

SimWorld::SimWorld() {
    base_arp.valid = true; base_arp.msg_type = 1006; base_arp.has_ant_height = true;
    base_arp.ecef_x_m = -1280225.6640; base_arp.ecef_y_m = -4716732.0860; base_arp.ecef_z_m = 4086733.7230;
    EphemerisMath::ecef_to_lla(base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m, base_lat, base_lon, base_alt);
    update_rover_ecef_from_enu();
    orbits = { // 7 GPS SVs with full-sky geometry over Niwot/Boulder (40.09N, -105.19W)
        {  1, 210.0,  62.0, 55.0,  123456.0,  40000.0 }, {  3, 195.0,  90.0, 55.0,  -98765.0, -12000.0 },
        {  7, 255.0,  55.0, 55.0,   54321.0,  22000.0 }, { 14, 185.0,  35.0, 55.0,  -22222.0,  15000.0 },
        { 17, 130.0, 125.0, 55.0,   77777.0, -31000.0 }, { 22, 235.0,  20.0, 55.0,  -33333.0,  18000.0 },
        { 30, 150.0,  75.0, 55.0,   11111.0,  -9500.0 }
    };
}

void SimWorld::update_rover_ecef_from_enu() {
    const double sp = std::sin(base_lat * DEG2RAD), cp = std::cos(base_lat * DEG2RAD);
    const double sl = std::sin(base_lon * DEG2RAD), cl = std::cos(base_lon * DEG2RAD);
    const double e = true_enu[0], n = true_enu[1], u = true_enu[2];
    rover_ecef[0] = base_arp.ecef_x_m + (-sl * e - sp * cl * n + cp * cl * u);
    rover_ecef[1] = base_arp.ecef_y_m + ( cl * e - sp * sl * n + cp * sl * u);
    rover_ecef[2] = base_arp.ecef_z_m + (          cp      * n + sp      * u);
}

void SimWorld::sat_pos_at(const SimOrbit& orb, double tow_sec, double p[3]) {
    constexpr double A_ORBIT = 26560000.0;
    const double n_orb = std::sqrt(EphemerisMath::MU_EARTH / (A_ORBIT * A_ORBIT * A_ORBIT));
    const double dt = tow_sec - 339230.0;
    const double u = orb.u0_deg * DEG2RAD + n_orb * dt;
    const double om = orb.raan_deg * DEG2RAD - EphemerisMath::OMEGA_E_DOT * dt;
    const double inc = orb.inc_deg * DEG2RAD, x_p = A_ORBIT * std::cos(u), y_p = A_ORBIT * std::sin(u);
    p[0] = x_p * std::cos(om) - y_p * std::cos(inc) * std::sin(om);
    p[1] = x_p * std::sin(om) + y_p * std::cos(inc) * std::cos(om);
    p[2] = y_p * std::sin(inc);
}

void SimWorld::make_epoch(double tow_sec, std::mt19937& rng, double code_sig, double cp_sig,
                          std::vector<RtkRoverObs>& rover_obs, RtcmEpoch& base_ep,
                          std::vector<RtkSatState>& sat_states, uint8_t slip_prn, double slip_cyc,
                          const double* b_rx_sec) {
    std::normal_distribution<double> n_pr(0.0, code_sig), n_cp(0.0, cp_sig);
    rover_obs.clear(); sat_states.clear();
    base_ep = RtcmEpoch{}; base_ep.valid = true; base_ep.msg_type = 1077; base_ep.tow_sec = tow_sec;
    const double dt = tow_sec - 339230.0;
    const double clk_r = b_rx_sec ? (EphemerisMath::C_MPS * (*b_rx_sec)) : (42000.0 + 12.5 * dt);
    const double clk_b = b_rx_sec ? 0.0 : (-18500.0 - 3.2 * dt);
    for (auto& orb : orbits) {
        if (orb.prn == slip_prn) orb.amb_rover += slip_cyc;
        double p0[3], pm[3], pp[3], az = 0.0, el = 0.0;
        sat_pos_at(orb, tow_sec, p0);
        EphemerisMath::compute_az_el(p0[0], p0[1], p0[2], base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m,
                                     base_lat, base_lon, az, el);
        if (orb.prn == 3 && el_override_prn2 > 0.0) el = el_override_prn2;
        RtkSatState sv{ orb.prn, p0[0], p0[1], p0[2], {0.0, 0.0, 0.0}, el, true };
        if (b_rx_sec) {
            sat_pos_at(orb, tow_sec - 0.05, pm); sat_pos_at(orb, tow_sec + 0.05, pp);
            for (int k = 0; k < 3; ++k) sv.vel_ecef[k] = (pp[k] - pm[k]) / 0.10;
        }
        sat_states.push_back(sv);
        auto rng_m = [](const double s[3], double rx, double ry, double rz) {
            return std::sqrt((s[0] - rx) * (s[0] - rx) + (s[1] - ry) * (s[1] - ry) + (s[2] - rz) * (s[2] - rz));
        };
        const double rho_r = rng_m(p0, rover_ecef[0], rover_ecef[1], rover_ecef[2]);
        const double rho_b = rng_m(p0, base_arp.ecef_x_m, base_arp.ecef_y_m, base_arp.ecef_z_m);
        const double sv_clk_m = 1500.0 * static_cast<double>(orb.prn);
        rover_obs.push_back(RtkRoverObs{ orb.prn, rho_r + clk_r - sv_clk_m + n_pr(rng),
            (rho_r + clk_r - sv_clk_m + n_cp(rng)) / RtkSolver::L1_LAMBDA_M + orb.amb_rover,
            46.0f, (orb.prn == slip_prn), false });
        RtcmGpsObs bo;
        bo.prn = orb.prn; bo.signal_id = RtcmDecoder::GPS_SIG_L1_CA;
        bo.pseudorange_m = rho_b + clk_b - sv_clk_m + n_pr(rng);
        bo.carrier_phase_cycles = (rho_b + clk_b - sv_clk_m + n_cp(rng)) / RtkSolver::L1_LAMBDA_M + orb.amb_base;
        bo.lock_time_ind = static_cast<uint16_t>(600 + static_cast<int>(dt));
        bo.half_cycle_ambig = false; bo.cn0_dbhz = 47.0f;
        base_ep.obs.push_back(bo);
    }
}
