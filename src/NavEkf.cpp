#include "NavEkf.hpp"
#include <cstring>

namespace {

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

void NavEkf::reset() {
    l1if_c_nav_ekf_t c_ekf = to_c_ekf(*this);
    l1if_c_nav_ekf_reset(&c_ekf);
    from_c_ekf(c_ekf, *this);
}

void NavEkf::init(const PvtSolution& sol) {
    l1if_c_nav_ekf_t c_ekf = to_c_ekf(*this);
    l1if_c_ekf_seed_t seed{};
    seed.x_ecef = sol.x_ecef;
    seed.y_ecef = sol.y_ecef;
    seed.z_ecef = sol.z_ecef;
    seed.clock_bias_m = sol.clock_bias_m;
    seed.vel_valid = sol.vel_valid;
    seed.vx_ecef = sol.vx_ecef;
    seed.vy_ecef = sol.vy_ecef;
    seed.vz_ecef = sol.vz_ecef;
    seed.clock_drift_ppb = sol.clock_drift_ppb;
    seed.rx_tow_sec = sol.rx_tow_sec;
    l1if_c_nav_ekf_init(&c_ekf, &seed);
    from_c_ekf(c_ekf, *this);
}

void NavEkf::shift_clock_bias_m(double delta_m) {
    l1if_c_nav_ekf_t c_ekf = to_c_ekf(*this);
    l1if_c_nav_ekf_shift_clock_bias_m(&c_ekf, delta_m);
    from_c_ekf(c_ekf, *this);
}

void NavEkf::predict(double dt, double wls_cdt_m) {
    l1if_c_nav_ekf_t c_ekf = to_c_ekf(*this);
    l1if_c_nav_ekf_predict(&c_ekf, dt, wls_cdt_m);
    from_c_ekf(c_ekf, *this);
}

void NavEkf::scalar_update(const double h[8], double y_res, double R_var) {
    l1if_c_nav_ekf_t c_ekf = to_c_ekf(*this);
    l1if_c_nav_ekf_scalar_update(&c_ekf, h, y_res, R_var);
    from_c_ekf(c_ekf, *this);
}
