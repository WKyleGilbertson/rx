#include "SearchManager.hpp"
#include <cmath>
#include <ctime>

SearchManager::SearchManager() {
    // Initialize in the past so the first scan triggers immediately at startup
    last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
}

void SearchManager::set_receiver_state(const PvtSolution& pvt, const std::set<uint8_t>& tracked_prns) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (pvt.valid || pvt.lat_deg != 0.0) {
        double prev_tow = rx_pvt_.rx_tow_sec;
        rx_pvt_ = pvt;
        if (pvt.rx_tow_sec <= 0.0 && prev_tow > 0.0) {
            rx_pvt_.rx_tow_sec = prev_tow;
        }
        has_rx_pos_ = true;
    }
    tracked_prns_ = tracked_prns;
}

double SearchManager::resolve_eval_tow(const PvtSolution& pvt) {
    int leap_secs = 18;
    auto utc = ConstellationManager::getInstance().getUtc();
    if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
    double sys_tow = std::fmod((double)std::time(nullptr) - 315964800.0 + (double)leap_secs, 604800.0);
    if (sys_tow < 0.0) sys_tow += 604800.0;
    double eval_tow = sys_tow;
    if (pvt.valid && pvt.rx_tow_sec > 0.0) {
        double dt = std::fabs(sys_tow - pvt.rx_tow_sec);
        if (dt > 302400.0) dt = 604800.0 - dt;
        if (dt < 30.0) eval_tow = pvt.rx_tow_sec;
    }
    return eval_tow;
}

bool SearchManager::predict_az_el_doppler(uint8_t prn, double eval_tow, const PvtSolution& rx_pvt,
                                          double& az_deg, double& el_deg, double& doppler_hz, bool& from_eph)
{
    from_eph = false;
    if (prn > 32) return false;
    auto& cm = ConstellationManager::getInstance();
    Ephemeris eph = {};
    if (cm.hasValidEphemeris(prn)) {
        Ephemeris candidate = cm.getEphemeris(prn);
        double dt_toe = (eval_tow > 0.0)
                            ? std::fabs(PvtSolver::wrap_week_crossover(eval_tow - (double)candidate.toe))
                            : 0.0;
        if (dt_toe <= 10800.0) {
            eph = candidate;
            from_eph = true;
        }
    }
    if (!from_eph && cm.hasValidAlmanac(prn)) {
        AlmanacEntry alm = cm.getAlmanac(prn);
        if (alm.health != 0) return false;
        eph.isValid = true;
        eph.sqrta = alm.sqrta;
        eph.ecc = alm.ecc;
        eph.i0 = alm.i0;
        eph.omega0 = alm.omega0;
        eph.omega = alm.omega;
        eph.m0 = alm.m0;
        eph.omegaDot = alm.omegaDot;
        eph.toe = alm.toa;
        eph.toc = alm.toa;
        eph.af0 = alm.af0;
        eph.af1 = alm.af1;
    } else if (!from_eph) {
        return false;
    }

    double x1, y1, z1, clk1;
    double x2, y2, z2, clk2;
    PvtSolver::compute_sat_pos_clock(eph, eval_tow - 0.5, x1, y1, z1, clk1);
    PvtSolver::compute_sat_pos_clock(eph, eval_tow + 0.5, x2, y2, z2, clk2);

    double sv_x = 0.5 * (x1 + x2);
    double sv_y = 0.5 * (y1 + y2);
    double sv_z = 0.5 * (z1 + z2);

    double vx = x2 - x1;
    double vy = y2 - y1;
    double vz = z2 - z1;

    PvtSolver::compute_az_el(sv_x, sv_y, sv_z,
                             rx_pvt.x_ecef, rx_pvt.y_ecef, rx_pvt.z_ecef,
                             rx_pvt.lat_deg, rx_pvt.lon_deg, az_deg, el_deg);

    double dx = sv_x - rx_pvt.x_ecef;
    double dy = sv_y - rx_pvt.y_ecef;
    double dz = sv_z - rx_pvt.z_ecef;
    double range = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (range < 1.0) return false;

    double v_radial = (vx * dx + vy * dy + vz * dz) / range;
    double tcxo_offset_hz = rx_pvt.clock_drift_ppb * 1.57542; // 1.57542 GHz * 1e-9
    doppler_hz = (-v_radial / L1_WAVELENGTH_M) - tcxo_offset_hz;
    return true;
}

void SearchManager::update_paradigm(bool has_almanac_or_fix,
                                    std::function<void(const std::string&)> ui_log_cb,
                                    std::function<void(const std::string&)> debug_log_cb) {
    bool alm_ready = (ConstellationManager::getInstance().getAlmanacCount() >= 4) || has_almanac_or_fix;
    if (alm_ready && has_rx_pos_ && paradigm_ != SearchParadigm::ALMANAC_TARGETED) {
        paradigm_ = SearchParadigm::ALMANAC_TARGETED;
        ui_log_cb("[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.");
        debug_log_cb("[+] Almanac & Pos valid! Shifting to ALMANAC TARGETED acquisition.");
        last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
    } else if (!alm_ready) {
        paradigm_ = SearchParadigm::OPEN_SKY_SCAN;
    }

    if (scan_in_progress_.load()) return;

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_scan_time_).count();

    size_t tracked_cnt = 0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        tracked_cnt = tracked_prns_.size();
    }

    if (paradigm_ == SearchParadigm::OPEN_SKY_SCAN) {
        int interval = (tracked_cnt < 4) ? 6 : (tracked_cnt < 6) ? 12 : 30;
        if (elapsed >= interval && tracked_cnt < 8) {
            trigger_open_sky_scan(ui_log_cb, debug_log_cb);
        }
    } else if (!has_almanac_or_fix && tracked_cnt < 6 && elapsed >= 20) {
        trigger_open_sky_scan(ui_log_cb, debug_log_cb);
    }
}

void SearchManager::set_prn_cooldown(uint8_t prn) {
    std::lock_guard<std::mutex> lk(cooldown_mtx_);
    prn_cooldowns_[prn] = std::chrono::steady_clock::now();
}

bool SearchManager::is_prn_masked(uint8_t prn) const {
    return masked_prns_.count(prn) > 0;
}

std::mutex& SearchManager::get_hw_mutex() {
    static std::mutex m;
    return m;
}

void SearchManager::cycle_search_ms() {
    if (search_ms_ == 2) search_ms_ = 3;
    else if (search_ms_ == 3) search_ms_ = 5;
    else if (search_ms_ == 5) search_ms_ = 10;
    else search_ms_ = 2;
}

std::vector<SeedTarget> SearchManager::get_targets() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_;
}

size_t SearchManager::get_target_count() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_.size();
}
