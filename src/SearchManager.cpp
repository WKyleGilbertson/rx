#include "SearchManager.hpp"
#include "search_manager_c.h"
#include <ctime>

namespace {

l1if_c_ephem_t to_c_ephem(const Ephemeris& e) {
    l1if_c_ephem_t out{};
    out.toc = e.toc; out.af0 = e.af0; out.af1 = e.af1; out.af2 = e.af2; out.tgd = e.tgd;
    out.toe = e.toe; out.ecc = e.ecc; out.sqrta = e.sqrta; out.m0 = e.m0;
    out.crs = e.crs; out.cuc = e.cuc; out.dn = e.dn; out.cus = e.cus;
    out.i0 = e.i0; out.omega0 = e.omega0; out.omega = e.omega;
    out.omegaDot = e.omegaDot; out.iDot = e.iDot;
    out.cic = e.cic; out.cis = e.cis; out.crc = e.crc;
    return out;
}

} // namespace

SearchManager::SearchManager() {
    last_scan_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(SCAN_INTERVAL_SEC);
}

void SearchManager::set_receiver_state(const PvtSolution& pvt, const std::set<uint8_t>& tracked_prns) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (pvt.valid || pvt.lat_deg != 0.0) {
        double prev_tow = rx_pvt_.rx_tow_sec;
        rx_pvt_ = pvt;
        if (pvt.rx_tow_sec <= 0.0 && prev_tow > 0.0) rx_pvt_.rx_tow_sec = prev_tow;
        has_rx_pos_ = true;
    }
    tracked_prns_ = tracked_prns;
}

double SearchManager::resolve_eval_tow(const PvtSolution& pvt) {
    int leap_secs = 18;
    auto utc = ConstellationManager::getInstance().getUtc();
    if (utc.isValid && utc.dt_ls > 0) leap_secs = utc.dt_ls;
    return l1if_c_search_resolve_eval_tow(
        static_cast<double>(std::time(nullptr)), leap_secs, pvt.valid, pvt.rx_tow_sec);
}

bool SearchManager::predict_az_el_doppler(uint8_t prn, double eval_tow, const PvtSolution& rx_pvt,
                                          double& az_deg, double& el_deg, double& doppler_hz, bool& from_eph)
{
    from_eph = false;
    if (prn > 32) return false;
    auto& cm = ConstellationManager::getInstance();
    Ephemeris eph{};
    if (cm.hasValidEphemeris(prn)) {
        Ephemeris candidate = cm.getEphemeris(prn);
        if (l1if_c_search_eph_is_fresh(candidate.toe, eval_tow)) {
            eph = candidate;
            from_eph = true;
        }
    }
    if (!from_eph && cm.hasValidAlmanac(prn)) {
        AlmanacEntry alm = cm.getAlmanac(prn);
        if (alm.health != 0) return false;
        eph.isValid  = true;
        eph.sqrta    = alm.sqrta;
        eph.ecc      = alm.ecc;
        eph.i0       = alm.i0;
        eph.omega0   = alm.omega0;
        eph.omega    = alm.omega;
        eph.m0       = alm.m0;
        eph.omegaDot = alm.omegaDot;
        eph.toe      = alm.toa;
        eph.toc      = alm.toa;
        eph.af0      = alm.af0;
        eph.af1      = alm.af1;
    } else if (!from_eph) {
        return false;
    }

    l1if_c_ephem_t c_eph = to_c_ephem(eph);
    return l1if_c_search_predict_az_el_doppler(
        &c_eph, eval_tow,
        rx_pvt.x_ecef, rx_pvt.y_ecef, rx_pvt.z_ecef,
        rx_pvt.lat_deg, rx_pvt.lon_deg, rx_pvt.clock_drift_ppb,
        &az_deg, &el_deg, &doppler_hz);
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
    int64_t elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_scan_time_).count();

    size_t tracked_cnt = 0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        tracked_cnt = tracked_prns_.size();
    }

    bool is_open_sky = (paradigm_ == SearchParadigm::OPEN_SKY_SCAN);
    if (l1if_c_search_should_trigger_scan(is_open_sky, has_almanac_or_fix, tracked_cnt, elapsed)) {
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
    search_ms_ = l1if_c_search_next_ms_window(search_ms_);
}

std::vector<SeedTarget> SearchManager::get_targets() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_;
}

size_t SearchManager::get_target_count() {
    std::lock_guard<std::mutex> lk(mtx_);
    return targets_.size();
}
