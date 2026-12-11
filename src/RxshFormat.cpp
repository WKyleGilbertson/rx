#include "RxshFormat.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

constexpr double kSpeedOfLightMps = 299792458.0;
constexpr double kMetersPerUs     = kSpeedOfLightMps * 1e-6;

void format_ddm(double deg, bool is_lon, char* buf, size_t len) {
    if (!buf || len == 0U) return;
    if (!std::isfinite(deg)) {
        std::snprintf(buf, len, "---");
        return;
    }
    const char hemi = is_lon ? (deg >= 0.0 ? 'E' : 'W')
                             : (deg >= 0.0 ? 'N' : 'S');
    const double abs_deg = std::fabs(deg);
    int d = static_cast<int>(std::floor(abs_deg));
    const double minutes = (abs_deg - static_cast<double>(d)) * 60.0;
    long long min_1e5 = std::llround(minutes * 100000.0);
    if (min_1e5 >= 6000000LL) {
        d += 1;
        min_1e5 = 0;
    }
    const double rounded_min = static_cast<double>(min_1e5) / 100000.0;
    std::snprintf(buf, len, is_lon ? "%03d° %08.5f' %c" : "%02d° %08.5f' %c",
                  d, rounded_min, hemi);
}

} // namespace

void rxsh_format_lat_ddm(double lat_deg, char* buf, size_t len) {
    format_ddm(lat_deg, false, buf, len);
}

void rxsh_format_lon_ddm(double lon_deg, char* buf, size_t len) {
    format_ddm(lon_deg, true, buf, len);
}

void rxsh_format_git_ci(const char* src, size_t max_len, char* buf, size_t len) {
    if (!buf || len == 0U) return;
    if (!src || max_len == 0U) {
        std::snprintf(buf, len, "---");
        return;
    }
    const size_t n = std::min<size_t>(strnlen(src, max_len), 8U);
    std::snprintf(buf, len, n == 0U ? "---" : "%.*s", static_cast<int>(n), src);
}

void rxsh_format_clock_bias_us_m(double clock_bias_m, char* buf, size_t len) {
    if (!buf || len == 0U) return;
    if (!std::isfinite(clock_bias_m)) {
        std::snprintf(buf, len, "---");
        return;
    }
    const double bias_us = clock_bias_m / kMetersPerUs;
    const double bias_m  = bias_us * kMetersPerUs;
    std::snprintf(buf, len, "%+.3f us (%+.1f m)", bias_us, bias_m);
}

void rxsh_format_mag_angle(float smooth_mag, float smooth_angle_deg, char* buf, size_t len) {
    if (!buf || len == 0U) return;
    const double mag_log = (smooth_mag > 0.0f && std::isfinite(smooth_mag))
                               ? std::log(static_cast<double>(smooth_mag))
                               : 0.0;
    const double ang_deg = std::isfinite(smooth_angle_deg)
                               ? static_cast<double>(smooth_angle_deg)
                               : 0.0;
    std::snprintf(buf, len, "%2.0f < %3.0f", mag_log, ang_deg);
}
