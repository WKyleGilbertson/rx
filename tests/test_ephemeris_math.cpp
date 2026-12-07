#include "EphemerisMath.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

constexpr double DEG_TO_RAD = M_PI / 180.0;

bool approx_eq(double a, double b, double tol) {
    return std::fabs(a - b) <= tol;
}

double wrap_angle_diff_deg(double a, double b) {
    double d = std::fmod(a - b + 540.0, 360.0) - 180.0;
    return std::fabs(d);
}

void enu_to_sv_ecef(double rx_x, double rx_y, double rx_z,
                    double lat_deg, double lon_deg,
                    double az_deg, double el_deg, double range_m,
                    double& sv_x, double& sv_y, double& sv_z)
{
    double phi = lat_deg * DEG_TO_RAD;
    double lam = lon_deg * DEG_TO_RAD;
    double az  = az_deg  * DEG_TO_RAD;
    double el  = el_deg  * DEG_TO_RAD;

    double e = range_m * std::cos(el) * std::sin(az);
    double n = range_m * std::cos(el) * std::cos(az);
    double u = range_m * std::sin(el);

    double sin_phi = std::sin(phi), cos_phi = std::cos(phi);
    double sin_lam = std::sin(lam), cos_lam = std::cos(lam);

    double dx = -sin_lam * e - sin_phi * cos_lam * n + cos_phi * cos_lam * u;
    double dy =  cos_lam * e - sin_phi * sin_lam * n + cos_phi * sin_lam * u;
    double dz =                cos_phi * n           + sin_phi * u;

    sv_x = rx_x + dx;
    sv_y = rx_y + dy;
    sv_z = rx_z + dz;
}

void test_lla_ecef_roundtrip() {
    struct Point {
        const char* name;
        double lat_deg;
        double lon_deg;
        double alt_m;
    };

    const Point cases[] = {
        {"North Pole (MSL)",      90.0,      0.0,     0.0},
        {"North Pole (+500m)",    90.0,      0.0,   500.0},
        {"South Pole (MSL)",     -90.0,      0.0,     0.0},
        {"South Pole (2835m)",   -90.0,      0.0,  2835.0},
        {"Near North Pole",       89.999,   45.0,   100.0},
        {"Near South Pole",      -89.999, -120.0,   200.0},
        {"Equator Prime",          0.0,      0.0,     0.0},
        {"Equator +90E",           0.0,     90.0,     0.0},
        {"Equator -90W",           0.0,    -90.0,  1000.0},
        {"Equator 180",            0.0,    180.0,   -50.0},
        {"Equator -179.5",         0.0,   -179.5,  5000.0},
        {"Louisville CO",         39.9778, -105.1319, 1626.0},
        {"Sydney AU",            -33.8688,  151.2093,   58.0},
    };

    for (const auto& pt : cases) {
        double x = 0.0, y = 0.0, z = 0.0;
        EphemerisMath::lla_to_ecef(pt.lat_deg, pt.lon_deg, pt.alt_m, x, y, z);

        double lat2 = 0.0, lon2 = 0.0, alt2 = 0.0;
        EphemerisMath::ecef_to_lla(x, y, z, lat2, lon2, alt2);

        double x2 = 0.0, y2 = 0.0, z2 = 0.0;
        EphemerisMath::lla_to_ecef(lat2, lon2, alt2, x2, y2, z2);

        double err_m = std::sqrt((x2 - x) * (x2 - x) +
                                 (y2 - y) * (y2 - y) +
                                 (z2 - z) * (z2 - z));
        assert(std::isfinite(lat2) && std::isfinite(lon2) && std::isfinite(alt2));
        assert(err_m < 1e-3);
        assert(std::fabs(alt2 - pt.alt_m) < 1e-3);
        assert(std::fabs(lat2 - pt.lat_deg) < 1e-8);
        if (std::fabs(pt.lat_deg) < 89.9999) {
            assert(wrap_angle_diff_deg(lon2, pt.lon_deg) < 1e-8);
        }
    }

    // Verify canonical WGS-84 axes and origin guard
    const double wgs84_b = EphemerisMath::WGS84_A * std::sqrt(1.0 - EphemerisMath::WGS84_E2);
    double x = 0.0, y = 0.0, z = 0.0;
    EphemerisMath::lla_to_ecef(0.0, 0.0, 0.0, x, y, z);
    assert(approx_eq(x, EphemerisMath::WGS84_A, 1e-6));
    assert(approx_eq(y, 0.0, 1e-6));
    assert(approx_eq(z, 0.0, 1e-6));

    EphemerisMath::lla_to_ecef(90.0, 0.0, 0.0, x, y, z);
    assert(approx_eq(x, 0.0, 1e-6));
    assert(approx_eq(y, 0.0, 1e-6));
    assert(approx_eq(z, wgs84_b, 1e-6));

    double lat0 = 1.0, lon0 = 1.0, alt0 = 1.0;
    EphemerisMath::ecef_to_lla(0.0, 0.0, 0.0, lat0, lon0, alt0);
    assert(lat0 == 0.0 && lon0 == 0.0 && alt0 == 0.0);
}

void test_compute_az_el() {
    struct Site {
        double lat_deg;
        double lon_deg;
        double alt_m;
    };
    const Site sites[] = {
        {39.9778, -105.1319, 1626.0},
        { 0.0,       0.0,       0.0},
    };
    const double range_m = 2.0e7;

    for (const auto& s : sites) {
        double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
        EphemerisMath::lla_to_ecef(s.lat_deg, s.lon_deg, s.alt_m, rx_x, rx_y, rx_z);

        // Zenith and Nadir
        double sv_x = 0.0, sv_y = 0.0, sv_z = 0.0;
        double az = 0.0, el = 0.0;
        enu_to_sv_ecef(rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, 0.0, 90.0, range_m, sv_x, sv_y, sv_z);
        EphemerisMath::compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, az, el);
        assert(std::isfinite(az) && std::isfinite(el));
        assert(az >= 0.0 && az < 360.0);
        assert(approx_eq(el, 90.0, 1e-8));

        enu_to_sv_ecef(rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, 0.0, -90.0, range_m, sv_x, sv_y, sv_z);
        EphemerisMath::compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, az, el);
        assert(approx_eq(el, -90.0, 1e-8));

        // Cardinal horizon and oblique directions
        struct Target { double az; double el; };
        const Target targets[] = {
            {  0.0,  0.0},
            { 90.0,  0.0},
            {180.0,  0.0},
            {270.0,  0.0},
            { 45.0, 45.0},
            {135.0, 30.0},
            {315.0, 60.0},
        };
        for (const auto& t : targets) {
            enu_to_sv_ecef(rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, t.az, t.el, range_m, sv_x, sv_y, sv_z);
            EphemerisMath::compute_az_el(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, s.lat_deg, s.lon_deg, az, el);
            assert(az >= 0.0 && az < 360.0);
            assert(wrap_angle_diff_deg(az, t.az) < 1e-8);
            assert(approx_eq(el, t.el, 1e-8));
        }
    }
}

void test_tropo_and_iono_bounds() {
    // 1. Tropospheric delay bounds & monotonicity
    assert(EphemerisMath::saastamoinen_tropo_delay(-5.0, 0.0) == 0.0);
    assert(EphemerisMath::saastamoinen_tropo_delay(0.0, 0.0) == 0.0);
    assert(EphemerisMath::saastamoinen_tropo_delay(1.9, 0.0) == 0.0);

    double t_zenith_msl = EphemerisMath::saastamoinen_tropo_delay(90.0, 0.0);
    double t_45_msl     = EphemerisMath::saastamoinen_tropo_delay(45.0, 0.0);
    double t_15_msl     = EphemerisMath::saastamoinen_tropo_delay(15.0, 0.0);
    double t_5_msl      = EphemerisMath::saastamoinen_tropo_delay(5.0, 0.0);
    assert(t_zenith_msl > 2.2 && t_zenith_msl < 2.6);
    assert(t_5_msl > 20.0 && t_5_msl < 30.0);
    assert(t_5_msl > t_15_msl && t_15_msl > t_45_msl && t_45_msl > t_zenith_msl);

    double t_30_msl  = EphemerisMath::saastamoinen_tropo_delay(30.0, 0.0);
    double t_30_co   = EphemerisMath::saastamoinen_tropo_delay(30.0, 1626.0);
    double t_30_high = EphemerisMath::saastamoinen_tropo_delay(30.0, 5000.0);
    assert(t_30_msl > t_30_co && t_30_co > t_30_high && t_30_high > 0.0);

    double t_clamped_lo = EphemerisMath::saastamoinen_tropo_delay(30.0, -100.0);
    double t_clamped_hi = EphemerisMath::saastamoinen_tropo_delay(30.0, 20000.0);
    assert(std::isfinite(t_clamped_lo) && approx_eq(t_clamped_lo, t_30_msl, 1e-12));
    assert(std::isfinite(t_clamped_hi) && t_clamped_hi > 0.0 && t_clamped_hi < t_30_high);

    // 2. Klobuchar ionospheric delay bounds (typical GPS broadcast parameters)
    IonoParams invalid_iono = {};
    assert(EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0, 45.0, 75600.0, invalid_iono) == 0.0);

    IonoParams iono = {};
    iono.isValid  = true;
    iono.alpha[0] =  1.1176e-8;
    iono.alpha[1] =  1.4901e-8;
    iono.alpha[2] = -5.9605e-8;
    iono.alpha[3] = -5.9605e-8;
    iono.beta[0]  =  9.0112e4;
    iono.beta[1]  =  0.0;
    iono.beta[2]  = -1.9661e5;
    iono.beta[3]  =  6.5536e4;

    assert(EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0, 1.5, 75600.0, iono) == 0.0);

    // Louisville CO (-105.13 deg => UTC-7h): local midnight ~ 25200s GPS, local 14:00 ~ 75600s GPS
    const double t_night = 25200.0;
    const double t_day   = 75600.0;

    double i_night_zen = EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0, 90.0, t_night, iono);
    double i_night_low = EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0,  5.0, t_night, iono);
    double i_day_zen   = EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0, 90.0, t_day,   iono);
    double i_day_low   = EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0,  5.0, t_day,   iono);

    assert(i_night_zen > 1.4 && i_night_zen < 1.6);
    assert(i_night_low > 4.0 && i_night_low < 5.5);
    assert(i_day_zen > i_night_zen && i_day_zen > 2.0 && i_day_zen < 25.0);
    assert(i_day_low > i_day_zen && i_day_low > 5.0 && i_day_low < 80.0);

    // 3. Combined compute_atmos_delay_m consistency
    double rx_x = 0.0, rx_y = 0.0, rx_z = 0.0;
    EphemerisMath::lla_to_ecef(39.9778, -105.1319, 1626.0, rx_x, rx_y, rx_z);
    double sv_x = 0.0, sv_y = 0.0, sv_z = 0.0;
    enu_to_sv_ecef(rx_x, rx_y, rx_z, 39.9778, -105.1319, 180.0, 30.0, 2.0e7, sv_x, sv_y, sv_z);

    ConstellationManager::getInstance().commitIono(invalid_iono);
    double atmos_tropo_only = EphemerisMath::compute_atmos_delay_m(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, t_day);
    assert(approx_eq(atmos_tropo_only, t_30_co, 1e-6));

    ConstellationManager::getInstance().commitIono(iono);
    double atmos_total = EphemerisMath::compute_atmos_delay_m(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, t_day);
    double expected_iono = EphemerisMath::klobuchar_iono_delay(39.9778, -105.1319, 180.0, 30.0, t_day, iono);
    assert(approx_eq(atmos_total, t_30_co + expected_iono, 1e-6));

    // Origin guard and below-horizon guard
    assert(EphemerisMath::compute_atmos_delay_m(sv_x, sv_y, sv_z, 0.0, 0.0, 0.0, t_day) == 0.0);
    enu_to_sv_ecef(rx_x, rx_y, rx_z, 39.9778, -105.1319, 180.0, 1.0, 2.0e7, sv_x, sv_y, sv_z);
    assert(EphemerisMath::compute_atmos_delay_m(sv_x, sv_y, sv_z, rx_x, rx_y, rx_z, t_day) == 0.0);
}

} // namespace

int main() {
    test_lla_ecef_roundtrip();
    test_compute_az_el();
    test_tropo_and_iono_bounds();
    std::printf("[PASS] test_ephemeris_math\n");
    return 0;
}
