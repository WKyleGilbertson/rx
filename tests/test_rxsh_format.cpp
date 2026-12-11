#include "RxshFormat.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

static void expect_eq(const char* got, const char* expected) {
    if (std::strcmp(got, expected) != 0) {
        std::fprintf(stderr, "FAIL: got \"%s\", expected \"%s\"\n", got, expected);
        assert(false);
    }
}

int main() {
    char buf[64]{};

    // Standard aviation DDM examples (Boulder, CO)
    rxsh_format_lat_ddm(39.0 + 59.00244 / 60.0, buf, sizeof(buf));
    expect_eq(buf, "39° 59.00244' N");

    rxsh_format_lon_ddm(-(105.0 + 8.15940 / 60.0), buf, sizeof(buf));
    expect_eq(buf, "105° 08.15940' W");

    // Southern / Eastern hemispheres and zero-padding
    rxsh_format_lat_ddm(-(5.0 + 3.0 / 60.0), buf, sizeof(buf));
    expect_eq(buf, "05° 03.00000' S");

    rxsh_format_lon_ddm(5.0 + 3.0 / 60.0, buf, sizeof(buf));
    expect_eq(buf, "005° 03.00000' E");

    // Zero coordinates
    rxsh_format_lat_ddm(0.0, buf, sizeof(buf));
    expect_eq(buf, "00° 00.00000' N");

    rxsh_format_lon_ddm(0.0, buf, sizeof(buf));
    expect_eq(buf, "000° 00.00000' E");

    // Rounding rollover at 59.999995' -> increment degrees and reset minutes to 00.00000'
    rxsh_format_lat_ddm(39.0 + 59.999996 / 60.0, buf, sizeof(buf));
    expect_eq(buf, "40° 00.00000' N");

    rxsh_format_lon_ddm(-(179.0 + 59.999996 / 60.0), buf, sizeof(buf));
    expect_eq(buf, "180° 00.00000' W");

    // Just below rollover stays at 59.99999'
    rxsh_format_lat_ddm(39.0 + 59.999994 / 60.0, buf, sizeof(buf));
    expect_eq(buf, "39° 59.99999' N");

    // Non-finite guard
    rxsh_format_lat_ddm(std::numeric_limits<double>::quiet_NaN(), buf, sizeof(buf));
    expect_eq(buf, "---");

    // Verify 80-column fit for rxsh Page 2 Position line
    char lat_b[32], lon_b[32], line[128];
    rxsh_format_lat_ddm(39.0 + 59.00244 / 60.0, lat_b, sizeof(lat_b));
    rxsh_format_lon_ddm(-(105.0 + 8.15940 / 60.0), lon_b, sizeof(lon_b));
    std::snprintf(line, sizeof(line), "Position  : %s | %s | Alt: %.1f m", lat_b, lon_b, 1631.4);
    expect_eq(line, "Position  : 39° 59.00244' N | 105° 08.15940' W | Alt: 1631.4 m");
    // Display columns: UTF-8 byte len minus 2 extra bytes for the two '°' symbols, plus 2 col indent
    assert((std::strlen(line) - 2U + 2U) <= 80U);

    // GitCI normalization to 8 characters
    rxsh_format_git_ci("abcdef1234567890", 16, buf, sizeof(buf));
    expect_eq(buf, "abcdef12");
    rxsh_format_git_ci("12345678-dirty", 14, buf, sizeof(buf));
    expect_eq(buf, "12345678");
    rxsh_format_git_ci("unknown", 12, buf, sizeof(buf));
    expect_eq(buf, "unknown");
    rxsh_format_git_ci("", 12, buf, sizeof(buf));
    expect_eq(buf, "---");

    // Clock bias in us and meters (c = 299792458.0 m/s)
    rxsh_format_clock_bias_us_m(12.345 * 299.792458, buf, sizeof(buf));
    expect_eq(buf, "+12.345 us (+3700.9 m)");
    rxsh_format_clock_bias_us_m(-12.345 * 299.792458, buf, sizeof(buf));
    expect_eq(buf, "-12.345 us (-3700.9 m)");
    rxsh_format_clock_bias_us_m(std::numeric_limits<double>::infinity(), buf, sizeof(buf));
    expect_eq(buf, "---");

    // Mag < A° formatting matching rxsh Page 1
    rxsh_format_mag_angle(static_cast<float>(std::exp(11.0)), 15.0f, buf, sizeof(buf));
    expect_eq(buf, "11 <  15");
    rxsh_format_mag_angle(0.0f, 0.0f, buf, sizeof(buf));
    expect_eq(buf, " 0 <   0");

    std::printf("[PASS] test_rxsh_format\n");
    return 0;
}
