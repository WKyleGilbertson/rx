#pragma once

#include <cstddef>

// Format signed decimal degrees as aviation Degrees + Decimal Minutes (DDM)
// with 5 decimal places on minutes (0.00001' ~= 1.85 cm) and rollover handling:
//   Latitude:  "%02d° %08.5f' %c" (N/S)
//   Longitude: "%03d° %08.5f' %c" (E/W)
void rxsh_format_lat_ddm(double lat_deg, char* buf, size_t len);
void rxsh_format_lon_ddm(double lon_deg, char* buf, size_t len);

// Normalize a firmware/stack GitCI hash to at most 8 characters ("---" if empty).
void rxsh_format_git_ci(const char* src, size_t max_len, char* buf, size_t len);

// Format receiver clock bias in microseconds with equivalent meters in parentheses
// using c = 299792458.0 m/s (e.g., "+12.345 us (+3700.9 m)").
void rxsh_format_clock_bias_us_m(double clock_bias_m, char* buf, size_t len);

// Format prompt correlator magnitude (ln) and phase angle matching rxsh Page 1 ("Mag < A°").
void rxsh_format_mag_angle(float smooth_mag, float smooth_angle_deg, char* buf, size_t len);
