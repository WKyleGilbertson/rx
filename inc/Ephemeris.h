#pragma once
#include <cstdint>

struct Ephemeris {
    int prn = 0;
    bool isValid = false;
    bool isVerified = false; // True when confirmed by live broadcast cross-check (DO-229)

    // --- Subframe 1: Clock Data ---
    uint32_t weekNumber = 0;
    uint32_t toc = 0;    // Time of Clock
    double   af0 = 0.0;  // Clock Bias
    double   af1 = 0.0;  // Clock Drift
    double   af2 = 0.0;  // Clock Drift Rate
    double   tgd = 0.0;  // Group Delay Differential (sec)

    // --- Subframe 2: Orbit Data Part 1 ---
    uint32_t toe = 0;    // Time of Ephemeris
    double   ecc = 0.0;  // Eccentricity
    double   sqrta = 0.0;// Square root of semi-major axis
    double   m0 = 0.0;   // Mean anomaly at reference time
    double   crs = 0.0;
    double   cuc = 0.0;
    double   dn = 0.0;
    double   cus = 0.0;

    // --- Subframe 3: Orbit Data Part 2 ---
    double   i0 = 0.0;       // Inclination angle at reference time
    double   omega0 = 0.0;   // Longitude of ascending node
    double   omega = 0.0;    // Argument of perigee
    double   omegaDot = 0.0; // Rate of right ascension
    double   iDot = 0.0;     // Rate of inclination angle
    double   cic = 0.0;
    double   cis = 0.0;
    double   crc = 0.0;
};

struct WaasEphemeris {
    bool     isValid = false;
    uint32_t toa = 0;       // Time of Applicability (sec of day)
    uint8_t  ura = 15;      // User Range Accuracy (15 = Do Not Use)
    double   x = 0.0;       // ECEF X position (m)
    double   y = 0.0;       // ECEF Y position (m)
    double   z = 0.0;       // ECEF Z position (m)
    double   vx = 0.0;      // Velocity X (m/s)
    double   vy = 0.0;      // Velocity Y (m/s)
    double   vz = 0.0;      // Velocity Z (m/s)
    double   ax = 0.0;      // Acceleration X (m/s^2)
    double   ay = 0.0;      // Acceleration Y (m/s^2)
    double   az = 0.0;      // Acceleration Z (m/s^2)
    double   af0 = 0.0;     // Clock bias (s)
    double   af1 = 0.0;     // Clock drift (s/s)
};

struct AlmanacEntry {
    int      prn = 0;
    bool     isValid = false;
    uint8_t  health = 0xFF;
    uint32_t toa = 0;        // Almanac reference time (sec)
    uint32_t week = 0;       // Almanac week
    double   ecc = 0.0;      // Eccentricity
    double   i0 = 0.0;       // Inclination (rad, 0.30*pi + delta_i)
    double   omegaDot = 0.0; // Rate of right ascension (rad/s)
    double   sqrta = 0.0;    // Sqrt(A) (m^1/2)
    double   omega0 = 0.0;   // Longitude of ascending node (rad)
    double   omega = 0.0;    // Argument of perigee (rad)
    double   m0 = 0.0;       // Mean anomaly (rad)
    double   af0 = 0.0;      // Clock bias (s)
    double   af1 = 0.0;      // Clock drift (s/s)
};

struct IonoParams {
    bool   isValid = false;
    double alpha[4] = {0.0, 0.0, 0.0, 0.0};
    double beta[4]  = {0.0, 0.0, 0.0, 0.0};
};

struct UtcParams {
    bool isValid = false;
    double A0 = 0.0;
    double A1 = 0.0;
    int tot = 0;
    int WNt = 0;
    int dt_ls = 18;    // Current leap seconds
    int dt_lsf = 18;   // Future leap seconds
    int wn_lsf = 0;
    int dn = 0;
};