#pragma once
#include <unordered_map>
#include <mutex>
#include <cstdio>
#include "Ephemeris.h"

class ConstellationManager
{
public:
    static ConstellationManager &getInstance()
    {
        static ConstellationManager instance;
        return instance;
    }

    void reset()
    {
        std::lock_guard<std::mutex> lock(_mtx);
        _ephemerisDB.clear();
        _almanacDB.clear();
        _iono = {};
        _utc = {};
    }

    void commitEphemeris(int prn, const Ephemeris &ephem)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        _ephemerisDB[prn] = ephem;
    }

    bool hasValidEphemeris(int prn)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _ephemerisDB.count(prn) && _ephemerisDB[prn].isValid;
    }

    Ephemeris getEphemeris(int prn)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _ephemerisDB[prn];
    }

    // Returns true if this PRN was newly added to the Almanac
    bool commitAlmanac(int prn, const AlmanacEntry &alm)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        bool is_new = (!_almanacDB.count(prn) || !_almanacDB[prn].isValid);
        _almanacDB[prn] = alm;
        return is_new;
    }

    int getAlmanacCount()
    {
        std::lock_guard<std::mutex> lock(_mtx);
        int cnt = 0;
        for (const auto &kv : _almanacDB) {
            if (kv.second.isValid && kv.first >= 1 && kv.first <= 32) cnt++;
        }
        return cnt;
    }

    bool hasValidAlmanac(int prn)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _almanacDB.count(prn) && _almanacDB[prn].isValid;
    }

    AlmanacEntry getAlmanac(int prn)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _almanacDB[prn]; 
    }

    bool commitIono(const IonoParams &iono)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        bool first = !_iono.isValid;
        _iono = iono;
        return first;
    }

    IonoParams getIono()
    {
        std::lock_guard<std::mutex> lock(_mtx);
        return _iono;
    }

    bool commitUtc(const UtcParams &utc) {
        std::lock_guard<std::mutex> lock(_mtx);
        bool first = !_utc.isValid;
        _utc = utc;
        return first;
    }

    UtcParams getUtc() {
        std::lock_guard<std::mutex> lock(_mtx);
        return _utc;
    }

    void printEphemerisSanityCheck(int prn)
    {
        std::lock_guard<std::mutex> lock(_mtx);
        if (_ephemerisDB.find(prn) == _ephemerisDB.end() || !_ephemerisDB[prn].isValid)
        {
            printf("\n[DB] PRN %d: No valid ephemeris available to print.\n", prn);
            return;
        }

        Ephemeris e = _ephemerisDB[prn];

        printf("\n====================================================\n");
        printf("         EPHEMERIS SANITY CHECK: PRN %02d\n", e.prn);
        printf("====================================================\n");
        printf(" [CLOCK]\n");
        printf("   Week Number : %u\n", e.weekNumber);
        printf("   TOC (Time)  : %u sec\n", e.toc);
        printf("   af0 (Bias)  : %e sec\n", e.af0);
        printf("   af1 (Drift) : %e sec/sec\n", e.af1);

        printf("\n [ORBIT]\n");
        printf("   Eccentricity (ecc) : %f  <-- Should be ~0.01\n", e.ecc);
        printf("   Sqrt(A)            : %f  <-- Should be ~5153\n", e.sqrta);
        printf("   Inclination (i0)   : %f rad <-- Should be ~0.95\n", e.i0);
        printf("   Long. Node (Omega0): %f rad\n", e.omega0);
        printf("   Arg. Perigee (omega): %e rad\n", e.omega);
        printf("   Mean Anomaly (M0)  : %e rad\n", e.m0);
        printf("====================================================\n");
    }

private:
    ConstellationManager() = default;
    std::unordered_map<int, Ephemeris> _ephemerisDB;
    std::unordered_map<int, AlmanacEntry> _almanacDB;
    IonoParams _iono;
    UtcParams _utc;
    std::mutex _mtx;
};