#!/usr/bin/env python3
import sys
import os
import re
import math
from datetime import datetime
from collections import Counter

# Surveyed reference coordinates (Louisville, CO)
REF_LAT = 39.983378321868884
REF_LON = -105.13598495162547
REF_ALT = 1625.0
DEG_TO_M_LAT = 111034.6
DEG_TO_M_LON = 111319.5 * math.cos(math.radians(REF_LAT))

def parse_iso_utc(ts_str):
    try:
        return datetime.strptime(ts_str, "%Y-%m-%dT%H:%M:%S.%fZ").timestamp()
    except Exception:
        return None

def audit_logs(nav_path="/tmp/l1if/nav_debug.log", trkd_path="/tmp/l1if/l1iftrkd.log"):
    print("=" * 76)
    print("                     L1IF OVERNIGHT SOAK AUDIT REPORT")
    print("=" * 76)

    # --- 1. Audit l1iftrkd.log ---
    trkd_banners = []
    assign_events = []
    zombie_events = []
    disabled_events = 0

    if os.path.exists(trkd_path):
        with open(trkd_path, "r", errors="replace") as f:
            for line in f:
                if "=== l1iftrkd" in line:
                    trkd_banners.append(line.strip())
                elif "[+] ASSIGN CH" in line:
                    assign_events.append(line.strip())
                elif "ZOMBIE WATCHDOG" in line:
                    zombie_events.append(line.strip())
                elif "Disabled CH" in line:
                    disabled_events += 1
    else:
        print(f"[!] Warning: {trkd_path} not found.")

    # --- 2. Audit nav_debug.log ---
    if not os.path.exists(nav_path):
        print(f"[-] Error: {nav_path} not found.")
        return

    rxsh_banners = []
    startup_states = []
    pps_jams = []
    rtc_steps = []
    ekf_resets = []
    outliers = []
    evictions = Counter()
    early_no_subframe = []
    scan_dopplers_sample = []

    pvt_count = 0
    first_utc_str = None
    last_utc_str = None
    first_ts = None
    last_ts = None
    prev_ts = None

    gaps = []  # (gap_sec, prev_utc_str, curr_utc_str)
    prev_utc_str = None

    # Welford online stats for East, North, Alt errors
    n_stat = 0
    mean_e = mean_n = mean_u = 0.0
    m2_e = m2_n = m2_u = 0.0
    max_horiz_err = 0.0
    max_vert_err = 0.0
    min_svs = 99
    max_svs = 0
    min_pdop = 99.9
    max_pdop = 0.0
    waas_fix_epochs = 0

    prev_clk_bias = None
    clk_rollovers = 0

    re_pvt = re.compile(
        r"PVT 3D FIX \((\d+) SVs \[(\d+) WAAS\], PDOP ([\d.]+)\) \[([^\]]+)\]: "
        r"Lat ([-\d.]+), Lon ([-\d.]+), Alt ([-\d.]+) m .*? ClkBias: ([+-]?[\d.]+) ms"
    )
    re_scan_row = re.compile(r"^\s*(\d+)\s*\|\s*([+-]?\d+(?:\.\d+)?)\s*\|\s*([+-]?\d+)\s*\|")

    with open(nav_path, "r", errors="replace") as f:
        for line in f:
            s = line.strip()
            if "GitCI:" in s and s.startswith("rxsh"):
                rxsh_banners.append(s)
            elif "[+] Startup State:" in s:
                startup_states.append(s)
            elif "Hardware 1PPS jam-synced" in s:
                pps_jams.append(s)
            elif "Steered System & RTC Clock" in s:
                rtc_steps.append(s)
            elif "PVT Integrity lost" in s:
                ekf_resets.append(s)
            elif "Outlier satellite dropped" in s:
                outliers.append(s)
            elif "EVICTED PRN" in s:
                if "No Subframe Sync" in s:
                    evictions["No Subframe Sync"] += 1
                    if pvt_count < 300:  # First 60s of run
                        early_no_subframe.append(s)
                else:
                    evictions["Lost Lock"] += 1
            elif len(scan_dopplers_sample) < 8:
                m_sc = re_scan_row.match(line)
                if m_sc:
                    scan_dopplers_sample.append(f"PRN {int(m_sc.group(1)):02d}: {m_sc.group(2)} Hz")

            if "PVT 3D FIX" in s:
                m = re_pvt.search(s)
                if not m:
                    continue
                svs = int(m.group(1))
                waas = int(m.group(2))
                pdop = float(m.group(3))
                utc_str = m.group(4)
                lat = float(m.group(5))
                lon = float(m.group(6))
                alt = float(m.group(7))
                clk_ms = float(m.group(8))

                pvt_count += 1
                if first_utc_str is None:
                    first_utc_str = utc_str
                last_utc_str = utc_str

                ts = parse_iso_utc(utc_str)
                if ts is not None:
                    if first_ts is None:
                        first_ts = ts
                    last_ts = ts
                    if prev_ts is not None:
                        dt = ts - prev_ts
                        if dt > 1.0:  # Gap > 1.0 sec (missed >4 consecutive 5 Hz fixes)
                            gaps.append((dt, prev_utc_str, utc_str))
                    prev_ts = ts
                    prev_utc_str = utc_str

                if prev_clk_bias is not None and abs(clk_ms - prev_clk_bias) > 0.5:
                    clk_rollovers += 1
                prev_clk_bias = clk_ms

                min_svs = min(min_svs, svs)
                max_svs = max(max_svs, svs)
                min_pdop = min(min_pdop, pdop)
                max_pdop = max(max_pdop, pdop)
                if waas > 0:
                    waas_fix_epochs += 1

                err_n = (lat - REF_LAT) * DEG_TO_M_LAT
                err_e = (lon - REF_LON) * DEG_TO_M_LON
                err_u = alt - REF_ALT
                h_err = math.hypot(err_e, err_n)
                max_horiz_err = max(max_horiz_err, h_err)
                max_vert_err = max(max_vert_err, abs(err_u))

                n_stat += 1
                de = err_e - mean_e
                mean_e += de / n_stat
                m2_e += de * (err_e - mean_e)

                dn = err_n - mean_n
                mean_n += dn / n_stat
                m2_n += dn * (err_n - mean_n)

                du = err_u - mean_u
                mean_u += du / n_stat
                m2_u += du * (err_u - mean_u)

    # --- 3. Print Executive Summary ---
    print("\n[1] VERSION & GIT HASH VERIFICATION")
    print(f"    rxsh Banner   : {rxsh_banners[-1] if rxsh_banners else 'NONE'}")
    print(f"    l1iftrkd      : {trkd_banners[-1] if trkd_banners else 'NONE'}")
    print(f"    Startup Mode  : {startup_states[-1] if startup_states else 'NONE'}")

    print("\n[2] FINE-DOPPLER ACQUISITION & STARTUP PULL-IN")
    print(f"    First Scan Dop: {', '.join(scan_dopplers_sample[:6]) if scan_dopplers_sample else 'None'}")
    print(f"    Total Assigns : {len(assign_events)} channel assignments | {disabled_events} disables")
    print(f"    Startup False-Lock Evictions (<60s): {len(early_no_subframe)}")
    for ev in early_no_subframe[:5]:
        print(f"      -> {ev}")

    print("\n[3] 5 Hz PVT CONTINUITY & TIMING")
    dur_hr = ((last_ts - first_ts) / 3600.0) if (first_ts and last_ts) else 0.0
    print(f"    Span (UTC)    : {first_utc_str}  -->  {last_utc_str} ({dur_hr:.2f} hrs)")
    print(f"    Total 3D Fixes: {pvt_count:,} epochs | WAAS-Aided: {waas_fix_epochs:,} ({100.0*waas_fix_epochs/max(1,pvt_count):.1f}%)")
    print(f"    SVs in Fix    : min={min_svs if pvt_count else 0}, max={max_svs} | PDOP: {min_pdop:.2f} .. {max_pdop:.2f}")
    print(f"    1PPS / Clock  : {len(pps_jams)} 1PPS jam-syncs | {len(rtc_steps)} RTC steps | {clk_rollovers} (+/-0.5ms) rollovers")
    print(f"    Fix Dropouts  : {len(gaps)} gaps > 1.0s")
    for dt, t0, t1 in gaps[:10]:
        print(f"      -> GAP of {dt:.2f}s between {t0} and {t1}")

    if n_stat > 1:
        std_e = math.sqrt(m2_e / n_stat)
        std_n = math.sqrt(m2_n / n_stat)
        std_u = math.sqrt(m2_u / n_stat)
        print("\n[4] POSITION ACCURACY (vs. Surveyed Reference)")
        print(f"    East Error    : mean={mean_e:+.2f} m | 1-sigma={std_e:.2f} m")
        print(f"    North Error   : mean={mean_n:+.2f} m | 1-sigma={std_n:.2f} m")
        print(f"    Vert Error    : mean={mean_u:+.2f} m | 1-sigma={std_u:.2f} m")
        print(f"    Max Excursion : Horiz={max_horiz_err:.2f} m | Vert={max_vert_err:.2f} m")

    print("\n[5] HARDWARE & TRACKING HEALTH ANOMALIES")
    print(f"    Zombie Resets : {len(zombie_events)}")
    for z in zombie_events[:5]:
        print(f"      -> {z}")
    print(f"    EKF Resets    : {len(ekf_resets)}")
    print(f"    Outliers Drop : {len(outliers)}")
    print(f"    Evictions     : Lost Lock={evictions['Lost Lock']} | No Subframe Sync={evictions['No Subframe Sync']}")
    print("=" * 76)


def resolve_log(filename):
    local_tmp = os.path.join(os.environ.get("L1IF_LOG_DIR", "/tmp/l1if"), filename)
    if os.path.exists(local_tmp):
        return local_tmp
    if os.path.exists(filename):
        return filename
    os.makedirs("logs", exist_ok=True)
    cached = os.path.join("logs", filename)
    host = os.environ.get("BEAGLEV_HOST", "beagle@192.168.50.5")
    os.system(f"rsync -az {host}:/tmp/l1if/{filename} {cached} 2>/dev/null")
    return cached if os.path.exists(cached) else local_tmp

if __name__ == "__main__":
    nav_f = sys.argv[1] if len(sys.argv) > 1 else resolve_log("nav_debug.log")
    trk_f = sys.argv[2] if len(sys.argv) > 2 else resolve_log("l1iftrkd.log")
    audit_logs(nav_f, trk_f)
