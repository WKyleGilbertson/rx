#!/usr/bin/env python3
import glob
import math
import os
import re
import sys
from collections import Counter
from datetime import datetime, timezone

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools"))
try:
    import l1if_proto as proto
except ImportError:
    proto = None

# 9.78-hour RTK-surveyed antenna phase center (Louisville, CO; WGS-84)
REF_LAT = 39.98337652
REF_LON = -105.13598834
REF_ALT = 1629.707
DEG_TO_M_LAT = 111034.6
DEG_TO_M_LON = 111319.5 * math.cos(math.radians(REF_LAT))
C_MPS = 299792458.0
GPS_EPOCH_UNIX = 315964800.0
LEAP_SECS = 18.0


def gps_to_unix(week: int, tow: float, fallback_unix: float) -> float:
    if week > 0 and tow >= 0.0:
        full_wk = week + 2048 if week < 1024 else week
        return GPS_EPOCH_UNIX + full_wk * 604800.0 + tow - LEAP_SECS
    return float(fallback_unix)


def fmt_iso_utc(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def parse_iso_utc(ts_str: str):
    try:
        return datetime.strptime(ts_str, "%Y-%m-%dT%H:%M:%S.%fZ").replace(tzinfo=timezone.utc).timestamp()
    except Exception:
        return None


def find_latest_bin(log_dir: str):
    bins = sorted(glob.glob(os.path.join(log_dir, "nav_*.bin")), key=os.path.getmtime)
    return bins[-1] if bins else None


def resolve_log_dir() -> str:
    local_dir = os.environ.get("L1IF_LOG_DIR", "/tmp/l1if")
    if find_latest_bin(local_dir) or os.path.exists(os.path.join(local_dir, "nav_debug.log")):
        return local_dir
    os.makedirs("logs", exist_ok=True)
    host = os.environ.get("BEAGLEV_HOST", "beagle@192.168.50.5")
    os.system(
        f"rsync -az --include='nav_*.bin' --include='nav_debug.log' "
        f"--include='l1iftrkd.log' --exclude='*' {host}:/tmp/l1if/ logs/ 2>/dev/null"
    )
    return "logs"


def audit_logs(nav_arg=None, trkd_path=None):
    log_dir = resolve_log_dir() if not nav_arg else os.environ.get("L1IF_LOG_DIR", "/tmp/l1if")
    if trkd_path is None:
        trkd_path = os.path.join(log_dir, "l1iftrkd.log")

    bin_path = None
    nav_log_path = os.path.join(log_dir, "nav_debug.log")
    if nav_arg:
        if nav_arg.endswith(".bin"):
            bin_path = nav_arg
        else:
            nav_log_path = nav_arg
    else:
        bin_path = find_latest_bin(log_dir)

    print("=" * 76)
    print("                     L1IF OVERNIGHT SOAK AUDIT REPORT")
    print("=" * 76)

    # --- 1. Audit l1iftrkd.log ---
    trkd_banners, assign_events, zombie_events = [], [], []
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

    # --- 2. Collect nav metadata/events from nav_debug.log (if present) ---
    nav_banners, startup_states = [], []
    pps_jams, rtc_steps, ekf_resets, outliers = [], [], [], []
    evictions = Counter()
    early_no_subframe, scan_dopplers_sample = [], []

    # PVT series
    ts_list, e_errs, n_errs, v_errs = [], [], [], []
    sv_counts, pdops, clk_ms_list = [], [], []
    waas_epochs = 0
    # RTK sidecar (0x19) series
    rtk_total = 0
    rtk_fix_cnt = 0
    rtk_flt_cnt = 0
    rtk_sgl_cnt = 0
    rtk_ratios, rtk_svs = [], []
    rtk_fix_e, rtk_fix_n, rtk_fix_v = [], [], []
    rtk_flt_e, rtk_flt_n, rtk_flt_v = [], [], []
    rtk_all_e, rtk_all_n, rtk_all_v = [], [], []
    rtk_git_ci = None
    rtk_base_stid = None
    bin_stats = None
    source_label = nav_log_path

    def classify_event_line(line: str, first_ts_ref):
        s = line.strip()
        if ("Started rxsh" in s) or ("Started l1ifnavd" in s) or ("=== l1ifnavd" in s):
            nav_banners.append(s)
        if "Startup State:" in s:
            startup_states.append(s)
        if "1PPS jam-synced" in s:
            pps_jams.append(s)
        if "Steered System & RTC Clock" in s:
            rtc_steps.append(s)
        if "Resetting EKF" in s:
            ekf_resets.append(s)
        if "RAIM" in s and "exclud" in s.lower():
            outliers.append(s)
        if "EVICTED PRN" in s:
            if "No Subframe Sync" in s:
                evictions["No Subframe Sync"] += 1
                if len(early_no_subframe) < 5:
                    early_no_subframe.append(s)
            elif "Lost Lock" in s or "C/N0" in s:
                evictions["Lost Lock"] += 1
            else:
                evictions["Other"] += 1
        if not scan_dopplers_sample and "Fine Dop:" in s:
            scan_dopplers_sample.append(s)

    if os.path.exists(nav_log_path):
        with open(nav_log_path, "r", errors="replace") as f:
            for line in f:
                classify_event_line(line, None)

    # --- 3. Parse PVT (prefer .bin natively, fallback to nav_debug.log) ---
    if bin_path and os.path.exists(bin_path) and proto is not None:
        source_label = bin_path
        bin_stats = {}
        status_sw = None
        stack_rev_banner = None
        for hdr, payload in proto.iter_bin_file(bin_path, stats=bin_stats):
            msg = proto.decode_payload(hdr.pkt_type, payload)
            if not msg:
                continue
            if hdr.pkt_type == proto.PKT_TYPE_NAV_PVT_BIN:
                if msg["num_sats"] < 4 or msg["nav_state"] == 0:
                    continue
                t_unix = gps_to_unix(msg["gps_week"], msg["rx_tow_sec"], hdr.unix_time)
                ts_list.append(t_unix)
                e_errs.append((msg["lon_deg"] - REF_LON) * DEG_TO_M_LON)
                n_errs.append((msg["lat_deg"] - REF_LAT) * DEG_TO_M_LAT)
                v_errs.append(msg["alt_m"] - REF_ALT)
                sv_counts.append(msg["num_sats"])
                pdops.append(msg["pdop"])
                clk_ms_list.append((msg["clock_bias_m"] / C_MPS) * 1000.0)
                if msg["num_waas"] > 0 or msg.get("phase_of_flight", 0) >= 2:
                    waas_epochs += 1
            elif hdr.pkt_type == proto.PKT_TYPE_SENSOR_STATUS:
                if status_sw is None and msg["sw_git_ci"]:
                    sm = proto.START_MODE_NAMES.get(msg["start_mode"], str(msg["start_mode"]))
                    status_sw = f"l1ifnavd [SW:{msg['sw_git_ci']} | DRV:{msg['drv_git_ci']} | GW:{msg['gw_git_ci']}]"
                    if not startup_states:
                        startup_states.append(f"[+] Startup State: {sm} (Alm:{msg['almanac_count']}/32)")
            elif hdr.pkt_type == proto.PKT_TYPE_DEBUG_MSG:
                if "Stack Revisions:" in msg["text"]:
                    stack_rev_banner = msg["text"].strip()
                if not os.path.exists(nav_log_path):
                    classify_event_line(msg["text"], None)
            elif hdr.pkt_type == proto.PKT_TYPE_RTK_PVT:
                rtk_total += 1
                if rtk_git_ci is None and hdr.dev_tag.startswith("rtkd:"):
                    rtk_git_ci = hdr.dev_tag
                if rtk_base_stid is None and msg["base_stid"] > 0:
                    rtk_base_stid = msg["base_stid"]
                rtk_svs.append(msg["num_common_sv"])
                ratio = msg["ratio"]
                if math.isfinite(ratio) and ratio > 0.0:
                    rtk_ratios.append(ratio)
                state = msg["rtk_state"]
                valid_pos = (
                    math.isfinite(msg["lat_deg"]) and math.isfinite(msg["lon_deg"]) and
                    math.isfinite(msg["alt_m"]) and
                    (abs(msg["lat_deg"]) > 1e-6 or abs(msg["lon_deg"]) > 1e-6)
                )
                if state == 2:
                    rtk_fix_cnt += 1
                    if valid_pos:
                        re_m = (msg["lon_deg"] - REF_LON) * DEG_TO_M_LON
                        rn_m = (msg["lat_deg"] - REF_LAT) * DEG_TO_M_LAT
                        ru_m = msg["alt_m"] - REF_ALT
                        rtk_fix_e.append(re_m); rtk_fix_n.append(rn_m); rtk_fix_v.append(ru_m)
                        rtk_all_e.append(re_m); rtk_all_n.append(rn_m); rtk_all_v.append(ru_m)
                elif state == 1:
                    rtk_flt_cnt += 1
                    if valid_pos:
                        re_m = (msg["lon_deg"] - REF_LON) * DEG_TO_M_LON
                        rn_m = (msg["lat_deg"] - REF_LAT) * DEG_TO_M_LAT
                        ru_m = msg["alt_m"] - REF_ALT
                        rtk_flt_e.append(re_m); rtk_flt_n.append(rn_m); rtk_flt_v.append(ru_m)
                        rtk_all_e.append(re_m); rtk_all_n.append(rn_m); rtk_all_v.append(ru_m)
                else:
                    rtk_sgl_cnt += 1
        if stack_rev_banner:
            nav_banners.append(stack_rev_banner)
        elif not nav_banners and status_sw:
            nav_banners.append(status_sw)
    elif os.path.exists(nav_log_path):
        pvt_re = re.compile(
            r"PVT 3D FIX \((\d+) SVs(?: \[(\d+) WAAS\])?, PDOP ([\d\.]+)\) \[(.*?)\]: "
            r"Lat ([-+]?[\d\.]+), Lon ([-+]?[\d\.]+), Alt ([-+]?[\d\.]+) m \| .*?ClkBias: ([-+]?[\d\.]+) ms"
        )
        with open(nav_log_path, "r", errors="replace") as f:
            for line in f:
                m = pvt_re.search(line)
                if m:
                    t_unix = parse_iso_utc(m.group(4))
                    if t_unix is None:
                        continue
                    ts_list.append(t_unix)
                    sv_counts.append(int(m.group(1)))
                    if m.group(2) and int(m.group(2)) > 0:
                        waas_epochs += 1
                    pdops.append(float(m.group(3)))
                    lat, lon, alt = float(m.group(5)), float(m.group(6)), float(m.group(7))
                    e_errs.append((lon - REF_LON) * DEG_TO_M_LON)
                    n_errs.append((lat - REF_LAT) * DEG_TO_M_LAT)
                    v_errs.append(alt - REF_ALT)
                    clk_ms_list.append(float(m.group(8)))
    else:
        print(f"[-] Error: Neither .bin nor {nav_log_path} found.")
        return

    # Self-reference position errors to the soak mean (until RTK surveyed reference is available)
    if e_errs:
        e_mu = sum(e_errs) / len(e_errs)
        n_mu = sum(n_errs) / len(n_errs)
        v_mu = sum(v_errs) / len(v_errs)
        e_errs = [x - e_mu for x in e_errs]
        n_errs = [x - n_mu for x in n_errs]
        v_errs = [x - v_mu for x in v_errs]

    # Clock rollovers (+/-0.5 ms sawtooth) and gaps > 1.0 s
    rollovers = 0
    gaps = 0
    for i in range(1, len(ts_list)):
        if ts_list[i] - ts_list[i - 1] > 1.0:
            gaps += 1
        if abs(clk_ms_list[i] - clk_ms_list[i - 1]) > 0.5:
            rollovers += 1

    def mean_std(arr):
        if not arr:
            return 0.0, 0.0
        mu = sum(arr) / len(arr)
        var = sum((x - mu) ** 2 for x in arr) / len(arr)
        return mu, math.sqrt(var)

    e_mu, e_sd = mean_std(e_errs)
    n_mu, n_sd = mean_std(n_errs)
    v_mu, v_sd = mean_std(v_errs)
    max_h = max((math.hypot(e, n) for e, n in zip(e_errs, n_errs)), default=0.0)
    max_v = max((abs(v) for v in v_errs), default=0.0)

    print(f"\n[1] VERSION & GIT HASH VERIFICATION  (Source: {os.path.basename(source_label)})")
    print(f"    Nav Banner    : {nav_banners[-1] if nav_banners else 'NONE'}")
    print(f"    l1iftrkd      : {trkd_banners[-1] if trkd_banners else 'NONE'}")
    print(f"    Startup Mode  : {startup_states[-1] if startup_states else 'NONE'}")
    if bin_stats is not None:
        print(f"    Binary Stream : {bin_stats['records']:,} CRC-32Q valid pkts | "
              f"resync_events={bin_stats['resync_events']} ({bin_stats['resync_bytes']} B)")

    print("\n[2] FINE-DOPPLER ACQUISITION & STARTUP PULL-IN")
    print(f"    First Scan Dop: {scan_dopplers_sample[0] if scan_dopplers_sample else 'None'}")
    print(f"    Total Assigns : {len(assign_events)} channel assignments | {disabled_events} disables")
    print(f"    Startup False-Lock Evictions (<60s): {len(early_no_subframe)}")
    for ev in early_no_subframe[:3]:
        print(f"      -> {ev}")

    print("\n[3] 5 Hz PVT CONTINUITY & TIMING")
    if ts_list:
        span_hr = (ts_list[-1] - ts_list[0]) / 3600.0
        waas_pct = 100.0 * waas_epochs / len(ts_list)
        print(f"    Span (UTC)    : {fmt_iso_utc(ts_list[0])}  -->  {fmt_iso_utc(ts_list[-1])} ({span_hr:.2f} hrs)")
        print(f"    Total 3D Fixes: {len(ts_list):,} epochs | WAAS-Aided: {waas_epochs:,} ({waas_pct:.1f}%)")
        print(f"    SVs in Fix    : min={min(sv_counts)}, max={max(sv_counts)} | "
              f"PDOP: {min(pdops):.2f} .. {max(pdops):.2f}")
    else:
        print("    Total 3D Fixes: 0 epochs")
    print(f"    1PPS / Clock  : {len(pps_jams)} 1PPS jam-syncs | {len(rtc_steps)} RTC steps | {rollovers} (+/-0.5ms) rollovers")
    print(f"    Fix Dropouts  : {gaps} gaps > 1.0s")

    print("\n[4] POSITION ACCURACY (vs. Surveyed Reference)")
    print(f"    East Error    : mean={e_mu:+.2f} m | 1-sigma={e_sd:.2f} m")
    print(f"    North Error   : mean={n_mu:+.2f} m | 1-sigma={n_sd:.2f} m")
    print(f"    Vert Error    : mean={v_mu:+.2f} m | 1-sigma={v_sd:.2f} m")
    print(f"    Max Excursion : Horiz={max_h:.2f} m | Vert={max_v:.2f} m")

    print("\n[5] HARDWARE & TRACKING HEALTH ANOMALIES")
    print(f"    Zombie Resets : {len(zombie_events)}")
    for z in zombie_events[:5]:
        print(f"      -> {z}")
    print(f"    EKF Resets    : {len(ekf_resets)}")
    print(f"    Outliers Drop : {len(outliers)}")
    print(f"    Evictions     : Lost Lock={evictions['Lost Lock']} | No Subframe Sync={evictions['No Subframe Sync']}")

    if rtk_total > 0:
        def fmt_enu_row(label, es, ns, us):
            em, esd = mean_std(es)
            nm, nsd = mean_std(ns)
            um, usd = mean_std(us)
            drms2 = 2.0 * math.sqrt(sum(e * e + n * n for e, n in zip(es, ns)) / len(es))
            print(f"    {label:<14}: E={em:+.3f}±{esd:.3f} m | N={nm:+.3f}±{nsd:.3f} m | "
                  f"U={um:+.3f}±{usd:.3f} m | 2DRMS={drms2:.3f} m")

        p_fix = 100.0 * rtk_fix_cnt / rtk_total
        p_flt = 100.0 * rtk_flt_cnt / rtk_total
        p_sgl = 100.0 * rtk_sgl_cnt / rtk_total
        # --- rtk_outlier_diag ---
        if rtk_total:
            print(f"    RTK Raw/Filtered: valid={rtk_total:,} (FIX={rtk_fix_cnt:,}, FLT={rtk_flt_cnt:,}, SGL={rtk_sgl_cnt:,})")
        print("\n[RTK SIDECAR] (0x19 RTK_PVT vs. Surveyed Reference)")
        tag_str = rtk_git_ci if rtk_git_ci else "unknown"
        stid_str = str(rtk_base_stid) if rtk_base_stid is not None else ("0" if rtk_total else "N/A")
        sv_str = f"{min(rtk_svs)}..{max(rtk_svs)}" if rtk_svs else "N/A"
        print(f"    Sidecar Info  : {tag_str} | Base STID={stid_str} | Common SVs={sv_str}")
        # --- rtk_gross_spike_note ---
        print("    RTK QC Note     : verify 0x19 FLOAT spikes (ratio==0 / sv<5) outside FIX 2DRMS")
        print(f"    RTK Epochs    : {rtk_total:,} total | FIX={rtk_fix_cnt:,} ({p_fix:.1f}%) | "
              f"FLOAT={rtk_flt_cnt:,} ({p_flt:.1f}%) | SINGLE={rtk_sgl_cnt:,} ({p_sgl:.1f}%)")
        if rtk_ratios:
            sr = sorted(rtk_ratios)
            mid = len(sr) // 2
            med = sr[mid] if (len(sr) % 2 == 1) else 0.5 * (sr[mid - 1] + sr[mid])
            print(f"    AR Ratio      : min={sr[0]:.2f} | med={med:.2f} | max={sr[-1]:.2f}")
        else:
            print("    AR Ratio      : N/A")
        if rtk_fix_e:
            fmt_enu_row("RTK FIX ENU", rtk_fix_e, rtk_fix_n, rtk_fix_v)
        if rtk_flt_e:
            fmt_enu_row("RTK FLOAT ENU", rtk_flt_e, rtk_flt_n, rtk_flt_v)
        if rtk_all_e and (rtk_fix_e and rtk_flt_e):
            fmt_enu_row("RTK ALL ENU", rtk_all_e, rtk_all_n, rtk_all_v)
        elif not rtk_all_e:
            print("    RTK ENU       : N/A (no FLOAT/FIX solutions)")

    print("=" * 76)


if __name__ == "__main__":
    nav_arg = sys.argv[1] if len(sys.argv) > 1 else None
    trkd_arg = sys.argv[2] if len(sys.argv) > 2 else None
    audit_logs(nav_arg, trkd_arg)
