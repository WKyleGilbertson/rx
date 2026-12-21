#!/usr/bin/env python3
import math
import os
import re
import sys
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools"))
try:
    import l1if_proto as proto
except ImportError:
    proto = None

from soak_audit_lib import (
    C_MPS,
    DEG_TO_M_LAT,
    DEG_TO_M_LON,
    REF_ALT,
    REF_LAT,
    REF_LON,
    find_latest_bin,
    fmt_iso_utc,
    gps_to_unix,
    mean_std,
    parse_iso_utc,
    parse_trkd_log,
    print_rtk_summary,
    resolve_log_dir,
)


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
    trkd = parse_trkd_log(trkd_path)

    # --- 2. Collect nav metadata/events from nav_debug.log (if present) ---
    nav_banners, startup_states = [], []
    pps_jams, rtc_steps, ekf_resets, outliers = [], [], [], []
    evictions = Counter()
    early_no_subframe, scan_dopplers_sample = [], []

    ts_list, e_errs, n_errs, v_errs = [], [], [], []
    sv_counts, pdops, clk_ms_list = [], [], []
    waas_epochs = 0
    rtk = {
        "total": 0, "fix_cnt": 0, "flt_cnt": 0, "sgl_cnt": 0,
        "ratios": [], "svs": [],
        "fix_e": [], "fix_n": [], "fix_v": [],
        "flt_e": [], "flt_n": [], "flt_v": [],
        "all_e": [], "all_n": [], "all_v": [],
        "git_ci": None, "base_stid": None,
    }
    bin_stats = None
    source_label = nav_log_path

    def classify_event_line(line: str):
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
                classify_event_line(line)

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
                ts_list.append(gps_to_unix(msg["gps_week"], msg["rx_tow_sec"], hdr.unix_time))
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
                if "Stack Revisions:" in msg["text"] or "Stack Revs:" in msg["text"]:
                    stack_rev_banner = msg["text"].strip()
                if not os.path.exists(nav_log_path):
                    classify_event_line(msg["text"])
            elif hdr.pkt_type == proto.PKT_TYPE_RTK_PVT:
                rtk["total"] += 1
                if rtk["git_ci"] is None and hdr.dev_tag.startswith("rtkd:"):
                    rtk["git_ci"] = hdr.dev_tag
                if rtk["base_stid"] is None and msg["base_stid"] > 0:
                    rtk["base_stid"] = msg["base_stid"]
                rtk["svs"].append(msg["num_common_sv"])
                ratio = msg["ratio"]
                if math.isfinite(ratio) and ratio > 0.0:
                    rtk["ratios"].append(ratio)
                state = msg["rtk_state"]
                valid_pos = (
                    math.isfinite(msg["lat_deg"]) and math.isfinite(msg["lon_deg"]) and
                    math.isfinite(msg["alt_m"]) and
                    (abs(msg["lat_deg"]) > 1e-6 or abs(msg["lon_deg"]) > 1e-6)
                )
                if state == 2:
                    rtk["fix_cnt"] += 1
                    if valid_pos:
                        re_m = (msg["lon_deg"] - REF_LON) * DEG_TO_M_LON
                        rn_m = (msg["lat_deg"] - REF_LAT) * DEG_TO_M_LAT
                        ru_m = msg["alt_m"] - REF_ALT
                        rtk["fix_e"].append(re_m); rtk["fix_n"].append(rn_m); rtk["fix_v"].append(ru_m)
                        rtk["all_e"].append(re_m); rtk["all_n"].append(rn_m); rtk["all_v"].append(ru_m)
                elif state == 1:
                    rtk["flt_cnt"] += 1
                    if valid_pos:
                        re_m = (msg["lon_deg"] - REF_LON) * DEG_TO_M_LON
                        rn_m = (msg["lat_deg"] - REF_LAT) * DEG_TO_M_LAT
                        ru_m = msg["alt_m"] - REF_ALT
                        rtk["flt_e"].append(re_m); rtk["flt_n"].append(rn_m); rtk["flt_v"].append(ru_m)
                        rtk["all_e"].append(re_m); rtk["all_n"].append(rn_m); rtk["all_v"].append(ru_m)
                else:
                    rtk["sgl_cnt"] += 1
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

    if e_errs:
        e_mu0, n_mu0, v_mu0 = sum(e_errs) / len(e_errs), sum(n_errs) / len(n_errs), sum(v_errs) / len(v_errs)
        e_errs = [x - e_mu0 for x in e_errs]
        n_errs = [x - n_mu0 for x in n_errs]
        v_errs = [x - v_mu0 for x in v_errs]

    rollovers = sum(1 for i in range(1, len(ts_list)) if abs(clk_ms_list[i] - clk_ms_list[i - 1]) > 0.5)
    gaps = sum(1 for i in range(1, len(ts_list)) if ts_list[i] - ts_list[i - 1] > 1.0)
    e_mu, e_sd = mean_std(e_errs)
    n_mu, n_sd = mean_std(n_errs)
    v_mu, v_sd = mean_std(v_errs)
    max_h = max((math.hypot(e, n) for e, n in zip(e_errs, n_errs)), default=0.0)
    max_v = max((abs(v) for v in v_errs), default=0.0)

    print(f"\n[1] VERSION & GIT HASH VERIFICATION  (Source: {os.path.basename(source_label)})")
    print(f"    Nav Banner    : {nav_banners[-1] if nav_banners else 'NONE'}")
    print(f"    l1iftrkd      : {trkd['banners'][-1] if trkd['banners'] else 'NONE'}")
    print(f"    Startup Mode  : {startup_states[-1] if startup_states else 'NONE'}")
    if bin_stats is not None:
        print(f"    Binary Stream : {bin_stats['records']:,} CRC-32Q valid pkts | "
              f"resync_events={bin_stats['resync_events']} ({bin_stats['resync_bytes']} B)")

    print("\n[2] FINE-DOPPLER ACQUISITION & STARTUP PULL-IN")
    print(f"    First Scan Dop: {scan_dopplers_sample[0] if scan_dopplers_sample else 'None'}")
    print(f"    Total Assigns : {len(trkd['assign_events'])} channel assignments | {trkd['disabled_events']} disables")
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
    print(f"    Zombie Resets : {len(trkd['zombie_events'])}")
    for z in trkd["zombie_events"][:5]:
        print(f"      -> {z}")
    if trkd["cfg_events"] > 0:
        min_sp = f"{trkd['min_spacing']}clk" if trkd["min_spacing"] is not None else "N/A"
        print(f"    Trk Spacing/PDI: narrow={trkd['narrow_switches']} wide={trkd['wide_switches']} (min={min_sp}) | "
              f"PDI up={trkd['pdi_step_ups']} (max={trkd['max_pdi_ms']}ms) | "
              f"drops: slip={trkd['slip_drops']} stall={trkd['stall_drops']}")
    print(f"    EKF Resets    : {len(ekf_resets)}")
    print(f"    Outliers Drop : {len(outliers)}")
    print(f"    Evictions     : Lost Lock={evictions['Lost Lock']} | No Subframe Sync={evictions['No Subframe Sync']}")

    print_rtk_summary(rtk)
    print("=" * 76)


if __name__ == "__main__":
    nav_arg = sys.argv[1] if len(sys.argv) > 1 else None
    trkd_arg = sys.argv[2] if len(sys.argv) > 2 else None
    audit_logs(nav_arg, trkd_arg)
