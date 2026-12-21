#!/usr/bin/env python3
"""Helper routines for audit_soak.py (tracking log & RTK summary parsing)."""

import glob
import math
import os
import re
from datetime import datetime, timezone

# 9.78-hour RTK-surveyed antenna phase center (Louisville, CO; WGS-84)
REF_LAT = 39.98337652
REF_LON = -105.13598834
REF_ALT = 1629.707
DEG_TO_M_LAT = 111034.6
DEG_TO_M_LON = 111319.5 * math.cos(math.radians(REF_LAT))
C_MPS = 299792458.0
GPS_EPOCH_UNIX = 315964800.0
LEAP_SECS = 18.0

_TRK_CFG_RE = re.compile(
    r"\[TRK-CFG\].*?sp:(\d+)->(\d+)\s*\|\s*nms:(\d+)\((\d+)ms\)->(\d+)\((\d+)ms\)\s*\|\s*reason:([a-z-]+)"
)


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


def mean_std(arr):
    if not arr:
        return 0.0, 0.0
    mu = sum(arr) / len(arr)
    var = sum((x - mu) ** 2 for x in arr) / len(arr)
    return mu, math.sqrt(var)


def parse_trkd_log(trkd_path: str) -> dict:
    info = {
        "banners": [],
        "assign_events": [],
        "zombie_events": [],
        "disabled_events": 0,
        "cfg_events": 0,
        "narrow_switches": 0,
        "wide_switches": 0,
        "pdi_step_ups": 0,
        "slip_drops": 0,
        "stall_drops": 0,
        "min_spacing": None,
        "max_pdi_ms": 1,
    }
    if not os.path.exists(trkd_path):
        return info
    with open(trkd_path, "r", errors="replace") as f:
        for line in f:
            if "=== l1iftrkd" in line:
                info["banners"].append(line.strip())
                info["cfg_events"] = 0
                info["narrow_switches"] = 0
                info["wide_switches"] = 0
                info["pdi_step_ups"] = 0
                info["slip_drops"] = 0
                info["stall_drops"] = 0
                info["min_spacing"] = None
                info["max_pdi_ms"] = 1
            elif "[+] ASSIGN CH" in line:
                info["assign_events"].append(line.strip())
            elif "ZOMBIE WATCHDOG" in line:
                info["zombie_events"].append(line.strip())
            elif "Disabled CH" in line:
                info["disabled_events"] += 1
            elif "[TRK-CFG]" in line:
                m = _TRK_CFG_RE.search(line)
                if not m:
                    continue
                info["cfg_events"] += 1
                new_sp = int(m.group(2))
                new_ms = int(m.group(6))
                reason = m.group(7)
                if info["min_spacing"] is None or new_sp < info["min_spacing"]:
                    info["min_spacing"] = new_sp
                if new_ms > info["max_pdi_ms"]:
                    info["max_pdi_ms"] = new_ms
                if reason == "narrow":
                    info["narrow_switches"] += 1
                elif reason == "wide":
                    info["wide_switches"] += 1
                elif reason == "pdi-up":
                    info["pdi_step_ups"] += 1
                elif reason == "slip-drop":
                    info["slip_drops"] += 1
                elif reason == "stall-drop":
                    info["stall_drops"] += 1
    return info


def print_rtk_summary(rtk: dict) -> None:
    if rtk["total"] <= 0:
        return

    def fmt_enu_row(label, es, ns, us):
        em, esd = mean_std(es)
        nm, nsd = mean_std(ns)
        um, usd = mean_std(us)
        drms2 = 2.0 * math.sqrt(sum(e * e + n * n for e, n in zip(es, ns)) / len(es))
        print(f"    {label:<14}: E={em:+.3f}±{esd:.3f} m | N={nm:+.3f}±{nsd:.3f} m | "
              f"U={um:+.3f}±{usd:.3f} m | 2DRMS={drms2:.3f} m")

    tot = rtk["total"]
    p_fix = 100.0 * rtk["fix_cnt"] / tot
    p_flt = 100.0 * rtk["flt_cnt"] / tot
    p_sgl = 100.0 * rtk["sgl_cnt"] / tot
    print("\n[RTK SIDECAR] (0x19 RTK_PVT vs. Surveyed Reference)")
    tag_str = rtk["git_ci"] if rtk["git_ci"] else "unknown"
    stid_str = str(rtk["base_stid"]) if rtk["base_stid"] is not None else "N/A"
    sv_str = f"{min(rtk['svs'])}..{max(rtk['svs'])}" if rtk["svs"] else "N/A"
    print(f"    Sidecar Info  : {tag_str} | Base STID={stid_str} | Common SVs={sv_str}")
    print(f"    RTK Epochs    : {tot:,} total | FIX={rtk['fix_cnt']:,} ({p_fix:.1f}%) | "
          f"FLOAT={rtk['flt_cnt']:,} ({p_flt:.1f}%) | SINGLE={rtk['sgl_cnt']:,} ({p_sgl:.1f}%)")
    if rtk["ratios"]:
        sr = sorted(rtk["ratios"])
        mid = len(sr) // 2
        med = sr[mid] if (len(sr) % 2 == 1) else 0.5 * (sr[mid - 1] + sr[mid])
        print(f"    AR Ratio      : min={sr[0]:.2f} | med={med:.2f} | max={sr[-1]:.2f}")
    else:
        print("    AR Ratio      : N/A")
    if rtk["fix_e"]:
        fmt_enu_row("RTK FIX ENU", rtk["fix_e"], rtk["fix_n"], rtk["fix_v"])
    if rtk["flt_e"]:
        fmt_enu_row("RTK FLOAT ENU", rtk["flt_e"], rtk["flt_n"], rtk["flt_v"])
    if rtk["all_e"] and (rtk["fix_e"] and rtk["flt_e"]):
        fmt_enu_row("RTK ALL ENU", rtk["all_e"], rtk["all_n"], rtk["all_v"])
    elif not rtk["all_e"]:
        print("    RTK ENU       : N/A (no FLOAT/FIX solutions)")
