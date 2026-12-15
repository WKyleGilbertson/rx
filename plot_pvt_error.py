#!/usr/bin/env python3
import glob
import math
import os
import re
import sys
from datetime import datetime, timezone
import numpy as np
import matplotlib
if "--show" not in sys.argv[1:] and os.environ.get("DISPLAY"):
    pass
elif "--show" not in sys.argv[1:]:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.dates as mdates
from matplotlib.gridspec import GridSpec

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


def find_default_input():
    local_dir = os.environ.get("L1IF_LOG_DIR", "/tmp/l1if")
    bins = sorted(glob.glob(os.path.join(local_dir, "nav_*.bin")), key=os.path.getmtime)
    if bins and proto is not None:
        return bins[-1]
    if os.path.exists(os.path.join(local_dir, "nav_debug.log")):
        return os.path.join(local_dir, "nav_debug.log")

    os.makedirs("logs", exist_ok=True)
    host = os.environ.get("BEAGLEV_HOST", "beagle@192.168.50.5")
    os.system(
        f"rsync -az --include='nav_*.bin' --include='nav_debug.log' "
        f"--exclude='*' {host}:/tmp/l1if/ logs/ 2>/dev/null"
    )
    bins = sorted(glob.glob(os.path.join("logs", "nav_*.bin")), key=os.path.getmtime)
    if bins and proto is not None:
        return bins[-1]
    return os.path.join("logs", "nav_debug.log")


def rtk_tow_to_unix(tow_sec, hdr_unix, ref_full_wk=None, ref_tow=None):
    if ref_full_wk is not None and ref_full_wk > 0:
        wk = ref_full_wk
        if ref_tow is not None:
            dt = tow_sec - ref_tow
            if dt < -302400.0:
                wk += 1
            elif dt > 302400.0:
                wk -= 1
        return GPS_EPOCH_UNIX + wk * 604800.0 + tow_sec - LEAP_SECS
    if hdr_unix and hdr_unix > GPS_EPOCH_UNIX:
        wk = round((float(hdr_unix) + LEAP_SECS - GPS_EPOCH_UNIX - tow_sec) / 604800.0)
        return GPS_EPOCH_UNIX + wk * 604800.0 + tow_sec - LEAP_SECS
    return float(hdr_unix)


def empty_rtk_dict():
    empty = np.array([], dtype=float)
    return {
        "times": [],
        "states": np.array([], dtype=int),
        "lats": empty,
        "lons": empty,
        "alts": empty,
        "ratios": empty,
        "svs": np.array([], dtype=int),
        "sigmas": empty,
    }


def load_pvt_bin(filename):
    times, lats, lons, alts, pdops, svs, waas_svs, clk_biases = [], [], [], [], [], [], [], []
    raw_rtk = []
    first_full_wk, first_pvt_tow = None, None
    last_full_wk, last_pvt_tow = None, None
    stats = {}
    want = {proto.PKT_TYPE_NAV_PVT_BIN, proto.PKT_TYPE_RTK_PVT}
    for hdr, payload in proto.iter_bin_file(filename, stats=stats, pkt_types=want):
        msg = proto.decode_payload(hdr.pkt_type, payload)
        if not msg:
            continue
        if hdr.pkt_type == proto.PKT_TYPE_NAV_PVT_BIN:
            if msg["num_sats"] < 4 or msg["nav_state"] == 0:
                continue
            wk = msg["gps_week"]
            if wk > 0:
                full_wk = wk + 2048 if wk < 1024 else wk
                u_ts = GPS_EPOCH_UNIX + full_wk * 604800.0 + msg["rx_tow_sec"] - LEAP_SECS
                if first_full_wk is None:
                    first_full_wk, first_pvt_tow = full_wk, msg["rx_tow_sec"]
                last_full_wk, last_pvt_tow = full_wk, msg["rx_tow_sec"]
            else:
                u_ts = float(hdr.unix_time)
            times.append(datetime.fromtimestamp(u_ts, tz=timezone.utc))
            lats.append(msg["lat_deg"])
            lons.append(msg["lon_deg"])
            alts.append(msg["alt_m"])
            pdops.append(msg["pdop"])
            svs.append(msg["num_sats"])
            waas_svs.append(msg["num_waas"])
            clk_biases.append((msg["clock_bias_m"] / C_MPS) * 1000.0)
        elif hdr.pkt_type == proto.PKT_TYPE_RTK_PVT:
            raw_rtk.append((hdr.unix_time, msg, last_full_wk, last_pvt_tow))

    rtk = empty_rtk_dict()
    if raw_rtk:
        r_times, r_states, r_lats, r_lons, r_alts, r_ratios, r_svs, r_sigmas = [], [], [], [], [], [], [], []
        for hdr_ut, msg, ref_wk, ref_tow in raw_rtk:
            use_wk = ref_wk if ref_wk is not None else first_full_wk
            use_tow = ref_tow if ref_wk is not None else first_pvt_tow
            u_ts = rtk_tow_to_unix(msg["tow_sec"], hdr_ut, use_wk, use_tow)
            r_times.append(datetime.fromtimestamp(u_ts, tz=timezone.utc))
            r_states.append(int(msg["rtk_state"]))
            r_lats.append(msg["lat_deg"])
            r_lons.append(msg["lon_deg"])
            r_alts.append(msg["alt_m"])
            r_ratios.append(msg["ratio"])
            r_svs.append(int(msg["num_common_sv"]))
            r_sigmas.append(msg["sigma_3d_m"])
        rtk = {
            "times": r_times,
            "states": np.array(r_states, dtype=int),
            "lats": np.array(r_lats, dtype=float),
            "lons": np.array(r_lons, dtype=float),
            "alts": np.array(r_alts, dtype=float),
            "ratios": np.array(r_ratios, dtype=float),
            "svs": np.array(r_svs, dtype=int),
            "sigmas": np.array(r_sigmas, dtype=float),
        }

    rtk_note = f", RTK={len(rtk['times']):,}" if rtk["times"] else ""
    print(f"[*] Loaded {len(times):,} PVT epochs{rtk_note} from {filename} "
          f"(CRC-32Q pkts={stats.get('records', 0):,}, resyncs={stats.get('resync_events', 0)})")
    return (times, np.array(lats), np.array(lons), np.array(alts),
            np.array(pdops), np.array(svs), np.array(waas_svs), np.array(clk_biases), rtk)


def load_pvt_log(filename):
    pvt_pattern = re.compile(
        r"PVT 3D FIX \((\d+) SVs(?: \[(\d+) WAAS\])?, PDOP ([\d\.]+)\) \[(.*?)\]: "
        r"Lat ([-+]?[\d\.]+), Lon ([-+]?[\d\.]+), Alt ([-+]?[\d\.]+) m \| .*?ClkBias: ([-+]?[\d\.]+) ms"
    )
    times, lats, lons, alts, pdops, svs, waas_svs, clk_biases = [], [], [], [], [], [], [], []
    with open(filename, "r", errors="replace") as f:
        for line in f:
            m = pvt_pattern.search(line)
            if not m:
                continue
            times.append(datetime.fromisoformat(m.group(4).replace("Z", "+00:00")))
            svs.append(int(m.group(1)))
            waas_svs.append(int(m.group(2)) if m.group(2) is not None else 0)
            pdops.append(float(m.group(3)))
            lats.append(float(m.group(5)))
            lons.append(float(m.group(6)))
            alts.append(float(m.group(7)))
            clk_biases.append(float(m.group(8)))
    print(f"[*] Loaded {len(times):,} epochs from {filename}")
    return (times, np.array(lats), np.array(lons), np.array(alts),
            np.array(pdops), np.array(svs), np.array(waas_svs), np.array(clk_biases), empty_rtk_dict())


def extract_bin_revision(path):
    if proto is None:
        return None
    for hdr, payload in proto.iter_bin_file(path):
        if hdr.pkt_type == proto.PKT_TYPE_DEBUG_MSG:
            msg = (proto.decode_payload(hdr.pkt_type, payload) or {}).get("text", "")
            if "Stack Revisions:" in msg:
                return msg.split("Stack Revisions:", 1)[1].strip()
        elif hdr.pkt_type == proto.PKT_TYPE_SENSOR_STATUS:
            st = proto.decode_payload(hdr.pkt_type, payload) or {}
            if st.get("sw_git_ci"):
                return f"NAVD:{st['sw_git_ci'][:8]}"
    return None


def load_stitched_bins(paths):
    revs = set()
    chunks = []
    rtk_chunks = []
    for p in paths:
        rev = extract_bin_revision(p)
        if rev:
            revs.add(rev)
        t, la, lo, al, pd, sv, ws, ck, rtk = load_pvt_bin(p)
        if len(t) > 0:
            chunks.append((t, la, lo, al, pd, sv, ws, ck))
        if len(rtk["times"]) > 0:
            rtk_chunks.append(rtk)
    if len(revs) > 1:
        print(f"[!] Warning: stitching .bin files from multiple revisions: {sorted(revs)}")

    if chunks:
        times = [x for c in chunks for x in c[0]]
        order = np.argsort([dt.timestamp() for dt in times])
        times = [times[i] for i in order]
        lats     = np.concatenate([c[1] for c in chunks])[order]
        lons     = np.concatenate([c[2] for c in chunks])[order]
        alts     = np.concatenate([c[3] for c in chunks])[order]
        pdops    = np.concatenate([c[4] for c in chunks])[order]
        svs      = np.concatenate([c[5] for c in chunks])[order]
        waas_svs = np.concatenate([c[6] for c in chunks])[order]
        clk      = np.concatenate([c[7] for c in chunks])[order]
    else:
        empty = np.array([])
        times, lats, lons, alts, pdops, svs, waas_svs, clk = [], empty, empty, empty, empty, empty, empty, empty

    if rtk_chunks:
        r_times = [x for c in rtk_chunks for x in c["times"]]
        r_ord = np.argsort([dt.timestamp() for dt in r_times])
        rtk = {
            "times": [r_times[i] for i in r_ord],
            "states": np.concatenate([c["states"] for c in rtk_chunks])[r_ord],
            "lats": np.concatenate([c["lats"] for c in rtk_chunks])[r_ord],
            "lons": np.concatenate([c["lons"] for c in rtk_chunks])[r_ord],
            "alts": np.concatenate([c["alts"] for c in rtk_chunks])[r_ord],
            "ratios": np.concatenate([c["ratios"] for c in rtk_chunks])[r_ord],
            "svs": np.concatenate([c["svs"] for c in rtk_chunks])[r_ord],
            "sigmas": np.concatenate([c["sigmas"] for c in rtk_chunks])[r_ord],
        }
    else:
        rtk = empty_rtk_dict()

    return times, lats, lons, alts, pdops, svs, waas_svs, clk, rtk


def compute_stats_2drms(east_m, north_m):
    drms2 = 2.0 * math.sqrt(float(np.mean(east_m ** 2 + north_m ** 2)))
    se = float(np.std(east_m))
    sn = float(np.std(north_m))
    return drms2, se, sn


def plot_waas_only(times, lats, lons, alts, pdops, svs, waas_svs, clk, out_path, show_plot, ref_override=None):
    if ref_override is not None:
        ref_lat, ref_lon, ref_alt = ref_override
    else:
        ref_lat = float(np.mean(lats))
        ref_lon = float(np.mean(lons))
        ref_alt = float(np.mean(alts))
    deg_to_m_lon = 111319.5 * math.cos(math.radians(ref_lat))
    east_m = (lons - ref_lon) * deg_to_m_lon
    north_m = (lats - ref_lat) * DEG_TO_M_LAT
    vert_m = alts - ref_alt

    span_sec = (times[-1] - times[0]).total_seconds()
    span_hr = span_sec / 3600.0
    time_fmt = "%H:%M:%S" if span_sec < 900 else "%H:%M"
    t0_str = times[0].strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
    t1_str = times[-1].strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

    fig, axes = plt.subplots(2, 2, figsize=(14, 9.5), dpi=130)
    fig.suptitle(f"GPS/WAAS PVT Analysis — {t0_str} to {t1_str} ({len(times):,} epochs / {span_hr:.1f} hrs)",
                 fontsize=13, fontweight="bold")

    # 1. East vs North scatter colored by PDOP
    ax = axes[0, 0]
    sc = ax.scatter(east_m, north_m, c=pdops, cmap="viridis", s=5, alpha=0.6)
    ax.axhline(0, color="gray", ls="--", lw=0.8)
    ax.axvline(0, color="gray", ls="--", lw=0.8)
    ax.set_title("Horizontal Position Error (East vs North)")
    ax.set_xlabel("East Error (meters)")
    ax.set_ylabel("North Error (meters)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    plt.colorbar(sc, ax=ax, label="PDOP")

    # 2. Vertical error time series (band centered on mean vertical offset)
    ax = axes[0, 1]
    v_mean = float(np.mean(vert_m))
    v_sd = float(np.std(vert_m))
    ax.plot(times, vert_m, color="crimson", lw=0.7, label="Vertical Error")
    ax.axhspan(
        v_mean - v_sd,
        v_mean + v_sd,
        color="crimson",
        alpha=0.15,
        label=f"Mean {v_mean:+.1f} m ±1σ ({v_sd:.1f} m)",
    )
    ax.axhline(0, color="black", ls="--", lw=0.8)
    ax.set_title("Vertical (Altitude) Error Time Series")
    ax.set_xlabel("Time of Day (UTC)")
    ax.set_ylabel("Altitude Error (meters)")
    ax.yaxis.set_major_formatter(
        plt.FuncFormatter(
            lambda y, _: f"{ref_alt:.1f} m" if abs(y) < 1e-9 else f"{y:+g}"
        )
    )
    ax.xaxis.set_major_formatter(mdates.DateFormatter(time_fmt))
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    # 3. Horizontal components over time
    ax = axes[1, 0]
    ax.plot(times, north_m, color="royalblue", lw=0.7, label=f"North Error (σ={np.std(north_m):.1f} m)")
    ax.plot(times, east_m, color="darkorange", lw=0.7, alpha=0.85, label=f"East Error (σ={np.std(east_m):.1f} m)")
    ax.axhline(0, color="black", ls="--", lw=0.8)
    ax.set_title("Horizontal Error Components Over Time")
    ax.set_xlabel("Time of Day (UTC)")
    ax.set_ylabel("Error (meters)")
    ax.xaxis.set_major_formatter(mdates.DateFormatter(time_fmt))
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    # 4. Constellation size & clock bias
    ax = axes[1, 1]
    ax.plot(times, svs, color="forestgreen", lw=0.9, label="Total SVs in Fix")
    ax.plot(times, waas_svs, color="teal", ls="--", lw=0.9, label="WAAS GEOs in Fix")
    ax.set_title("Constellation Size & Clock Bias Over Time")
    ax.set_xlabel("Time of Day (UTC)")
    ax.set_ylabel("SVs in Fix", color="forestgreen")
    ax.set_ylim(0, 10)
    ax.xaxis.set_major_formatter(mdates.DateFormatter(time_fmt))
    ax.legend(loc="upper left")
    ax.grid(True, alpha=0.3)

    ax2 = ax.twinx()
    ax2.plot(times, clk, color="purple", ls=":", lw=0.8, alpha=0.75)
    ax2.set_ylabel("Clock Bias (ms)", color="purple")

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    plt.savefig(out_path, dpi=200)
    print(f"[PASS] Saved {out_path}")
    if show_plot:
        plt.show()


def plot_waas_and_rtk(times, lats, lons, alts, svs, waas_svs, rtk, out_path, show_plot, ref_override=None):
    ref_lat, ref_lon, ref_alt = ref_override if ref_override is not None else (REF_LAT, REF_LON, REF_ALT)
    deg_to_m_lon = 111319.5 * math.cos(math.radians(ref_lat))

    has_waas = len(times) > 0
    w_e = (lons - ref_lon) * deg_to_m_lon if has_waas else np.array([])
    w_n = (lats - ref_lat) * DEG_TO_M_LAT if has_waas else np.array([])
    w_u = (alts - ref_alt) if has_waas else np.array([])

    r_times = rtk["times"]
    r_states = rtk["states"]
    valid_pos = np.isfinite(rtk["lats"]) & np.isfinite(rtk["lons"]) & (
        (np.abs(rtk["lats"]) > 1e-6) | (np.abs(rtk["lons"]) > 1e-6)
    )
    flt_mask = (r_states == 1) & valid_pos
    fix_mask = (r_states == 2) & valid_pos

    r_e = (rtk["lons"] - ref_lon) * deg_to_m_lon
    r_n = (rtk["lats"] - ref_lat) * DEG_TO_M_LAT
    r_u = rtk["alts"] - ref_alt

    flt_times = [r_times[i] for i in np.nonzero(flt_mask)[0]]
    fix_times = [r_times[i] for i in np.nonzero(fix_mask)[0]]
    flt_e, flt_n, flt_u = r_e[flt_mask], r_n[flt_mask], r_u[flt_mask]
    fix_e, fix_n, fix_u = r_e[fix_mask], r_n[fix_mask], r_u[fix_mask]

    all_t = list(times) + list(r_times)
    t_min, t_max = min(all_t), max(all_t)
    span_sec = (t_max - t_min).total_seconds()
    span_hr = span_sec / 3600.0
    time_fmt = "%H:%M:%S" if span_sec < 900 else "%H:%M"
    t0_str = t_min.strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"
    t1_str = t_max.strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

    fig = plt.figure(figsize=(16.0, 10.0), dpi=130)
    gs = GridSpec(3, 2, figure=fig, width_ratios=[1.05, 1.25], hspace=0.36, wspace=0.34)
    fig.suptitle(
        f"GPS/WAAS + RTK PVT Analysis — {t0_str} to {t1_str} "
        f"(WAAS: {len(times):,} | RTK: {len(r_times):,} [FIX:{len(fix_times):,}, FLT:{len(flt_times):,}] / {span_hr:.2f} hrs)",
        fontsize=12.5, fontweight="bold",
    )

    col_waas = "#2563eb"
    col_flt = "#f97316"
    col_fix = "#16a34a"

    # Left top (rows 0-1): Horizontal ENU scatter against surveyed reference
    ax_sc = fig.add_subplot(gs[0:2, 0])
    if has_waas:
        d2, se, sn = compute_stats_2drms(w_e, w_n)
        ax_sc.scatter(
            w_e, w_n, c=col_waas, marker="o", s=10, alpha=0.45, zorder=2,
            label=f"WAAS 0x12 (N={len(w_e):,} | 2DRMS={d2:.2f}m, 1σ={se:.2f}/{sn:.2f}m)",
        )
    if len(flt_e) > 0:
        d2, se, sn = compute_stats_2drms(flt_e, flt_n)
        ax_sc.scatter(
            flt_e, flt_n, c=col_flt, marker="^", s=22, alpha=0.80, zorder=3,
            label=f"RTK FLOAT (N={len(flt_e):,} | 2DRMS={d2:.2f}m, 1σ={se:.2f}/{sn:.2f}m)",
        )
    if len(fix_e) > 0:
        d2, se, sn = compute_stats_2drms(fix_e, fix_n)
        ax_sc.scatter(
            fix_e, fix_n, c=col_fix, marker="D", s=24, alpha=0.90, zorder=4,
            label=f"RTK FIX (N={len(fix_e):,} | 2DRMS={d2:.3f}m, 1σ={se:.3f}/{sn:.3f}m)",
        )
    ax_sc.scatter([0.0], [0.0], c="black", marker="+", s=90, lw=1.4, zorder=5, label="Surveyed Ref (0, 0)")
    ax_sc.axhline(0, color="gray", ls="--", lw=0.8)
    ax_sc.axvline(0, color="gray", ls="--", lw=0.8)
    ax_sc.set_title("Horizontal ENU Error vs Surveyed Reference")
    ax_sc.set_xlabel("East Error (meters)")
    ax_sc.set_ylabel("North Error (meters)")
    ax_sc.set_aspect("equal", adjustable="datalim")
    ax_sc.legend(loc="best", fontsize=8.5, framealpha=0.9)
    ax_sc.grid(True, alpha=0.3)

    # Right column: E, N, U time-series panels aligned by GPS TOW / UTC
    ax_e = fig.add_subplot(gs[0, 1])
    ax_n = fig.add_subplot(gs[1, 1], sharex=ax_e)
    ax_u = fig.add_subplot(gs[2, 1], sharex=ax_e)

    panels = [
        (ax_e, "East Error vs Surveyed Ref (UTC)", "East (m)", w_e, flt_e, fix_e, False),
        (ax_n, "North Error vs Surveyed Ref (UTC)", "North (m)", w_n, flt_n, fix_n, False),
        (ax_u, "Up (Altitude) Error vs Surveyed Ref (UTC)", "Up (m)", w_u, flt_u, fix_u, True),
    ]
    for ax, title, ylabel, w_arr, flt_arr, fix_arr, is_up in panels:
        if has_waas:
            ax.plot(times, w_arr, color=col_waas, lw=0.9, alpha=0.75,
                    label=f"WAAS (N={len(w_arr):,}, 1σ={np.std(w_arr):.2f}m)")
        if len(flt_arr) > 0:
            ax.plot(flt_times, flt_arr, color=col_flt, marker="^", ms=3.8, ls="none", alpha=0.85,
                    label=f"RTK FLOAT (N={len(flt_arr):,}, 1σ={np.std(flt_arr):.2f}m)")
        if len(fix_arr) > 0:
            ax.plot(fix_times, fix_arr, color=col_fix, marker="o", ms=3.8, ls="none", alpha=0.90,
                    label=f"RTK FIX (N={len(fix_arr):,}, 1σ={np.std(fix_arr):.3f}m)")
        ax.axhline(0, color="black", ls="--", lw=0.8)
        ax.set_title(title, fontsize=10.5)
        ax.set_ylabel(ylabel)
        if is_up:
            ax.set_xlabel("Time of Day (UTC)")
            ax.yaxis.set_major_formatter(
                plt.FuncFormatter(lambda y, _: f"{ref_alt:.1f} m" if abs(y) < 1e-9 else f"{y:+g}")
            )
        ax.xaxis.set_major_formatter(mdates.DateFormatter(time_fmt))
        ax.legend(loc="upper right", fontsize=8.0, framealpha=0.88)
        ax.grid(True, alpha=0.3)

    # Left bottom (row 2): Constellation SVs & RTK LAMBDA AR ratio
    ax_sv = fig.add_subplot(gs[2, 0], sharex=ax_e)
    if has_waas:
        ax_sv.plot(times, svs, color="forestgreen", lw=0.9, label="PVT SVs")
        ax_sv.plot(times, waas_svs, color="teal", ls="--", lw=0.9, label="WAAS GEOs")
    ax_sv.plot(r_times, rtk["svs"], color="#1d4ed8", ls=":", lw=1.0, label="RTK Common SVs")
    ax_sv.set_title("Constellation SVs & RTK AR Ratio", fontsize=10.5)
    ax_sv.set_xlabel("Time of Day (UTC)")
    ax_sv.set_ylabel("SV Count", color="forestgreen")
    ax_sv.set_ylim(0, max(10, int(np.max(rtk["svs"])) + 2))
    ax_sv.xaxis.set_major_formatter(mdates.DateFormatter(time_fmt))
    ax_sv.legend(loc="upper left", fontsize=8.0)
    ax_sv.grid(True, alpha=0.3)

    ax_rat = ax_sv.twinx()
    valid_rat = np.isfinite(rtk["ratios"]) & (rtk["ratios"] > 0.0)
    if np.any(valid_rat):
        rat_t = [r_times[i] for i in np.nonzero(valid_rat)[0]]
        ax_rat.plot(rat_t, rtk["ratios"][valid_rat], color="purple", lw=0.9, alpha=0.8, label="AR Ratio")
    ax_rat.axhline(3.0, color="purple", ls="--", lw=0.7, alpha=0.6)
    ax_rat.set_ylabel("LAMBDA Ratio", color="purple")

    fig.subplots_adjust(left=0.055, right=0.97, top=0.92, bottom=0.07)
    plt.savefig(out_path, dpi=200)
    print(f"[PASS] Saved {out_path}")
    if show_plot:
        plt.show()


def main():
    show_plot = False
    out_path = "position_error_analysis.png"
    ref_override = None
    in_paths = []
    args = sys.argv[1:]
    i = 0
    while i < len(args):
        if args[i] == "--show":
            show_plot = True
        elif args[i] in ("-o", "--out") and i + 1 < len(args):
            i += 1
            out_path = args[i]
        elif args[i] == "--ref" and i + 1 < len(args):
            i += 1
            parts = [float(x.strip()) for x in args[i].split(",")]
            if len(parts) != 3:
                print("[-] --ref expects LAT,LON,ALT")
                sys.exit(1)
            ref_override = tuple(parts)
        elif args[i].endswith((".png", ".jpg", ".pdf")) and len(in_paths) >= 1:
            out_path = args[i]
        else:
            in_paths.append(args[i])
        i += 1

    if not in_paths:
        in_paths = [find_default_input()]

    if all(p.endswith(".bin") for p in in_paths) and proto is not None:
        times, lats, lons, alts, pdops, svs, waas_svs, clk, rtk = load_stitched_bins(in_paths)
    else:
        times, lats, lons, alts, pdops, svs, waas_svs, clk, rtk = load_pvt_log(in_paths[0])

    has_rtk = len(rtk["times"]) > 0
    if len(times) == 0 and not has_rtk:
        print("[-] No valid 3D PVT or RTK epochs found.")
        sys.exit(1)

    if has_rtk:
        plot_waas_and_rtk(times, lats, lons, alts, svs, waas_svs, rtk, out_path, show_plot, ref_override)
    else:
        plot_waas_only(times, lats, lons, alts, pdops, svs, waas_svs, clk, out_path, show_plot, ref_override)


if __name__ == "__main__":
    main()
