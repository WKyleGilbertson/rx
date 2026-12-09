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

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools"))
try:
    import l1if_proto as proto
except ImportError:
    proto = None

# Surveyed reference coordinates (Louisville, CO)
REF_LAT = 39.983378321868884
REF_LON = -105.13598495162547
REF_ALT = 1625.0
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


def load_pvt_bin(filename):
    times, lats, lons, alts, pdops, svs, waas_svs, clk_biases = [], [], [], [], [], [], [], []
    stats = {}
    for hdr, payload in proto.iter_bin_file(filename, stats=stats, pkt_types={proto.PKT_TYPE_NAV_PVT_BIN}):
        if hdr.pkt_type != proto.PKT_TYPE_NAV_PVT_BIN:
            continue
        msg = proto.decode_payload(hdr.pkt_type, payload)
        if not msg or msg["num_sats"] < 4 or msg["nav_state"] == 0:
            continue
        wk = msg["gps_week"]
        if wk > 0:
            full_wk = wk + 2048 if wk < 1024 else wk
            u_ts = GPS_EPOCH_UNIX + full_wk * 604800.0 + msg["rx_tow_sec"] - LEAP_SECS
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
    print(f"[*] Loaded {len(times):,} epochs from {filename} "
          f"(CRC-32Q pkts={stats.get('records', 0):,}, resyncs={stats.get('resync_events', 0)})")
    return times, np.array(lats), np.array(lons), np.array(alts), np.array(pdops), np.array(svs), np.array(waas_svs), np.array(clk_biases)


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
    return times, np.array(lats), np.array(lons), np.array(alts), np.array(pdops), np.array(svs), np.array(waas_svs), np.array(clk_biases)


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
    for p in paths:
        rev = extract_bin_revision(p)
        if rev:
            revs.add(rev)
        t, la, lo, al, pd, sv, ws, ck = load_pvt_bin(p)
        if len(t) > 0:
            chunks.append((t, la, lo, al, pd, sv, ws, ck))
    if len(revs) > 1:
        print(f"[!] Warning: stitching .bin files from multiple revisions: {sorted(revs)}")
    if not chunks:
        empty = np.array([])
        return [], empty, empty, empty, empty, empty, empty, empty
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
    return times, lats, lons, alts, pdops, svs, waas_svs, clk


def main():
    show_plot = False
    out_path = "position_error_analysis.png"
    in_paths = []
    args = sys.argv[1:]
    i = 0
    while i < len(args):
        if args[i] == "--show":
            show_plot = True
        elif args[i] in ("-o", "--out") and i + 1 < len(args):
            i += 1
            out_path = args[i]
        elif args[i].endswith((".png", ".jpg", ".pdf")) and len(in_paths) >= 1:
            out_path = args[i]
        else:
            in_paths.append(args[i])
        i += 1

    if not in_paths:
        in_paths = [find_default_input()]

    if all(p.endswith(".bin") for p in in_paths) and proto is not None:
        times, lats, lons, alts, pdops, svs, waas_svs, clk = load_stitched_bins(in_paths)
    else:
        times, lats, lons, alts, pdops, svs, waas_svs, clk = load_pvt_log(in_paths[0])

    if len(times) == 0:
        print("[-] No valid 3D PVT epochs found.")
        sys.exit(1)

    ref_lat = float(np.mean(lats))
    ref_lon = float(np.mean(lons))
    ref_alt = float(np.mean(alts))
    deg_to_m_lon = 111319.5 * math.cos(math.radians(ref_lat))
    east_m = (lons - ref_lon) * deg_to_m_lon
    north_m = (lats - ref_lat) * DEG_TO_M_LAT
    vert_m = alts - ref_alt

    span_hr = (times[-1] - times[0]).total_seconds() / 3600.0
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
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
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
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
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
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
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


if __name__ == "__main__":
    main()
