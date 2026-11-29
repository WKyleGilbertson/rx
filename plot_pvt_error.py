#!/usr/bin/env python3
import re
import os
import sys
from datetime import datetime, timezone
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.dates as mdates

def parse_log(filename="/tmp/l1if/nav_debug.log"):
    # Matches:
    # PVT 3D FIX (6 SVs [1 WAAS], PDOP 2.45) [2026-11-12T16:19:07.353Z]: Lat ..., Lon ..., Alt ... m | Spd: ... m/s, Hdg: ...°, VUp: ... m/s | ClkBias: ... ms | Drift: ... ppb
    pvt_pattern = re.compile(
        r"PVT 3D FIX \((\d+) SVs(?: \[(\d+) WAAS\])?, PDOP ([\d\.]+)\) \[(.*?)\]: "
        r"Lat ([-+]?[\d\.]+), Lon ([-+]?[\d\.]+), Alt ([-+]?[\d\.]+) m \| "
        r"Spd: ([-+]?[\d\.]+) m/s, Hdg: ([-+]?[\d\.]+)°, VUp: ([-+]?[\d\.]+) m/s \| "
        r"ClkBias: ([-+]?[\d\.]+) ms"
    )

    epochs = []
    times = []
    timestamps = []
    lats = []
    lons = []
    alts = []
    pdops = []
    svs = []
    waas_svs = []
    speeds = []
    headings = []
    v_ups = []
    clk_biases = []

    epoch_idx = 0
    with open(filename, "r") as f:
        for line in f:
            match = pvt_pattern.search(line)
            if match:
                sv_count = int(match.group(1))
                waas_count = int(match.group(2)) if match.group(2) is not None else 0
                pdop = float(match.group(3))
                ts_str = match.group(4)
                lat = float(match.group(5))
                lon = float(match.group(6))
                alt = float(match.group(7))
                spd = float(match.group(8))
                hdg = float(match.group(9))
                vup = float(match.group(10))
                clk = float(match.group(11))

                dt = datetime.fromisoformat(ts_str.replace("Z", "+00:00"))

                epochs.append(epoch_idx)
                times.append(dt)
                timestamps.append(ts_str)
                svs.append(sv_count)
                waas_svs.append(waas_count)
                pdops.append(pdop)
                lats.append(lat)
                lons.append(lon)
                alts.append(alt)
                speeds.append(spd)
                headings.append(hdg)
                v_ups.append(vup)
                clk_biases.append(clk)
                epoch_idx += 1

    return (
        np.array(epochs),
        times,
        timestamps,
        np.array(lats),
        np.array(lons),
        np.array(alts),
        np.array(pdops),
        np.array(svs),
        np.array(waas_svs),
        np.array(speeds),
        np.array(headings),
        np.array(v_ups),
        np.array(clk_biases),
    )

def format_utc_axis(ax):
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M", tz=timezone.utc))
    ax.set_xlabel("Time of Day (UTC)")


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

def main():
    log_file = sys.argv[1] if len(sys.argv) > 1 else resolve_log("nav_debug.log")
    print(f"[*] Parsing {log_file}...")

    epochs, times, timestamps, lats, lons, alts, pdops, svs, waas_svs, speeds, headings, v_ups, clk = parse_log(log_file)

    if len(lats) == 0:
        print(f"[-] No valid PVT 3D FIX solutions found in {log_file}")
        return

    mean_lat = np.mean(lats)
    mean_lon = np.mean(lons)
    mean_alt = np.mean(alts)

    lat_rad = np.radians(mean_lat)
    m_per_deg_lat = 111132.954 - 559.822 * np.cos(2 * lat_rad) + 1.175 * np.cos(4 * lat_rad)
    m_per_deg_lon = (np.pi / 180.0) * 6378137.0 * np.cos(lat_rad)

    north_error_m = (lats - mean_lat) * m_per_deg_lat
    east_error_m = (lons - mean_lon) * m_per_deg_lon
    alt_error_m = alts - mean_alt

    std_north = np.std(north_error_m)
    std_east = np.std(east_error_m)
    std_alt = np.std(alt_error_m)
    std_2d = np.sqrt(std_north**2 + std_east**2)
    std_3d = np.sqrt(std_north**2 + std_east**2 + std_alt**2)

    duration_hr = (times[-1] - times[0]).total_seconds() / 3600.0

    print("\n" + "=" * 55)
    print("            PVT POSITION & VELOCITY SUMMARY")
    print("=" * 55)
    print(f" Total Fix Epochs : {len(lats)} ({duration_hr:.2f} hours)")
    print(f" Start Time       : {timestamps[0]}")
    print(f" End Time         : {timestamps[-1]}")
    print(f" Mean Latitude    : {mean_lat:.7f}°")
    print(f" Mean Longitude   : {mean_lon:.7f}°")
    print(f" Mean Altitude    : {mean_alt:.2f} m")
    print("-" * 55)
    print(f" North Std Dev (1σ) : {std_north:.2f} m")
    print(f" East  Std Dev (1σ) : {std_east:.2f} m")
    print(f" Horiz 2D RMS (1σ)  : {std_2d:.2f} m")
    print(f" Vert  Std Dev (1σ) : {std_alt:.2f} m")
    print(f" 3D RMS (1σ)        : {std_3d:.2f} m")
    print(f" Mean Ground Speed  : {np.mean(speeds):.3f} m/s")
    print("=" * 55 + "\n")

    fig = plt.figure(figsize=(14, 10))
    fig.suptitle(
        f"GNSS/WAAS PVT Analysis — {timestamps[0]} to {timestamps[-1]} "
        f"({len(lats):,} epochs / {duration_hr:.1f} hrs)",
        fontsize=12,
        fontweight="bold",
    )

    # 1. Horizontal Scatter (North vs East Error)
    ax1 = fig.add_subplot(2, 2, 1)
    scatter = ax1.scatter(east_error_m, north_error_m, c=pdops, cmap="viridis", s=15, alpha=0.7)
    cbar = plt.colorbar(scatter, ax=ax1)
    cbar.set_label("PDOP")
    ax1.axhline(0, color="gray", linestyle="--", linewidth=0.8)
    ax1.axvline(0, color="gray", linestyle="--", linewidth=0.8)
    ax1.set_title("Horizontal Position Error (East vs North)")
    ax1.set_xlabel("East Error (meters)")
    ax1.set_ylabel("North Error (meters)")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.axis("equal")

    # 2. Altitude Error Time Series
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.plot(times, alt_error_m, color="crimson", linewidth=1.2, label="Vertical Error")
    ax2.axhline(0, color="black", linestyle="--", linewidth=0.8)
    ax2.fill_between(
        times,
        -std_alt,
        std_alt,
        color="crimson",
        alpha=0.15,
        label=f"±1σ ({std_alt:.1f} m)",
    )
    ax2.set_title("Vertical (Altitude) Error Time Series")
    format_utc_axis(ax2)
    ax2.set_ylabel("Altitude Error (meters)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper right")

    # 3. Horizontal Error Time Series (North & East)
    ax3 = fig.add_subplot(2, 2, 3)
    ax3.plot(times, north_error_m, label=f"North Error (σ={std_north:.1f} m)", color="royalblue", linewidth=1.0)
    ax3.plot(times, east_error_m, label=f"East Error (σ={std_east:.1f} m)", color="darkorange", linewidth=1.0)
    ax3.axhline(0, color="black", linestyle="--", linewidth=0.8)
    ax3.set_title("Horizontal Error Components Over Time")
    format_utc_axis(ax3)
    ax3.set_ylabel("Error (meters)")
    ax3.grid(True, linestyle=":", alpha=0.6)
    ax3.legend(loc="upper right")

    # 4. Satellite Count & Clock Bias
    ax4 = fig.add_subplot(2, 2, 4)
    ax4.plot(times, svs, color="forestgreen", label="Total SVs in Fix", linewidth=1.5)
    if np.any(waas_svs > 0):
        ax4.plot(times, waas_svs, color="teal", linestyle="--", label="WAAS GEOs in Fix", linewidth=1.2)
    ax4.set_ylabel("SVs in Fix", color="forestgreen")
    ax4.tick_params(axis="y", labelcolor="forestgreen")
    ax4.set_ylim(0, 10)
    ax4.grid(True, linestyle=":", alpha=0.6)
    ax4.legend(loc="upper left")

    ax4_clk = ax4.twinx()
    ax4_clk.plot(times, clk, color="darkviolet", linestyle=":", label="Clk Bias (ms)", linewidth=1.2)
    ax4_clk.set_ylabel("Clock Bias (ms)", color="darkviolet")
    ax4_clk.tick_params(axis="y", labelcolor="darkviolet")
    ax4.set_title("Constellation Size & Clock Bias Over Time")
    format_utc_axis(ax4)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    output_png = "position_error_analysis.png"
    plt.savefig(output_png, dpi=200)
    print(f"[+] Plot saved to {output_png}")
    plt.show()

if __name__ == "__main__":
    main()
