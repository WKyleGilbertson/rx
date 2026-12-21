# L1IFCape Receiver Software User Manual

## 1. System Architecture & Binaries

The receiver splits deterministic 1 kHz baseband loop closure from asynchronous 5 Hz navigation, isolated L1 RTK processing, and thin remote visualization across six binaries:

| Binary | Install / Output Path | Role |
| :--- | :--- | :--- |
| **`l1iftrkd`** | `/usr/local/sbin/l1iftrkd` | Pure-C 1 kHz hard-RT tracking daemon (`SCHED_FIFO` prio 90). Services `/dev/spc` 1 ms interrupts, closes 8 FLL/PLL/DLL channels, and publishes epochs to `/dev/shm/l1if_telemetry`. |
| **`l1ifnavd`** | `/usr/local/sbin/l1ifnavd` | Pure-C11 (zero-`libstdc++`, zero-heap) headless 5 Hz navigation and integrity daemon. Runs UIO FFT acquisition, GPS/WAAS subframe decoding, EKF/WLS PVT, DO-229E Beta-0..3 protection levels, 1PPS/RTC steering, TCP/UDP C2, deterministic `.bin` replay (`--replay`), and `.bin` logging. |
| **`l1ifrtkd` / `l1ifrtkd-host`** | `/usr/local/sbin/l1ifrtkd` (`bin/<HOST_TAG>/l1ifrtkd-host`) | Isolated Phase 4 L1 double-difference RTK sidecar (`systemd/l1ifrtkd.service`). Consumes `0x14 SYNC_OBS` + `0x16 RAW_NAV_FRAME` (UDP `16370` or TCP `16367` `STREAM ON`) and NTRIP/RTCMv3 (`ntrip.conf`), publishing 1 Hz `0x19 RTK_PVT` on UDP `16368` without touching DO-229E PVT or 1PPS steering. |
| **`rxsh` / `rxsh-host`** | `/usr/local/bin/rxsh` (`bin/<HOST_TAG>/rxsh-host`) | Stateless 3-page wide-character `ncursesw` terminal dashboard and C2 controller. Connects over UDP + TCP `16367` with zero `/dev/spc` or shared-memory dependencies. |
| **`rxsh-gui`** | `bin/<HOST_TAG>/rxsh-gui` | Cross-platform Dear ImGui + SDL2 desktop telemetry monitor, RTK sidecar view, skyplot, log drawer, and C2 controller. |
| **`seed_nvram`** | `/usr/local/bin/seed_nvram` | Seeds MAX31343 RTC NVRAM and 24CS256 EEPROM with initial time, position, and almanac state. |

---

## 2. Service Management (`systemd`)

`l1ifnavd.service` declares `Requires=l1iftrkd.service` and `After=l1iftrkd.service`. Restarting `l1ifnavd` preserves uninterrupted 1 kHz carrier/code lock in `l1iftrkd`.

The optional Phase 4 RTK sidecar runs under `l1ifrtkd.service` (`systemd/l1ifrtkd.service`), which declares `After=l1ifnavd.service network-online.target` and `Wants=network-online.target` **without** `Requires=l1ifnavd.service` so `l1ifnavd` remains strictly isolated. `l1ifrtkd.service` runs as `User=beagle`, `Group=l1if`, `WorkingDirectory=-/etc/l1if` (reading `/etc/l1if/ntrip.conf`), `ExecStart=/usr/local/sbin/l1ifrtkd`, `Restart=on-failure`, `RestartSec=5`, and sends output directly to `journald` (no `/tmp/l1if` log file).

* **Start or restart daemons:**
  ```bash
  sudo systemctl start l1iftrkd.service l1ifnavd.service
  sudo systemctl restart l1ifnavd.service
  sudo systemctl restart l1ifrtkd.service
  ```
* **Stop cleanly (sidecar/navigation first, then tracking):**
  ```bash
  sudo systemctl stop l1ifrtkd.service l1ifnavd.service l1iftrkd.service
  ```
* **Check live service status and journal output:**
  ```bash
  systemctl status l1iftrkd.service l1ifnavd.service l1ifrtkd.service --no-pager -l
  journalctl -u l1ifnavd.service -n 30 --no-pager
  journalctl -u l1ifrtkd.service -f
  ```
* **Deploy updated binaries and units on BeagleV (`~/lab/rx`):**
  ```bash
  sudo make install-l1ifnavd install-rxsh   # Cycles l1ifnavd only; keeps l1iftrkd warm
  sudo make install-service                # Installs/reloads l1iftrkd & l1ifnavd units and restarts both
  sudo make install-rtk-service            # Installs l1ifrtkd + unit, populates /etc/l1if/ntrip.conf if absent, enables service
  sudo make install-l1ifrtkd               # Updates /usr/local/sbin/l1ifrtkd and restarts l1ifrtkd.service
  ```

---

## 3. Daemon CLI Flags & Environment Variables

### `l1iftrkd` Command-Line Options

`l1iftrkd` keeps FPGA hardware configured permanently at `cfg.nms = 0` (`1 ms` dumps, since FPGA `c_data_ready` is a 1-cycle strobe not latched across `MS_IRQ`). Dynamic correlator spacing updates in-flight (`sp=8->2`, `±0.125` chip via `SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`) once locked, while variable PDI (`1/2/5/10 ms` GPS; `1 ms` max SBAS) runs via 64-bit software coherent I/Q accumulation with bit-edge alignment and seamless `ca_epochs > 1` rollover ride-through. CLI flags override matching environment variables.

| Flag | Environment Variable | Default | Effect |
| :--- | :--- | :--- | :--- |
| `--spacing <1..8>` (or `--spacing=<N>`) | `L1IF_TRKD_SPACING` | `2` (`±0.125` chip) | Target narrow correlator E–L half-spacing in sample clocks (`1..8` at 16 clocks/chip; acquisition/pull-in always starts at `8`). |
| `--max-pdi-ms <1\|2\|5\|10>` (or `--max-pdi-ms=<N>`) | `L1IF_TRKD_MAX_PDI_MS` | `10` (`10 ms`) | Maximum software coherent PDI window in milliseconds for GPS (`1`, `2`, `5`, or `10` ms; SBAS PRNs `>= 120` always clamp to `1 ms`). |
| `--max-nms <0..3>` (or `--max-nms=<N>`) | `L1IF_TRKD_MAX_NMS` | `3` (`10 ms`) | Maximum software coherent PDI selector (`0=1 ms`, `1=2 ms`, `2=5 ms`, `3=10 ms`; SBAS always clamps to `0`). |
| `--diag` | `L1IF_TRKD_DIAG` | `0` (off) | Enables periodic 5 s `[DIAG]` channel status lines in `l1iftrkd.log` (startup milestones, FLL/PLL transitions, degraded warnings, and `[TRK-CFG]` transitions always log). |

### `l1ifnavd` Command-Line Options

| Flag | Effect |
| :--- | :--- |
| *(none)* | Local `.bin` logging is **off by default**; `nav_debug.log` is enabled in `$L1IF_LOG_DIR`. |
| `--bin-log` | Enables local `.bin` session logging at startup (can also be toggled via `BINLOG ON\|OFF`). |
| `--no-bin-log` | Forces startup `.bin` logging off even if `L1IF_BIN_LOG=1` is set. |
| `--no-debug-log` | Suppresses `nav_debug.log` and redirects `stdout`/`stderr` to `/dev/null` (default in `systemd/l1ifnavd.service`). |
| `--debug-log` | Forces `nav_debug.log` creation even if `L1IF_DEBUG_LOG=0` is set. |
| `--replay <file.bin>` | Runs deterministic offline replay of a CRC-32Q `.bin` archive (no `/dev/spc`, SHM, or EEPROM writes) and prints fix summary stats. |

### `l1ifrtkd` / `l1ifrtkd-host` Command-Line Options

| Flag | Effect |
| :--- | :--- |
| `--conf <ntrip.conf>` | Path to NTRIP RTCMv3 caster configuration file (default: `ntrip.conf`). |
| `--nav <host>` | Connect to `l1ifnavd` over TCP `16367` (`STREAM ON`) to ingest `0x14`/`0x16` across routed networks (omit to listen passively on local UDP `16370`). |
| `--host <ip>` | Destination IPv4 address for outgoing UDP `16368` `0x19 RTK_PVT` frames (default: `255.255.255.255`, which also sends a `127.0.0.1` loopback copy). |
| `--log <out.bin>` | Write CRC-32Q-framed `0x19 RTK_PVT` records (`hdr.dev_tag = rtkd:<8-char-hash>`) to `<out.bin>`. |
| `--replay <nav.bin> <base.rtcm3>` | Run deterministic offline replay from a captured `.bin` telemetry log and RTCMv3 base file (optional `--log <out.bin>`). |
| `--diag` | Print per-SV drop diagnostics (`no_eph`, `no_base`, `low_el`, `half_cycle`, `outlier`) and epoch alignment (`dt_ms`) every 5 s. |
| `-v`, `--version` | Print `=== l1ifrtkd v<M>.<m>.<p> Built: <date> GitTag:<8hex> GitCI:<hash> ===` and exit. |

```bash
# Live host RTK sidecar pulling rover stream from BeagleV via TCP 16367
./bin/Linux_x86_64/l1ifrtkd-host --nav beaglev.local --conf ntrip.conf [--diag] [--log rtk.bin]

# Offline deterministic replay
./bin/Linux_x86_64/l1ifrtkd-host --replay logs/nav_sample.bin logs/base.rtcm3 --log rtk_out.bin

# Print build version and GitCI
./bin/Linux_x86_64/l1ifrtkd-host --version
```

### Environment Variables

| Variable | Default | Applies To | Description |
| :--- | :--- | :--- | :--- |
| **`L1IF_LOG_DIR`** | `/tmp/l1if` | `l1iftrkd`, `l1ifnavd` | Directory for `.bin`, `.log`, and on-demand `debug_prn*.csv` dumps. |
| **`L1IF_TRKD_SPACING`** | `2` | `l1iftrkd` | Default target narrow correlator spacing in sample clocks (`1..8`; overridden by `--spacing`). |
| **`L1IF_TRKD_MAX_PDI_MS`** | `10` | `l1iftrkd` | Default max GPS software coherent PDI in ms (`1`, `2`, `5`, `10`; overridden by `--max-pdi-ms`). |
| **`L1IF_TRKD_MAX_NMS`** | `3` | `l1iftrkd` | Default max GPS software coherent PDI selector (`0..3`; overridden by `--max-nms`). |
| **`L1IF_TRKD_DIAG`** | `0` | `l1iftrkd` | Set to `1` to enable 5 s periodic `[DIAG]` lines in `l1iftrkd.log` (overridden by `--diag`). |
| **`L1IF_BIN_LOG`** | `0` | `l1ifnavd` | Set to `1` to enable startup `.bin` logging. |
| **`L1IF_DEBUG_LOG`** | `1` | `l1ifnavd` | Set to `0` to disable startup `nav_debug.log` output. |
| **`L1IF_HOST`** | `127.0.0.1` | `rxsh`, `rxsh-host` | Default target hostname or IPv4 address when omitted on the CLI. |

---

## 4. Client CLI Usage (`rxsh`, `rxsh-host`, `rxsh-gui`)

### Terminal Client (`rxsh` on BeagleV / `rxsh-host` on Linux or macOS)

```bash
rxsh                                        # Connect to 127.0.0.1 (local BeagleV)
rxsh --record /path/to/dir                  # Connect to 127.0.0.1 and record .bin locally
./bin/Linux_x86_64/rxsh-host beaglev.local  # Connect remotely via mDNS .local or IPv4
./bin/Linux_x86_64/rxsh-host beaglev.local --record ./logs
```

Passing `--record` (or `-r`) without a path defaults to `./logs`.

* **UTF-8 Locale & Degree Symbol (`°`):** `rxsh` and `rxsh-host` link against wide-character `-lncursesw` and call `std::setlocale(LC_ALL, "")` to render UTF-8 degree symbols (`°`) in `Mag < A°` and aviation DDM coordinates. Ensure a UTF-8 locale such as `LANG=en_US.utf8` is active (on BeagleV or inside `tmux` with `tmux -u`); non-UTF-8 `tmux` sessions fall back to rendering `_` in place of `°`.

### Desktop GUI (`rxsh-gui`)

```bash
./bin/Linux_x86_64/rxsh-gui                 # Launch GUI (defaults to beaglev.local / 127.0.0.1)
./bin/Linux_x86_64/rxsh-gui beaglev.local   # Launch and connect immediately to target host
```

---

## 5. Interactive Controls (`rxsh` TUI & `rxsh-gui`)

### `rxsh` / `rxsh-host` Keyboard Hotkeys

| Key | Action | C2 / Client Effect |
| :--- | :--- | :--- |
| **`1`** | Page 1: Main Dashboard | Time, ENU velocity, WGS-84 position, `InFix:` / `Trkd/Wait:` satellite partition (driven by authoritative `0x14 SYNC_OBS` `L1IF_OBS_FLAG_USED_IN_PVT` flags), 8-channel table (`Mag < A°`), normalized 8-char stack GitCI revisions, rolling event log. |
| **`2`** | Page 2: Integrity, Metrics & RTK | DO-229E `HPL` / `VPL`, `phase_of_flight`, WAAS mode/correction status, aviation DDM coordinates (`DD° MM.MMMMM' N/S`, `DDD° MM.MMMMM' E/W`), clock bias `us (m)` & DOP metrics, and live `0x19 RTK_PVT` sidecar block (state, common SVs/ref PRN, ratio/sigma, ENU baseline, LLA). |
| **`3`** | Page 3: Constellation Map | Queries `SKYMAP` (`0x23`) and plots tracked/predicted SV azimuth & elevation. |
| **`w` / `W`** | Cycle WAAS Mode | Cycles `OFF` -> `BETA0` -> `BETA1` -> `BETA2` -> `BETA3` -> `OFF`. |
| **`l` / `L`** | Toggle Local `.bin` Recording | Starts/stops client-side `.bin` recording into `./logs/` (or `--record` dir). |
| **`r` / `R`** | Toggle 1 kHz Raw Stream | Sends `RAW ON` / `RAW OFF` (streams `0x10 TRK_SNAP` on UDP `16369`). |
| **`s` / `S`** | Trigger Sky Scan | Sends `SCAN` (runs immediate hardware UIO FFT acquisition sweep). |
| **`m` / `M`** | Cycle Coherent Window | Sends `SEARCH_MS` (cycles FFT integration time `2 ms` / `3 ms` / `5 ms` / `10 ms`). |
| **`d` / `D`** | Dump Correlator CSV | Sends `DUMP` (`SIGUSR1` to `l1iftrkd` -> 1,000-epoch `debug_prn*.csv` in `$L1IF_LOG_DIR`). |
| **`7`** | Purge Ephemeris | Sends `PURGE 1` (clears cached broadcast ephemerides). |
| **`8`** | Purge Almanac & Iono | Sends `PURGE 2` (clears stored almanac and Klobuchar parameters). |
| **`9`** | Cold Reset | Sends `PURGE 3` (clears stored position, time, ephemeris, and almanac). |
| **`q` / `Q`** | Quit Client | Exits `rxsh` cleanly; `l1iftrkd` and `l1ifnavd` continue running undisturbed. |

### `rxsh-gui` Toolbar, Panels & Clipboard Support

* **Row 1 (Connection & Display):** `Host` text box, `Connect` button, `Theme` (`Classic` Trimble / `Dark`), and `Scale` (`1.00x`–`1.50x`).
* **Row 2 (Receiver Control):** `WAAS: <MODE>`, `Record .bin` (local host capture), `RAW 1kHz`, `Scan`, `Search: <N>ms`, `Purge 1`, `Purge 2`, `Purge 3`.
* **Tabs & Panels:**
  * `Monitor` (Page 1): 3-column layout with Time/Velocity/Position in aviation DDM format (`DD° MM.MMMMM' N/S`, `DDD° MM.MMMMM' E/W`) and clock bias formatted in `us (m)` via `RxshFormat` (Col 1), Receiver Mode/DOPs & Integrity/Status LEDs/Firmware Info with 8-char normalized `NAVD`/`DRV`/`GW`/`RTKD` GitCI hashes (Col 2, showing `---` when `l1ifrtkd` is offline), and Satellite Data + **`RTK SIDECAR`** panel (Col 3, showing `FIXED`/`FLOAT`/`NONE`/`OFFLINE`, common SVs/ref PRN, ratio/3D sigma, Lat/Lon, Alt, and ENU baseline).
  * `Channels` (Page 2): Per-channel tracking state, C/N0, PLI, Doppler, code phase, right-justified `Prompt_I` and `Prompt_Q` accumulators, `Mag < A°` (matching `rxsh` Page 1), subframe mask, and parity pass/fail counters.
  * `Skyplot` (Page 3): Polar Az/El constellation plot.
  * `SYS LOG (0x18)`: Collapsible event log drawer rendered as a read-only multi-line text view so log snippets can be highlighted and copied cleanly.
* **Selectable & Copyable Telemetry:** Every value field in the `Monitor` tab supports mouse drag-selection, double-click word select, `Ctrl+C`/`Cmd+C` (pausing live updates on the active field while selecting), and right-click **`Copy`**. Right-clicking anywhere in the `POSITION (WGS-84)` or `RTK SIDECAR` panels also provides **`Copy Lat, Lon, Alt`**.

---

## 6. Network Ports & C2 Command Reference

### UDP / TCP Port Map

| Port | Protocol | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| **`16367`** | **TCP & UDP** | Client <-> `l1ifnavd` | Command & Control (`C2_CMD` text/binary + `0x23` queries; TCP `STREAM ON` pushes binary telemetry to `rxsh`, `rxsh-gui`, and `l1ifrtkd --nav`). |
| **`16368`** | **UDP** | `l1ifnavd` / `l1ifrtkd` -> Clients | **Navigation Interface (NI):** `0x11 PVT_JSON`, `0x12 NAV_PVT_BIN` (5 Hz), `0x13 SENSOR_STATUS` (1 Hz), `0x19 RTK_PVT` (1 Hz sidecar, broadcast + `127.0.0.1` loopback copy). |
| **`16369`** | **UDP** | `l1ifnavd` -> Clients | **Maintenance Raw:** `0x10 TRK_SNAP` (1 kHz correlator stream when `RAW ON` is active). |
| **`16370`** | **UDP** | `l1ifnavd` -> Clients | **Maintenance Interface (MI):** `0x14 SYNC_OBS`, `0x15 UI_CHANNELS`, `0x16 RAW_NAV_FRAME`, `0x17 SKY_MAP`, `0x18 DEBUG_MSG`. |

### C2 Text Commands (Port `16367`)

Send commands over TCP (`nc beaglev.local 16367`) or UDP (`printf "CMD\n" | nc -u -w1 beaglev.local 16367`):

| Command | Arguments | Response / Action |
| :--- | :--- | :--- |
| **`WAAS`** | `STATUS \| OFF \| BETA0 \| BETA1 \| BETA2 \| BETA3` | Queries or sets the active SBAS/WAAS operational class and reserves CH 7 (or CH 6 & 7). |
| **`BINLOG`** | `ON \| OFF` | Opens or closes `nav_<git>_<utc>.bin` in `$L1IF_LOG_DIR` on BeagleV at runtime. |
| **`DBGLOG`** | `ON \| OFF` | Enables or disables `nav_debug.log` event writes at runtime. |
| **`RAW`** | `ON \| OFF` | Enables or disables 1 kHz `0x10 TRK_SNAP` streaming on UDP `16369`. |
| **`SCAN`** | *(none)* | Triggers an immediate UIO FFT open-sky acquisition sweep across untracked PRNs. |
| **`SEARCH_MS`** | *(none)* | Cycles coherent FFT search integration window (`2` -> `3` -> `5` -> `10` ms). |
| **`DUMP`** | *(none)* | Signals `l1iftrkd` (`SIGUSR1`) to write 1,000-epoch `debug_prn*.csv` snapshots. |
| **`SKYMAP`** | *(none)* | Emits an immediate `0x17 SKY_MAP` packet on UDP `16370` (and active TCP streams). |
| **`PURGE`** | `1 \| 2 \| 3` | `1`: Ephemeris reset; `2`: Almanac/Iono reset; `3`: Full cold reset (Pos/Time/Eph/Alm). |
| **`VERSION`** | *(none)* | Returns `NAVD`, `TRKD`, `DRV`, and `GW` GitCI hashes. |
| **`STREAM`** | `ON \| OFF` | Enables or disables framed binary telemetry push over the connected TCP `16367` socket. |

---

## 7. WAAS / SBAS Operational Modes & Fail-Down (`BETA0`–`BETA3`)

| Mode | Channel Split | DO-229E Operational Class | Alert Limits (`HAL` / `VAL`) | Corrections & Integrity Applied |
| :--- | :--- | :--- | :--- | :--- |
| **`OFF`** | 8 GPS / 0 WAAS | GPS-Only + RAIM FDE | FDE `HPL_FD` / `VPL_FD` | Klobuchar iono + Saastamoinen tropo + RAIM exclusion. |
| **`BETA0`** | 7 GPS / 1 WAAS | GEO Ranging Only | `HAL = 556 m` / No `VAL` | Uses WAAS GEO pseudorange (`MT 9` ephemeris) without differential corrections. |
| **`BETA1`** | 6 GPS / 2 WAAS | En Route / Terminal / LNAV | `HAL = 556 m (0.3 NM)` / No `VAL` | Fast/long-term (`MT 1–5`, `7`, `24–25`) + iono grid (`MT 18`, `26`). |
| **`BETA2`** | 6 GPS / 2 WAAS | **LNAV/VNAV** Vertical Guidance | **`HAL = 556 m` / `VAL = 50 m`** | Adds `MT 10` degradation + `MT 27/28` covariance; computes 5 Hz `HPL_SBAS` & `VPL_SBAS`. |
| **`BETA3`** | 6 GPS / 2 WAAS | **LPV / LPV-200** Precision Approach | **`HAL = 40 m` / `VAL = 35 m`** | Tighter LPV limits within 6.2 s TTA; fails down cleanly (`4 -> 3 -> 2 -> 0`) without dropping 3D fix. |

`phase_of_flight` values in `0x12 NAV_PVT_BIN`: `0 = En Route (ENRT)`, `2 = LNAV`, `3 = LNAV/VNAV`, `4 = LPV`.

---

## 8. Logging, Binary Framing & Offline Audit Tools

### Files Written in `$L1IF_LOG_DIR` (`/tmp/l1if` on BeagleV)

* **`nav_<git>_<YYYYMMDD_HHMMSS>.bin`**: Primary binary telemetry and replay archive (`[RFE_Header_t (35 B) | Payload | CRC-32Q (4 B)]`).
* **`l1iftrkd.log`**: Layer 1 startup banner, channel `ASSIGN`/`Disable` events, watchdog alerts, and `[TRK-CFG]` correlator/PDI transition lines (`[TRK-CFG] CH <c> (PRN <p>) @ <ms> ms | sp:<old>-><new> | nms:<old>(<ms>ms)-><new>(<ms>ms) | reason:<narrow|wide|pdi-up|slip-drop|stall-drop> | CN0:<dB-Hz> | PLI:<val>`).
* **`nav_debug.log`**: Optional human-readable event log (disabled in `systemd` via `--no-debug-log` to save tmpfs RAM).
* **`debug_prn<PRN>_<epoch>.csv`**: On-demand 1,000-epoch correlator dump (`IP,QP,IE,QE,IL,QL,IN,QN,Doppler,FLL,PLL`) triggered by `DUMP` / `[d]`.

### Binary Packet Types in `.bin` & UDP

| ID | Name | Rate | Contents |
| :--- | :--- | :--- | :--- |
| **`0x10`** | `TRK_SNAP` | 1 kHz | Raw correlator accumulators & loop discriminators (UDP `16369` when `RAW ON`). |
| **`0x11`** | `PVT_JSON` | 5 Hz | Legacy ASCII JSON PVT stream on UDP `16368` for lightweight external scripts. |
| **`0x12`** | `NAV_PVT_BIN` | 5 Hz | Position, velocity, clock bias/drift, DOPs, `HPL`/`VPL`, `phase_of_flight`, `nav_state`. |
| **`0x13`** | `SENSOR_STATUS` | 1 Hz | Start mode, scan state, `waas_mode`, `waas_applied`, fault flags, SW/DRV/GW GitCI. |
| **`0x14`** | `SYNC_OBS` | 5 Hz | Per-SV pseudorange, unwrapped L1 carrier phase (`ADR`), Doppler, C/N0, `USED_IN_PVT` flag. |
| **`0x15`** | `UI_CHANNELS` | 5 Hz | Per-channel tracking state, subframe mask, PLI, parity pass/fail counters. |
| **`0x16`** | `RAW_NAV_FRAME` | Event | Raw 300-bit GPS subframes and 250-bit WAAS frames for replay and RTK. |
| **`0x17`** | `SKY_MAP` | Query | Predicted/tracked SV azimuth, elevation, and health (`SKYMAP` command). |
| **`0x18`** | `DEBUG_MSG` | Event | Timestamped ASCII diagnostic events correlated to exact `sample_tick` and `seq_num`. |
| **`0x19`** | `RTK_PVT` | 1 Hz | Isolated Phase 4 RTK sidecar solution (`FIXED`/`FLOAT`/`NONE`, LLA, ENU baseline, LAMBDA ratio, 3D sigma; `dev_tag = rtkd:<8-char-hash>`). |

### Client-Side `.bin` Recording (`RxshLink`)

When recording is active in `rxsh`, `rxsh-host`, or `rxsh-gui` (`--record [dir]`, hotkey `l`, or `Record .bin`), `RxshLink` writes both `0x12 NAV_PVT_BIN` (WAAS) and `0x19 RTK_PVT` (RTK sidecar) into the same revision-keyed `nav_<git>_<YYYYMMDD_HHMMSS>.bin` archive using identical `[RFE_Header_t | Payload | CRC-32Q]` framing. Broadcast + `127.0.0.1` loopback duplicates of `0x19 RTK_PVT` are automatically deduplicated in `RxshLink`, while `l1ifnavd` remains strictly isolated from RTK packets.

### Offline Audit & Plotting Scripts (`~/bvf/rx`)

```bash
./audit_soak.py logs/nav_<git>_<timestamp>.bin           # Full soak health, continuity, accuracy & [RTK SIDECAR] report
python3 plot_pvt_error.py logs/nav_<git>_<ts>.bin        # ENU/altitude/constellation plot (auto-overlays WAAS + RTK FLOAT/FIX)
```

* **`plot_pvt_error.py`:** Automatically detects `0x19 RTK_PVT` alongside `0x12 NAV_PVT_BIN` (supporting multi-file `.bin` stitching and optional `--ref LAT,LON,ALT`). When `0x19` records are present, it plots WAAS (`0x12`), RTK `FLOAT`, and RTK `FIX` together against the surveyed reference (aligned by GPS TOW / UTC) on a horizontal ENU scatter plot (with epoch counts, `2DRMS`, and `1σ` legend) plus separate East, North, and Up time-series panels and a Constellation SVs / LAMBDA AR Ratio panel. When no `0x19` packets are present, the original 4-panel WAAS-only layout is preserved.
* **`audit_soak.py`** (backed by `tools/soak_audit_lib.py`):
  * Prints a latest-run-scoped `Trk Spacing/PDI:` line under `[5] HARDWARE & TRACKING HEALTH ANOMALIES` summarizing `[TRK-CFG]` transitions (`narrow`, `wide`, `min` spacing, `PDI up`, `max` PDI ms, `slip` and `stall` drops). Counters automatically reset whenever a new `=== l1iftrkd` startup banner is encountered in `l1iftrkd.log`, so stale pre-restart counts never pollute the active run's audit.
  * Prints a dedicated `[RTK SIDECAR]` summary section whenever `0x19` records exist (sidecar `rtkd:` GitCI, base STID, common SVs, total epoch count, `% FIX / % FLOAT / % SINGLE`, LAMBDA AR ratio `min / med / max`, and E/N/U mean ± 1σ + 2DRMS accuracy vs. surveyed reference).

---

## 9. Multi-Architecture Build & Verification Targets (`Makefile`)

The repository lives on a shared NAS (`~/bvf/rx` on `p2p`, `~/lab/rx` on `BeagleV`) and isolates host objects/binaries by `HOST_TAG := $(shell uname -s)_$(shell uname -m)`:

* **`make -j16`**: Cross-compiles RISC-V target binaries into `bin/` (pure-C11 `l1iftrkd` & `l1ifnavd`, plus `l1ifrtkd`, `rxsh`, `seed_nvram`).
* **`make l1ifrtkd`**: Cross-compiles the isolated RISC-V RTK sidecar into `bin/l1ifrtkd` (with `version_stamp.o`).
* **`make l1ifrtkd-host`**: Builds the native host RTK sidecar into `bin/$(HOST_TAG)/l1ifrtkd-host` (with `build/host_rtkd_$(HOST_TAG)/version_stamp.o`).
* **`make rxsh-host`**: Builds native host TUI client (`-lncursesw`) into `bin/$(HOST_TAG)/rxsh-host`.
* **`make rxsh-gui`**: Builds native Dear ImGui + SDL2 client into `bin/$(HOST_TAG)/rxsh-gui`.
* **`sudo make install-l1ifrtkd` / `sudo make install-rtk-service`**: Installs `/usr/local/sbin/l1ifrtkd` (and `systemd/l1ifrtkd.service` + `/etc/l1if/ntrip.conf` on initial setup) and enables/restarts `l1ifrtkd.service`.
* **`make test`**: Runs all **35 native host unit test suites** under `-std=c++17 -Wall -Wextra -Werror` (`test_clock_math`, `test_waas_decoder`, `test_waas_corrections`, `test_waas_beta2`, `test_waas_beta3`, `test_lpv_hysteresis`, `test_waas_sbas_geo`, `test_waas_iono`, `test_waas_protection_ext`, `test_waas_integrity_ext`, `test_waas_corrections_ext`, `test_l1if_proto`, `test_ephemeris_math`, `test_obs_preprocessor`, `test_obs_preprocessor_ext`, `test_nav_ekf`, `test_velocity_solver`, `test_pvt_solver`, `test_pvt_solver_ext`, `test_nav_decoder`, `test_nav_decoder_ext`, `test_nav_almanac`, `test_constellation`, `test_channel_sync`, `test_channel_sync_ext`, `test_channel_obs`, `test_rtcm_decoder`, `test_rtk_solver`, `test_rtk_tcp_stream`, `test_rxsh_format`, `test_search_manager`, `test_pcs_cache`, `test_acq_eng`, `test_trkchan`, `test_nav_replay`).
* **`make test-riscv`**: Cross-compiles all **35 unit test suites** into `bin/riscv64_test/` for on-target BeagleV execution.
* **`make dalb-check`**: Runs the 5-gate DO-178B Level B verification suite on the pure-C11 tracking & navigation stack — zero-heap check, zero-`libstdc++` `readelf -d` check (`bin/l1ifnavd`, `bin/l1iftrkd`), strict C11 `-fanalyzer` + `-fstack-usage` check (in `build/dalb/`, failing on unbounded `dynamic` frames), `cppcheck --std=c11`, and ASan + UBSan execution across all **35 host unit test suites** (in `build/dalb_san/`).
* **`make coverage`**: Builds and runs all **35 host unit test suites** with `--coverage -O0 -g` in `build/dalb_cov/`, prints a per-file Statement (Line) and Decision (Branch) coverage table scoped to `src/*_c.c` (**99.8% Statement (2230/2234) / 93.1% Decision (2095/2250)** across the 16 tested core algorithm `src/*_c.c` modules), and writes an HTML report to `build/dalb_cov/coverage.html` via `gcovr` (or `gcov` fallback). See [`docs/RTM.md`](RTM.md) for the DO-229E / IS-GPS-200 / DO-178B Level B Requirements Traceability Matrix.
* **`make lint`**: Runs `cppcheck` static analysis across `src/` and `inc/`.

---

## 10. Network Time Distribution (IEEE 1588v2 PTP & Stratum 1 NTP)

BeagleV-Fire (`192.168.50.5`) operates simultaneously as an **IEEE 1588v2 Layer-2 Hardware PTP Grandmaster (`ClockClass 6`)** and a **Stratum 1 NTP Server**, distributing GPS-traceable time across the LAN at sub-microsecond accuracy for hardware-PTP clients and low-microsecond accuracy for standard NTP clients.

### Hardware Timing Chain (`2a576b99` Gateware + `spc.ko` HW-SYNC)

```
GPS 1PPS (spc.v, 2a576b99) ──► 16.368 MHz DCTCXO-clocked GEM0 TSU (/dev/ptp0)
                                  ▲ disciplined to ±1 ns by spc.ko (HW-SYNC)
                                  ├──► ptp4l-gm.service (Layer-2 HW PTP Grandmaster, eth0)
                                  └──► chrony (Stratum 1 NTP, PHC /dev/ptp0 refclock)
```

1. `l1ifnavd` disciplines the 16.368 MHz SiT5155 DCTCXO and aligns the FPGA hardware 1PPS (`spc.v`, gateware `2a576b99`) to GPS time.
2. The PolarFire SoC GEM0 Time Stamp Unit (`/dev/ptp0`) is clocked directly from the 16.368 MHz DCTCXO and latched on every 1PPS edge.
3. `spc.ko` (`HW-SYNC`) closes the hardware servo loop directly on `/dev/ptp0` to **±1 ns** in TAI timescale.

> **Important:** Because `spc.ko` (`HW-SYNC`) exclusively disciplines `/dev/ptp0`, **never run `phc2sys` writing to `/dev/ptp0` on `BeagleV`**.

### Simultaneous Grandmaster & Stratum 1 NTP on `BeagleV` (`192.168.50.5`)

#### IEEE 1588v2 Layer-2 Hardware PTP Grandmaster (`ptp4l-gm.service`)
* Runs hardware-timestamped Layer-2 PTP on `eth0`:
  ```bash
  ptp4l -i eth0 -f /etc/linuxptp/gmaster.cfg -H
  ```
* Advertises locked GPS Grandmaster properties via `pmc`:
  ```bash
  sudo pmc -u -b 0 "SET GRANDMASTER_SETTINGS_NP \
    clockClass 6 \
    clockAccuracy 0x21 \
    offsetScaledLogVariance 0xffff \
    currentUtcOffset 37 \
    leap61 0 leap59 0 \
    currentUtcOffsetValid 1 \
    ptpTimescale 1 \
    timeTraceable 1 frequencyTraceable 1 \
    timeSource 0x20"
  ```
  (`clockClass 6` = primary GPS-locked reference, `clockAccuracy 0x21` = within 100 ns, `currentUtcOffset 37` = TAI–UTC leap-second offset, `timeSource 0x20` = GPS).

#### Stratum 1 NTP Server (`chrony`)
* Reads `/dev/ptp0` directly as a read-only PHC reference clock (`TAI - 37 s = UTC`) while serving the `192.168.50.0/24` subnet in `/etc/chrony/chrony.conf`:
  ```conf
  refclock PHC /dev/ptp0 poll 2 dpoll -2 offset -37 refid GPS precision 1e-7 prefer
  allow 192.168.50.0/24
  local stratum 10
  ```
* **Do not enable `hwtimestamp eth0` in `chrony.conf` while `ptp4l -H` is active.** Both daemons contend for the single GEM0 MAC hardware timestamping configuration (`SIOCSHWTSTAMP`) on `eth0`; `chrony` must stay on software packet timestamps while `ptp4l -H` owns hardware timestamping.

### Client Auto-Sync with Automatic Upstream NTP Fallback

#### Hardware-PTP Linux Clients (e.g., `p2pcm` on `eno1`)
Hardware-PTP clients lock their local NIC PHC to BeagleV's Layer-2 Grandmaster for sub-microsecond synchronization and inject that PHC into `chrony` via `SHM 0`, preserving seamless automatic fallback to BeagleV Stratum 1 NTP (`192.168.50.5`) and upstream NTP pools if PTP is interrupted:

1. **Disable Energy-Efficient Ethernet (EEE)** on the client NIC (e.g., `sudo ethtool --set-eee eno1 eee off`) so link sleep transitions do not inject asymmetric PTP path delay.
2. **`ptp4l-slave.service`:** Runs Layer-2 hardware-timestamped slave mode on `eno1`:
   ```bash
   ptp4l -i eno1 -H -2 -s --clock_servo=linreg --delay_filter=moving_median --delay_filter_length=10
   ```
3. **`phc2sys-shm.service`:** Bridges the synchronized NIC PHC (`/dev/ptp0`) into `chrony` `SHM 0` (waits for `ptp4l` lock via `-w` without slewing the system clock directly):
   ```bash
   phc2sys -s /dev/ptp0 -E ntpshm -M 0 -w
   ```
4. **`chrony` configuration:** Prefer `SHM 0` (PTP) with BeagleV Stratum 1 NTP (`192.168.50.5`) and upstream pools retained for automatic fallback:
   ```conf
   refclock SHM 0 refid PTP precision 1e-7 prefer
   server 192.168.50.5 iburst minpoll 3 maxpoll 4
   ```
5. **Ubuntu AppArmor Note (`usr.sbin.ptp4l` & `usr.sbin.phc2sys`):** On Ubuntu clients, the default `/etc/apparmor.d/usr.sbin.ptp4l` and `/etc/apparmor.d/usr.sbin.phc2sys` profiles block Unix Domain Socket (`UDS`) communication—leaving `pmc -u` queries timing out and `phc2sys` blocked from sending UDS requests to `/run/ptp4l` (so `phc2sys-shm.service` stays stuck on `Waiting for ptp4l...`). Disable **both** profiles before starting `ptp4l-slave.service` and `phc2sys-shm.service`:
   ```bash
   sudo apparmor_parser -R /etc/apparmor.d/usr.sbin.ptp4l /etc/apparmor.d/usr.sbin.phc2sys
   sudo ln -sf /etc/apparmor.d/usr.sbin.ptp4l /etc/apparmor.d/disable/
   sudo ln -sf /etc/apparmor.d/usr.sbin.phc2sys /etc/apparmor.d/disable/
   ```

#### Standard LAN NTP Clients (e.g., `mba2011`, `p2p`)
Non-PTP LAN hosts synchronize directly to BeagleV's Stratum 1 NTP server with automatic fallback to their configured upstream NTP pools by adding `/etc/chrony/conf.d/beaglev-ntp.conf`:

```conf
server 192.168.50.5 iburst prefer minpoll 3 maxpoll 4
```

* **Windows / WSL2 Clients (e.g., `p2p`):** WSL2 automatically inherits the Windows host clock via Hyper-V `PHC0`, so **do not run `chrony` inside WSL2**. Instead, configure the Windows Time service (`w32time`) from an **Administrator PowerShell** to prefer BeagleV (`192.168.50.5`) with automatic fallback to `time.windows.com`:
  ```powershell
  w32tm /config /manualpeerlist:"192.168.50.5,0x9 time.windows.com,0xa" /syncfromflags:manual /reliable:YES /update
  Restart-Service w32time
  w32tm /resync /rediscover
  w32tm /query /status
  ```

### Verification Commands

```bash
# On BeagleV: verify spc.ko HW-SYNC ±1 ns PPS-to-TSU lock
dmesg | grep PPS-TSU

# On BeagleV or any LAN client: inspect active time sources and offset/stratum
chronyc sources
chronyc tracking

# On BeagleV (GM) or PTP slave clients: verify IEEE 1588v2 datasets (clockClass 6, offset, GM identity)
sudo pmc -u -b 0 'GET CURRENT_DATA_SET' 'GET TIME_PROPERTIES_DATA_SET' 'GET PARENT_DATA_SET'
```
