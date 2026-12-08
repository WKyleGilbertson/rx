# L1IFCape Receiver Software User Manual

## 1. System Architecture & Binaries

The receiver splits deterministic 1 kHz baseband loop closure from asynchronous 5 Hz navigation and thin remote visualization across five binaries:

| Binary | Install Path | Role |
| :--- | :--- | :--- |
| **`l1iftrkd`** | `/usr/local/sbin/l1iftrkd` | Pure-C 1 kHz hard-RT tracking daemon (`SCHED_FIFO` prio 90). Services `/dev/spc` 1 ms interrupts, closes 8 FLL/PLL/DLL channels, and publishes epochs to `/dev/shm/l1if_telemetry`. |
| **`l1ifnavd`** | `/usr/local/sbin/l1ifnavd` | Headless C++17 5 Hz navigation and integrity daemon. Runs UIO FFT acquisition, GPS/WAAS subframe decoding, EKF/WLS PVT, DO-229E Beta-0..3 protection levels, 1PPS/RTC steering, TCP/UDP C2, and `.bin` logging. |
| **`rxsh` / `rxsh-host`** | `/usr/local/bin/rxsh` (`bin/<HOST_TAG>/rxsh-host`) | Stateless 3-page `ncurses` terminal dashboard and C2 controller. Connects over UDP + TCP `16367` with zero `/dev/spc` or shared-memory dependencies. |
| **`rxsh-gui`** | `bin/<HOST_TAG>/rxsh-gui` | Cross-platform Dear ImGui + SDL2 desktop telemetry monitor, skyplot, log drawer, and C2 controller. |
| **`seed_nvram`** | `/usr/local/bin/seed_nvram` | Seeds MAX31343 RTC NVRAM and 24CS256 EEPROM with initial time, position, and almanac state. |

---

## 2. Service Management (`systemd`)

`l1ifnavd.service` declares `Requires=l1iftrkd.service` and `After=l1iftrkd.service`. Restarting `l1ifnavd` preserves uninterrupted 1 kHz carrier/code lock in `l1iftrkd`.

* **Start or restart daemons:**
  ```bash
  sudo systemctl start l1iftrkd.service l1ifnavd.service
  sudo systemctl restart l1ifnavd.service
  ```
* **Stop cleanly (navigation first, then tracking):**
  ```bash
  sudo systemctl stop l1ifnavd.service l1iftrkd.service
  ```
* **Check live service status and journal output:**
  ```bash
  systemctl status l1iftrkd.service l1ifnavd.service --no-pager -l
  journalctl -u l1ifnavd.service -n 30 --no-pager
  ```
* **Deploy updated binaries on BeagleV (`~/lab/rx`):**
  ```bash
  sudo make install-l1ifnavd install-rxsh   # Cycles l1ifnavd only; keeps l1iftrkd warm
  sudo make install-service                # Installs/reloads unit files and restarts both services
  ```

---

## 3. Daemon CLI Flags & Environment Variables

### `l1ifnavd` Command-Line Options

| Flag | Effect |
| :--- | :--- |
| *(none)* | Enables both continuous `.bin` session logging and `nav_debug.log` in `$L1IF_LOG_DIR`. |
| `--no-debug-log` | Suppresses `nav_debug.log` and redirects `stdout`/`stderr` to `/dev/null` (default in `systemd/l1ifnavd.service`). |
| `--debug-log` | Forces `nav_debug.log` creation even if `L1IF_DEBUG_LOG=0` is set. |
| `--no-bin-log` | Disables automatic `.bin` file creation at startup (can still be enabled later via `BINLOG ON`). |

### Environment Variables

| Variable | Default | Applies To | Description |
| :--- | :--- | :--- | :--- |
| **`L1IF_LOG_DIR`** | `/tmp/l1if` | `l1iftrkd`, `l1ifnavd` | Directory for `.bin`, `.log`, and on-demand `debug_prn*.csv` dumps. |
| **`L1IF_BIN_LOG`** | `1` | `l1ifnavd` | Set to `0` to disable startup `.bin` logging. |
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
| **`1`** | Page 1: Main Dashboard | Time, ENU velocity, WGS-84 position, 8-channel table, stack GitCI revisions, rolling event log. |
| **`2`** | Page 2: Integrity & Metrics | DO-229E `HPL` / `VPL`, `phase_of_flight`, WAAS mode/correction status, clock & DOP metrics. |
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

### `rxsh-gui` Toolbar Controls

* **Row 1 (Connection & Display):** `Host` text box, `Connect` button, `Theme` (`Classic` Trimble / `Dark`), and `Scale` (`1.00x`–`1.50x`).
* **Row 2 (Receiver Control):** `WAAS: <MODE>`, `Record .bin` (local host capture), `RAW 1kHz`, `Scan`, `Search: <N>ms`, `Purge 1`, `Purge 2`, `Purge 3`.
* **Tabs & Drawer:** `Monitor` (3-column Time/Vel/Pos, Mode/Integrity/LEDs/Firmware, SV list), `Channels` (correlator & parity telemetry), `Skyplot` (polar Az/El plot), and collapsible `SYS LOG (0x18)` event drawer.

---

## 6. Network Ports & C2 Command Reference

### UDP / TCP Port Map

| Port | Protocol | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| **`16367`** | **TCP & UDP** | Client <-> `l1ifnavd` | Command & Control (`C2_CMD` text/binary + `0x23` queries; TCP `STREAM ON` pushes binary telemetry). |
| **`16368`** | **UDP** | `l1ifnavd` -> Clients | **Navigation Interface (NI):** `0x11 PVT_JSON`, `0x12 NAV_PVT_BIN` (5 Hz), `0x13 SENSOR_STATUS` (1 Hz). |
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
* **`l1iftrkd.log`**: Layer 1 startup banner, channel `ASSIGN`/`Disable` events, and watchdog alerts.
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

### Offline Audit & Plotting Scripts (`~/bvf/rx`)

```bash
./audit_soak.py /tmp/l1if/nav_<git>_<timestamp>.bin           # Full soak health, continuity & accuracy report
python3 tools/plot_pvt_error.py /tmp/l1if/nav_<git>_<ts>.bin # 4-panel ENU/altitude/constellation plot
```

---

## 9. Multi-Architecture Build & Verification Targets (`Makefile`)

The repository lives on a shared NAS (`~/bvf/rx` on `p2p`, `~/lab/rx` on `BeagleV`) and isolates host objects/binaries by `HOST_TAG := $(shell uname -s)_$(shell uname -m)`:

* **`make -j16`**: Cross-compiles RISC-V target binaries into `bin/` (`l1iftrkd`, `l1ifnavd`, `rxsh`, `seed_nvram`).
* **`make rxsh-host`**: Builds native host TUI client into `bin/$(HOST_TAG)/rxsh-host`.
* **`make rxsh-gui`**: Builds native Dear ImGui + SDL2 client into `bin/$(HOST_TAG)/rxsh-gui`.
* **`make test`**: Runs all 12 native host unit test suites under `-std=c++17 -Wall -Wextra -Werror`.
* **`make test-riscv`**: Cross-compiles all 12 unit test suites into `bin/riscv64_test/` for on-target BeagleV execution.
* **`make coverage`**: Builds host tests with `--coverage` and prints per-file line/branch coverage for `src/`.
* **`make lint`**: Runs `cppcheck` static analysis across `src/` and `inc/`.
