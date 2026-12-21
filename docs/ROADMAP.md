# L1IFCape Implementation Roadmap

Living roadmap for transitioning `~/bvf/rx` into an agentic-friendly, DO-178B Level B verifiable architecture supporting tiered binary logging, a headless navigation daemon (`l1ifnavd`) + remote `rxsh` / `rxsh-gui` clients, WAAS Class Beta-1/2/3 differential & precision-approach integrity, an isolated RTK sidecar, and future multi-board extensions.

---

## Phase 1: Agentic-Friendly Repo, Module Splits & Host Test Harness [COMPLETE]
- `AGENTS.md` (with `CLAUDE.md -> AGENTS.md` symlink), `docs/ROADMAP.md`, `docs/PROTOCOL.md`, and unified `inc/version.h`.
- All active C++ navigation and UI modules refactored to the `< 300`-line cap and strict `.hpp`/`.cpp` split (`l1if_hal_*`, `Channel{Manager,Sync,Ui,Obs}`, `Search{Manager,Scanner,Eviction,Handoff}`, `NavDecoder`/`NavAlmanac`, `NavEngine`/`NavEngineC2`/`NavPvtLoop`, `ObsPreprocessor`/`ObsWaasWeighting`, `WaasDecoder`/`WaasCorrections`, `NcursesDisplay`/`NcursesSkyMap`, `RxshLink`, `Gui{Style,State,MonitorTab,MaintTabs}`).
- Six passing native host unit test suites (`make test`, per-host `build/host_test_$(HOST_TAG)`): `test_clock_math`, `test_waas_decoder`, `test_waas_corrections`, `test_l1if_proto`, `test_ephemeris_math`, `test_obs_preprocessor`.

---

## Phase 2: Tiered Binary & Text Logging + Unified Wire Protocol [COMPLETE]
- Pure-C11/C++17 `inc/l1if_proto.h` (`RFE_Header_t` 35 B + packed little-endian payloads + `CRC-32Q`) and full field-by-field `docs/PROTOCOL.md`.
- Buffered `BinaryLogger` writing `/tmp/l1if/nav_*.bin` (off by default on target; opt-in via `--bin-log`, `L1IF_BIN_LOG=1`, or C2 `BINLOG ON`) alongside `--no-debug-log` / `L1IF_DEBUG_LOG=0` / `DBGLOG ON|OFF`.
- Continuous unwrapped L1 carrier phase (ADR), cycle-slip/half-cycle, and `USED_IN_PVT` (`1U << 4`) flags in `0x14 SYNC_OBS`, plus event-driven `0x16 RAW_NAV_FRAME` (30 B GPS subframes / 32 B WAAS frames).
- Operational logging trimmed: `l1iftrkd` healthy 5 s heartbeats disabled by default (>95% volume reduction) and `systemd/l1ifnavd.service` defaults to `--no-debug-log` (remote/on-demand `.bin` as primary source of truth).

---

## Phase 3: Headless Navigation, TCP/UDP C2, WAAS Beta-1 & Cross-Platform Clients [COMPLETE]
- **Headless Daemons (`l1iftrkd.service` + `l1ifnavd.service`):** Running continuously on BeagleV-Fire (`systemd`, `User=beagle`, `Group=l1if`, verified over 15.9 hr baseline soak with 0 dropouts > 1.0 s).
- **Oscillator Discipline & Restart Hardening:** SiT5155 I2C DCTCXO frequency + damped outer phase loop (`src/l1if_hal_spc.c`, ~0.135 ppb residual drift), 4-SV PDOP hysteresis (`6.5` seed / `8.0` running), and 20 s `OPEN_SKY_SCAN` startup fallback in `ALMANAC_TARGETED` mode.
- **Protocol Extensions:** Unconditional 1 Hz `0x13 SENSOR_STATUS` (with `waas_mode`, `waas_applied`, and GitCI provenance), on-demand `0x17 SKY_MAP` (`0x23 REQ_QUERY` / `SKYMAP`), and framed `0x18 DEBUG_MSG` event text.
- **TCP/UDP C2 & Shared Client Link (`RxshLink`):** Non-blocking TCP `16367` C2 server with explicit `OK`/`ERR` replies and optional `STREAM ON|OFF` CRC-32Q binary push alongside UDP `16367`–`16370`; shared `RxshLink` transport and revision-keyed `.bin` recorder powering both thin clients.
- **WAAS Class Beta-1 (`WaasCorrections` + `ObsWaasWeighting`):** Runtime-selectable `OFF` (8 GPS / 0 WAAS), `BETA0` (7 GPS / 1 WAAS), and `BETA1` (6 GPS / 2 WAAS) modes via C2 (`WAAS OFF|BETA0|BETA1`); decodes MT 0, MT 1, MT 2–5, MT 7, MT 24, MT 25 fast + long-term differential corrections with UDRE variance weighting, **verified over an 8-hour continuous soak**.
- **Cross-Platform `rxsh-gui` & Off-Board Tooling:** Native desktop GUI (`make rxsh-gui`, Dear ImGui + SDL2/SDLRenderer2) and `ncurses` TUI (`make rxsh-host`) with per-host NAS outputs (`bin/$(HOST_TAG)/`), plus `tools/l1if_proto.py`, `tools/l1if_monitor.py`, `audit_soak.py`, and multi-file stitching `plot_pvt_error.py`.

---

## Phase 3.5 (`v0.5.2-waas-geo`): WAAS Class Beta-2/3, DO-229E GEO Ranging & Verification Harness [COMPLETE]
- **WAAS Class Beta-2 Vertical Integrity (LNAV/VNAV: HAL = 556 m, VAL = 50 m):** Decoded DO-229E **MT 10** (degradation parameters), **MT 18/26** (ionospheric grid point masks + 4-point bilinear IPP vertical-to-slant delay/GIVEI interpolation replacing Klobuchar in BETA2/BETA3), **MT 27** (SBAS service region polygons/priorities), and **MT 28** (ECEF clock-ephemeris covariance matrix with LOS $\delta\text{UDRE}$ projection) in `WaasDecoder` / `WaasCorrections` / `WaasIntegrity` / `WaasProtection`; enforced DO-229E Table A-21 PA/VNAV timeouts and full observation variance $\sigma_i^2 = \sigma_{\text{flt}}^2 + \sigma_{\text{UIRE}}^2 + \sigma_{\text{air}}^2 + \sigma_{\text{tropo}}^2$ in `ObsWaasWeighting`; populated `hpl_m` / `vpl_m` and `L1IF_PVT_VALID_HPL_SBAS` / `L1IF_PVT_VALID_VPL_SBAS` in `0x12 NAV_PVT_BIN` (`test_waas_beta2`).
- **WAAS Class Beta-3 Precision Approach (LPV / LPV-200: HAL = 40 m, VAL = 35 m):** Implemented `WaasMode::BETA3` (6 GPS / 2 WAAS channel allocation with WAAS channel preemption), LPV / LPV-200 alert-limit gating within the 6.2 s Time-to-Alert, clean DO-229E `phase_of_flight` fail-down (`4`=LPV -> `3`=LNAV/VNAV -> `2`=LNAV -> `0`=En-Route) without dropping the 3D fix, and `WAAS BETA2|BETA3` across C2, `rxsh`, and `rxsh-gui` (`test_waas_beta3`).
- **`v0.5.2-waas-geo` GEO Ranging, FDE & Tracking Hardening:** Added DO-229E BETA2/BETA3 SBAS GEO ranging (`evaluate_sbas_beta2`), tightened WSSE FDE, fixed the `trkchan` carrier-to-code Doppler aiding sign, and **verified `POF=4` (LPV-200) over on-target soak**.
- **DO-178B Verification Harness:** Expanded to **13/13 host & RISC-V unit tests** (`make test`, `make test-riscv` -> `bin/riscv64_test/`, including `test_waas_sbas_geo`), `make lint` (`cppcheck`), and `make coverage` (GCC `--coverage` / `-fcondition-coverage` line/branch/condition MC/DC reporting).

---

## Phase 4 (Milestones 4.1–4.4): Isolated RTK Sidecar (`l1ifrtkd`), Packaging, UI Polish & Combined WAAS+RTK Analysis [COMPLETE]
- **Milestone 4.1 — RTCMv3 Decoder (`RtcmDecoder`, `test_rtcm_decoder`):** Pure-C++17 CRC-24Q framing and decoding for RTCMv3 **MT 1005/1006** base station ARP ECEF/antenna height and **MT 1074/1077** GPS L1 C/A MSM4/MSM7 pseudorange, carrier-phase, Doppler, lock-time, and half-cycle flags, verified against live `BLDR` caster captures.
- **Milestone 4.2 — L1 Double-Difference EKF & Integer Ambiguity Resolution (`RtkLambda`, `RtkSolver`, `RtkSolverEkf`, `test_rtk_solver`):**
  - MLAMBDA $LDL^T$ decorrelation, Z-transform, integer search, and `d2/d1` ratio test (`RtkLambda`).
  - L1 double-difference EKF with cluster-anchored 1 ms integer slip healing (even-$N$ split safe), `base_pr` satellite transmit-time and Sagnac velocity alignment, `> 150 km` rover clock-wrap ambiguity reset, and `1.0 m` DD carrier-phase innovation gating.
  - Standalone `l1ifrtkd` (RISC-V) and `l1ifrtkd-host` (host) binaries strictly isolated from `l1iftrkd`, `l1ifnavd`, 1PPS steering, and DO-229E integrity (`RtkSidecar`, `RtkNavLink`, `RtkDiag`, `RtkReplay`), supporting live UDP `16370` / TCP `16367` `STREAM ON` ingest (`--nav`), NTRIP RTCMv3 (`--conf`), `--diag` per-SV drop diagnostics, and offline `.bin` + `.rtcm3` `--replay`.
- **Milestone 4.3 — `0x19 RTK_PVT` Telemetry, Sidecar Versioning & `rxsh-gui` Usability:**
  - Added 60 B `0x19 RTK_PVT` (`l1if_rtk_pvt_t`) wire/disk packet broadcast on UDP `16368` (+ `127.0.0.1` loopback copy) and consumed by `RxshLink`, `rxsh` Page 2, and the `rxsh-gui` `RTK SIDECAR` panel.
  - Added `version_stamp.o` GitCI / GitTag versioning (`-v`/`--version`, startup banner, and `hdr.dev_tag = rtkd:<8-char-hash>`) to `l1ifrtkd` and `l1ifrtkd-host`, surfacing `RTKD GitCI` in `rxsh-gui` `FIRMWARE INFO`.
  - Made `rxsh-gui` Monitor tab telemetry values and `SYS LOG (0x18)` drawer drag-selectable and copyable (`Ctrl+C`/`Cmd+C`, right-click `Copy`, and `Copy Lat, Lon, Alt` on Position and RTK Sidecar panels).
- **Milestone 4.4 — Systemd Packaging, `RxshFormat` UI Polish, Combined WAAS + RTK `.bin` Analysis & 17-Suite Test Gate:**
  - Added isolated `systemd/l1ifrtkd.service` (`After=l1ifnavd.service network-online.target`, `WorkingDirectory=-/etc/l1if`, `journald` logging) plus `install-l1ifrtkd` and `install-rtk-service` Makefile targets.
  - Added fast cross-build push (`make push-bvf`) and compile-free BeagleV deploy (`sudo make deploy-*` / `deploy-all`) targets, plus single-caster `l1ifrtkd` NTRIP isolation with exponential reconnect backoff (`l1ifnavd` does not open NTRIP connections).
  - Added `RxshLink` `.bin` recording and broadcast+loopback deduplication for `0x19 RTK_PVT` alongside `0x12 NAV_PVT_BIN`, exact `0x19` CRC-32Q round-trip support in `tools/l1if_proto.py`, combined WAAS + RTK FLOAT/FIX ENU scatter & time-series overlay in `plot_pvt_error.py`, and `[RTK SIDECAR]` summary reporting in `audit_soak.py`.
  - Added shared `RxshFormat` (`inc/RxshFormat.hpp`, `src/RxshFormat.cpp`, `test_rxsh_format`) for aviation DDM coordinates, `us (m)` clock bias, 8-char GitCI normalization, and `Mag < A°` + right-justified `Prompt_I`/`Prompt_Q` on `rxsh-gui` Page 2; switched `rxsh`/`rxsh-host` to wide-character `-lncursesw` with `setlocale(LC_ALL, "")` for UTF-8 `°` rendering.
  - Expanded DO-178B verification harness to **17/17 passing host & RISC-V unit test suites** (`make test`, `make test-riscv`, adding `test_lpv_hysteresis`, `test_rtcm_decoder`, `test_rtk_solver`, and `test_rxsh_format`).

---

## Phase 4.5: Closed-Loop GEM0 TSU IEEE 1588v2 PTP Grandmaster & Stratum 1 NTP [COMPLETE]
- **Closed-Loop GEM0 TSU Hardware PTP Servo (`spc.ko` `e01a06a` `HW-SYNC` & `L1IFGW` `2a576b99`):** Latched the 16.368 MHz DCTCXO `sclk`-clocked GEM0 TSU (`/dev/ptp0`) on the FPGA GPS 1PPS edge (`spc.v`) via the APB `0x820` latch and closed the hardware 1588 PTP servo in `spc.ko`, locking to **+/-1 ns** (eliminating the ~50–60 us 1 Hz sawtooth).
- **IEEE 1588v2 Layer-2 Hardware PTP Grandmaster (`ptp4l-gm.service`):** Serving Layer-2 hardware-timestamped PTP on `eth0` (`ClockClass 6`, `clockAccuracy 0x21`, `currentUtcOffset 37`, `timeSource 0x20`), with **sub-microsecond slave lock verified** on hardware-PTP LAN clients (`ptp4l-slave.service` + `phc2sys-shm.service` -> `chrony` `SHM 0`).
- **Simultaneous Stratum 1 NTP Distribution (`chrony` PHC `/dev/ptp0`):** Serving Stratum 1 NTP (`refclock PHC /dev/ptp0 poll 2 dpoll -2 offset -37 refid GPS precision 1e-7 prefer`, software timestamps without `hwtimestamp eth0` contention) concurrently alongside `ptp4l -H`, with automatic upstream NTP fallback on both hardware-PTP and standard LAN NTP clients.

---

## Phase 5: Pure-C11 `l1ifnavd` Migration, DO-178B Level B Verification, Structural Coverage Closure & RTM [COMPLETE]
- **Golden Deterministic Replay Gate (`test_nav_replay`):** Added `l1ifnavd --replay <file.bin>` and `test_nav_replay` verifying bit-for-bit deterministic `.bin` replay (`48 recs, 10/10 fixes, err=3.779 m`) plus CRC-32Q and framing error rejection.
- **Full Pure-C11 `l1ifnavd` Binary (Zero-`libstdc++`, Zero-Heap):** Ported the entire `l1ifnavd` navigation stack (`src/l1ifnavd.c` + 35 pure-C11 `src/*_c.c` modules covering ephemeris math, observation preprocessing, WAAS Beta-0..3 corrections/iono/integrity/protection, WLS/RAIM/EKF/velocity solvers, GPS/WAAS decoders, channel sync/obs/UI, UIO FFT acquisition, search/handoff/eviction, constellation DB, EEPROM/NVRAM startup, binary logger, UDP/TCP C2 network interface, and replay). `bin/l1ifnavd` compiles and links strictly via `$(CC) -std=c11` with zero `libstdc++` `NEEDED` entries, zero dynamic heap calls (`malloc`/`calloc`/`realloc`/`free`), bounded static stack frames, and every authored file `<= 300` lines. Thin C++17 wrappers remain intact for unit tests, `l1ifrtkd`, and `rxsh`.
- **DO-178B Level B Verification & Structural Coverage Closure (`make dalb-check`, `make coverage`, 35 Unit Test Suites):**
  - Expanded the host and RISC-V cross-compiled unit test harness from 18 to **35 unit test suites** (`make test`, `make test-riscv` -> `bin/riscv64_test/`, including `test_rtk_tcp_stream`, `test_search_manager`, `test_pcs_cache`, `test_acq_eng`, and `test_trkchan`).
  - `make dalb-check` enforces 5 automated gates: zero-heap scan (`src/*_c.c`, `l1ifnavd.c`, `l1iftrkd.c`, `l1iftrkd_chan.c`, `trkchan.c`, `trkchan_pdi.c`, `l1if_hal_spc.c`, `l1if_hal_pps.c`), zero-`libstdc++` `readelf -d` verification (`bin/l1ifnavd`, `bin/l1iftrkd`), strict C11 `gcc -std=c11 -O2 -Wall -Wextra -Werror -fanalyzer -fstack-usage` (0 unbounded `dynamic` frames), `cppcheck --std=c11` (clean), and ASan + UBSan execution across all **35 unit test suites**.
  - `make coverage` runs all **35 unit test suites** with `--coverage -O0 -g` in `build/dalb_cov/`, generates `build/dalb_cov/coverage.html` via `gcovr`, and closes structural coverage across the 16 tested core algorithm `src/*_c.c` modules at **99.8% Statement (2230/2234)** and **93.1% Decision (2095/2250)** (15/16 modules at `100.0%` Statement coverage; removed provably dead inverted-word parity branch in `src/nav_decoder_c.c`).
- **Requirements Traceability Matrix (`docs/RTM.md`):** Added formal DO-229E / IS-GPS-200 / DO-178B Level B Requirements Traceability Matrix mapping functional and safety requirements to `src/*_c.c` and `trkchan` modules, all 35 unit test suites, assertions, DAL-B verification gates, and residual defensive-branch justifications.

---

## Phase 5.5: Dynamic Narrow Correlator Spacing & Software Coherent Variable PDI [COMPLETE]
- **Hardware/Software Tracking Split (`inc/spc.h`, `src/l1if_hal_spc.c`, `src/l1if_hal_pps.c`, `src/l1iftrkd.c`, `src/l1iftrkd_chan.c`):**
  - Kept FPGA hardware `cfg.nms = 0` (`1 ms` dumps) permanently because hardware `c_data_ready` is a 1-cycle strobe not latched across the 1 ms `MS_IRQ` harvest.
  - Added validated/clamped in-flight correlator spacing reconfiguration (`sp=8->2`, `±0.125` chip via `SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`) for both GPS and SBAS once locked (acquisition/pull-in always starts wide at `sp=8`, `nms=0`), plus `--spacing`, `--max-pdi-ms`, `--max-nms`, and `--diag` CLI/env controls.
- **Software Coherent Variable PDI & Signal-Quality Hardening (`inc/trkchan.h`, `src/trkchan.c`, `src/trkchan_pdi.c`, `tests/test_trkchan.cpp`):**
  - Implemented 64-bit software coherent I/Q accumulation (`1/2/5/10 ms` for GPS; SBAS PRNs `>= 120` clamped to `1 ms` max while retaining `sp=2` narrow spacing), bit-edge alignment, spacing-compensated EMLP DLL, seamless `ca_epochs > 1` rollover ride-through (`pdi_align_wait`) preserving `edge_locked` and `nms`, and winsorized/clamped spike-immune `C/N0` power EMAs, while publishing raw 1 ms dumps to SHM for 1 ms native `channel_sync_c` decoding.
  - Added `[TRK-CFG]` transition logging in `l1iftrkd.log`, latest-run-scoped `[5] Trk Spacing/PDI` audit parsing in `tools/soak_audit_lib.py` / `audit_soak.py`, authoritative `0x14 SYNC_OBS` `L1IF_OBS_FLAG_USED_IN_PVT` highlighting in `rxsh`, and full unit-test coverage in `test_trkchan` (**35/35** host & RISC-V suites green; live hardware soak verified zero GPS slip-drops at 10 ms software PDI).

---

## Phase 6+: Open Extension Hooks
- **3-BVF Multi-Antenna Attitude Solver:** Three BeagleV-Fire boards streaming `SYNC_OBS` (`0x14`, tagged with 24CS256 `dev_tag[16]`) to a central double-differenced carrier-phase attitude engine.
- **RS-422 Hardware Interface (COBS / CRC-32Q):** Wrap `[RFE_Header_t | Payload | CRC-32Q]` in COBS (`0x00` delimiter) over BeagleV MMUART + RS-422 level shifters.
- **Optional WAAS Class Delta-4 (Precision Approach with External Path/FAS Definition):** Optional extension beyond Class Beta-3 LPV-200 if precision-approach final-approach-segment (FAS) datablock support is required.
