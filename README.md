# L1IF Receiver (`rx`) — GPS L1 C/A & WAAS/SBAS Software Stack

Real-time GPS/SBAS baseband tracking and navigation software for the **L1IFCape** and **BeagleV-Fire** PolarFire SoC platform.

### Architecture
The stack separates deterministic 1 kHz baseband tracking, headless 5 Hz navigation/logging, and thin terminal/GUI/network clients across four layers backed by a shared pure-C Hardware Abstraction Layer (`libl1if_hal.a`):
* **`l1iftrkd` (Layer 1 — Pure C11 Hard-RT Daemon, `systemd`):** Runs at `SCHED_FIFO` priority 90, closing 8 parallel carrier/code tracking loops (PLL/FLL/DLL) on every 1 ms FPGA interrupt (`MS_IRQ`) via `/dev/spc` with dynamic narrow correlator spacing (`sp=8->2`, `±0.125` chip via `SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`) and 64-bit software coherent variable PDI (`1/2/5/10 ms` GPS with bit-edge alignment and seamless `ca_epochs > 1` rollover ride-through; `1 ms` max SBAS; hardware kept permanently at `nms = 0`), publishing raw 1 ms `I/Q` correlator epochs over a lockless SPSC shared-memory ring buffer (`/dev/shm/l1if_telemetry`).
* **`l1ifnavd` (Layers 2–3 — Pure-C11 Headless Navigation Daemon, zero-`libstdc++`, zero-heap, `systemd`):**
  * **Acquisition (`acq_eng_c` / `nav_acq_hw_c` / `search_manager_c` / `nav_search*_c`):** Hardware-accelerated UIO 16K FFT parallel code-phase search, Almanac-targeted single-bin channel mining, and automatic 20 s open-sky fallback when channels are idle.
  * **Navigation & WAAS Class Beta-1/2/3 (`nav_decoder_c` / `waas_decoder_c` / `waas_corrections_c` / `waas_integrity_c` / `waas_protection_c` / `waas_iono_c` / `waas_store_c` / `obs_preprocessor_c` / `nav_obs_*_c`):** IS-GPS-200 subframe decoding with DO-229E dual-copy ephemeris cross-verification, SBAS/WAAS 500-sps Viterbi + CRC-24Q decoding (MT 0/1/2–5/7/9/10/18/24/25/26/27/28 fast, long-term, degradation, MT 18/26 IPP bilinear slant ionospheric grid, MT 27 service regions, MT 28 covariance, and DO-229E GEO ranging with UDRE/GIVEI variance weighting), HPL/VPL gating for Class Beta-2 LNAV/VNAV (`HAL = 556 m`, `VAL = 50 m`) and Class Beta-3 LPV / LPV-200 (`HAL = 40 m`, `VAL = 35 m`) with automatic phase-of-flight fail-down, runtime-selectable `WAAS OFF|BETA0|BETA1|BETA2|BETA3` modes (POF=4 soak verified), 100 s Hatch smoothing, unwrapped L1 carrier phase (ADR), and pre-fit step detection.
  * **PVT & Time Discipline (`nav_pvt_solve_c` / `pvt_solver_c` / `nav_ekf_c` / `velocity_solver_c` / `l1if_hal_spc`):** 8-state Extended Kalman Filter + Weighted Least Squares solver with Klobuchar/Saastamoinen atmospheric models, RAIM FDE, SiT5155 I2C DCTCXO frequency + phase discipline, `adjtimex()` kernel clock slewing, and hardware 1PPS alignment.
  * **Persistence, Protocol & Logging (`eeprom_storage_c` / `constellation_c` / `network_interface_c` / `nav_engine_c2_c` / `nav_replay_c` / `binary_logger_c`):** Hot/warm-start persistence (MAX31343 RTC SRAM & 24CS256 EEPROM), deterministic offline `.bin` replay (`--replay <file.bin>`), and unified `CRC-32Q` binary wire & on-demand `.bin` disk logging (`inc/l1if_proto.h`, UDP `16368`–`16370`, TCP/UDP `16367` C2 with `OK`/`ERR` replies and optional TCP `STREAM ON` binary push). Does not connect to NTRIP casters (`l1ifrtkd` is the sole NTRIP client).
* **`l1ifrtkd` / `l1ifrtkd-host` (Phase 4 Isolated RTK Sidecar — C++17, `systemd/l1ifrtkd.service` On-Board or Off-Board):** Standalone RTCMv3 NTRIP L1 double-difference RTK engine (`RtcmDecoder`, `RtkLambda`, `RtkSolver`/`RtkSolverEkf`) completely decoupled from `l1iftrkd`, `l1ifnavd`, 1PPS steering, and DO-229E integrity (`After=l1ifnavd.service network-online.target`, no `Requires=`, `WorkingDirectory=-/etc/l1if`, `journald` logging; sole NTRIP client with exponential reconnect backoff). Consumes `0x14 SYNC_OBS` + `0x16 RAW_NAV_FRAME` over UDP `16370` or TCP `16367` (`STREAM ON`), pairs with RTCMv3 MT 1005/1006 + MT 1074/1077 corrections, supports offline `.bin` + `.rtcm3` replay (`--replay`), `--diag` diagnostics, and `-v`/`--version` GitCI/GitTag reporting, and broadcasts 1 Hz `0x19 RTK_PVT` on UDP `16368` (`hdr.dev_tag = rtkd:<8-char-hash>`).
* **Simultaneous IEEE 1588v2 Hardware PTP Grandmaster & Stratum 1 NTP Server (`2a576b99` Gateware + `spc.ko` HW-SYNC):** Disciplines the 16.368 MHz DCTCXO-clocked GEM0 TSU (`/dev/ptp0`) to ±1 ns from GPS 1PPS, simultaneously serving **IEEE 1588v2 Layer-2 Hardware PTP (`ClockClass 6`, sub-microsecond LAN sync via `ptp4l-gm.service`)** and **Stratum 1 NTP (`chrony` reading PHC `/dev/ptp0`)** with automatic upstream NTP fallback on clients — see [`docs/USER_MANUAL.md` Section 10](docs/USER_MANUAL.md#10-network-time-distribution-ieee-1588v2-ptp--stratum-1-ntp).
* **`rxsh`, `rxsh-gui` & Off-Board Tools (Layer 4 — Stateless Clients via `RxshLink` & `RxshFormat`):** Shared UDP/TCP C2 + revision-keyed `.bin` recorder (capturing both `0x12 NAV_PVT_BIN` and deduplicated `0x19 RTK_PVT` into the same `.bin` file) powering both the 3-page wide-character `ncursesw` dashboard (`rxsh` / `rxsh-host`, with aviation DDM coords & Page 2 RTK telemetry) and the cross-platform Dear ImGui + SDL2 desktop GUI (`rxsh-gui`, with aviation DDM coords, `us (m)` clock bias, 8-char GitCI hashes, `RTK SIDECAR` panel, right-justified `Prompt_I`/`Prompt_Q` + `Mag < A°`, and selectable/copyable telemetry & `SYS LOG (0x18)`), plus Python monitor/analysis scripts (`tools/l1if_proto.py`, `tools/l1if_monitor.py`, `audit_soak.py` with `[RTK SIDECAR]`, and `plot_pvt_error.py` with WAAS + RTK FLOAT/FIX ENU overlay) that attach or detach without disturbing tracking, fixes, or 1PPS steering.

### Build, Test & Run
Requires `L1IFGW` FPGA gateware and the `spc.ko` kernel driver (`/dev/spc`) loaded on BeagleV-Fire (cross-compiles automatically from `x86_64` when `riscv64-linux-gnu-` and `SYSROOT` are present). Host client targets isolate outputs per platform under `bin/<OS>_<ARCH>/` (e.g., `bin/Linux_x86_64/`, `bin/Darwin_arm64/`).

```bash
# Host unit tests (35 suites, zero /dev/* deps) & RISC-V cross-compile (pure-C11 bin/l1ifnavd + bin/l1ifrtkd)
make test
make -j16

# Cross-compiled RISC-V unit tests (35 binaries -> bin/riscv64_test/), DO-178B Level B gates & coverage
make test-riscv
make dalb-check                  # Zero-heap, zero-libstdc++, -fanalyzer/-fstack-usage, cppcheck, ASan+UBSan (35 suites)
make coverage                    # 99.8% Statement (2230/2234) / 93.1% Decision (2095/2250) on 16 core src/*_c.c + coverage.html
make lint

# Isolated RTK sidecar (on-target bin/l1ifrtkd & native host bin/<OS>_<ARCH>/l1ifrtkd-host)
make l1ifrtkd
make l1ifrtkd-host
./bin/$(uname -s)_$(uname -m)/l1ifrtkd-host --nav beaglev.local --conf ntrip.conf [--diag]

# Native host TUI (-lncursesw) -> bin/<OS>_<ARCH>/rxsh-host (records 0x12 + deduplicated 0x19 into .bin)
make rxsh-host
./bin/$(uname -s)_$(uname -m)/rxsh-host beaglev.local [--record logs]

# Cross-platform desktop GUI -> bin/<OS>_<ARCH>/rxsh-gui
# Requires SDL2: sudo apt install libsdl2-dev (Linux) or brew install sdl2 (macOS)
make rxsh-gui
./bin/$(uname -s)_$(uname -m)/rxsh-gui beaglev.local

# Combined WAAS + RTK offline audit and plotting from recorded .bin logs
./audit_soak.py logs/nav_<git>_<timestamp>.bin
python3 plot_pvt_error.py logs/nav_<git>_<timestamp>.bin

# Fast cross-build & deploy workflow (recommended):
# 1) On x86_64 host (p2p): cross-compile all 5 RISC-V binaries and rsync to BeagleV
make push-bvf                    # Override target via BVF_USER / BVF_HOST / BVF_DIR

# 2) On BeagleV-Fire (~/lab/rx): compile-free binary install & service restart
sudo make deploy-all             # Or deploy-<l1iftrkd|l1ifnavd|l1ifrtkd|rxsh|seed_nvram>
systemctl status l1iftrkd.service l1ifnavd.service l1ifrtkd.service

# Native build & systemd unit install fallback on BeagleV-Fire
sudo make install-service install-rxsh install-seed_nvram
sudo make install-rtk-service   # Optional isolated RTK sidecar (systemd/l1ifrtkd.service + /etc/l1if/ntrip.conf)

# Local TUI on BeagleV-Fire (zero impact on running daemons)
rxsh
```

Runtime WAAS mode selection is available live from `rxsh`, `rxsh-gui`, or TCP `16367` (`WAAS OFF`, `WAAS BETA0`, `WAAS BETA1`, `WAAS BETA2`, `WAAS BETA3`, `WAAS STATUS`). Local on-board `.bin` logging in `l1ifnavd` is off by default and can be toggled with `--bin-log` or C2 `BINLOG ON|OFF` (or recorded remotely from `rxsh` / `rxsh-gui`).

### Documentation
* **User Manual:** [`docs/USER_MANUAL.md`](docs/USER_MANUAL.md)
* **Binary Wire & `.bin` Disk Log ICD:** [`docs/PROTOCOL.md`](docs/PROTOCOL.md) (`inc/l1if_proto.h`, `tools/l1if_proto.py`)
* **Requirements Traceability Matrix (DO-229E / IS-GPS-200 / DO-178B Level B):** [`docs/RTM.md`](docs/RTM.md)
* **Implementation Roadmap:** [`docs/ROADMAP.md`](docs/ROADMAP.md)
* **Agent & Contributor Contract:** [`AGENTS.md`](AGENTS.md)

```
===========================================================================
                      rx — Software Layer & File Map
===========================================================================

 [Layer 4: Thin Clients & Analysis Tools — rxsh / rxsh-gui (C++17) & Python]
   src/RxshLink.cpp              Shared UDP/TCP 16367 C2, deduped 0x19 RTK & .bin recorder
   src/RxshFormat.cpp            Aviation DDM coords, us (m) clk bias, 8-char GitCI & Mag < A°
   ├── src/rxsh.cpp              Stateless UDP/TCP/mDNS wide-char ncursesw TUI
   │    ├── NcursesDisplay       Pages 1–2 (Channels, PVT, Integrity, DDM & RTK)
   │    └── NcursesSkyMap        Page 3 (On-demand 0x17 Sky Map)
   ├── src/rxsh_gui.cpp          Cross-platform Dear ImGui + SDL2 GUI
   │    └── Gui{Style,State,MonitorTab,MaintTabs} (+ third_party/imgui/)
   └── tools/l1if_proto.py       CRC-32Q 0x10..0x19 parser, l1if_monitor.py, soak_audit_lib.py, audit_soak.py, plot_pvt_error.py
                               ▲
                               │ UDP 16368 (Nav + 0x19 RTK), 16369 (1kHz), 16370 (Obs/UI)
                               ▼ TCP/UDP 16367 (C2 / STREAM) | logs/*.bin (0x12 + 0x19)
 [Phase 4 Isolated Sidecar: L1 Double-Difference RTK — l1ifrtkd / l1ifrtkd-host]
   src/l1ifrtkd.cpp              Standalone RTK sidecar (systemd/l1ifrtkd.service; --nav, --conf, --replay, --diag)
   ├── RtcmDecoder.hpp/.cpp      RTCMv3 MT 1005/1006 ARP & MT 1074/1077 GPS L1 MSM4/MSM7
   ├── RtkLambda.hpp/.cpp        MLAMBDA LDL^T + Z-transform integer search & ratio test
   ├── RtkSolver / RtkSolverEkf  L1 DD EKF, 1 ms slip heal, clock-wrap reset & innovation gate
   └── RtkSidecar / RtkNavLink / RtkDiag / RtkReplay   NTRIP, TCP/UDP ingest & 0x19 TX
                               ▲
                               │ 0x14 SYNC_OBS + 0x16 RAW_NAV_FRAME (UDP 16370 or TCP 16367 STREAM ON)
                               ▼ (Strictly isolated from DO-229E PvtSolver & 1PPS steering)
 [Layer 3: Headless Navigation, PVT & Networking — l1ifnavd (Pure C11, 5 Hz)]
   src/l1ifnavd.c                Pure-C11 systemd daemon (--no-debug-log, --replay)
   ├── nav_engine_c / nav_engine_c2_c / nav_startup_c   50 Hz executive, C2 & COLD..HOT boot
   ├── nav_pvt_loop_c / nav_replay_c                    5 Hz PVT, 1PPS/RTC/SiT5155 & .bin replay
   ├── nav_pvt_solve_c / pvt_solver_c                   WLS + 4-sigma RAIM FDE + EKF orchestrator
   │    ├── nav_obs_prep_c / obs_preprocessor_c         Coarse median, WAAS 1-ms snap & Hatch filter
   │    ├── nav_obs_waas_c / waas_store_c               WAAS OFF..BETA3 selection, UDRE/GIVEI & GEO weights
   │    ├── ephemeris_math_c                            Keplerian orbits, Klobuchar, Saastamoinen
   │    ├── velocity_solver_c                           3D Doppler WLS & ENU velocity
   │    └── nav_ekf_c / nav_lpv_hysteresis_c            8-state EKF & LPV hysteresis
   ├── network_interface_c       UDP broadcasters & non-blocking TCP/UDP 16367 C2
   └── binary_logger_c           Zero-heap buffered CRC-32Q .bin session recorder
                               ▲
                               │ Observations & Decoded Ephemeris
 [Layer 2: Acquisition, Channels & Persistence — l1ifnavd (Pure C11, zero-heap)]
   ├── nav_search_c / nav_search_handoff_c / search_manager_c
   │    └── nav_acq_hw_c / acq_eng_c                    16K Hardware FFT parallel code-phase search
   ├── nav_channel_c / nav_channel_ui_c / channel_sync_c / channel_obs_c
   │    ├── nav_decoder_c / nav_almanac_c               IS-GPS-200 SF 1–5 + DO-229E verify
   │    ├── waas_decoder_c                              500-sps Viterbi, CRC-24Q, MT 9 + 0x16 frames
   │    ├── waas_corrections_c                          DO-229E MT 0/1/2–5/7/24/25 fast & LTC store
   │    └── waas_integrity_c / waas_protection_c / waas_iono_c   MT 10/18/26/27/28, GEO ranging & HPL/VPL
   ├── constellation_c           Thread-safe fixed-array GPS/WAAS ephemeris & almanac DB
   └── eeprom_storage_c          Zero-heap 24CS256 EEPROM async writer + MAX31343 NVRAM HAL
                               ▲
                               │ /dev/shm/l1if_telemetry (Lockless SPSC)
 [Layer 1: Hard-RT 1 kHz Tracking Daemon — l1iftrkd (Pure C11, SCHED_FIFO)]
   ├── src/l1iftrkd.c            1 ms /dev/spc read loop, CLI/env config & SHM producer
   ├── inc/l1iftrkd_chan.h / .c  Channel cmd dispatch, spacing-only HW reconfig, watchdog & [TRK-CFG] log
   └── inc/trkchan.h / .c / trkchan_pdi.c   FLL/Costas PLL/DLL, sp=8->2 narrow corr, 1/2/5/10ms SW PDI (1ms SBAS), spike-immune C/N0, PLI
                               ▲
                               │ Pure-C Hardware & IPC Contract
 [Layer 0: Shared Pure-C HAL & Protocol Library (libl1if_hal.a)]
   ├── inc/l1if_hal.h            Unified HAL API (l1if_hal_spc/pps/i2c/fft/net.c)
   ├── inc/l1if_proto.h          Packed wire/disk structs & CRC-32Q (0x10..0x23)
   ├── inc/tracking_ipc.h        OS-agnostic C11/C++17 SPSC telemetry/cmd SHM
   ├── inc/spc.h                 Kernel UAPI structs, IOCTLs & APB offsets
   ├── inc/g2init.h / .c         GPS (1–32) & WAAS (120–158) Gold code seeds
   └── inc/l1ifutil.h / .c       MAX2769 LUT unpackers & timebase utilities
```

### Related Repositories
* **Master Directory:** [git.navstargps.us](https://git.navstargps.us)
* **Hardware Cape (`L1IFCape`):** [Docs](https://git.navstargps.us/L1IFCape) | [GitHub](https://github.com/WKyleGilbertson/L1IFCape)
* **FPGA Gateware (`L1IFGW`):** [OpenBeagle](https://openbeagle.org/KG/L1IFGW)
* **SPC Kernel Driver (`spc`):** [Docs](https://git.navstargps.us/spc) | [GitHub](https://github.com/WKyleGilbertson/spc)

### Licensing
This software is licensed under **GPLv3** for open-source, academic, and personal use. Commercial licensing is available for closed-source or proprietary product integration without reciprocal open-source obligations—contact `contact@navstargps.us`.
