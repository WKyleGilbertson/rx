# L1IFCape Receiver (`rx`) — Source Map

Repository root: `~/bvf/rx` (host `p2p`; deploy target `beagle@BeagleV:~/lab/rx`).
All authored `.c`, `.cpp`, `.h`, `.hpp`, and documentation files observe the 300-line cap (excluding vendored `third_party/imgui/`). Per-host build isolation uses `HOST_TAG := $(uname -s)_$(uname -m)` (`bin/$(HOST_TAG)/`, `build/host_*_$(HOST_TAG)`).

---

## 1. Layer 0 — HAL, IPC, Wire ICD & Utilities (Pure C11)

`libl1if_hal.a` is the sole owner of `/dev/spc`, `/dev/uio0`, `/dev/uio_snap`, MAX31343 RTC/NVRAM, 24CS256 EEPROM, SiT5155 I2C DCTCXO steering, and low-level UDP/TCP helpers.

| File(s) | Role |
| :--- | :--- |
| `inc/spc.h`, `inc/l1if_hal.h`, `inc/NvramStorage.h` | FPGA correlator IOCTL definitions, hardware/timing HAL API, and hot-start NVRAM layout. |
| `inc/tracking_ipc.h` | 100% OS-agnostic `/dev/shm/l1if_telemetry` ring-buffer IPC contract (no POSIX headers). |
| `inc/l1if_proto.h`, `inc/version.h` | Unified binary wire & `.bin` disk log ICD (`RFE_Header_t`, CRC-32Q, ports `16367`–`16371`). |
| `inc/g2init.h`, `src/g2init.c` | GPS L1 C/A & SBAS G2 PRN phase-tap initialization tables. |
| `inc/l1ifutil.h`, `src/l1ifutil.c` | Monotonic clocks, week-crossover wrap, and common C11 helpers. |
| `src/l1if_hal_spc.c`, `src/l1if_hal_pps.c` | Zero-heap `/dev/spc` driver bridge, 1PPS jam-sync, and SiT5155 DCTCXO discipline. |
| `src/l1if_hal_i2c.c`, `src/l1if_hal_fft.c`, `src/l1if_hal_net.c` | I2C RTC/EEPROM access, FFT acquisition engine HAL, and socket primitives. |
| `src/seed_nvram.cpp` | Standalone CLI utility to seed MAX31343 NVRAM hot-start position/time. |

---

## 2. Layer 1 — Hard-RT 1 kHz Tracking (`l1iftrkd`, Pure C11)

Frozen during navigation/UI work (`SCHED_FIFO` priority 90, `systemd/l1iftrkd.service`, zero dynamic heap, zero blocking I/O in the 1 ms loop).

| File(s) | Role |
| :--- | :--- |
| `src/l1iftrkd.c`, `start-trkd.sh` | 1 kHz `MS_IRQ` harvest loop, SHM producer, `trkd_git_ci` publisher, and startup wrapper. |
| `inc/l1iftrkd_chan.h`, `src/l1iftrkd_chan.c` | Per-channel hardware command intake (`SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`) and SHM snapshot staging. |
| `inc/trkchan.h`, `src/trkchan.c`, `src/trkchan_pdi.c` | Authoritative `pli`, `tracked_ms`, `spacing` (`sp=8->2`, `±0.125` chip), and `nms` state; hardware `cfg.nms=0` with 64-bit software coherent variable PDI (`1/2/5/10 ms` GPS; `1 ms` max SBAS), `ca_epochs > 1` rollover ride-through, and raw 1 ms I/Q publication. |

---

## 3. Layers 2–3 — Headless Navigation Daemon (`l1ifnavd`, Pure C11)

Pure C11 (`-std=c11`, zero `libstdc++`, zero dynamic heap, bounded static stack frames, `systemd/l1ifnavd.service`). Serves TCP/UDP `16367` C2 (`STREAM ON|OFF`, `WAAS`, `VERSION`, `BINLOG`, `DBGLOG`, `MASK`/`UNMASK`), streams UDP `16368` (Nav), `16369` (1 kHz Accum), `16370` (Obs/Maint), and supports deterministic offline `.bin` replay (`--replay`).

### 3.1 Pure-C11 Runtime Core (`NAVD_OBJ`)

| Subsystem | Headers (`inc/`) | Sources (`src/`) |
| :--- | :--- | :--- |
| **Executive & I/O** | `nav_engine_c.h`, `binary_logger_c.h`, `network_interface_c.h`, `eeprom_storage_c.h` | `l1ifnavd.c`, `nav_engine_c.c`, `nav_startup_c.c`, `nav_pvt_loop_c.c`, `nav_engine_c2_c.c`, `nav_replay_c.c`, `binary_logger_c.c`, `network_interface_c.c`, `eeprom_storage_c.c` |
| **Acquisition & Search** | `acq_eng_c.h`, `search_manager_c.h`, `nav_search_c.h` | `acq_eng_c.c`, `nav_acq_hw_c.c`, `search_manager_c.c`, `search_pcs_c.c`, `nav_search_c.c`, `nav_search_scan_c.c`, `nav_search_evict_c.c`, `nav_search_handoff_c.c` |
| **Channel Sync & Decode** | `nav_channel_c.h`, `channel_sync_c.h`, `channel_obs_c.h`, `nav_decoder_c.h`, `nav_almanac_c.h`, `constellation_c.h` | `nav_channel_c.c`, `nav_channel_ui_c.c`, `channel_sync_c.c`, `channel_obs_c.c`, `nav_decoder_c.c`, `nav_almanac_c.c`, `constellation_c.c` |
| **WAAS / SBAS & Integrity** | `waas_decoder_c.h`, `waas_corrections_c.h`, `waas_integrity_c.h`, `waas_protection_c.h`, `waas_store_c.h`, `nav_lpv_hysteresis_c.h` | `waas_decoder_c.c`, `waas_corrections_c.c`, `waas_integrity_c.c`, `waas_protection_c.c`, `waas_iono_c.c`, `waas_store_c.c`, `nav_lpv_hysteresis_c.c` |
| **Obs Prep, PVT & EKF** | `ephemeris_math_c.h`, `obs_preprocessor_c.h`, `nav_pvt_c.h`, `pvt_solver_c.h`, `velocity_solver_c.h`, `nav_ekf_c.h` | `ephemeris_math_c.c`, `obs_preprocessor_c.c`, `nav_obs_prep_c.c`, `nav_obs_waas_c.c`, `nav_pvt_solve_c.c`, `pvt_solver_c.c`, `velocity_solver_c.c`, `nav_ekf_c.c` |

**Recent Observation-Gating Updates (`src/nav_obs_prep_c.c` & `src/ObsPreprocessor.cpp`):**
- **High-PDOP step-detector guard:** Pre-fit step detector requires `last_fix->pdop < 6.0` (tightened from `< 12.0`), preventing high-PDOP EKF position bias from poisoning `med_clk_m` and erasing healthy GPS SVs during degraded-geometry windows.
- **5-GPS elevation-cull floor:** The `< 5.0°` elevation mask only culls GPS SVs when `gps_left > 5` (raised from `> 4`), preserving a 5-GPS floor for RAIM redundancy and relying on DO-229E Appendix J variance weighting (`l1if_c_compute_obs_weight()`) to down-weight marginal low-elevation SVs.

### 3.2 Thin C++17 Wrappers (`NAV_CORE_OBJ`, Tests & Replay)
Thin C++17 facades (`src/AcqEng.cpp`, `src/BinaryLogger.cpp`, `src/Channel{Manager,Obs,Sync,Ui}.cpp`, `src/EepromStorage.cpp`, `src/EphemerisMath.cpp`, `src/Nav{Almanac,Decoder,Ekf,Engine,EngineC2,LpvHysteresis,PvtLoop,Replay}.cpp`, `src/NetworkInterface.cpp`, `src/NtripClient.cpp`, `src/ObsPreprocessor.cpp`, `src/ObsWaasWeighting.cpp`, `src/PvtSolver.cpp`, `src/Search{Eviction,Handoff,Manager,Scanner}.cpp`, `src/VelocitySolver.cpp`, `src/Waas{Corrections,Decoder,Integrity,Protection}.cpp`, `src/l1ifnavd.cpp`, and matching `inc/*.hpp` / `inc/{AcqEng,Ephemeris,NavDecoder}.h`) remain in lockstep with the C11 core for `rxsh`, `l1ifrtkd`, and host/RISC-V unit tests.

---

## 4. Phase 4 — Isolated RTK Sidecar (`l1ifrtkd` / `l1ifrtkd-host`, C++17)

Isolated from `l1iftrkd`, `l1ifnavd`, `/dev/shm/l1if_telemetry`, 1PPS discipline, and DO-229E protection levels (`systemd/l1ifrtkd.service`, `ntrip.conf.example`). Sole NTRIP RTCMv3 client; ingests `0x14 SYNC_OBS` + `0x16 RAW_NAV_FRAME` via UDP `16370` or TCP `16367` `STREAM ON` and publishes 1 Hz `0x19 RTK_PVT` (`rtkd:<hash>`) on UDP `16368` (+ loopback) and non-blocking TCP `16371`.

| File(s) | Role |
| :--- | :--- |
| `src/l1ifrtkd.cpp`, `inc/RtkSidecar.hpp`, `src/RtkSidecar.cpp` | Sidecar CLI, NTRIP lifecycle with exponential backoff, epoch pairing, and `0x19` publication. |
| `src/RtkNavLink.cpp`, `inc/RtkTcpPublisher.hpp`, `src/RtkTcpPublisher.cpp` | `l1ifnavd` UDP/TCP observation ingest and non-blocking TCP `16371` fan-out publisher. |
| `src/RtkDiag.cpp`, `src/RtkReplay.cpp` | Live RTK diagnostic telemetry and offline `.bin` + RTCM replay driver. |
| `inc/RtcmDecoder.hpp`, `src/RtcmDecoder.cpp` | RTCMv3 framing/CRC-24Q decoder (MT 1005/1006 ARP, MT 1074/1077 GPS L1 MSM4/MSM7). |
| `inc/RtkLambda.hpp`, `src/RtkLambda.cpp` | MLAMBDA integer ambiguity search and ratio test. |
| `inc/RtkSolver.hpp`, `src/RtkSolver.cpp`, `src/RtkSolverEkf.cpp`, `src/RtkSolverUtil.cpp` | L1 double-difference EKF with 1 ms cluster-anchored slip healing, clock-wrap reset, and 1.0 m carrier innovation gate. |

---

## 5. Layer 4 — Thin Clients (`rxsh`, `rxsh-host`, `rxsh-gui`)

| Client / Module | Files | Role |
| :--- | :--- | :--- |
| **Shared Client Core** | `inc/RxshLink.hpp`, `src/RxshLink.cpp`, `src/RxshLinkRtkTcp.cpp`, `inc/RxshFormat.hpp`, `src/RxshFormat.cpp` | UDP/TCP `16367` C2 client, TCP `STREAM ON` binary ingest, TCP `16371` / UDP `16368` `0x19` dedup, revision-keyed `.bin` recorder, and shared aviation DDM / `Mag < A°` formatters. |
| **`ncursesw` TUI (`rxsh`, `rxsh-host`)** | `src/rxsh.cpp`, `inc/NcursesDisplay.hpp`, `src/NcursesDisplay.cpp`, `src/NcursesSkyMap.cpp` | Stateless local/remote wide-character terminal UI, skyplot, RTK telemetry, and live `.bin` logging (`--record`). |
| **Desktop GUI (`rxsh-gui`)** | `src/rxsh_gui.cpp`, `inc/GuiStyle.hpp`, `inc/RxshGuiState.hpp`, `src/Gui{Style,State,MonitorTab,MaintTabs,SkyplotTab}.cpp` | Cross-platform Dear ImGui + SDL2/SDLRenderer2 desktop client with Monitor, Maintenance, Skyplot, and RTK sidecar panels. |
| **Vendored UI Library** | `third_party/imgui/` | Upstream Dear ImGui + SDL2/SDLRenderer2 backends (exempt from 300-line cap & `-Werror`). |

---

## 6. Offline Tooling (`tools/`), Docs & Service Units

| Path | Role |
| :--- | :--- |
| `tools/l1if_proto.py` | Python mirror of `inc/l1if_proto.h` (`0x10`–`0x23` unpackers, `0x19 RTK_PVT`, CRC-32Q self-test). |
| `tools/l1if_monitor.py`, `tools/soak_audit_lib.py` | Live CLI monitor and shared `.bin` / `l1iftrkd.log` audit statistics library. |
| `audit_soak.py`, `plot_pvt_error.py`, `plot_dbg.py` | Overnight soak auditor (`[TRK-CFG]`, `[RTK SIDECAR]`), multi-`.bin` ENU error plotter, and debug log plotter. |
| `ptp/`, `systemd/l1if{trkd,navd,rtkd}.service` | IEEE 1588v2 GM / `chrony` PHC configuration notes and target systemd service definitions. |
| `docs/{PROTOCOL,ROADMAP,RTM,USER_MANUAL,SOURCE_MAP}.md` | Wire ICD, phased roadmap, DO-229E/DO-178B Level B RTM, operator manual, and this source map. |
| `flatten_rx.sh`, `update_context.sh` | Repo snapshot / context packaging helpers. |

---

## 7. Unit Tests (`tests/`, 35 Suites + 2 Simulation Fixtures)

Shared fixtures: `tests/NavReplayFixture.{hpp,cpp}` (synthetic `.bin` replay generator) and `tests/RtkSimWorld.{hpp,cpp}` (double-difference RTK world model).

| Domain | Test Suites (`tests/test_*.cpp`) |
| :--- | :--- |
| **HAL, Wire ICD & Tracking** | `test_clock_math`, `test_l1if_proto`, `test_acq_eng`, `test_trkchan`, `test_search_manager`, `test_pcs_cache` |
| **Sync, Decode & Store** | `test_channel_sync`, `test_channel_sync_ext`, `test_channel_obs`, `test_nav_decoder`, `test_nav_decoder_ext`, `test_nav_almanac`, `test_constellation` |
| **WAAS / SBAS & LPV** | `test_waas_decoder`, `test_waas_corrections`, `test_waas_corrections_ext`, `test_waas_integrity_ext`, `test_waas_iono`, `test_waas_protection_ext`, `test_waas_sbas_geo`, `test_waas_beta2`, `test_waas_beta3`, `test_lpv_hysteresis` |
| **Obs Prep, PVT & Replay** | `test_ephemeris_math`, `test_obs_preprocessor` (C++ `ObsPreprocessor.cpp` gating & weighting), `test_obs_preprocessor_ext` (`src/obs_preprocessor_c.c` + direct C11 `src/nav_obs_prep_c.c` high-PDOP immunity & 5-GPS floor), `test_nav_ekf`, `test_velocity_solver`, `test_pvt_solver`, `test_pvt_solver_ext`, `test_nav_replay` |
| **RTK Sidecar & Clients** | `test_rtcm_decoder`, `test_rtk_solver`, `test_rtk_tcp_stream`, `test_rxsh_format` |

---

## 8. `Makefile` Targets

| Category | Targets |
| :--- | :--- |
| **RISC-V Cross-Build** | `all` (`l1iftrkd`, `l1ifnavd`, `l1ifrtkd`, `rxsh`, `seed_nvram`) or individual binary targets -> `bin/` |
| **Host Native Clients / Sidecar** | `rxsh-host`, `rxsh-gui`, `l1ifrtkd-host` -> `bin/$(HOST_TAG)/` |
| **Unit Tests & Verification** | `test` (build & run 35 host suites), `test-build`, `test-riscv` (35 `riscv64` test binaries -> `bin/riscv64_test/`), `dalb-check` (5 automated DAL-B gates: zero-heap, zero-`libstdc++`, C11 `-fanalyzer -fstack-usage`, `cppcheck --std=c11`, ASan+UBSan), `coverage` (`gcovr`/`gcov` HTML + table for `src/*_c.c`), `lint` (`cppcheck` across `src/` & `inc/`) |
| **Push & Target Deploy** | `push-bvf` (cross-build + `rsync` to `BeagleV`), `deploy-{l1iftrkd,l1ifnavd,l1ifrtkd,rxsh,seed_nvram,all}` (compile-free `BeagleV` install + service restart), `install`, `install-all`, `install-{l1iftrkd,l1ifnavd,l1ifrtkd,rxsh,seed_nvram,service,rtk-service}` (native fallback), `clean` |
