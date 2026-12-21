# AGENTS.md — L1IFCape Receiver (`rx`)

## 1. Terminology & Communication Rules
- Never use the term "GNSS" in prose, code, comments, or documentation. Use **GPS**, **SBAS** (or **WAAS**), **SATNAV**, or **satellite navigation**.
- Keep summaries brief and direct: state the conclusion and action first, then code or commands.
- Follow the 3-step workflow strictly:
  1. **Patch:** Deliver Python text-replacement scripts that verify exact target snippets before writing. No build or git commands.
  2. **Build:** Run build/test commands only after the patch applies cleanly.
  3. **Commit:** Run git commit only after the build/tests pass.

## 2. Host (`p2p`) vs. Target (`BeagleV`) Execution Boundaries
- **Host (`kyle@p2p:~/bvf/rx`):** All code edits, unit tests (`make test`), RISC-V cross-compilation (`make -j16`), fast cross-build push (`make push-bvf`), native host TUI (`make rxsh-host`), cross-platform desktop GUI (`make rxsh-gui`), host RTK sidecar (`make l1ifrtkd-host`), remote `.bin` recording (`rxsh --record logs` or `rxsh-gui`), and offline analysis (`audit_soak.py`, `plot_pvt_error.py`).
- **Target (`beagle@BeagleV:~/lab/rx`):** Deploy-only (`sudo make deploy-all` or `sudo make deploy-<target>` for compile-free install after `make push-bvf`, or `git pull` + native build + `sudo make install-*` / `install-rtk-service` fallback).
- **Agent Guardrail:** Never SSH to `BeagleV`, never restart `l1iftrkd.service`, and never modify `/dev/shm/l1if_telemetry` or `inc/tracking_ipc.h` unless explicitly instructed. Never run `phc2sys` writing to `/dev/ptp0` on `BeagleV` (which is exclusively disciplined by `spc.ko` `HW-SYNC`) and never enable `hwtimestamp eth0` in `chrony.conf` alongside `ptp4l -H`.

## 3. Layer Boundaries & Ownership ("Where Things Live")
- **Layer 0 — HAL & IPC (`inc/spc.h`, `inc/l1if_hal.h`, `src/l1if_hal_{spc,pps,i2c,fft,net}.c`, `inc/l1if_proto.h`, `inc/tracking_ipc.h`, `inc/g2init.h/.c`, `inc/l1ifutil.h/.c`):**
  - **Pure C11 only.** `inc/tracking_ipc.h` must remain 100% OS-agnostic (no POSIX headers).
  - `libl1if_hal.a` is the single owner of `/dev/spc`, `/dev/uio0`, `/dev/uio_snap`, MAX31343 RTC/NVRAM, 24CS256 EEPROM, SiT5155 I2C DCTCXO discipline (`src/l1if_hal_pps.c`), and low-level UDP/TCP sockets.
- **Layer 1 — Hard-RT 1 kHz Tracking (`src/l1iftrkd.c`, `inc/l1iftrkd_chan.h`, `src/l1iftrkd_chan.c`, `inc/trkchan.h`, `src/trkchan.c`, `src/trkchan_pdi.c`):**
  - **Pure C11 only, frozen during nav/UI work** (`SCHED_FIFO` prio 90, `systemd/l1iftrkd.service`).
  - Zero dynamic heap allocation, zero blocking I/O in the 1 ms loop. Publishes `trkd_git_ci` to SHM.
  - `trkchan` is the single source of truth for `pli`, `tracked_ms`, `spacing`, `nms`, and `assign_seq`.
  - **Hardware/Software Tracking Split:** Hardware `cfg.nms` is kept permanently at `0` (`1 ms` dumps) because FPGA `c_data_ready` is a 1-cycle strobe not latched across the 1 ms `MS_IRQ` harvest. Live hardware reconfiguration updates correlator spacing only (`sp=8->2`, `±0.125` chip via `SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`). Variable PDI (`1/2/5/10 ms` GPS; `1 ms` max SBAS via `spc_clamp_nms_for_prn()`) runs in `src/trkchan_pdi.c` / `src/trkchan.c` via 64-bit software coherent I/Q accumulation with bit-edge alignment, seamless `ca_epochs > 1` rollover ride-through, and spike-immune `C/N0` power EMAs, while publishing raw 1 ms `I/Q` dumps to SHM so `channel_sync_c` stays 1 ms native.
- **Layers 2–3 — Headless Navigation Daemon (`l1ifnavd`, `src/l1ifnavd.c`, Pure C11, zero-`libstdc++`, zero-heap, `systemd/l1ifnavd.service`):**
  - Pure-C11 (`-std=c11`, linked with `$(CC)` and zero `libstdc++` dependency) executive and runtime modules (`src/l1ifnavd.c`, `src/nav_{engine,startup,pvt_loop,engine_c2,replay,channel,channel_ui,search,search_handoff,acq_hw,pvt_solve,obs_prep,obs_waas}_c.c`, `src/waas_store_c.c`, `src/{acq_eng,search_manager,channel_sync,channel_obs,nav_decoder,nav_almanac,constellation,waas_decoder,waas_corrections,waas_integrity,waas_protection,waas_iono,ephemeris_math,obs_preprocessor,velocity_solver,nav_ekf,pvt_solver,nav_lpv_hysteresis,eeprom_storage,binary_logger,network_interface}_c.c`) using fixed static/stack storage only (zero `malloc`/`calloc`/`realloc`/`free`).
  - Thin C++17 wrappers (`AcqEng`, `Search*`, `Channel*`, `NavDecoder`, `Waas*`, `ConstellationManager`, `EepromStorage`, `EphemerisMath`, `ObsPreprocessor`, `VelocitySolver`, `NavEkf`, `PvtSolver`, `NavEngine*`, `NavReplay`, `NetworkInterface`, `BinaryLogger`) remain intact for host/RISC-V unit tests, `l1ifrtkd`, and `rxsh`.
  - Streams UDP `16368` (Nav), `16369` (1 kHz Accum, off by default), `16370` (Obs/Maint) and serves TCP/UDP `16367` C2 (`OK`/`ERR` replies, `STREAM ON|OFF` TCP telemetry push, `WAAS`, `VERSION`, `BINLOG ON|OFF`, `DBGLOG ON|OFF`, `MASK`/`UNMASK`, etc.), plus deterministic offline `.bin` replay (`--replay <file.bin>`). Local `.bin` logging is **OFF by default** (on-demand via `--bin-log` or `BINLOG ON`). Does **not** connect to NTRIP casters (`l1ifrtkd` is the sole NTRIP client).
- **Phase 4 Isolated RTK Sidecar (`l1ifrtkd` / `l1ifrtkd-host`, `src/l1ifrtkd.cpp`, C++17, `systemd/l1ifrtkd.service`):**
  - Strictly isolated from `l1iftrkd`, `l1ifnavd`, `/dev/shm/l1if_telemetry`, 1PPS steering, and DO-229E protection levels (uses a no-op `EepromStorage` stub; never writes EEPROM/NVRAM; systemd unit uses `After=l1ifnavd.service network-online.target` without `Requires=`, `WorkingDirectory=-/etc/l1if`, and `journald` logging). Sole NTRIP RTCMv3 client (with exponential reconnect backoff).
  - Modules: `RtcmDecoder` (MT 1005/1006 ARP, MT 1074/1077 GPS L1 MSM4/MSM7), `RtkLambda` (MLAMBDA integer ambiguity resolution + ratio test), `RtkSolver` + `RtkSolverEkf` (L1 double-difference EKF with cluster-anchored 1 ms slip healing, `base_pr` ephemeris alignment, clock-wrap ambiguity reset, and 1.0 m DD carrier innovation gate), `RtkSidecar`, `RtkNavLink`, `RtkDiag`, `RtkReplay` (reuses `EphemerisMath`, `NavDecoder`, `NavAlmanac`).
  - Ingests `0x14 SYNC_OBS` + `0x16 RAW_NAV_FRAME` via UDP `16370` or TCP `16367` `STREAM ON` (`--nav <host>`), pairs with NTRIP RTCMv3 (`--conf ntrip.conf`), and broadcasts 1 Hz `0x19 RTK_PVT` (`hdr.dev_tag = rtkd:<8-char-hash>`) on UDP `16368` (+ `127.0.0.1` loopback copy when broadcasting).
- **Layer 4 — Thin Clients & Offline Tooling (`RxshLink`, `RxshFormat`, `rxsh`, `rxsh-gui`, `l1ifrtkd`, `tools/l1if_proto.py`, `tools/l1if_monitor.py`, `tools/soak_audit_lib.py`, `audit_soak.py`, `plot_pvt_error.py`):**
  - `RxshLink` (`inc/RxshLink.hpp`, `src/RxshLink.cpp`): Shared UDP/TCP `16367` C2 transport, optional TCP `STREAM ON` binary ingest, `0x19 RTK_PVT` / `rtkd:` GitCI capture with broadcast+loopback deduplication, and revision-keyed `.bin` recorder (auto-rotating on `NAVD` GitCI change and capturing both `0x12` and `0x19` records).
  - `RxshFormat` (`inc/RxshFormat.hpp`, `src/RxshFormat.cpp`): Shared UI formatting helpers (aviation DDM coordinates, clock bias `us (m)`, 8-char GitCI normalization, `Mag < A°`).
  - `rxsh` (`src/rxsh.cpp`, `Ncurses{Display,SkyMap}`, linked with `-lncursesw`): Stateless local/remote wide-character `ncursesw` TUI + C2 client + `.bin` recorder (`--record [dir]` or live `l` key), including Page 2 aviation DDM & RTK sidecar telemetry.
  - `rxsh-gui` (`src/rxsh_gui.cpp`, `Gui{Style,State,MonitorTab,MaintTabs}`, `inc/RxshGuiState.hpp`, `third_party/imgui/`): Cross-platform desktop GUI built on Dear ImGui + SDL2/SDLRenderer2 with RTK Sidecar panel, `RTKD GitCI`, right-justified `Prompt_I`/`Prompt_Q` + `Mag < A°`, and selectable/copyable telemetry and logs.
  - Offline analysis: `tools/l1if_proto.py` (with `0x19 RTK_PVT` unpacker & CRC-32Q self-test), `tools/l1if_monitor.py`, `tools/soak_audit_lib.py` + `audit_soak.py` (with latest-run-scoped `[TRK-CFG]` spacing/PDI audit and `[RTK SIDECAR]` summary), and `plot_pvt_error.py` (consumes `.bin` directly with multi-file stitching and WAAS + RTK FLOAT/FIX ENU overlay).

## 4. Code Structure & Wire-Compatibility Rules
- **300-Line Cap:** Keep every `.c`, `.cpp`, `.h`, and `.hpp` file at or under **300 lines**. Decompose oversized modules before adding new features.
- **Zero-Heap Pure-C11 Rule:** All pure-C11 runtime modules (`src/*_c.c`, `src/l1ifnavd.c`, `src/l1iftrkd.c`, `src/l1iftrkd_chan.c`, `src/trkchan.c`, `src/trkchan_pdi.c`, `src/l1if_hal_spc.c`, `src/l1if_hal_pps.c`) must use zero dynamic heap allocation (`malloc`/`calloc`/`realloc`/`free`) and bounded stack frames (enforced by `make dalb-check`).
- **Third-Party Exemption:** Vendored code under `third_party/imgui/` is exempt from the 300-line cap and `-Werror`.
- **Strict Header/Implementation Split:** `.hpp` and `.h` files hold declarations, structs, and trivial inline accessors only.
- **Protocol Lockstep:** Any change to `inc/l1if_proto.h` must update `tests/test_l1if_proto.cpp`, `tools/l1if_proto.py`, and `docs/PROTOCOL.md` in the same commit.

## 5. Hardware Invariants
- TCXO / Sample Rate: `16,368,000.0` Hz (16 samples/chip, 16,368 samples/ms).
- Real IF: `4.092 MHz` (`dphase = 0x40000000` on 32-bit Carrier NCO).
- C/A Code Rate: `1.023 MHz` (`dphase = 0x10000000` on 32-bit Code NCO).
- Fractional chip phase: `(timestamps & 0xFFFF) / 16.0f`.
- Correlator pipeline latency: 2 ms (requires 3-epoch flush on channel assignment).
- Hardware timing chain (`2a576b99` gateware + `spc.ko` `HW-SYNC`): GPS 1PPS (`spc.v`) -> `spc.ko` `HW-SYNC` (±1 ns) -> 16.368 MHz DCTCXO-clocked GEM0 TSU (`/dev/ptp0`) -> simultaneous `ptp4l-gm.service` (IEEE 1588v2 Layer-2 `ClockClass 6`, `ptp4l -H`) + `chrony` PHC `/dev/ptp0` (`offset -37 refid GPS`, Stratum 1 NTP). Never write to `/dev/ptp0` via `phc2sys` on `BeagleV` or enable `hwtimestamp eth0` in `chrony.conf` while `ptp4l -H` is active.
- On-board runtime logs live on tmpfs at `/tmp/l1if`; host recordings live in `logs/`.

## 6. Build & Verification Gate
- Per-host NAS output isolation uses `HOST_TAG := $(uname -s)_$(uname -m)` (e.g., `Linux_x86_64`, `Darwin_arm64`): host binaries land in `bin/$(HOST_TAG)/` and host build artifacts live in `build/host_*_$(HOST_TAG)`.
- Native host unit tests (all 35 suites, zero `/dev/*` deps, built in `build/host_test_$(HOST_TAG)`): `make test` (`test_clock_math`, `test_waas_decoder`, `test_waas_corrections`, `test_waas_beta2`, `test_waas_beta3`, `test_lpv_hysteresis`, `test_waas_sbas_geo`, `test_waas_iono`, `test_waas_protection_ext`, `test_waas_integrity_ext`, `test_waas_corrections_ext`, `test_l1if_proto`, `test_ephemeris_math`, `test_obs_preprocessor`, `test_obs_preprocessor_ext`, `test_nav_ekf`, `test_velocity_solver`, `test_pvt_solver`, `test_pvt_solver_ext`, `test_nav_decoder`, `test_nav_decoder_ext`, `test_nav_almanac`, `test_constellation`, `test_channel_sync`, `test_channel_sync_ext`, `test_channel_obs`, `test_rtcm_decoder`, `test_rtk_solver`, `test_rtk_tcp_stream`, `test_rxsh_format`, `test_search_manager`, `test_pcs_cache`, `test_acq_eng`, `test_trkchan`, `test_nav_replay`).
- Cross-compiled RISC-V unit tests (all 35 binaries in `bin/riscv64_test/`): `make test-riscv`
- DO-178B Level B verification suite (`make dalb-check`): runs 5 automated gates — (1) zero-heap check across `src/*_c.c`, `src/l1ifnavd.c`, `src/l1iftrkd.c`, `src/l1iftrkd_chan.c`, `src/trkchan.c`, `src/trkchan_pdi.c`, `src/l1if_hal_spc.c`, `src/l1if_hal_pps.c`, (2) zero-`libstdc++` `readelf -d` check on `bin/l1ifnavd` and `bin/l1iftrkd`, (3) strict C11 `gcc -std=c11 -O2 -Wall -Wextra -Werror -fanalyzer -fstack-usage` in `build/dalb/` failing on any unbounded `dynamic` stack frame, (4) `cppcheck --std=c11 --error-exitcode=1 --enable=warning,performance,portability` across `src/*_c.c` and `src/l1ifnavd.c`, and (5) ASan + UBSan host unit test execution across all 35 suites in `build/dalb_san/`.
- Static analysis (`cppcheck --enable=warning,style,performance,portability --error-exitcode=1` on `src/` and `inc/`): `make lint`
- Host coverage (`make coverage`): builds and runs all 35 host tests with `--coverage -O0 -g` in `build/dalb_cov/`, runs `gcovr` (or `gcov` fallback) scoped to `src/*_c.c` to print per-file Statement (Line) and Decision (Branch) coverage (**99.8% Statement (2230/2234) / 93.1% Decision (2095/2250)** across the 16 tested core algorithm `src/*_c.c` modules), and generates `build/dalb_cov/coverage.html`.
- Cross-compile (`p2p` -> `riscv64`, includes pure-C11 `bin/l1ifnavd`, `bin/l1ifrtkd`, and `-lncursesw` `bin/rxsh`): `make -j16` (or `make l1ifnavd` / `make l1ifrtkd` individually)
- Cross-build & push to BeagleV (`p2p` -> target): `make push-bvf` cross-compiles all 5 RISC-V binaries (`l1iftrkd`, `l1ifnavd`, `l1ifrtkd`, `rxsh`, `seed_nvram`) and `rsync`s them to `$(BVF_USER)@$(BVF_HOST):$(BVF_DIR)/bin/` (defaults: `beagle@192.168.50.5:~/lab/rx/bin/`).
- Compile-free BeagleV deploy (`BeagleV` only, zero compilation, `_STAMP_UPDATE` skipped for `deploy-%`): `sudo make deploy-<target>` (`deploy-l1iftrkd`, `deploy-l1ifnavd`, `deploy-l1ifrtkd`, `deploy-rxsh`, `deploy-seed_nvram`, `deploy-all`) verifies the executable in `bin/`, stops the corresponding systemd service, installs the binary, runs `daemon-reload`, and restarts the service.
- Host RTK sidecar (`bin/$(HOST_TAG)/l1ifrtkd-host`, `version_stamp.o` in `build/host_rtkd_$(HOST_TAG)`): `make l1ifrtkd-host`
- Host `ncursesw` TUI (`bin/$(HOST_TAG)/rxsh-host`, intermediates in `build/host_rxsh_$(HOST_TAG)`): `make rxsh-host`
- Cross-platform ImGui/SDL2 GUI (`bin/$(HOST_TAG)/rxsh-gui`, intermediates in `build/host_gui_$(HOST_TAG)`): `make rxsh-gui`
- Native target install fallback: `sudo make install-l1ifnavd` / `install-l1ifrtkd` / `install-rtk-service` (`systemd/l1ifrtkd.service`)
- Every task must pass `make test`, `make test-riscv`, and `make -j16` (or `make l1ifrtkd` + `make l1ifrtkd-host` for RTK sidecar work) before committing (plus `make dalb-check` and `make coverage` for pure-C11 nav/tracking work, and `make lint`, `make rxsh-host` / `make rxsh-gui` when modifying Layer 4 clients).

## 7. Reference Specs
- `docs/ROADMAP.md` — Active phased roadmap (WAAS Class Beta-0/1/2/3, Phase 4 RTK sidecar, Phase 5 DAL-B closure, Phase 6+ extensions).
- `docs/PROTOCOL.md` — Unified binary wire & `.bin` disk log ICD (`l1if_proto.h`, `RFE_Header_t`, ports `16367`–`16370`, CRC-32Q).
- `docs/RTM.md` — DO-229E / IS-GPS-200 / DO-178B Level B Requirements Traceability Matrix mapping requirements to `src/*_c.c` and `trkchan` modules, all 35 unit test suites, and DAL-B verification gates.
