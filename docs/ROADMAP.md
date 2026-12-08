# L1IFCape Implementation Roadmap

Living roadmap for transitioning `~/bvf/rx` into an agentic-friendly, DO-178B Level B verifiable architecture supporting tiered binary logging, a headless navigation daemon (`l1ifnavd`) + remote `rxsh` / `rxsh-gui` clients, WAAS Class Beta-1/3 differential integrity, an isolated RTK sidecar, and future multi-board extensions.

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

## Active Next Priorities

### Priority 1: DO-178B Level B Test & Verification Expansion [NEXT]
- Expand the host unit test suite (`make test`) with deterministic coverage of `NavEkf`, `PvtSolver`, `NavDecoder`, and `ChannelSync`.
- Add `make lint` static-analysis gate, GCC `--coverage` MC/DC branch/condition reporting, and an on-target `test-riscv` equivalence test binary to verify `x86_64` vs. `riscv64` floating-point parity.

### Priority 2: WAAS Class Beta-3 Integrity & Precision Approach
- Decode DO-229E **MT 10** (degradation parameters), **MT 27** (SBAS service messages), and **MT 28** (clock-ephemeris covariance matrix) inside `WaasCorrections` (alongside ionospheric grid corrections as needed for LPV).
- Implement full DO-229E LPV `HPL`/`VPL` computation and alert-limit gating in `PvtSolver`/`ObsWaasWeighting`, populating `L1IF_PVT_VALID_HPL_SBAS` / `L1IF_PVT_VALID_VPL_SBAS` in `0x12 NAV_PVT_BIN`.

### Priority 3: Phase 4 — Isolated RTK Sidecar Partition (`l1ifrtkd`) & Replay Gate
- Keep the primary DO-229E `PvtSolver`/`NavEkf` and 1PPS steering strictly isolated from external differential corrections.
- Run an isolated sidecar process (`l1ifrtkd` or off-board client) consuming `SYNC_OBS` (`0x14`) + `RAW_NAV_FRAME` (`0x16`) alongside RTCMv3 corrections from `ntrip.conf` to compute a parallel cm-level `rtk_pvt` solution.
- Add `l1ifnavd --replay soak.bin` to `make test` as a golden deterministic regression gate.

---

## Phase 5+: Open Extension Hooks & Incremental C11 Port
- **Incremental Pure-C11 Port of `l1ifnavd` Core:** Port modules one at a time behind the bit-for-bit `.bin` replay gate (`EphemerisMath` -> `ObsPreprocessor` -> `VelocitySolver` -> `NavEkf` -> `PvtSolver` -> `NavDecoder`/`WaasDecoder` -> `ChannelManager`/`SearchManager`).
- **3-BVF Multi-Antenna Attitude Solver:** Three BeagleV-Fire boards streaming `SYNC_OBS` (`0x14`, tagged with 24CS256 `dev_tag[16]`) to a central double-differenced carrier-phase attitude engine.
- **RS-422 Hardware Interface:** Wrap `[RFE_Header_t | Payload | CRC-32Q]` in COBS (`0x00` delimiter) over BeagleV MMUART + RS-422 level shifters.
- **Closed-Loop GEM0 TSU PTP Servo:** FPGA-latched `GEM_TN` on 1PPS edge to eliminate the ~50–60 us 1 Hz sawtooth.
