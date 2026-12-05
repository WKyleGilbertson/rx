# L1IFCape Implementation Roadmap

Living roadmap for transitioning `~/bvf/rx` into an agentic-friendly, DO-178B Level B verifiable architecture supporting tiered binary logging, a headless navigation daemon (`l1ifnavd`) + remote `rxsh` TUI, an isolated RTK sidecar, and future multi-board extensions.

---

## Phase 1: Agentic-Friendly Repo, Module Splits & Host Test Harness [COMPLETE]
- `AGENTS.md` (with `CLAUDE.md -> AGENTS.md` symlink), `docs/ROADMAP.md`, `docs/PROTOCOL.md`, and unified `inc/version.h`.
- Native `x86_64` host unit tests (`make test`: `test_clock_math`, `test_waas_decoder`, `test_l1if_proto`).
- Header-only monoliths split into `.hpp` + `.cpp` (`NcursesDisplay`, `ObsPreprocessor`, `WaasDecoder`, `EepromStorage`, `VelocitySolver`, `NavEkf`).
- Oversized sources decomposed (`l1if_hal` split by domain, `ChannelManager`/`ChannelSync`/`ChannelUi`/`ChannelObs`, `SearchManager`/`SearchScanner`/`SearchEviction`/`SearchHandoff`, `NavDecoder`/`NavAlmanac`, `NavEngine`/`NavPvtLoop`).
- *Deferred to Phase 4+:* `make lint`, GCC `--coverage` MC/DC reporting, and on-target `riscv64` equivalence test binary.

---

## Phase 2: Tiered Binary & Text Logging + Unified Wire Protocol [COMPLETE]
- Pure-C11/C++17 `inc/l1if_proto.h` (`RFE_Header_t` 35 B + packed little-endian payloads + `CRC-32Q`) and full field-by-field `docs/PROTOCOL.md`.
- Buffered `BinaryLogger` writing `/tmp/l1if/nav_*.bin` (opened before startup provenance) with optional CLI (`--no-bin-log`, `--no-debug-log`), env (`L1IF_BIN_LOG`, `L1IF_DEBUG_LOG`), and C2 (`BINLOG`/`DBGLOG ON|OFF`) toggles.
- Continuous unwrapped L1 carrier phase (ADR), cycle-slip/half-cycle, and `USED_IN_PVT` (`1U << 4`) flags in `0x14 SYNC_OBS`, plus event-driven `0x16 RAW_NAV_FRAME` (30 B GPS subframes / 32 B WAAS frames).
- Operational logging trimmed: `l1iftrkd` healthy 5 s heartbeats disabled by default (>95% volume reduction, ~255 KB steady-state) and `systemd/l1ifnavd.service` defaults to `--no-debug-log` (`.bin` as primary source of truth).

---

## Phase 3: Headless Navigation Service (`l1ifnavd`) & Remote Shell (`rxsh`) [COMPLETE]
- `l1ifnavd.service` running headlessly alongside `l1iftrkd.service` (`systemd`, `User=beagle`, `Group=l1if`, verified over 15.9 hr soak with 0 dropouts > 1.0 s).
- Thin `rxsh` decoupled from `/dev/shm` and `/dev/spc` into a UDP/mDNS client (NI `16368`, MI `16370`, C2 `16367`).

---

## Pre-Phase 4: Protocol Extensions & Off-Board Tooling [COMPLETE]
- **Unconditional 1 Hz `0x13 SENSOR_STATUS`:** Emitted from `NavEngine::step()` regardless of fix state so `rxsh` shows `HOT`/`WARM`/`MILD` immediately during pull-in.
- **On-Demand `0x17 SKY_MAP` (`0x23 REQ_QUERY` / `SKYMAP`):** Emitted at 1 Hz only while `rxsh` Page 3 is active, returning predicted visible GPS/WAAS SVs sorted descending by elevation with `Az`/`El` and `Alm`/`Eph` flags.
- **Framed Event Logging (`0x18 DEBUG_MSG`):** Binary-framed event text emitted to the Obs/Maint Port (UDP `16370`), `.bin` logs, and thin `rxsh`'s live event log pane.
- **Off-Board Clients & `.bin` Tooling:** `tools/l1if_proto.py` (`CRC-32Q`, sliding-offset resync, `USED_IN_PVT`, `0x10 TRK_SNAP` layout), cross-platform `tools/l1if_monitor.py`, native `make rxsh-host`, and `.bin`-native `audit_soak.py` + `plot_pvt_error.py` (with `.log` fallback).
- **Oscillator Discipline & Restart Hardening:** SiT5155 I2C DCTCXO frequency + damped outer phase loop (`src/l1if_hal_spc.c`, ~0.135 ppb residual drift driving bias toward 0 ns), 4-SV PDOP hysteresis (`6.5` seed / `8.0` running), and 20 s `OPEN_SKY_SCAN` startup fallback in `ALMANAC_TARGETED` mode.
- *Pending comms polish:* Migrate Command Port (`16367`) from UDP to non-blocking TCP with explicit ACK/NACK for stateful configuration (logging toggles, WAAS Beta-1/2/3 mode selection).

---

## Phase 4: Isolated RTK Sidecar Partition & Replay Gate [NEXT]
**Goal:** Enable cm-level RTK without contaminating the DO-229E navigation core.

1. Keep the primary DO-229E `PvtSolver`/`NavEkf` and 1PPS steering strictly isolated.
2. Run an external/sidecar process (`l1ifrtkd` or desktop client) consuming `SYNC_OBS` (`0x14`) + `RAW_NAV_FRAME` (`0x16`) alongside RTCMv3 corrections from `ntrip.conf` to compute a parallel `rtk_pvt` solution.
3. Add `l1ifnavd --replay soak.bin` to `make test` as a golden deterministic regression gate.

---

## Phase 5+: Open Extension Hooks & Incremental C11 Port
- **Incremental Pure-C11 Port of `l1ifnavd` Core:** Port modules one at a time behind the bit-for-bit `.bin` replay gate (`EphemerisMath` -> `ObsPreprocessor` -> `VelocitySolver` -> `NavEkf` -> `PvtSolver` -> `NavDecoder`/`WaasDecoder` -> `ChannelManager`/`SearchManager`).
- **3-BVF Multi-Antenna Attitude Solver:** Three BeagleV-Fire boards streaming `SYNC_OBS` (`0x14`, tagged with 24CS256 `dev_tag[16]`) to a central double-differenced carrier-phase attitude engine.
- **WAAS Class Beta-1/2/3 Corrections (`WaasCorrections`):** Decode MT 1, MT 2–5, MT 7, MT 18, MT 24, MT 25, MT 26 and apply fast/long-term/ionospheric corrections inside `ObsPreprocessor` with real-time `HPL`/`VPL`.
- **RS-422 Hardware Interface:** Wrap `[RFE_Header_t | Payload | CRC-32Q]` in COBS (`0x00` delimiter) over BeagleV MMUART + RS-422 level shifters.
- **Closed-Loop GEM0 TSU PTP Servo:** FPGA-latched `GEM_TN` on 1PPS edge to eliminate the ~50–60 us 1 Hz sawtooth.
