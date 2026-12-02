# L1IFCape Implementation Roadmap

Living roadmap for transitioning `~/bvf/rx` into an agentic-friendly, DO-178B Level B verifiable architecture supporting tiered binary logging, a headless navigation daemon (`l1ifnavd`) + remote `rxsh` TUI, an isolated RTK sidecar, and future multi-board extensions.

---

## Phase 1: Agentic-Friendly Repo, Module Splits & DO-178B Level B Test Harness
**Goal:** Keep every file at or under 300 lines, fast to compile incrementally, and protected by an off-target host unit test + static-analysis loop.

1. **Repo Guardrails & Cleanup:**
   - Add `AGENTS.md` (and symlink `CLAUDE.md -> AGENTS.md`) documenting Layer 0–3 ownership, pure-C L0/L1 rules, build/test commands, and GPS/SBAS/WAAS terminology.
   - Unify `inc/version.h` and `inc/version.hpp` into one C/C++ header; organize helper scripts into `scripts/` and docs into `docs/`.
2. **Host Unit Tests & Static Inspection (`make test`, `make lint`, `make coverage`):**
   - Native x86_64 test binary covering `EphemerisMath`, `ObsPreprocessor`, `NavEkf`, `PvtSolver`, `NavDecoder`, and `WaasDecoder` with golden IS-GPS-200 / DO-229E vectors (step fault, RAIM FDE ramp, dual-copy `isVerified`, CRC-24Q, week rollover).
   - Add GCC `--coverage` / `-fcondition-coverage` (MC/DC) reporting and `clang-tidy` / `cppcheck` (`make lint`).
   - Cross-compile the same test binary for `riscv64` on-target equivalence checks (DO-229E §5.3.12.5.1, < 0.01 m tolerance).
3. **Split Header-Only Monoliths into `.hpp` + `.cpp`:**
   - `NcursesDisplay` (395), `ObsPreprocessor` (333), `WaasDecoder` (321), `EepromStorage` (152), `VelocitySolver` (145), `NavEkf` (140).
4. **Decompose Oversized Source Files (> 300 lines):**
   - `src/ChannelManager.cpp` (809) -> extract `ChannelSync` (20 ms GPS bit-sync, 2 ms WAAS symbol-sync, 100 s Hatch smoother).
   - `src/l1if_hal.c` (708) -> split by hardware domain (`hal_spc.c`, `hal_uio.c`, `hal_time.c`, `hal_storage.c`, `hal_net.c`).
   - `src/SearchManager.cpp` (698) -> separate background scan scheduler from live handoff/eviction coordinator.
   - `src/rxsh.cpp` (548) -> slim down into a thin executive ahead of the Phase 3 daemon split.
   - Trim `src/l1iftrkd.c` (387), `src/NavDecoder.cpp` (367), and `src/NetworkInterface.cpp` (314) under 300 lines.

---

## Phase 2: Tiered Binary & Text Logging + Unified Wire Protocol (`inc/l1if_proto.h`)
**Goal:** Replace bulky high-rate ASCII logging with a single packed binary protocol shared across UDP, disk `.bin` replay logs, and future RS-422 serial (see `docs/PROTOCOL.md`).

1. **Create `inc/l1if_proto.h` (Pure C11 / C++17) & `tools/l1if_proto.py`:** Define packed little-endian payloads for `NAV_PVT_BIN` (`0x12`), `SENSOR_STATUS` (`0x13`), `SYNC_OBS` (`0x14`), `UI_CHANNELS` (`0x15`), and `RAW_NAV_FRAME` (`0x16`), reusing `RFE_Header_t` and CRC-32Q.
2. **Tiered Logging Policy:**
   - Keep `.log` files strictly for low-rate human-readable state transitions (boot, ASSIGN/EVICT, subframe/WAAS sync, clock steps, faults).
   - Write high-rate/structured telemetry (`0x10`, `0x12`, `0x13`, `0x14`, `0x16`) to `/tmp/l1if/*.bin` via a non-blocking buffered writer for compact storage and bit-exact offline replay.
   - Add `/etc/logrotate.d/l1if` (`copytruncate`) for multi-day soak protection.
3. **Add Continuous Unwrapped Carrier Phase (ADR):** Accumulate L1 carrier phase cycles + cycle-slip flags in `ChannelManager` so `SYNC_OBS` (`0x14`) is immediately RTK- and attitude-ready.

---

## Phase 3: Headless Navigation Service (`l1ifnavd`) & Remote Shell (`rxsh`)
**Goal:** Decouple navigation/integrity processing from the local terminal UI.

1. **`l1ifnavd` (Headless Service):** Runs on BeagleV alongside `l1iftrkd.service`. Owns SHM consumption, FFT acquisition, Nav/WAAS decoding, 5 Hz EKF PVT, 1PPS/RTC discipline, NVRAM/EEPROM persistence, and UDP/binary logging.
2. **`rxsh` (Thin Local/Remote TUI Client):** Zero hardware or SHM dependencies. Runs on BeagleV or `p2p`, subscribes to `NAV_PVT_BIN` (`0x12`), `SENSOR_STATUS` (`0x13`), and `UI_CHANNELS` (`0x15`), renders the 3-page `ncurses` UI, and sends C2 commands to UDP `16367`.

---

## Phase 4: Isolated RTK Sidecar Partition & Remote Processing
**Goal:** Enable cm-level RTK without contaminating the DO-229E navigation core.

1. Keep the primary DO-229E `PvtSolver`/`NavEkf` and 1PPS steering strictly isolated.
2. Run an external/sidecar process (`l1ifrtkd` or desktop client) consuming `SYNC_OBS` (`0x14`) + `RAW_NAV_FRAME` (`0x16`) alongside RTCMv3 corrections from `ntrip.conf` to compute a parallel `rtk_pvt` solution.
3. Add `l1ifnavd --replay soak.bin` to `make test` as a golden deterministic regression gate.

---

## Phase 5+: Open Extension Hooks & Incremental C11 Port
- **Incremental Pure-C11 Port of `l1ifnavd` Core:** Port modules one at a time behind the bit-for-bit `.bin` replay gate (`EphemerisMath` -> `ObsPreprocessor` -> `VelocitySolver` -> `NavEkf` -> `PvtSolver` -> `NavDecoder`/`WaasDecoder` -> `ChannelManager`/`SearchManager`).
- **3-BVF Multi-Antenna Attitude Solver:** Three BeagleV-Fire boards streaming `SYNC_OBS` (`0x14`, tagged with 24CS256 `dev_tag[16]`) to a central double-differenced carrier-phase attitude engine.
- **WAAS Class Beta-1/2/3 Corrections (`WaasCorrections`):** Decode MT 1, MT 2–5, MT 7, MT 18, MT 24, MT 25, MT 26 and apply fast/long-term/ionospheric corrections inside `ObsPreprocessor`.
- **RS-422 Hardware Interface:** Wrap `[RFE_Header_t | Payload | CRC-32Q]` in COBS (`0x00` delimiter) over BeagleV MMUART + RS-422 level shifters.
- **Closed-Loop GEM0 TSU PTP Servo:** FPGA-latched `GEM_TN` on 1PPS edge to eliminate the ~50–60 us 1 Hz sawtooth.
