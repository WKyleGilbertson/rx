# AGENTS.md — L1IFCape Receiver (`rx`)

## 1. Terminology & Communication Rules
- Never use the term "GNSS" in prose, code, comments, or documentation. Use **GPS**, **SBAS** (or **WAAS**), **SATNAV**, or **satellite navigation**.
- Keep summaries brief and direct: state the conclusion and action first, then code or commands.
- Follow the 3-step workflow strictly:
  1. **Patch:** Deliver Python text-replacement scripts that verify exact target snippets before writing. No build or git commands.
  2. **Build:** Run build/test commands only after the patch applies cleanly.
  3. **Commit:** Run git commit only after the build/tests pass.

## 2. Layer Boundaries & Ownership
- **Layer 0 — HAL & IPC (`inc/spc.h`, `inc/l1if_hal.h`, `src/l1if_hal.c`, `inc/tracking_ipc.h`, `inc/g2init.h/.c`, `inc/l1ifutil.h/.c`):**
  - **Pure C11 only.** `inc/tracking_ipc.h` must remain 100% OS-agnostic (no POSIX headers).
  - `l1if_hal` is the single owner of `/dev/spc`, `/dev/uio0`, `/dev/uio_snap`, MAX31343 RTC/NVRAM, 24CS256 EEPROM, and low-level sockets.
- **Layer 1 — Hard-RT 1 kHz Tracking (`src/l1iftrkd.c`, `inc/trkchan.h`, `src/trkchan.c`):**
  - **Pure C11 only** (`SCHED_FIFO` prio 90, `systemd/l1iftrkd.service`).
  - Zero dynamic heap allocation, zero blocking I/O in the 1 ms loop.
  - `trkchan` is the single source of truth for `pli`, `tracked_ms`, and `assign_seq`.
- **Layer 2 — Acquisition, Storage & Channel Management (`AcqEng`, `SearchManager`, `ChannelManager`, `NavDecoder`, `WaasDecoder`, `ConstellationManager`, `EepromStorage`, `NvramStorage`, `StartupManager`):**
  - C++17 (migrating incrementally to C11 behind `make test` + `.bin` replay gates).
- **Layer 3 — PVT, EKF, Networking & UI (`EphemerisMath`, `ObsPreprocessor`, `VelocitySolver`, `NavEkf`, `PvtSolver`, `NetworkInterface`, `NcursesDisplay`, `rxsh.cpp`):**
  - Navigation core moves to headless `l1ifnavd`; `rxsh` becomes a thin UI client.

## 3. Code Structure & Size Rules
- **300-Line Cap:** Keep every `.c`, `.cpp`, `.h`, and `.hpp` file at or under **300 lines**. Decompose oversized modules into focused translation units before adding new features.
- **Strict Header/Implementation Split:** `.hpp` and `.h` files hold declarations, structs, and trivial inline accessors only; move all non-trivial method bodies into `.cpp` / `.c` files.
- **No Duplicate Headers:** Unify `inc/version.h` and `inc/version.hpp` into a single C/C++ header.

## 4. Hardware Invariants
- TCXO / Sample Rate: `16,368,000.0` Hz (16 samples/chip, 16,368 samples/ms).
- Real IF: `4.092 MHz` (`dphase = 0x40000000` on 32-bit Carrier NCO).
- C/A Code Rate: `1.023 MHz` (`dphase = 0x10000000` on 32-bit Code NCO).
- Fractional chip phase: `(timestamps & 0xFFFF) / 16.0f`.
- Correlator pipeline latency: 2 ms (requires 3-epoch flush on channel assignment).
- Runtime logs live on tmpfs at `/tmp/l1if`.

## 5. Build & Verification Commands
- Cross-compile (`p2p` -> `riscv64`): `make -j4`
- Native host unit tests (`x86_64`, zero `/dev/*` deps): `make test` (added in Phase 1.2)
- Clean: `make clean`
- Deploy on BeagleV: `sudo make install`

## 6. Reference Specs
- `docs/ROADMAP.md` — Active phased refactor, binary logging, `l1ifnavd` split, and RTK/3-BVF roadmap.
- `docs/PROTOCOL.md` — Unified binary wire & `.bin` disk log ICD (`l1if_proto.h`, `RFE_Header_t`, UDP ports `16367`–`16370`, COBS + CRC-32Q).
