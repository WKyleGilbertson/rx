# AGENTS.md — L1IFCape Receiver (`rx`)

## 1. Terminology & Communication Rules
- Never use the term "GNSS" in prose, code, comments, or documentation. Use **GPS**, **SBAS** (or **WAAS**), **SATNAV**, or **satellite navigation**.
- Keep summaries brief and direct: state the conclusion and action first, then code or commands.
- Follow the 3-step workflow strictly:
  1. **Patch:** Deliver Python text-replacement scripts that verify exact target snippets before writing. No build or git commands.
  2. **Build:** Run build/test commands only after the patch applies cleanly.
  3. **Commit:** Run git commit only after the build/tests pass.

## 2. Host (`p2p`) vs. Target (`BeagleV`) Execution Boundaries
- **Host (`kyle@p2p:~/bvf/rx`):** All code edits, unit tests (`make test`), RISC-V cross-compilation (`make -j4`), native host TUI (`make rxsh-host`), remote `.bin` recording (`rxsh --record logs`), and offline analysis (`audit_soak.py`, `plot_pvt_error.py`).
- **Target (`beagle@BeagleV:~/lab/rx`):** Deploy-only (`git pull`, native build, `sudo make install-l1ifnavd`, `sudo systemctl restart l1ifnavd`).
- **Agent Guardrail:** Never SSH to `BeagleV`, never restart `l1iftrkd.service`, and never modify `/dev/shm/l1if_telemetry` or `inc/tracking_ipc.h` unless explicitly instructed.

## 3. Layer Boundaries & Ownership ("Where Things Live")
- **Layer 0 — HAL & IPC (`inc/spc.h`, `inc/l1if_hal.h`, `src/l1if_hal_{spc,i2c,fft,net}.c`, `inc/tracking_ipc.h`, `inc/g2init.h/.c`, `inc/l1ifutil.h/.c`):**
  - **Pure C11 only.** `inc/tracking_ipc.h` must remain 100% OS-agnostic (no POSIX headers).
  - `libl1if_hal.a` is the single owner of `/dev/spc`, `/dev/uio0`, `/dev/uio_snap`, MAX31343 RTC/NVRAM, 24CS256 EEPROM, SiT5155 I2C DCTCXO discipline, and low-level UDP/TCP sockets.
- **Layer 1 — Hard-RT 1 kHz Tracking (`src/l1iftrkd.c`, `inc/trkchan.h`, `src/trkchan.c`):**
  - **Pure C11 only, frozen during nav/UI work** (`SCHED_FIFO` prio 90, `systemd/l1iftrkd.service`).
  - Zero dynamic heap allocation, zero blocking I/O in the 1 ms loop. Publishes `trkd_git_ci` to SHM.
  - `trkchan` is the single source of truth for `pli`, `tracked_ms`, and `assign_seq`.
- **Layers 2–3 — Headless Navigation Daemon (`l1ifnavd`, C++17, `systemd/l1ifnavd.service`):**
  - Acquisition & channel management: `AcqEng`, `Search{Manager,Scanner,Eviction,Handoff}`, `Channel{Manager,Sync,Ui,Obs}`, `NavDecoder`, `NavAlmanac`, `WaasDecoder`, `ConstellationManager`, `EepromStorage`, `NvramStorage`, `StartupManager`.
  - PVT, EKF, and telemetry: `EphemerisMath`, `ObsPreprocessor`, `VelocitySolver`, `NavEkf`, `PvtSolver`, `NavEngine`, `NavPvtLoop`, `NetworkInterface`, `NtripClient`, `BinaryLogger`.
  - Streams UDP `16368` (Nav), `16369` (1 kHz Accum, off by default), `16370` (Obs/Maint) and serves TCP/UDP `16367` C2 (`OK`/`ERR` replies, `VERSION`, `BINLOG ON|OFF`, etc.). Local `.bin` logging is **OFF by default** (on-demand via `--bin-log` or `BINLOG ON`).
- **Layer 4 — Thin Client & Offline Tooling (`src/rxsh.cpp`, `Ncurses{Display,SkyMap}`, `tools/l1if_proto.py`, `audit_soak.py`, `plot_pvt_error.py`):**
  - `rxsh` is a stateless local/remote TUI + TCP `16367` C2 client + revision-keyed `.bin` recorder (`--record [dir]` or live `l` key, auto-rotating on `NAVD` GitCI change).
  - `plot_pvt_error.py` and `audit_soak.py` consume `.bin` directly (with multi-file `.bin` stitching in `plot_pvt_error.py`).

## 4. Code Structure & Wire-Compatibility Rules
- **300-Line Cap:** Keep every `.c`, `.cpp`, `.h`, and `.hpp` file at or under **300 lines**. Decompose oversized modules before adding new features.
- **Strict Header/Implementation Split:** `.hpp` and `.h` files hold declarations, structs, and trivial inline accessors only.
- **Protocol Lockstep:** Any change to `inc/l1if_proto.h` must update `tests/test_l1if_proto.cpp`, `tools/l1if_proto.py`, and `docs/PROTOCOL.md` in the same commit.

## 5. Hardware Invariants
- TCXO / Sample Rate: `16,368,000.0` Hz (16 samples/chip, 16,368 samples/ms).
- Real IF: `4.092 MHz` (`dphase = 0x40000000` on 32-bit Carrier NCO).
- C/A Code Rate: `1.023 MHz` (`dphase = 0x10000000` on 32-bit Code NCO).
- Fractional chip phase: `(timestamps & 0xFFFF) / 16.0f`.
- Correlator pipeline latency: 2 ms (requires 3-epoch flush on channel assignment).
- On-board runtime logs live on tmpfs at `/tmp/l1if`; host recordings live in `logs/`.

## 6. Build & Verification Gate
- Native host unit tests (`x86_64`, zero `/dev/*` deps): `rm -rf build/host_test && make test`
- Cross-compile (`p2p` -> `riscv64`): `make -j4`
- Host TUI (`x86_64`): `make rxsh-host`
- Every task must pass `make test` and `make -j4` before committing.

## 7. Reference Specs
- `docs/ROADMAP.md` — Active phased roadmap (WAAS Class Beta-0/1/2/3, Phase 4 RTK sidecar, 3-BVF attitude).
- `docs/PROTOCOL.md` — Unified binary wire & `.bin` disk log ICD (`l1if_proto.h`, `RFE_Header_t`, ports `16367`–`16370`, CRC-32Q).
