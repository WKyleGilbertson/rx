# L1IF Receiver (`rx`) — GPS L1 C/A & WAAS/SBAS Software Stack

Real-time GPS/SBAS baseband tracking and navigation software for the **L1IFCape** and **BeagleV-Fire** PolarFire SoC platform.

### Architecture
The receiver enforces a strict separation between deterministic 1 kHz baseband loop closure and asynchronous navigation processing, backed by a shared pure-C Hardware Abstraction Layer (`l1if_hal`):
* **`l1iftrkd` (Pure C Hard-RT Daemon):** Runs at `SCHED_FIFO` real-time priority, closing 8 parallel carrier/code tracking loops (PLL/FLL/DLL) on every 1 ms FPGA interrupt (`MS_IRQ`) via `/dev/spc` and publishing coherent `I/Q` correlator epochs over a lockless SPSC shared-memory ring buffer.
* **`rxsh` (Modular C++17 Navigation Engine & TUI):**
  * **Acquisition (`AcqEng` / `SearchManager`):** Hardware-accelerated UIO FFT parallel code-phase search with Almanac-targeted channel mining.
  * **Navigation & Integrity (`NavDecoder` / `WaasDecoder` / `ObsPreprocessor`):** IS-GPS-200 subframe decoding with DO-229E dual-copy ephemeris cross-verification, SBAS/WAAS Message Type 9/18/24/25 decoding, and pre-fit step detection.
  * **PVT & Time Discipline (`PvtSolver` / `NavEkf` / `l1if_hal`):** 8-state Extended Kalman Filter + Weighted Least Squares solver with Klobuchar/Saastamoinen atmospheric models, RAIM fault detection, `adjtimex()` kernel clock slewing, and hardware 1PPS alignment.
  * **Persistence & Interface (`EepromStorage` / `NvramStorage` / `NcursesDisplay`):** Hot/warm-start state persistence (MAX31343 RTC SRAM & 24CS256 EEPROM), UDP/NTRIP networking, and a 3-page `ncurses` terminal dashboard.

### Build & Run (BeagleV-Fire)
Requires `L1IFGW` FPGA gateware and the `spc.ko` kernel driver (`/dev/spc`) loaded:
```bash
make -j4
sudo ./start-trkd.sh
sudo ./rxsh
```
```
===========================================================================
                      rx — Software Layer & File Map
===========================================================================

 [Layer 3: PVT, EKF, Networking & UI — rxsh (C++17, 5 Hz PVT / 50 Hz UI)]
   src/rxsh.cpp                  Top-level executive & 1PPS/clock steering
   ├── PvtSolver.hpp/.cpp        WLS + 4-sigma RAIM FDE + EKF orchestrator
   │    ├── ObsPreprocessor.hpp  Coarse median, WAAS 1-ms snap, DO-229E wts
   │    ├── EphemerisMath.hpp/.cpp Keplerian orbits, Klobuchar, Saastamoinen
   │    ├── VelocitySolver.hpp   3D Doppler WLS & ENU velocity
   │    └── NavEkf.hpp           8-state EKF (pos, vel, clk bias/drift)
   ├── NetworkInterface.hpp/.cpp UDP 16368 (JSON), 16369 (Raw), 16367 (C2)
   └── NcursesDisplay.hpp        3-page TUI (Channels / PVT / Sky Map)
                               ▲
                               │ Observations & Decoded Ephemeris
 [Layer 2: Acquisition, Channels & Persistence — rxsh (C++17)]
   ├── SearchManager.hpp/.cpp    Open-sky (41-bin) & Almanac (1-bin) scans
   │    └── AcqEng.h/.cpp        16K Hardware FFT parallel code-phase search
   ├── ChannelManager.hpp/.cpp   Bit/symbol sync, 100s Hatch filter, evictions
   │    ├── NavDecoder.h/.cpp    IS-GPS-200 Subframes 1–5 + DO-229E verify
   │    └── WaasDecoder.hpp      500-sps Viterbi, CRC-24Q, MT 9 GEO ephemeris
   ├── ConstellationManager.hpp  Thread-safe GPS/WAAS ephemeris & almanac DB
   └── StartupManager / EepromStorage / NvramStorage (COLD..HOT boot)
                               ▲
                               │ /dev/shm/l1if_telemetry (Lockless SPSC)
 [Layer 1: Hard-RT 1 kHz Tracking Daemon — l1iftrkd (Pure C, SCHED_FIFO)]
   ├── src/l1iftrkd.c            1 ms /dev/spc read loop & zombie watchdog
   └── inc/trkchan.h / .c        FLL/Costas PLL/DLL, C/N0, authoritative PLI
                               ▲
                               │ Pure-C Hardware & IPC Contract
 [Layer 0: Shared Pure-C HAL & Core Library (linked by l1iftrkd & rxsh)]
   ├── inc/l1if_hal.h / .c       Single owner of /dev/spc, UIO FFT/Snap, I2C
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
