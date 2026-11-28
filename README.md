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

### Related Repositories
* **Master Directory:** [git.navstargps.us](https://git.navstargps.us)
* **Hardware Cape (`L1IFCape`):** [Docs](https://git.navstargps.us/L1IFCape) | [GitHub](https://github.com/WKyleGilbertson/L1IFCape)
* **FPGA Gateware (`L1IFGW`):** [OpenBeagle](https://openbeagle.org/KG/L1IFGW)
* **SPC Kernel Driver (`spc`):** [Docs](https://git.navstargps.us/spc) | [GitHub](https://github.com/WKyleGilbertson/spc)

### Licensing
This software is licensed under **GPLv3** for open-source, academic, and personal use. Commercial licensing is available for closed-source or proprietary product integration without reciprocal open-source obligations—contact `contact@navstargps.us`.
