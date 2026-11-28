# L1IF Receiver (`rx`) — GPS L1 C/A & WAAS/SBAS Software Stack

Real-time GNSS baseband tracking and navigation software for the **L1IFCape** and **BeagleV-Fire** PolarFire SoC platform[cite: 19, 26].

### Architecture
The receiver enforces a strict separation between deterministic 1 kHz baseband loop closure and asynchronous navigation processing[cite: 19]:
* **`l1iftrkd` (Pure C Hard-RT Daemon):** Closes 8 parallel carrier/code tracking loops (PLL/FLL/DLL) on every 1 ms FPGA interrupt (`MS_IRQ`)[cite: 19, 23, 26] and publishes coherent `I/Q` correlator epochs over a lockless SPSC shared-memory ring buffer[cite: 19].
* **`rxsh` (Modular C++ Navigation Engine):**
  * **Acquisition (`AcqEng` / `SearchManager`):** Hardware-accelerated UIO FFT parallel code-phase search with Almanac-targeted single-bin channel mining[cite: 19, 24].
  * **Navigation & Integrity (`NavDecoder` / `WaasDecoder` / `ObsPreprocessor`):** IS-GPS-200 subframe decoding with DO-229E dual-copy ephemeris cross-verification, SBAS/WAAS Message Type 9/18/24/25 decoding, and pre-fit step detection[cite: 19, 24, 26].
  * **PVT & Time Discipline (`PvtSolver` / `NavEkf` / `l1if_hal`):** 8-state Extended Kalman Filter + Weighted Least Squares solver with Klobuchar/Saastamoinen atmospheric models, RAIM fault detection, `adjtimex()` kernel clock slewing, and hardware 1PPS alignment[cite: 19, 23, 24].

### Related Repositories
* **Hardware Cape (`L1IFCape`):** [git.navstargps.us/L1IFCape](https://git.navstargps.us/L1IFCape) ([GitHub](https://github.com/WKyleGilbertson/L1IFCape))
* **FPGA Gateware (`L1IFGW`):** [openbeagle.org/KG/L1IFGW](https://openbeagle.org/KG/L1IFGW)
* **Master Directory:** [git.navstargps.us](https://git.navstargps.us)

### Licensing
This software is licensed under **GPLv3** for open-source, academic, and personal use. Commercial licensing is available for closed-source product integration—contact `contact@navstargps.us`.
