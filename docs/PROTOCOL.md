# L1IFCape Unified Binary Wire & Log Protocol (`l1if_proto.h`)

Canonical little-endian binary interface shared across UDP channels, `.bin` disk replay logs, and future RS-422 serial links.

---

## 1. Framing & Transport Rules

* **Inner Header (`RFE_Header_t`, 35 bytes, packed):**
  `pkt_type` (`uint8_t`), `fs_rate` (`uint32_t`), `unix_time` (`uint32_t`), `sample_tick` (`uint32_t`), `seq_num` (`uint32_t`), `dev_tag[16]` (24CS256 hardware serial), `payload_len` (`uint16_t`).
* **Byte Order:** Native little-endian (zero byte-swapping on RISC-V BeagleV-Fire and x86_64 hosts).
* **Transport Wrappers:**
  * **UDP:** `[RFE_Header_t | Payload]` (optional trailing `CRC-32Q` for application-layer integrity).
  * **Disk Logs (`.bin`):** Sequential `[RFE_Header_t | Payload | CRC-32Q]` records; `payload_len` enables fast `fseek` skipping across mixed-rate streams.
  * **RS-422 Serial:** `COBS([RFE_Header_t | Payload | CRC-32Q])` terminated by `0x00` (deterministic <= 1 byte overhead per 254 bytes, instant resync on `0x00`).

---

## 2. Packet ID & Channel Map (NI vs. MI Partition)

Separates **NI (Navigation & Integrity)** outputs from **MI (Maintenance, RTK, Remote UI, & Raw Replay)** streams.

| `pkt_type` | Name | Rate | Reference Lineage | Destination / Port |
| :--- | :--- | :--- | :--- | :--- |
| `0x01` / `0x03` | `USB_DATA` / `BVF_DATA` | 1 kHz | Existing L1IF | Raw baseband IF capture |
| `0x10` | `TRK_SNAP` | 1 kHz | `TrackingEpochSnapshot` | **MI:** UDP `16369` (on-demand) & `.bin` |
| `0x11` | `PVT_JSON` | 5 Hz | Existing JSON | **NI (Text):** UDP `16368` (legacy/web) |
| `0x12` | `NAV_PVT_BIN` | 5 Hz | NexNav `0x51` + `0x80` | **NI (Binary):** UDP `16368`, RS-422, `.bin` |
| `0x13` | `SENSOR_STATUS` | 1–5 Hz | NexNav `0x5E` + `0x77` | **NI (Binary):** UDP `16368`, RS-422, `.bin` |
| `0x14` | `SYNC_OBS` | 1–5 Hz | TSIP `0x6F 0x01` | **RTK / 3-BVF Attitude:** UDP `16370` & `.bin` |
| `0x15` | `UI_CHANNELS` | 5–10 Hz | TSIP `0x5C` + `rxsh` TUI | **Remote Shell:** UDP `16370` |
| `0x16` | `RAW_NAV_FRAME` | Event | `GWSS-MI` `0x5F 0x05` | **Replay / Level B Tests:** `.bin` & UDP `16370` |
| `0x20`–`0x25` | `C2_CMD` / `AID` | Async | Existing `0x20..22` + NexNav `0xB1` | **C2 RX:** UDP `16367` & RS-422 RX |

---

## 3. Core Payload Design Requirements

* **`NAV_PVT_BIN` (`0x12`):** Discrete `nav_state` (DR / 2D / 3D no-integrity / RAIM+Baro / RAIM-or-SBAS / SVERROR), 16-bit validity bitmask (TOF, LLA, Alt, H-Vel, V-Vel, UTC, `HPL_FD`, `HPL_SBAS`, `HFOM`, `HUL`, `VPL_FD`, `VPL_SBAS`, `VFOM`, `VUL`), `gps_week`, `rx_tow_sec`, ECEF/LLA position, ENU velocity, `clock_bias_m`, `clock_drift_ppb`, `WSSE`, `HDOP`/`VDOP`/`PDOP`, and `phase_of_flight`.
* **`SENSOR_STATUS` (`0x13`):** DO-229E fault bitfields (no valid WAAS > 4 s, < 4 WAAS-healthy SVs, inability to exclude within TTA, loss of position > 5 s, channel step error, oscillator drift > limit, RTC/EEPROM/RF fault, Almanac incomplete) plus SW/DRV/GW GitCI provenance.
* **`SYNC_OBS` (`0x14`):** `gps_week`, `rx_tow_sec`, `clock_bias_m`, `num_svs`, and per-SV: `prn`, `flags` (valid L1 carrier phase, cycle-slip, half-cycle ambiguity), `el_deg`, `az_deg`, `cn0_dbhz`, `lock_time_ms`, `pseudorange_m` (`double`), `carrier_phase_cycles` (`double`, unwrapped ADR), and `doppler_hz` (`float`). Sign convention: pseudorange increasing => carrier phase decreasing, Doppler negative.
* **`RAW_NAV_FRAME` (`0x16`):** `prn`, `rx_tow_sec`, `frame_len` (40 bytes for GPS subframe, 32 bytes for 250-bit WAAS frame), and raw payload bytes.
