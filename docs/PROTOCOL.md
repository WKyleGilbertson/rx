# L1IFCape GPS/WAAS Binary Wire & Disk Log ICD (`inc/l1if_proto.h`)

This document defines the binary wire and disk logging protocol for the L1IFCape L1 C/A **GPS and WAAS** receiver. All multi-byte integers and IEEE-754 floating-point fields are **little-endian, packed (`#pragma pack(push, 1)`)**.

## 1. Transport Framing & Port Map

- **UDP Datagram:** `[RFE_Header_t (35 B) | Payload (payload_len B)]` (all packets fit within a single Ethernet MTU `< 1472 B`).
- **Disk Log (`.bin`) & TCP Streams (`16367` `STREAM ON`, `16371` RTK):** `[RFE_Header_t (35 B) | Payload (payload_len B) | CRC-32Q (4 B)]` (`CRC-32Q` polynomial `0x814141AB`, MSB-first, init `0x00000000`, computed over `RFE_Header_t + Payload`).

| Port | Transport | Direction | Role | Packet Types |
| :--- | :--- | :--- | :--- | :--- |
| `16367` | TCP & UDP | Bidirectional (TCP) / Inbound (UDP) | **Command Port** | TCP: newline-delimited ASCII C2 (`OK`/`ERR` replies) + optional `STREAM ON\|OFF` CRC-32Q push (consumed by `rxsh`, `rxsh-gui`, and `l1ifrtkd --nav`); UDP: `0x20` `CMD_CH_CTRL`, `0x21` `CMD_NCO_UPD`, `0x22` `CMD_ASCII`, `0x23` `REQ_QUERY`, and raw unframed ASCII |
| `16368` | UDP Broadcast (+ Loopback) | Outbound | **Nav Port** | `0x11` `PVT_JSON` (legacy unframed JSON), `0x12` `NAV_PVT_BIN` (5 Hz), `0x13` `SENSOR_STATUS` (1 Hz), `0x19` `RTK_PVT` (1 Hz isolated RTK sidecar, broadcast + `127.0.0.1` loopback copy) |
| `16369` | UDP Broadcast | Outbound | **Accumulators Port** | `0x10` `TRK_SNAP` (1 kHz correlator accumulators, **off by default**, opt-in via `RAW ON`; excluded from TCP `STREAM ON`) |
| `16370` | UDP Broadcast | Outbound | **Obs/Maint Port** | `0x14` `SYNC_OBS`, `0x15` `UI_CHANNELS`, `0x16` `RAW_NAV_FRAME`, `0x17` `SKY_MAP`, `0x18` `DEBUG_MSG` |
| `16371` | TCP | Outbound (Stream) | **RTK TCP Stream Port** | `0x19` `RTK_PVT` (1 Hz isolated RTK sidecar, CRC-32Q framed 99 B records, max 4 concurrent clients; for routed/NAT clients unable to receive UDP `16368` broadcasts) |

*Design note:* Outbound telemetry ports (`16368`–`16370`) use UDP broadcast so multiple LAN consumers (`rxsh`, `rxsh-gui`, external RTK/post-processing clients, recorders) can subscribe without blocking `l1ifnavd`. The Command Port (`16367`) serves both non-blocking TCP (up to 4 concurrent clients, with synchronous `OK`/`ERR` replies and optional `STREAM ON` CRC-32Q binary push for routed links) and UDP (framed binary control packets or legacy ASCII datagrams). The RTK TCP Stream Port (`16371`, served exclusively by `l1ifrtkd`) mirrors framed `0x19 RTK_PVT` packets over non-blocking TCP for routed or NAT hosts (such as WSL2) without involving `l1ifnavd`.

## 2. Common Header (`RFE_Header_t`, 35 Bytes)

| Offset | Type | Field | Description |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `pkt_type` | Packet type ID (`0x10`–`0x19`, `0x20`–`0x23`) |
| `1` | `uint32_t` | `fs_rate` | Sample clock rate (`16368000` Hz) |
| `5` | `uint32_t` | `unix_time` | UNIX UTC seconds at emission |
| `9` | `uint32_t` | `sample_tick` | Hardware millisecond/sample tick counter (`(epoch_ms % 1000) * 16368`) |
| `13` | `uint32_t` | `seq_num` | Monotonic per-stream sequence counter |
| `17` | `char[16]` | `dev_tag` | Null-terminated device tag (24CS256 EEPROM serial, fallback `L1IF-BEAGLEV-01`; `rtkd:<8-char-hash>` on `0x19 RTK_PVT`) |
| `33` | `uint16_t` | `payload_len` | Payload length in bytes (excludes header and CRC) |

## 3. Nav Port (UDP `16368`)

### `0x11 PVT_JSON` (Legacy Unframed JSON, 5 Hz)
Reserved packet ID `0x11` in `inc/l1if_proto.h`; emitted on UDP `16368` as an unframed JSON object (`week`, `tow`, `lat`, `lon`, `alt`, `vn`, `ve`, `vu`, `clk_bias`, `drift_ppb`, `sats`, `rtcm_pkts`, `last_rtcm`) when a valid fix exists. New clients should consume `0x12 NAV_PVT_BIN`.

### `0x12 NAV_PVT_BIN` (`l1if_nav_pvt_bin_t`, 124 Bytes, 5 Hz)
Live GPS/WAAS navigation solution, ENU velocity, clock state, and DO-229E integrity metrics.

| Offset | Type | Field | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `nav_state` | `0`=NO_FIX, `1`=DR, `2`=2D, `3`=3D_NOINT, `4`=RAIM, `5`=SBAS/WAAS (`L1IF_NAV_STATE_SBAS`), `6`=SVERROR |
| `1` | `uint8_t` | `phase_of_flight` | DO-229E phase-of-flight code (`0`=En-Route default, `2`=LNAV Beta-1, `3`=LNAV/VNAV Beta-2, `4`=LPV / LPV-200 Beta-3) |
| `2` | `uint16_t` | `valid_mask` | Bit 0:`TOF`, 1:`LLA`, 2:`ALT`, 3:`HVEL`, 4:`VVEL`, 5:`UTC`, 6:`HPL_FD`, 7:`HPL_SBAS`, 8:`VPL_SBAS` |
| `4` | `uint32_t` | `gps_week` | Full GPS week number |
| `8` | `double` | `rx_tow_sec` | Receiver Time-of-Week (seconds) |
| `16` | `double[3]` | `x_ecef`, `y_ecef`, `z_ecef` | WGS-84 ECEF position (m) |
| `40` | `double[3]` | `lat_deg`, `lon_deg`, `alt_m` | Geodetic latitude (deg), longitude (deg), HAE altitude (m) |
| `64` | `float[5]` | `v_east_mps`, `v_north_mps`, `v_up_mps`, `speed_mps`, `heading_deg` | ENU velocity (m/s), ground speed (m/s), true track (deg) |
| `84` | `double` | `clock_bias_m` | Receiver clock bias (m) |
| `92` | `float` | `clock_drift_ppb` | Receiver clock drift (ppb) |
| `96` | `float[6]` | `hdop`, `vdop`, `pdop`, `wsse`, `hpl_m`, `vpl_m` | DOPs, weighted sum of squared residuals, HPL/VPL (m) |
| `120` | `uint8_t[4]` | `num_sats`, `num_waas`, `reserved[2]` | Total SVs in fix, WAAS GEOs in fix, padding |

### `0x13 SENSOR_STATUS` (`l1if_sensor_status_t`, 68 Bytes, 1 Hz Always-On)
Built-In Test (BIT), latched boot provenance (`start_mode`), fault flags, WAAS mode/correction count, and SW/DRV/GW GitCI versions. Emitted continuously at 1 Hz regardless of fix state.

| Offset | Type | Field | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0` | `uint64_t` | `epoch_counter_ms` | Monotonic 1 kHz tracking daemon epoch counter (ms) |
| `8` | `uint32_t` | `fault_mask` | Bit 0:`NO_WAAS`, 1:`LOW_SVS`, 2:`LOSS_POS`, 3:`OSC_DRIFT`, 4:`RTC_I2C`, 5:`ALM_INCOMP` |
| `12` | `uint8_t` | `start_mode` | Boot provenance (`StartMode`): `1`=COLD, `2`=MILD, `3`=WARM, `4`=HOT |
| `13` | `uint8_t[6]` | `search_paradigm`, `is_scanning`, `search_ms`, `active_channels`, `almanac_count`, `pps_jammed` | Acquisition (`search_paradigm`: `0`=OPEN_SKY_SCAN, `1`=ALMANAC_TARGETED), channel, and 1PPS summary |
| `19` | `uint8_t` | `waas_mode` | Active WAAS mode: `0`=OFF, `1`=BETA0, `2`=BETA1, `3`=BETA2, `4`=BETA3 |
| `20` | `uint32_t` | `rtcm_frames_ok` | Valid RTCM frames received (external RTK sidecar) |
| `24` | `uint16_t` | `last_rtcm_type` | Last RTCM message type |
| `26` | `uint8_t` | `waas_applied` | SVs receiving WAAS differential/PA corrections in current epoch (GPS in Beta-1; GPS + GEO in Beta-2/3) |
| `27` | `uint8_t` | `pad` | Alignment padding |
| `28` | `char[12]` | `sw_git_ci` | `l1ifnavd` GitCI string |
| `40` | `char[12]` | `drv_git_ci` | `spc.ko` driver GitCI string |
| `52` | `char[16]` | `gw_git_ci` | FPGA gateware GitCI string |

### `0x19 RTK_PVT` (`l1if_rtk_pvt_t`, 60 Bytes, 1 Hz Isolated Sidecar)
Published by the isolated Phase 4 RTK sidecar (`l1ifrtkd` / `l1ifrtkd-host`) on UDP `16368` and TCP `16371` without modifying the primary DO-229E navigation or 1PPS steering path.
- **Header Tag (`hdr.dev_tag`):** Formatted as `rtkd:<8-char-hash>` (null-terminated inside the 16-byte `dev_tag` field, e.g., `rtkd:08435e73`) for UDP datagrams, TCP `16371` stream records, and `.bin` records written via `--log` or client recording. Clients (`RxshLink` / `rxsh-gui`) extract the hash after `rtkd:` to display `RTKD GitCI`.
- **Transport Delivery & Client Deduplication:**
  - **UDP `16368`:** Broadcast to `--host` (default `255.255.255.255:16368`) plus an automatic `127.0.0.1:16368` loopback copy when `--host` is `255.255.255.255` so local host `rxsh-host`/`rxsh-gui` instances receive `0x19` alongside LAN listeners (`[RFE_Header_t (35 B) | l1if_rtk_pvt_t (60 B)]`, 95 B).
  - **TCP `16371` (`L1IF_PORT_RTK_TCP`):** Non-blocking TCP listener (`SO_REUSEADDR`, `MSG_NOSIGNAL`, max 4 concurrent clients, oldest evicted on 5th connection) streaming the exact same `RFE_Header_t` (`seq_num`, `dev_tag`) and `l1if_rtk_pvt_t` payload with trailing 4 B `CRC-32Q` (`[RFE_Header_t (35 B) | l1if_rtk_pvt_t (60 B) | CRC-32Q (4 B)]`, 99 B total) immediately upon connection without requiring any inbound command.
  - **Client Ingest (`RxshLink`):** When targeting a remote host (`beaglev.local` or IP, explicit or auto-discovered), `RxshLink` opens a non-blocking TCP connection to `<host>:16371` with quiet exponential reconnect backoff (`2s`→`30s` if `l1ifrtkd` is not running) alongside UDP `16368`. `RxshLink::ingest_rtk_frame()` validates `payload_len == 60`, deduplicates UDP broadcast/loopback and TCP `16371` copies carrying the same `hdr.seq_num` and payload within 500 ms, and writes accepted `0x19` frames into active client `.bin` recordings even while `l1ifnavd` telemetry arrives over TCP `16367` `STREAM ON`.
- **Rover Input Path:** `l1ifrtkd` ingests `0x14 SYNC_OBS` and `0x16 RAW_NAV_FRAME` either passively from UDP `16370` (on-board/same-LAN) or over TCP `16367` by sending `STREAM ON\n` when invoked with `--nav <host>` (verifying CRC-32Q on each incoming TCP frame).
- **Python Wire/Log Mirror (`tools/l1if_proto.py`):** Exact struct mirror `FMT_RTK_PVT = "<BBBBHH4d5f"` (60 B), `RTK_STATE_NAMES = {0: "NONE", 1: "FLOAT", 2: "FIXED"}`, `decode_payload(PKT_TYPE_RTK_PVT, payload)`, and `pack_bin_record()`, verified with CRC-32Q round-trip and bit-flip tests in `python3 tools/l1if_proto.py`.

| Offset | Type | Field | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `rtk_state` | `0`=`L1IF_RTK_STATE_NONE`, `1`=`L1IF_RTK_STATE_FLOAT`, `2`=`L1IF_RTK_STATE_FIXED` |
| `1` | `uint8_t` | `num_common_sv` | Common GPS L1 C/A SVs in double-difference solution |
| `2` | `uint8_t` | `ref_prn` | Double-difference reference GPS PRN (`1..32`) |
| `3` | `uint8_t` | `reserved` | Alignment padding |
| `4` | `uint16_t` | `base_stid` | RTCMv3 reference station ID (DF003) |
| `6` | `uint16_t` | `base_age_ms` | Absolute rover-to-base epoch time delta `\|rover_tow - base_tow\|` (ms) |
| `8` | `double` | `tow_sec` | GPS Time-of-Week (s) |
| `16` | `double` | `lat_deg` | WGS-84 latitude (deg) |
| `24` | `double` | `lon_deg` | WGS-84 longitude (deg) |
| `32` | `double` | `alt_m` | WGS-84 ellipsoidal height (m) |
| `40` | `float` | `enu_e_m` | Baseline East relative to base ARP (m) |
| `44` | `float` | `enu_n_m` | Baseline North relative to base ARP (m) |
| `48` | `float` | `enu_u_m` | Baseline Up relative to base ARP (m) |
| `52` | `float` | `ratio` | LAMBDA integer ambiguity ratio test (`d2 / d1`) |
| `56` | `float` | `sigma_3d_m` | 3D position sigma (fixed sigma when `FIXED`, float sigma otherwise) (m) |

## 4. Accumulators Port (UDP `16369`)

### `0x10 TRK_SNAP` (`TrackingEpochSnapshot`, 592 Bytes, 1 kHz On-Demand)
Complete 8-channel hardware correlator and tracking-loop dump (`inc/tracking_ipc.h`, naturally aligned C struct, 592 B total including 4 B trailing struct alignment pad). **Disabled by default** to minimize network load; toggle on/off via `RAW ON` / `RAW OFF` on the Command Port.

**Epoch Header (12 Bytes):**
| Offset | Type | Field | Description |
| :--- | :--- | :--- | :--- |
| `0` | `uint64_t` | `epoch_counter_ms` | Monotonic 1 ms hardware epoch counter |
| `8` | `uint32_t` | `raw_timestamp` | Raw hardware timestamp snapshot |
| `12` | `ChannelObservables[8]` | `channels` | 8 x 72 B per-channel correlator & loop records (`12..587`), followed by 4 B struct tail pad (`588..591`) |

**Per-Channel Record (`ChannelObservables`, 72 Bytes, naturally aligned):**
| Offset | Type | Field | Description |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `prn` | Assigned PRN (`1..32` GPS, `120..158` WAAS, `0` idle) |
| `1` | `uint8_t` | `state` | `0=IDLE`, `1=SEARCHING`, `2=PULL_IN`, `3=WIDE_TRACKING`, `4=NARROW_TRACKING`, `5=LOSS_OF_LOCK` |
| `2` | `uint8_t` | `spacing` | Active correlator E-L half-spacing in sample clocks (`1..8` at 16 clocks/chip; `0` idle/legacy; updated live via `SPC_IOC_CONFIG_CH` / `SPC_STROBE_CONFIG`) |
| `3` | `uint8_t` | `nms` | Active software coherent PDI selector (`0=1ms`, `1=2ms`, `2=5ms`, `3=10ms` GPS; SBAS always clamped to `0=1ms`; FPGA hardware stays permanently at `cfg.nms=0` 1 ms dumps) |
| `4` | `int32_t[2]` | `i_prompt`, `q_prompt` | 24-bit signed Prompt arm I/Q accumulators (sign-extended) |
| `12` | `int32_t[2]` | `i_early`, `q_early` | 24-bit signed Early arm I/Q accumulators |
| `20` | `int32_t[2]` | `i_late`, `q_late` | 24-bit signed Late arm I/Q accumulators |
| `28` | `int32_t[2]` | `i_noise`, `q_noise` | 24-bit signed Noise / Very-Early arm I/Q accumulators |
| `36` | `uint32_t` | `carrier_phase` | Raw 32-bit hardware Carrier NCO phase word |
| `40` | `uint16_t` | `epoch_idx` | Fractional sample/code phase counter (`0..16367`, divide by 16 for chips) |
| `42` | `uint8_t` | `epoch_cnt` | 2-bit C/A epoch rollover counter (`0..3`) |
| `43` | `uint8_t` | `data_ready` | Software coherent PDI window completion flag (`1=PDI updated`, `0=sub-epoch`; 1 ms raw accumulators always valid) |
| `44` | `float` | `c_n0_db_hz` | Estimated $C/N_0$ (dB-Hz) |
| `48` | `float` | `pli` | Authoritative Phase Lock Indicator (`-1.0..+1.0`) |
| `52` | `float` | `doppler_hz` | Tracked carrier Doppler (Hz) |
| `56` | `uint32_t` | `tracked_ms` | Continuous tracking duration (ms) |
| `60` | `uint32_t` | `assign_seq` | Monotonic channel assignment sequence counter |
| `64` | `uint32_t` | `carr_dphase` | Active 32-bit Carrier NCO frequency control word |
| `68` | `uint32_t` | `code_dphase` | Active 32-bit Code NCO frequency control word |

## 5. Obs/Maint Port (UDP `16370`)

### `0x14 SYNC_OBS` (`l1if_sync_obs_t`, 344 Bytes, 5 Hz)
Synchronized per-SV observables for off-board RTK, thin clients, and post-processing.
- Header: `gps_week` (`uint32_t`), `rx_tow_sec` (`double`), `clock_bias_m` (`double`), `num_svs` (`uint8_t`), `reserved[3]`.
- Per-SV entry (`l1if_sync_obs_sv_t`, 40 B x 8): `prn`, `flags` (Bit 0:`ADR_VALID`, 1:`CYC_SLIP`, 2:`HALF_CYC`, 3:`IS_SBAS`, 4:`L1IF_OBS_FLAG_USED_IN_PVT`), `reserved`, `el_deg`, `az_deg`, `cn0_dbhz`, `lock_time_ms`, `pseudorange_m`, `carrier_phase_cycles` (unwrapped L1 ADR), `doppler_hz`.
- *Client note:* `rxsh` populates its Page 1 `InFix:` / `Trkd/Wait:` satellite lists and green row highlighting directly from the authoritative `L1IF_OBS_FLAG_USED_IN_PVT` (`1U << 4`) flag in `0x14 SYNC_OBS`.

### `0x15 UI_CHANNELS` (`l1if_ui_channels_t`, 464 Bytes, 5–10 Hz)
Per-channel tracker/decoder snapshot for remote `rxsh` and `rxsh-gui` consoles.
- Header: `epoch_counter_ms` (`uint64_t`), `gps_week` (`uint32_t`), `num_channels` (`uint8_t`), `reserved[3]`.
- Per-channel entry (`l1if_ui_chan_t`, 56 B x 8): `ch_idx`, `prn`, `eph_locked`, `bit_synced`, `state_str[8]`, `sf_str[4]`, `cn0`, `pli`, `doppler`, `code_phase`, `i_prompt`, `q_prompt`, `smooth_mag`, `smooth_angle_deg`, `parity_pass`, `parity_fail`.

### `0x16 RAW_NAV_FRAME` (`l1if_raw_nav_frame_t`, 52 Bytes, Event-Driven)
Raw decoded GPS L1 C/A subframe (30 B / 300 bits) or WAAS 250-bit message (32 B) for off-board orbit/correction consumers.
- Fields: `prn` (`uint8_t`), `frame_len` (`uint8_t`), `reserved` (`uint16_t`), `rx_tow_sec` (`double`), `data[40]`.

### `0x17 SKY_MAP` (`l1if_sky_map_t`, 736 Bytes, On-Demand)
Predicted visible GPS and WAAS SVs sorted descending by `el_deg`, emitted in response to `0x23 REQ_QUERY` (`req_pkt_type=0x17`) or ASCII `SKYMAP`.
- Header: `gps_week` (`uint32_t`), `rx_tow_sec` (`double`), `num_svs` (`uint8_t`), `reserved[3]`.
- Per-SV entry (`l1if_sky_sv_t`, 20 B x 36): `prn`, `flags` (Bit 0:`HAS_ALM`, 1:`HAS_EPH`, 2:`IS_SBAS`, 3:`TRACKED`, 4:`HAS_PCS`), `pcs_scope` (`0`=S0, `1`=S1, `2`=S2 when `HAS_PCS` set), `reserved`, `el_deg`, `az_deg`, `pcs_doppler_hz` (Hz), `pcs_snr` (linear PCS peak-to-noise ratio, not dB-Hz C/N0).

### `0x18 DEBUG_MSG` (`l1if_debug_msg_t`, 164 Bytes, Event-Driven)
Binary-framed event and diagnostic text correlated by `RFE_Header_t`.
- Fields: `level` (`0`=INFO, `1`=WARN, `2`=ERROR, `3`=EVENT), `subsys` (`uint8_t`), `text_len` (`uint16_t`), `text[160]`.

## 6. Command Port (TCP & UDP `16367`)

### Transport Behavior
- **TCP `16367` (Primary C2 & Optional Telemetry Push):** Non-blocking listener accepting up to 4 concurrent clients (oldest evicted on 5th connection). Clients send newline-delimited (`\n`) ASCII commands (`\r`, trailing spaces/tabs stripped). Replies are newline-terminated `OK ...` or `ERR ...` lines; when `STREAM ON` is active on a client (used by `rxsh`, `rxsh-gui`, and `l1ifrtkd --nav`), `l1ifnavd` pushes `[RFE_Header_t | Payload | CRC-32Q]` frames (all telemetry except `0x10 TRK_SNAP`) over that TCP socket and encapsulates C2 replies inside `0x18 DEBUG_MSG` (`level=3`) frames.
- **UDP `16367` (Binary Control & Fire-and-Forget ASCII):** Accepts `[RFE_Header_t | Payload]` datagrams for packet types `0x20`–`0x23`, plus raw unframed ASCII command datagrams (no reply socket).

### Binary Inbound Packet Types (UDP `16367`)
- `0x20 CMD_CH_CTRL`: Binary channel assignment/disable (`ChannelControlCommand`).
- `0x21 CMD_NCO_UPD`: Direct carrier/code NCO update (`channel_nco_update_t`).
- `0x22 CMD_ASCII`: Framed ASCII C2 command string (`payload_len` bytes, dispatched to `NavEngine::handle_c2_command`).
- `0x23 REQ_QUERY` (`l1if_req_query_t`, 4 B): On-demand packet request (`req_pkt_type`, `sub_id`, `flags`; `req_pkt_type=0x17` triggers `SKYMAP`).

### ASCII C2 Commands (`src/NavEngineC2.cpp` & `src/NetworkInterface.cpp`)
Unknown commands return `ERR UNKNOWN <cmd>`.

| Command | Action | TCP Reply |
| :--- | :--- | :--- |
| `WAAS` / `WAAS STATUS` | Query active WAAS mode and `WaasCorrections` summary | `OK WAAS <OFF\|BETA0\|BETA1\|BETA2\|BETA3> \| geos=... mt1=... fast=... ltc=... ltc_svs=... mt10=... mt18_b=... mt26=... mt27=... mt28=... applied=...` |
| `WAAS OFF` | Disable WAAS channels/corrections (8 GPS / 0 WAAS) | `OK WAAS OFF` |
| `WAAS BETA0` | Enable WAAS ranging fallback (7 GPS / 1 WAAS) | `OK WAAS BETA0` |
| `WAAS BETA1` | Enable WAAS Class Beta-1 differential corrections (6 GPS / 2 WAAS) | `OK WAAS BETA1` |
| `WAAS BETA2` | Enable WAAS Class Beta-2 LNAV/VNAV vertical integrity + DO-229E GEO ranging (6 GPS / 2 WAAS, HAL=556 m, VAL=50 m) | `OK WAAS BETA2` |
| `WAAS BETA3` | Enable WAAS Class Beta-3 LPV / LPV-200 precision approach integrity + DO-229E GEO ranging (6 GPS / 2 WAAS, HAL=40 m, VAL=35 m, automatic fail-down to LNAV/VNAV / LNAV) | `OK WAAS BETA3` |
| `BINLOG ON` | Open local `/tmp/l1if/nav_*.bin` session | `OK BINLOG ON <path>` / `ERR BINLOG OPEN` |
| `BINLOG OFF` | Close local `.bin` session | `OK BINLOG OFF` |
| `DBGLOG ON` / `DBGLOG OFF` | Enable/disable local text `nav_debug.log` | `OK DBGLOG ON` / `OK DBGLOG OFF` |
| `VERSION` | Emit `0x18 DEBUG_MSG` (`level=1`, `subsys=0`) with `NAVD`/`TRKD`/`DRV`/`GW` GitCI revs | `OK [+] Stack Revs: NAVD:<ci> \| TRKD:<ci> \| DRV:<ci> \| GW:<ci>` |
| `SKYMAP` | Broadcast `0x17 SKY_MAP` on Obs/Maint Port | `OK SKYMAP` |
| `SCAN` | Trigger open-sky FFT acquisition scan | `OK SCAN` |
| `SEARCH_MS` | Cycle coherent acquisition integration window (no argument) | `OK SEARCH_MS` |
| `RAW ON` / `RAW OFF` | Enable/disable 1 kHz `0x10 TRK_SNAP` broadcast on UDP `16369` | `OK RAW ON` / `OK RAW OFF` |
| `DUMP` | Send `SIGUSR1` to `l1iftrkd` for 1000-epoch channel CSV dump | `OK DUMP` |
| `PURGE 1` / `2` / `3` | Wipe EEPROM ephemeris (`1`→WARM), +almanac (`2`→MILD), +NVRAM (`3`→COLD) | `OK PURGE 1` / `2` / `3` |
| `STREAM ON` / `STREAM OFF` | *(TCP `16367` only)* Enable/disable CRC-32Q binary telemetry push over TCP | *(switches to binary frames)* / `OK STREAM OFF` |
