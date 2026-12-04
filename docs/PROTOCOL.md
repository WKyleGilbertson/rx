# L1IFCape Binary Wire & Disk Log ICD (`inc/l1if_proto.h`)

All multi-byte integers and IEEE-754 floats are **little-endian, packed (`#pragma pack(push, 1)`)**.

## 1. Transport Framing & UDP Port Map

- **UDP Datagram:** `[RFE_Header_t (35 B) | Payload (payload_len B)]` (all packets fit single Ethernet MTU `< 1472 B`).
- **Disk Log (`.bin`):** `[RFE_Header_t (35 B) | Payload (payload_len B) | CRC-32Q (4 B)]` (`CRC-32Q` polynomial `0x814141AB`, MSB-first, init `0x00000000`, computed over `RFE_Header_t + Payload`).

| Port | Direction | Interface | Packet Types |
| :--- | :--- | :--- | :--- |
| `16367` | Inbound (C2) | Maintenance (MI) | `0x20` `CMD_CH_CTRL`, `0x21` `CMD_NCO_UPD`, `0x22` `CMD_ASCII`, `0x23` `REQ_QUERY` |
| `16368` | Outbound (NI) | Customer (NI) | `0x11` `PVT_JSON` (legacy), `0x12` `NAV_PVT_BIN` (5 Hz), `0x13` `SENSOR_STATUS` (1 Hz) |
| `16369` | Outbound (MI) | Maintenance (MI) | `0x10` `TRK_SNAP` (1 kHz on-demand correlator stream) |
| `16370` | Outbound (MI) | Maintenance (MI) | `0x14` `SYNC_OBS`, `0x15` `UI_CHANNELS`, `0x16` `RAW_NAV_FRAME`, `0x17` `SKY_MAP`, `0x18` `DEBUG_MSG` |

## 2. Common Header (`RFE_Header_t`, 35 Bytes)

| Offset | Type | Field | Description |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `pkt_type` | Packet type ID (`0x10`–`0x23`) |
| `1` | `uint32_t` | `fs_rate` | Sample clock rate (`16368000` Hz) |
| `5` | `uint32_t` | `unix_time` | UNIX UTC seconds at emission |
| `9` | `uint32_t` | `sample_tick` | Hardware millisecond/sample tick counter |
| `13` | `uint32_t` | `seq_num` | Monotonic per-stream sequence counter |
| `17` | `char[16]` | `dev_tag` | Null-terminated device tag (e.g. `BVF-L1IFCape`) |
| `33` | `uint16_t` | `payload_len` | Payload length in bytes (excludes header and CRC) |

## 3. Customer Port (NI — UDP `16368`)

### `0x12 NAV_PVT_BIN` (`l1if_nav_pvt_bin_t`, 124 Bytes, 5 Hz)
Live navigation solution, velocity, clock state, and DO-229E integrity metrics.

| Offset | Type | Field | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0` | `uint8_t` | `nav_state` | `0`=NO_FIX, `1`=DR, `2`=2D, `3`=3D_NOINT, `4`=RAIM, `5`=SBAS, `6`=SVERROR |
| `1` | `uint8_t` | `phase_of_flight` | DO-229E phase-of-flight code (`0`=En-Route default) |
| `2` | `uint16_t` | `valid_mask` | Bit 0:`TOF`, 1:`LLA`, 2:`ALT`, 3:`HVEL`, 4:`VVEL`, 5:`UTC`, 6:`HPL_FD`, 7:`HPL_SBAS`, 8:`VPL_SBAS` |
| `4` | `uint32_t` | `gps_week` | Full GPS week number |
| `8` | `double` | `rx_tow_sec` | Receiver Time-of-Week (seconds) |
| `16` | `double[3]` | `x_ecef`, `y_ecef`, `z_ecef` | WGS-84 ECEF position (m) |
| `40` | `double[3]` | `lat_deg`, `lon_deg`, `alt_m` | Geodetic latitude (deg), longitude (deg), HAE altitude (m) |
| `64` | `float[5]` | `v_east_mps`, `v_north_mps`, `v_up_mps`, `speed_mps`, `heading_deg` | ENU velocity (m/s), ground speed (m/s), true track (deg) |
| `84` | `double` | `clock_bias_m` | Receiver clock bias (m) |
| `92` | `float` | `clock_drift_ppb` | Receiver clock drift (ppb) |
| `96` | `float[6]` | `hdop`, `vdop`, `pdop`, `wsse`, `hpl_m`, `vpl_m` | DOPs, weighted sum of squared residuals, HPL/VPL (m) |
| `120` | `uint8_t[4]` | `num_sats`, `num_waas`, `reserved[2]` | SVs in fix, WAAS GEOs in fix, padding |

### `0x13 SENSOR_STATUS` (`l1if_sensor_status_t`, 68 Bytes, 1 Hz Always-On)
Built-In Test (BIT), latched boot provenance (`start_mode`), fault flags, and SW/DRV/GW GitCI versions. Emitted continuously at 1 Hz regardless of fix state.

| Offset | Type | Field | Units / Encoding |
| :--- | :--- | :--- | :--- |
| `0` | `uint64_t` | `epoch_counter_ms` | Monotonic 1 kHz tracking daemon epoch counter (ms) |
| `8` | `uint32_t` | `fault_mask` | Bit 0:`NO_WAAS`, 1:`LOW_SVS`, 2:`LOSS_POS`, 3:`OSC_DRIFT`, 4:`RTC_I2C`, 5:`ALM_INCOMP` |
| `12` | `uint8_t` | `start_mode` | Boot provenance: `0`=COLD, `1`=MILD, `2`=WARM, `3`=HOT |
| `13` | `uint8_t[7]` | `search_paradigm`, `is_scanning`, `search_ms`, `active_channels`, `almanac_count`, `pps_jammed`, `reserved` | Acquisition/channel/1PPS summary |
| `20` | `uint32_t` | `rtcm_frames_ok` | Valid RTCM frames received (reserved/sidecar) |
| `24` | `uint16_t[2]` | `last_rtcm_type`, `pad` | Last RTCM message type + padding |
| `28` | `char[12]` | `sw_git_ci` | `l1ifnavd` GitCI string |
| `40` | `char[12]` | `drv_git_ci` | `spc.ko` driver GitCI string |
| `52` | `char[16]` | `gw_git_ci` | FPGA gateware GitCI string |

## 4. Maintenance Port (MI — UDP `16370` & `16369`)

### `0x14 SYNC_OBS` (`l1if_sync_obs_t`, 344 Bytes, 5 Hz)
Synchronized per-SV observables for the external RTK sidecar and post-processing.
- Header: `gps_week` (`uint32_t`), `rx_tow_sec` (`double`), `clock_bias_m` (`double`), `num_svs` (`uint8_t`), `reserved[3]`.
- Per-SV entry (`l1if_sync_obs_sv_t`, 40 B x 8): `prn`, `flags` (Bit 0:`ADR_VALID`, 1:`CYC_SLIP`, 2:`HALF_CYC`, 3:`IS_SBAS`), `reserved`, `el_deg`, `az_deg`, `cn0_dbhz`, `lock_time_ms`, `pseudorange_m`, `carrier_phase_cycles` (unwrapped L1 ADR), `doppler_hz`.

### `0x15 UI_CHANNELS` (`l1if_ui_channels_t`, 464 Bytes, 5–10 Hz)
Per-channel tracker/decoder snapshot for thin `rxsh` Page 1.
- Header: `epoch_counter_ms` (`uint64_t`), `gps_week` (`uint32_t`), `num_channels` (`uint8_t`), `reserved[3]`.
- Per-channel entry (`l1if_ui_chan_t`, 56 B x 8): `ch_idx`, `prn`, `eph_locked`, `bit_synced`, `state_str[8]`, `sf_str[4]`, `cn0`, `pli`, `doppler`, `code_phase`, `i_prompt`, `q_prompt`, `smooth_mag`, `smooth_angle_deg`, `parity_pass`, `parity_fail`.

### `0x16 RAW_NAV_FRAME` (`l1if_raw_nav_frame_t`, 52 Bytes, Event-Driven)
Raw decoded GPS L1 C/A subframe (30 B / 300 bits) or WAAS 250-bit message (32 B) for external orbit/correction consumers.
- Fields: `prn` (`uint8_t`), `frame_len` (`uint8_t`), `reserved` (`uint16_t`), `rx_tow_sec` (`double`), `data[40]`.

### `0x17 SKY_MAP` (`l1if_sky_map_t`, 448 Bytes, On-Demand)
Predicted visible GPS + WAAS SVs sorted descending by `el_deg`, emitted on `0x23 REQ_QUERY` (`req_pkt_type=0x17`) or ASCII `SKYMAP`.
- Header: `gps_week` (`uint32_t`), `rx_tow_sec` (`double`), `num_svs` (`uint8_t`), `reserved[3]`.
- Per-SV entry (`l1if_sky_sv_t`, 12 B x 36): `prn`, `flags` (Bit 0:`HAS_ALM`, 1:`HAS_EPH`, 2:`IS_SBAS`, 3:`TRACKED`), `reserved`, `el_deg`, `az_deg`.

### `0x18 DEBUG_MSG` (`l1if_debug_msg_t`, 164 Bytes, Event-Driven)
TSIP `0x5F`-style binary-framed event/diagnostic text correlated by `RFE_Header_t`.
- Fields: `level` (`0`=INFO, `1`=WARN, `2`=ERROR, `3`=EVENT), `subsys` (`uint8_t`), `text_len` (`uint16_t`), `text[160]`.

## 5. Inbound C2 Commands (UDP `16367`)

- `0x22 CMD_ASCII`: Null-terminated ASCII command (`SCAN`, `DUMP`, `SEARCH_MS <n>`, `RAW ON|OFF`, `PURGE 1|2|3`, `SKYMAP`).
- `0x23 REQ_QUERY` (`l1if_req_query_t`, 4 B): `req_pkt_type` (`uint8_t`), `sub_id` (`uint8_t`), `flags` (`uint16_t`).
