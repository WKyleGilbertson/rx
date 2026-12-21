#!/usr/bin/env python3
"""L1IFCape Unified Binary Wire & Disk Log Protocol (exact mirror of inc/l1if_proto.h)."""

import struct
import time
from dataclasses import dataclass
from typing import Dict, Iterator, List, Optional, Tuple

PORT_C2_CMD   = 16367
PORT_PVT_NI   = 16368
PORT_RAW_SNAP = 16369
PORT_MI_OBS   = 16370
PORT_RTK_TCP  = 16371

PKT_TYPE_TRK_SNAP      = 0x10
PKT_TYPE_PVT_JSON      = 0x11
PKT_TYPE_NAV_PVT_BIN   = 0x12
PKT_TYPE_SENSOR_STATUS = 0x13
PKT_TYPE_SYNC_OBS      = 0x14
PKT_TYPE_UI_CHANNELS   = 0x15
PKT_TYPE_RAW_NAV_FRAME = 0x16
PKT_TYPE_SKY_MAP       = 0x17
PKT_TYPE_DEBUG_MSG     = 0x18
PKT_TYPE_RTK_PVT       = 0x19
PKT_TYPE_CMD_CH_CTRL   = 0x20
PKT_TYPE_CMD_NCO_UPD   = 0x21
PKT_TYPE_CMD_ASCII     = 0x22
PKT_TYPE_REQ_QUERY     = 0x23

NAV_STATE_NAMES = {
    0: "NO_FIX", 1: "DR", 2: "2D", 3: "3D_NOINT",
    4: "RAIM", 5: "SBAS", 6: "SVERROR",
}
START_MODE_NAMES = {0: "COLD", 1: "MILD", 2: "WARM", 3: "HOT"}
DBG_LEVEL_NAMES  = {0: "INFO", 1: "WARN", 2: "ERR", 3: "EVT"}
RTK_STATE_NAMES  = {0: "NONE", 1: "FLOAT", 2: "FIXED"}

OBS_FLAG_ADR_VALID   = 1 << 0
OBS_FLAG_CYC_SLIP    = 1 << 1
OBS_FLAG_HALF_CYC    = 1 << 2
OBS_FLAG_IS_WAAS     = 1 << 3
OBS_FLAG_USED_IN_PVT = 1 << 4

SKY_FLAG_HAS_ALM = 1 << 0
SKY_FLAG_HAS_EPH = 1 << 1
SKY_FLAG_IS_SBAS = 1 << 2
SKY_FLAG_TRACKED = 1 << 3
SKY_FLAG_HAS_PCS = 1 << 4

# Struct formats (little-endian, packed)
FMT_HDR        = "<BIIII16sH"          # 35 B
FMT_NAV_PVT    = "<BBHI7d5fd7f2B2x"    # 124 B
FMT_STATUS     = "<QI8BI2H12s12s16s"   # 68 B
FMT_OBS_HDR    = "<IddB3x"             # 24 B
FMT_OBS_SV     = "<BBH3fI2df"          # 40 B (x8 = 320 B -> 344 B)
FMT_UI_HDR     = "<QIB3x"              # 16 B
FMT_UI_CH      = "<4B8s4s3fd2i2f2H"    # 56 B (x8 = 448 B -> 464 B)
FMT_RAW_NAV    = "<BBHd40s"            # 52 B
FMT_SKY_HDR    = "<IdB3x"              # 16 B
FMT_SKY_SV     = "<BBBB4f"             # 20 B (x36 = 720 B -> 736 B)
FMT_TRK_HDR    = "<QI"                 # 12 B (+ 8x72 B + 4 B pad = 592 B)
FMT_TRK_CH     = "<4B8iIH2B3f4I"       # 72 B (prn,state,spacing,nms,8xi32,u32,u16,epoch_cnt,data_ready,3xf,4xu32)
FMT_DEBUG_MSG  = "<BBH160s"            # 164 B
FMT_RTK_PVT    = "<BBBBHH4d5f"         # 60 B
FMT_REQ_QUERY  = "<BBH"                # 4 B

HDR_SIZE = struct.calcsize(FMT_HDR)
EXPECTED_SIZES: Dict[int, int] = {
    PKT_TYPE_NAV_PVT_BIN:   struct.calcsize(FMT_NAV_PVT),
    PKT_TYPE_SENSOR_STATUS: struct.calcsize(FMT_STATUS),
    PKT_TYPE_SYNC_OBS:      struct.calcsize(FMT_OBS_HDR) + 8 * struct.calcsize(FMT_OBS_SV),
    PKT_TYPE_UI_CHANNELS:   struct.calcsize(FMT_UI_HDR) + 8 * struct.calcsize(FMT_UI_CH),
    PKT_TYPE_RAW_NAV_FRAME: struct.calcsize(FMT_RAW_NAV),
    PKT_TYPE_SKY_MAP:       struct.calcsize(FMT_SKY_HDR) + 36 * struct.calcsize(FMT_SKY_SV),
    PKT_TYPE_DEBUG_MSG:     struct.calcsize(FMT_DEBUG_MSG),
    PKT_TYPE_RTK_PVT:       struct.calcsize(FMT_RTK_PVT),
    PKT_TYPE_REQ_QUERY:     struct.calcsize(FMT_REQ_QUERY),
}

# Precomputed CRC-32Q lookup table (poly 0x814141AB, MSB-first, init 0)
_CRC32Q_TABLE: List[int] = []
for _i in range(256):
    _c = _i << 24
    for _ in range(8):
        _c = ((_c << 1) ^ 0x814141AB) & 0xFFFFFFFF if (_c & 0x80000000) else ((_c << 1) & 0xFFFFFFFF)
    _CRC32Q_TABLE.append(_c)


def crc32q(data: bytes) -> int:
    crc = 0
    tbl = _CRC32Q_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFFFFFF) ^ tbl[((crc >> 24) ^ b) & 0xFF]
    return crc


def _cstr(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("ascii", errors="replace")


@dataclass
class RfeHeader:
    pkt_type: int
    fs_rate: int
    unix_time: int
    sample_tick: int
    seq_num: int
    dev_tag: str
    payload_len: int


def unpack_header(buf: bytes) -> RfeHeader:
    t, fs, ut, st, seq, tag, plen = struct.unpack_from(FMT_HDR, buf, 0)
    return RfeHeader(t, fs, ut, st, seq, _cstr(tag), plen)


def pack_header(pkt_type: int, payload_len: int, seq_num: int = 0,
                sample_tick: int = 0, dev_tag: str = "L1IF-CLIENT") -> bytes:
    tag_b = dev_tag.encode("ascii")[:16].ljust(16, b"\x00")
    return struct.pack(FMT_HDR, pkt_type, 16368000, int(time.time()),
                       sample_tick & 0xFFFFFFFF, seq_num & 0xFFFFFFFF, tag_b, payload_len)


def pack_c2_ascii(cmd: str, seq_num: int = 0) -> bytes:
    payload = cmd.encode("ascii")
    return pack_header(PKT_TYPE_CMD_ASCII, len(payload), seq_num=seq_num) + payload


def pack_req_query(req_pkt_type: int, sub_id: int = 0, flags: int = 0, seq_num: int = 0) -> bytes:
    payload = struct.pack(FMT_REQ_QUERY, req_pkt_type, sub_id, flags)
    return pack_header(PKT_TYPE_REQ_QUERY, len(payload), seq_num=seq_num) + payload


def pack_bin_record(pkt_type: int, payload: bytes, seq_num: int = 0,
                    unix_time: Optional[int] = None, sample_tick: int = 0,
                    dev_tag: str = "L1IF-CLIENT") -> bytes:
    tag_b = dev_tag.encode("ascii")[:16].ljust(16, b"\x00")
    ut = int(time.time()) if unix_time is None else int(unix_time)
    hdr = struct.pack(FMT_HDR, pkt_type, 16368000, ut & 0xFFFFFFFF,
                      sample_tick & 0xFFFFFFFF, seq_num & 0xFFFFFFFF, tag_b, len(payload))
    frame = hdr + payload
    return frame + struct.pack("<I", crc32q(frame))


def decode_payload(pkt_type: int, payload: bytes) -> Optional[dict]:
    if pkt_type == PKT_TYPE_NAV_PVT_BIN and len(payload) == EXPECTED_SIZES[pkt_type]:
        v = struct.unpack(FMT_NAV_PVT, payload)
        return {
            "nav_state": v[0], "phase_of_flight": v[1], "valid_mask": v[2],
            "gps_week": v[3], "rx_tow_sec": v[4],
            "x_ecef": v[5], "y_ecef": v[6], "z_ecef": v[7],
            "lat_deg": v[8], "lon_deg": v[9], "alt_m": v[10],
            "v_east_mps": v[11], "v_north_mps": v[12], "v_up_mps": v[13],
            "speed_mps": v[14], "heading_deg": v[15],
            "clock_bias_m": v[16], "clock_drift_ppb": v[17],
            "hdop": v[18], "vdop": v[19], "pdop": v[20],
            "wsse": v[21], "hpl_m": v[22], "vpl_m": v[23],
            "num_sats": v[24], "num_waas": v[25],
        }
    if pkt_type == PKT_TYPE_SENSOR_STATUS and len(payload) == EXPECTED_SIZES[pkt_type]:
        v = struct.unpack(FMT_STATUS, payload)
        return {
            "epoch_counter_ms": v[0], "fault_mask": v[1],
            "start_mode": v[2], "search_paradigm": v[3],
            "is_scanning": v[4], "search_ms": v[5],
            "active_channels": v[6], "almanac_count": v[7],
            "pps_jammed": v[8],
            "rtcm_frames_ok": v[10], "last_rtcm_type": v[11],
            "sw_git_ci": _cstr(v[13]), "drv_git_ci": _cstr(v[14]), "gw_git_ci": _cstr(v[15]),
        }
    if pkt_type == PKT_TYPE_SYNC_OBS and len(payload) == EXPECTED_SIZES[pkt_type]:
        week, tow, clk_bias, num_svs = struct.unpack_from(FMT_OBS_HDR, payload, 0)
        off = struct.calcsize(FMT_OBS_HDR)
        sz = struct.calcsize(FMT_OBS_SV)
        svs = []
        for i in range(min(num_svs, 8)):
            s = struct.unpack_from(FMT_OBS_SV, payload, off + i * sz)
            svs.append({
                "prn": s[0], "flags": s[1], "el_deg": s[3], "az_deg": s[4],
                "cn0_dbhz": s[5], "lock_time_ms": s[6],
                "pseudorange_m": s[7], "carrier_phase_cycles": s[8], "doppler_hz": s[9],
            })
        return {"gps_week": week, "rx_tow_sec": tow, "clock_bias_m": clk_bias, "svs": svs}
    if pkt_type == PKT_TYPE_UI_CHANNELS and len(payload) == EXPECTED_SIZES[pkt_type]:
        epoch_ms, week, num_ch = struct.unpack_from(FMT_UI_HDR, payload, 0)
        off = struct.calcsize(FMT_UI_HDR)
        sz = struct.calcsize(FMT_UI_CH)
        chans = []
        for i in range(min(num_ch, 8)):
            c = struct.unpack_from(FMT_UI_CH, payload, off + i * sz)
            chans.append({
                "ch_idx": c[0], "prn": c[1], "eph_locked": bool(c[2]), "bit_synced": bool(c[3]),
                "state_str": _cstr(c[4]).strip(), "sf_str": _cstr(c[5]).strip(),
                "cn0": c[6], "pli": c[7], "doppler": c[8], "code_phase": c[9],
                "i_prompt": c[10], "q_prompt": c[11],
                "smooth_mag": c[12], "smooth_angle_deg": c[13],
                "parity_pass": c[14], "parity_fail": c[15],
            })
        return {"epoch_counter_ms": epoch_ms, "gps_week": week, "channels": chans}
    if pkt_type == PKT_TYPE_RAW_NAV_FRAME and len(payload) == EXPECTED_SIZES[pkt_type]:
        prn, flen, _, tow, data = struct.unpack(FMT_RAW_NAV, payload)
        return {"prn": prn, "frame_len": flen, "rx_tow_sec": tow, "data": data[:flen]}
    if pkt_type == PKT_TYPE_SKY_MAP and len(payload) == EXPECTED_SIZES[pkt_type]:
        week, tow, num_svs = struct.unpack_from(FMT_SKY_HDR, payload, 0)
        off = struct.calcsize(FMT_SKY_HDR)
        sz = struct.calcsize(FMT_SKY_SV)
        svs = []
        for i in range(min(num_svs, 36)):
            prn, flags, pcs_scope, _, el, az, pcs_dop, pcs_snr = struct.unpack_from(FMT_SKY_SV, payload, off + i * sz)
            svs.append({
                "prn": prn, "flags": flags, "pcs_scope": pcs_scope,
                "el_deg": el, "az_deg": az,
                "pcs_doppler_hz": pcs_dop, "pcs_snr": pcs_snr,
            })
        return {"gps_week": week, "rx_tow_sec": tow, "svs": svs}
    if pkt_type == PKT_TYPE_DEBUG_MSG and len(payload) == EXPECTED_SIZES[pkt_type]:
        level, subsys, tlen, raw = struct.unpack(FMT_DEBUG_MSG, payload)
        return {"level": level, "subsys": subsys, "text": _cstr(raw[:min(tlen, 160)])}
    if pkt_type == PKT_TYPE_RTK_PVT and len(payload) == EXPECTED_SIZES[pkt_type]:
        v = struct.unpack(FMT_RTK_PVT, payload)
        return {
            "rtk_state": v[0], "num_common_sv": v[1], "ref_prn": v[2],
            "base_stid": v[4], "base_age_ms": v[5],
            "tow_sec": v[6], "lat_deg": v[7], "lon_deg": v[8], "alt_m": v[9],
            "enu_e_m": v[10], "enu_n_m": v[11], "enu_u_m": v[12],
            "ratio": v[13], "sigma_3d_m": v[14],
        }
    return None


def iter_bin_bytes(data: bytes, stats: Optional[dict] = None) -> Iterator[Tuple[RfeHeader, bytes]]:
    """Iterate CRC-32Q verified records from a .bin buffer with sliding-offset mid-file resync."""
    n = len(data)
    pos = 0
    resync_bytes = 0
    resync_events = 0
    records = 0
    in_resync = False

    while pos + HDR_SIZE + 4 <= n:
        pkt_type = data[pos]
        exp_len = EXPECTED_SIZES.get(pkt_type)
        if exp_len is not None:
            plen = struct.unpack_from("<H", data, pos + 33)[0]
            frame_end = pos + HDR_SIZE + plen + 4
            if plen == exp_len and frame_end <= n:
                rec = data[pos:pos + HDR_SIZE + plen]
                rx_crc = struct.unpack_from("<I", data, pos + HDR_SIZE + plen)[0]
                if crc32q(rec) == rx_crc:
                    hdr = unpack_header(rec)
                    payload = rec[HDR_SIZE:]
                    pos = frame_end
                    records += 1
                    in_resync = False
                    yield hdr, payload
                    continue
        if not in_resync:
            resync_events += 1
            in_resync = True
        resync_bytes += 1
        pos += 1

    if stats is not None:
        stats["records"] = records
        stats["resync_events"] = resync_events
        stats["resync_bytes"] = resync_bytes


def iter_bin_file(path: str, stats: Optional[dict] = None, pkt_types=None) -> Iterator[Tuple[RfeHeader, bytes]]:
    with open(path, "rb") as f:
        data = f.read()
    if pkt_types is None:
        yield from iter_bin_bytes(data, stats=stats)
        return

    n = len(data)
    pos = 0
    resync_bytes = 0
    resync_events = 0
    records = 0
    in_resync = False

    while pos + HDR_SIZE + 4 <= n:
        pkt_type = data[pos]
        exp_len = EXPECTED_SIZES.get(pkt_type)
        if exp_len is not None:
            plen = struct.unpack_from("<H", data, pos + 33)[0]
            frame_end = pos + HDR_SIZE + plen + 4
            if plen == exp_len and frame_end <= n:
                if pkt_type not in pkt_types and (frame_end == n or data[frame_end] in EXPECTED_SIZES):
                    pos = frame_end
                    records += 1
                    in_resync = False
                    continue
                rec = data[pos:pos + HDR_SIZE + plen]
                rx_crc = struct.unpack_from("<I", data, pos + HDR_SIZE + plen)[0]
                if crc32q(rec) == rx_crc:
                    pos = frame_end
                    records += 1
                    in_resync = False
                    if pkt_type in pkt_types:
                        yield unpack_header(rec), rec[HDR_SIZE:]
                    continue
        if not in_resync:
            resync_events += 1
            in_resync = True
        resync_bytes += 1
        pos += 1

    if stats is not None:
        stats["records"] = records
        stats["resync_events"] = resync_events
        stats["resync_bytes"] = resync_bytes


def _self_test() -> None:
    assert PORT_RTK_TCP == 16371
    assert HDR_SIZE == 35
    assert struct.calcsize(FMT_TRK_CH) == 72
    assert struct.calcsize(FMT_TRK_HDR) + 8 * struct.calcsize(FMT_TRK_CH) + 4 == 592
    assert EXPECTED_SIZES[PKT_TYPE_NAV_PVT_BIN] == 124
    assert EXPECTED_SIZES[PKT_TYPE_SENSOR_STATUS] == 68
    assert EXPECTED_SIZES[PKT_TYPE_SYNC_OBS] == 344
    assert EXPECTED_SIZES[PKT_TYPE_UI_CHANNELS] == 464
    assert EXPECTED_SIZES[PKT_TYPE_RAW_NAV_FRAME] == 52
    assert EXPECTED_SIZES[PKT_TYPE_SKY_MAP] == 736
    sky_sv0 = struct.pack(FMT_SKY_SV, 12, SKY_FLAG_HAS_ALM | SKY_FLAG_HAS_PCS, 1, 0,
                          42.5, 195.0, -1450.5, 11.2)
    sky_raw = struct.pack(FMT_SKY_HDR, 2447, 123456.0, 1) + sky_sv0 + (b"\x00" * (35 * struct.calcsize(FMT_SKY_SV)))
    sky_dec = decode_payload(PKT_TYPE_SKY_MAP, sky_raw)
    assert sky_dec is not None and len(sky_dec["svs"]) == 1
    assert sky_dec["svs"][0]["prn"] == 12 and sky_dec["svs"][0]["pcs_scope"] == 1
    assert abs(sky_dec["svs"][0]["pcs_doppler_hz"] - (-1450.5)) < 1e-3
    assert abs(sky_dec["svs"][0]["pcs_snr"] - 11.2) < 1e-3
    assert EXPECTED_SIZES[PKT_TYPE_DEBUG_MSG] == 164
    assert EXPECTED_SIZES[PKT_TYPE_RTK_PVT] == 60
    assert EXPECTED_SIZES[PKT_TYPE_REQ_QUERY] == 4
    rtk_raw = struct.pack(FMT_RTK_PVT, 2, 7, 1, 0, 42, 50, 339230.0, 40.0, -105.2, 1674.5,
                          -7500.0, -10600.0, 120.0, 12.5, 0.005)
    rtk_dec = decode_payload(PKT_TYPE_RTK_PVT, rtk_raw)
    assert rtk_dec is not None
    assert rtk_dec["rtk_state"] == 2 and rtk_dec["num_common_sv"] == 7 and rtk_dec["ref_prn"] == 1
    assert rtk_dec["base_stid"] == 42 and rtk_dec["base_age_ms"] == 50
    assert abs(rtk_dec["tow_sec"] - 339230.0) < 1e-9
    assert abs(rtk_dec["lat_deg"] - 40.0) < 1e-9 and abs(rtk_dec["lon_deg"] - (-105.2)) < 1e-9
    assert abs(rtk_dec["alt_m"] - 1674.5) < 1e-9
    assert abs(rtk_dec["enu_e_m"] - (-7500.0)) < 1e-3 and abs(rtk_dec["enu_n_m"] - (-10600.0)) < 1e-3
    assert abs(rtk_dec["enu_u_m"] - 120.0) < 1e-3
    assert abs(rtk_dec["ratio"] - 12.5) < 1e-5 and abs(rtk_dec["sigma_3d_m"] - 0.005) < 1e-6
    assert crc32q(b"123456789") == 0x3010BF7F

    # Mid-file resync & framed 0x19 RTK_PVT CRC-32Q round-trip test
    p1 = struct.pack(FMT_DEBUG_MSG, 3, 0, 4, b"BOOT".ljust(160, b"\x00"))
    f1 = pack_bin_record(PKT_TYPE_DEBUG_MSG, p1, seq_num=1)

    p2 = struct.pack(FMT_DEBUG_MSG, 1, 0, 4, b"SYNC".ljust(160, b"\x00"))
    f2 = pack_bin_record(PKT_TYPE_DEBUG_MSG, p2, seq_num=2)

    f3 = pack_bin_record(PKT_TYPE_RTK_PVT, rtk_raw, seq_num=3, dev_tag="rtkd:deadbeef")
    assert len(f3) == HDR_SIZE + 60 + 4

    stream = f1 + b"\xDE\xAD\xBE\xEF\x18\x00\xFF" + f2 + f3 + b"\x12\x34"
    st: dict = {}
    out = list(iter_bin_bytes(stream, stats=st))
    assert len(out) == 3
    assert decode_payload(out[0][0].pkt_type, out[0][1])["text"] == "BOOT"
    assert decode_payload(out[1][0].pkt_type, out[1][1])["text"] == "SYNC"
    assert out[2][0].pkt_type == PKT_TYPE_RTK_PVT and out[2][0].dev_tag == "rtkd:deadbeef"
    assert decode_payload(out[2][0].pkt_type, out[2][1])["ratio"] == rtk_dec["ratio"]
    # Corrupting 1 byte inside 0x19 payload must fail CRC-32Q check
    bad_f3 = bytearray(f3)
    bad_f3[HDR_SIZE] ^= 0x01
    assert len(list(iter_bin_bytes(bytes(bad_f3)))) == 0
    assert st["resync_events"] >= 1 and st["resync_bytes"] == 7
    print(f"[PASS] l1if_proto.py (sizes verified, 0x19 RTK_PVT CRC-32Q OK, CRC-32Q=0x3010BF7F, mid-file resync OK)")


if __name__ == "__main__":
    _self_test()
