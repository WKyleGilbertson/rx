#!/usr/bin/env python3
"""Cross-platform (Windows/Linux/macOS) UDP Monitor & C2 Client for L1IFCape."""

import argparse
import os
import select
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import l1if_proto as proto


def open_udp_rx(port: int) -> socket.socket:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    s.bind(("", port))
    s.setblocking(False)
    return s


def main() -> None:
    ap = argparse.ArgumentParser(description="L1IFCape Cross-Platform UDP Monitor & C2 Client")
    ap.add_argument("host", nargs="?", default=os.environ.get("L1IF_HOST", "beaglev.local"),
                    help="Target BeagleV hostname/mDNS or IP for C2 commands (default: beaglev.local)")
    ap.add_argument("--no-mi", action="store_true", help="Listen only to Customer NI port 16368")
    ap.add_argument("--cmd", help="Send a single C2 command (e.g. SCAN, DUMP, SKYMAP) and exit")
    args = ap.parse_args()

    try:
        target_ip = socket.gethostbyname(args.host)
    except OSError as e:
        print(f"[!] Could not resolve '{args.host}' ({e}); C2 disabled until reachable.")
        target_ip = None

    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seq = 0

    def send_c2(cmd_str: str) -> None:
        nonlocal seq
        if not target_ip:
            print("[!] No resolved target IP for C2.")
            return
        cmd_str = cmd_str.strip()
        if not cmd_str:
            return
        if cmd_str.upper() == "SKYMAP":
            pkt = proto.pack_req_query(proto.PKT_TYPE_SKY_MAP, seq_num=seq)
        else:
            pkt = proto.pack_c2_ascii(cmd_str, seq_num=seq)
        seq += 1
        tx_sock.sendto(pkt, (target_ip, proto.PORT_C2_CMD))
        print(f"[C2 -> {target_ip}:{proto.PORT_C2_CMD}] {cmd_str}")

    if args.cmd:
        send_c2(args.cmd)
        return

    ni_sock = open_udp_rx(proto.PORT_PVT_NI)
    socks = [ni_sock]
    if not args.no_mi:
        socks.append(open_udp_rx(proto.PORT_MI_OBS))

    print(f"[*] Listening on NI:{proto.PORT_PVT_NI}" + ("" if args.no_mi else f" + MI:{proto.PORT_MI_OBS}"))
    print(f"[*] C2 target: {args.host} ({target_ip or 'unresolved'}):{proto.PORT_C2_CMD}")
    print("[*] Type C2 commands (SCAN, SKYMAP, DUMP, SEARCH_MS, RAW ON/OFF, PURGE 1..3) + Enter, or Ctrl-C to quit.")

    def stdin_loop() -> None:
        for line in sys.stdin:
            send_c2(line)

    t = threading.Thread(target=stdin_loop, daemon=True)
    t.start()

    last_pvt_print = 0.0
    try:
        while True:
            rlist, _, _ = select.select(socks, [], [], 0.2)
            for s in rlist:
                data, addr = s.recvfrom(2048)
                if len(data) < proto.HDR_SIZE:
                    continue
                hdr = proto.unpack_header(data)
                payload = data[proto.HDR_SIZE:proto.HDR_SIZE + hdr.payload_len]
                msg = proto.decode_payload(hdr.pkt_type, payload)
                if not msg:
                    continue

                if hdr.pkt_type == proto.PKT_TYPE_NAV_PVT_BIN:
                    now = time.monotonic()
                    if now - last_pvt_print >= 1.0:
                        last_pvt_print = now
                        st = proto.NAV_STATE_NAMES.get(msg["nav_state"], str(msg["nav_state"]))
                        print(f"[PVT {st:8s}] Wk {msg['gps_week']} TOW {msg['rx_tow_sec']:9.2f} | "
                              f"{msg['lat_deg']:.7f}, {msg['lon_deg']:.7f}, {msg['alt_m']:.2f}m | "
                              f"SVs:{msg['num_sats']}({msg['num_waas']}W) PDOP:{msg['pdop']:.2f} "
                              f"Clk:{msg['clock_bias_m']/299792.458:+.3f}ms")
                elif hdr.pkt_type == proto.PKT_TYPE_SENSOR_STATUS:
                    sm = proto.START_MODE_NAMES.get(msg["start_mode"], str(msg["start_mode"]))
                    print(f"[STAT {sm:4s}] ep={msg['epoch_counter_ms']}ms ch={msg['active_channels']}/8 "
                          f"alm={msg['almanac_count']}/32 pps={msg['pps_jammed']} "
                          f"fault=0x{msg['fault_mask']:02X} sw={msg['sw_git_ci']}")
                elif hdr.pkt_type == proto.PKT_TYPE_DEBUG_MSG:
                    lvl = proto.DBG_LEVEL_NAMES.get(msg["level"], "INF")
                    print(f"[DBG {lvl}] {msg['text']}")
                elif hdr.pkt_type == proto.PKT_TYPE_SKY_MAP:
                    print(f"[SKYMAP] {len(msg['svs'])} visible SVs (High -> Low El):")
                    for sv in msg["svs"]:
                        kind = "WAAS" if (sv["flags"] & 4) else "GPS "
                        alm = "Y" if (sv["flags"] & 1) else "N"
                        eph = "Y" if (sv["flags"] & 2) else "N"
                        trk = "*" if (sv["flags"] & proto.SKY_FLAG_TRACKED) else " "
                        pcs = ""
                        if not (sv["flags"] & proto.SKY_FLAG_TRACKED) and (sv["flags"] & proto.SKY_FLAG_HAS_PCS):
                            pcs = f" PCS S{sv['pcs_scope']} SNR:{sv['pcs_snr']:4.1f} Dop:{sv['pcs_doppler_hz']:+7.1f}Hz"
                        print(f"   {trk} PRN {sv['prn']:3d} ({kind}) El:{sv['el_deg']:5.1f} Az:{sv['az_deg']:5.1f} A:{alm} E:{eph}{pcs}")
    except KeyboardInterrupt:
        print("\n[*] Exiting.")


if __name__ == "__main__":
    main()
