#include "WaasDecoder.hpp"
#include "WaasCorrections.hpp"
#include <cstdio>

WaasDecoder::WaasDecoder(int prn) {
    l1if_c_waas_decoder_init(&c_dec_, prn);
    sync_ephemeris_from_c();
}

void WaasDecoder::reset_sync() {
    l1if_c_waas_decoder_reset_sync(&c_dec_);
}

void WaasDecoder::sync_ephemeris_from_c() {
    const l1if_c_waas_geo_ephem_t& src = c_dec_.eph;
    eph_.isValid = src.is_valid;
    eph_.toa = src.toa;
    eph_.ura = src.ura;
    eph_.x = src.x;
    eph_.y = src.y;
    eph_.z = src.z;
    eph_.vx = src.vx;
    eph_.vy = src.vy;
    eph_.vz = src.vz;
    eph_.ax = src.ax;
    eph_.ay = src.ay;
    eph_.az = src.az;
    eph_.af0 = src.af0;
    eph_.af1 = src.af1;
}

void WaasDecoder::dispatch_frame_event(const l1if_c_waas_frame_event_t& ev, bool quiet) {
    if (!ev.frame_valid) return;
    if (ev.mt9_decoded) {
        sync_ephemeris_from_c();
    }

    if (raw_frame_cb_) {
        raw_frame_cb_(static_cast<uint8_t>(c_dec_.prn), 32U, ev.msg_start_tow, ev.raw_frame);
    }

    if (ev.first_lock && !quiet) {
        printf("[WAAS] PRN %3d | Frame Sync LOCKED! Preamble:0x%02X MT:%02u (%s, Phase:%d)\n",
               c_dec_.prn, ev.preamble, ev.msg_type, ev.inv ? "INV" : "NORM", ev.locked_phase);
    }

    if (ev.mt9_decoded) {
        if (!quiet) {
            printf("[WAAS] PRN %3d | Decoded MT 9 GEO Ephemeris! t0:%u X:%.1f Y:%.1f Z:%.1f\n",
                   c_dec_.prn, eph_.toa, eph_.x, eph_.y, eph_.z);
        }
    } else {
        if (ev.forward_to_corrections) {
            WaasCorrections::instance().ingest_message(
                c_dec_.prn, ev.msg_type, ev.bits, ev.inv, ev.msg_start_tow);
        }
        if (!quiet) {
            printf("[WAAS] PRN %3d | Valid Message MT %02u (CRC Pass: %d)\n",
                   c_dec_.prn, ev.msg_type, c_dec_.crc_pass_count);
        }
    }
}

void WaasDecoder::process_soft_symbol(int32_t ip) {
    l1if_c_waas_frame_event_t ev{};
    if (l1if_c_waas_decoder_process_soft_symbol(&c_dec_, ip, &ev)) {
        dispatch_frame_event(ev, false);
    }
}

bool WaasDecoder::ingest_raw_frame(const uint8_t* data, uint8_t frame_len, double rx_tow_sec) {
    l1if_c_waas_frame_event_t ev{};
    if (!l1if_c_waas_decoder_ingest_raw_frame(&c_dec_, data, frame_len, rx_tow_sec, &ev)) {
        return false;
    }
    dispatch_frame_event(ev, true);
    return true;
}

double WaasDecoder::get_current_bit_tx_time_sec() const {
    return l1if_c_waas_decoder_tx_time_sec(&c_dec_);
}

bool WaasDecoder::check_crc24(const uint8_t* bits250, uint8_t inv) {
    return l1if_c_waas_check_crc24(bits250, inv);
}
