#pragma once
#include <cstdint>
#include <functional>
#include "Ephemeris.h"
#include "waas_decoder_c.h"

class WaasDecoder {
public:
    using RawFrameCallback = std::function<void(uint8_t prn, uint8_t frame_len, double rx_tow_sec, const uint8_t* data)>;

    explicit WaasDecoder(int prn = 0);
    void set_raw_frame_callback(RawFrameCallback cb) { raw_frame_cb_ = std::move(cb); }

    void reset_sync();
    void process_soft_symbol(int32_t ip);
    bool ingest_raw_frame(const uint8_t* data, uint8_t frame_len, double rx_tow_sec);

    bool is_synced() const { return c_dec_.sync_locked; }
    bool has_ephemeris() const { return eph_.isValid; }
    const WaasEphemeris& get_ephemeris() const { return eph_; }
    int get_crc_pass_count() const { return c_dec_.crc_pass_count; }
    int get_crc_fail_count() const { return c_dec_.crc_fail_count; }
    double get_current_bit_tx_time_sec() const;

    static bool check_crc24(const uint8_t* bits250, uint8_t inv);

private:
    void sync_ephemeris_from_c();
    void dispatch_frame_event(const l1if_c_waas_frame_event_t& ev, bool quiet);

    l1if_c_waas_decoder_t c_dec_{};
    WaasEphemeris eph_{};
    RawFrameCallback raw_frame_cb_;
};
