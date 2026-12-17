#pragma once
#include <cstdint>
#include <functional>
#include "Ephemeris.h"
#include "nav_decoder_c.h"

class NavDecoder {
public:
    using RawFrameCallback = std::function<void(uint8_t prn, uint8_t frame_len, double rx_tow_sec, const uint8_t* data)>;

    explicit NavDecoder(int prn);
    void set_raw_frame_callback(RawFrameCallback cb) { _raw_frame_cb = std::move(cb); }

    // Ingests a single synchronized 20ms navigation bit (+1 or -1)
    void process_bit(int8_t bit);

    bool is_synced() const { return _c_dec.frame_sync; }
    uint32_t get_tow() const { return _c_dec.tow; }

    // Computes bit transmit time anchored to the confirmed subframe start
    double get_current_bit_tx_time_sec() const {
        return l1if_c_nav_decoder_tx_time_sec(&_c_dec);
    }

    bool has_ephemeris() const { return _ephemeris.isValid; }
    const Ephemeris& get_ephemeris() const { return _ephemeris; }

    bool has_sf1() const { return _c_dec.has_sf1; }
    bool has_sf2() const { return _c_dec.has_sf2; }
    bool has_sf3() const { return _c_dec.has_sf3; }
    int get_subframe_id() const { return _c_dec.subframe_id; }
    int get_parity_pass_count() const { return _c_dec.parity_pass_count; }
    int get_parity_fail_count() const { return _c_dec.parity_fail_count; }

    void reset_sync() { l1if_c_nav_decoder_reset_sync(&_c_dec); }
    void clear_ephemeris();

    // Used at startup by StartupManager to restore SF1..5 from EEPROM
    void ingest_stored_subframe(int subframeID, const uint32_t words[10]);

    void inject_ephemeris(const Ephemeris& eph);

private:
    l1if_c_nav_decoder_t _c_dec{};
    Ephemeris _ephemeris{};
    RawFrameCallback _raw_frame_cb;

    void sync_ephemeris_from_c();
    void log_ephemeris_event(l1if_c_eph_event_t ev) const;
    void decode_almanac_iono_utc();
};
