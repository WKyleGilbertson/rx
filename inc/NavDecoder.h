#pragma once
#include <cstdint>
#include <functional>
#include <vector>
#include "Ephemeris.h"

class NavDecoder {
public:
    using RawFrameCallback = std::function<void(uint8_t prn, uint8_t frame_len, double rx_tow_sec, const uint8_t* data)>;

    NavDecoder(int prn);
    void set_raw_frame_callback(RawFrameCallback cb) { _raw_frame_cb = std::move(cb); }

    // Ingests a single synchronized 20ms navigation bit (+1 or -1)
    void process_bit(int8_t bit);

    bool is_synced() const { return _frameSync; }
    uint32_t get_tow() const { return _tow; }

    // Computes bit transmit time anchored to the confirmed subframe start
    double get_current_bit_tx_time_sec() const {
        if (!_frameSync || _currentSubframeStartTow < 0.0) return 0.0;
        int bits_elapsed = (_wordCounter * 30) + _subframeBitIdx;
        double t = _currentSubframeStartTow + (bits_elapsed * 0.020);
        if (t >= 604800.0) t -= 604800.0;
        return t;
    }

    bool has_ephemeris() const { return _ephemeris.isValid; }
    const Ephemeris& get_ephemeris() const { return _ephemeris; }

    bool has_sf1() const { return _hasSF1; }
    bool has_sf2() const { return _hasSF2; }
    bool has_sf3() const { return _hasSF3; }
    int get_subframe_id() const { return _subframeID; }
    int get_parity_pass_count() const { return _parityPassCount; }
    int get_parity_fail_count() const { return _parityFailCount; }

    void reset_sync() {
        _frameSync = false;
        _subframeBitIdx = 0;
        _wordCounter = 0;
        _shiftReg64 = 0;
        _shiftReg = 0;
        _currentSubframeStartTow = -1.0;
    }

    void clear_ephemeris() {
        _ephemeris = {};
        _ephemeris.isValid = false;
        _staging_eph = {};
        _staging_eph.prn = _prn;
        _hasSF1 = false;
        _hasSF2 = false;
        _hasSF3 = false;
        _iode1 = 0xFF;
        _iode2 = 0xFE;
        _iode3 = 0xFD;
    }

    // Used at startup by StartupManager to restore SF1..5 from EEPROM
    void ingest_stored_subframe(int subframeID, const uint32_t words[10]) {
        for (int i = 0; i < 10; ++i) {
            _subframeWords[i] = words[i] & 0xFFFFFFU;
        }
        uint32_t rawTOW = (_subframeWords[1] >> 7) & 0x1FFFFU;
        _tow = rawTOW * 6;
        _subframeID = subframeID;
        decode_subframe(subframeID);
    }

    void inject_ephemeris(const Ephemeris& eph) {
        _ephemeris = eph;
        _ephemeris.isValid = true;
        _staging_eph = {};
        _staging_eph.prn = _prn;
        _hasSF1 = false;
        _hasSF2 = false;
        _hasSF3 = false;
        _iode1 = 0xFF;
        _iode2 = 0xFE;
        _iode3 = 0xFD;
    }

private:
    int _prn;

    // Preamble & Word Assembly
    uint64_t _shiftReg64;       // 64-bit window for sliding preamble hunt
    uint32_t _shiftReg;         // 32-bit window for aligned word parity checks
    bool _frameSync;            // True when subframe boundary is locked
    bool _isInverted;           // True if BPSK phase is inverted (0x74 instead of 0x8B)

    // Subframe State
    int _subframeBitIdx;
    int _wordCounter;
    int _parityFailCount;
    int _parityPassCount;
    int _d29Star, _d30Star;     // Parity state bits carried over from the previous word

    uint32_t _subframeWords[10];
    uint32_t _tow;
    double _currentSubframeStartTow; // TOW (sec) at the leading edge of Word 1
    int _subframeID;

    Ephemeris _ephemeris;
    Ephemeris _staging_eph;
    bool _hasSF1, _hasSF2, _hasSF3;
    uint8_t _iode1 = 0xFF;
    uint8_t _iode2 = 0xFE;
    uint8_t _iode3 = 0xFD;

    RawFrameCallback _raw_frame_cb;

    // Internal processing pipeline
    bool handle_word(int wordNum);
    bool is_parity_valid(uint32_t word, int lastD29, int lastD30);
    void decode_subframe(int subframeID);
    void decode_almanac_iono_utc();
    int32_t extend_sign(uint32_t val, int bits);
};
