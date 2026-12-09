#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

struct RtcmStationArp {
    uint16_t msg_type        = 0;     // 1005 or 1006
    uint16_t station_id      = 0;     // DF003 (12-bit)
    uint8_t  itrf_year       = 0;     // DF021 (6-bit)
    bool     gps_ind         = false; // DF022
    bool     glo_ind         = false; // DF023
    bool     gal_ind         = false; // DF024
    bool     ref_station_ind = false; // DF141
    bool     single_osc_ind  = false; // DF142
    uint8_t  quarter_cyc_ind = 0;     // DF364 (2-bit)
    double   ecef_x_m        = 0.0;   // DF025 * 0.0001 m
    double   ecef_y_m        = 0.0;   // DF026 * 0.0001 m
    double   ecef_z_m        = 0.0;   // DF027 * 0.0001 m
    double   ant_height_m    = 0.0;   // DF028 * 0.0001 m (MT 1006)
    bool     has_ant_height  = false; // true for MT 1006
    bool     valid           = false;
};

struct RtcmGpsObs {
    uint8_t  prn                  = 0;     // GPS PRN 1..32
    uint8_t  signal_id            = 0;     // RTCM GPS signal ID (2 = L1 C/A)
    double   pseudorange_m        = 0.0;   // meters
    double   carrier_phase_cycles = 0.0;   // L1 cycles (phase-range / lambda_L1)
    double   doppler_hz           = 0.0;   // Hz (-phase_range_rate / lambda_L1, MSM7)
    double   phase_range_rate_mps = 0.0;   // m/s (MSM7)
    bool     has_doppler          = false; // true if MSM7 rate fields are valid
    uint16_t lock_time_ind        = 0;     // DF402 (4-bit) or DF407 (10-bit)
    bool     half_cycle_ambig     = false; // DF420
    float    cn0_dbhz             = 0.0f;  // dB-Hz (DF403 or DF408)
};

struct RtcmGpsEpoch {
    uint16_t msg_type         = 0;     // 1074 (MSM4) or 1077 (MSM7)
    uint16_t station_id       = 0;     // DF003 (12-bit)
    double   tow_sec          = 0.0;   // DF004 * 0.001 s
    bool     multiple_msg     = false; // DF393 (1 = more MSM msgs follow)
    uint8_t  iods             = 0;     // DF409 (3-bit)
    uint8_t  clk_steering_ind = 0;     // DF411 (2-bit)
    uint8_t  ext_clk_ind      = 0;     // DF412 (2-bit)
    bool     div_free_smooth  = false; // DF417
    uint8_t  smooth_interval  = 0;     // DF418 (3-bit)
    std::vector<RtcmGpsObs> obs;       // Valid GPS L1 C/A observations
    bool     valid            = false;
};

struct RtcmDecoderStats {
    uint64_t frames_ok      = 0;
    uint64_t crc_fail       = 0;
    uint64_t mt1005_count   = 0;
    uint64_t mt1006_count   = 0;
    uint64_t mt1074_count   = 0;
    uint64_t mt1077_count   = 0;
    uint64_t other_mt_count = 0;
    uint64_t skipped_cells  = 0;
};

class RtcmDecoder {
public:
    using ArpCallback      = std::function<void(const RtcmStationArp&)>;
    using EpochCallback    = std::function<void(const RtcmGpsEpoch&)>;
    using RawFrameCallback = std::function<void(uint16_t msg_type, const uint8_t* payload, size_t len)>;

    static constexpr uint8_t PREAMBLE        = 0xD3;
    static constexpr size_t  MAX_PAYLOAD_LEN = 1023;
    static constexpr size_t  MAX_FRAME_LEN   = 3 + MAX_PAYLOAD_LEN + 3;
    static constexpr double  SPEED_OF_LIGHT  = 299792458.0;
    static constexpr double  RANGE_MS_M      = SPEED_OF_LIGHT * 0.001;
    static constexpr double  L1_FREQ_HZ      = 1575420000.0;
    static constexpr double  L1_WAVELENGTH_M = SPEED_OF_LIGHT / L1_FREQ_HZ;
    static constexpr uint8_t GPS_SIG_L1_CA   = 2;

    RtcmDecoder() = default;

    void reset();
    uint16_t feed_byte(uint8_t byte);
    size_t feed_bytes(const uint8_t* data, size_t len);

    void set_arp_callback(ArpCallback cb) { arp_cb_ = std::move(cb); }
    void set_epoch_callback(EpochCallback cb) { epoch_cb_ = std::move(cb); }
    void set_raw_frame_callback(RawFrameCallback cb) { raw_cb_ = std::move(cb); }

    bool has_station_arp() const { return has_arp_; }
    const RtcmStationArp& last_station_arp() const { return last_arp_; }
    bool has_gps_epoch() const { return has_epoch_; }
    const RtcmGpsEpoch& last_gps_epoch() const { return last_epoch_; }
    const RtcmDecoderStats& stats() const { return stats_; }

    static uint32_t crc24q(const uint8_t* data, size_t len);
    static uint64_t get_bits_u64(const uint8_t* buf, size_t bit_pos, int num_bits);
    static int64_t  get_bits_s64(const uint8_t* buf, size_t bit_pos, int num_bits);

private:
    uint16_t try_consume_buffer();
    void drop_front(size_t count);
    void dispatch_frame(uint16_t msg_type, const uint8_t* payload, size_t payload_len);
    bool decode_station_arp(uint16_t msg_type, const uint8_t* payload, size_t payload_len,
                            RtcmStationArp& out) const;
    bool decode_gps_msm(uint16_t msg_type, const uint8_t* payload, size_t payload_len,
                        RtcmGpsEpoch& out);

    std::array<uint8_t, MAX_FRAME_LEN + 4> frame_buf_{};
    size_t buf_len_ = 0;

    bool has_arp_   = false;
    bool has_epoch_ = false;
    RtcmStationArp   last_arp_;
    RtcmGpsEpoch     last_epoch_;
    RtcmDecoderStats stats_;

    ArpCallback      arp_cb_;
    EpochCallback    epoch_cb_;
    RawFrameCallback raw_cb_;
};
