#pragma once
#include <cstdint>
#include <functional>
#include <vector>
#include "Ephemeris.h"

class WaasDecoder {
public:
    using RawFrameCallback = std::function<void(uint8_t prn, uint8_t frame_len, double rx_tow_sec, const uint8_t* data)>;

    explicit WaasDecoder(int prn = 0);
    void set_raw_frame_callback(RawFrameCallback cb) { raw_frame_cb_ = std::move(cb); }

    void reset_sync();
    void process_soft_symbol(int32_t ip);
    bool ingest_raw_frame(const uint8_t* data, uint8_t frame_len, double rx_tow_sec);

    bool is_synced() const { return sync_locked_; }
    bool has_ephemeris() const { return eph_.isValid; }
    const WaasEphemeris& get_ephemeris() const { return eph_; }
    int get_crc_pass_count() const { return crc_pass_count_; }
    int get_crc_fail_count() const { return crc_fail_count_; }
    double get_current_bit_tx_time_sec() const;

    static bool check_crc24(const uint8_t* bits250, uint8_t inv);

private:
    struct ViterbiInstance {
        std::vector<int32_t> state_metrics;
        std::vector<std::vector<int>> traceback_buffer;
        int tb_idx = 0;
        std::vector<uint8_t> bit_ring;
    };

    uint8_t step_viterbi(ViterbiInstance& v, int32_t sym1, int32_t sym2);
    void process_decoded_bit(int phase, uint8_t bit);
    void handle_valid_frame(const uint8_t* bits, uint8_t inv, bool first_lock, bool quiet = false);

    static uint8_t extract_byte(const uint8_t* bits, uint8_t inv);
    static uint32_t get_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len);
    static int32_t get_signed_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len);

    int prn_ = 0;
    int branch_expected_[64][2][2];
    ViterbiInstance v_[2];

    uint64_t sym_count_ = 0;
    int32_t prev_sym_ = 0;

    bool sync_locked_ = false;
    int locked_phase_ = 0;
    uint8_t locked_inv_ = 0;
    int bits_since_lock_ = 0;
    int crc_pass_count_ = 0;
    int crc_fail_count_ = 0;
    int consec_crc_fails_ = 0;

    double current_msg_start_tow_ = 0.0;
    WaasEphemeris eph_;
    RawFrameCallback raw_frame_cb_;
};
