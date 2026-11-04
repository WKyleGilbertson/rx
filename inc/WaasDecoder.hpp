#pragma once
#include <cstdint>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <chrono>
#include "Ephemeris.h"

class WaasDecoder {
public:
    WaasDecoder(int prn = 0) : prn_(prn) {
        for (int state = 0; state < 64; ++state) {
            for (int bit = 0; bit <= 1; ++bit) {
                int shift_reg = (bit << 6) | state;
                int g1 = __builtin_popcount(shift_reg & 0x79) % 2; // 171 octal
                int g2 = __builtin_popcount(shift_reg & 0x5B) % 2; // 133 octal
                branch_expected_[state][bit][0] = g1 ? -1 : 1;
                branch_expected_[state][bit][1] = g2 ? -1 : 1;
            }
        }
        reset_sync();
    }

    void reset_sync() {
        for (int p = 0; p < 2; ++p) {
            v_[p].state_metrics.assign(64, 1000000);
            v_[p].state_metrics[0] = 0;
            v_[p].traceback_buffer.assign(128, std::vector<int>(64, 0));
            v_[p].tb_idx = 0;
            v_[p].bit_ring.clear();
        }
        sym_count_ = 0;
        prev_sym_ = 0;
        sync_locked_ = false;
        locked_phase_ = 0;
        locked_inv_ = 0;
        bits_since_lock_ = 0;
        crc_pass_count_ = 0;
        crc_fail_count_ = 0;
        consec_crc_fails_ = 0;
        current_msg_start_tow_ = 0.0;
    }

    void process_soft_symbol(int32_t ip) {
        // Scale down soft symbol to prevent int32 overflow in path metrics
        int32_t sym = ip / 64;
        sym_count_++;

        if (sym_count_ == 1) {
            prev_sym_ = sym;
            return;
        }

        // Phase 0 pairs (odd, even) symbols; Phase 1 pairs (even, odd) symbols
        int phase = (sym_count_ & 1); // 0 on even sym_count_, 1 on odd sym_count_
        if (!sync_locked_ || phase == locked_phase_) {
            uint8_t bit = step_viterbi(v_[phase], prev_sym_, sym);
            process_decoded_bit(phase, bit);
        }

        prev_sym_ = sym;
    }

    bool is_synced() const { return sync_locked_; }
    //bool has_ephemeris() const { return eph_.isValid; }
    bool has_ephemeris() const {
        if (!eph_.isValid) return false;
        auto age_sec = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - last_mt9_time_).count();
        return (age_sec <= 360);
    }
    const WaasEphemeris& get_ephemeris() const { return eph_; }
    int get_crc_pass_count() const { return crc_pass_count_; }
    int get_crc_fail_count() const { return crc_fail_count_; }

    double get_current_bit_tx_time_sec() const {
        if (!sync_locked_ || current_msg_start_tow_ <= 0.0) return 0.0;
        return current_msg_start_tow_ + (bits_since_lock_ * 0.004);
    }

private:
    struct ViterbiInstance {
        std::vector<int32_t> state_metrics;
        std::vector<std::vector<int>> traceback_buffer;
        int tb_idx = 0;
        std::vector<uint8_t> bit_ring;
    };

    uint8_t step_viterbi(ViterbiInstance& v, int32_t sym1, int32_t sym2) {
        std::vector<int32_t> next_metrics(64, 100000000);
        for (int state = 0; state < 64; ++state) {
            for (int bit = 0; bit <= 1; ++bit) {
                int next_state = (bit << 5) | (state >> 1);
                int exp1 = branch_expected_[state][bit][0];
                int exp2 = branch_expected_[state][bit][1];

                int32_t branch_metric = -(sym1 * exp1 + sym2 * exp2);
                int32_t path_metric = v.state_metrics[state] + branch_metric;

                if (path_metric < next_metrics[next_state]) {
                    next_metrics[next_state] = path_metric;
                    v.traceback_buffer[v.tb_idx][next_state] = state;
                }
            }
        }

        int best_state = 0;
        int32_t best_metric = next_metrics[0];
        for (int s = 1; s < 64; ++s) {
            if (next_metrics[s] < best_metric) {
                best_metric = next_metrics[s];
                best_state = s;
            }
        }

        // Normalize metrics to prevent overflow
        for (int s = 0; s < 64; ++s) {
            v.state_metrics[s] = next_metrics[s] - best_metric;
        }

        int tb_state = best_state;
        for (int i = 0; i < 63; ++i) {
            int ptr = (v.tb_idx - i + 128) % 128;
            tb_state = v.traceback_buffer[ptr][tb_state];
        }
        v.tb_idx = (v.tb_idx + 1) % 128;

        return (uint8_t)((tb_state >> 5) & 1);
    }

    static bool check_crc24(const uint8_t* bits250, uint8_t inv) {
        uint32_t crc = 0;
        for (int i = 0; i < 226; ++i) {
            uint32_t b = (bits250[i] ^ inv) & 1U;
            uint32_t msb = (crc >> 23) & 1U;
            crc = ((crc << 1) & 0xFFFFFFU) ^ ((msb ^ b) ? 0x864CFBU : 0U);
        }
        uint32_t rx_crc = 0;
        for (int i = 226; i < 250; ++i) {
            rx_crc = (rx_crc << 1) | ((bits250[i] ^ inv) & 1U);
        }
        return (crc == rx_crc);
    }

    static uint8_t extract_byte(const uint8_t* bits, uint8_t inv) {
        uint8_t val = 0;
        for (int i = 0; i < 8; ++i) {
            val = (val << 1) | ((bits[i] ^ inv) & 1U);
        }
        return val;
    }

    void process_decoded_bit(int phase, uint8_t bit) {
        auto& ring = v_[phase].bit_ring;
        ring.push_back(bit);

        if (!sync_locked_) {
            // Need 250 bits to check preamble + CRC24
            if (ring.size() > 250) {
                ring.erase(ring.begin(), ring.begin() + (ring.size() - 250));
            }
            if (ring.size() == 250) {
                for (uint8_t inv = 0; inv <= 1; ++inv) {
                    uint8_t p_byte = extract_byte(ring.data(), inv);
                    if (p_byte == 0x53 || p_byte == 0x9A || p_byte == 0xC6) {
                        if (check_crc24(ring.data(), inv)) {
                            sync_locked_ = true;
                            locked_phase_ = phase;
                            locked_inv_ = inv;
                            bits_since_lock_ = 0;
                            crc_pass_count_++;
                            handle_valid_frame(ring.data(), inv, true);
                            ring.clear();
                            return;
                        }
                    }
                }
            }
       } else if (phase == locked_phase_) {
            bits_since_lock_++;
            if (ring.size() >= 250) {
                if (check_crc24(ring.data(), locked_inv_)) {
                    crc_pass_count_++;
                    consec_crc_fails_ = 0; // <-- Reset consecutive fail counter on pass
                    bits_since_lock_ = 0;
                    if (current_msg_start_tow_ > 0.0) current_msg_start_tow_ += 1.0;
                    handle_valid_frame(ring.data(), locked_inv_, false);
                } else {
                    crc_fail_count_++;
                    if (++consec_crc_fails_ >= 3) { // <-- Only drop sync on 3 CONSECUTIVE fails
                        sync_locked_ = false;
                        consec_crc_fails_ = 0;
                    }
                }
                ring.clear();
            }
        }
    }

    static uint32_t get_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len) {
        uint32_t val = 0;
        for (int i = 0; i < len; ++i) {
            val = (val << 1) | ((bits[start_bit + i] ^ inv) & 1U);
        }
        return val;
    }

    static int32_t get_signed_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len) {
        uint32_t val = get_bits(bits, inv, start_bit, len);
        if (val & (1U << (len - 1))) {
            val |= (~0U << len);
        }
        return (int32_t)val;
    }

    void handle_valid_frame(const uint8_t* bits, uint8_t inv, bool first_lock) {
        uint8_t preamble = extract_byte(bits, inv);
        uint8_t msg_type = (uint8_t)get_bits(bits, inv, 8, 6);

        if (first_lock) {
            printf("[WAAS] PRN %3d | Frame Sync LOCKED! Preamble:0x%02X MT:%02u (%s, Phase:%d)\n",
                   prn_, preamble, msg_type, inv ? "INV" : "NORM", locked_phase_);
        }

        if (msg_type == 9) {
            // DO-229D MT 9: GEO Navigation Message
            // Bits 0..7: Preamble (8)
            // Bits 8..13: Message Type = 9 (6)
            // Bits 14..21: Reserved (8)
            // Bits 22..29: IODN (8)
            // Bits 30..42: t0 (13 bits, scale 16 s, modulo 86400)
            // Bits 43..46: URA (4)
            // Bits 47..76: X_G (30 bits signed, scale 0.08 m)
            // Bits 77..106: Y_G (30 bits signed, scale 0.08 m)
            // Bits 107..131: Z_G (25 bits signed, scale 0.4 m)
            // Bits 132..148: X_G_dot (17 bits signed, scale 0.000625 m/s)
            // Bits 149..165: Y_G_dot (17 bits signed, scale 0.000625 m/s)
            // Bits 166..183: Z_G_dot (18 bits signed, scale 0.004 m/s)
            // Bits 184..193: X_G_ddot (10 bits signed, scale 0.0000125 m/s^2)
            // Bits 194..203: Y_G_ddot (10 bits signed, scale 0.0000125 m/s^2)
            // Bits 204..213: Z_G_ddot (10 bits signed, scale 0.0000625 m/s^2)
            // Bits 214..225: a_Gf0 (12 bits signed, scale 2^-31 s)
            // Bits 226..233: Wait -> total data is 212 bits (bits 14..225)!
            // Let's check exact DO-229D Table A-8 bit offsets (0-indexed from start of 250-bit frame):
            // 0..7 (8): Preamble
            // 8..13 (6): Msg Type (9)
            // 14..21 (8): Reserved
            // 22..29 (8): IODN
            // 30..42 (13): t0
            // 43..46 (4): URA
            // 47..76 (30): X_G
            // 77..106 (30): Y_G
            // 107..131 (25): Z_G
            // 132..148 (17): X_G_dot
            // 149..165 (17): Y_G_dot
            // 166..183 (18): Z_G_dot
            // 184..193 (10): X_G_ddot
            // 194..203 (10): Y_G_ddot
            // 204..213 (10): Z_G_ddot
            // 214..225 (12): a_Gf0 (Wait: 12 + 8 = 20 bits -> Reserved is 0 bits in MT9! Let's check!)
            // Wait: 8 (Preamble) + 6 (MT) + 8 (IODN) + 13 (t0) + 4 (URA) + 30 (X) + 30 (Y) + 25 (Z)
            // + 17 (Xd) + 17 (Yd) + 18 (Zd) + 10 (Xdd) + 10 (Ydd) + 10 (Zdd) + 12 (aGf0) + 8 (aGf1) = 226 bits!
            uint32_t iodn = get_bits(bits, inv, 14, 8);
            uint32_t t0   = get_bits(bits, inv, 22, 13);
            uint32_t ura  = get_bits(bits, inv, 35, 4);
            (void)iodn;

            int32_t xg_raw  = get_signed_bits(bits, inv, 39, 30);
            int32_t yg_raw  = get_signed_bits(bits, inv, 69, 30);
            int32_t zg_raw  = get_signed_bits(bits, inv, 99, 25);

            int32_t vx_raw  = get_signed_bits(bits, inv, 124, 17);
            int32_t vy_raw  = get_signed_bits(bits, inv, 141, 17);
            int32_t vz_raw  = get_signed_bits(bits, inv, 158, 18);

            // DO-229D Table A-18: 10-bit accelerations
            int32_t ax_raw  = get_signed_bits(bits, inv, 176, 10);
            int32_t ay_raw  = get_signed_bits(bits, inv, 186, 10);
            int32_t az_raw  = get_signed_bits(bits, inv, 196, 10);

            int32_t af0_raw = get_signed_bits(bits, inv, 206, 12);
            int32_t af1_raw = get_signed_bits(bits, inv, 218, 8);

            eph_.toa = t0 * 16;
            eph_.ura = (uint8_t)ura;

            eph_.x   = xg_raw * 0.08;
            eph_.y   = yg_raw * 0.08;
            eph_.z   = zg_raw * 0.4;

            eph_.vx  = vx_raw * 0.000625;
            eph_.vy  = vy_raw * 0.000625;
            eph_.vz  = vz_raw * 0.004;

            eph_.ax  = ax_raw * 0.0000125;
            eph_.ay  = ay_raw * 0.0000125;
            eph_.az  = az_raw * 0.0000625;

            eph_.af0 = af0_raw * std::pow(2.0, -31);
            eph_.af1 = af1_raw * std::pow(2.0, -40);
            eph_.isValid = (ura < 15);
            if (eph_.isValid) {
                last_mt9_time_ = std::chrono::steady_clock::now();
            }

            printf("[WAAS] PRN %3d | Decoded MT 9 GEO Ephemeris! t0:%u X:%.1f Y:%.1f Z:%.1f\n",
                   prn_, eph_.toa, eph_.x, eph_.y, eph_.z);
        } else {
            printf("[WAAS] PRN %3d | Valid Message MT %02u (CRC Pass: %d)\n",
                   prn_, msg_type, crc_pass_count_);
        }
    }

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
    std::chrono::steady_clock::time_point last_mt9_time_;
};