#include "WaasDecoder.hpp"
#include "WaasCorrections.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

WaasDecoder::WaasDecoder(int prn) : prn_(prn) {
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

void WaasDecoder::reset_sync() {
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

void WaasDecoder::process_soft_symbol(int32_t ip) {
    int32_t sym = ip / 64;
    sym_count_++;

    if (sym_count_ == 1) {
        prev_sym_ = sym;
        return;
    }

    int phase = (sym_count_ & 1); // 0 on even sym_count_, 1 on odd sym_count_
    if (!sync_locked_ || phase == locked_phase_) {
        uint8_t bit = step_viterbi(v_[phase], prev_sym_, sym);
        process_decoded_bit(phase, bit);
    }

    prev_sym_ = sym;
}

bool WaasDecoder::ingest_raw_frame(const uint8_t* data, uint8_t frame_len, double rx_tow_sec) {
    if (!data || frame_len < 32U) return false;
    uint8_t bits[250];
    for (int i = 0; i < 250; ++i) {
        bits[i] = static_cast<uint8_t>((data[i >> 3] >> (7 - (i & 7))) & 1U);
    }
    if (!check_crc24(bits, 0U)) return false;
    if (rx_tow_sec > 0.0) current_msg_start_tow_ = rx_tow_sec;
    sync_locked_ = true;
    crc_pass_count_++;
    handle_valid_frame(bits, 0U, false, true);
    return true;
}

double WaasDecoder::get_current_bit_tx_time_sec() const {
    if (!sync_locked_ || current_msg_start_tow_ <= 0.0) return 0.0;
    return current_msg_start_tow_ + (bits_since_lock_ * 0.004);
}

uint8_t WaasDecoder::step_viterbi(ViterbiInstance& v, int32_t sym1, int32_t sym2) {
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

bool WaasDecoder::check_crc24(const uint8_t* bits250, uint8_t inv) {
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

uint8_t WaasDecoder::extract_byte(const uint8_t* bits, uint8_t inv) {
    uint8_t val = 0;
    for (int i = 0; i < 8; ++i) {
        val = (val << 1) | ((bits[i] ^ inv) & 1U);
    }
    return val;
}

void WaasDecoder::process_decoded_bit(int phase, uint8_t bit) {
    auto& ring = v_[phase].bit_ring;
    ring.push_back(bit);

    if (!sync_locked_) {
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
                consec_crc_fails_ = 0;
                bits_since_lock_ = 0;
                if (current_msg_start_tow_ > 0.0) current_msg_start_tow_ += 1.0;
                handle_valid_frame(ring.data(), locked_inv_, false);
            } else {
                crc_fail_count_++;
                if (++consec_crc_fails_ >= 3) {
                    sync_locked_ = false;
                    consec_crc_fails_ = 0;
                }
            }
            ring.clear();
        }
    }
}

uint32_t WaasDecoder::get_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len) {
    uint32_t val = 0;
    for (int i = 0; i < len; ++i) {
        val = (val << 1) | ((bits[start_bit + i] ^ inv) & 1U);
    }
    return val;
}

int32_t WaasDecoder::get_signed_bits(const uint8_t* bits, uint8_t inv, int start_bit, int len) {
    uint32_t val = get_bits(bits, inv, start_bit, len);
    if (len < 32 && (val & (1U << (len - 1)))) {
        val |= (~0U << len);
    }
    return (int32_t)val;
}

void WaasDecoder::handle_valid_frame(const uint8_t* bits, uint8_t inv, bool first_lock, bool quiet) {
    uint8_t preamble = extract_byte(bits, inv);
    uint8_t msg_type = (uint8_t)get_bits(bits, inv, 8, 6);

    if (raw_frame_cb_) {
        uint8_t raw[32] = {0};
        for (int i = 0; i < 250; ++i) {
            if ((bits[i] ^ inv) & 1U) {
                raw[i >> 3] |= (uint8_t)(1U << (7 - (i & 7)));
            }
        }
        raw_frame_cb_((uint8_t)prn_, 32U, current_msg_start_tow_, raw);
    }

    if (first_lock && !quiet) {
        printf("[WAAS] PRN %3d | Frame Sync LOCKED! Preamble:0x%02X MT:%02u (%s, Phase:%d)\n",
               prn_, preamble, msg_type, inv ? "INV" : "NORM", locked_phase_);
    }

    if (msg_type == 9) {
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

        if (!quiet) {
            printf("[WAAS] PRN %3d | Decoded MT 9 GEO Ephemeris! t0:%u X:%.1f Y:%.1f Z:%.1f\n",
                   prn_, eph_.toa, eph_.x, eph_.y, eph_.z);
        }
    } else {
        if (msg_type == 0 || msg_type == 1 || (msg_type >= 2 && msg_type <= 7) ||
            msg_type == 10 || msg_type == 18 || msg_type == 24 || msg_type == 25 ||
            msg_type == 26 || msg_type == 27 || msg_type == 28) {
            WaasCorrections::instance().ingest_message(prn_, msg_type, bits, inv, current_msg_start_tow_);
        }
        if (!quiet) {
            printf("[WAAS] PRN %3d | Valid Message MT %02u (CRC Pass: %d)\n",
                   prn_, msg_type, crc_pass_count_);
        }
    }
}
