// WaasDecoder.hpp
#pragma once
#include <cstdint>
#include <vector>
#include <algorithm>

class WaasDecoder {
public:
    WaasDecoder() {
        state_metrics_.assign(64, 1000000); // Initialize with large penalties
        state_metrics_[0] = 0;              // Force start at state 0
        traceback_buffer_.assign(128, std::vector<int>(64, 0));
        
        // Precompute branch outputs for G1 (171) and G2 (133)
        for (int state = 0; state < 64; ++state) {
            for (int bit = 0; bit <= 1; ++bit) {
                int shift_reg = (bit << 6) | state;
                int g1 = __builtin_popcount(shift_reg & 0x79) % 2; // 171 octal = 1111001 binary
                int g2 = __builtin_popcount(shift_reg & 0x5B) % 2; // 133 octal = 1011011 binary
                branch_expected_[state][bit][0] = g1 ? -1 : 1;
                branch_expected_[state][bit][1] = g2 ? -1 : 1;
            }
        }
    }

    // Feeds 500 sps soft-symbols (I_prompt). Call this every 2 ms for WAAS PRNs.
    void process_soft_symbol(int32_t ip) {
        if (!have_first_symbol_) {
            sym1_ = ip;
            have_first_symbol_ = true;
            return;
        }
        
        int32_t sym2 = ip;
        have_first_symbol_ = false;

        // Add-Compare-Select (ACS)
        std::vector<int32_t> next_metrics(64, 1000000);
        for (int state = 0; state < 64; ++state) {
            for (int bit = 0; bit <= 1; ++bit) {
                int next_state = (bit << 5) | (state >> 1);
                int expected1 = branch_expected_[state][bit][0];
                int expected2 = branch_expected_[state][bit][1];
                
                // Soft decision Euclidean branch metric
                int32_t branch_metric = - (sym1_ * expected1 + sym2 * expected2);
                int32_t path_metric = state_metrics_[state] + branch_metric;
                
                if (path_metric < next_metrics[next_state]) {
                    next_metrics[next_state] = path_metric;
                    traceback_buffer_[tb_idx_][next_state] = state;
                }
            }
        }
        state_metrics_ = next_metrics;

        // Traceback to find the oldest bit (depth 64)
        int best_state = 0;
        int32_t best_metric = state_metrics_[0];
        for (int s = 1; s < 64; ++s) {
            if (state_metrics_[s] < best_metric) {
                best_metric = state_metrics_[s];
                best_state = s;
            }
        }

        int tb_state = best_state;
        for (int i = 0; i < 64; ++i) {
            int ptr = (tb_idx_ - i + 128) % 128;
            tb_state = traceback_buffer_[ptr][tb_state];
        }
        
        tb_idx_ = (tb_idx_ + 1) % 128;
        
        // The decoded bit is the MSB of the oldest state in the traceback
        uint8_t decoded_bit = (tb_state >> 5) & 1;
        shift_reg_ = (shift_reg_ << 1) | decoded_bit;

        // WAAS Preamble Hunt & 250-bit message alignment
        if (shift_reg_ == 0x539AC6) { // 24-bit WAAS distributed preamble
            sync_locked_ = true;
            bit_count_ = 24;
            message_buffer_[0] = 0x53;
            message_buffer_[1] = 0x9A;
            message_buffer_[2] = 0xC6;
        } else if (sync_locked_) {
            int byte_idx = bit_count_ / 8;
            int bit_in_byte = 7 - (bit_count_ % 8);
            if (decoded_bit) message_buffer_[byte_idx] |= (1 << bit_in_byte);
            else             message_buffer_[byte_idx] &= ~(1 << bit_in_byte);
            
            bit_count_++;
            if (bit_count_ == 250) {
                if (verify_waas_crc()) {
                    printf("[WAAS] Valid 250-bit message decoded!\n");
                } else {
                    sync_locked_ = false; // CRC fail, drop lock
                    swap_symbol_alignment(); // Realignment strategy
                }
                bit_count_ = 0;
            }
        }
    }

private:
    bool verify_waas_crc() {
        // Standard WAAS 24-bit CRC logic implementation (Polynomial 0x1864CFB)
        uint32_t crc = 0;
        for (int i = 0; i < 226; ++i) {
            int bit = (message_buffer_[i / 8] >> (7 - (i % 8))) & 1;
            int msb = (crc >> 23) & 1;
            crc = ((crc << 1) & 0xFFFFFF) ^ (msb != bit ? 0x1864CFB : 0);
        }
        uint32_t expected_crc = (message_buffer_[28] << 16) | (message_buffer_[29] << 8) | (message_buffer_[30] << 2 >> 2); // Exclude 2 tail bits
        return crc == expected_crc;
    }

    void swap_symbol_alignment() {
        have_first_symbol_ = false; // Drops one symbol to flip G1/G2 pairings
    }

    std::vector<int32_t> state_metrics_;
    std::vector<std::vector<int>> traceback_buffer_;
    int branch_expected_[64][2][2];
    int tb_idx_ = 0;
    
    bool have_first_symbol_ = false;
    int32_t sym1_ = 0;

    uint32_t shift_reg_ = 0;
    bool sync_locked_ = false;
    int bit_count_ = 0;
    uint8_t message_buffer_[32];
};