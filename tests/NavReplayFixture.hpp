#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace NavReplayFixture {

constexpr double RX_LAT = 39.9778;
constexpr double RX_LON = -105.1319;
constexpr double RX_ALT = 1626.0;

void append_bin_record(std::vector<uint8_t>& out, uint8_t pkt_type,
                       uint32_t unix_sec, uint32_t sample_tick, uint32_t& seq,
                       const void* payload, uint16_t payload_len);

void write_bytes(const std::string& path, const std::vector<uint8_t>& data);

std::vector<uint8_t> build_synthetic_fixture(double rx_x, double rx_y, double rx_z);

} // namespace NavReplayFixture
