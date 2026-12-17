#pragma once
#include <cstdint>
#include <string>
#include "binary_logger_c.h"

class BinaryLogger {
public:
    BinaryLogger();
    ~BinaryLogger();

    bool open_session(const char dev_tag[16], const std::string& prefix = "nav");
    void close();
    bool is_open() const { return l1if_c_binlog_is_open(&c_log_); }
    const std::string& path() const { return path_; }

    bool write_record(uint8_t pkt_type, uint64_t epoch_ms,
                      const void* payload, uint16_t payload_len);

private:
    l1if_c_binary_logger_t c_log_{};
    std::string path_;
};
