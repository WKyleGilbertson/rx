#pragma once
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include "l1if_proto.h"

class BinaryLogger {
public:
    BinaryLogger() = default;
    ~BinaryLogger();

    bool open_session(const char dev_tag[16], const std::string& prefix = "nav");
    void close();
    bool is_open() const { return fp_ != nullptr; }
    const std::string& path() const { return path_; }

    bool write_record(uint8_t pkt_type, uint64_t epoch_ms,
                      const void* payload, uint16_t payload_len);

private:
    std::mutex mtx_;
    std::FILE* fp_ = nullptr;
    std::string path_;
    char dev_tag_[16] = {0};
    uint32_t seq_num_ = 0;
    uint32_t records_since_flush_ = 0;
};
