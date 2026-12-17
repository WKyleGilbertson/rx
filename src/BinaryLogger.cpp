#include "BinaryLogger.hpp"

BinaryLogger::BinaryLogger() {
    l1if_c_binlog_init(&c_log_);
}

BinaryLogger::~BinaryLogger() {
    l1if_c_binlog_destroy(&c_log_);
}

bool BinaryLogger::open_session(const char dev_tag[16], const std::string& prefix) {
    bool ok = l1if_c_binlog_open_session(&c_log_, dev_tag, prefix.c_str());
    path_ = l1if_c_binlog_path(&c_log_);
    return ok;
}

void BinaryLogger::close() {
    l1if_c_binlog_close(&c_log_);
}

bool BinaryLogger::write_record(uint8_t pkt_type, uint64_t epoch_ms,
                                const void* payload, uint16_t payload_len) {
    return l1if_c_binlog_write_record(&c_log_, pkt_type, epoch_ms, payload, payload_len);
}
