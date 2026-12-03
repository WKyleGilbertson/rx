#include "BinaryLogger.hpp"
#include "l1if_hal.h"
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <sys/stat.h>

BinaryLogger::~BinaryLogger() {
    close();
}

bool BinaryLogger::open_session(const char dev_tag[16], const std::string& prefix) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (fp_) {
        std::fclose(fp_);
        fp_ = nullptr;
    }

    if (dev_tag) {
        std::memcpy(dev_tag_, dev_tag, 16);
    } else {
        std::snprintf(dev_tag_, sizeof(dev_tag_), "L1IF-BEAGLEV-01");
    }

    const char* env = std::getenv("L1IF_LOG_DIR");
    std::string dir = (env && env[0]) ? env : "/tmp/l1if";
    mkdir(dir.c_str(), 0777);

    std::time_t now = std::time(nullptr);
    struct tm tm_utc{};
    gmtime_r(&now, &tm_utc);
    char ts[32];
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm_utc);

    path_ = dir + "/" + prefix + "_" + ts + ".bin";
    fp_ = std::fopen(path_.c_str(), "wb");
    seq_num_ = 0;
    records_since_flush_ = 0;
    return (fp_ != nullptr);
}

void BinaryLogger::close() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (fp_) {
        std::fflush(fp_);
        std::fclose(fp_);
        fp_ = nullptr;
    }
}

bool BinaryLogger::write_record(uint8_t pkt_type, uint64_t epoch_ms,
                                const void* payload, uint16_t payload_len)
{
    std::lock_guard<std::mutex> lk(mtx_);
    if (!fp_ || !payload || payload_len == 0) return false;
    if (sizeof(RFE_Header_t) + payload_len + sizeof(uint32_t) > 1472U) return false;

    uint8_t frame[1472];
    RFE_Header_t hdr{};
    hdr.pkt_type    = pkt_type;
    hdr.fs_rate     = (uint32_t)L1IF_SCLK_HZ;
    hdr.unix_time   = (uint32_t)std::time(nullptr);
    hdr.sample_tick = (uint32_t)((epoch_ms % 1000ULL) * (uint64_t)L1IF_SAMPLES_PER_MS);
    hdr.seq_num     = seq_num_++;
    std::memcpy(hdr.dev_tag, dev_tag_, 16);
    hdr.payload_len = payload_len;

    const size_t body_len = sizeof(RFE_Header_t) + payload_len;
    std::memcpy(frame, &hdr, sizeof(RFE_Header_t));
    std::memcpy(frame + sizeof(RFE_Header_t), payload, payload_len);

    uint32_t crc = l1if_crc32q(frame, body_len);
    std::memcpy(frame + body_len, &crc, sizeof(crc));

    const size_t total_len = body_len + sizeof(crc);
    bool ok = (std::fwrite(frame, 1, total_len, fp_) == total_len);
    if (++records_since_flush_ >= 10U) {
        std::fflush(fp_);
        records_since_flush_ = 0;
    }
    return ok;
}
