#define _GNU_SOURCE
#include "binary_logger_c.h"
#include "l1if_hal.h"
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

void l1if_c_binlog_init(l1if_c_binary_logger_t *log) {
    if (!log) return;
    memset(log, 0, sizeof(*log));
    pthread_mutex_init(&log->mtx, NULL);
}

void l1if_c_binlog_destroy(l1if_c_binary_logger_t *log) {
    if (!log) return;
    l1if_c_binlog_close(log);
    pthread_mutex_destroy(&log->mtx);
}

bool l1if_c_binlog_open_session(l1if_c_binary_logger_t *log,
                                const char dev_tag[16],
                                const char *prefix) {
    if (!log) return false;
    pthread_mutex_lock(&log->mtx);
    if (log->fp) {
        fclose(log->fp);
        log->fp = NULL;
    }

    if (dev_tag) {
        memcpy(log->dev_tag, dev_tag, 16U);
    } else {
        snprintf(log->dev_tag, sizeof(log->dev_tag), "L1IF-BEAGLEV-01");
    }

    const char *env = getenv("L1IF_LOG_DIR");
    const char *dir = (env && env[0]) ? env : "/tmp/l1if";
    const char *pfx = (prefix && prefix[0]) ? prefix : "nav";
    mkdir(dir, 0777);

    time_t now = time(NULL);
    struct tm tm_utc;
    memset(&tm_utc, 0, sizeof(tm_utc));
    gmtime_r(&now, &tm_utc);
    char ts[32];
    strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm_utc);

    int n = snprintf(log->path, sizeof(log->path), "%s/%s_%s.bin", dir, pfx, ts);
    if (n <= 0 || (size_t)n >= sizeof(log->path)) {
        log->path[0] = '\0';
        pthread_mutex_unlock(&log->mtx);
        return false;
    }

    log->fp = fopen(log->path, "wb");
    log->seq_num = 0U;
    log->records_since_flush = 0U;
    bool ok = (log->fp != NULL);
    pthread_mutex_unlock(&log->mtx);
    return ok;
}

void l1if_c_binlog_close(l1if_c_binary_logger_t *log) {
    if (!log) return;
    pthread_mutex_lock(&log->mtx);
    if (log->fp) {
        fflush(log->fp);
        fclose(log->fp);
        log->fp = NULL;
    }
    pthread_mutex_unlock(&log->mtx);
}

bool l1if_c_binlog_is_open(const l1if_c_binary_logger_t *log) {
    return (log && log->fp != NULL);
}

const char *l1if_c_binlog_path(const l1if_c_binary_logger_t *log) {
    return log ? log->path : "";
}

bool l1if_c_binlog_write_record(l1if_c_binary_logger_t *log,
                                uint8_t pkt_type,
                                uint64_t epoch_ms,
                                const void *payload,
                                uint16_t payload_len) {
    if (!log || !payload || payload_len == 0U) return false;
    if (sizeof(struct RFE_Header_t) + (size_t)payload_len + sizeof(uint32_t) > 1472U) return false;

    pthread_mutex_lock(&log->mtx);
    if (!log->fp) {
        pthread_mutex_unlock(&log->mtx);
        return false;
    }

    uint8_t frame[1472];
    struct RFE_Header_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.pkt_type    = pkt_type;
    hdr.fs_rate     = (uint32_t)L1IF_SCLK_HZ;
    hdr.unix_time   = (uint32_t)time(NULL);
    hdr.sample_tick = (uint32_t)((epoch_ms % 1000ULL) * (uint64_t)L1IF_SAMPLES_PER_MS);
    hdr.seq_num     = log->seq_num++;
    memcpy(hdr.dev_tag, log->dev_tag, 16U);
    hdr.payload_len = payload_len;

    size_t body_len = sizeof(struct RFE_Header_t) + (size_t)payload_len;
    memcpy(frame, &hdr, sizeof(struct RFE_Header_t));
    memcpy(frame + sizeof(struct RFE_Header_t), payload, payload_len);

    uint32_t crc = l1if_crc32q(frame, body_len);
    memcpy(frame + body_len, &crc, sizeof(crc));

    size_t total_len = body_len + sizeof(crc);
    bool ok = (fwrite(frame, 1U, total_len, log->fp) == total_len);
    if (++log->records_since_flush >= 10U) {
        fflush(log->fp);
        log->records_since_flush = 0U;
    }
    pthread_mutex_unlock(&log->mtx);
    return ok;
}
