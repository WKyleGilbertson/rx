#ifndef L1IF_BINARY_LOGGER_C_H
#define L1IF_BINARY_LOGGER_C_H

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "l1if_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_BINLOG_PATH_MAX 256

typedef struct {
    pthread_mutex_t mtx;
    FILE *fp;
    char path[L1IF_BINLOG_PATH_MAX];
    char dev_tag[16];
    uint32_t seq_num;
    uint32_t records_since_flush;
} l1if_c_binary_logger_t;

void l1if_c_binlog_init(l1if_c_binary_logger_t *log);
void l1if_c_binlog_destroy(l1if_c_binary_logger_t *log);

bool l1if_c_binlog_open_session(l1if_c_binary_logger_t *log,
                                const char dev_tag[16],
                                const char *prefix);
void l1if_c_binlog_close(l1if_c_binary_logger_t *log);

bool l1if_c_binlog_is_open(const l1if_c_binary_logger_t *log);
const char *l1if_c_binlog_path(const l1if_c_binary_logger_t *log);

bool l1if_c_binlog_write_record(l1if_c_binary_logger_t *log,
                                uint8_t pkt_type,
                                uint64_t epoch_ms,
                                const void *payload,
                                uint16_t payload_len);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_BINARY_LOGGER_C_H */
