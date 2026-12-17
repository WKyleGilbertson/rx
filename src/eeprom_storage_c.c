#define _GNU_SOURCE
#include "eeprom_storage_c.h"
#include "constellation_c.h"
#include "l1if_hal.h"
#include "nav_almanac_c.h"
#include "nav_decoder_c.h"
#include <pthread.h>
#include <string.h>

#define L1IF_EEPROM_MAX_SLOTS 160U
#define L1IF_EEPROM_QUEUE_CAP 256U

typedef struct {
    uint16_t mem_addr;
    uint8_t data[40];
    uint8_t len;
} l1if_c_eeprom_task_t;

typedef struct {
    pthread_mutex_t mtx;
    pthread_cond_t cv;
    pthread_t worker;
    bool started;
    bool running;
    bool writes_enabled;
    bool slot_cached[L1IF_EEPROM_MAX_SLOTS];
    uint32_t slot_words[L1IF_EEPROM_MAX_SLOTS][10];
    l1if_c_eeprom_task_t queue[L1IF_EEPROM_QUEUE_CAP];
    size_t q_head;
    size_t q_tail;
    size_t q_count;
} l1if_c_eeprom_ctx_t;

static l1if_c_eeprom_ctx_t g_eep = {
    .mtx = PTHREAD_MUTEX_INITIALIZER,
    .cv = PTHREAD_COND_INITIALIZER,
    .started = false,
    .running = false,
    .writes_enabled = true
};

static int addr_to_slot(uint16_t addr) {
    if ((addr & 63U) != 0U) return -1;
    uint16_t slot = addr >> 6;
    return (slot < L1IF_EEPROM_MAX_SLOTS) ? (int)slot : -1;
}

static void *eeprom_writer_thread(void *arg) {
    (void)arg;
    pthread_setname_np(pthread_self(), "EEPROM_Write");
    for (;;) {
        l1if_c_eeprom_task_t task;
        pthread_mutex_lock(&g_eep.mtx);
        while (g_eep.q_count == 0U && g_eep.running) {
            pthread_cond_wait(&g_eep.cv, &g_eep.mtx);
        }
        if (!g_eep.running && g_eep.q_count == 0U) {
            pthread_mutex_unlock(&g_eep.mtx);
            break;
        }
        task = g_eep.queue[g_eep.q_head];
        g_eep.q_head = (g_eep.q_head + 1U) % L1IF_EEPROM_QUEUE_CAP;
        g_eep.q_count--;
        pthread_mutex_unlock(&g_eep.mtx);

        hal_eeprom_write_block(task.mem_addr, task.data, task.len);
    }
    return NULL;
}

static void ensure_started_locked(void) {
    if (g_eep.started) return;
    g_eep.running = true;
    if (pthread_create(&g_eep.worker, NULL, eeprom_writer_thread, NULL) == 0) {
        g_eep.started = true;
    } else {
        g_eep.running = false;
    }
}

void l1if_c_eeprom_start(void) {
    pthread_mutex_lock(&g_eep.mtx);
    ensure_started_locked();
    pthread_mutex_unlock(&g_eep.mtx);
}

void l1if_c_eeprom_shutdown(void) {
    pthread_t th;
    bool join_needed = false;
    pthread_mutex_lock(&g_eep.mtx);
    if (g_eep.started) {
        g_eep.running = false;
        pthread_cond_broadcast(&g_eep.cv);
        th = g_eep.worker;
        g_eep.started = false;
        join_needed = true;
    }
    pthread_mutex_unlock(&g_eep.mtx);
    if (join_needed) pthread_join(th, NULL);
}

void l1if_c_eeprom_set_writes_enabled(bool enabled) {
    pthread_mutex_lock(&g_eep.mtx);
    g_eep.writes_enabled = enabled;
    pthread_mutex_unlock(&g_eep.mtx);
}

bool l1if_c_eeprom_writes_enabled(void) {
    pthread_mutex_lock(&g_eep.mtx);
    bool en = g_eep.writes_enabled;
    pthread_mutex_unlock(&g_eep.mtx);
    return en;
}

static void enqueue_task_locked(uint16_t addr, const uint8_t data[40]) {
    if (g_eep.q_count >= L1IF_EEPROM_QUEUE_CAP) return;
    l1if_c_eeprom_task_t *slot = &g_eep.queue[g_eep.q_tail];
    slot->mem_addr = addr;
    memcpy(slot->data, data, 40U);
    slot->len = 40U;
    g_eep.q_tail = (g_eep.q_tail + 1U) % L1IF_EEPROM_QUEUE_CAP;
    g_eep.q_count++;
}

void l1if_c_eeprom_queue_subframe(int prn, int subframe_id, int page_id, const uint32_t words[10]) {
    if (!words) return;
    uint16_t addr = 0U;
    if (!hal_eeprom_calc_subframe_addr(prn, subframe_id, page_id, &addr)) return;

    uint8_t buf[40];
    for (int i = 0; i < 10; ++i) {
        buf[i * 4 + 0] = (uint8_t)((words[i] >> 24) & 0xFFU);
        buf[i * 4 + 1] = (uint8_t)((words[i] >> 16) & 0xFFU);
        buf[i * 4 + 2] = (uint8_t)((words[i] >> 8)  & 0xFFU);
        buf[i * 4 + 3] = (uint8_t)(words[i] & 0xFFU);
    }

    int slot = addr_to_slot(addr);
    pthread_mutex_lock(&g_eep.mtx);
    if (!g_eep.writes_enabled) {
        pthread_mutex_unlock(&g_eep.mtx);
        return;
    }
    if (slot >= 0 && g_eep.slot_cached[slot]) {
        bool identical = true;
        for (int i = 2; i < 10; ++i) {
            if ((g_eep.slot_words[slot][i] & 0xFFFFFFU) != (words[i] & 0xFFFFFFU)) {
                identical = false;
                break;
            }
        }
        if (identical) {
            pthread_mutex_unlock(&g_eep.mtx);
            return;
        }
    }
    if (slot >= 0) {
        g_eep.slot_cached[slot] = true;
        for (int i = 0; i < 10; ++i) g_eep.slot_words[slot][i] = words[i] & 0xFFFFFFU;
    }
    ensure_started_locked();
    enqueue_task_locked(addr, buf);
    pthread_cond_signal(&g_eep.cv);
    pthread_mutex_unlock(&g_eep.mtx);
}

bool l1if_c_eeprom_read_block(uint16_t mem_addr, uint8_t *buffer, size_t length) {
    return hal_eeprom_read_block(mem_addr, buffer, length);
}

bool l1if_c_eeprom_read_subframe_words(uint16_t mem_addr, uint32_t words[10]) {
    if (!words || !hal_eeprom_read_subframe_words(mem_addr, words)) return false;
    int slot = addr_to_slot(mem_addr);
    if (slot >= 0) {
        pthread_mutex_lock(&g_eep.mtx);
        g_eep.slot_cached[slot] = true;
        for (int i = 0; i < 10; ++i) g_eep.slot_words[slot][i] = words[i] & 0xFFFFFFU;
        pthread_mutex_unlock(&g_eep.mtx);
    }
    return true;
}

void l1if_c_eeprom_purge_region(uint16_t start_addr, size_t length) {
    uint8_t zeros[40];
    memset(zeros, 0, sizeof(zeros));
    pthread_mutex_lock(&g_eep.mtx);
    ensure_started_locked();
    for (size_t offset = 0; offset < length; offset += 64U) {
        uint16_t addr = (uint16_t)(start_addr + offset);
        int slot = addr_to_slot(addr);
        if (slot >= 0) g_eep.slot_cached[slot] = false;
        enqueue_task_locked(addr, zeros);
    }
    pthread_cond_signal(&g_eep.cv);
    pthread_mutex_unlock(&g_eep.mtx);
}

void l1if_c_eeprom_purge_ephemeris(void) {
    l1if_c_eeprom_purge_region(L1IF_EEPROM_BASE_SF123, L1IF_EEPROM_SF123_LEN);
}

void l1if_c_eeprom_purge_almanac(void) {
    l1if_c_eeprom_purge_region(L1IF_EEPROM_BASE_SF4, L1IF_EEPROM_SF4_LEN);
    l1if_c_eeprom_purge_region(L1IF_EEPROM_BASE_SF5, L1IF_EEPROM_SF5_LEN);
}

int l1if_c_eeprom_restore_constellation(uint32_t *out_latest_week) {
    int restored_ephs = 0;
    uint32_t best_week = 0U;
    uint32_t words[10];

    for (int prn = 1; prn <= 32; ++prn) {
        l1if_c_nav_decoder_t dec;
        l1if_c_nav_decoder_init(&dec, prn);
        for (int sf = 1; sf <= 3; ++sf) {
            uint16_t addr = 0U;
            if (hal_eeprom_calc_subframe_addr(prn, sf, 0, &addr) &&
                l1if_c_eeprom_read_subframe_words(addr, words)) {
                l1if_c_nav_decoder_ingest_stored_subframe(&dec, sf, words, NULL, NULL);
            }
        }
        if (dec.ephemeris.is_valid) {
            l1if_c_constellation_commit_ephem(prn, &dec.ephemeris);
            if (dec.ephemeris.week_number > best_week) best_week = dec.ephemeris.week_number;
            restored_ephs++;
        }
    }

    for (int sf = 4; sf <= 5; ++sf) {
        for (int pg = 1; pg <= 32; ++pg) {
            uint16_t addr = 0U;
            if (!hal_eeprom_calc_subframe_addr(0, sf, pg, &addr) ||
                !l1if_c_eeprom_read_subframe_words(addr, words)) continue;
            l1if_c_almanac_t alm;
            if (l1if_c_decode_almanac_word(words, best_week, &alm) && alm.is_valid) {
                l1if_c_constellation_commit_almanac(alm.prn, &alm);
            } else {
                uint8_t data_id = (uint8_t)((words[2] >> 22) & 0x03U);
                uint8_t sv_id   = (uint8_t)((words[2] >> 16) & 0x3FU);
                if (data_id == 1U && sv_id == 56U) {
                    l1if_c_iono_page_t iono;
                    l1if_c_utc_page_t utc;
                    l1if_c_decode_iono_utc_words(words, &iono, &utc);
                    l1if_c_constellation_commit_utc(&utc);
                    l1if_c_constellation_commit_iono(&iono);
                }
            }
        }
    }

    if (out_latest_week) *out_latest_week = best_week;
    return restored_ephs;
}
