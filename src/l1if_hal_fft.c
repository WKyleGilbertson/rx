#define _GNU_SOURCE
#include "l1if_hal.h"

#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/file.h>

// =============================================================================
// Baseband Snapshot FIFO (/dev/uio_snap) & CoreFFT (/dev/uio0) HAL
// =============================================================================

__attribute__((optimize("O0"), noinline))
static void hal_strict_apb_read(volatile uint32_t *fifo, uint32_t *buffer, int words) {
    for (int i = 0; i < words; i++) {
        buffer[i] = fifo[0];
    }
}

bool hal_snap_capture_ms(int ms_to_process, struct ComplexSample *out_samples) {
    if (ms_to_process <= 0 || !out_samples) return false;

    int snap_fd = open("/dev/uio_snap", O_RDWR);
    if (snap_fd < 0) return false;

    flock(snap_fd, LOCK_EX);
    void *map_snap = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, snap_fd, 0);
    if (map_snap == MAP_FAILED) {
        flock(snap_fd, LOCK_UN);
        close(snap_fd);
        return false;
    }

    size_t total_words = (size_t)(2046 * ms_to_process);
    uint32_t *raw_buffer = (uint32_t *)malloc(total_words * sizeof(uint32_t));
    if (!raw_buffer) {
        munmap(map_snap, 4096);
        flock(snap_fd, LOCK_UN);
        close(snap_fd);
        return false;
    }

    volatile uint32_t *snap_fifo = (volatile uint32_t *)map_snap;
    snap_fifo[2] = 1;
    usleep(10);

    int flags = fcntl(snap_fd, F_GETFL, 0);
    fcntl(snap_fd, F_SETFL, flags | O_NONBLOCK);
    uint32_t unmask = 1, irq_count = 0;
    for (int f = 0; f < 3; ++f) {
        if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}
        usleep(5);
        while (read(snap_fd, &irq_count, sizeof(irq_count)) > 0) {}
    }
    fcntl(snap_fd, F_SETFL, flags);

    snap_fifo[2] = 0;
    usleep(5);
    snap_fifo[2] = 1;
    usleep(5);
    snap_fifo[2] = 0;

    if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}

    bool first_capture = true;
    for (int m = 0; m < ms_to_process; m++) {
        if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) {}
        if (m + 1 < ms_to_process) {
            if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}
        }
        if (first_capture) {
            uint32_t ts = snap_fifo[0];
            (void)ts;
            first_capture = false;
        }
        hal_strict_apb_read(snap_fifo, &raw_buffer[m * 2046], 2046);
    }

    munmap(map_snap, 4096);

    const struct UnpackEntry *bvf_lut = GetLUT_BVF();
    const uint8_t *byte_ptr = (const uint8_t *)raw_buffer;
    size_t total_bytes = total_words * sizeof(uint32_t);

    for (size_t i = 0; i < total_bytes; i++) {
        unpackL1IF_LUT(byte_ptr[i], bvf_lut, &out_samples[i * 2], &out_samples[i * 2 + 1]);
    }

    free(raw_buffer);
    flock(snap_fd, LOCK_UN);
    close(snap_fd);
    return true;
}

bool hal_fft_open(hal_fft_dev_t *dev) {
    if (!dev) return false;
    memset(dev, 0, sizeof(*dev));
    dev->uio_fd = open("/dev/uio0", O_RDWR);
    if (dev->uio_fd < 0) {
        dev->map_base = MAP_FAILED;
        return false;
    }
    dev->map_base = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, dev->uio_fd, 0);
    if (dev->map_base == MAP_FAILED) {
        close(dev->uio_fd);
        dev->uio_fd = -1;
        return false;
    }
    dev->ctrl_reg = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x00);
    dev->data_in  = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x04);
    dev->data_out = (volatile uint32_t *)((uint8_t *)dev->map_base + 0x10);
    return true;
}

void hal_fft_close(hal_fft_dev_t *dev) {
    if (!dev) return;
    if (dev->map_base && dev->map_base != MAP_FAILED) {
        munmap(dev->map_base, 0x1000);
        dev->map_base = MAP_FAILED;
    }
    if (dev->uio_fd >= 0) {
        close(dev->uio_fd);
        dev->uio_fd = -1;
    }
}

void hal_fft_lock(hal_fft_dev_t *dev) {
    if (dev && dev->uio_fd >= 0) {
        flock(dev->uio_fd, LOCK_EX);
    }
}

void hal_fft_unlock(hal_fft_dev_t *dev) {
    if (dev && dev->uio_fd >= 0) {
        flock(dev->uio_fd, LOCK_UN);
    }
}

static inline void hal_wait_fft_complete(volatile uint32_t *ctrl_reg) {
    usleep(2900);
    for (int spin = 0; spin < 100000; ++spin) {
        if ((*ctrl_reg) & 0x02) return;
    }
}

void hal_fft_execute_16k(hal_fft_dev_t *dev, const uint32_t *in_packed, uint32_t *out_packed) {
    *(dev->ctrl_reg) = 0x03; // Reset frame counter
    *(dev->ctrl_reg) = 0x01; // Forward FFT mode

    for (int i = 0; i < L1IF_FFT_SIZE; i++) {
        *(dev->data_in) = in_packed[i];
    }

    hal_wait_fft_complete(dev->ctrl_reg);

    for (int i = 0; i < L1IF_FFT_SIZE; i++) {
        out_packed[i] = *(dev->data_out);
    }
}
