#define _GNU_SOURCE
#include "l1if_hal.h"

#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/file.h>

// =============================================================================
// Baseband Snapshot FIFO (/dev/uio_snap) & CoreFFT (/dev/uio0) HAL
// =============================================================================

#define HAL_SNAP_WORDS_PER_MS 2046

__attribute__((optimize("O0"), noinline))
static void hal_strict_apb_read(volatile uint32_t *fifo, uint32_t *buffer, int words) {
    for (int i = 0; i < words; i++) {
        buffer[i] = fifo[0];
    }
}

static void hal_snap_arm_fifo(hal_snap_dev_t *dev) {
    volatile uint32_t *snap_fifo = dev->snap_fifo;
    snap_fifo[2] = 1;
    usleep(10);

    int flags = fcntl(dev->uio_fd, F_GETFL, 0);
    fcntl(dev->uio_fd, F_SETFL, flags | O_NONBLOCK);
    uint32_t unmask = 1, irq_count = 0;
    for (int f = 0; f < 3; ++f) {
        if (write(dev->uio_fd, &unmask, sizeof(unmask)) > 0) {}
        usleep(5);
        while (read(dev->uio_fd, &irq_count, sizeof(irq_count)) > 0) {}
    }
    fcntl(dev->uio_fd, F_SETFL, flags);

    snap_fifo[2] = 0;
    usleep(5);
    snap_fifo[2] = 1;
    usleep(5);
    snap_fifo[2] = 0;
}

static void hal_snap_unpack_1ms(const uint32_t raw_1ms[HAL_SNAP_WORDS_PER_MS],
                                struct ComplexSample *out_1ms) {
    const struct UnpackEntry *bvf_lut = GetLUT_BVF();
    const uint8_t *byte_ptr = (const uint8_t *)raw_1ms;
    const size_t total_bytes = (size_t)HAL_SNAP_WORDS_PER_MS * sizeof(uint32_t);
    for (size_t i = 0; i < total_bytes; ++i) {
        unpackL1IF_LUT(byte_ptr[i], bvf_lut, &out_1ms[i * 2U], &out_1ms[i * 2U + 1U]);
    }
}

bool hal_snap_open(hal_snap_dev_t *dev) {
    if (!dev) return false;
    memset(dev, 0, sizeof(*dev));
    dev->uio_fd = open("/dev/uio_snap", O_RDWR);
    if (dev->uio_fd < 0) {
        dev->map_base = MAP_FAILED;
        return false;
    }
    flock(dev->uio_fd, LOCK_EX);
    dev->map_base = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, dev->uio_fd, 0);
    if (dev->map_base == MAP_FAILED) {
        flock(dev->uio_fd, LOCK_UN);
        close(dev->uio_fd);
        dev->uio_fd = -1;
        return false;
    }
    dev->snap_fifo = (volatile uint32_t *)dev->map_base;
    dev->snap_fifo[2] = 1;
    return true;
}

void hal_snap_close(hal_snap_dev_t *dev) {
    if (!dev) return;
    if (dev->snap_fifo) {
        dev->snap_fifo[2] = 1;
        dev->snap_fifo = NULL;
    }
    if (dev->map_base && dev->map_base != MAP_FAILED) {
        munmap(dev->map_base, 4096);
        dev->map_base = MAP_FAILED;
    }
    if (dev->uio_fd >= 0) {
        flock(dev->uio_fd, LOCK_UN);
        close(dev->uio_fd);
        dev->uio_fd = -1;
    }
}

bool hal_snap_capture_1ms(hal_snap_dev_t *dev,
                          struct ComplexSample *out_1ms,
                          uint32_t *out_ts) {
    if (!dev || dev->uio_fd < 0 || !dev->snap_fifo || !out_1ms) return false;

    uint32_t raw_1ms[HAL_SNAP_WORDS_PER_MS];
    uint32_t unmask = 1, irq_count = 0;

    hal_snap_arm_fifo(dev);
    if (write(dev->uio_fd, &unmask, sizeof(unmask)) < 0 ||
        read(dev->uio_fd, &irq_count, sizeof(irq_count)) < 0) {
        dev->snap_fifo[2] = 1;
        return false;
    }

    uint32_t ts = dev->snap_fifo[0];
    if (out_ts) *out_ts = ts;
    hal_strict_apb_read(dev->snap_fifo, raw_1ms, HAL_SNAP_WORDS_PER_MS);
    dev->snap_fifo[2] = 1;

    hal_snap_unpack_1ms(raw_1ms, out_1ms);
    return true;
}

bool hal_snap_capture_ms(int ms_to_process, struct ComplexSample *out_samples) {
    if (ms_to_process <= 0 || !out_samples) return false;

    hal_snap_dev_t dev;
    if (!hal_snap_open(&dev)) return false;

    uint32_t raw_1ms[HAL_SNAP_WORDS_PER_MS];
    uint32_t unmask = 1, irq_count = 0;

    hal_snap_arm_fifo(&dev);
    if (write(dev.uio_fd, &unmask, sizeof(unmask)) > 0) {}

    bool first_capture = true;
    for (int m = 0; m < ms_to_process; m++) {
        if (read(dev.uio_fd, &irq_count, sizeof(irq_count)) < 0) {}
        if (m + 1 < ms_to_process) {
            if (write(dev.uio_fd, &unmask, sizeof(unmask)) > 0) {}
        }
        if (first_capture) {
            uint32_t ts = dev.snap_fifo[0];
            (void)ts;
            first_capture = false;
        }
        hal_strict_apb_read(dev.snap_fifo, raw_1ms, HAL_SNAP_WORDS_PER_MS);
        hal_snap_unpack_1ms(raw_1ms, &out_samples[m * L1IF_SAMPLES_PER_MS]);
    }

    hal_snap_close(&dev);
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
