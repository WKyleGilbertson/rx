#include "AcqEng.h"
#include "g2init.h"
#include "l1ifutil.h"

#include <cmath>
#include <vector>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/file.h>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

__attribute__((optimize("O0"), noinline))
void strict_apb_read(volatile uint32_t* fifo, uint32_t* buffer, int words) {
    for (int i = 0; i < words; i++) {
        buffer[i] = fifo[0]; 
    }
}

static inline void wait_fft_complete(volatile uint32_t *ctrl_reg) {
    usleep(2900);
    for (int spin = 0; spin < 100000; ++spin) {
        if ((*ctrl_reg) & 0x02) return;
    }
}

static void generate_carrier_16368(double doppler_hz, std::vector<ComplexSample> &carrier) {
    const double dtheta = 2.0 * M_PI * (ReceiverConfig::L1_IF_HZ + doppler_hz) / ReceiverConfig::DEF_SAMPLE_RATE;
    for (int n = 0; n < ReceiverConfig::SAMPLES_PER_MS; ++n) {
        double theta = dtheta * n;
        carrier[n].i = (int16_t)std::lrint(-32767.0 * std::sin(theta));
        carrier[n].q = (int16_t)std::lrint( 32767.0 * std::cos(theta));
    }
}

AcquisitionEngine::AcquisitionEngine() {
    uio_fd = open("/dev/uio0", O_RDWR);
    if (uio_fd >= 0) {
        map_base = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, uio_fd, 0);
        ctrl_reg = (volatile uint32_t *)((uint8_t *)map_base + 0x00);
        data_in  = (volatile uint32_t *)((uint8_t *)map_base + 0x04);
        data_out = (volatile uint32_t *)((uint8_t *)map_base + 0x10);
    } else {
        map_base = MAP_FAILED;
        perror("[-] AcqEng: Failed to open /dev/uio0");
    }
}

AcquisitionEngine::~AcquisitionEngine() {
    if (map_base && map_base != MAP_FAILED) munmap(map_base, 0x1000);
    if (uio_fd >= 0) close(uio_fd);
}

std::vector<ComplexSample> AcquisitionEngine::capture_baseband(int snap_fd, int ms_to_process) {
    flock(snap_fd, LOCK_EX);
    int total_samples = ReceiverConfig::SAMPLES_PER_MS * ms_to_process;
    std::vector<ComplexSample> baseband(total_samples);
    
    void* map_snap = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, snap_fd, 0);
    if (map_snap == MAP_FAILED) {
        flock(snap_fd, LOCK_UN);
        return {};
    }

    volatile uint32_t* snap_fifo = (volatile uint32_t*)map_snap;
    std::vector<uint32_t> raw_buffer(2046 * ms_to_process);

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
        strict_apb_read(snap_fifo, &raw_buffer[m * 2046], 2046);
    }
    munmap(map_snap, 4096);

    const UnpackEntry* bvf_lut = GetLUT_BVF();
    uint8_t* byte_ptr = reinterpret_cast<uint8_t*>(raw_buffer.data());
    
    for (size_t i = 0; i < raw_buffer.size() * sizeof(uint32_t); i++) {
        unpackL1IF_LUT(byte_ptr[i], bvf_lut, &baseband[(i * 2)], &baseband[(i * 2) + 1]);
    }
    flock(snap_fd, LOCK_UN); // <-- Unlocked BEFORE return!
    return baseband;
}

std::vector<ComplexSample> AcquisitionEngine::get_prn_spectrum(int prn) {
    auto it = prn_spectrum_cache_.find(prn);
    if (it != prn_spectrum_cache_.end()) {
        return it->second;
    }

    g2init_t ca_ctx;
    g2init(&ca_ctx, (uint8_t)prn);

    std::vector<ComplexSample> spectrum(ReceiverConfig::PCS_FFT_SIZE);

    *ctrl_reg = 0x03; // Reset FFT
    *ctrl_reg = 0x01; // Forward FFT mode

    for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
        int16_t chip_val = 0;
        if (i < ReceiverConfig::SAMPLES_PER_MS) {
            int chip_idx = i / ReceiverConfig::SAMPLES_PER_CHIP; // i / 16
            // Scale the +1/-1 chips to match previous offline scaling amplitude
            chip_val = (int16_t)(ca_ctx.CODE[chip_idx] * 2048);
        }
        *data_in = ((uint32_t)0 << 16) | (uint16_t)chip_val;
    }

    wait_fft_complete(ctrl_reg);

    for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
        uint32_t out_val = *data_out;
        int16_t re = (int16_t)(out_val & 0xFFFF);
        int16_t im = (int16_t)((out_val >> 16) & 0xFFFF);
        
        spectrum[i].i = re;
        spectrum[i].q = -im; // Store complex conjugate for correlation
    }

    prn_spectrum_cache_[prn] = spectrum;
    return spectrum;
}
/*
std::vector<ComplexSample> AcquisitionEngine::load_prn_spectrum(int prn) {
    std::vector<ComplexSample> spectrum(ReceiverConfig::PCS_FFT_SIZE);
    char prn_file[128];
    snprintf(prn_file, sizeof(prn_file), "/usr/local/l1if/CAspec/PRN%03d_16384.bin", prn);
    FILE *fp = fopen(prn_file, "rb");
    if (!fp) {
        snprintf(prn_file, sizeof(prn_file), "CAspec/PRN%03d_16384.bin", prn);
        fp = fopen(prn_file, "rb");
    }
    if (fp) {
        size_t r = fread(spectrum.data(), sizeof(ComplexSample), ReceiverConfig::PCS_FFT_SIZE, fp);
        (void)r;
        fclose(fp);
    }
    return spectrum;
} */

AcquisitionResult AcquisitionEngine::acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample>& baseband, int ms_to_process) {
    AcquisitionResult res = {false, prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
    if (map_base == MAP_FAILED) return res;

    std::vector<ComplexSample> prn_fft = get_prn_spectrum(prn);
    //std::vector<ComplexSample> prn_fft = load_prn_spectrum(prn);
    if (prn_fft[0].i == 0 && prn_fft[0].q == 0) return res;
    flock(uio_fd, LOCK_EX);

    float best_snr = 0.0f;
    int best_doppler = 0;
    int best_idx = 0;

    std::vector<ComplexSample> fwd_bins(ReceiverConfig::PCS_FFT_SIZE);
    std::vector<ComplexSample> carrier(ReceiverConfig::SAMPLES_PER_MS);

    auto test_freq = [&](int freq_hz) {
        generate_carrier_16368((double)freq_hz, carrier);
        std::vector<uint64_t> integrated_peaks(ReceiverConfig::PCS_FFT_SIZE, 0); 

        for (int ms = 0; ms < ms_to_process; ms++) {
            int64_t sum_i = 0, sum_q = 0;
            for (int i = 0; i < ReceiverConfig::SAMPLES_PER_MS; i++) {
                int bb_idx = (ms * ReceiverConfig::SAMPLES_PER_MS) + i;
                sum_i += baseband[bb_idx].i;
                sum_q += baseband[bb_idx].q;
            }
            float mean_i = (float)sum_i / ReceiverConfig::SAMPLES_PER_MS;
            float mean_q = (float)sum_q / ReceiverConfig::SAMPLES_PER_MS;

            *ctrl_reg = 0x03; 
            *ctrl_reg = 0x01; 

            for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
                int16_t final_i = 0, final_q = 0;
                if (i < ReceiverConfig::SAMPLES_PER_MS) {
                    int bb_idx = (ms * ReceiverConfig::SAMPLES_PER_MS) + i;
                    float bb_i = baseband[bb_idx].i - mean_i;
                    float bb_q = baseband[bb_idx].q - mean_q;
                    
                    float mix_i = (bb_i * carrier[i].i) + (bb_q * carrier[i].q);
                    float mix_q = (bb_q * carrier[i].i) - (bb_i * carrier[i].q);
                    
                    final_i = (int16_t)(mix_i / 6.0f);
                    final_q = (int16_t)(mix_q / 6.0f);
                }
                *data_in = ((uint32_t)(uint16_t)final_q << 16) | (uint16_t)final_i;
            }

            wait_fft_complete(ctrl_reg);

            for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
                uint32_t out_val = *data_out;
                fwd_bins[i].i = out_val & 0xFFFF;
                fwd_bins[i].q = (out_val >> 16) & 0xFFFF;
            }

            std::vector<int32_t> prod_re_arr(ReceiverConfig::PCS_FFT_SIZE);
            std::vector<int32_t> prod_im_arr(ReceiverConfig::PCS_FFT_SIZE);
            int32_t max_val = 0;

            for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
                int32_t f_re = fwd_bins[i].i, f_im = fwd_bins[i].q;
                int32_t p_re = prn_fft[i].i,  p_im = prn_fft[i].q;

                int32_t p_r = (f_re * p_re) - (f_im * p_im);
                int32_t p_i = (f_re * p_im) + (f_im * p_re);
                p_i = -p_i; 

                prod_re_arr[i] = p_r;
                prod_im_arr[i] = p_i;
                if (std::abs(p_r) > max_val) max_val = std::abs(p_r);
                if (std::abs(p_i) > max_val) max_val = std::abs(p_i);
            }

            int shift = 0;
            while (max_val > 32767) {
                max_val >>= 1;
                shift++;
            }

            *ctrl_reg = 0x03; 
            *ctrl_reg = 0x01; 
            for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
                int16_t safe_re = prod_re_arr[i] >> shift;
                int16_t safe_im = prod_im_arr[i] >> shift;
                *data_in = ((uint32_t)(uint16_t)safe_im << 16) | (uint16_t)safe_re;
            }

            wait_fft_complete(ctrl_reg);

            for (int i = 0; i < ReceiverConfig::PCS_FFT_SIZE; i++) {
                uint32_t out_val = *data_out;
                int16_t raw_re = out_val & 0xFFFF;
                int16_t raw_im = -((out_val >> 16) & 0xFFFF); 
                integrated_peaks[i] += ((int64_t)raw_re * raw_re) + ((int64_t)raw_im * raw_im);
            }
        }

        uint64_t max_mag = 0;
        int max_idx = 0;
        for (int i = 0; i < ReceiverConfig::SAMPLES_PER_MS; i++) {
            if (integrated_peaks[i] > max_mag) {
                max_mag = integrated_peaks[i];
                max_idx = i;
            }
        }

        uint64_t clean_sum = 0;
        int clean_cnt = 0;
        for (int i = 0; i < ReceiverConfig::SAMPLES_PER_MS; i++) {
            int dist = std::abs(i - max_idx);
            if (dist > 16 && dist < (ReceiverConfig::SAMPLES_PER_MS - 16)) {
                clean_sum += integrated_peaks[i];
                clean_cnt++;
            }
        }

        uint64_t avg_mag = (clean_cnt > 0) ? (clean_sum / clean_cnt) : 1;
        float snr = (avg_mag > 0) ? (float)max_mag / (float)avg_mag : 0.0f;

        if (snr > best_snr) {
            best_snr = snr;
            best_doppler = freq_hz;
            best_idx = max_idx;
        }
    };

    if (min_bin == max_bin) {
        // Targeted single-bin Vernier sweep (+/- 300 Hz in 100 Hz steps) ONLY when tracking/refining
        int center_freq = min_bin * 500;
        for (int freq_hz = center_freq - 300; freq_hz <= center_freq + 300; freq_hz += 100) {
            test_freq(freq_hz);
        }
    } else {
        // Pure 500 Hz coarse bin sweep across open-sky range [min_bin..max_bin]
        for (int bin = min_bin; bin <= max_bin; ++bin) {
            test_freq(bin * 500);
        }
    }

    flock(uio_fd, LOCK_UN); // Unlocked safely before return

    if (best_snr > 10.5f) {
        res.found = true;
        res.doppler_hz = (double)best_doppler;
        res.snr = best_snr;
        res.sample_idx = best_idx % ReceiverConfig::SAMPLES_PER_MS;
        
        int rounded_chip = (int)std::round((double)res.sample_idx / (double)ReceiverConfig::SAMPLES_PER_CHIP);
        res.code_nco = ReceiverConfig::CODE_FREQ_HZ + (best_doppler * (1.023f / 1575.42f));
        res.optimal_chip = (ReceiverConfig::CA_CHIPS - rounded_chip + 2) % ReceiverConfig::CA_CHIPS;
        if (res.optimal_chip < 0) res.optimal_chip += ReceiverConfig::CA_CHIPS;
        
        res.code_phase = (double)res.optimal_chip;
    }
    return res;
}