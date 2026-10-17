#include "AcqEng.h"
#include "g2init.h"
#include "L1IFUtil.h"
#include "spc.h"
#include <sys/ioctl.h>

#include <cmath>
#include <vector>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <cstdio>
#include <cstdlib>
#include <algorithm>

// --- BULLETPROOF HARDWARE READ SHIELD ---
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

    spc_fd = open("/dev/spc", O_RDWR);
    if (spc_fd < 0) {
        perror("[-] AcqEng: Failed to open /dev/spc");
    }
}

AcquisitionEngine::~AcquisitionEngine() {
    if (map_base && map_base != MAP_FAILED) munmap(map_base, 0x1000);
    if (uio_fd >= 0) close(uio_fd);
    if (spc_fd >= 0) close(spc_fd);
}

std::vector<ComplexSample> AcquisitionEngine::capture_baseband(int snap_fd, int ms_to_process) {
    int total_samples = ReceiverConfig::SAMPLES_PER_MS * ms_to_process;
    std::vector<ComplexSample> baseband(total_samples);
    
    void* map_snap = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, snap_fd, 0);
    if (map_snap == MAP_FAILED) return baseband;

    volatile uint32_t* snap_fifo = (volatile uint32_t*)map_snap;
    std::vector<uint32_t> raw_buffer(2046 * ms_to_process);

    // 1. Assert arm (1) to halt capturing_state in the FPGA so snap_irq_o stops firing
    snap_fifo[2] = 1;
    usleep(10);

    // 2. While FPGA snap_irq_o is halted, unmask and drain any stale latched IRQ in the PLIC / UIO
    int flags = fcntl(snap_fd, F_GETFL, 0);
    fcntl(snap_fd, F_SETFL, flags | O_NONBLOCK);
    uint32_t unmask = 1, irq_count = 0;
    for (int f = 0; f < 3; ++f) {
        if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}
        usleep(5);
        while (read(snap_fd, &irq_count, sizeof(irq_count)) > 0) {}
    }
    fcntl(snap_fd, F_SETFL, flags);

    // 3. Generate a clean arm_edge pulse now that PLIC is flushed, and leave IRQ unmasked
    snap_fifo[2] = 0;
    usleep(5);
    snap_fifo[2] = 1;
    usleep(5);
    snap_fifo[2] = 0;

    // Ensure UIO interrupt is unmasked for m = 0
    if (write(snap_fd, &unmask, sizeof(unmask)) > 0) {}

    bool first_capture = true;

    for (int m = 0; m < ms_to_process; m++) {
        // Block until the exact end of millisecond m (epoch_cnt == 2045 && pack_cnt == 7)
        if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) {}

        // Immediately re-unmask UIO for the next millisecond (m + 1)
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
        unpackL1IF_LUT(byte_ptr[i], bvf_lut, baseband[(i * 2)], baseband[(i * 2) + 1]);
    }
    return baseband;
}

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
}

std::vector<ComplexSample> AcquisitionEngine::load_carrier_bin(int bin) {
    std::vector<ComplexSample> carrier(ReceiverConfig::PCS_FFT_SIZE, {0, 0});
    generate_carrier_16368(bin * 500.0, carrier);
    return carrier;
}

AcquisitionResult AcquisitionEngine::acquire_target(int prn, int min_bin, int max_bin, const std::vector<ComplexSample>& baseband, int ms_to_process) {
    AcquisitionResult res = {false, prn, 0, 0, 0.0f, 0, 0.0f, 0.0};
    if (map_base == MAP_FAILED) return res;

    std::vector<ComplexSample> prn_fft = load_prn_spectrum(prn);
    if (prn_fft[0].i == 0 && prn_fft[0].q == 0) return res;

    float best_snr = 0;
    int best_doppler = 0;
    int best_idx = 0;

    std::vector<ComplexSample> fwd_bins(ReceiverConfig::PCS_FFT_SIZE);
    std::vector<ComplexSample> carrier(ReceiverConfig::SAMPLES_PER_MS);

    // Sweep in 250 Hz steps across [min_bin*500 - 250, max_bin*500 + 250] so we never miss half-bin targets!
    int min_freq = (min_bin * 500) - 250;
    int max_freq = (max_bin * 500) + 250;

    for (int freq_hz = min_freq; freq_hz <= max_freq; freq_hz += 250) {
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
                    
                    // CRITICAL FIX: Multiply by CONJUGATE of carrier (matching sweep.cpp!)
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

        uint64_t max_mag = 0, sum_mag = 0; 
        int max_idx = 0;
        for (int i = 0; i < ReceiverConfig::SAMPLES_PER_MS; i++) {
            if (integrated_peaks[i] > max_mag) {
                max_mag = integrated_peaks[i];
                max_idx = i;
            }
            sum_mag += integrated_peaks[i];
        }

        uint64_t avg_mag = sum_mag / ReceiverConfig::SAMPLES_PER_MS; 
        float snr = (avg_mag > 0) ? (float)max_mag / avg_mag : 0;

        if (snr > best_snr) {
            best_snr = snr;
            best_doppler = freq_hz;
            best_idx = max_idx;
        }
    }

    if (best_snr > 10.5f) {
        res.found = true;
        res.doppler_hz = best_doppler;
        res.snr = best_snr;
        
        res.sample_idx = best_idx % ReceiverConfig::SAMPLES_PER_MS;
        
        float code_phase = res.sample_idx / (float)ReceiverConfig::SAMPLES_PER_CHIP;
        res.code_nco = ReceiverConfig::CODE_FREQ_HZ + (best_doppler * (1.023f / 1575.42f));
        res.optimal_chip = (ReceiverConfig::CA_CHIPS - (int)code_phase + 2) % ReceiverConfig::CA_CHIPS;
        if (res.optimal_chip < 0) res.optimal_chip += ReceiverConfig::CA_CHIPS;
        
        res.code_phase = (double)res.optimal_chip; 
    }
    return res;
}

AcquisitionResult AcquisitionEngine::refine_target(
    int prn, double coarse_doppler, double coarse_chip, 
    SpscRingBuffer<TrackingEpochSnapshot, RING_BUFFER_SIZE>* ring_buffer,
    std::function<void(const TrackingEpochSnapshot&)> on_epoch) 
{
    AcquisitionResult res = {false, prn, 0.0, 0, 0.0f, 0, 0.0f, 0.0};
    if (spc_fd < 0 || !ring_buffer) return res;

    double real_if = 4092000.0;
    double real_code = 1023000.0;
    double tcxo_hz = 16368000.0;

    G2INIT ca_engine(prn, 0);

    auto read_channel_power = [&](int chip_int, double test_doppler, uint8_t nms_val = 0) -> int64_t {
        uint32_t seed_carr = (uint32_t)(((real_if + test_doppler) / tcxo_hz) * 4294967296.0);
        uint32_t seed_code = (uint32_t)(((real_code - (test_doppler / 1540.0f)) / tcxo_hz) * 4294967296.0);
        
        channel_config_t cfg = {0};
        cfg.channel_idx = 7;
        cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
        cfg.spacing     = 8;
        cfg.nms         = nms_val;
        cfg.carr_freq   = seed_carr;
        cfg.code_freq   = seed_code;
        cfg.g1_seed     = ca_engine.G1a[chip_int];
        cfg.g2_seed     = ca_engine.G2a[chip_int];
        cfg.code_phase  = chip_int;

        TrackingEpochSnapshot snap = {};
        while (ring_buffer->pop(snap)) {
            if (on_epoch) on_epoch(snap);
        }
        ioctl(spc_fd, SPC_IOC_CONFIG_CH, &cfg);

        int wait_epochs = (nms_val == 1) ? 3 : 2;
        for (int epoch = 0; epoch < wait_epochs; ++epoch) {
            bool got_new = false;
            while (!got_new) {
                if (ring_buffer->pop(snap)) {
                    if (on_epoch) on_epoch(snap);
                    got_new = true;
                } else {
                    usleep(200);
                }
            }
        }

        const auto& ch7 = snap.channels[7];
        return ((int64_t)ch7.i_prompt * ch7.i_prompt) + ((int64_t)ch7.q_prompt * ch7.q_prompt);
    };

   // 1. TARGETED +/- 6 CHIP HARDWARE SWEEP (26ms instead of 2.05s!)
    int64_t peak_power = 0;
    int center_chip = ((int)std::round(coarse_chip) % 1023 + 1023) % 1023;
    int target_chip = center_chip;

    for (int offset = -6; offset <= 6; offset++) {
        int test_chip = (center_chip + offset + 1023) % 1023;
        int64_t pwr = read_channel_power(test_chip, coarse_doppler, 0);
        if (pwr > peak_power) {
            peak_power = pwr;
            target_chip = test_chip;
        }
    }

    // Because a 13-chip sweep only takes 26ms, kinematic drift is < 0.1 chips!
    int launch_chip = target_chip;

    // 2. TRUE NOISE FLOOR ESTIMATION
    int noise_offsets[6] = {
        launch_chip + 5, launch_chip - 5,
        launch_chip + 10, launch_chip - 10,
        launch_chip + 15, launch_chip - 15
    };
    int64_t noise_sum = 0;
    int noise_samples = 0;

    for (int n_offset : noise_offsets) {
        int safe_offset = n_offset;
        if (safe_offset >= 1023) safe_offset -= 1023;
        if (safe_offset < 0) safe_offset += 1023;

        int64_t npwr = read_channel_power(safe_offset, coarse_doppler, 0);
        noise_sum += npwr;
        noise_samples++;
    }

    int64_t noise_floor = (noise_samples > 0) ? (noise_sum / noise_samples) : 1;
    if (noise_floor <= 0) noise_floor = 1;

    res.snr = 10.0f * log10f((float)peak_power / (float)noise_floor);
    printf("          [DEBUG] FFT Chip: %4.1f | HW Chip: %4d | Launch Chip: %4d | Peak Mag: %lld | Noise Mag: %lld | HW SNR: %4.1f dB\n", 
           coarse_chip, target_chip, launch_chip, (long long)peak_power, (long long)noise_floor, res.snr);

    if (res.snr < 10.0f) {
        return res;
    }

    // 3. HARDWARE VERNIER FREQUENCY SWEEP (+/- 500 Hz)
    int64_t best_freq_pwr = 0;
    double best_doppler = coarse_doppler;
    printf("          [HANDOFF] Executing Vernier Frequency Sweep (+/- 500 Hz)...\n");

    for (int dop_offset = -500; dop_offset <= 500; dop_offset += 50) {
        double test_doppler = coarse_doppler + dop_offset;
        int64_t pwr = read_channel_power(launch_chip, test_doppler, 1);
        if (pwr > best_freq_pwr) {
            best_freq_pwr = pwr;
            best_doppler = test_doppler;
        }
    }

    res.found = true;
    res.doppler_hz = best_doppler;
    res.code_phase = launch_chip;

    return res;
}