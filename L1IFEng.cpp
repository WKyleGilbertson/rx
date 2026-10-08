#include "AcqEng.h"
#include "TrkChan.h"
#include "spc.h"
#include "g2init.h"
#include "L1IFUtil.h"

#include <iostream>
#include <vector>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <csignal>
#include <chrono>
#include <cstdio>
#include <cmath>

#define UIO_SPC "/dev/spc"
#define UIO_SNAP "/dev/uio_snap"
#define MAP_SIZE 4096

struct CorrelatorChannel {
    volatile uint32_t control_status; // 0x00
    volatile uint32_t carr_freq;      // 0x04
    volatile uint32_t code_freq;      // 0x08
    volatile uint32_t prn_phase;      // 0x0C
    volatile int32_t latched_INs;     // 0x10
    volatile int32_t latched_QNs;     // 0x14
    volatile int32_t latched_IEs;     // 0x18
    volatile int32_t latched_QEs;     // 0x1C
    volatile int32_t latched_IPs;     // 0x20
    volatile int32_t latched_QPs;     // 0x24
    volatile int32_t latched_ILs;     // 0x28
    volatile int32_t latched_QLs;     // 0x2C
    volatile uint32_t timestamps;     // 0x30
    volatile uint32_t carr_phase;     // 0x34
    volatile uint32_t reserved[18];
};

volatile bool keep_tracking = true;
void sigint_handler(int) { keep_tracking = false; }

std::string current_time_str() {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    return get_iso8601_timestamp(std::chrono::system_clock::to_time_t(now), ms.count());
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <PRN1> [PRN2] [PRN3] ..." << std::endl;
        return 1;
    }
    std::signal(SIGINT, sigint_handler);

    std::vector<int> target_prns;
    for (int i = 1; i < argc; ++i) target_prns.push_back(std::atoi(argv[i]));

    int spc_fd = open(UIO_SPC, O_RDWR);
    if (spc_fd < 0) { perror("Failed to open /dev/spc"); return 1; }
    void *map_spc = mmap(NULL, MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, spc_fd, 0);
    CorrelatorChannel *channels = (CorrelatorChannel *)map_spc;

    int snap_fd = open(UIO_SNAP, O_RDWR);
    if (snap_fd < 0) { perror("Failed to open /dev/uio_snap"); return 1; }

    std::cout << "[" << current_time_str() << "] [+] Buffering live baseband..." << std::endl;
    AcquisitionEngine acq_engine;
    std::vector<ComplexSample> live_buffer = acq_engine.capture_baseband(snap_fd, 4);

    std::vector<ChannelTracker *> active_trackers;
    std::vector<int> active_prns;
    std::vector<FILE*> log_files;
    uint8_t channel_idx = 0;

    for (int prn : target_prns)
    {
        std::cout << "\n========================================================" << std::endl;
        std::cout << "[" << current_time_str() << "] ACQUIRING PRN " << prn << " on Channel " << (int)channel_idx << std::endl;
        std::cout << "========================================================" << std::endl;

        std::cout << "[" << current_time_str() << "] [+] Executing Software FFT Sweep..." << std::endl;
        AcquisitionResult coarse = acq_engine.acquire_target(prn, -20, 20, live_buffer, 2);

        if (!coarse.found) {
            std::cout << "[" << current_time_str() << "] [-] PRN " << prn << " not found (SNR: " << coarse.snr << "). Skipping." << std::endl;
            continue;
        }
        std::cout << "[" << current_time_str() << "]  -> Coarse Peak: Dop " << coarse.doppler_hz 
                  << " Hz | Phase " << coarse.optimal_chip << " | SNR " << coarse.snr << std::endl;

        double real_if = 4092000.0;
        double real_code = 1023000.0;
        double tcxo_hz = 16368000.0; 

        uint32_t base_carr = (uint32_t)(((real_if + coarse.doppler_hz) / tcxo_hz) * 4294967296.0);
        uint32_t base_code = (uint32_t)(((real_code + (coarse.doppler_hz / 1540.0f)) / tcxo_hz) * 4294967296.0);

        G2INIT ca_engine(prn, 0);

        // Flush snap queue before sweep
        int flags = fcntl(snap_fd, F_GETFL, 0);
        fcntl(snap_fd, F_SETFL, flags | O_NONBLOCK);
        uint32_t dummy;
        while (read(snap_fd, &dummy, sizeof(dummy)) > 0) {}
        fcntl(snap_fd, F_SETFL, flags);

        std::cout << "[" << current_time_str() << "] [+] Executing 1D Hardware Chip Sweep (2.0s)..." << std::endl;
        uint64_t max_chip_mag = 0;
        int hardware_chip = -1;
        uint32_t unmask = 1, irq_count;

        for (int chip = 0; chip < 1023; chip++) {
            channel_config_t config = {0};
            config.channel_idx = channel_idx;
            config.ctrl_strobe = SPC_STROBE_ARM_ALL;
            config.spacing = 8;
            config.nms = 0;
            config.carr_freq = base_carr;
            config.code_freq = base_code;
            config.g1_seed = ca_engine.G1a[chip];
            config.g2_seed = ca_engine.G2a[chip];
            config.code_phase = chip;
            ioctl(spc_fd, SPC_IOC_CONFIG_CH, &config);

            for (int w = 0; w < 2; w++) {
                if (write(snap_fd, &unmask, sizeof(unmask)) < 0) break;
                if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) break;
            }

            int32_t ip = channels[channel_idx].latched_IPs;
            int32_t qp = channels[channel_idx].latched_QPs;
            uint64_t mag = (uint64_t)((int64_t)ip * ip + (int64_t)qp * qp);

            if (mag > max_chip_mag) {
                max_chip_mag = mag;
                hardware_chip = chip;
            }
        }

        if (hardware_chip == -1 || max_chip_mag == 0) {
            std::cout << "[" << current_time_str() << "] [-] Hardware sweep failed. Skipping PRN " << prn << "." << std::endl;
            continue;
        }

        float elapsed_seconds = (1023 - hardware_chip) * 0.002f + 0.006f; 
        float code_drift_chips = (coarse.doppler_hz / 1540.0f) * elapsed_seconds;
        int launch_chip = hardware_chip + (int)std::round(code_drift_chips);

        if (launch_chip >= 1023) launch_chip -= 1023;
        if (launch_chip < 0) launch_chip += 1023;

        std::cout << "  [+] True Hardware Peak found at Chip: " << hardware_chip << " (Mag: " << max_chip_mag << ")" << std::endl;
        std::cout << "[" << current_time_str() << "] [+] Kinematic Correction: Code drifted " << code_drift_chips << " chips during sweep." << std::endl;
        std::cout << "[" << current_time_str() << "] [+] Corrected Launch Chip: " << launch_chip << std::endl;

        std::cout << "[" << current_time_str() << "] [+] Initiating Hardware FLL Sweep (+/- 250 Hz)..." << std::endl;
        float refined_doppler = coarse.doppler_hz;
        uint64_t max_freq_mag = 0;

        for (int offset = -250; offset <= 250; offset += 25) {
            float test_doppler = coarse.doppler_hz + offset;
            int32_t offset_word = (int32_t)(offset * 262.40025f);
            uint32_t test_carr = base_carr + offset_word;

            channel_config_t config = {0};
            config.channel_idx = channel_idx;
            config.ctrl_strobe = SPC_STROBE_ARM_ALL;
            config.spacing = 8;
            config.nms = 1;
            config.carr_freq = test_carr;
            config.code_freq = base_code;
            config.g1_seed = ca_engine.G1a[launch_chip];
            config.g2_seed = ca_engine.G2a[launch_chip];
            config.code_phase = launch_chip;
            ioctl(spc_fd, SPC_IOC_CONFIG_CH, &config);

            for(int w = 0; w < 3; w++) {
                if (write(snap_fd, &unmask, sizeof(unmask)) < 0) break;
                if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) break;
            }

            int32_t ip = channels[channel_idx].latched_IPs;
            int32_t qp = channels[channel_idx].latched_QPs;
            uint64_t mag = (uint64_t)((int64_t)ip * ip + (int64_t)qp * qp);

            if (mag > max_freq_mag) {
                max_freq_mag = mag;
                refined_doppler = test_doppler;
            }
        }
        std::cout << "  [+] Hardware FLL Peak found at Dop: " << refined_doppler << " Hz (Mag: " << max_freq_mag << ")" << std::endl;

        uint32_t refined_carr = (uint32_t)(((real_if + refined_doppler) / tcxo_hz) * 4294967296.0);
        uint32_t refined_code = (uint32_t)(((real_code + (refined_doppler / 1540.0f)) / tcxo_hz) * 4294967296.0);

        channel_config_t config = {0};
        config.channel_idx = channel_idx;
        config.ctrl_strobe = SPC_STROBE_ARM_ALL;
        config.spacing = 8;
        config.nms = 0;
        config.carr_freq = refined_carr;
        config.code_freq = refined_code;
        config.g1_seed = ca_engine.G1a[launch_chip];
        config.g2_seed = ca_engine.G2a[launch_chip];
        config.code_phase = launch_chip;
        ioctl(spc_fd, SPC_IOC_CONFIG_CH, &config);

        active_trackers.push_back(new ChannelTracker(refined_doppler));
        active_prns.push_back(prn);
        
        char fname[64];
        snprintf(fname, sizeof(fname), "tracking_prn%02d.csv", prn);
        FILE* f = fopen(fname, "w");
        if (f) fprintf(f, "Epoch,Pi,Pq,Ei,Eq,Li,Lq,Ni,Nq,FLL,PLL,Doppler,Chip,C_N0\n");
        log_files.push_back(f);

        channel_idx++;
    }

    if (active_trackers.empty()) {
        std::cout << "[" << current_time_str() << "] [-] No satellites acquired. Exiting." << std::endl;
        return 0;
    }

    // Flush snap queue before steady-state loop
    int flags = fcntl(snap_fd, F_GETFL, 0);
    fcntl(snap_fd, F_SETFL, flags | O_NONBLOCK);
    uint32_t dummy;
    while (read(snap_fd, &dummy, sizeof(dummy)) > 0) {}
    fcntl(snap_fd, F_SETFL, flags);

    std::cout << "[" << current_time_str() << "] [+] Flushing pipeline..." << std::endl;
    uint32_t unmask = 1, irq_count;
    for (int w = 0; w < 3; w++) {
        if (write(snap_fd, &unmask, sizeof(unmask)) < 0) {}
        if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) {}
    }

    epoch_harvest_t epoch_data;
    uint32_t loop_count = 0;

    std::cout << "[" << current_time_str() << "] [+] Tracking Engaged (Ctrl+C to exit)\n";
    printf(" CH | PRN | Dop(Hz) | FLL(Hz) | PLL(cyc) |  Chip  |   I_P  |   Q_P  | C/N0\n");
    printf("--------------------------------------------------------------------------\n");

    while (keep_tracking) {
        if (write(snap_fd, &unmask, sizeof(unmask)) < 0) break;
        if (read(snap_fd, &irq_count, sizeof(irq_count)) < 0) break;
        
        loop_count++;

        // Read the full 8-channel snapshot directly from memory-mapped channels
        for (uint8_t c = 0; c < active_trackers.size(); c++) {
            epoch_data.ch[c].in = channels[c].latched_INs;
            epoch_data.ch[c].qn = channels[c].latched_QNs;
            epoch_data.ch[c].ie = channels[c].latched_IEs;
            epoch_data.ch[c].qe = channels[c].latched_QEs;
            epoch_data.ch[c].ip = channels[c].latched_IPs;
            epoch_data.ch[c].qp = channels[c].latched_QPs;
            epoch_data.ch[c].il = channels[c].latched_ILs;
            epoch_data.ch[c].ql = channels[c].latched_QLs;

            float live_chip_phase = (float)(channels[c].timestamps & 0xFFFF) / 16.0f;

            channel_nco_update_t upd = active_trackers[c]->process_epoch(epoch_data.ch[c], c);
            ioctl(spc_fd, SPC_IOC_UPDATE_NCO, &upd);

            if (log_files[c]) {
                fprintf(log_files[c], "%u,%d,%d,%d,%d,%d,%d,%d,%d,%f,%f,%f,%f,%f\n",
                    loop_count,
                    epoch_data.ch[c].ip, epoch_data.ch[c].qp,
                    epoch_data.ch[c].ie, epoch_data.ch[c].qe,
                    epoch_data.ch[c].il, epoch_data.ch[c].ql,
                    epoch_data.ch[c].in, epoch_data.ch[c].qn,
                    active_trackers[c]->get_fll_err(),
                    active_trackers[c]->get_pll_err(),
                    active_trackers[c]->get_doppler(),
                    live_chip_phase,
                    active_trackers[c]->get_cn0_dbhz());

                if (loop_count >= 1000) {
                    fclose(log_files[c]);
                    log_files[c] = nullptr;
                    std::cout << "\n[" << current_time_str() << "] [+] PRN " << active_prns[c] << " telemetry log complete (1 second)." << std::endl;
                }
            }

            if (loop_count % 1000 == 0) {
                printf(" %2d | %3d | %7.1f | %7.2f | %8.3f | %6.1f | %6d | %6d | %4.1f\n",
                       c, active_prns[c], active_trackers[c]->get_doppler(),
                       active_trackers[c]->get_fll_err(), active_trackers[c]->get_pll_err(),
                       live_chip_phase, epoch_data.ch[c].ip, epoch_data.ch[c].qp, active_trackers[c]->get_cn0_dbhz());
            }
        }
    }

    std::cout << "\n[" << current_time_str() << "] [+] Terminating Engine." << std::endl;
    for (auto t : active_trackers) delete t;
    for (FILE* f : log_files) if (f) fclose(f);
    munmap(map_spc, MAP_SIZE);
    close(spc_fd);
    close(snap_fd);

    return 0;
}