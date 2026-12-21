#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "l1if_hal.h"
#include "g2init.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

// =============================================================================
// SPC Correlator & Channel Control HAL (/dev/spc)
// =============================================================================

int hal_spc_open(void) {
    return open("/dev/spc", O_RDWR);
}

void hal_spc_close(int spc_fd) {
    if (spc_fd >= 0) {
        close(spc_fd);
    }
}

ssize_t hal_spc_read_epoch(int spc_fd, struct spc_epoch_data *out_epoch) {
    if (spc_fd < 0 || !out_epoch) {
        errno = EINVAL;
        return -1;
    }
    return read(spc_fd, out_epoch, sizeof(*out_epoch));
}

uint8_t hal_spc_clamp_spacing(uint8_t spacing) {
    return spc_clamp_spacing(spacing);
}

uint8_t hal_spc_clamp_nms(uint8_t nms) {
    return spc_clamp_nms(nms);
}

bool hal_spc_validate_config(channel_config_t *cfg) {
    if (!cfg || cfg->channel_idx >= SPC_NUM_CHANNELS) {
        return false;
    }
    cfg->ctrl_strobe = (uint8_t)(cfg->ctrl_strobe & SPC_STROBE_ARM_ALL);
    cfg->spacing     = spc_clamp_spacing(cfg->spacing);
    cfg->nms         = spc_clamp_nms(cfg->nms);
    cfg->g1_seed     = (uint16_t)(cfg->g1_seed & 0x03FFU);
    cfg->g2_seed     = (uint16_t)(cfg->g2_seed & 0x03FFU);
    cfg->code_phase  = (uint16_t)(cfg->code_phase % L1IF_CA_CHIPS);
    return true;
}

int hal_spc_config_channel(int spc_fd,
                           const channel_config_t *cfg,
                           channel_config_t *out_applied_cfg)
{
    if (!cfg) {
        errno = EINVAL;
        return -1;
    }
    channel_config_t safe_cfg = *cfg;
    if (!hal_spc_validate_config(&safe_cfg)) {
        errno = EINVAL;
        return -1;
    }
    if (out_applied_cfg) {
        *out_applied_cfg = safe_cfg;
    }
    if (spc_fd < 0) {
        errno = EBADF;
        return -1;
    }
    return ioctl(spc_fd, SPC_IOC_CONFIG_CH, &safe_cfg);
}

int hal_spc_set_channel_mode(int spc_fd,
                             uint8_t channel_idx,
                             uint8_t spacing,
                             uint8_t nms,
                             channel_config_t *out_applied_cfg)
{
    channel_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.channel_idx = channel_idx;
    cfg.ctrl_strobe = SPC_STROBE_CONFIG;
    cfg.spacing     = spc_clamp_spacing(spacing);
    cfg.nms         = spc_clamp_nms(nms);
    return hal_spc_config_channel(spc_fd, &cfg, out_applied_cfg);
}

int hal_spc_assign_channel(int spc_fd,
                           uint8_t channel_idx,
                           uint8_t prn,
                           double doppler_hz,
                           double code_phase_chips,
                           uint8_t spacing,
                           uint8_t nms,
                           channel_config_t *out_applied_cfg)
{
    if (channel_idx >= SPC_NUM_CHANNELS) {
        errno = EINVAL;
        return -1;
    }

    uint32_t seed_carr = l1if_hz_to_nco(L1IF_IF_HZ + doppler_hz);
    uint32_t seed_code = l1if_hz_to_nco(L1IF_CODE_HZ - (doppler_hz / L1IF_CARR_TO_CODE_RATIO));

    double wrapped = fmod(code_phase_chips, (double)L1IF_CA_CHIPS);
    if (!isfinite(wrapped)) wrapped = 0.0;
    if (wrapped < 0.0) wrapped += (double)L1IF_CA_CHIPS;
    uint16_t chip = (uint16_t)((uint32_t)wrapped % (uint32_t)L1IF_CA_CHIPS);

    g2init_t ca_engine;
    g2init(&ca_engine, prn);

    channel_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.channel_idx = channel_idx;
    cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
    cfg.spacing     = spc_clamp_spacing(spacing);
    cfg.nms         = spc_clamp_nms_for_prn(prn, nms);
    cfg.carr_freq   = seed_carr;
    cfg.code_freq   = seed_code;
    cfg.g1_seed     = ca_engine.G1[chip];
    cfg.g2_seed     = ca_engine.G2[chip];
    cfg.code_phase  = chip;

    // Force a clean G1/G2 toggle edge in hardware even if consecutive assignments share G1
    channel_config_t dummy_cfg = cfg;
    dummy_cfg.g1_seed = (cfg.g1_seed == 0x3FFU) ? 0x1FFU : 0x3FFU;
    (void)hal_spc_config_channel(spc_fd, &dummy_cfg, NULL);

    return hal_spc_config_channel(spc_fd, &cfg, out_applied_cfg);
}

int hal_spc_reset_channel(int spc_fd, uint8_t channel_idx) {
    channel_config_t rst_cfg;
    memset(&rst_cfg, 0, sizeof(rst_cfg));
    rst_cfg.channel_idx = channel_idx;
    rst_cfg.ctrl_strobe = SPC_STROBE_ARM_ALL;
    rst_cfg.spacing     = SPC_SPACING_DEFAULT;
    rst_cfg.nms         = SPC_NMS_1MS;
    rst_cfg.carr_freq   = l1if_freq_to_nco_u32(L1IF_IF_HZ);
    rst_cfg.code_freq   = l1if_freq_to_nco_u32(L1IF_CODE_HZ);
    rst_cfg.g1_seed     = 0x3FFU;
    rst_cfg.g2_seed     = 0x3FFU;
    return hal_spc_config_channel(spc_fd, &rst_cfg, NULL);
}

int hal_spc_update_nco(int spc_fd, const channel_nco_update_t *upd) {
    if (spc_fd < 0 || !upd || upd->channel_idx >= SPC_NUM_CHANNELS) {
        errno = EINVAL;
        return -1;
    }
    return ioctl(spc_fd, SPC_IOC_UPDATE_NCO, upd);
}
