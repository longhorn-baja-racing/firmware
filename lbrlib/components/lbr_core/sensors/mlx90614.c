#include "lbr/part_mlx90614.h"

#include <stdio.h>

/* Melexis MLX90614 framing and conversion (lbr/part_mlx90614.h). */

uint8_t lbr_smbus_pec(const uint8_t *bytes, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            unsigned shifted = (unsigned)crc << 1;
            crc              = (uint8_t)((crc & 0x80u) != 0 ? shifted ^ 0x07u : shifted);
        }
    }
    return crc;
}

bool lbr_mlx90614_word(uint8_t addr, uint8_t cmd, const uint8_t rx[3], uint16_t *word)
{
    const uint8_t msg[5] = {
        (uint8_t)(addr << 1),        /* SA + W */
        cmd,                         /* command */
        (uint8_t)((addr << 1) | 1u), /* SA + R, after the repeated start */
        rx[0],                       /* data LSB */
        rx[1],                       /* data MSB */
    };
    if (lbr_smbus_pec(msg, sizeof msg) != rx[2]) {
        return false;
    }
    *word = (uint16_t)(rx[0] | (rx[1] << 8));
    return true;
}

bool lbr_mlx90614_tobj_c(uint16_t word, float *deg_c, lbr_unavail_reason_t *why)
{
    if ((word & LBR_MLX90614_ERROR_FLAG) != 0) {
        *why = LBR_UNAVAIL_SENSOR_FAULT;
        return false;
    }
    if (word < LBR_MLX90614_TOBJ_RAW_MIN || word >= LBR_MLX90614_TOBJ_RAW_SAT) {
        *why = LBR_UNAVAIL_OUT_OF_RANGE;
        return false;
    }
    /* In double, so the K-to-C offset does not eat the last 0.01 digit. */
    *deg_c = (float)((double)word * LBR_MLX90614_K_PER_LSB - 273.15);
    return true;
}

float lbr_mlx90614_emissivity(uint16_t word)
{
    return (float)word / 65535.0f;
}

size_t lbr_mlx90614_params(bool known, uint16_t word, char *buf, size_t cap)
{
    if (buf == NULL || cap == 0) {
        return 0;
    }
    int n;
    if (!known) {
        n = snprintf(buf, cap, "mlx90614 emissivity=unknown (no answer at boot)");
    } else {
        unsigned milli = ((unsigned)word * 1000u + 32767u) / 65535u; /* rounded */
        n = snprintf(buf, cap, "mlx90614 emissivity=%u.%03u%s", milli / 1000u, milli % 1000u,
                     word == LBR_MLX90614_EMISSIVITY_FACTORY ? " (factory)" : "");
    }
    if (n < 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n < cap ? (size_t)n : cap - 1;
}
