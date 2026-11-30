#include <stdio.h>
#include <string.h>

#include "lbr/part_ads131m08.h"

/* Pure part of the TI ADS131M08 driver; see lbr/part_ads131m08.h for the
 * datasheet references (SBAS950B). */

uint16_t lbr_ads131m08_cmd_rreg(uint8_t addr, uint8_t count)
{
    return (uint16_t)(0xA000u | ((addr & 0x3Fu) << 7) | ((uint8_t)(count - 1u) & 0x7Fu));
}

uint16_t lbr_ads131m08_cmd_wreg(uint8_t addr, uint8_t count)
{
    return (uint16_t)(0x6000u | ((addr & 0x3Fu) << 7) | ((uint8_t)(count - 1u) & 0x7Fu));
}

uint16_t lbr_ads131m08_wreg_ack(uint8_t addr, uint8_t count)
{
    return (uint16_t)(0x4000u | ((addr & 0x3Fu) << 7) | ((uint8_t)(count - 1u) & 0x7Fu));
}

uint16_t lbr_ads131m08_crc16(const uint8_t *data, size_t n)
{
    uint16_t crc = 0xFFFFu; /* seed FFFFh (8.3.12) */
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

int32_t lbr_ads131m08_sign24(uint32_t raw)
{
    raw &= 0xFFFFFFu;
    return (raw & 0x800000u) ? (int32_t)raw - 0x1000000 : (int32_t)raw;
}

static void put_word16(uint8_t *w, uint16_t v)
{
    w[0] = (uint8_t)(v >> 8);
    w[1] = (uint8_t)v;
    w[2] = 0; /* 16-bit words are MSB aligned, LSBs zero-padded (8.5.1.8) */
}

void lbr_ads131m08_frame(uint8_t out[LBR_ADS131M08_FRAME_BYTES], uint16_t cmd, const uint16_t *regs,
                         size_t n_regs)
{
    memset(out, 0, LBR_ADS131M08_FRAME_BYTES);
    put_word16(out, cmd);
    for (size_t i = 0; regs != NULL && i < n_regs && i < LBR_ADS131M08_CHANNELS; i++) {
        put_word16(out + LBR_ADS131M08_WORD_BYTES * (1u + i), regs[i]);
    }
}

bool lbr_ads131m08_decode(const uint8_t in[LBR_ADS131M08_FRAME_BYTES], lbr_ads131m08_frame_t *f)
{
    const size_t w   = LBR_ADS131M08_WORD_BYTES;
    const size_t crc = w * (1u + LBR_ADS131M08_CHANNELS); /* offset of the CRC word */
    f->response      = (uint16_t)((in[0] << 8) | in[1]);
    for (size_t c = 0; c < LBR_ADS131M08_CHANNELS; c++) {
        const uint8_t *p = in + w * (1u + c);
        f->code[c] = lbr_ads131m08_sign24(((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]);
    }
    f->crc    = (uint16_t)((in[crc] << 8) | in[crc + 1]);
    f->crc_ok = lbr_ads131m08_crc16(in, crc) == f->crc; /* covers every word before it */
    return f->crc_ok;
}

int lbr_ads131m08_gain_code(unsigned gain)
{
    for (int code = 0; code < 8; code++) {
        if (gain == (1u << code)) {
            return code;
        }
    }
    return -1;
}

uint16_t lbr_ads131m08_gain_reg(unsigned code)
{
    code &= 7u;
    return (uint16_t)(code | (code << 4) | (code << 8) | (code << 12));
}

uint16_t lbr_ads131m08_clock_reg(unsigned osr_code)
{
    return (uint16_t)(LBR_ADS131M08_CLOCK_CH_EN_ALL | LBR_ADS131M08_CLOCK_XTAL_DIS |
                      ((osr_code & 7u) << LBR_ADS131M08_CLOCK_OSR_SHIFT) |
                      LBR_ADS131M08_CLOCK_PWR_HR);
}

bool lbr_ads131m08_clipped(int32_t code)
{
    return code >= LBR_ADS131M08_CODE_MAX || code <= LBR_ADS131M08_CODE_MIN;
}

float lbr_ads131m08_code_to_uv(int32_t code, unsigned gain)
{
    return (float)code * (LBR_ADS131M08_VREF_UV / (float)gain) / 8388608.0f; /* 2^23 */
}

bool lbr_ads131m08_cal_valid(const lbr_ads131m08_cal_t *cal)
{
    return cal != NULL && lbr_ads131m08_gain_code(cal->gain) >= 0 &&
           (cal->bridge == LBR_BRIDGE_FULL || cal->bridge == LBR_BRIDGE_HALF ||
            cal->bridge == LBR_BRIDGE_QUARTER) &&
           cal->excitation_mv > 0 && cal->gauge_factor_x1000 > 0;
}

float lbr_ads131m08_microstrain(const lbr_ads131m08_cal_t *cal, size_t ch, int32_t code)
{
    float v_uv = lbr_ads131m08_code_to_uv(code, cal->gain);
    if (cal->zeroed && ch < LBR_ADS131M08_CHANNELS) {
        v_uv -= cal->zero_uv[ch];
    }
    /* 1e6 x k x (v_uv x 1e-6 / (mV / 1000)) / (gf_x1000 / 1000)
     *   = k x v_uv x 1e6 / (mV x gf_x1000) */
    return (float)cal->bridge * v_uv * 1.0e6f /
           ((float)cal->excitation_mv * (float)cal->gauge_factor_x1000);
}

static void set_err(char *err, size_t err_len, const char *msg, unsigned index)
{
    if (err != NULL && err_len > 0) {
        snprintf(err, err_len, "zero offset %u: %s", index + 1u, msg);
    }
}

static const char *skip_spaces(const char *p)
{
    while (*p == ' ') {
        p++;
    }
    return p;
}

/* One strict decimal number ([+-]digits[.digits] or [+-].digits); NULL if none. */
static const char *parse_decimal(const char *p, double *out)
{
    double sign = 1.0;
    if (*p == '+' || *p == '-') {
        sign = *p == '-' ? -1.0 : 1.0;
        p++;
    }
    double v      = 0.0;
    int    digits = 0;
    while (*p >= '0' && *p <= '9') {
        if (digits < 12) {
            v = v * 10.0 + (double)(*p - '0');
        }
        digits++;
        p++;
    }
    if (*p == '.') {
        p++;
        double scale = 0.1;
        while (*p >= '0' && *p <= '9') {
            v += scale * (double)(*p - '0');
            scale *= 0.1;
            digits++;
            p++;
        }
    }
    if (digits == 0 || digits > 12) {
        return NULL;
    }
    *out = sign * v;
    return p;
}

int lbr_ads131m08_parse_zero_uv(const char *text, float out[LBR_ADS131M08_CHANNELS], char *err,
                                size_t err_len)
{
    for (size_t i = 0; i < LBR_ADS131M08_CHANNELS; i++) {
        out[i] = 0.0f;
    }
    if (err != NULL && err_len > 0) {
        err[0] = '\0';
    }
    if (text == NULL || *skip_spaces(text) == '\0') {
        return 0; /* not zeroed */
    }
    const char *p = text;
    float       v[LBR_ADS131M08_CHANNELS];
    for (unsigned i = 0; i < LBR_ADS131M08_CHANNELS; i++) {
        double d;
        p               = skip_spaces(p);
        const char *end = parse_decimal(p, &d);
        if (end == NULL) {
            set_err(err, err_len, "not a decimal number of microvolts", i);
            return -1;
        }
        if (d > (double)LBR_ADS131M08_VREF_UV || d < -(double)LBR_ADS131M08_VREF_UV) {
            set_err(err, err_len, "beyond the +/-1.2 V input range", i);
            return -1;
        }
        v[i] = (float)d;
        p    = skip_spaces(end);
        if (i + 1u < LBR_ADS131M08_CHANNELS) {
            if (*p != ',') {
                set_err(err, err_len, *p == '\0' ? "missing (eight are needed)" : "bad separator",
                        i + 1u);
                return -1;
            }
            p++;
        }
    }
    if (*p != '\0') {
        set_err(err, err_len, "unexpected text after it (eight values are needed)",
                LBR_ADS131M08_CHANNELS - 1u);
        return -1;
    }
    memcpy(out, v, sizeof v);
    return 1;
}

static const char *bridge_name(lbr_bridge_t b)
{
    switch (b) {
        case LBR_BRIDGE_FULL:
            return "full";
        case LBR_BRIDGE_HALF:
            return "half";
        case LBR_BRIDGE_QUARTER:
            return "quarter";
    }
    return "invalid";
}

size_t lbr_ads131m08_params(const lbr_ads131m08_cal_t *cal, char *buf, size_t cap)
{
    if (buf == NULL || cap == 0) {
        return 0;
    }
    int n = snprintf(buf, cap,
                     "ads131m08 gain=%u osr=16384 odr_sps=%u bridge=%s excitation_mv=%u "
                     "gf_x1000=%u zero_uv=%s",
                     (unsigned)cal->gain, LBR_ADS131M08_ODR_SPS, bridge_name(cal->bridge),
                     (unsigned)cal->excitation_mv, (unsigned)cal->gauge_factor_x1000,
                     cal->zeroed && cal->zero_text != NULL ? cal->zero_text : "none");
    if (n < 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n < cap ? (size_t)n : cap - 1;
}
