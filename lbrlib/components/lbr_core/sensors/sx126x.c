#include "lbr/part_sx126x.h"

/* Semtech SX1261/2 parameter encodings. References: "SX1261/2 Data Sheet"
 * DS.SX1261-2.W.APP Rev 2.2 (DS below), sections as cited per function. */

uint32_t lbr_sx126x_rf_freq(uint32_t freq_hz)
{
    /* DS 13.4.1: RF frequency = RfFreq * Fxtal / 2^25, Fxtal = 32 MHz. Rounded
     * to the nearest PLL step (about 0.95 Hz). */
    return (uint32_t)((((uint64_t)freq_hz << 25) + 16000000u) / 32000000u);
}

void lbr_sx126x_image_cal(uint32_t freq_hz, uint8_t out[2])
{
    /* DS 9.2.1, Table 9-2: image calibration over the ISM bands. */
    static const struct {
        uint16_t lo_mhz, hi_mhz;
        uint8_t  freq1, freq2;
    } bands[] = {
        {430, 440, 0x6B, 0x6F}, {470, 510, 0x75, 0x81}, {779, 787, 0xC1, 0xC5},
        {863, 870, 0xD7, 0xDB}, {902, 928, 0xE1, 0xE9},
    };
    uint32_t mhz_floor = freq_hz / 1000000u;
    uint32_t mhz_ceil  = (freq_hz + 999999u) / 1000000u;
    for (size_t i = 0; i < sizeof bands / sizeof bands[0]; i++) {
        if (mhz_floor >= bands[i].lo_mhz && mhz_ceil <= bands[i].hi_mhz) {
            out[0] = bands[i].freq1;
            out[1] = bands[i].freq2;
            return;
        }
    }
    /* Other frequencies: DS 9.2.1 sx126x_cal_img_in_mhz, 4 MHz steps, freq1
     * rounded down and freq2 rounded up around the carrier. */
    uint32_t f1 = mhz_floor / 4u;
    uint32_t f2 = (mhz_ceil + 3u) / 4u;
    if (f2 <= f1) {
        f2 = f1 + 1u;
    }
    out[0] = (uint8_t)(f1 > 0xFFu ? 0xFFu : f1);
    out[1] = (uint8_t)(f2 > 0xFFu ? 0xFFu : f2);
}

uint16_t lbr_sx126x_sync_word(uint8_t sx127x_sync_word)
{
    /* Semtech's SX127x -> SX126x mapping: each nibble of the one-byte word
     * becomes the high nibble of a byte whose low nibble is 4. DS Table 12-1
     * gives the two standard results: 0x1424 private, 0x3444 public. */
    uint8_t msb = (uint8_t)((sx127x_sync_word & 0xF0u) | 0x04u);
    uint8_t lsb = (uint8_t)(((sx127x_sync_word & 0x0Fu) << 4) | 0x04u);
    return (uint16_t)((msb << 8) | lsb);
}

int lbr_sx126x_bw_code(uint32_t bw_hz)
{
    /* DS Table 13-48 (the codes are not in bandwidth order). The 7.8, 10.4,
     * 15.6, 20.8, and 41.7 kHz bandwidths (codes 0x00, 0x08, 0x01, 0x09,
     * 0x0A) are not whole numbers of Hz and the link never uses them. */
    switch (bw_hz) {
        case 31250:
            return 0x02;
        case 62500:
            return 0x03;
        case 125000:
            return 0x04;
        case 250000:
            return 0x05;
        case 500000:
            return 0x06;
        default:
            return -1;
    }
}

size_t lbr_sx126x_modulation_params(const lbr_lora_modem_t *m, uint8_t out[4])
{
    int bw = lbr_sx126x_bw_code(m->bw_hz);
    /* SF5..SF12 (Table 13-47: the code is the SF), CR 4/5..4/8 = 1..4
     * (Table 13-49, without the long-interleaver codes 5..7). */
    if (bw < 0 || m->sf < 5 || m->sf > 12 || m->cr < 1 || m->cr > 4) {
        return 0;
    }
    out[0] = m->sf;
    out[1] = (uint8_t)bw;
    out[2] = m->cr;
    out[3] = lbr_lora_ldro(m) ? 0x01u : 0x00u; /* Table 13-50 */
    return 4;
}

size_t lbr_sx126x_packet_params(const lbr_lora_modem_t *m, uint8_t payload_len, bool invert_iq,
                                uint8_t out[6])
{
    out[0] = (uint8_t)(m->preamble >> 8); /* Table 13-66, MSB first */
    out[1] = (uint8_t)m->preamble;        /* */
    out[2] = m->implicit ? 0x01u : 0x00u; /* Table 13-67: 0 = explicit header */
    out[3] = payload_len;                 /* Table 13-68 */
    out[4] = m->crc ? 0x01u : 0x00u;      /* Table 13-69 */
    out[5] = invert_iq ? 0x01u : 0x00u;   /* Table 13-70 */
    return 6;
}

void lbr_sx126x_tx_config(int dbm, uint8_t pa_config[4], uint8_t tx_params[2])
{
    pa_config[0] = 0x04; /* paDutyCycle: the SX1262 maximum (DS 13.1.14 caution) */
    pa_config[1] = 0x07; /* hpMax: the maximum for +22 dBm */
    pa_config[2] = 0x00; /* deviceSel: SX1262 */
    pa_config[3] = 0x01; /* paLut: always 0x01 */
    if (dbm < -9) {
        dbm = -9;
    }
    if (dbm > 22) {
        dbm = 22;
    }
    tx_params[0] = (uint8_t)(int8_t)dbm; /* two's complement: -9 = 0xF7, +22 = 0x16 */
    tx_params[1] = 0x04;                 /* SET_RAMP_200U */
}

int lbr_sx126x_tcxo_code(uint32_t mv)
{
    static const uint16_t volts[] = {1600, 1700, 1800, 2200, 2400, 2700, 3000, 3300};
    for (size_t i = 0; i < sizeof volts / sizeof volts[0]; i++) {
        if (volts[i] == mv) {
            return (int)i;
        }
    }
    return -1;
}

uint32_t lbr_sx126x_time_steps(uint32_t us)
{
    /* One step is 15.625 us = 1000/64 us. */
    uint64_t steps = ((uint64_t)us * 64u + 999u) / 1000u;
    return steps > 0xFFFFFEu ? 0xFFFFFEu : (uint32_t)steps;
}

uint8_t lbr_sx126x_tx_modulation_fix(uint8_t reg, uint32_t bw_hz)
{
    /* DS 15.1.2: before each transmission, bit 2 of 0x0889 is 0 for LoRa BW
     * 500 kHz and 1 for every other bandwidth. */
    return bw_hz == 500000u ? (uint8_t)(reg & ~0x04u) : (uint8_t)(reg | 0x04u);
}

uint8_t lbr_sx126x_tx_clamp_fix(uint8_t reg)
{
    /* DS 15.2.2: on the SX1262, set bits 4:1 of TxClampConfig to 1111 after
     * power-on reset or a cold-start wake-up. */
    return (uint8_t)(reg | 0x1Eu);
}

uint8_t lbr_sx126x_iq_polarity_fix(uint8_t reg, bool invert_iq)
{
    /* DS 15.4.2: bit 2 of 0x0736 is 0 with inverted IQ, 1 with standard IQ. */
    return invert_iq ? (uint8_t)(reg & ~0x04u) : (uint8_t)(reg | 0x04u);
}

void lbr_sx126x_packet_status(const uint8_t raw[3], lbr_sx126x_packet_status_t *out)
{
    /* DS Table 13-80: RSSI = -RssiPkt/2 dBm, SNR = SnrPkt/4 dB (two's
     * complement), signal RSSI = -SignalRssiPkt/2 dBm. */
    out->rssi_x2        = (int16_t)-(int16_t)raw[0];
    out->snr_x4         = (int16_t)(int8_t)raw[1];
    out->signal_rssi_x2 = (int16_t)-(int16_t)raw[2];
}
