#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/lora_policy.h"

/*
 * Semtech SX1261/SX1262 LoRa transceiver: the command set and the pure
 * parameter encodings (no I/O). The ESP side (lbrlib/components/lbr_links,
 * lora_sx126x_esp.c) sends these over SPI with the BUSY handshake.
 *
 * Source for every constant: Semtech "SX1261/2 Data Sheet", DS.SX1261-2.W.APP
 * Rev 2.2 (Dec 2024), cited below as DS with the section or table number.
 */

/* Opcodes. DS section 11, Tables 11-1 to 11-5. */
#define LBR_SX126X_OP_SET_SLEEP           0x84u
#define LBR_SX126X_OP_SET_STANDBY         0x80u
#define LBR_SX126X_OP_SET_TX              0x83u
#define LBR_SX126X_OP_SET_RX              0x82u
#define LBR_SX126X_OP_SET_REGULATOR_MODE  0x96u
#define LBR_SX126X_OP_CALIBRATE           0x89u
#define LBR_SX126X_OP_CALIBRATE_IMAGE     0x98u
#define LBR_SX126X_OP_SET_PA_CONFIG       0x95u
#define LBR_SX126X_OP_WRITE_REGISTER      0x0Du
#define LBR_SX126X_OP_READ_REGISTER       0x1Du
#define LBR_SX126X_OP_WRITE_BUFFER        0x0Eu
#define LBR_SX126X_OP_READ_BUFFER         0x1Eu
#define LBR_SX126X_OP_SET_DIO_IRQ_PARAMS  0x08u
#define LBR_SX126X_OP_GET_IRQ_STATUS      0x12u
#define LBR_SX126X_OP_CLEAR_IRQ_STATUS    0x02u
#define LBR_SX126X_OP_SET_DIO2_RF_SWITCH  0x9Du
#define LBR_SX126X_OP_SET_DIO3_TCXO       0x97u
#define LBR_SX126X_OP_SET_RF_FREQUENCY    0x86u
#define LBR_SX126X_OP_SET_PACKET_TYPE     0x8Au
#define LBR_SX126X_OP_GET_PACKET_TYPE     0x11u
#define LBR_SX126X_OP_SET_TX_PARAMS       0x8Eu
#define LBR_SX126X_OP_SET_MODULATION      0x8Bu
#define LBR_SX126X_OP_SET_PACKET_PARAMS   0x8Cu
#define LBR_SX126X_OP_SET_BUFFER_BASE     0x8Fu
#define LBR_SX126X_OP_GET_STATUS          0xC0u
#define LBR_SX126X_OP_GET_RX_BUFFER       0x13u
#define LBR_SX126X_OP_GET_PACKET_STATUS   0x14u
#define LBR_SX126X_OP_GET_DEVICE_ERRORS   0x17u
#define LBR_SX126X_OP_CLEAR_DEVICE_ERRORS 0x07u

/* Registers. DS section 12, Table 12-1. */
#define LBR_SX126X_REG_IQ_POLARITY   0x0736u /* bit 2: DS 15.4 */
#define LBR_SX126X_REG_SYNC_WORD_MSB 0x0740u /* LoRa sync word, MSB then LSB */
#define LBR_SX126X_REG_SYNC_WORD_LSB 0x0741u
#define LBR_SX126X_REG_TX_MODULATION 0x0889u /* bit 2: DS 15.1 */
#define LBR_SX126X_REG_RX_GAIN       0x08ACu
#define LBR_SX126X_REG_TX_CLAMP      0x08D8u /* bits 4:1: DS 15.2 */

#define LBR_SX126X_RX_GAIN_POWER_SAVING 0x94u /* Table 12-1 */
#define LBR_SX126X_RX_GAIN_BOOSTED      0x96u

/* SetStandby StdbyConfig (Table 13-4), SetPacketType (Table 13-38),
 * SetRegulatorMode (Table 13-16), Calibrate calibParam (Table 13-18: bits 0..6
 * = RC64k, RC13M, PLL, ADC pulse, ADC bulk N, ADC bulk P, image). */
#define LBR_SX126X_STANDBY_RC       0x00u
#define LBR_SX126X_STANDBY_XOSC     0x01u
#define LBR_SX126X_PACKET_TYPE_LORA 0x01u
#define LBR_SX126X_REGULATOR_LDO    0x00u
#define LBR_SX126X_REGULATOR_DCDC   0x01u
#define LBR_SX126X_CALIBRATE_ALL    0x7Fu

/* SetRx timeout 0xFFFFFF = continuous receive (Table 13-9). */
#define LBR_SX126X_RX_CONTINUOUS 0xFFFFFFu

/* IRQ register bits. DS 13.3.2, Table 13-29. */
#define LBR_SX126X_IRQ_TX_DONE      (1u << 0)
#define LBR_SX126X_IRQ_RX_DONE      (1u << 1)
#define LBR_SX126X_IRQ_PREAMBLE     (1u << 2)
#define LBR_SX126X_IRQ_SYNC_WORD    (1u << 3)
#define LBR_SX126X_IRQ_HEADER_VALID (1u << 4)
#define LBR_SX126X_IRQ_HEADER_ERR   (1u << 5)
#define LBR_SX126X_IRQ_CRC_ERR      (1u << 6)
#define LBR_SX126X_IRQ_CAD_DONE     (1u << 7)
#define LBR_SX126X_IRQ_CAD_DETECTED (1u << 8)
#define LBR_SX126X_IRQ_TIMEOUT      (1u << 9)
#define LBR_SX126X_IRQ_ALL          0x43FFu /* bits 0..9 and 14 (LrFhssHop) */

/* GetDeviceErrors OpError bits. DS 13.6.1, Table 13-86. */
#define LBR_SX126X_ERR_XOSC_START (1u << 5)

/* Status byte chip mode, bits 6:4 (DS 13.5.1, Table 13-76). */
#define LBR_SX126X_STATUS_MODE(st) (((st) >> 4) & 0x07u)
#define LBR_SX126X_MODE_STBY_RC    0x2u
#define LBR_SX126X_MODE_STBY_XOSC  0x3u
#define LBR_SX126X_MODE_FS         0x4u
#define LBR_SX126X_MODE_RX         0x5u
#define LBR_SX126X_MODE_TX         0x6u

/* RF frequency word for SetRfFrequency: f * 2^25 / 32 MHz (DS 13.4.1), sent
 * MSB first. 915 MHz -> 0x39300000. */
uint32_t lbr_sx126x_rf_freq(uint32_t freq_hz);

/* CalibrateImage freq1/freq2 for the band around `freq_hz` (DS 9.2.1): the
 * Table 9-2 pair for the ISM bands it lists (902-928 MHz -> 0xE1, 0xE9),
 * otherwise 4 MHz steps around the carrier, as Semtech's sx126x_cal_img_in_mhz. */
void lbr_sx126x_image_cal(uint32_t freq_hz, uint8_t out[2]);

/* The SX126x two-byte LoRa sync word that matches an SX127x one-byte sync
 * word, per Semtech's mapping: 0xXY -> 0xX4Y4 (0x12 -> 0x1424 private,
 * 0x34 -> 0x3444 public; DS Table 12-1 lists both). */
uint16_t lbr_sx126x_sync_word(uint8_t sx127x_sync_word);

/* LoRa bandwidth code (DS Table 13-48), or -1 for a bandwidth the radio does
 * not have. */
int lbr_sx126x_bw_code(uint32_t bw_hz);

/* SetModulationParams for LoRa: SF, BW, CR, LowDataRateOptimize (DS 13.4.5.2,
 * Tables 13-47 to 13-50). LDRO follows lbr_lora_ldro(), the same rule the
 * airtime math and the SX127x path use, so both ends of the link agree.
 * Returns 4, or 0 if the modem settings cannot be encoded. */
size_t lbr_sx126x_modulation_params(const lbr_lora_modem_t *m, uint8_t out[4]);

/* SetPacketParams for LoRa: preamble (16 bits, MSB first), header type,
 * payload length, CRC, IQ (DS 13.4.6.2, Tables 13-66 to 13-70). Returns 6. */
size_t lbr_sx126x_packet_params(const lbr_lora_modem_t *m, uint8_t payload_len, bool invert_iq,
                                uint8_t out[6]);

/* SetPaConfig + SetTxParams for the SX1262 high-power PA. The PA config is the
 * +22 dBm row of DS Table 13-21 (paDutyCycle 0x04, hpMax 0x07, deviceSel 0
 * = SX1262, paLut 0x01); the output power is then set with SetTxParams in
 * 1 dB steps from -9 to +22 dBm (DS 13.4.4). The lower-power "optimal" rows of
 * Table 13-21 need a matching network tuned for them, which a module matched
 * for +22 dBm does not have, so they are not used. `dbm` is clamped to
 * -9..22. Ramp time 200 us (Table 13-41: 0x04). */
void lbr_sx126x_tx_config(int dbm, uint8_t pa_config[4], uint8_t tx_params[2]);

/* SetDIO3AsTcxoCtrl tcxoVoltage code for a supply in millivolts (DS Table
 * 13-35: 1600, 1700, 1800, 2200, 2400, 2700, 3000, 3300), or -1. */
int lbr_sx126x_tcxo_code(uint32_t mv);

/* A timeout or delay in 15.625 us steps (DS 13.1.4, 13.1.5, 13.3.6), rounded
 * up and capped at 0xFFFFFE (0xFFFFFF means "continuous" for SetRx). */
uint32_t lbr_sx126x_time_steps(uint32_t us);

/* Errata workarounds (DS section 15): the new value of a register from its
 * current one. */
uint8_t lbr_sx126x_tx_modulation_fix(uint8_t reg, uint32_t bw_hz); /* 15.1 */
uint8_t lbr_sx126x_tx_clamp_fix(uint8_t reg);                      /* 15.2 */
uint8_t lbr_sx126x_iq_polarity_fix(uint8_t reg, bool invert_iq);   /* 15.4 */

/* GetPacketStatus in LoRa mode (DS 13.5.3, Table 13-80): RssiPkt, SnrPkt,
 * SignalRssiPkt as returned after the status byte. */
typedef struct {
    int16_t rssi_x2;        /* average RSSI of the packet, half dBm */
    int16_t snr_x4;         /* SNR estimate, quarter dB */
    int16_t signal_rssi_x2; /* RSSI of the despread signal, half dBm */
} lbr_sx126x_packet_status_t;

void lbr_sx126x_packet_status(const uint8_t raw[3], lbr_sx126x_packet_status_t *out);
