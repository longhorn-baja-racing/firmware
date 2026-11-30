#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/driver.h"

/*
 * TI ADS131M08: 8-channel, simultaneously sampling, 24-bit delta-sigma ADC.
 * Pure part: command words, SPI frames, the output CRC, register values, and
 * the code -> voltage -> strain math. The SPI side is lbr_hw's
 * sensor_ads131m08_esp.c (lbr/part_ads131m08_esp.h).
 *
 * Every constant below is from the TI datasheet SBAS950B (October 2019,
 * revised February 2021); the section or table is next to each.
 */

#define LBR_ADS131M08_CHANNELS 8u

/* SPI frames (8.5.1.7, 8.5.1.8). Words are 24 bits by default (MODE.WLENGTH
 * reset 01b, Table 8-16) and this driver keeps that. Commands, responses,
 * register values, and CRCs are 16 bits, MSB aligned (low byte zero-padded).
 * A frame on DOUT is the response to the previous frame's command, eight
 * channel words, and the output CRC: ten words. */
#define LBR_ADS131M08_WORD_BYTES  3u
#define LBR_ADS131M08_FRAME_WORDS 10u
#define LBR_ADS131M08_FRAME_BYTES (LBR_ADS131M08_WORD_BYTES * LBR_ADS131M08_FRAME_WORDS)

/* Commands (8.5.1.10, Table 8-11). UNLOCK is not defined: Table 8-11 gives
 * 0655h but the heading of 8.5.1.10.6 gives 0666h; this driver never locks. */
#define LBR_ADS131M08_CMD_NULL    0x0000u /* response: the STATUS register */
#define LBR_ADS131M08_CMD_RESET   0x0011u /* needs a full ten-word frame (8.4.1.3) */
#define LBR_ADS131M08_CMD_STANDBY 0x0022u
#define LBR_ADS131M08_CMD_WAKEUP  0x0033u
#define LBR_ADS131M08_CMD_LOCK    0x0555u
#define LBR_ADS131M08_RESET_ACK   0xFF28u /* response to a latched RESET (8.5.1.10.2) */

/* Registers (8.6, Table 8-12). */
#define LBR_ADS131M08_REG_ID     0x00u
#define LBR_ADS131M08_REG_STATUS 0x01u
#define LBR_ADS131M08_REG_MODE   0x02u
#define LBR_ADS131M08_REG_CLOCK  0x03u
#define LBR_ADS131M08_REG_GAIN1  0x04u /* PGA gains of channels 0..3 */
#define LBR_ADS131M08_REG_GAIN2  0x05u /* PGA gains of channels 4..7 */

/* ID (8.6.1, Table 8-14): bits 15:12 always 0010b, CHANCNT[3:0] (11:8) always
 * 1000b; bits 7:0 are reserved and "subject to change without notice". */
#define LBR_ADS131M08_ID_MASK  0xFF00u
#define LBR_ADS131M08_ID_VALUE 0x2800u

/* STATUS (8.6.2, Table 8-15). */
#define LBR_ADS131M08_STATUS_LOCK     0x8000u
#define LBR_ADS131M08_STATUS_F_RESYNC 0x4000u
#define LBR_ADS131M08_STATUS_REG_MAP  0x2000u
#define LBR_ADS131M08_STATUS_CRC_ERR  0x1000u
#define LBR_ADS131M08_STATUS_CRC_TYPE 0x0800u /* 0 = CCITT */
#define LBR_ADS131M08_STATUS_RESET    0x0400u /* set by any reset until MODE.RESET is written 0 */
#define LBR_ADS131M08_STATUS_WLENGTH  0x0300u
#define LBR_ADS131M08_STATUS_WL_24    0x0100u /* WLENGTH 01b = 24-bit words */
#define LBR_ADS131M08_STATUS_DRDY     0x00FFu /* DRDYn: channel n has new data */

/* MODE (8.6.3, Table 8-16), reset 0510h. The driver writes 0110h: the reset
 * value with RESET written 0 (which clears STATUS.RESET, so a later
 * unexpected reset of the part shows), 24-bit words, SPI timeout on, DRDY
 * from the most lagging channel, DRDY push-pull and level (low while data
 * waits), CCITT CRC, no input CRC, no register map CRC. */
#define LBR_ADS131M08_MODE_RESET_BIT 0x0400u
#define LBR_ADS131M08_MODE_VALUE     0x0110u

/* CLOCK (8.6.4, Table 8-17), reset FF0Eh. */
#define LBR_ADS131M08_CLOCK_CH_EN_ALL 0xFF00u /* CH7_EN..CH0_EN (bits 15:8) */
#define LBR_ADS131M08_CLOCK_XTAL_DIS  0x0080u /* crystal oscillator off: clocked on CLKIN */
#define LBR_ADS131M08_CLOCK_EXTREF_EN 0x0040u /* external reference on REFIN (not used) */
#define LBR_ADS131M08_CLOCK_OSR_SHIFT 2u      /* OSR[2:0] in bits 4:2 */
#define LBR_ADS131M08_CLOCK_PWR_HR    0x0002u /* PWR 10b = high resolution */

/*
 * OSR codes (CLOCK.OSR[2:0], Table 8-17) and their data rates with the
 * 8.192 MHz CLKIN in high-resolution mode (fMOD = fCLKIN / 2 = 4.096 MHz,
 * Table 8-2): 0 = 128 (32 kSPS), 1 = 256 (16 kSPS), 2 = 512 (8 kSPS),
 * 3 = 1024 (4 kSPS), 4 = 2048 (2 kSPS), 5 = 4096 (1 kSPS), 6 = 8192 (500 SPS),
 * 7 = 16384 (250 SPS).
 *
 * The stress slot samples at 100 Hz, so the driver uses code 7: 250 SPS is
 * the slowest rate the part offers at this clock (none is 100 Hz), so it is
 * the narrowest filter and the lowest noise while still producing a fresh
 * conversion (2.5 per period) for every 100 Hz read. Code 7 is the sinc3
 * filter at OSR 1024 followed by a sinc1 at OSR 16 (8.3.7.1.2, Table 8-3).
 * Datasheet discrepancy: Table 8-17 names code 111b "16256", Tables 8-2 and
 * 8-3 "16384"; either way the rate is about 250 SPS.
 */
#define LBR_ADS131M08_OSR_16384 7u
#define LBR_ADS131M08_ODR_SPS   250u /* code 7 at 8.192 MHz (Table 8-2) */

/* Full scale with the internal 1.2 V reference: +/-1.2 V / gain
 * (8.3.3, Equation 3); 1 LSB = FSR / 2^23 (8.5.1.9, Equation 10). */
#define LBR_ADS131M08_VREF_UV 1200000.0f

/* Saturated codes: inputs at or beyond full scale clip to 7FFFFFh / 800000h
 * (8.5.1.9, Table 8-10). */
#define LBR_ADS131M08_CODE_MAX 0x7FFFFF
#define LBR_ADS131M08_CODE_MIN (-0x800000)

/* RREG / WREG command words (8.5.1.10.7, 8.5.1.10.8): 101a aaaa annn nnnn and
 * 011a aaaa annn nnnn, a = start address (6 bits), n = count - 1 (7 bits).
 * `count` is 1..128. A WREG is acknowledged in the next frame with
 * 010a aaaa ammm mmmm (m = registers written - 1). */
uint16_t lbr_ads131m08_cmd_rreg(uint8_t addr, uint8_t count);
uint16_t lbr_ads131m08_cmd_wreg(uint8_t addr, uint8_t count);
uint16_t lbr_ads131m08_wreg_ack(uint8_t addr, uint8_t count);

/* The communication CRC (8.3.12, Table 8-7) with the MODE.CRC_TYPE reset
 * value 0: CCITT, x^16 + x^12 + x^5 + 1 (1021h), seed FFFFh, MSB first, no
 * final XOR (the CRC-16/CCITT-FALSE parameters). */
uint16_t lbr_ads131m08_crc16(const uint8_t *data, size_t n);

/* A 24-bit two's complement word as a signed value. */
int32_t lbr_ads131m08_sign24(uint32_t raw);

/* Build a ten-word frame for DIN: `cmd`, then `n_regs` register words (a WREG's
 * data, at most 8), then zeros (input CRC is off, so its word is zero). */
void lbr_ads131m08_frame(uint8_t out[LBR_ADS131M08_FRAME_BYTES], uint16_t cmd, const uint16_t *regs,
                         size_t n_regs);

/* A frame from DOUT. */
typedef struct {
    uint16_t response;                     /* to the previous frame's command */
    int32_t  code[LBR_ADS131M08_CHANNELS]; /* channel conversion codes */
    uint16_t crc;                          /* as received */
    bool     crc_ok;                       /* crc matches words 0..8 */
} lbr_ads131m08_frame_t;

/* Decode a DOUT frame; returns f->crc_ok. */
bool lbr_ads131m08_decode(const uint8_t in[LBR_ADS131M08_FRAME_BYTES], lbr_ads131m08_frame_t *f);

/* PGA gain 1, 2, 4, ..., 128 -> its 3-bit code (Tables 8-18 and 8-19), or -1. */
int lbr_ads131m08_gain_code(unsigned gain);

/* GAIN1 / GAIN2 with every channel at gain code `code` (0..7): PGAGAINn in
 * bits 2:0, 6:4, 10:8, 14:12, reserved bits 0. */
uint16_t lbr_ads131m08_gain_reg(unsigned code);

/* CLOCK: all channels on, crystal off, `osr_code`, high-resolution mode. */
uint16_t lbr_ads131m08_clock_reg(unsigned osr_code);

/* True for a code clipped at full scale (the input is out of range). */
bool lbr_ads131m08_clipped(int32_t code);

/* Input voltage in microvolts: code x (1.2 V / gain) / 2^23. */
float lbr_ads131m08_code_to_uv(int32_t code, unsigned gain);

/* Wheatstone bridge type: the value is the bridge factor k in
 * strain = k x Vr / GF (Vr = bridge output / excitation). */
typedef enum : uint8_t {
    LBR_BRIDGE_FULL    = 1, /* four active arms */
    LBR_BRIDGE_HALF    = 2, /* two active arms (bending) */
    LBR_BRIDGE_QUARTER = 4, /* one gauge, completion resistors on the PCB */
} lbr_bridge_t;

/* The channels' strain calibration (the same for all eight channels, except
 * each channel's zero). Recorded in every session (lbr_ads131m08_params). */
typedef struct {
    uint8_t      gain;                            /* PGA gain, 1..128, a power of two */
    lbr_bridge_t bridge;                          /* bridge type */
    uint16_t     excitation_mv;                   /* bridge excitation voltage */
    uint16_t     gauge_factor_x1000;              /* gauge factor x 1000 (2.000 -> 2000) */
    bool         zeroed;                          /* zero_uv holds measured offsets */
    float        zero_uv[LBR_ADS131M08_CHANNELS]; /* input-referred zero offsets, uV */
    const char  *zero_text;                       /* the zero setting as configured (for params) */
} lbr_ads131m08_cal_t;

/* True if gain, bridge, excitation, and gauge factor are usable. */
bool lbr_ads131m08_cal_valid(const lbr_ads131m08_cal_t *cal);

/*
 * Microstrain of channel `ch` from its code:
 *     V_in = code x FS / 2^23, Vr = (V_in - zero) / V_excitation,
 *     microstrain = 1e6 x k x Vr / GF
 * (the linearized bridge equations; zero is 0 while not zeroed). The caller
 * checks lbr_ads131m08_clipped() first.
 */
float lbr_ads131m08_microstrain(const lbr_ads131m08_cal_t *cal, size_t ch, int32_t code);

/* The same from a (mean) code that need not be whole. */
float lbr_ads131m08_microstrain_f(const lbr_ads131m08_cal_t *cal, size_t ch, float code);

/*
 * Input common mode (datasheet SBAS950B 6.3): at PGA gains of 8 and above
 * both inputs of a channel must stay within AGND - 1.3 V .. AVDD - 1.8 V,
 * i.e. at most 1.5 V with AVDD = 3.3 V. A bridge excited at V_exc sits at
 * V_exc / 2, so gain >= 8 needs excitation_mv / 2 <= 1500 mV. NULL if the
 * calibration keeps the inputs in range, else the reason (a static string),
 * for the log and the session params; the driver does not start then.
 */
#define LBR_ADS131M08_AVDD_MV         3300u
#define LBR_ADS131M08_CM_HEADROOM_MV  1800u /* AVDD - 1.8 V: top of the range at gain >= 8 */
#define LBR_ADS131M08_CM_LIMITED_GAIN 8u
const char *lbr_ads131m08_common_mode_error(const lbr_ads131m08_cal_t *cal);

/*
 * Parse the zero setting: eight comma-separated input-referred offsets in
 * microvolts ("12.5,-3,0,...": decimal, optional sign and fraction, spaces
 * allowed around each, |value| <= 1.2 V). Returns 1 with out[] filled, 0 for
 * an empty (or all-space) setting (not zeroed, out[] all 0), and -1 for
 * anything else (out[] all 0); `err` (may be NULL) then says why.
 */
int lbr_ads131m08_parse_zero_uv(const char *text, float out[LBR_ADS131M08_CHANNELS], char *err,
                                size_t err_len);

/* The driver's configuration text for the session config (sensor.<i>.params):
 * "ads131m08 gain=32 osr=16384 odr_sps=250 avg=window bridge=quarter
 * excitation_mv=2500 gf_x1000=2000 zero_uv=<the setting>|none", followed by
 * " config_error=<reason>" when lbr_ads131m08_common_mode_error() objects.
 * Returns the length written (truncated to cap - 1). Printable ASCII. */
size_t lbr_ads131m08_params(const lbr_ads131m08_cal_t *cal, char *buf, size_t cap);

/* True if a STATUS word shows 24-bit words and no reset since the driver's
 * configuration (8.6.2.2). */
bool lbr_ads131m08_status_ok(uint16_t status);

/*
 * Averaging. The part converts at 250 SPS and keeps only a two-deep FIFO
 * (8.5.1.9.1), so the driver collects every conversion in a fast task and
 * each 100 Hz read reports the mean of the conversions since the previous
 * read (2 or 3): a boxcar over the read period, whose nulls at 100, 200, ...
 * Hz are the frequencies that would alias to 0 Hz, instead of a single
 * conversion picked with up to 4 ms of jitter.
 */
typedef struct {
    int64_t  sum[LBR_ADS131M08_CHANNELS];
    uint16_t n[LBR_ADS131M08_CHANNELS];       /* conversions summed */
    bool     clipped[LBR_ADS131M08_CHANNELS]; /* a clipped conversion in the window */
    uint16_t frames;                          /* frames added (any outcome) */
    uint16_t bad_crc;                         /* frames dropped for their CRC */
    uint16_t bad_xfer;                        /* transfers that failed */
    uint16_t bad_status;                      /* frames showing a reset or a wrong word length */
    uint16_t last_bad_status;
} lbr_ads131m08_acc_t;

/* Add one frame read with a NULL command (its response is STATUS): each
 * channel whose STATUS.DRDY bit is set contributes its code. */
void lbr_ads131m08_acc_add(lbr_ads131m08_acc_t *a, const lbr_ads131m08_frame_t *f);

/*
 * Fill the channels from a window: the mean code of each channel as
 * microstrain; OUT_OF_RANGE if any conversion in the window clipped;
 * BUS_ERROR if none arrived but a frame failed its CRC or transfer; NO_DATA
 * if none arrived at all. Returns <0 if a frame showed a reset (the caller
 * restarts the part), else 0.
 */
int lbr_ads131m08_acc_fill(const lbr_ads131m08_acc_t *a, const lbr_ads131m08_cal_t *cal,
                           lbr_channels *ch);
