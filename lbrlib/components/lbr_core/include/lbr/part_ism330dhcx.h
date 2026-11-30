#pragma once

#include <stddef.h>
#include <stdint.h>

#include "lbr/driver.h"

/*
 * ST ISM330DHCX 6-axis IMU (accelerometer + gyroscope): register values and
 * raw-to-unit conversion. Pure (host-tested); sensor_ism330dhcx_esp.c owns
 * the SPI bus.
 *
 * Every constant comes from the ST datasheet DS13012 Rev 7 (November 2020),
 * section and table given next to it, cross-checked against ST's register
 * driver (github.com/STMicroelectronics/ism330dhcx-pid, ism330dhcx_reg.h).
 *
 * Configuration: accelerometer +/-16 g, gyroscope +/-2000 dps, both at
 * 416 Hz in high-performance mode, block data update on, register
 * auto-increment on, I2C block off (SPI only). Values are reported in the
 * part's own axes.
 *
 * Anti-aliasing: the corner slot reads the newest output at 100 Hz, so
 * anything above 50 Hz in the output would fold back into 0..50 Hz (an
 * unfiltered 208 Hz output passes up to ODR/2 = 104 Hz). Both sensors are
 * therefore low-pass filtered inside the part to just under 50 Hz: the
 * accelerometer through LPF2 at ODR/10 = 41.6 Hz (Table 61), the gyroscope
 * through LPF1 with FTYPE = 101, 48 Hz at 416 Hz (Table 58). 416 Hz rather
 * than 208 Hz because at 208 Hz the accelerometer offers only ODR/4 = 52 Hz
 * (no attenuation below Nyquist) or ODR/10 = 20.8 Hz (cuts suspension
 * content between 20 and 50 Hz), and the newest sample is then at most
 * 2.4 ms old instead of 4.8 ms.
 */

/* SPI (section 5.1.2, Figure 8/9): bit 0 of the first byte is RW, 1 = read,
 * then the 7-bit register address; mode 3 (Table 5, "in mode 3"); at most
 * 10 MHz (Table 5, fc(SPC)). */
#define LBR_ISM330DHCX_SPI_READ   0x80u
#define LBR_ISM330DHCX_SPI_MAX_HZ 10000000

/* Register addresses (section 8, Table 19). */
#define LBR_ISM330DHCX_WHO_AM_I   0x0Fu
#define LBR_ISM330DHCX_CTRL1_XL   0x10u
#define LBR_ISM330DHCX_CTRL2_G    0x11u
#define LBR_ISM330DHCX_CTRL3_C    0x12u
#define LBR_ISM330DHCX_CTRL4_C    0x13u
#define LBR_ISM330DHCX_CTRL6_C    0x15u
#define LBR_ISM330DHCX_CTRL7_G    0x16u
#define LBR_ISM330DHCX_CTRL8_XL   0x17u
#define LBR_ISM330DHCX_CTRL9_XL   0x18u
#define LBR_ISM330DHCX_STATUS_REG 0x1Eu
#define LBR_ISM330DHCX_OUTX_L_G   0x22u /* 0x22..0x27 gyro X/Y/Z, 0x28..0x2D accel X/Y/Z */

/* WHO_AM_I is fixed at 0x6B (section 9.11, Table 40). */
#define LBR_ISM330DHCX_ID 0x6Bu

/* CTRL3_C bits (section 9.14, Table 47/48): BDU bit 6, IF_INC bit 2 (default
 * 1), SW_RESET bit 0 (self-clearing). Bit 1 must stay 0. */
#define LBR_ISM330DHCX_CTRL3_BDU      0x40u
#define LBR_ISM330DHCX_CTRL3_IF_INC   0x04u
#define LBR_ISM330DHCX_CTRL3_SW_RESET 0x01u

/* STATUS_REG bits (section 9.26, Table 74/75); bits 7..3 always read 0. */
#define LBR_ISM330DHCX_STATUS_XLDA     0x01u
#define LBR_ISM330DHCX_STATUS_GDA      0x02u
#define LBR_ISM330DHCX_STATUS_RESERVED 0xF8u

/*
 * Configuration values.
 *
 * CTRL1_XL (section 9.12, Table 41..43): ODR_XL[3:0] = 0110 (416 Hz, high
 * performance with XL_HM_MODE = 0, the default), FS[1:0]_XL = 01 (+/-16 g;
 * note the code order 00 2 g, 01 16 g, 10 4 g, 11 8 g), LPF2_XL_EN (bit 1)
 * = 1; bit 0 must stay 0.
 *
 * CTRL2_G (section 9.13, Table 44..46): ODR_G[3:0] = 0110 (416 Hz),
 * FS[1:0]_G = 11 (+/-2000 dps), FS_125 = 0, FS_4000 = 0.
 *
 * CTRL4_C (section 9.15, Table 49/50): I2C_disable (bit 2) = 1, LPF1_SEL_G
 * (bit 1) = 1 (gyroscope LPF1 on), the rest 0 (bits 0, 4, 7 must be 0).
 *
 * CTRL6_C (section 9.17, Table 55..58): FTYPE[2:0] (bits 2..0) = 101, the
 * gyroscope LPF1 bandwidth, 48 Hz at 416 Hz (Table 58); XL_HM_MODE (bit 4)
 * = 0 keeps the accelerometer in high-performance mode; the rest 0.
 *
 * CTRL7_G (section 9.18): 0 (gyroscope high-pass off, the default).
 *
 * CTRL8_XL (section 9.19, Table 60/61): HPCF_XL[2:0] (bits 7..5) = 001 with
 * LPF2_XL_EN = 1 and HP_SLOPE_XL_EN (bit 2) = 0: low pass at ODR/10, the
 * rest 0.
 *
 * CTRL9_XL (section 9.20, Table 62/63): default 0xE0 (DEN_X/Y/Z = 1, Table
 * 19) plus DEVICE_CONF (bit 1) = 1, which the datasheet says to always set
 * during configuration (section 7, note under Table 18: "SPI interface:
 * I2C_disable = 1 in CTRL4_C and DEVICE_CONF = 1 in CTRL9_XL").
 */
#define LBR_ISM330DHCX_CTRL1_XL_VALUE 0x66u
#define LBR_ISM330DHCX_CTRL2_G_VALUE  0x6Cu
#define LBR_ISM330DHCX_CTRL3_C_VALUE  (LBR_ISM330DHCX_CTRL3_BDU | LBR_ISM330DHCX_CTRL3_IF_INC)
#define LBR_ISM330DHCX_CTRL4_C_VALUE  0x06u
#define LBR_ISM330DHCX_CTRL6_C_VALUE  0x05u
#define LBR_ISM330DHCX_CTRL7_G_VALUE  0x00u
#define LBR_ISM330DHCX_CTRL8_XL_VALUE 0x20u
#define LBR_ISM330DHCX_CTRL9_XL_VALUE 0xE2u
#define LBR_ISM330DHCX_ODR_HZ         416u

/*
 * Sensitivities (section 4.1, Table 2, typical): 0.488 mg/LSB at +/-16 g,
 * 70 mdps/LSB at +/-2000 dps. 1 mg = 1e-3 x 9.80665 m/s^2 (standard gravity).
 * Full scale: +/-16 g = +/-156.9 m/s^2 (the CAN field holds +/-327.67);
 * +/-2000 dps = +/-34.9 rad/s, a little past the CAN field (+/-32.767 rad/s,
 * 1877 dps): rates beyond it travel as OUT_OF_RANGE (lbr/can.h).
 */
#define LBR_ISM330DHCX_ACCEL_MG_PER_LSB  0.488f
#define LBR_ISM330DHCX_GYRO_MDPS_PER_LSB 70.0f
#define LBR_ISM330DHCX_STANDARD_GRAVITY  9.80665f
#define LBR_ISM330DHCX_ACCEL_M_S2_PER_LSB                                                          \
    (LBR_ISM330DHCX_ACCEL_MG_PER_LSB * 1e-3f * LBR_ISM330DHCX_STANDARD_GRAVITY)
#define LBR_ISM330DHCX_GYRO_RAD_S_PER_LSB                                                          \
    (LBR_ISM330DHCX_GYRO_MDPS_PER_LSB * 1e-3f * 3.14159265358979f / 180.0f)

/* The output burst: OUTX_L_G..OUTZ_H_A, 12 bytes, little-endian two's
 * complement (sections 9.28..9.33). */
#define LBR_ISM330DHCX_DATA_LEN 12u

/* Reads in a row with neither sensor reporting new data before read() gives up
 * on the part (returns <0, so the runtime restarts it): at 100 Hz, 200 ms, or
 * about 80 output periods at 416 Hz. Catches a part that reset itself (its
 * ODR is then power-down, so it never produces data again). */
#define LBR_ISM330DHCX_STALE_LIMIT 20u

/* Turn-on time, 35 ms typical (section 4.2, Table 3, Ton), plus 25 ms (about
 * ten output periods) for the LPF1/LPF2 filters to settle from their reset
 * state: read() reports NO_DATA this long after start(). The datasheet gives no duration for the
 * software reset; start() polls SW_RESET until it clears, for at most
 * LBR_ISM330DHCX_RESET_POLLS 1 ms polls. */
#define LBR_ISM330DHCX_TURN_ON_US  60000u
#define LBR_ISM330DHCX_RESET_POLLS 10u

/* The register writes that configure the part after a software reset, in
 * order. */
typedef struct {
    uint8_t reg;
    uint8_t value;
} lbr_ism330dhcx_write_t;

#define LBR_ISM330DHCX_CONFIG_WRITES 8u
extern const lbr_ism330dhcx_write_t lbr_ism330dhcx_config[LBR_ISM330DHCX_CONFIG_WRITES];

/* True if CTRL1_XL..CTRL4_C (4 bytes read from 0x10) hold the configuration. */
bool lbr_ism330dhcx_config_ok(const uint8_t ctrl1_to_4[4]);

/* True if CTRL6_C..CTRL8_XL (3 bytes read from 0x15) hold the filter setup. */
bool lbr_ism330dhcx_filters_ok(const uint8_t ctrl6_to_8[3]);

/* One raw count to the catalog unit. */
float lbr_ism330dhcx_accel_m_per_s2(int16_t raw);
float lbr_ism330dhcx_gyro_rad_per_s(int16_t raw);

/* Decode the 12-byte burst from OUTX_L_G into catalog order: accel X, Y, Z
 * (m/s^2), then gyro X, Y, Z (rad/s). */
void lbr_ism330dhcx_decode(const uint8_t data[LBR_ISM330DHCX_DATA_LEN], float out[6]);

/*
 * Fill the slot's six channels from one read: `status` is STATUS_REG and
 * `data` the burst read right after it. A sensor without new data reports
 * NO_DATA (the output registers would only repeat the last sample); a status
 * byte with reserved bits set is a corrupt transfer (BUS_ERROR). `stale`
 * counts reads in a row that brought no new data at all (either case). Returns 0, or <0 once that
 * reaches LBR_ISM330DHCX_STALE_LIMIT.
 */
int lbr_ism330dhcx_fill(uint8_t status, const uint8_t data[LBR_ISM330DHCX_DATA_LEN],
                        unsigned *stale, lbr_channels *ch);
