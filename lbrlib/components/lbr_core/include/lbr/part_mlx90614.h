#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/driver.h"

/*
 * Melexis MLX90614 IR thermometer on SMBus: the Read Word framing, the PEC
 * check, and RAM-to-temperature conversion. Pure (host-tested);
 * sensor_mlx90614_esp.c owns the I2C bus.
 *
 * Every constant comes from the Melexis MLX90614 datasheet (DOC#3901090614,
 * Datasheet Rev 021), section given next to it.
 *
 * The driver only reads. The object emissivity (EEPROM 0x04, factory 1.0)
 * must be set for the target (a brake rotor or the CVT cover) before the
 * part is fitted, following Melexis' emissivity application note; firmware
 * never writes the EEPROM. start() reads it back so the log shows it.
 */

/* SMBus (section 4.1.4): 10..100 kHz; factory slave address 0x5A (section 3.2,
 * "Slave address SA 5A"). */
#define LBR_MLX90614_SCL_HZ       100000u
#define LBR_MLX90614_ADDR_DEFAULT 0x5Au

/* Commands (section 4.1.4.3.6, Table 15): 000x xxxx = RAM address x,
 * 001x xxxx = EEPROM address x. RAM 0x07 = Tobj1 (section 4.1.3.4, Table 14);
 * EEPROM 0x04 = emissivity (section 4.1.3.3). */
#define LBR_MLX90614_CMD_RAM_TOBJ1     0x07u
#define LBR_MLX90614_CMD_EE_EMISSIVITY 0x24u

/*
 * RAM temperatures (sections 4.1.4.3.6 and 4.1.8.2): 0.02 K per LSB, bit 15
 * an error flag (1 = error). Tobj1 sweeps 0x27AD..0x7FFF for -70.01..+382.19
 * deg C; 0x7FFF is the largest value the part returns, so it means "this hot
 * or hotter" and is not a measurement. The part's specified object range is
 * -70..+380 deg C (first page, "Features & benefits").
 */
#define LBR_MLX90614_K_PER_LSB    0.02 /* double: see lbr_mlx90614_tobj_c */
#define LBR_MLX90614_ERROR_FLAG   0x8000u
#define LBR_MLX90614_TOBJ_RAW_MIN 0x27ADu
#define LBR_MLX90614_TOBJ_RAW_SAT 0x7FFFu

/* Output valid (results in RAM) 250 ms after power-on reset (section 3.2,
 * Tvalid). */
#define LBR_MLX90614_VALID_AFTER_US 250000u

/* Failed transactions in a row before read() gives up on the part (returns
 * <0, so the runtime restarts it): 1 s at the 10 Hz slot rate. */
#define LBR_MLX90614_FAIL_LIMIT 10u

/* SMBus Packet Error Code: CRC-8, polynomial x^8 + x^2 + x + 1 (0x07), initial
 * value 0, MSB first, over every byte of the message except the PEC
 * (section 4.1.4.3.1). */
uint8_t lbr_smbus_pec(const uint8_t *bytes, size_t n);

/*
 * Check one Read Word reply (section 4.1.4.3.7, Figure 6): `addr` is the 7-bit
 * slave address, `cmd` the command sent, `rx` the three bytes received (data
 * LSB, data MSB, PEC). The PEC covers SA+W, the command, SA+R, and both data
 * bytes. True, with the word in *word, if it matches.
 */
bool lbr_mlx90614_word(uint8_t addr, uint8_t cmd, const uint8_t rx[3], uint16_t *word);

/*
 * A Tobj RAM word to deg C. True with the value in *deg_c; false with the
 * reason in *why: SENSOR_FAULT for the error flag, OUT_OF_RANGE below the
 * linearization floor or at the saturation code.
 */
bool lbr_mlx90614_tobj_c(uint16_t word, float *deg_c, lbr_unavail_reason_t *why);

/* The EEPROM emissivity word as a fraction (0xFFFF = 1.0, section 4.1.3.3). */
float lbr_mlx90614_emissivity(uint16_t word);

/* The factory emissivity setting, 1.0 (section 4.1.3.3): almost certainly not
 * set for the target, which reads too cold then. */
#define LBR_MLX90614_EMISSIVITY_FACTORY 0xFFFFu

/*
 * The driver's configuration text for the session config (sensor.<i>.params):
 * "mlx90614 emissivity=0.950" (round(word / 65535, 3)), "mlx90614
 * emissivity=1.000 (factory)" for 0xFFFF, or "mlx90614 emissivity=unknown
 * (no answer at boot)" when `known` is false. Returns the length written
 * (truncated to cap - 1). Printable ASCII.
 */
size_t lbr_mlx90614_params(bool known, uint16_t word, char *buf, size_t cap);
