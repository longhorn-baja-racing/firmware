#pragma once

#include <stdint.h>

#include "driver/i2c_master.h"
#include "lbr/driver.h"
#include "lbr/part_mlx90614.h"

/*
 * Melexis MLX90614 IR thermometer on I2C/SMBus (the shared bus on I2C_NUM_0,
 * lbr/bus_esp.h, at 100 kHz): one channel, the object temperature Tobj1 in
 * deg C. Framing, PEC, and conversion: lbr/part_mlx90614.h.
 *
 *     static lbr_mlx90614_t ir = {
 *         .sda_gpio = CONFIG_..._SDA_GPIO, .scl_gpio = CONFIG_..._SCL_GPIO, .addr = 0x5A,
 *     };
 *     lbr_bind(n, CORNER_SLOT_BRAKE, &lbr_mlx90614, &ir);
 *     n->sensors[CORNER_SLOT_BRAKE].params = lbr_mlx90614_probe(&ir);
 *
 * lbr_mlx90614_probe() reads the emissivity setting while the node is set up
 * (before the session config is built) and returns the slot's params text,
 * "mlx90614 emissivity=0.950", so every session records it; the factory 1.0
 * is marked "(factory)" and logged as a warning.
 *
 * start() refuses while a pin is unset (-1) or not usable on the chip, or the
 * part does not answer its address with a valid PEC; it reads the emissivity
 * setting back and warns if it differs from the one recorded at boot (a part
 * swapped since). Firmware never writes the EEPROM. read() is one Read Word with a repeated
 * start: a NACK, timeout, or bad PEC is BUS_ERROR, the error flag
 * SENSOR_FAULT, a value outside the part's range OUT_OF_RANGE, and the first
 * 250 ms after start NO_DATA. LBR_MLX90614_FAIL_LIMIT failed reads in a row
 * return <0, and the runtime restarts the part.
 */

typedef struct {
    int     sda_gpio; /* -1 = unset */
    int     scl_gpio;
    int     port; /* I2C port: 0 on every LBR board */
    uint8_t addr; /* 7-bit SMBus address; 0 = LBR_MLX90614_ADDR_DEFAULT */

    /* Driver state (zero-initialized). */
    i2c_master_dev_handle_t dev;
    uint64_t                ready_us;
    unsigned                fails;
    float                   emissivity; /* as read back at start() */
    bool                    probed;     /* the boot read answered */
    uint16_t                boot_word;  /* emissivity word read at boot */
    char                    params[64];
} lbr_mlx90614_t;

extern const lbr_driver lbr_mlx90614;

/* Read the emissivity at setup (see above) and return the params text (in
 * `ir`, valid for its lifetime). Call from the node's init(). */
const char *lbr_mlx90614_probe(lbr_mlx90614_t *ir);
