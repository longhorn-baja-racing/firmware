#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "lbr/driver.h"
#include "lbr/part_bno085.h"

/*
 * BNO085 / BNO086 sensor hub on I2C (SH-2 over SHTP), as a part driver with
 * 10 channels: acceleration X Y Z (m/s^2), calibrated angular rate X Y Z
 * (rad/s), orientation quaternion W X Y Z, all in the part's own axes.
 * The hub reports each at 100 Hz (Set Feature, [SH2] 6.5.4); read() keeps the
 * latest of each and reports a group NO_DATA once it is older than three
 * periods. Protocol and parsing: lbr/part_bno085.h.
 *
 * Wiring ([DS] 1.2.2): PS0 and PS1 to ground (I2C), BOOTN pulled up, SA0
 * picks address 0x4A (low) or 0x4B (high), 2..4 kOhm pull-ups on SCL/SDA.
 * H_INTN (int_gpio) is required: start() refuses without it (a poll of an
 * idle hub would wait in clock stretching for its next report, [DS]
 * 1.2.2.2, inside the 100 Hz sampling task). NRST (rst_gpio) is optional;
 * without it start() resets the hub over SHTP.
 *
 * Orientation: the Game Rotation Vector by default (no magnetometer: the
 * steel frame and the engine disturb it; the heading drifts slowly and
 * starts at an arbitrary angle), or the Rotation Vector (heading referenced
 * to magnetic north).
 *
 *     static lbr_bno085_esp_t imu = LBR_BNO085_ESP_DEFAULTS;   // then set pins
 *     lbr_bind(n, CENTRAL_SLOT_CHASSIS, &lbr_bno085, &imu);
 */

#define LBR_BNO085_ADDR_SA0_LOW  0x4A /* [DS] 1.2.2.1 Figure 1-12 */
#define LBR_BNO085_ADDR_SA0_HIGH 0x4B
#define LBR_BNO085_RX_MAX        256 /* largest transfer read whole; longer ones are discarded */

typedef struct {
    /* Set by the app (pins -1 = not wired). */
    int             i2c_port; /* I2C_NUM_0 on every LBR board */
    int             sda_gpio, scl_gpio;
    int             int_gpio; /* H_INTN, required */
    int             rst_gpio; /* NRST, optional */
    uint8_t         addr;
    lbr_bno085_rv_t rv; /* rotation vector (magnetometer) or game rotation vector */

    /* Driver state. */
    i2c_master_dev_handle_t dev;
    bool                    pins_ready;
    bool                    int_warned; /* the missing H_INTN was logged */
    uint8_t                 phase;
    uint64_t                phase_us;
    uint64_t                feature_us[LBR_BNO085_GROUPS]; /* last Set Feature sent */
    uint8_t                 tx_seq[LBR_SHTP_CHANNELS];
    uint16_t                discard_left; /* cargo bytes of a cut transfer still to skip */
    uint32_t                bus_errors;   /* failed I2C transactions (wraps) */
    uint32_t                errors_in_row;
    uint32_t                config_sent; /* Set Feature commands sent (wraps) */
    lbr_bno085_t            hub;
    uint8_t                 buf[LBR_BNO085_RX_MAX];
} lbr_bno085_esp_t;

#define LBR_BNO085_ESP_DEFAULTS                                                                    \
    {                                                                                              \
        .i2c_port = 0,                                                                             \
        .sda_gpio = -1,                                                                            \
        .scl_gpio = -1,                                                                            \
        .int_gpio = -1,                                                                            \
        .rst_gpio = -1,                                                                            \
        .addr     = LBR_BNO085_ADDR_SA0_LOW,                                                       \
        .rv       = LBR_BNO085_RV_GAME,                                                            \
    }

extern const lbr_driver lbr_bno085;
