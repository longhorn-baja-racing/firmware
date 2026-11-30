#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "lbr/driver.h"
#include "lbr/part_ism330dhcx.h"

/*
 * ST ISM330DHCX 6-axis IMU on SPI (the shared host LBR_SPI_HOST, lbr/bus_esp.h):
 * six channels, accel X/Y/Z in m/s^2 then gyro X/Y/Z in rad/s, in the part's
 * own axes. Register values and the math: lbr/part_ism330dhcx.h.
 *
 *     static lbr_ism330dhcx_t imu = {
 *         .sclk_gpio = CONFIG_..._SCLK_GPIO, .mosi_gpio = ..., .miso_gpio = ..., .cs_gpio = ...,
 *     };
 *     lbr_bind(n, CORNER_SLOT_IMU, &lbr_ism330dhcx, &imu);
 *
 * start() refuses while a pin is unset (-1), or if WHO_AM_I is not 0x6B or
 * the configuration does not read back. A failed transaction is BUS_ERROR on
 * every channel; a sensor without a new sample is NO_DATA; after
 * LBR_ISM330DHCX_STALE_LIMIT reads with nothing new, or as many failed
 * transactions in a row, read() returns <0 and the runtime restarts the part.
 * The state must be static (internal RAM: the burst lands in it by DMA).
 */

typedef struct {
    int sclk_gpio; /* -1 = unset */
    int mosi_gpio;
    int miso_gpio;
    int cs_gpio;
    int clock_hz; /* 0 = LBR_ISM330DHCX_ESP_CLOCK_HZ; at most LBR_ISM330DHCX_SPI_MAX_HZ */

    /* Driver state (zero-initialized). */
    spi_device_handle_t dev;
    spi_transaction_t   trans;
    bool                pending; /* trans still owned by the SPI driver */
    uint64_t            ready_us;
    unsigned            stale;
    unsigned            fails;
    alignas(4) uint8_t rx[LBR_ISM330DHCX_DATA_LEN];
} lbr_ism330dhcx_t;

/* Default SPI clock: under the part's 10 MHz limit for margin on the board's
 * traces and the GPIO matrix. */
#define LBR_ISM330DHCX_ESP_CLOCK_HZ 8000000

extern const lbr_driver lbr_ism330dhcx;
