#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lbr/driver.h"
#include "lbr/part_ads131m08.h"

/*
 * TI ADS131M08 bridge ADC on SPI (mode 1), eight strain channels in
 * microstrain. The pure part (frames, CRC, strain math) is
 * lbr/part_ads131m08.h.
 *
 *     static lbr_ads131m08_t adc = {.sclk_gpio = ..., .cal = {...}};
 *     lbr_bind(n, STRESS_SLOT_STRESS, &lbr_ads131m08, &adc);
 *
 * start() refuses a calibration that puts the inputs outside their common
 * mode range (gain >= 8 with excitation / 2 above 1.5 V, SBAS950B 6.3; the
 * reason goes to the log and the session params), a required pin that is
 * unset or not usable on the chip, and a part that does not answer. It
 * resets the part (the SYNC/RESET pin if wired, then the RESET command and
 * its FF28h acknowledge), checks the ID register, writes MODE, CLOCK (all
 * channels, OSR 16384 = 250 SPS at 8.192 MHz CLKIN, high resolution,
 * crystal oscillator off), GAIN1 and GAIN2, and reads them back.
 *
 * Every conversion is used: a collector task (one per part, started by the
 * first start()) clocks out a frame every 2 ms (only while DRDY is low, if
 * the pin is wired), well inside the two-deep FIFO's 8 ms at 250 SPS
 * (8.5.1.9.1), and adds each new conversion to a window
 * (lbr/part_ads131m08.h, lbr_ads131m08_acc_t). read() takes the window and
 * reports each channel's mean over the 10 ms since the previous read: a
 * low-pass whose nulls fall on 100, 200, ... Hz, the frequencies that would
 * otherwise alias to DC, with no sampling jitter. A frame whose CRC fails is
 * dropped and counted (BUS_ERROR if a window got nothing else); a channel
 * with no new conversion in the window (CLKIN stopped) reads NO_DATA; a
 * clipped conversion makes the window OUT_OF_RANGE. A STATUS showing a reset
 * the driver did not ask for (brownout) or a wrong word length makes read()
 * return <0, so the runtime reports the fault and brings the part up again.
 */

typedef struct {
    /* Pins (from Kconfig; -1 = unset). DRDY and SYNC/RESET are optional. */
    int sclk_gpio;
    int mosi_gpio; /* to DIN */
    int miso_gpio; /* from DOUT */
    int cs_gpio;
    int drdy_gpio;
    int sync_rst_gpio;
    int spi_hz; /* SCLK; 0 = 4 MHz (the part allows up to 25 MHz, tc(SC) >= 40 ns) */

    lbr_ads131m08_cal_t cal; /* gain, bridge, excitation, gauge factor, zeros */

    /* Driver state; zero-initialized. */
    spi_device_handle_t dev;
    bool                pins_ready;
    bool                spi_stuck;    /* a transfer never finished; start() refuses */
    uint8_t             settle_reads; /* reads to discard after start() */
    const char         *last_error;   /* last start() failure logged (no repeats) */
    uint32_t            frames;       /* frames clocked */
    uint32_t            crc_errors;   /* frames whose output CRC failed */
    uint32_t            spi_errors;   /* transfers that failed or timed out */
    uint32_t            conversions;  /* channel conversions averaged (wraps) */
    SemaphoreHandle_t   spi_lock;     /* the collector and start() share the device */
    TaskHandle_t        collector;
    volatile bool       collecting; /* the part is configured: the collector reads it */
    portMUX_TYPE        acc_mux;
    lbr_ads131m08_acc_t acc;   /* conversions since the last read() */
    alignas(4) uint8_t tx[32]; /* DMA-capable (word aligned, internal RAM) */
    alignas(4) uint8_t rx[32];
} lbr_ads131m08_t;

extern const lbr_driver lbr_ads131m08;
