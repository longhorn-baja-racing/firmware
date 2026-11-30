#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/spi_master.h"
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
 * start() resets the part (the SYNC/RESET pin if wired, then the RESET
 * command and its FF28h acknowledge), checks the ID register, writes MODE,
 * CLOCK (all channels, OSR 16384 = 250 SPS at 8.192 MHz CLKIN, high
 * resolution, crystal oscillator off), GAIN1 and GAIN2, and reads them back.
 * It returns <0 while a required pin is unset or the part does not answer.
 *
 * read() takes the newest conversion: the part keeps a two-deep FIFO per
 * channel (datasheet 8.5.1.9.1) and the 100 Hz slot reads slower than the
 * 250 SPS data rate, so every read clocks out two frames back to back and uses
 * the second, as the datasheet does after a pause in reading. A frame whose
 * CRC fails reads BUS_ERROR; a channel whose STATUS.DRDY bit is clear in both
 * frames (no conversion since the last read: CLKIN stopped) reads NO_DATA, as
 * does every channel while the DRDY pin (if wired) is high; a clipped code
 * reads OUT_OF_RANGE. A STATUS showing a reset the driver did not ask for
 * (brownout) or a wrong word length makes read() return <0, so the runtime
 * reports the fault and brings the part up again.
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
    alignas(4) uint8_t tx[32];        /* DMA-capable (word aligned, internal RAM) */
    alignas(4) uint8_t rx[32];
} lbr_ads131m08_t;

extern const lbr_driver lbr_ads131m08;
