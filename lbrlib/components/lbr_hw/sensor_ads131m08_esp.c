#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/bus_esp.h"
#include "lbr/part_ads131m08_esp.h"

/*
 * SPI side of the TI ADS131M08 driver (see lbr/part_ads131m08_esp.h).
 * Datasheet: TI SBAS950B. Every frame is the full ten 24-bit words: the
 * reset needs them (8.4.1.3) and reading the whole frame keeps DRDY
 * predictable (8.5.1.11).
 */

static const char *TAG = "ads131m08";

#define SPI_HZ_DEFAULT 4000000
#define XFER_TICKS     (pdMS_TO_TICKS(5) > 1 ? pdMS_TO_TICKS(5) : 2)

/* SYNC/RESET low for at least 2048 CLKIN periods resets the part (8.4.1.2,
 * tw(RSL) in 6.6): 250 us at 8.192 MHz; held for 1 ms. Afterwards the host
 * waits tREGACQ (5 us, 6.7) before talking to it; waited 100 us. */
#define RESET_LOW_US   1000
#define REGACQ_WAIT_US 100

/* The collector: a frame every 2 ms keeps the two-deep FIFO (8 ms at 250 SPS)
 * from ever overflowing; above the acquisition tasks (10), below CAN RX (12). */
#define COLLECT_MS    2
#define COLLECT_PRIO  11
#define COLLECT_STACK 3072

static void log_once(lbr_ads131m08_t *a, const char *why)
{
    if (a->last_error != why) {
        ESP_LOGE(TAG, "not starting: %s", why);
        a->last_error = why;
    }
}

/* One ten-word frame: send `cmd` (+ registers), receive into f. 0, or <0 if
 * the transfer failed (the CRC is in f->crc_ok). */
static int xfer(lbr_ads131m08_t *a, uint16_t cmd, const uint16_t *regs, size_t n_regs,
                lbr_ads131m08_frame_t *f)
{
    lbr_ads131m08_frame(a->tx, cmd, regs, n_regs);
    memset(a->rx, 0, sizeof a->rx);
    spi_transaction_t t = {
        .length    = LBR_ADS131M08_FRAME_BYTES * 8u,
        .tx_buffer = a->tx,
        .rx_buffer = a->rx,
    };
    if (spi_device_polling_start(a->dev, &t, XFER_TICKS) != ESP_OK) {
        a->spi_errors++;
        return -1;
    }
    if (spi_device_polling_end(a->dev, XFER_TICKS) != ESP_OK &&
        spi_device_polling_end(a->dev, XFER_TICKS) != ESP_OK) {
        a->spi_errors++;
        a->spi_stuck = true; /* the transfer is still in flight: never start another */
        return -1;
    }
    a->frames++;
    lbr_ads131m08_decode(a->rx, f);
    if (!f->crc_ok) {
        a->crc_errors++;
    }
    return 0;
}

static int pins_up(lbr_ads131m08_t *a)
{
    if (a->pins_ready) {
        return 0;
    }
    if (a->drdy_gpio >= 0) {
        const gpio_config_t in = {
            .pin_bit_mask = 1ull << a->drdy_gpio,
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE, /* DRDY is push-pull (MODE.DRDY_HiZ = 0) */
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&in) != ESP_OK) {
            return -1;
        }
    }
    if (a->sync_rst_gpio >= 0) {
        gpio_set_level(a->sync_rst_gpio, 1); /* active low: idle high */
        const gpio_config_t out = {
            .pin_bit_mask = 1ull << a->sync_rst_gpio,
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&out) != ESP_OK) {
            return -1;
        }
        gpio_set_level(a->sync_rst_gpio, 1);
    }
    a->pins_ready = true;
    return 0;
}

static int spi_up(lbr_ads131m08_t *a)
{
    if (a->dev != NULL) {
        return 0;
    }
    if (lbr_spi_bus(LBR_SPI_HOST, a->sclk_gpio, a->mosi_gpio, a->miso_gpio, 64) != ESP_OK) {
        return -1;
    }
    const spi_device_interface_config_t dev = {
        .mode             = 1, /* CPOL 0, CPHA 1 (8.5.1) */
        .clock_speed_hz   = a->spi_hz > 0 ? a->spi_hz : SPI_HZ_DEFAULT,
        .spics_io_num     = a->cs_gpio,
        .cs_ena_posttrans = 1, /* td(SCCS) >= 10 ns after the last SCLK edge (6.6) */
        .queue_size       = 1,
    };
    return spi_bus_add_device(LBR_SPI_HOST, &dev, &a->dev) == ESP_OK ? 0 : -1;
}

/* Expect `want` (under `mask`) as the response word of a CRC-clean frame. */
static bool expect(const lbr_ads131m08_frame_t *f, uint16_t mask, uint16_t want)
{
    return f->crc_ok && (f->response & mask) == want;
}

/* Clock out every conversion into the window (see the header). */
static void collect_task(void *arg)
{
    lbr_ads131m08_t *a = arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(COLLECT_MS) > 0 ? pdMS_TO_TICKS(COLLECT_MS) : 1);
        if (!a->collecting || (a->drdy_gpio >= 0 && gpio_get_level(a->drdy_gpio) != 0)) {
            continue; /* not configured, or DRDY high: no new conversion */
        }
        xSemaphoreTake(a->spi_lock, portMAX_DELAY);
        lbr_ads131m08_frame_t f;
        bool                  ok = a->collecting && !a->spi_stuck;
        if (ok) {
            ok = xfer(a, LBR_ADS131M08_CMD_NULL, NULL, 0, &f) == 0;
        }
        xSemaphoreGive(a->spi_lock);
        if (!a->collecting) {
            continue;
        }
        portENTER_CRITICAL(&a->acc_mux);
        if (ok) {
            lbr_ads131m08_acc_add(&a->acc, &f);
        } else if (a->acc.bad_xfer < UINT16_MAX) {
            a->acc.bad_xfer++;
        }
        portEXIT_CRITICAL(&a->acc_mux);
    }
}

static int ads_start_locked(lbr_ads131m08_t *a);

static int ads_start(void *self)
{
    lbr_ads131m08_t *a   = self;
    const char      *bad = lbr_ads131m08_common_mode_error(&a->cal);
    if (bad != NULL) {
        log_once(a, bad); /* also in the session params (lbr_ads131m08_params) */
        return -1;
    }
    if (a->sclk_gpio < 0 || a->mosi_gpio < 0 || a->miso_gpio < 0 || a->cs_gpio < 0) {
        log_once(a, "SCLK, MOSI, MISO, or CS pin unset");
        return -1;
    }
    if (!lbr_pin_ok("ADS131M08 CS", a->cs_gpio, LBR_PIN_OUTPUT) ||
        !lbr_pin_ok("ADS131M08 DRDY", a->drdy_gpio, LBR_PIN_OPTIONAL) ||
        !lbr_pin_ok("ADS131M08 SYNC/RESET", a->sync_rst_gpio, LBR_PIN_OUTPUT | LBR_PIN_OPTIONAL)) {
        log_once(a, "a pin is not usable on this chip");
        return -1;
    }
    if (!lbr_ads131m08_cal_valid(&a->cal)) {
        log_once(a, "invalid gain, bridge, excitation, or gauge factor");
        return -1;
    }
    if (a->collector == NULL) {
        if (a->spi_lock == NULL) {
            portMUX_INITIALIZE(&a->acc_mux);
            a->spi_lock = xSemaphoreCreateMutex();
        }
        if (a->spi_lock == NULL || xTaskCreate(collect_task, "ads_collect", COLLECT_STACK, a,
                                               COLLECT_PRIO, &a->collector) != pdPASS) {
            log_once(a, "no memory for the collector task");
            a->collector = NULL;
            return -1;
        }
    }
    a->collecting = false;
    xSemaphoreTake(a->spi_lock, portMAX_DELAY);
    int rc = ads_start_locked(a);
    xSemaphoreGive(a->spi_lock);
    return rc;
}

static int ads_start_locked(lbr_ads131m08_t *a)
{
    if (a->spi_stuck) {
        log_once(a, "an SPI transfer never finished; reboot needed");
        return -1;
    }
    if (pins_up(a) != 0 || spi_up(a) != 0) {
        log_once(a, "cannot set up the SPI device or the DRDY / SYNC pins");
        return -1;
    }

    if (a->sync_rst_gpio >= 0) {
        gpio_set_level(a->sync_rst_gpio, 0);
        esp_rom_delay_us(RESET_LOW_US);
        gpio_set_level(a->sync_rst_gpio, 1);
        esp_rom_delay_us(REGACQ_WAIT_US);
    }

    const uint16_t gain    = lbr_ads131m08_gain_reg((unsigned)lbr_ads131m08_gain_code(a->cal.gain));
    const uint16_t regs[4] = {
        LBR_ADS131M08_MODE_VALUE,
        lbr_ads131m08_clock_reg(LBR_ADS131M08_OSR_16384),
        gain,
        gain,
    };
    lbr_ads131m08_frame_t f;

    /* The command reset, then its acknowledge in the next frame (8.5.1.10.2). */
    if (xfer(a, LBR_ADS131M08_CMD_RESET, NULL, 0, &f) != 0) {
        log_once(a, "SPI transfer failed");
        return -1;
    }
    esp_rom_delay_us(REGACQ_WAIT_US);
    if (xfer(a, lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_ID, 1), NULL, 0, &f) != 0 ||
        !expect(&f, 0xFFFFu, LBR_ADS131M08_RESET_ACK)) {
        log_once(a, "no reset acknowledge (FF28h): part absent, unpowered, or no CLKIN?");
        return -1;
    }
    /* MODE, CLOCK, GAIN1, GAIN2 in one WREG; the ID arrives meanwhile. */
    if (xfer(a, lbr_ads131m08_cmd_wreg(LBR_ADS131M08_REG_MODE, 4), regs, 4, &f) != 0 ||
        !expect(&f, LBR_ADS131M08_ID_MASK, LBR_ADS131M08_ID_VALUE)) {
        log_once(a, "ID register is not an ADS131M08 (28xxh)");
        return -1;
    }
    if (xfer(a, lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_MODE, 1), NULL, 0, &f) != 0 ||
        !expect(&f, 0xFFFFu, lbr_ads131m08_wreg_ack(LBR_ADS131M08_REG_MODE, 4))) {
        log_once(a, "register write not acknowledged");
        return -1;
    }
    /* Read each register back: each response arrives with the next command. */
    static const uint8_t back[4] = {LBR_ADS131M08_REG_CLOCK, LBR_ADS131M08_REG_GAIN1,
                                    LBR_ADS131M08_REG_GAIN2, 0};
    for (size_t i = 0; i < 4; i++) {
        uint16_t next = i < 3 ? lbr_ads131m08_cmd_rreg(back[i], 1) : LBR_ADS131M08_CMD_NULL;
        if (xfer(a, next, NULL, 0, &f) != 0 || !expect(&f, 0xFFFFu, regs[i])) {
            log_once(a, "register read-back differs from what was written");
            return -1;
        }
    }
    /* The filter restarts with the new OSR (settles in 33368 CLKIN periods,
     * about 4 ms, Table 8-3): the first window is dropped as NO_DATA. */
    a->settle_reads = 1;
    portENTER_CRITICAL(&a->acc_mux);
    a->acc = (lbr_ads131m08_acc_t){0};
    portEXIT_CRITICAL(&a->acc_mux);
    a->collecting = true;
    ESP_LOGI(TAG, "up: gain %u, %u SPS, each read the mean of its window", (unsigned)a->cal.gain,
             LBR_ADS131M08_ODR_SPS);
    a->last_error = NULL;
    return 0;
}

static int ads_read(void *self, lbr_channels *ch)
{
    lbr_ads131m08_t    *a = self;
    lbr_ads131m08_acc_t w;
    portENTER_CRITICAL(&a->acc_mux);
    w      = a->acc;
    a->acc = (lbr_ads131m08_acc_t){0};
    portEXIT_CRITICAL(&a->acc_mux);
    if (a->spi_stuck) {
        lbr_ch_missing_all(ch, LBR_UNAVAIL_BUS_ERROR);
        return -1;
    }
    if (lbr_ads131m08_acc_fill(&w, &a->cal, ch) != 0) {
        ESP_LOGW(TAG, "STATUS %04x: the part reset or lost its configuration", w.last_bad_status);
        a->collecting = false;
        return -1;
    }
    if (a->settle_reads > 0) {
        a->settle_reads--;
        lbr_ch_missing_all(ch, LBR_UNAVAIL_NO_DATA);
        return 0;
    }
    for (size_t i = 0; i < LBR_ADS131M08_CHANNELS; i++) {
        a->conversions += w.n[i];
    }
    return 0;
}

static bool ads_calibrated(void *self)
{
    const lbr_ads131m08_t *a = self;
    return a->cal.zeroed;
}

const lbr_driver lbr_ads131m08 = {
    .part       = "ads131m08",
    .channels   = LBR_ADS131M08_CHANNELS,
    .start      = ads_start,
    .read       = ads_read,
    .calibrated = ads_calibrated,
};
