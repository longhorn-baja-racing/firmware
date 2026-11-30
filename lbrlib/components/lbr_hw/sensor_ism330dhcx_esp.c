#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/bus_esp.h"
#include "lbr/part_ism330dhcx_esp.h"

/*
 * SPI side of the ISM330DHCX driver (lbr/part_ism330dhcx_esp.h). Every
 * transaction is an 8-bit address phase (RW bit + register, datasheet
 * section 5.1.2) then the data phase, polled with a timeout. Short reads and
 * writes use the transaction's own 4-byte buffers; the 12-byte output burst
 * lands in the state's aligned buffer, so the SPI driver never allocates.
 */

static const char *TAG = "ism330dhcx";

#define SPI_WAIT_MS 5 /* bus acquire and completion: a burst takes ~20 us at 8 MHz */
/* tv(SO), SDO valid output time, max (datasheet section 4.4.1, Table 5). */
#define INPUT_DELAY_NS 50

/* Finish a transaction the driver still holds from a timed-out call. */
static esp_err_t settle(lbr_ism330dhcx_t *imu)
{
    if (!imu->pending) {
        return ESP_OK;
    }
    esp_err_t err = spi_device_polling_end(imu->dev, 0);
    if (err == ESP_OK) {
        imu->pending = false;
    }
    return err;
}

static esp_err_t transfer(lbr_ism330dhcx_t *imu)
{
    esp_err_t err = spi_device_polling_start(imu->dev, &imu->trans, pdMS_TO_TICKS(SPI_WAIT_MS));
    if (err != ESP_OK) {
        return err;
    }
    err = spi_device_polling_end(imu->dev, pdMS_TO_TICKS(SPI_WAIT_MS));
    if (err != ESP_OK) {
        imu->pending = true; /* the driver still owns imu->trans */
    }
    return err;
}

static esp_err_t write_reg(lbr_ism330dhcx_t *imu, uint8_t reg, uint8_t value)
{
    esp_err_t err = settle(imu);
    if (err != ESP_OK) {
        return err;
    }
    memset(&imu->trans, 0, sizeof imu->trans);
    imu->trans.flags      = SPI_TRANS_USE_TXDATA;
    imu->trans.addr       = reg;
    imu->trans.length     = 8;
    imu->trans.tx_data[0] = value;
    return transfer(imu);
}

/* Read n <= 4 registers from reg into out (through the transaction's rx_data). */
static esp_err_t read_small(lbr_ism330dhcx_t *imu, uint8_t reg, uint8_t *out, size_t n)
{
    esp_err_t err = settle(imu);
    if (err != ESP_OK) {
        return err;
    }
    memset(&imu->trans, 0, sizeof imu->trans);
    imu->trans.flags    = SPI_TRANS_USE_RXDATA;
    imu->trans.addr     = LBR_ISM330DHCX_SPI_READ | reg;
    imu->trans.length   = 8 * n;
    imu->trans.rxlength = 8 * n;
    err                 = transfer(imu);
    if (err == ESP_OK) {
        memcpy(out, imu->trans.rx_data, n);
    }
    return err;
}

/* The 12-byte output burst from OUTX_L_G into imu->rx. */
static esp_err_t read_burst(lbr_ism330dhcx_t *imu)
{
    esp_err_t err = settle(imu);
    if (err != ESP_OK) {
        return err;
    }
    memset(&imu->trans, 0, sizeof imu->trans);
    imu->trans.flags     = SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL; /* fail, never allocate */
    imu->trans.addr      = LBR_ISM330DHCX_SPI_READ | LBR_ISM330DHCX_OUTX_L_G;
    imu->trans.length    = 8 * LBR_ISM330DHCX_DATA_LEN;
    imu->trans.rxlength  = 8 * LBR_ISM330DHCX_DATA_LEN;
    imu->trans.rx_buffer = imu->rx;
    return transfer(imu);
}

static int ism_start(void *self)
{
    lbr_ism330dhcx_t *imu = self;
    if (imu->sclk_gpio < 0 || imu->mosi_gpio < 0 || imu->miso_gpio < 0 || imu->cs_gpio < 0) {
        return -1; /* pins not set (menuconfig) */
    }
    if (!lbr_pin_ok("ISM330DHCX CS", imu->cs_gpio, LBR_PIN_OUTPUT)) {
        return -1; /* not usable on this chip (logged); bus pins: lbr_spi_bus */
    }
    if (imu->dev == NULL) {
        if (lbr_spi_bus(LBR_SPI_HOST, imu->sclk_gpio, imu->mosi_gpio, imu->miso_gpio, 64) !=
            ESP_OK) {
            return -1;
        }
        int hz = imu->clock_hz > 0 ? imu->clock_hz : LBR_ISM330DHCX_ESP_CLOCK_HZ;
        if (hz > LBR_ISM330DHCX_SPI_MAX_HZ) {
            hz = LBR_ISM330DHCX_SPI_MAX_HZ;
        }
        const spi_device_interface_config_t cfg = {
            .address_bits   = 8,
            .mode           = 3, /* CPOL = 1, CPHA = 1 (datasheet section 4.4.1) */
            .clock_speed_hz = hz,
            .input_delay_ns = INPUT_DELAY_NS,
            .spics_io_num   = imu->cs_gpio,
            .queue_size     = 1,
        };
        esp_err_t err = spi_bus_add_device(LBR_SPI_HOST, &cfg, &imu->dev);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SPI device on CS %d: %s", imu->cs_gpio, esp_err_to_name(err));
            imu->dev = NULL;
            return -1;
        }
    }

    uint8_t id = 0;
    if (read_small(imu, LBR_ISM330DHCX_WHO_AM_I, &id, 1) != ESP_OK || id != LBR_ISM330DHCX_ID) {
        ESP_LOGE(TAG, "WHO_AM_I 0x%02x, expected 0x%02x", id, LBR_ISM330DHCX_ID);
        return -1;
    }

    /* Software reset (CTRL3_C SW_RESET, keeping IF_INC at its default), then
     * wait for the bit to clear itself. */
    if (write_reg(imu, LBR_ISM330DHCX_CTRL3_C,
                  LBR_ISM330DHCX_CTRL3_IF_INC | LBR_ISM330DHCX_CTRL3_SW_RESET) != ESP_OK) {
        return -1;
    }
    bool reset_done = false;
    for (unsigned i = 0; i < LBR_ISM330DHCX_RESET_POLLS && !reset_done; i++) {
        vTaskDelay(1);
        uint8_t ctrl3 = LBR_ISM330DHCX_CTRL3_SW_RESET;
        reset_done    = read_small(imu, LBR_ISM330DHCX_CTRL3_C, &ctrl3, 1) == ESP_OK &&
                        (ctrl3 & LBR_ISM330DHCX_CTRL3_SW_RESET) == 0;
    }
    if (!reset_done) {
        ESP_LOGE(TAG, "software reset did not complete");
        return -1;
    }

    for (size_t i = 0; i < LBR_ISM330DHCX_CONFIG_WRITES; i++) {
        if (write_reg(imu, lbr_ism330dhcx_config[i].reg, lbr_ism330dhcx_config[i].value) !=
            ESP_OK) {
            return -1;
        }
    }
    uint8_t ctrl[4] = {0};
    if (read_small(imu, LBR_ISM330DHCX_CTRL1_XL, ctrl, sizeof ctrl) != ESP_OK ||
        !lbr_ism330dhcx_config_ok(ctrl)) {
        ESP_LOGE(TAG, "configuration did not read back (%02x %02x %02x %02x)", ctrl[0], ctrl[1],
                 ctrl[2], ctrl[3]);
        return -1;
    }
    uint8_t filt[3] = {0};
    if (read_small(imu, LBR_ISM330DHCX_CTRL6_C, filt, sizeof filt) != ESP_OK ||
        !lbr_ism330dhcx_filters_ok(filt)) {
        ESP_LOGE(TAG, "filter setup did not read back (%02x %02x %02x)", filt[0], filt[1], filt[2]);
        return -1;
    }
    imu->ready_us = (uint64_t)esp_timer_get_time() + LBR_ISM330DHCX_TURN_ON_US;
    imu->stale    = 0;
    imu->fails    = 0;
    ESP_LOGI(TAG, "up: +/-16 g, +/-2000 dps, %u Hz; low pass: accel 41.6 Hz, gyro 48 Hz",
             LBR_ISM330DHCX_ODR_HZ);
    return 0;
}

static int ism_read(void *self, lbr_channels *ch)
{
    lbr_ism330dhcx_t *imu = self;
    if ((uint64_t)esp_timer_get_time() < imu->ready_us) {
        lbr_ch_missing_all(ch, LBR_UNAVAIL_NO_DATA); /* still turning on */
        return 0;
    }
    uint8_t status = 0;
    if (read_small(imu, LBR_ISM330DHCX_STATUS_REG, &status, 1) != ESP_OK ||
        read_burst(imu) != ESP_OK) {
        lbr_ch_missing_all(ch, LBR_UNAVAIL_BUS_ERROR);
        if (++imu->fails >= LBR_ISM330DHCX_STALE_LIMIT) {
            imu->fails = 0;
            return -1; /* the bus is gone: restart the part */
        }
        return 0;
    }
    imu->fails = 0;
    if (lbr_ism330dhcx_fill(status, imu->rx, &imu->stale, ch) != 0) {
        ESP_LOGW(TAG, "no new samples for %u reads: restarting", LBR_ISM330DHCX_STALE_LIMIT);
        imu->stale = 0;
        return -1;
    }
    return 0;
}

const lbr_driver lbr_ism330dhcx = {
    .part     = "ism330dhcx",
    .channels = 6,
    .start    = ism_start,
    .read     = ism_read,
};
