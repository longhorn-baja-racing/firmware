#include "sdkconfig.h"

#if CONFIG_LBR_LORA_RADIO_SX127X

#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lora_radio_esp.h"

/*
 * SX1276/77/78/79 (RFM95-class) radio in LoRa mode, TX only: the register
 * interface with an optional DIO0 TxDone line.
 */

static const char *TAG = "lbr_lora";

const char *const lora_radio_name    = "SX127x";
const uint32_t    lora_radio_poll_ms = 5;

/* SX127x registers (LoRa mode). */
#define REG_FIFO           0x00
#define REG_OP_MODE        0x01
#define REG_FRF_MSB        0x06
#define REG_FRF_MID        0x07
#define REG_FRF_LSB        0x08
#define REG_PA_CONFIG      0x09
#define REG_OCP            0x0B
#define REG_FIFO_ADDR_PTR  0x0D
#define REG_FIFO_TX_BASE   0x0E
#define REG_IRQ_FLAGS      0x12
#define REG_MODEM_CONFIG_1 0x1D
#define REG_MODEM_CONFIG_2 0x1E
#define REG_PREAMBLE_MSB   0x20
#define REG_PREAMBLE_LSB   0x21
#define REG_PAYLOAD_LENGTH 0x22
#define REG_MODEM_CONFIG_3 0x26
#define REG_SYNC_WORD      0x39
#define REG_DIO_MAPPING_1  0x40
#define REG_VERSION        0x42
#define REG_PA_DAC         0x4D

#define MODE_LONG_RANGE 0x80
#define MODE_SLEEP      0x00
#define MODE_STDBY      0x01
#define MODE_TX         0x03
#define IRQ_TX_DONE     0x08
#define PA_BOOST        0x80
#define SX127X_VERSION  0x12

static_assert(CONFIG_LBR_LORA_TX_DBM <= 20, "the SX127x PA_BOOST output tops out at +20 dBm");

static spi_device_handle_t s_spi;

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    spi_transaction_t t = {
        .flags   = SPI_TRANS_USE_TXDATA,
        .length  = 16,
        .tx_data = {(uint8_t)(reg | 0x80), val},
    };
    return spi_device_polling_transmit(s_spi, &t);
}

static uint8_t reg_read(uint8_t reg)
{
    spi_transaction_t t = {
        .flags   = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length  = 16,
        .tx_data = {(uint8_t)(reg & 0x7F), 0},
    };
    if (spi_device_polling_transmit(s_spi, &t) != ESP_OK) {
        return 0;
    }
    return t.rx_data[1];
}

static esp_err_t fifo_write(const uint8_t *data, size_t len)
{
    uint8_t buf[1 + LBR_PKT_LORA_MAX];
    buf[0] = REG_FIFO | 0x80;
    memcpy(buf + 1, data, len);
    spi_transaction_t t = {.length = 8 * (len + 1), .tx_buffer = buf};
    return spi_device_polling_transmit(s_spi, &t);
}

/* Write a register and read it back (under `mask`): false, with the register
 * named in the log, if the SPI transfer fails or the radio holds another
 * value (a wrong part, a bad bus, or a setting the radio does not take). */
static bool reg_set(uint8_t reg, uint8_t val, uint8_t mask, const char *name)
{
    if (reg_write(reg, val) != ESP_OK) {
        ESP_LOGE(TAG, "SX127x %s (0x%02x): SPI write failed", name, reg);
        return false;
    }
    uint8_t got = reg_read(reg);
    if ((got & mask) != (val & mask)) {
        ESP_LOGE(TAG, "SX127x %s (0x%02x): wrote 0x%02x, reads back 0x%02x", name, reg, val, got);
        return false;
    }
    return true;
}

bool lora_radio_init(spi_device_handle_t spi, const lbr_lora_modem_t *m)
{
    s_spi = spi;
    if (!lbr_pin_ok("LoRa DIO0", CONFIG_LBR_LORA_DIO0_GPIO, LBR_PIN_OPTIONAL)) {
        return false; /* not usable on this chip (logged) */
    }
    if (CONFIG_LBR_LORA_DIO0_GPIO >= 0) {
        gpio_set_direction(CONFIG_LBR_LORA_DIO0_GPIO, GPIO_MODE_INPUT);
    }
    if (CONFIG_LBR_LORA_RST_GPIO >= 0) {
        gpio_set_direction(CONFIG_LBR_LORA_RST_GPIO, GPIO_MODE_OUTPUT);
        gpio_set_level(CONFIG_LBR_LORA_RST_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(2));
        gpio_set_level(CONFIG_LBR_LORA_RST_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    uint8_t version = reg_read(REG_VERSION);
    if (version != SX127X_VERSION) {
        ESP_LOGE(TAG, "SX127x not found (version 0x%02x)", version);
        return false;
    }
    /* LoRa mode can only be selected in sleep (RegOpMode bit 7). Bit 6
     * (AccessSharedReg) and bit 3 (LowFrequencyModeOn) are left alone by the
     * check: only LongRangeMode and the mode bits matter. */
    if (!reg_set(REG_OP_MODE, MODE_LONG_RANGE | MODE_SLEEP, 0x87, "RegOpMode (LoRa sleep)")) {
        return false;
    }

    uint64_t frf     = ((uint64_t)CONFIG_LBR_LORA_FREQ_HZ << 19) / 32000000u;
    uint8_t  bw_code = m->bw_hz == 500000u ? 9 : m->bw_hz == 250000u ? 8 : 7;
    bool     ok =
        reg_set(REG_FRF_MSB, (uint8_t)(frf >> 16), 0xFF, "RegFrfMsb") &&
        reg_set(REG_FRF_MID, (uint8_t)(frf >> 8), 0xFF, "RegFrfMid") &&
        reg_set(REG_FRF_LSB, (uint8_t)frf, 0xFF, "RegFrfLsb") &&
        reg_set(REG_MODEM_CONFIG_1, (uint8_t)((bw_code << 4) | (m->cr << 1)), 0xFF,
                "RegModemConfig1 (BW, CR)") &&
        reg_set(REG_MODEM_CONFIG_2, (uint8_t)((m->sf << 4) | (m->crc ? 0x04 : 0x00)), 0xFF,
                "RegModemConfig2 (SF, CRC)") &&
        reg_set(REG_MODEM_CONFIG_3, (uint8_t)((lbr_lora_ldro(m) ? 0x08 : 0x00) | 0x04 /* AGC */),
                0x0C, "RegModemConfig3 (LDRO, AGC)") &&
        reg_set(REG_PREAMBLE_MSB, (uint8_t)(m->preamble >> 8), 0xFF, "RegPreambleMsb") &&
        reg_set(REG_PREAMBLE_LSB, (uint8_t)m->preamble, 0xFF, "RegPreambleLsb") &&
        reg_set(REG_SYNC_WORD, CONFIG_LBR_LORA_SYNC_WORD, 0xFF, "RegSyncWord");
    if (!ok) {
        return false;
    }

    /* PA_BOOST output; +20 dBm needs the high-power DAC setting. */
    int dbm = CONFIG_LBR_LORA_TX_DBM;
    if (dbm > 17) {
        ok = reg_set(REG_PA_DAC, 0x87, 0x07, "RegPaDac") &&
             reg_set(REG_PA_CONFIG, (uint8_t)(PA_BOOST | (dbm - 5)), 0x8F, "RegPaConfig") &&
             reg_set(REG_OCP, 0x20 | 0x12, 0x3F, "RegOcp"); /* 150 mA over-current trip */
    } else {
        ok = reg_set(REG_PA_DAC, 0x84, 0x07, "RegPaDac") &&
             reg_set(REG_PA_CONFIG, (uint8_t)(PA_BOOST | (dbm - 2)), 0x8F, "RegPaConfig") &&
             reg_set(REG_OCP, 0x20 | 0x0B, 0x3F, "RegOcp"); /* 100 mA over-current trip */
    }
    ok = ok && reg_set(REG_FIFO_TX_BASE, 0, 0xFF, "RegFifoTxBaseAddr") &&
         reg_set(REG_DIO_MAPPING_1, 0x40, 0xC0, "RegDioMapping1 (DIO0 = TxDone)") &&
         reg_set(REG_OP_MODE, MODE_LONG_RANGE | MODE_STDBY, 0x87, "RegOpMode (LoRa standby)");
    if (!ok) {
        return false;
    }
    ESP_LOGI(TAG, "SX127x set up and read back: %lu Hz, SF%u, %lu Hz BW, CR 4/%u",
             (unsigned long)CONFIG_LBR_LORA_FREQ_HZ, (unsigned)m->sf, (unsigned long)m->bw_hz,
             (unsigned)(m->cr + 4u));
    return true;
}

bool lora_radio_transmit(const uint8_t *data, size_t len, uint32_t airtime_us)
{
    reg_write(REG_OP_MODE, MODE_LONG_RANGE | MODE_STDBY);
    reg_write(REG_FIFO_ADDR_PTR, 0);
    if (fifo_write(data, len) != ESP_OK) {
        return false;
    }
    reg_write(REG_PAYLOAD_LENGTH, (uint8_t)len);
    reg_write(REG_IRQ_FLAGS, 0xFF);
    reg_write(REG_OP_MODE, MODE_LONG_RANGE | MODE_TX);

    /* Poll TxDone (DIO0 is optional wiring). Generous timeout: 2x airtime. */
    int64_t deadline = esp_timer_get_time() + 2 * (int64_t)airtime_us + 50000;
    while (esp_timer_get_time() < deadline) {
        bool done = CONFIG_LBR_LORA_DIO0_GPIO >= 0 ? gpio_get_level(CONFIG_LBR_LORA_DIO0_GPIO)
                                                   : (reg_read(REG_IRQ_FLAGS) & IRQ_TX_DONE);
        if (done) {
            reg_write(REG_IRQ_FLAGS, 0xFF);
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(lora_radio_poll_ms));
    }
    reg_write(REG_OP_MODE, MODE_LONG_RANGE | MODE_STDBY);
    return false;
}

bool lora_radio_rx_start(void)
{
    ESP_LOGE(TAG, "receive needs the SX126x driver (CONFIG_LBR_LORA_RADIO_SX126X)");
    return false;
}

lbr_lora_rx_status_t lora_radio_rx_poll(lbr_lora_rx_packet_t *out)
{
    (void)out;
    return LBR_LORA_RX_FAULT;
}

#endif /* CONFIG_LBR_LORA_RADIO_SX127X */
