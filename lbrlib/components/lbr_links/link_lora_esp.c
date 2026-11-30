#include <stdatomic.h>
#include <string.h>

#include "driver/spi_master.h"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/bus_esp.h"
#include "lbr/lora_policy.h"
#include "lbr/packet.h"
#include "lbr/transport_links.h"
#include "lora_radio_esp.h"
#include "sdkconfig.h"

/*
 * LoRa link: TX for the Central, RX for a pit receiver. The radio itself
 * (SX1262 or SX127x, CONFIG_LBR_LORA_RADIO) sits behind lora_radio_esp.h.
 *
 * TX: one packet is in flight at a time. After each packet the link waits out
 * the duty budget (lbr_lora_next_tx_us) before reporting ready again, so the
 * in-race link stays within its regulatory and self-imposed airtime limits.
 */

static const char *TAG = "lbr_lora";

/* The classic ESP32 and the S3 have a free SPI3 for the radio. The ESP32-C5
 * has one general-purpose host, which the radio shares with the SD card: same
 * SCLK/MOSI/MISO pins, separate chip selects (docs/hardware.md). */
#if SOC_SPI_PERIPH_NUM > 2
#define LORA_SPI_HOST SPI3_HOST
#else
#define LORA_SPI_HOST LBR_SPI_HOST
#endif

/* The radio settings: the same on every LBR radio, both ends of the link. */
#define LORA_PREAMBLE 8

static_assert(CONFIG_LBR_LORA_BW_KHZ == 125 || CONFIG_LBR_LORA_BW_KHZ == 250 ||
                  CONFIG_LBR_LORA_BW_KHZ == 500,
              "CONFIG_LBR_LORA_BW_KHZ must be 125, 250, or 500");

static spi_device_handle_t s_spi;
static QueueHandle_t       s_txq;
static lbr_transport_t     s_link;
static lbr_lora_modem_t    s_modem;
static uint32_t            s_duty_permille;
static uint32_t            s_seq;
static atomic_bool         s_ready;
static atomic_uint         s_sent, s_dropped, s_bytes, s_errors;

typedef struct {
    uint8_t len;
    uint8_t data[LBR_PKT_LORA_MAX];
} tx_item_t;

/* Bring up the SPI bus (or join it) and add the radio as its own device. */
static bool spi_up(void)
{
    if (s_spi != NULL) {
        return true;
    }
    if (CONFIG_LBR_LORA_SCLK_GPIO < 0 || CONFIG_LBR_LORA_MOSI_GPIO < 0 ||
        CONFIG_LBR_LORA_MISO_GPIO < 0 || CONFIG_LBR_LORA_CS_GPIO < 0) {
        ESP_LOGE(TAG, "LoRa pins not configured (CONFIG_LBR_LORA_* are TBD)");
        return false;
    }
    if (!lbr_pin_ok("LoRa CS", CONFIG_LBR_LORA_CS_GPIO, LBR_PIN_OUTPUT) ||
        !lbr_pin_ok("LoRa RST", CONFIG_LBR_LORA_RST_GPIO, LBR_PIN_OUTPUT | LBR_PIN_OPTIONAL)) {
        return false; /* not usable on this chip (logged) */
    }
#if !(SOC_SPI_PERIPH_NUM > 2) && !CONFIG_LBR_SD_BUS_SDMMC
    /* One SPI host, shared with the SD card: the radio must be wired to the
     * same SCLK/MOSI/MISO, or it would silently be driven on the card's. */
    if (CONFIG_LBR_LORA_SCLK_GPIO != CONFIG_LBR_SD_SPI_SCLK_GPIO ||
        CONFIG_LBR_LORA_MOSI_GPIO != CONFIG_LBR_SD_SPI_MOSI_GPIO ||
        CONFIG_LBR_LORA_MISO_GPIO != CONFIG_LBR_SD_SPI_MISO_GPIO) {
        ESP_LOGE(TAG, "LoRa SCLK/MOSI/MISO must equal the SD card's (shared SPI bus)");
        return false;
    }
#endif
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 8 * 1000 * 1000, /* SX127x max 10 MHz, SX126x max 16 MHz */
        .mode           = 0,               /* CPOL 0, CPHA 0 on both radios */
        .spics_io_num   = CONFIG_LBR_LORA_CS_GPIO,
        .queue_size     = 1,
    };
    /* max transfer as the SD card's, whichever brings the bus up */
    if (lbr_spi_bus(LORA_SPI_HOST, CONFIG_LBR_LORA_SCLK_GPIO, CONFIG_LBR_LORA_MOSI_GPIO,
                    CONFIG_LBR_LORA_MISO_GPIO, 16 * 1024) != ESP_OK ||
        spi_bus_add_device(LORA_SPI_HOST, &dev, &s_spi) != ESP_OK) {
        ESP_LOGE(TAG, "SPI init failed");
        s_spi = NULL;
        return false;
    }
    return true;
}

static bool radio_up(void)
{
    s_modem = (lbr_lora_modem_t){
        .sf       = CONFIG_LBR_LORA_SF,
        .bw_hz    = CONFIG_LBR_LORA_BW_KHZ * 1000u,
        .cr       = CONFIG_LBR_LORA_CR,
        .preamble = LORA_PREAMBLE,
        .crc      = true,
        .implicit = false,
    };
    if (!spi_up() || !lora_radio_init(s_spi, &s_modem)) {
        return false;
    }
    ESP_LOGI(TAG, "%s up: %d Hz SF%d BW%dk CR4/%d %d dBm sync 0x%02x", lora_radio_name,
             CONFIG_LBR_LORA_FREQ_HZ, CONFIG_LBR_LORA_SF, CONFIG_LBR_LORA_BW_KHZ,
             CONFIG_LBR_LORA_CR + 4, CONFIG_LBR_LORA_TX_DBM, CONFIG_LBR_LORA_SYNC_WORD);
    return true;
}

/* ------------------------------------------------------------------------ */
/* TX (the Central)                                                          */

static void tx_task(void *arg)
{
    (void)arg;
    tx_item_t item;
    for (;;) {
        atomic_store(&s_ready, true);
        xQueueReceive(s_txq, &item, portMAX_DELAY);
        atomic_store(&s_ready, false);

        lbr_pkt_restamp(item.data, item.len, LBR_LINK_LORA, s_seq);
        uint32_t airtime = lbr_lora_airtime_us(&s_modem, item.len);
        uint64_t start   = (uint64_t)esp_timer_get_time();
        if (lora_radio_transmit(item.data, item.len, airtime)) {
            s_seq++;
            atomic_fetch_add(&s_sent, 1);
            atomic_fetch_add(&s_bytes, item.len);
        } else {
            atomic_fetch_add(&s_errors, 1);
            ESP_LOGW(TAG, "TX failed or timed out");
        }
        uint64_t next = lbr_lora_next_tx_us(start, airtime, s_duty_permille);
        uint64_t now  = (uint64_t)esp_timer_get_time();
        if (next > now) {
            vTaskDelay(pdMS_TO_TICKS((next - now) / 1000u + 1u));
        }
    }
}

static int lora_send(lbr_transport_t *self, const uint8_t *pkt, size_t len)
{
    (void)self;
    tx_item_t item;
    if (len > LBR_PKT_LORA_MAX || !atomic_load(&s_ready)) {
        atomic_fetch_add(&s_dropped, 1);
        return -1;
    }
    item.len = (uint8_t)len;
    memcpy(item.data, pkt, len);
    if (xQueueSend(s_txq, &item, 0) != pdTRUE) {
        atomic_fetch_add(&s_dropped, 1);
        return -1;
    }
    atomic_store(&s_ready, false);
    return 0;
}

static void lora_stats(lbr_transport_t *self, lbr_transport_stats_t *out)
{
    (void)self;
    out->packets_sent    = atomic_load(&s_sent);
    out->packets_dropped = atomic_load(&s_dropped);
    out->bytes_sent      = atomic_load(&s_bytes);
    out->errors          = atomic_load(&s_errors);
    out->connected       = s_spi != NULL;
}

bool lbr_link_lora_ready(void)
{
    return atomic_load(&s_ready);
}

lbr_transport_t *lbr_link_lora_start(uint32_t duty_permille)
{
    s_duty_permille = duty_permille;
    if (!radio_up()) {
        return NULL;
    }
    s_txq = xQueueCreate(1, sizeof(tx_item_t));
    if (s_txq == NULL || xTaskCreate(tx_task, "lbr_lora", 4096, NULL, 4, NULL) != pdPASS) {
        return NULL;
    }
    s_link = (lbr_transport_t){
        .name      = "lora",
        .kind      = LBR_LINK_LORA,
        .send      = lora_send,
        .get_stats = lora_stats,
    };
    return &s_link;
}

/* ------------------------------------------------------------------------ */
/* RX (a pit receiver)                                                       */

bool lbr_link_lora_rx_start(void)
{
    return radio_up() && lora_radio_rx_start();
}

lbr_lora_rx_status_t lbr_link_lora_receive(lbr_lora_rx_packet_t *out, uint32_t timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    for (;;) {
        lbr_lora_rx_status_t st = lora_radio_rx_poll(out);
        if (st != LBR_LORA_RX_NONE || esp_timer_get_time() >= deadline) {
            return st;
        }
        vTaskDelay(pdMS_TO_TICKS(lora_radio_poll_ms));
    }
}
