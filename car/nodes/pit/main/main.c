#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lbr/cobs.h"
#include "lbr/packet.h"
#include "lbr/transport.h"
#include "lbr/transport_links.h"
#include "sdkconfig.h"

/*
 * Pit LoRa receiver (Heltec WiFi LoRa 32 V3). Not a car node: it never joins
 * CAN and has no catalog id. It listens to the Central's LoRa link with the
 * same radio settings and hands every packet to the laptop on its USB serial
 * port, byte for byte as received, in the Central's USB framing: the packet
 * COBS-encoded, then 0x00 (lbr/packet.h). `lbr_decode.py serial PORT` and the
 * dashboard app's serial source read it as the LoRa stream it is (link 0 in
 * the packet header, the Central's own LoRa seq numbers, so a gap is a packet
 * lost on the air).
 *
 * Receiver statistics go out as plain log text lines, once a second, each
 * ended by 0x00 so the next packet frame starts clean; a reader that splits
 * at 0x00 sees them as frames that are not packets and skips them (or prints
 * them: lbr_decode.py serial does).
 */

static const char *TAG = "pit";

#define UART_PORT    UART_NUM_0
#define RX_BUF       256
#define LOG_LINE_MAX 200
#define STATS_US     1000000

static SemaphoreHandle_t s_tx_lock;
static uint8_t           s_enc[LBR_COBS_MAX_ENCODED(LBR_PKT_LORA_MAX) + 1];
static atomic_uint       s_usb_dropped;

/* Receiver counters (the receive task only). */
static uint32_t             s_received, s_crc_err, s_hdr_err, s_not_lbr, s_lost, s_faults;
static bool                 s_have_seq;
static uint32_t             s_last_seq;
static lbr_lora_rx_packet_t s_last; /* link quality of the last packet heard */
static bool                 s_have_last;

/* Write `n` bytes whole or not at all: a frame cut short would corrupt the
 * next one too. Never waits for room; what does not fit is counted. */
static bool usb_write(const void *data, size_t n)
{
    size_t free_bytes = 0;
    uart_get_tx_buffer_free_size(UART_PORT, &free_bytes);
    if (free_bytes < n || uart_write_bytes(UART_PORT, data, n) != (int)n) {
        atomic_fetch_add(&s_usb_dropped, 1);
        return false;
    }
    return true;
}

/* esp_log output: each line as plain text, then 0x00. */
static int log_vprintf(const char *fmt, va_list ap)
{
    char line[LOG_LINE_MAX + 2];
    int  n = vsnprintf(line, LOG_LINE_MAX, fmt, ap);
    if (n <= 0) {
        return n;
    }
    if (xSemaphoreGetMutexHolder(s_tx_lock) == xTaskGetCurrentTaskHandle()) {
        /* Logged from inside our own write path: re-entering would deadlock. */
        atomic_fetch_add(&s_usb_dropped, 1);
        return n;
    }
    size_t len = (size_t)n < LOG_LINE_MAX ? (size_t)n : LOG_LINE_MAX - 1;
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        len--;
    }
    line[len++] = '\n';
    line[len++] = '\0';
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    usb_write(line, len);
    xSemaphoreGive(s_tx_lock);
    return n;
}

/* One received radio packet, unchanged: COBS + 0x00 (as link_usb_esp.c). */
static void forward(const lbr_lora_rx_packet_t *p)
{
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    size_t n   = lbr_cobs_encode(p->data, p->len, s_enc, sizeof s_enc - 1);
    s_enc[n++] = 0x00;
    usb_write(s_enc, n);
    xSemaphoreGive(s_tx_lock);
}

/* Bookkeeping on the packet's own header: packets the radio received fine
 * but that are not LBR packets (another LoRa user on the same sync word), and
 * packets lost on the air (gaps in the Central's LoRa seq). Forwarding does
 * not depend on this. */
static void account(const lbr_lora_rx_packet_t *p)
{
    lbr_pkt_header_t hdr;
    if (!lbr_pkt_parse(p->data, p->len, &hdr, NULL, NULL) || hdr.link != LBR_LINK_LORA) {
        s_not_lbr++;
        return;
    }
    uint32_t gap = hdr.seq - s_last_seq;
    if (s_have_seq && gap >= 2u && gap <= 100000u) {
        s_lost += gap - 1u; /* anything larger or backwards: the Central restarted */
    }
    s_have_seq = true;
    s_last_seq = hdr.seq;
}

static void print_stats(void)
{
    char quality[96] = "no packet yet";
    if (s_have_last) {
        snprintf(quality, sizeof quality, "last %u B rssi %.1f dBm snr %.2f dB signal %.1f dBm",
                 (unsigned)s_last.len, s_last.rssi_x2 / 2.0, s_last.snr_x4 / 4.0,
                 s_last.signal_rssi_x2 / 2.0);
    }
    ESP_LOGI(TAG, "rx %lu lost %lu crc_err %lu hdr_err %lu not_lbr %lu faults %lu usb_drop %u | %s",
             (unsigned long)s_received, (unsigned long)s_lost, (unsigned long)s_crc_err,
             (unsigned long)s_hdr_err, (unsigned long)s_not_lbr, (unsigned long)s_faults,
             atomic_load(&s_usb_dropped), quality);
}

static void start_radio(void)
{
    while (!lbr_link_lora_rx_start()) {
        ESP_LOGE(TAG, "LoRa receiver did not start; retrying in 2 s");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    ESP_LOGI(TAG, "listening (%d Hz SF%d BW%dk CR4/%d sync 0x%02x)", CONFIG_LBR_LORA_FREQ_HZ,
             CONFIG_LBR_LORA_SF, CONFIG_LBR_LORA_BW_KHZ, CONFIG_LBR_LORA_CR + 4,
             CONFIG_LBR_LORA_SYNC_WORD);
}

void app_main(void);
void app_main(void)
{
    s_tx_lock         = xSemaphoreCreateMutex();
    uart_config_t cfg = {
        .baud_rate  = CONFIG_LBR_USB_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (s_tx_lock == NULL ||
        uart_driver_install(UART_PORT, RX_BUF, CONFIG_LBR_USB_TX_BUFFER_KB * 1024, 0, NULL, 0) !=
            ESP_OK ||
        uart_param_config(UART_PORT, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "USB serial port did not start");
        return;
    }
    /* Console writes go through the driver too, so they queue whole and never
     * land inside a frame; then every log line becomes text + 0x00. The first
     * 0x00 closes whatever the boot messages left unterminated. */
    uart_vfs_dev_use_driver(UART_PORT);
    usb_write("\0", 1);
    esp_log_set_vprintf(log_vprintf);

    start_radio();
    int64_t next_stats = esp_timer_get_time() + STATS_US;
    for (;;) {
        int64_t  now  = esp_timer_get_time();
        uint32_t wait = next_stats > now ? (uint32_t)((next_stats - now) / 1000) : 0;
        static lbr_lora_rx_packet_t pkt;
        switch (lbr_link_lora_receive(&pkt, wait)) {
            case LBR_LORA_RX_OK:
                forward(&pkt);
                s_received++;
                account(&pkt);
                s_last      = pkt;
                s_have_last = true;
                break;
            case LBR_LORA_RX_CRC_ERROR:
                s_crc_err++;
                s_last      = pkt;
                s_have_last = true;
                break;
            case LBR_LORA_RX_HEADER_ERROR:
                s_hdr_err++;
                break;
            case LBR_LORA_RX_FAULT:
                s_faults++;
                ESP_LOGW(TAG, "radio fault; restarting the receiver");
                start_radio();
                break;
            case LBR_LORA_RX_NONE:
                break;
        }
        if (esp_timer_get_time() >= next_stats) {
            print_stats();
            next_stats += STATS_US;
            if (next_stats < esp_timer_get_time()) {
                next_stats = esp_timer_get_time() + STATS_US;
            }
        }
    }
}
