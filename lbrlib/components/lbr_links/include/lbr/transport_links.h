#pragma once

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/packet.h"
#include "lbr/transport.h"

/*
 * Concrete gateway links (ESP only). Each returns a ready lbr_transport_t,
 * or NULL if it cannot run (pins TBD, no password, out of memory); the
 * caller reports that as a degraded link, never a crash.
 */

/* Text callbacks shared by the links that answer questions. */
typedef struct {
    /* Status text (lbr_status_format). Returns length. */
    size_t (*status)(char *buf, size_t cap);
    /* Current runtime config text. Returns length. */
    size_t (*config_get)(char *buf, size_t cap);
    /* Validate + store a new runtime config (applies next session). 0 = ok;
     * otherwise a reason is written to err. */
    int (*config_put)(const char *text, size_t len, char *err, size_t err_len);
    /* Called before an OTA reboot: close the session log cleanly. */
    void (*before_reboot)(void);
    /* One firmware-update command (the text after "UPD "): runs it on the
     * bus and writes a one-line reply (lbr_upd_relay_line). Returns length. */
    size_t (*update)(const char *line, char *reply, size_t cap);
    /* One car logic command (the text after "LOGIC ", e.g. "RESET fuel"):
     * lbr_gw_core_logic_command. Writes a one-line reply; returns length. */
    size_t (*logic)(const char *line, char *reply, size_t cap);
    /* A live stream client connected (WiFi): send it a SESSION record now. */
    void (*stream_connected)(void);
} lbr_link_hooks_t;

/* USB serial on UART0. Host commands (one per line):
 *   STAT                  status text
 *   LIST                  FILE_INFO records for every session file
 *   DUMP <name> [offset]  FILE_CHUNK records, then FILE_END
 *   UPD <node> <op> ...   firmware update step over CAN (lbr/update.h);
 *                         live telemetry pauses for 5 s after each one
 *   LOGIC RESET <task>    reset a car logic task (RESET fuel at a refuel)
 * Everything the gateway sends is a COBS-framed packet; ESP log output is
 * carried as TEXT records (see lbr_usb_log_vprintf). */
lbr_transport_t *lbr_link_usb_start(const lbr_link_hooks_t *hooks);
/* Install as esp_log vprintf to route log lines through the USB link. */
int lbr_usb_log_vprintf(const char *fmt, va_list ap);

/* LoRa on an SX1262 or an SX127x (CONFIG_LBR_LORA_RADIO). Packets go out one
 * at a time; while the radio is busy or the duty budget is spent,
 * lbr_link_lora_ready() is false. */
lbr_transport_t *lbr_link_lora_start(uint32_t duty_permille);
bool             lbr_link_lora_ready(void);

/* LoRa receive (the pit receiver; SX126x only). Same radio settings as the
 * transmitting side: frequency, SF, BW, CR, sync word, explicit header, CRC
 * on. The caller's task owns the radio: never mix with lbr_link_lora_start
 * in one program. */
typedef enum {
    LBR_LORA_RX_NONE = 0,     /* nothing before the timeout */
    LBR_LORA_RX_OK,           /* a packet whose payload CRC checked out */
    LBR_LORA_RX_CRC_ERROR,    /* payload CRC failed: the bytes are not returned */
    LBR_LORA_RX_HEADER_ERROR, /* LoRa header CRC failed: the packet was lost */
    LBR_LORA_RX_FAULT,        /* SPI or radio fault: call lbr_link_lora_rx_start again */
} lbr_lora_rx_status_t;

typedef struct {
    uint8_t len;
    uint8_t data[LBR_PKT_LORA_MAX];
    /* Link quality of the packet (OK and CRC_ERROR), from the radio. */
    int16_t rssi_x2;        /* average RSSI over the packet, half dBm */
    int16_t snr_x4;         /* SNR, quarter dB */
    int16_t signal_rssi_x2; /* RSSI of the despread LoRa signal, half dBm */
} lbr_lora_rx_packet_t;

/* Bring the radio up and start continuous receive. False if it cannot (pins
 * unset, no radio answering, SX127x configured). Safe to call again after a
 * fault: it resets and reconfigures the radio. */
bool lbr_link_lora_rx_start(void);
/* Wait up to timeout_ms for the next receive event. */
lbr_lora_rx_status_t lbr_link_lora_receive(lbr_lora_rx_packet_t *out, uint32_t timeout_ms);

/* WiFi soft AP: TCP live stream plus HTTP (status, logs, OTA, config). */
lbr_transport_t *lbr_link_wifi_start(const lbr_link_hooks_t *hooks);

/* BLE GATT server exposing read-only status and version. */
lbr_transport_t *lbr_link_ble_start(const lbr_link_hooks_t *hooks);
