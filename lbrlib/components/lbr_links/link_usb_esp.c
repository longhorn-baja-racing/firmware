#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/bytes.h"
#include "lbr/cobs.h"
#include "lbr/crc32.h"
#include "lbr/log_sd.h"
#include "lbr/nodes.h"
#include "lbr/packet.h"
#include "lbr/protocol.h"
#include "lbr/timebase.h"
#include "lbr/transport_links.h"
#include "sdkconfig.h"

#if CONFIG_LBR_USB_LINK_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#else
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#endif

/*
 * USB serial link: the chip's built-in USB-Serial-JTAG (the 2027 boards'
 * USB-C on the C5's own USB pins), or UART0 through a USB-UART bridge (the
 * central_s3 bench board), CONFIG_LBR_USB_LINK_*. Every frame the Central
 * writes is 0x00 + COBS frame + 0x00, including log text, so a host reader
 * never has to separate binary from text. Telemetry waits at most a few ms
 * (TX_TRY_TICKS): a frame that does not fit in the TX buffer by then is
 * dropped and counted, and a frame is queued whole or not at all. Log dumps
 * are bulk transfers and wait for buffer space instead (giving up after
 * BULK_WAIT_US if nobody reads).
 *
 * Frames are queued whole on both ports:
 *   UART0: uart_get_tx_buffer_free_size() says whether the frame fits
 *     before it is written;
 *   USB-Serial-JTAG: the ESP-IDF v6.1 driver has no free-space query, but
 *     usb_serial_jtag_write_bytes() hands the frame to one xRingbufferSend()
 *     on a byte ring buffer, which stores every byte or none (it waits up to
 *     the timeout for room, then fails without writing). It first takes the
 *     driver's tx_mux, which every writer holds for its whole call (the
 *     console's one-byte writes too), so a timeout of 0 would fail, and drop
 *     a frame, whenever a console byte is going in at that instant: hence a
 *     short bounded wait.
 * Console writes (printf, stdio, the ROM and panic output) can still arrive
 * between two frames: through the driver they go one byte at a time
 * (usb_serial_jtag_vfs.c, usbjtag_tx_char_via_driver), so a line of text has
 * no 0x00 after it and would otherwise run into the next frame and spoil it.
 * The 0x00 sent before every frame ends any such text first: the host sees
 * the text as one bad (or text) frame and the next frame intact. An empty
 * frame between two delimiters is skipped by both readers (lbr_decode.py
 * iter_frames / serial, the dashboard's StreamDecoder), never counted as an
 * error. The console (ESP_CONSOLE_*) must be the link's port: the Central's
 * sdkconfig.defaults picks USB-Serial-JTAG, the central_s3 overlay UART0.
 */

#define RX_BUF        1024
#define CMD_LINE_MAX  768 /* a firmware-update DATA line (lbr/update.h) */
#define UPD_REPLY_MAX 256
#define UPD_QUIET_US  5000000 /* telemetry pause after each UPD command */
#define RX_TASK_STACK 6144    /* the command task also runs the update relay */
#define DUMP_READ     4096
#define DUMP_REC_DATA 200
#define LOG_LINE_MAX  200
#define BULK_WAIT_US  2000000 /* a dump stalled this long: the host has gone */
/* Telemetry's wait for the port (tx_mux, then buffer room), each: long
 * enough for a console byte in progress, short enough for the stream task. */
#define TX_TRY_TICKS (pdMS_TO_TICKS(2) > 0 ? pdMS_TO_TICKS(2) : 1)

#if CONFIG_LBR_USB_LINK_USB_SERIAL_JTAG
#define PORT_NAME "USB-Serial-JTAG"
#if !CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#define PORT_CONSOLE_ELSEWHERE 1
#endif

static bool port_install(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = CONFIG_LBR_USB_TX_BUFFER_KB * 1024,
        .rx_buffer_size = RX_BUF,
    };
    return usb_serial_jtag_driver_install(&cfg) == ESP_OK;
}

/* Queue all n bytes, or none, within TX_TRY_TICKS (see above). */
static bool port_try_write(const uint8_t *p, size_t n)
{
    return usb_serial_jtag_write_bytes(p, n, TX_TRY_TICKS) == (int)n;
}

static bool port_read_byte(uint8_t *c)
{
    return usb_serial_jtag_read_bytes(c, 1, portMAX_DELAY) == 1;
}

static void port_take_console(void)
{
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED
    usb_serial_jtag_vfs_use_driver();
#endif
}
#else
#define PORT_NAME "UART0"
#define UART_PORT UART_NUM_0
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_NONE
#define PORT_CONSOLE_ELSEWHERE 1
#endif

static bool port_install(void)
{
    uart_config_t cfg = {
        .baud_rate  = CONFIG_LBR_USB_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    return uart_driver_install(UART_PORT, RX_BUF, CONFIG_LBR_USB_TX_BUFFER_KB * 1024, 0, NULL, 0) ==
               ESP_OK &&
           uart_param_config(UART_PORT, &cfg) == ESP_OK;
}

/* Queue all n bytes, or none; never waits: the TX buffer has room for them. */
static bool port_try_write(const uint8_t *p, size_t n)
{
    size_t free_bytes = 0;
    uart_get_tx_buffer_free_size(UART_PORT, &free_bytes);
    return free_bytes >= n && uart_write_bytes(UART_PORT, p, n) == (int)n;
}

static bool port_read_byte(uint8_t *c)
{
    return uart_read_bytes(UART_PORT, c, 1, portMAX_DELAY) == 1;
}

static void port_take_console(void)
{
    uart_vfs_dev_use_driver(UART_PORT);
}
#endif

static lbr_link_hooks_t  s_hooks;
static lbr_transport_t   s_link;
static SemaphoreHandle_t s_tx_lock;
static uint8_t           s_enc[1 + LBR_COBS_MAX_ENCODED(LBR_PKT_MAX_SIZE) + 1];
static uint8_t           s_pkt_copy[LBR_PKT_MAX_SIZE];
static uint32_t          s_seq;
static atomic_bool       s_ready;
static _Atomic uint64_t  s_quiet_until; /* while updating: replies only */
static atomic_uint       s_sent, s_dropped, s_bytes, s_errors;

/* Encode and queue one packet. `wait` lets bulk dumps wait for space. */
static int usb_write(const uint8_t *pkt, size_t len, bool wait)
{
    if (!atomic_load(&s_ready) || len > LBR_PKT_MAX_SIZE ||
        (!wait && lbr_time_now_us() < atomic_load(&s_quiet_until))) {
        /* During a firmware update the line carries the update dialogue
         * only: live telemetry and log text are dropped (and counted) so
         * replies are never stuck behind them. The SD log is unaffected. */
        atomic_fetch_add(&s_dropped, 1);
        return -1;
    }
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    memcpy(s_pkt_copy, pkt, len);
    lbr_pkt_restamp(s_pkt_copy, len, LBR_LINK_USB, s_seq);
    /* 0x00 first: it ends any console text written since the last frame. */
    s_enc[0]   = 0x00;
    size_t n   = 1 + lbr_cobs_encode(s_pkt_copy, len, s_enc + 1, sizeof s_enc - 2);
    s_enc[n++] = 0x00;

    bool    ok      = port_try_write(s_enc, n);
    int64_t give_up = esp_timer_get_time() + BULK_WAIT_US;
    while (wait && !ok && esp_timer_get_time() < give_up) {
        xSemaphoreGive(s_tx_lock);
        vTaskDelay(1);
        xSemaphoreTake(s_tx_lock, portMAX_DELAY);
        ok = port_try_write(s_enc, n);
    }
    int rc = -1;
    if (ok) {
        s_seq++;
        atomic_fetch_add(&s_sent, 1);
        atomic_fetch_add(&s_bytes, (unsigned)n);
        rc = 0;
    } else {
        atomic_fetch_add(&s_dropped, 1);
    }
    xSemaphoreGive(s_tx_lock);
    return rc;
}

static int usb_send(lbr_transport_t *self, const uint8_t *pkt, size_t len)
{
    (void)self;
    return usb_write(pkt, len, false);
}

static void usb_stats(lbr_transport_t *self, lbr_transport_stats_t *out)
{
    (void)self;
    out->packets_sent    = atomic_load(&s_sent);
    out->packets_dropped = atomic_load(&s_dropped);
    out->bytes_sent      = atomic_load(&s_bytes);
    out->errors          = atomic_load(&s_errors);
    out->connected       = atomic_load(&s_ready);
}

/* Send one record in its own packet (command replies, log text). */
static int send_record(uint8_t type, const uint8_t *payload, size_t len, bool wait)
{
    uint8_t           pkt[LBR_PKT_HEADER_SIZE + LBR_PKT_REC_HDR + 255 + LBR_PKT_CRC_SIZE];
    lbr_pkt_builder_t b;
    lbr_pkt_begin(&b, pkt, sizeof pkt, LBR_LINK_USB, LBR_NODE_CENTRAL, 0, lbr_time_now_us());
    if (!lbr_pkt_add(&b, type, payload, len)) {
        return -1;
    }
    return usb_write(pkt, lbr_pkt_finish(&b), wait);
}

int lbr_usb_log_vprintf(const char *fmt, va_list ap)
{
    char line[LOG_LINE_MAX];
    int  n = vsnprintf(line, sizeof line, fmt, ap);
    if (n <= 0) {
        return n;
    }
    if (s_tx_lock != NULL && xSemaphoreGetMutexHolder(s_tx_lock) == xTaskGetCurrentTaskHandle()) {
        /* Logged from inside our own write path: re-entering would deadlock. */
        atomic_fetch_add(&s_dropped, 1);
        return n;
    }
    size_t len = (size_t)n < sizeof line ? (size_t)n : sizeof line - 1;
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        len--;
    }
    send_record(LBR_REC_TEXT, (const uint8_t *)line, len, false);
    return n;
}

/* ------------------------------------------------------------------------ */
/* Commands                                                                  */

static void reply_text(const char *text)
{
    size_t len = strlen(text);
    for (size_t off = 0; off < len; off += 255) {
        size_t n = len - off > 255 ? 255 : len - off;
        send_record(LBR_REC_TEXT, (const uint8_t *)text + off, n, true);
    }
}

static void on_list(const char *name, uint32_t size, void *ctx)
{
    (void)ctx;
    uint8_t rec[4 + LBR_SD_NAME_MAX];
    size_t  nlen = strlen(name);
    lbr_put_u32(rec, size);
    memcpy(rec + 4, name, nlen);
    send_record(LBR_REC_FILE_INFO, rec, 4 + nlen, true);
}

static void do_dump(const char *name, uint32_t offset)
{
    static uint8_t buf[DUMP_READ];
    uint8_t        pkt[LBR_PKT_MAX_SIZE];
    uint32_t       crc = 0;

    if (!lbr_sd_valid_name(name) || lbr_sd_file_size(name) < 0) {
        reply_text("ERR no such file");
        return;
    }
    for (;;) {
        int n = lbr_sd_read(name, offset, buf, sizeof buf);
        if (n < 0) {
            /* No FILE_END: a cut download must never look complete. */
            char msg[64];
            snprintf(msg, sizeof msg, "ERR read failed at offset %lu", (unsigned long)offset);
            reply_text(msg);
            return;
        }
        if (n == 0) {
            break;
        }
        lbr_pkt_builder_t b;
        bool              sent = true;
        lbr_pkt_begin(&b, pkt, sizeof pkt, LBR_LINK_USB, LBR_NODE_CENTRAL, 0, lbr_time_now_us());
        for (int pos = 0; pos < n; pos += DUMP_REC_DATA) {
            uint8_t rec[4 + DUMP_REC_DATA];
            size_t  len = (size_t)(n - pos) > DUMP_REC_DATA ? DUMP_REC_DATA : (size_t)(n - pos);
            lbr_put_u32(rec, offset + (uint32_t)pos);
            memcpy(rec + 4, buf + pos, len);
            if (!lbr_pkt_add(&b, LBR_REC_FILE_CHUNK, rec, 4 + len)) {
                sent = sent && usb_write(pkt, lbr_pkt_finish(&b), true) == 0;
                lbr_pkt_begin(&b, pkt, sizeof pkt, LBR_LINK_USB, LBR_NODE_CENTRAL, 0,
                              lbr_time_now_us());
                lbr_pkt_add(&b, LBR_REC_FILE_CHUNK, rec, 4 + len);
            }
        }
        sent = sent && usb_write(pkt, lbr_pkt_finish(&b), true) == 0;
        if (!sent) {
            /* Nobody is reading (a USB host that went away): stop, with no
             * FILE_END, so a cut download never looks complete. */
            return;
        }
        crc = lbr_crc32_update(crc, buf, (size_t)n);
        offset += (uint32_t)n;
    }
    /* FILE_END: the end offset (the file size when the dump started at 0), and
     * the CRC-32 of the bytes sent. */
    uint8_t end[8 + LBR_SD_NAME_MAX];
    size_t  nlen = strlen(name);
    lbr_put_u32(end, offset);
    lbr_put_u32(end + 4, crc);
    memcpy(end + 8, name, nlen);
    send_record(LBR_REC_FILE_END, end, 8 + nlen, true);
}

static void handle_line(char *line)
{
    char *arg = strchr(line, ' ');
    if (arg != NULL) {
        *arg++ = '\0';
    }
    if (strcmp(line, "STAT") == 0) {
        static char text[1024];
        if (s_hooks.status != NULL) {
            s_hooks.status(text, sizeof text);
            reply_text(text);
        }
    } else if (strcmp(line, "LIST") == 0) {
        if (lbr_sd_list(on_list, NULL) < 0) {
            reply_text("ERR no card");
        }
    } else if (strcmp(line, "UPD") == 0 && arg != NULL && s_hooks.update != NULL) {
        static char reply[UPD_REPLY_MAX];
        atomic_store(&s_quiet_until, lbr_time_now_us() + UPD_QUIET_US);
        s_hooks.update(arg, reply, sizeof reply);
        atomic_store(&s_quiet_until, lbr_time_now_us() + UPD_QUIET_US);
        reply_text(reply);
    } else if (strcmp(line, "LOGIC") == 0 && arg != NULL && s_hooks.logic != NULL) {
        static char reply[96];
        s_hooks.logic(arg, reply, sizeof reply);
        reply_text(reply);
    } else if (strcmp(line, "DUMP") == 0 && arg != NULL) {
        char    *off  = strchr(arg, ' ');
        uint32_t from = 0;
        if (off != NULL) {
            *off++ = '\0';
            from   = (uint32_t)strtoul(off, NULL, 10);
        }
        do_dump(arg, from);
    } else {
        reply_text("ERR unknown command (STAT, LIST, DUMP <name> [offset], UPD ..., LOGIC RESET "
                   "<task>)");
    }
}

static void rx_task(void *arg)
{
    (void)arg;
    static char line[CMD_LINE_MAX];
    size_t      len = 0;
    for (;;) {
        uint8_t c;
        if (!port_read_byte(&c)) {
            continue;
        }
        if (c == '\n' || c == '\r') {
            if (len > 0) {
                line[len] = '\0';
                handle_line(line);
                len = 0;
            }
        } else if (len + 1 < sizeof line && c >= 0x20 && c < 0x7F) {
            line[len++] = (char)c;
        } else {
            len = 0; /* overlong or binary: discard the line */
            atomic_fetch_add(&s_errors, 1);
        }
    }
}

lbr_transport_t *lbr_link_usb_start(const lbr_link_hooks_t *hooks)
{
    s_hooks   = *hooks;
    s_tx_lock = xSemaphoreCreateMutex();
    if (s_tx_lock == NULL || !port_install() ||
        xTaskCreate(rx_task, "lbr_usb_rx", RX_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        return NULL;
    }
    /* Route console writes (printf, stdio) through the driver too, so they
     * queue whole and cannot land in the middle of a COBS frame. */
    port_take_console();
    atomic_store(&s_ready, true);
#ifdef PORT_CONSOLE_ELSEWHERE
    /* On the link itself: the console is the port this warning cannot reach. */
    static const char warn[] = "WARN the console (ESP_CONSOLE_*) is not on " PORT_NAME
                               ": boot and panic messages go elsewhere";
    send_record(LBR_REC_TEXT, (const uint8_t *)warn, sizeof warn - 1, false);
    ESP_LOGW("lbr_usb", "%s", warn);
#endif
    s_link = (lbr_transport_t){
        .name      = "usb",
        .kind      = LBR_LINK_USB,
        .send      = usb_send,
        .get_stats = usb_stats,
    };
    return &s_link;
}
