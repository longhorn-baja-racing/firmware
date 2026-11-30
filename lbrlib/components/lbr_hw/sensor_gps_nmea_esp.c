#include <stdlib.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lbr/nmea.h"
#include "lbr/part_ublox.h"

/*
 * UART side of the NMEA GPS driver (see lbr/nmea.h). read() drains whatever
 * the UART driver has buffered without waiting, so it never blocks the
 * acquisition task; the driver's RX buffer holds about 350 ms at 115200 baud.
 *
 * With cfg.ublox_config (and a TX pin) it also sets up a u-blox M10 receiver
 * at boot, one step per read() (lbr/part_ublox.h): the UBX-CFG-VALSET frame
 * at 9600 baud, then at the target baud, then it listens at the target
 * baud, falling back to 9600 for a receiver that ignores UBX. Sending a
 * frame never blocks: it fits the UART FIFO (128 bytes) and goes out only
 * once the previous one has.
 */

static const char *TAG = "lbr_gps";

#define RX_BUF   4096
#define READ_BUF 256

/* 10 Hz needs at least 38400 baud for GGA + RMC + GSA (docs/hardware.md);
 * below that the receiver is left at 1 Hz rather than overflow its UART. */
#define FAST_MEAS_MS   100
#define SLOW_MEAS_MS   1000
#define FAST_MIN_BAUD  38400u
#define UBX_FIFO_BYTES 128u

typedef struct {
    lbr_gps_uart_cfg_t cfg;
    lbr_nmea_t         nmea;
    bool               installed;
    bool               ublox; /* run the u-blox setup */
    lbr_ubx_setup_t    setup;
    lbr_ubx_ack_t      ack;
    lbr_ubx_phase_t    logged_phase;
    uint32_t           logged_acks, logged_naks;
    size_t             frame_len;
    uint8_t            frame[LBR_UBX_CONFIG_MAX];
} gps_ctx_t;

static_assert(LBR_UBX_CONFIG_MAX <= UBX_FIFO_BYTES, "the setup frame must fit the UART FIFO");

static int gps_init(lbr_sensor_t *self)
{
    gps_ctx_t *ctx = self->ctx;
    if (ctx == NULL || ctx->cfg.rx_gpio < 0) {
        return -1;
    }
    if (ctx->installed) {
        return 0;
    }
    ctx->ublox = ctx->cfg.ublox_config && ctx->cfg.tx_gpio >= 0;
    if (ctx->ublox) {
        uint16_t meas_ms = ctx->cfg.baud >= FAST_MIN_BAUD ? FAST_MEAS_MS : SLOW_MEAS_MS;
        if (meas_ms != FAST_MEAS_MS) {
            ESP_LOGW(TAG, "%lu baud is too slow for 10 Hz: GPS stays at 1 Hz",
                     (unsigned long)ctx->cfg.baud);
        }
        /* RAM (now) and BBR (kept while V_BCKP holds), [M10] 3.10.5.1. */
        ctx->frame_len    = lbr_ublox_nmea_config(ctx->frame, sizeof ctx->frame, ctx->cfg.baud,
                                                  meas_ms, LBR_UBX_LAYER_RAM | LBR_UBX_LAYER_BBR);
        ctx->logged_phase = LBR_UBX_SEND;
        lbr_ubx_setup_init(&ctx->setup, ctx->cfg.baud, (uint64_t)esp_timer_get_time());
        ctx->ack = (lbr_ubx_ack_t){0};
    }
    uart_config_t ucfg = {
        .baud_rate  = (int)ctx->cfg.baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_port_t port = (uart_port_t)ctx->cfg.uart_num;
    if (uart_driver_install(port, RX_BUF, 0, 0, NULL, 0) != ESP_OK) {
        return -1;
    }
    if (uart_param_config(port, &ucfg) != ESP_OK ||
        uart_set_pin(port, ctx->cfg.tx_gpio < 0 ? UART_PIN_NO_CHANGE : ctx->cfg.tx_gpio,
                     ctx->cfg.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(port);
        return -1;
    }
    lbr_nmea_init(&ctx->nmea);
    ctx->installed = true;
    return 0;
}

/* One step of the u-blox setup (after the bytes received so far are in). */
static void ublox_step(gps_ctx_t *ctx, uint64_t now)
{
    uart_port_t      port = (uart_port_t)ctx->cfg.uart_num;
    bool             idle = uart_wait_tx_done(port, 0) == ESP_OK;
    lbr_ubx_action_t a    = lbr_ubx_setup_step(&ctx->setup, now, ctx->nmea.sentences, idle);
    if (a.set_baud != 0) {
        uart_set_baudrate(port, a.set_baud);
        uart_flush_input(port); /* bytes taken at the old rate are noise */
    }
    if (a.send && ctx->frame_len > 0) {
        uart_write_bytes(port, ctx->frame, ctx->frame_len);
    }
    if (ctx->setup.phase != ctx->logged_phase) {
        ctx->logged_phase = ctx->setup.phase;
        if (ctx->setup.phase == LBR_UBX_RUNNING) {
            ESP_LOGI(TAG, "NMEA at %lu baud (%s)", (unsigned long)ctx->setup.baud,
                     ctx->setup.ublox ? "u-blox set up" : "receiver ignores UBX");
        } else if (ctx->setup.phase == LBR_UBX_SEND && ctx->setup.attempts > 1) {
            ESP_LOGW(TAG, "no NMEA: sending the u-blox setup again (%lu)",
                     (unsigned long)ctx->setup.attempts);
        }
    }
    if (ctx->ack.naks != ctx->logged_naks) {
        ctx->logged_naks = ctx->ack.naks;
        ESP_LOGW(TAG, "receiver rejected the u-blox setup (UBX-ACK-NAK)");
    }
    if (ctx->ack.acks != ctx->logged_acks) {
        ctx->logged_acks = ctx->ack.acks;
        ESP_LOGI(TAG, "receiver took the u-blox setup (UBX-ACK-ACK)");
    }
}

static int gps_read(lbr_sensor_t *self, uint64_t t_us, lbr_reading_t *out)
{
    (void)t_us; /* staleness uses the local clock; samples are stamped by the runtime */
    gps_ctx_t *ctx = self->ctx;
    uint8_t    buf[READ_BUF];
    uint64_t   now = (uint64_t)esp_timer_get_time();
    for (int guard = 0; guard < RX_BUF / READ_BUF; guard++) {
        int n = uart_read_bytes((uart_port_t)ctx->cfg.uart_num, buf, sizeof buf, 0);
        if (n <= 0) {
            break;
        }
        lbr_nmea_feed(&ctx->nmea, buf, (size_t)n, now);
        if (ctx->ublox) {
            lbr_ubx_ack_feed(&ctx->ack, buf, (size_t)n);
        }
    }
    if (ctx->ublox) {
        ublox_step(ctx, now);
    }
    lbr_nmea_fill(&ctx->nmea, now, self->signals, self->n_signals, out);
    return 0;
}

void lbr_sensor_gps_nmea(lbr_sensor_t *out, const char *name, const lbr_signal_id_t *signals,
                         size_t n_signals, const lbr_gps_uart_cfg_t *cfg)
{
    gps_ctx_t *ctx = calloc(1, sizeof *ctx);
    if (ctx != NULL) {
        ctx->cfg = *cfg;
    } else {
        ESP_LOGE(TAG, "%s: out of memory", name);
    }
    *out = (lbr_sensor_t){
        .name          = name,
        .signals       = signals,
        .n_signals     = n_signals,
        .init          = gps_init,
        .read          = gps_read,
        .is_calibrated = NULL,
        .simulated     = false,
        .params        = NULL,
        .ctx           = ctx,
    };
}
