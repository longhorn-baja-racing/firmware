#include <stdio.h>
#include <stdlib.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lbr/board.h"
#include "lbr/nmea.h"
#include "lbr/part_ublox.h"

/*
 * UART side of the NMEA GPS driver (see lbr/nmea.h). read() drains whatever
 * the UART driver has buffered without waiting, so it never blocks the
 * acquisition task; the driver's RX buffer holds about 350 ms at 115200 baud.
 *
 * With cfg.ublox_config (and a TX pin) it also sets up a u-blox M10 receiver
 * at boot, one step per read() (lbr/part_ublox.h): two UBX-CFG-VALSET frames
 * (signals: GPS + Galileo, BeiDou off, which 10 Hz needs; then baud, rate,
 * and NMEA messages) at 9600 baud, then at the target baud, each waiting for
 * its UBX-ACK; then it listens at the target baud, falling back to 9600 for
 * a receiver that ignores UBX. A UBX-ACK-NAK is logged as an error and
 * marks the slot uncalibrated in the heartbeat until a later setup is
 * acknowledged; a refused signal setup drops the rate to 2 Hz, which any
 * default constellation set supports. Sending a frame never blocks: it fits
 * the UART FIFO (128 bytes) and goes out only once the previous one has.
 */

static const char *TAG = "lbr_gps";

#define RX_BUF   4096
#define READ_BUF 256

/* 10 Hz needs at least 38400 baud for GGA + RMC + GSA (docs/hardware.md);
 * below that the receiver is left at 1 Hz rather than overflow its UART. */
#define LOW_BAUD_MEAS_MS 1000u
#define FAST_MIN_BAUD    38400u
#define UBX_FIFO_BYTES   128u

typedef struct {
    lbr_gps_uart_cfg_t cfg;
    lbr_nmea_t         nmea;
    bool               installed;
    bool               ublox; /* run the u-blox setup */
    lbr_ubx_setup_t    setup;
    lbr_ubx_ack_t      ack;
    lbr_ubx_phase_t    logged_phase;
    uint32_t           logged_acks[3], logged_naks[3];
    bool               nmea_refused; /* the receiver NAKed the last NMEA setup frame */
    size_t             signals_len, fast_len, slow_len;
    uint8_t            signals[LBR_UBX_CONFIG_MAX];
    uint8_t            fast[LBR_UBX_CONFIG_MAX]; /* NMEA setup at the full rate */
    uint8_t            slow[LBR_UBX_CONFIG_MAX]; /* ... if the signal setup was refused */
    char               params[96];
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
    if (!lbr_pin_ok("GPS RX", ctx->cfg.rx_gpio, 0) ||
        !lbr_pin_ok("GPS TX", ctx->cfg.tx_gpio, LBR_PIN_OUTPUT | LBR_PIN_OPTIONAL)) {
        return -1; /* not usable on this chip (logged) */
    }
    if (ctx->ublox) {
        uint16_t fast = ctx->cfg.baud >= FAST_MIN_BAUD ? LBR_UBX_FAST_MEAS_MS : LOW_BAUD_MEAS_MS;
        uint16_t slow = fast > LBR_UBX_SLOW_MEAS_MS ? fast : LBR_UBX_SLOW_MEAS_MS;
        if (fast != LBR_UBX_FAST_MEAS_MS) {
            ESP_LOGW(TAG, "%lu baud is too slow for 10 Hz: GPS stays at 1 Hz",
                     (unsigned long)ctx->cfg.baud);
        }
        /* RAM (now) and BBR (kept while V_BCKP holds), [M10] 3.10.5.1. */
        const uint8_t layers = LBR_UBX_LAYER_RAM | LBR_UBX_LAYER_BBR;
        ctx->signals_len     = lbr_ublox_signal_config(ctx->signals, sizeof ctx->signals, layers);
        ctx->fast_len =
            lbr_ublox_nmea_config(ctx->fast, sizeof ctx->fast, ctx->cfg.baud, fast, layers);
        ctx->slow_len =
            lbr_ublox_nmea_config(ctx->slow, sizeof ctx->slow, ctx->cfg.baud, slow, layers);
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
    lbr_ubx_action_t a = lbr_ubx_setup_step(&ctx->setup, now, ctx->nmea.sentences, &ctx->ack, idle);
    if (a.set_baud != 0) {
        uart_set_baudrate(port, a.set_baud);
        uart_flush_input(port); /* bytes taken at the old rate are noise */
    }
    if (a.send == LBR_UBX_FRAME_SIGNALS && ctx->signals_len > 0) {
        uart_write_bytes(port, ctx->signals, ctx->signals_len);
    } else if (a.send == LBR_UBX_FRAME_NMEA) {
        bool slow = ctx->setup.signals_rejected;
        if (slow ? ctx->slow_len > 0 : ctx->fast_len > 0) {
            uart_write_bytes(port, slow ? ctx->slow : ctx->fast,
                             slow ? ctx->slow_len : ctx->fast_len);
        }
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
    static const char *const k_frame[3] = {"", "signal setup (GPS + Galileo, BeiDou off)",
                                           "rate, baud, and NMEA setup"};
    for (size_t f = LBR_UBX_FRAME_SIGNALS; f <= LBR_UBX_FRAME_NMEA; f++) {
        if (ctx->setup.naks[f] != ctx->logged_naks[f]) {
            ctx->logged_naks[f] = ctx->setup.naks[f];
            ctx->nmea_refused   = f == LBR_UBX_FRAME_NMEA ? true : ctx->nmea_refused;
            ESP_LOGE(TAG, "receiver refused the %s (UBX-ACK-NAK)%s", k_frame[f],
                     f == LBR_UBX_FRAME_SIGNALS ? ": asking for 2 Hz instead of 10" : "");
        }
        if (ctx->setup.acks[f] != ctx->logged_acks[f]) {
            ctx->logged_acks[f] = ctx->setup.acks[f];
            ctx->nmea_refused   = f == LBR_UBX_FRAME_NMEA ? false : ctx->nmea_refused;
            ESP_LOGI(TAG, "receiver took the %s (UBX-ACK-ACK)", k_frame[f]);
        }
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

/* False while the receiver refuses the setup (UBX-ACK-NAK): the heartbeat
 * shows the slot uncalibrated, and the log has the error. */
static bool gps_calibrated(lbr_sensor_t *self)
{
    const gps_ctx_t *ctx = self->ctx;
    return ctx == NULL || !(ctx->setup.signals_rejected || ctx->nmea_refused);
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
    if (ctx != NULL) {
        ctx->ublox = cfg->ublox_config && cfg->tx_gpio >= 0;
        if (ctx->ublox) {
            snprintf(ctx->params, sizeof ctx->params,
                     "ublox-m10 setup baud=%lu rate_ms=%u signals=GPS,SBAS,QZSS,GAL (BDS,GLO off)",
                     (unsigned long)cfg->baud,
                     cfg->baud >= FAST_MIN_BAUD ? LBR_UBX_FAST_MEAS_MS : LOW_BAUD_MEAS_MS);
        } else {
            snprintf(ctx->params, sizeof ctx->params, "nmea baud=%lu (receiver not set up)",
                     (unsigned long)cfg->baud);
        }
    }
    *out = (lbr_sensor_t){
        .name          = name,
        .signals       = signals,
        .n_signals     = n_signals,
        .init          = gps_init,
        .read          = gps_read,
        .is_calibrated = gps_calibrated,
        .simulated     = false,
        .params        = ctx != NULL ? ctx->params : NULL,
        .ctx           = ctx,
    };
}
