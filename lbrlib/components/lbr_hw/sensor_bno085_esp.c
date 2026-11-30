#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "lbr/board.h"
#include "lbr/bus_esp.h"
#include "lbr/part_bno085_esp.h"

/*
 * I2C side of the BNO085 driver (lbr/part_bno085_esp.h). Everything that can
 * be checked without the part (SHTP headers, SH-2 reports, timestamps,
 * staleness) is in lbr_core/sensors/bno085.c.
 *
 * Bring-up: start() resets the hub (NRST pulse, or the SHTP reset command,
 * [DS] Figure 1-27) and returns at once; read() then drains the
 * advertisement and the "reset complete" ([DS] 5.2.1) and sends one Set
 * Feature Command per report ([SH2] 6.5.4). The hub needs about 90 ms after
 * a reset ([DS] 6.5.3, t1); with no "reset complete" within RESET_TIMEOUT_US
 * read() returns <0, so the runtime reports SENSOR_FAULT and calls start()
 * again 2 s later. A hub that resets on its own is configured again.
 *
 * Reads ([DS] 1.3.1): a 4-byte read of the header, then a read of the whole
 * transfer (the hub repeats the header). A transfer longer than our buffer
 * is read in chunks and discarded (counted): the hub sends the rest of a cut
 * read behind a continuation header. Both reads are checked against the
 * SHTP sequence (lbr_bno085_on_header).
 *
 * H_INTN is required: a transfer is read only while it is low, so no read
 * waits in the clock stretching an idle hub does ([DS] 1.2.2.2: up to the
 * next report, about 10 ms), which would hold the Central's 100 Hz sampling
 * task. Each call also stops after READ_BUDGET_US.
 */

static const char *TAG = "lbr_bno085";

#define I2C_HZ           400000u /* [DS] 1.2.2.1: 100 kbit/s and 400 kbit/s (Fm) */
#define SCL_WAIT_US      20000u  /* > one report period: stretching until the next report */
#define XFER_TIMEOUT_MS  30
#define REPORT_US        10000u /* 100 Hz, the chassis frames' rate */
#define STALE_US         (3u * REPORT_US)
#define RESET_TIMEOUT_US 1000000u /* t1 is 90 ms ([DS] 6.5.3) */
#define REFEATURE_US     1000000u /* a report silent this long is enabled again */
#define XFERS_PER_READ   4        /* per read(), about 1.2 ms each at 400 kHz */
#define READ_BUDGET_US   4000u    /* and no new transfer after this long in one read() */
#define CHUNKS_PER_XFER  8        /* of an oversized transfer, per read() */
#define ERRORS_TO_FAIL   50       /* failed transfers in a row (0.5 s) = the part stopped */

enum { PHASE_RESET, PHASE_RUN };

static bool shtp_write(lbr_bno085_esp_t *st, uint8_t channel, const uint8_t *cargo, size_t n)
{
    uint8_t pkt[LBR_SHTP_HEADER_SIZE + LBR_SH2_SET_FEATURE_SIZE];
    size_t  len = lbr_shtp_build(pkt, sizeof pkt, channel, st->tx_seq[channel], cargo, n);
    if (len == 0 || i2c_master_transmit(st->dev, pkt, len, XFER_TIMEOUT_MS) != ESP_OK) {
        return false;
    }
    st->tx_seq[channel]++; /* [DS] 1.3.1: one per cargo, per channel and direction */
    return true;
}

/* Enable each report at 100 Hz: all of them (`force`, after a reset), or
 * those silent for REFEATURE_US (a command the hub missed). */
static void send_features(lbr_bno085_esp_t *st, uint64_t now, bool force)
{
    const uint8_t ids[LBR_BNO085_GROUPS] = {LBR_SH2_ACCELEROMETER, LBR_SH2_GYRO_CALIBRATED,
                                            lbr_bno085_rv_report(&st->hub)};
    for (size_t g = 0; g < LBR_BNO085_GROUPS; g++) {
        if (!force && (lbr_bno085_fresh(&st->hub, g, now, REFEATURE_US) ||
                       now - st->feature_us[g] < REFEATURE_US)) {
            continue;
        }
        uint8_t cmd[LBR_SH2_SET_FEATURE_SIZE];
        lbr_sh2_set_feature(cmd, ids[g], REPORT_US, 0);
        if (shtp_write(st, LBR_SHTP_CH_CONTROL, cmd, sizeof cmd)) {
            st->config_sent++;
        } else {
            st->bus_errors++;
        }
        st->feature_us[g] = now;
    }
}

/* Skip the cargo bytes of an oversized transfer, at most CHUNKS_PER_XFER reads. */
static int discard(lbr_bno085_esp_t *st)
{
    for (int k = 0; k < CHUNKS_PER_XFER && st->discard_left > 0; k++) {
        size_t n = st->discard_left + LBR_SHTP_HEADER_SIZE;
        if (n > sizeof st->buf) {
            n = sizeof st->buf;
        }
        if (i2c_master_receive(st->dev, st->buf, n, XFER_TIMEOUT_MS) != ESP_OK) {
            return -1;
        }
        lbr_bno085_skipped(&st->hub, st->buf, false);
        st->discard_left = (uint16_t)(st->discard_left - (n - LBR_SHTP_HEADER_SIZE));
    }
    return 1;
}

/* One transfer: 1 handled, 0 the hub had nothing, <0 a bus error. */
static int read_transfer(lbr_bno085_esp_t *st, uint64_t now)
{
    uint8_t           hdr[LBR_SHTP_HEADER_SIZE];
    lbr_shtp_header_t h;
    if (i2c_master_receive(st->dev, hdr, sizeof hdr, XFER_TIMEOUT_MS) != ESP_OK ||
        !lbr_shtp_parse_header(hdr, &h)) {
        return -1;
    }
    lbr_bno085_on_header(&st->hub, hdr); /* the header read uses a sequence number too */
    if (h.len == 0) {
        return 0;
    }
    if (h.len < LBR_SHTP_HEADER_SIZE) {
        st->hub.short_packets++;
        return 1;
    }
    if (st->discard_left > 0) {
        if (h.continuation) {
            /* The rest of a transfer cut in an earlier call; the hub's
             * updated length says how much is left ([DS] 1.3.1). */
            st->discard_left = (uint16_t)(h.len - LBR_SHTP_HEADER_SIZE);
            return discard(st);
        }
        st->discard_left = 0; /* the hub moved on */
    }
    if (h.len > sizeof st->buf) {
        lbr_bno085_skipped(&st->hub, hdr, true);
        st->discard_left = (uint16_t)(h.len - LBR_SHTP_HEADER_SIZE);
        return discard(st);
    }
    if (i2c_master_receive(st->dev, st->buf, h.len, XFER_TIMEOUT_MS) != ESP_OK) {
        return -1;
    }
    lbr_bno085_on_transfer(&st->hub, st->buf, h.len, now);
    return 1;
}

static int bno085_start(void *self)
{
    lbr_bno085_esp_t *st = self;
    if (st->sda_gpio < 0 || st->scl_gpio < 0) {
        return -1; /* pins TBD (Kconfig): refuse to drive anything */
    }
    if (st->int_gpio < 0) {
        if (!st->int_warned) {
            ESP_LOGE(TAG, "H_INTN pin not set (CONFIG_LBR_CENTRAL_IMU_INT_GPIO): required, so a "
                          "read never waits for an idle hub; not started");
            st->int_warned = true;
        }
        return -1;
    }
    if (!lbr_pin_ok("BNO085 H_INTN", st->int_gpio, 0) ||
        !lbr_pin_ok("BNO085 NRST", st->rst_gpio, LBR_PIN_OUTPUT | LBR_PIN_OPTIONAL)) {
        return -1; /* not usable on this chip (logged) */
    }
    if (st->dev == NULL) {
        i2c_master_bus_handle_t   bus = lbr_i2c_bus(st->i2c_port, st->sda_gpio, st->scl_gpio);
        const i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = st->addr,
            .scl_speed_hz    = I2C_HZ,
            .scl_wait_us     = SCL_WAIT_US,
        };
        if (bus == NULL || i2c_master_bus_add_device(bus, &cfg, &st->dev) != ESP_OK) {
            ESP_LOGE(TAG, "no I2C device at 0x%02x", st->addr);
            st->dev = NULL;
            return -1;
        }
    }
    if (!st->pins_ready) {
        const gpio_config_t in = {.pin_bit_mask = 1ull << st->int_gpio,
                                  .mode         = GPIO_MODE_INPUT,
                                  .pull_up_en   = GPIO_PULLUP_ENABLE};
        if (gpio_config(&in) != ESP_OK) {
            return -1;
        }
        if (st->rst_gpio >= 0) {
            const gpio_config_t out = {.pin_bit_mask = 1ull << st->rst_gpio,
                                       .mode         = GPIO_MODE_OUTPUT};
            if (gpio_config(&out) != ESP_OK || gpio_set_level(st->rst_gpio, 1) != ESP_OK) {
                return -1;
            }
        }
        st->pins_ready = true;
    }

    lbr_bno085_init(&st->hub, st->rv);
    memset(st->tx_seq, 0, sizeof st->tx_seq);
    memset(st->feature_us, 0, sizeof st->feature_us);
    st->discard_left  = 0;
    st->errors_in_row = 0;
    if (st->rst_gpio >= 0) {
        gpio_set_level(st->rst_gpio, 0); /* [DS] 6.5.3: tnrst at least 10 ns */
        esp_rom_delay_us(10);
        gpio_set_level(st->rst_gpio, 1);
    } else {
        /* A hub still starting from power-up does not answer yet; it sends
         * its "reset complete" when ready anyway, so a NACK here is fine. */
        const uint8_t reset = LBR_SHTP_EXEC_RESET;
        (void)shtp_write(st, LBR_SHTP_CH_EXECUTABLE, &reset, 1);
    }
    st->phase    = PHASE_RESET;
    st->phase_us = (uint64_t)esp_timer_get_time();
    return 0;
}

static int bno085_read(void *self, lbr_channels *ch)
{
    lbr_bno085_esp_t *st  = self;
    uint64_t          now = (uint64_t)esp_timer_get_time();
    for (int k = 0; k < XFERS_PER_READ; k++) {
        if (gpio_get_level(st->int_gpio) != 0) {
            break; /* H_INTN high: nothing to read ([DS] 6.5.4) */
        }
        if (k > 0 && (uint64_t)esp_timer_get_time() - now > READ_BUDGET_US) {
            break; /* the rest waits for the next period */
        }
        int rc = read_transfer(st, now);
        if (rc < 0) {
            if (st->phase == PHASE_RUN) { /* while resetting the hub may not answer */
                st->bus_errors++;
                st->errors_in_row++;
            }
            break;
        }
        st->errors_in_row = 0;
        if (st->hub.reset_complete) {
            st->hub.reset_complete = false;
            if (st->phase == PHASE_RUN) {
                ESP_LOGW(TAG, "hub reset itself (%lu resets)", (unsigned long)st->hub.resets);
            }
            st->phase = PHASE_RUN;
            send_features(st, now, true);
        }
        if (rc == 0) {
            break;
        }
    }

    if (st->phase == PHASE_RESET) {
        if (now - st->phase_us > RESET_TIMEOUT_US) {
            ESP_LOGW(TAG, "no reset complete from 0x%02x", st->addr);
            return -1;
        }
        lbr_ch_missing_all(ch, LBR_UNAVAIL_NO_DATA);
        return 0;
    }
    if (st->errors_in_row >= ERRORS_TO_FAIL) {
        return -1;
    }
    send_features(st, now, false);
    lbr_bno085_fill(&st->hub, now, STALE_US, ch);
    if (st->errors_in_row > 0) {
        /* The last transaction failed: say so on the channels it left stale. */
        for (size_t i = 0; i < ch->n; i++) {
            if (!ch->out[i].valid && ch->out[i].reason == LBR_UNAVAIL_NO_DATA) {
                ch->out[i].reason = LBR_UNAVAIL_BUS_ERROR;
            }
        }
    }
    return 0;
}

static bool bno085_calibrated(void *self)
{
    const lbr_bno085_esp_t *st = self;
    return lbr_bno085_calibrated(&st->hub);
}

const lbr_driver lbr_bno085 = {
    .part       = "bno085",
    .channels   = LBR_BNO085_CHANNELS,
    .start      = bno085_start,
    .read       = bno085_read,
    .calibrated = bno085_calibrated,
};
