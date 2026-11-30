#include "sdkconfig.h"

#if CONFIG_LBR_LORA_RADIO_SX126X

#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/part_sx126x.h"
#include "lora_radio_esp.h"

/*
 * Semtech SX1262 over its command interface (opcodes and encodings in
 * lbr/part_sx126x.h). References: "SX1261/2 Data Sheet" DS.SX1261-2.W.APP
 * Rev 2.2 (DS below).
 *
 * BUSY handshake (DS 8.3.1): BUSY high means the radio's processor is busy;
 * every command, read or write, waits for BUSY low first. BUSY rises at most
 * 600 ns after NSS rises at the end of a write command, so each wait starts
 * 1 us late. The wait happens with the SPI bus free: each command is one
 * polling transaction that takes the bus only while its bytes move, so the SD
 * card on the same host (ESP32-C5) is never held off by the radio's processing
 * time (calibration, TCXO start, PA ramp).
 */

static const char *TAG = "lbr_lora";

const char *const lora_radio_name    = "SX126x";
const uint32_t    lora_radio_poll_ms = CONFIG_LBR_LORA_DIO1_GPIO >= 0 ? 1 : 5;

static_assert(CONFIG_LBR_LORA_TX_DBM <= 22, "the SX1262 high-power PA tops out at +22 dBm");

/* Kconfig bools are undefined when off. */
#if CONFIG_LBR_LORA_DIO2_RF_SWITCH
#define DIO2_RF_SWITCH 1
#else
#define DIO2_RF_SWITCH 0
#endif
#if CONFIG_LBR_LORA_SX126X_DCDC
#define REGULATOR LBR_SX126X_REGULATOR_DCDC
#else
#define REGULATOR LBR_SX126X_REGULATOR_LDO
#endif

/* BUSY may stay high for: reset + calibration (DS 13.1.12: 3.5 ms), a TCXO
 * start (TCXO_START_US), the image calibration, and the move into TX or RX
 * (DS Table 8-2). Anything past this is a fault. */
#define BUSY_TIMEOUT_US 50000
/* TCXO start-up time given to SetDIO3AsTcxoCtrl (DS 13.3.6). 5 ms is what
 * Semtech's reference driver and Heltec's board support use; it only delays
 * the move from STDBY_RC to TX/RX by that much. */
#define TCXO_START_US 5000
/* The largest command: WriteBuffer opcode + offset + 255 bytes. Buffers are
 * word aligned so the SPI driver can DMA them in place. */
#define XFER_MAX 260

static spi_device_handle_t       s_spi;
static lbr_lora_modem_t          s_modem;
static WORD_ALIGNED_ATTR uint8_t s_tx[XFER_MAX];
static WORD_ALIGNED_ATTR uint8_t s_rx[XFER_MAX];

static bool wait_busy(void)
{
    esp_rom_delay_us(1); /* TSW <= 600 ns (DS 8.3.1) */
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(CONFIG_LBR_LORA_BUSY_GPIO) != 0) {
        int64_t waited = esp_timer_get_time() - start;
        if (waited > BUSY_TIMEOUT_US) {
            ESP_LOGE(TAG, "SX126x BUSY stuck high");
            return false;
        }
        /* Most commands clear BUSY within tens of us; longer waits sleep. */
        if (waited < 200) {
            esp_rom_delay_us(5);
        } else {
            vTaskDelay(1);
        }
    }
    return true;
}

/* One command of n bytes from s_tx; the answer lands in s_rx. */
static bool xfer(size_t n)
{
    if (!wait_busy()) {
        return false;
    }
    spi_transaction_t t = {.length = 8 * n, .tx_buffer = s_tx, .rx_buffer = s_rx};
    return spi_device_polling_transmit(s_spi, &t) == ESP_OK;
}

static bool cmd(uint8_t op, const uint8_t *params, size_t n)
{
    s_tx[0] = op;
    if (n > 0) {
        memcpy(s_tx + 1, params, n);
    }
    return xfer(1 + n);
}

static bool cmd1(uint8_t op, uint8_t param)
{
    return cmd(op, &param, 1);
}

/* A Get command: opcode, then the status byte, then n bytes of answer
 * (DS 13.3.3, 13.5.x, 13.6.1). */
static bool cmd_get(uint8_t op, uint8_t *out, size_t n)
{
    s_tx[0] = op;
    memset(s_tx + 1, 0, n + 1);
    if (!xfer(n + 2)) {
        return false;
    }
    memcpy(out, s_rx + 2, n);
    return true;
}

static bool reg_write(uint16_t addr, const uint8_t *data, size_t n)
{
    /* DS 13.2.1, Table 13-24: opcode, address MSB, LSB, data. */
    s_tx[0] = LBR_SX126X_OP_WRITE_REGISTER;
    s_tx[1] = (uint8_t)(addr >> 8);
    s_tx[2] = (uint8_t)addr;
    memcpy(s_tx + 3, data, n);
    return xfer(3 + n);
}

static bool reg_read(uint16_t addr, uint8_t *out, size_t n)
{
    /* DS 13.2.2, Table 13-25: opcode, address MSB, LSB, NOP, then data. */
    s_tx[0] = LBR_SX126X_OP_READ_REGISTER;
    s_tx[1] = (uint8_t)(addr >> 8);
    s_tx[2] = (uint8_t)addr;
    memset(s_tx + 3, 0, n + 1);
    if (!xfer(4 + n)) {
        return false;
    }
    memcpy(out, s_rx + 4, n);
    return true;
}

static bool reg_update(uint16_t addr, uint8_t (*fix)(uint8_t reg, uint32_t arg), uint32_t arg)
{
    uint8_t v;
    if (!reg_read(addr, &v, 1)) {
        return false;
    }
    v = fix(v, arg);
    return reg_write(addr, &v, 1);
}

static uint8_t fix_tx_modulation(uint8_t reg, uint32_t bw_hz)
{
    return lbr_sx126x_tx_modulation_fix(reg, bw_hz);
}

static uint8_t fix_tx_clamp(uint8_t reg, uint32_t unused)
{
    (void)unused;
    return lbr_sx126x_tx_clamp_fix(reg);
}

static uint8_t fix_iq_standard(uint8_t reg, uint32_t unused)
{
    (void)unused;
    return lbr_sx126x_iq_polarity_fix(reg, false);
}

static bool clear_irq(uint16_t mask)
{
    const uint8_t p[2] = {(uint8_t)(mask >> 8), (uint8_t)mask}; /* DS 13.3.4 */
    return cmd(LBR_SX126X_OP_CLEAR_IRQ_STATUS, p, 2);
}

static bool get_irq(uint16_t *irq)
{
    uint8_t b[2];
    if (!cmd_get(LBR_SX126X_OP_GET_IRQ_STATUS, b, 2)) { /* DS 13.3.3 */
        return false;
    }
    *irq = (uint16_t)((b[0] << 8) | b[1]);
    return true;
}

static bool set_packet_params(uint8_t payload_len)
{
    uint8_t p[6];
    lbr_sx126x_packet_params(&s_modem, payload_len, false, p);
    return cmd(LBR_SX126X_OP_SET_PACKET_PARAMS, p, sizeof p);
}

/* SetTx / SetRx with a 24-bit timeout (DS 13.1.4, 13.1.5). */
static bool set_mode_timeout(uint8_t op, uint32_t steps)
{
    const uint8_t p[3] = {(uint8_t)(steps >> 16), (uint8_t)(steps >> 8), (uint8_t)steps};
    return cmd(op, p, 3);
}

/* The DIO1 line, when wired, says whether a poll over SPI is worth it. */
static bool irq_line(void)
{
    return CONFIG_LBR_LORA_DIO1_GPIO < 0 || gpio_get_level(CONFIG_LBR_LORA_DIO1_GPIO) != 0;
}

static void input_pin(int gpio)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ull << gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}

static bool configure(void)
{
    uint8_t       p[8];
    const uint8_t zero2[2] = {0, 0};

    /* Order: DS 14.2 / 14.3 (basic TX / RX configuration), with the clock and
     * power settings first, in STDBY_RC as DS 9.4 and 13.1.12 require. */
    if (!cmd1(LBR_SX126X_OP_SET_STANDBY, LBR_SX126X_STANDBY_RC)) { /* DS 13.1.2 */
        return false;
    }
#if !CONFIG_LBR_LORA_TCXO_NONE
    int tcxo = lbr_sx126x_tcxo_code(CONFIG_LBR_LORA_TCXO_MV);
    if (tcxo < 0) {
        ESP_LOGE(TAG, "no SX126x TCXO setting for %d mV", CONFIG_LBR_LORA_TCXO_MV);
        return false;
    }
    uint32_t delay = lbr_sx126x_time_steps(TCXO_START_US);
    p[0]           = (uint8_t)tcxo; /* DS 13.3.6, Table 13-34 */
    p[1]           = (uint8_t)(delay >> 16);
    p[2]           = (uint8_t)(delay >> 8);
    p[3]           = (uint8_t)delay;
    /* The power-on calibration ran without the TCXO clock and failed: clear
     * its XOSC_START_ERR and calibrate everything again (DS 9.2.1, 13.3.6). */
    if (!cmd(LBR_SX126X_OP_SET_DIO3_TCXO, p, 4) ||
        !cmd(LBR_SX126X_OP_CLEAR_DEVICE_ERRORS, zero2, 2) || /* DS 13.6.2 */
        !cmd1(LBR_SX126X_OP_CALIBRATE, LBR_SX126X_CALIBRATE_ALL)) {
        return false;
    }
#endif
    if (!cmd1(LBR_SX126X_OP_SET_REGULATOR_MODE, REGULATOR) ||                /* DS 13.1.11 */
        !cmd1(LBR_SX126X_OP_SET_DIO2_RF_SWITCH, DIO2_RF_SWITCH) ||           /* DS 13.3.5 */
        !cmd1(LBR_SX126X_OP_SET_PACKET_TYPE, LBR_SX126X_PACKET_TYPE_LORA)) { /* 13.4.2 */
        return false;
    }

    uint32_t frf = lbr_sx126x_rf_freq(CONFIG_LBR_LORA_FREQ_HZ);
    p[0]         = (uint8_t)(frf >> 24);
    p[1]         = (uint8_t)(frf >> 16);
    p[2]         = (uint8_t)(frf >> 8);
    p[3]         = (uint8_t)frf;
    uint8_t img[2];
    lbr_sx126x_image_cal(CONFIG_LBR_LORA_FREQ_HZ, img);
    if (!cmd(LBR_SX126X_OP_SET_RF_FREQUENCY, p, 4) ||  /* DS 13.4.1 */
        !cmd(LBR_SX126X_OP_CALIBRATE_IMAGE, img, 2)) { /* DS 9.2.1, 13.1.13 */
        return false;
    }

    uint8_t pa[4], tx[2];
    lbr_sx126x_tx_config(CONFIG_LBR_LORA_TX_DBM, pa, tx);
    /* TX and RX both start at buffer offset 0. */
    const uint8_t base[2] = {0, 0};
    if (!cmd(LBR_SX126X_OP_SET_PA_CONFIG, pa, 4) ||     /* DS 13.1.14 */
        !cmd(LBR_SX126X_OP_SET_TX_PARAMS, tx, 2) ||     /* DS 13.4.4 */
        !cmd(LBR_SX126X_OP_SET_BUFFER_BASE, base, 2)) { /* DS 13.4.8 */
        return false;
    }

    if (lbr_sx126x_modulation_params(&s_modem, p) != 4) {
        ESP_LOGE(TAG, "SF%u / %lu Hz / CR %u cannot be set on the SX126x", s_modem.sf,
                 (unsigned long)s_modem.bw_hz, s_modem.cr);
        return false;
    }
    uint16_t      sync  = lbr_sx126x_sync_word(CONFIG_LBR_LORA_SYNC_WORD);
    const uint8_t sw[2] = {(uint8_t)(sync >> 8), (uint8_t)sync};
    if (!cmd(LBR_SX126X_OP_SET_MODULATION, p, 4) ||                    /* DS 13.4.5 */
        !set_packet_params(LBR_PKT_LORA_MAX) ||                        /* DS 13.4.6 */
        !reg_update(LBR_SX126X_REG_IQ_POLARITY, fix_iq_standard, 0) || /* DS 15.4 */
        !reg_update(LBR_SX126X_REG_TX_CLAMP, fix_tx_clamp, 0) ||       /* DS 15.2 */
        !reg_write(LBR_SX126X_REG_SYNC_WORD_MSB, sw, 2)) {             /* Table 12-1 */
        return false;
    }

    /* Every event the link waits for, on DIO1; none on DIO2/DIO3 (DS 13.3.1). */
    const uint16_t irqs   = LBR_SX126X_IRQ_TX_DONE | LBR_SX126X_IRQ_RX_DONE |
                            LBR_SX126X_IRQ_HEADER_ERR | LBR_SX126X_IRQ_CRC_ERR |
                            LBR_SX126X_IRQ_TIMEOUT;
    const uint8_t  dio[8] = {
        (uint8_t)(irqs >> 8), (uint8_t)irqs, (uint8_t)(irqs >> 8), (uint8_t)irqs, 0, 0, 0, 0};
    if (!cmd(LBR_SX126X_OP_SET_DIO_IRQ_PARAMS, dio, 8) || !clear_irq(LBR_SX126X_IRQ_ALL)) {
        return false;
    }

    /* A radio is there and took the settings: the sync word reads back. */
    uint8_t back[2];
    if (!reg_read(LBR_SX126X_REG_SYNC_WORD_MSB, back, 2) || back[0] != sw[0] || back[1] != sw[1]) {
        ESP_LOGE(TAG, "SX126x not found (sync word reads back 0x%02x%02x, wrote 0x%04x)", back[0],
                 back[1], sync);
        return false;
    }
    uint8_t err[2];
    if (!cmd_get(LBR_SX126X_OP_GET_DEVICE_ERRORS, err, 2)) { /* DS 13.6.1 */
        return false;
    }
    uint16_t errors = (uint16_t)((err[0] << 8) | err[1]);
    if (errors != 0) {
        ESP_LOGW(TAG, "SX126x device errors 0x%04x (DS Table 13-86)", errors);
        cmd(LBR_SX126X_OP_CLEAR_DEVICE_ERRORS, zero2, 2);
        if (errors & LBR_SX126X_ERR_XOSC_START) {
            ESP_LOGE(TAG, "SX126x has no clock: check the TCXO setting (CONFIG_LBR_LORA_TCXO)");
            return false;
        }
    }
    return true;
}

bool lora_radio_init(spi_device_handle_t spi, const lbr_lora_modem_t *m)
{
    if (CONFIG_LBR_LORA_BUSY_GPIO < 0) {
        ESP_LOGE(TAG, "SX126x needs CONFIG_LBR_LORA_BUSY_GPIO");
        return false;
    }
    if (!lbr_pin_ok("LoRa BUSY", CONFIG_LBR_LORA_BUSY_GPIO, 0) ||
        !lbr_pin_ok("LoRa DIO1", CONFIG_LBR_LORA_DIO1_GPIO, LBR_PIN_OPTIONAL)) {
        return false; /* not usable on this chip (logged) */
    }
    s_spi   = spi;
    s_modem = *m;
    input_pin(CONFIG_LBR_LORA_BUSY_GPIO);
    if (CONFIG_LBR_LORA_DIO1_GPIO >= 0) {
        input_pin(CONFIG_LBR_LORA_DIO1_GPIO);
    }
    if (CONFIG_LBR_LORA_RST_GPIO >= 0) {
        /* DS 8.1: NRESET low for typically 100 us; then the radio calibrates
         * and BUSY falls when it reaches STDBY_RC. */
        gpio_set_direction(CONFIG_LBR_LORA_RST_GPIO, GPIO_MODE_OUTPUT);
        gpio_set_level(CONFIG_LBR_LORA_RST_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(2));
        gpio_set_level(CONFIG_LBR_LORA_RST_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return configure();
}

bool lora_radio_transmit(const uint8_t *data, size_t len, uint32_t airtime_us)
{
    /* Generous radio-side timeout: 2x airtime + 50 ms (DS 13.1.4 TxTimeout). */
    uint32_t timeout_us = 2u * airtime_us + 50000u;
    if (len > LBR_PKT_LORA_MAX ||
        !reg_update(LBR_SX126X_REG_TX_MODULATION, fix_tx_modulation, s_modem.bw_hz) || /* 15.1 */
        !set_packet_params((uint8_t)len)) {
        return false;
    }
    s_tx[0] = LBR_SX126X_OP_WRITE_BUFFER; /* DS 13.2.3: opcode, offset, data */
    s_tx[1] = 0;
    memcpy(s_tx + 2, data, len);
    if (!xfer(2 + len) || !clear_irq(LBR_SX126X_IRQ_ALL) ||
        !set_mode_timeout(LBR_SX126X_OP_SET_TX, lbr_sx126x_time_steps(timeout_us))) {
        return false;
    }

    /* After TxDone or the timeout the radio is back in STDBY_RC (DS 13.1.4). */
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_us + 20000;
    while (esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(lora_radio_poll_ms));
        uint16_t irq = 0;
        if (!irq_line()) {
            continue;
        }
        if (!get_irq(&irq)) {
            break;
        }
        if (irq & (LBR_SX126X_IRQ_TX_DONE | LBR_SX126X_IRQ_TIMEOUT)) {
            clear_irq(LBR_SX126X_IRQ_ALL);
            return (irq & LBR_SX126X_IRQ_TX_DONE) != 0;
        }
    }
    cmd1(LBR_SX126X_OP_SET_STANDBY, LBR_SX126X_STANDBY_RC);
    return false;
}

bool lora_radio_rx_start(void)
{
    /* Boosted LNA gain for the best sensitivity (Table 12-1, Rx Gain: 0x96),
     * the largest payload accepted, then continuous RX (DS 13.1.5, Table 13-9:
     * the radio stays in RX and looks for the next packet after each one). */
    const uint8_t gain = LBR_SX126X_RX_GAIN_BOOSTED;
    return reg_write(LBR_SX126X_REG_RX_GAIN, &gain, 1) && set_packet_params(LBR_PKT_LORA_MAX) &&
           clear_irq(LBR_SX126X_IRQ_ALL) &&
           set_mode_timeout(LBR_SX126X_OP_SET_RX, LBR_SX126X_RX_CONTINUOUS);
}

lbr_lora_rx_status_t lora_radio_rx_poll(lbr_lora_rx_packet_t *out)
{
    uint16_t irq = 0;
    if (!irq_line()) {
        return LBR_LORA_RX_NONE;
    }
    if (!get_irq(&irq)) {
        return LBR_LORA_RX_FAULT;
    }
    if (irq & LBR_SX126X_IRQ_HEADER_ERR) {
        /* The header failed its CRC; the radio drops the packet and keeps
         * listening. */
        return clear_irq(LBR_SX126X_IRQ_HEADER_ERR) ? LBR_LORA_RX_HEADER_ERROR : LBR_LORA_RX_FAULT;
    }
    if (irq & LBR_SX126X_IRQ_TIMEOUT) {
        /* Never set in continuous RX: the radio left RX, so start over. */
        return LBR_LORA_RX_FAULT;
    }
    if (!(irq & LBR_SX126X_IRQ_RX_DONE)) {
        if (irq != 0) {
            clear_irq(irq);
        }
        return LBR_LORA_RX_NONE;
    }

    /* DS 14.3 steps 11-13: RxDone; check the CRC flag, clear, then read the
     * length and start offset and the payload. */
    uint8_t ps[3], bs[2];
    if (!cmd_get(LBR_SX126X_OP_GET_PACKET_STATUS, ps, 3) || /* DS 13.5.3 */
        !clear_irq(LBR_SX126X_IRQ_RX_DONE | LBR_SX126X_IRQ_CRC_ERR)) {
        return LBR_LORA_RX_FAULT;
    }
    lbr_sx126x_packet_status_t st;
    lbr_sx126x_packet_status(ps, &st);
    out->rssi_x2        = st.rssi_x2;
    out->snr_x4         = st.snr_x4;
    out->signal_rssi_x2 = st.signal_rssi_x2;
    out->len            = 0;
    if (irq & LBR_SX126X_IRQ_CRC_ERR) {
        return LBR_LORA_RX_CRC_ERROR;
    }
    if (!cmd_get(LBR_SX126X_OP_GET_RX_BUFFER, bs, 2)) { /* DS 13.5.2: length, start */
        return LBR_LORA_RX_FAULT;
    }
    /* DS 13.2.4, Table 13-27: opcode, offset, NOP, then the data. */
    s_tx[0] = LBR_SX126X_OP_READ_BUFFER;
    s_tx[1] = bs[1];
    memset(s_tx + 2, 0, (size_t)bs[0] + 1);
    if (!xfer(3 + (size_t)bs[0])) {
        return LBR_LORA_RX_FAULT;
    }
    out->len = bs[0];
    memcpy(out->data, s_rx + 3, bs[0]);
    return LBR_LORA_RX_OK;
}

#endif /* CONFIG_LBR_LORA_RADIO_SX126X */
