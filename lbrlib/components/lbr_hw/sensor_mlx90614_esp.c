#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lbr/board.h"
#include "lbr/bus_esp.h"
#include "lbr/part_mlx90614_esp.h"

/*
 * I2C side of the MLX90614 driver (lbr/part_mlx90614_esp.h). Each read is an
 * SMBus Read Word: S, SA+W, command, Sr, SA+R, LSB, MSB, PEC, P (datasheet
 * section 4.1.4.3.7), which i2c_master_transmit_receive issues with the
 * repeated start the part requires (section 4.1.4.3.2).
 */

static const char *TAG = "mlx90614";

#define XFER_TIMEOUT_MS 10 /* a Read Word is 6 bytes, about 0.6 ms at 100 kHz */

static uint8_t mlx_addr(const lbr_mlx90614_t *ir)
{
    return ir->addr != 0 ? ir->addr : LBR_MLX90614_ADDR_DEFAULT;
}

/* One Read Word. ESP_ERR_INVALID_CRC for a bad PEC. */
static esp_err_t read_word(lbr_mlx90614_t *ir, uint8_t cmd, uint16_t *word)
{
    uint8_t   rx[3] = {0};
    esp_err_t err   = i2c_master_transmit_receive(ir->dev, &cmd, 1, rx, sizeof rx, XFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    return lbr_mlx90614_word(mlx_addr(ir), cmd, rx, word) ? ESP_OK : ESP_ERR_INVALID_CRC;
}

/* The I2C device on the shared bus (once). 0, or -1. */
static int dev_up(lbr_mlx90614_t *ir)
{
    if (ir->sda_gpio < 0 || ir->scl_gpio < 0) {
        return -1; /* pins not set (menuconfig) */
    }
    if (ir->dev == NULL) {
        i2c_master_bus_handle_t bus = lbr_i2c_bus(ir->port, ir->sda_gpio, ir->scl_gpio);
        if (bus == NULL) {
            return -1;
        }
        const i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = mlx_addr(ir),
            .scl_speed_hz    = LBR_MLX90614_SCL_HZ,
        };
        esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &ir->dev);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2C device 0x%02x: %s", mlx_addr(ir), esp_err_to_name(err));
            ir->dev = NULL;
            return -1;
        }
    }
    return 0;
}

static void log_emissivity(const lbr_mlx90614_t *ir, uint16_t e)
{
    if (e == LBR_MLX90614_EMISSIVITY_FACTORY) {
        ESP_LOGW(TAG,
                 "0x%02x: emissivity is the factory 1.000: set it for the target on the bench "
                 "(Melexis emissivity note), or the temperature reads low",
                 mlx_addr(ir));
    } else {
        ESP_LOGI(TAG, "0x%02x: emissivity 0x%04x (%u/1000)", mlx_addr(ir), e,
                 (unsigned)((e * 1000u + 32767u) / 65535u));
    }
}

const char *lbr_mlx90614_probe(lbr_mlx90614_t *ir)
{
    uint16_t e     = 0;
    bool     known = false;
    if (dev_up(ir) == 0) {
        /* SMBus and the EEPROM answer once the part is out of power-on reset;
         * give it the 250 ms after boot it needs for valid output too. */
        int64_t wait_us = (int64_t)LBR_MLX90614_VALID_AFTER_US - esp_timer_get_time();
        if (wait_us > 0) {
            vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait_us / 1000) + 1));
        }
        for (int tries = 0; tries < 3 && !known; tries++) {
            known = read_word(ir, LBR_MLX90614_CMD_EE_EMISSIVITY, &e) == ESP_OK;
            if (!known) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }
    ir->probed    = known;
    ir->boot_word = e;
    if (known) {
        log_emissivity(ir, e);
    } else {
        ESP_LOGE(TAG, "0x%02x: no answer at boot; emissivity unknown for this session",
                 mlx_addr(ir));
    }
    lbr_mlx90614_params(known, e, ir->params, sizeof ir->params);
    return ir->params;
}

static int mlx_start(void *self)
{
    lbr_mlx90614_t *ir = self;
    if (dev_up(ir) != 0) {
        return -1;
    }
    /* Presence check with a PEC: read the emissivity (EEPROM 0x04) back. */
    uint16_t  e   = 0;
    esp_err_t err = read_word(ir, LBR_MLX90614_CMD_EE_EMISSIVITY, &e);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no answer at 0x%02x: %s", mlx_addr(ir), esp_err_to_name(err));
        return -1;
    }
    ir->emissivity = lbr_mlx90614_emissivity(e);
    ir->ready_us   = (uint64_t)esp_timer_get_time() + LBR_MLX90614_VALID_AFTER_US;
    ir->fails      = 0;
    if (!ir->probed || e != ir->boot_word) {
        ESP_LOGW(TAG, "0x%02x: emissivity 0x%04x now, not what this session's params record",
                 mlx_addr(ir), e);
        log_emissivity(ir, e);
    }
    ESP_LOGI(TAG, "up at 0x%02x", mlx_addr(ir));
    return 0;
}

static int mlx_read(void *self, lbr_channels *ch)
{
    lbr_mlx90614_t *ir = self;
    if ((uint64_t)esp_timer_get_time() < ir->ready_us) {
        lbr_ch_missing(ch, 0, LBR_UNAVAIL_NO_DATA); /* RAM not valid yet after power-on */
        return 0;
    }
    uint16_t word = 0;
    if (read_word(ir, LBR_MLX90614_CMD_RAM_TOBJ1, &word) != ESP_OK) {
        lbr_ch_missing(ch, 0, LBR_UNAVAIL_BUS_ERROR);
        if (++ir->fails >= LBR_MLX90614_FAIL_LIMIT) {
            ir->fails = 0;
            return -1; /* stopped answering: restart the part */
        }
        return 0;
    }
    ir->fails                  = 0;
    float                deg_c = 0.0f;
    lbr_unavail_reason_t why   = LBR_UNAVAIL_UNSPECIFIED;
    if (lbr_mlx90614_tobj_c(word, &deg_c, &why)) {
        lbr_ch_f32(ch, 0, deg_c);
    } else {
        lbr_ch_missing(ch, 0, why);
    }
    return 0;
}

const lbr_driver lbr_mlx90614 = {
    .part     = "mlx90614",
    .channels = 1,
    .start    = mlx_start,
    .read     = mlx_read,
};
