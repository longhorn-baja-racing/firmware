#include "lbr/bus_esp.h"

#include "esp_log.h"
#include "lbr/board.h"

static const char *TAG = "lbr_bus";

i2c_master_bus_handle_t lbr_i2c_bus(int port, int sda_gpio, int scl_gpio)
{
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_master_get_bus_handle((i2c_port_num_t)port, &bus) == ESP_OK && bus != NULL) {
        return bus; /* another part brought it up */
    }
    if (!lbr_pin_ok("I2C SDA", sda_gpio, LBR_PIN_OUTPUT) ||
        !lbr_pin_ok("I2C SCL", scl_gpio, LBR_PIN_OUTPUT)) {
        return NULL; /* unset or not usable on this chip (logged) */
    }
    const i2c_master_bus_config_t cfg = {
        .i2c_port                     = (i2c_port_num_t)port,
        .sda_io_num                   = (gpio_num_t)sda_gpio,
        .scl_io_num                   = (gpio_num_t)scl_gpio,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C%d on SDA %d / SCL %d: %s", port, sda_gpio, scl_gpio,
                 esp_err_to_name(err));
        return NULL;
    }
    return bus;
}

esp_err_t lbr_spi_bus(spi_host_device_t host, int sclk_gpio, int mosi_gpio, int miso_gpio,
                      int max_transfer_bytes)
{
    if (mosi_gpio < 0 && miso_gpio < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!lbr_pin_ok("SPI SCLK", sclk_gpio, LBR_PIN_OUTPUT) ||
        !lbr_pin_ok("SPI MOSI", mosi_gpio, LBR_PIN_OUTPUT | LBR_PIN_OPTIONAL) ||
        !lbr_pin_ok("SPI MISO", miso_gpio, LBR_PIN_OPTIONAL)) {
        return ESP_ERR_INVALID_ARG; /* unset or not usable on this chip (logged) */
    }
    const spi_bus_config_t bus = {
        .mosi_io_num     = mosi_gpio,
        .miso_io_num     = miso_gpio,
        .sclk_io_num     = sclk_gpio,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = max_transfer_bytes,
    };
    esp_err_t err = spi_bus_initialize(host, &bus, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        return ESP_OK; /* shared: already up */
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI host %d: %s", (int)host, esp_err_to_name(err));
    }
    return err;
}
