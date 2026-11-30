#pragma once

#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_err.h"

/*
 * Shared buses for part drivers (ESP32 side). A bus is brought up by the first
 * part that needs it and shared by every later one, whatever the order: the
 * SD card, the LoRa radio, and the part drivers all go through these (or
 * accept ESP_ERR_INVALID_STATE from spi_bus_initialize, which is the same).
 *
 * Pins come from Kconfig and default to -1: an unset pin, or one the chip
 * cannot give to a bus (lbr_pin_ok, lbr/board.h), makes these fail with the
 * reason in the log, so a part on such a bus refuses to start
 * (docs/hardware.md).
 */

/* The ESP32-C5 has one general-purpose SPI host (SPI2), the classic ESP32 two. */
#define LBR_SPI_HOST SPI2_HOST

/* The I2C master bus on `port` (I2C_NUM_0 on every LBR board), created on first
 * use with these pins and the internal pull-ups enabled (fit external ones).
 * NULL if a pin is unset or the bus cannot start. A later call for a port that
 * is already up returns that bus; its pins are not compared. */
i2c_master_bus_handle_t lbr_i2c_bus(int port, int sda_gpio, int scl_gpio);

/* Bring up SPI host `host` on these pins, or accept it already up (shared).
 * ESP_ERR_INVALID_ARG if sclk is unset or both data pins are, or a pin is not
 * usable on this chip. */
esp_err_t lbr_spi_bus(spi_host_device_t host, int sclk_gpio, int mosi_gpio, int miso_gpio,
                      int max_transfer_bytes);
