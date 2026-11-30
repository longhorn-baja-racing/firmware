# LBRLib layer 3, ESP32 glue every board uses: the TWAI CAN bus, the clock port,
# reset reasons, ADC/pulse/switch inputs, the GPS UART, OTA slots, the SD log, the
# shared I2C/SPI buses, and the part drivers.
idf_component_register(
    SRC_DIRS "."
    INCLUDE_DIRS "include"
    REQUIRES lbr_base lbr_core esp_driver_i2c esp_driver_spi
    PRIV_REQUIRES esp_driver_twai esp_driver_gpio esp_driver_uart esp_driver_sdspi
                  esp_driver_sdmmc esp_adc esp_timer esp_system esp_partition esp_app_format
                  app_update nvs_flash fatfs sdmmc vfs heap freertos log
                  espcoredump # panics leave a core dump in flash (sdkconfig.common)
)
include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/warnings.cmake")
lbr_apply_warnings(${COMPONENT_LIB})
