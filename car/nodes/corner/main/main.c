#include "corner_plan.h"
#include "lbr.h"
#include "lbr/part_ism330dhcx_esp.h"
#include "lbr/part_mlx90614_esp.h"
#include "sdkconfig.h"

/*
 * Wheel hub node (wheel PCB, ESP32-C5-WROOM-1-N8R8, CAN nodes 7..10): the
 * suspension IMU, wheel speed, and brake temperature. Powered
 * from the CAN harness. The same firmware runs on all four;
 * CONFIG_LBR_CORNER_POSITION picks the plan.
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node); the slots
 * the catalog marks input = "io" bind from menuconfig (main/Kconfig): wheel
 * speed (pulse). The part drivers bound here take
 * their pins from menuconfig too (main/Kconfig.projbuild, "LBR corner node"):
 * the suspension IMU (ISM330DHCX, SPI) and the brake IR thermometer
 * (MLX90614, I2C/SMBus). A part whose pins are unset reports SENSOR_FAULT.
 */

static lbr_ism330dhcx_t imu = {
    .sclk_gpio = CONFIG_LBR_CORNER_IMU_SPI_SCLK_GPIO,
    .mosi_gpio = CONFIG_LBR_CORNER_IMU_SPI_MOSI_GPIO,
    .miso_gpio = CONFIG_LBR_CORNER_IMU_SPI_MISO_GPIO,
    .cs_gpio   = CONFIG_LBR_CORNER_IMU_SPI_CS_GPIO,
};

static lbr_mlx90614_t brake_ir = {
    .sda_gpio = CONFIG_LBR_CORNER_IR_SDA_GPIO,
    .scl_gpio = CONFIG_LBR_CORNER_IR_SCL_GPIO,
    .port     = 0,
    .addr     = CONFIG_LBR_CORNER_IR_ADDR,
};

static void init(lbr_node *n)
{
    lbr_bind(n, CORNER_SLOT_IMU, &lbr_ism330dhcx, &imu);
    lbr_bind(n, CORNER_SLOT_BRAKE, &lbr_mlx90614, &brake_ir);
    /* The emissivity setting in every session config (sensor.<i>.params). */
    if (n->sensors[CORNER_SLOT_BRAKE].driver == &lbr_mlx90614) {
        n->sensors[CORNER_SLOT_BRAKE].params = lbr_mlx90614_probe(&brake_ir);
    }
}

LBR_NODE_MAIN(&lbr_plan_corner[CONFIG_LBR_CORNER_POSITION], .init = init);
