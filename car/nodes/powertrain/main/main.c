#include "powertrain_plan.h"
#include "lbr.h"
#include "lbr/part_mlx90614_esp.h"
#include "sdkconfig.h"

/*
 * Powertrain Controller (ESP32-C5, CAN node 2): engine and CVT speed, CVT
 * temperature, fuel flow.
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node); the slots
 * the catalog marks input = "io" bind from menuconfig (main/Kconfig): the
 * speeds (spark plug pickup behind its conditioning circuit, CVT hall sensor)
 * and the fuel flow sensor's pulses. The CVT temperature is an MLX90614 IR
 * thermometer on I2C/SMBus, its pins from menuconfig as well
 * (main/Kconfig.projbuild, "LBR powertrain node"); unset pins report
 * SENSOR_FAULT.
 */

static lbr_mlx90614_t cvt_ir = {
    .sda_gpio = CONFIG_LBR_POWERTRAIN_IR_SDA_GPIO,
    .scl_gpio = CONFIG_LBR_POWERTRAIN_IR_SCL_GPIO,
    .port     = 0,
    .addr     = CONFIG_LBR_POWERTRAIN_IR_ADDR,
};

static void init(lbr_node *n)
{
    lbr_bind(n, POWERTRAIN_SLOT_CVT, &lbr_mlx90614, &cvt_ir);
    /* The emissivity setting in every session config (sensor.<i>.params). */
    if (n->sensors[POWERTRAIN_SLOT_CVT].driver == &lbr_mlx90614) {
        n->sensors[POWERTRAIN_SLOT_CVT].params = lbr_mlx90614_probe(&cvt_ir);
    }
}

LBR_NODE_MAIN(&lbr_plan_powertrain, .init = init);
