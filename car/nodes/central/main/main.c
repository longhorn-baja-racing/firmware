#include "car_logic.h"
#include "central_plan.h"
#include "lbr.h"
#include "lbr/part_bno085_esp.h"
#include "sdkconfig.h"

/*
 * Central Controller (ESP32-C5-WROOM-1-N16R8, CAN node 6): logger, time master,
 * chassis IMU, GPS, LoRa, live links, cockpit link, and the car logic.
 * Everything is the Central role (lbrlib/components/lbr_central); this car adds
 * its logic tasks (car/logic) and the chassis IMU (BNO085 on I2C0, pins in
 * menuconfig "LBR central: chassis IMU (BNO085)").
 */

static lbr_bno085_esp_t chassis_imu = {
    .i2c_port = 0,
    .sda_gpio = CONFIG_LBR_CENTRAL_IMU_SDA_GPIO,
    .scl_gpio = CONFIG_LBR_CENTRAL_IMU_SCL_GPIO,
    .int_gpio = CONFIG_LBR_CENTRAL_IMU_INT_GPIO,
    .rst_gpio = CONFIG_LBR_CENTRAL_IMU_RST_GPIO,
    .addr     = CONFIG_LBR_CENTRAL_IMU_ADDR,
#if CONFIG_LBR_CENTRAL_IMU_GAME_ROTATION_VECTOR
    .rv = LBR_BNO085_RV_GAME,
#else
    .rv = LBR_BNO085_RV_ROTATION,
#endif
};

static void init(lbr_node *n)
{
    lbr_bind(n, CENTRAL_SLOT_CHASSIS, &lbr_bno085, &chassis_imu);
}

LBR_CENTRAL_MAIN(&lbr_plan_central, .logic = &car_logic, .init = init);
