#include "corner_plan.h"
#include "lbr.h"
#include "sdkconfig.h"

/*
 * Wheel hub node (wheel PCB, ESP32-C5-WROOM-1-N8R8, CAN nodes 7..10): the
 * suspension IMU, wheel speed, shock travel, and brake temperature. Powered
 * from the CAN harness. The same firmware runs on all four;
 * CONFIG_LBR_CORNER_POSITION picks the plan.
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node); the slots
 * the catalog marks input = "io" bind from menuconfig (main/Kconfig): wheel
 * speed (pulse) and shock position (adc).
 *
 * The suspension IMU (ISM330DHCX) and the brake IR thermometer (MLX90614) wait
 * for their part drivers (issue #10). Bind them with
 *
 *     static void init(lbr_node *n)
 *     {
 *         lbr_bind(n, CORNER_SLOT_IMU, &<imu part>, &imu);
 *         lbr_bind(n, CORNER_SLOT_BRAKE, &<ir part>, &ir);
 *     }
 *     LBR_NODE_MAIN(&lbr_plan_corner[CONFIG_LBR_CORNER_POSITION], .init = init);
 */

LBR_NODE_MAIN(&lbr_plan_corner[CONFIG_LBR_CORNER_POSITION]);
