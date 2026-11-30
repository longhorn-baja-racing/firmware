#include "driver_input_plan.h"
#include "lbr.h"

/*
 * Driver Input Controller (ESP32-C5, CAN node 3; the "Driver Inputs PCB" of
 * the electronics BOM, on CAN): pedals and steering.
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node); the slots
 * the catalog marks input = "io" bind from menuconfig (main/Kconfig). The
 * AS5600 steering encoder is read through its analog output (an adc entry), so
 * it needs no driver.
 */

LBR_NODE_MAIN(&lbr_plan_driver_input);
