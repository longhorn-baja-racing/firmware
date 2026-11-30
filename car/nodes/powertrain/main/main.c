#include "powertrain_plan.h"
#include "lbr.h"

/*
 * Powertrain Controller (ESP32-C5, CAN node 2): engine and CVT speed, CVT
 * temperature, fuel flow.
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node); the slots
 * the catalog marks input = "io" bind from menuconfig (main/Kconfig): the
 * speeds (spark plug pickup behind its conditioning circuit, CVT hall sensor)
 * and the fuel flow sensor's pulses. The CVT temperature (MLX90614) waits for
 * its part driver; bind it with
 *
 *     static void init(lbr_node *n) { lbr_bind(n, POWERTRAIN_SLOT_CVT, &<part>, &state); }
 *     LBR_NODE_MAIN(&lbr_plan_powertrain, .init = init);
 */

LBR_NODE_MAIN(&lbr_plan_powertrain);
