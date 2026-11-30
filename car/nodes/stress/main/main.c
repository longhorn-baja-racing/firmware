#include "stress_plan.h"
#include "lbr.h"

/*
 * Stress Controller (ESP32-C5, CAN node 5): strain gauges 1..8 on an ADS131M08
 * bridge ADC (8.192 MHz clock, bridge completion on the PCB).
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node). The
 * ADS131M08 waits for its part driver; until then the slot reports NOT_FITTED.
 * Bind it with
 *
 *     static void init(lbr_node *n) { lbr_bind(n, STRESS_SLOT_STRESS, &<part>, &state); }
 *     LBR_NODE_MAIN(&lbr_plan_stress, .init = init);
 */

LBR_NODE_MAIN(&lbr_plan_stress);
