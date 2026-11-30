#include "car_logic.h"
#include "central_plan.h"
#include "lbr.h"

/*
 * Central Controller (ESP32-C5-WROOM-1-N16R8, CAN node 6): logger, time master,
 * chassis IMU, GPS, LoRa, live links, cockpit link, and the car logic.
 * Everything is the Central role (lbrlib/components/lbr_central); this car adds
 * its logic tasks (car/logic).
 *
 * The chassis IMU (BNO085) waits for its part driver; until then its slot
 * reports NOT_FITTED. Bind it with
 *
 *     static void init(lbr_node *n) { lbr_bind(n, CENTRAL_SLOT_CHASSIS, &<part>, &imu); }
 *     LBR_CENTRAL_MAIN(&lbr_plan_central, .logic = &car_logic, .init = init);
 */

LBR_CENTRAL_MAIN(&lbr_plan_central, .logic = &car_logic);
