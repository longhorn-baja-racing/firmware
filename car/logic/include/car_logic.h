#pragma once

#include <stddef.h>

#include "lbr.h"

/*
 * The car's logic: periodic tasks on the Central (lbr/logic.h). Each
 * task lives in its own file in car/logic/ and is listed in tasks.c, which
 * also fixes the order they run in.
 */

extern const lbr_task cvt;     /* cvt.c: CVT ratio */
extern const lbr_task brakes;  /* brakes.c: brake and CVT overheat alarms */
extern const lbr_task vehicle; /* vehicle.c: speed in km/h, engine running */
extern const lbr_task fuel;    /* fuel.c: fuel used, from the flow sensor */

/* Every task, in run order (tasks.c). */
extern const lbr_task_list car_logic;
