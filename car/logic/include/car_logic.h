#pragma once

#include <stddef.h>

#include "lbr.h"

/*
 * The car's logic: periodic tasks on the Central (lbr/logic.h). Each
 * task lives in its own file in car/logic/ and is listed in tasks.c, which
 * also fixes the order they run in.
 */

/*
 * Shared limits (provisional, TBD with the drivetrain lead).
 *
 * Pulse inputs (the spark pickup ENGINE_RPM, CVT_RPM, the wheel speeds,
 * FUEL_FLOW) cannot tell a broken or unplugged sensor from a stopped shaft:
 * both read a valid 0. The tasks check them against each other instead:
 *   - FUEL_FLOW 0 while the engine runs (fuel.c): the flow sensor is
 *     faulty, the fuel used is unknown from then on;
 *   - CVT_RPM 0 while the engine is above clutch engagement and the car
 *     moves (cvt.c): the CVT pickup is faulty.
 * Each needs the condition to last (CAR_PLAUSIBILITY_S), so a moment of
 * disagreement (a sample apart, a stall) is no fault. Wheel speeds are not
 * checked: a wheel locked under braking or in the air legitimately reads 0
 * or spins alone. A dead spark pickup reads "engine stopped", which nothing
 * on the car can contradict for certain (a car rolling downhill with the
 * engine off turns the CVT too), so it is not flagged either.
 */
#define CAR_ENGINE_RUNNING_RPM 1000.0f /* above this the engine is running */
#define CAR_CVT_ENGAGED_RPM    2600.0f /* engine speed with the CVT clutch surely engaged */
#define CAR_MOVING_MPS         2.0f    /* GPS speed the car is surely moving at */
#define CAR_WHEEL_MOVING_RPM   60.0f   /* wheel speed (0.29 m tire) at about 2 m/s */
#define CAR_PLAUSIBILITY_S     3.0f    /* how long a contradiction lasts before it is a fault */

extern const lbr_task cvt;     /* cvt.c: CVT ratio */
extern const lbr_task brakes;  /* brakes.c: brake and CVT overheat alarms */
extern const lbr_task vehicle; /* vehicle.c: speed in km/h, engine running */
extern const lbr_task fuel;    /* fuel.c: fuel used, from the flow sensor */

/* Every task, in run order (tasks.c). */
extern const lbr_task_list car_logic;
