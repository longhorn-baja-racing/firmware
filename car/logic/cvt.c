#include "car_logic.h"

/*
 * CVT ratio: engine speed over CVT (secondary) speed, smoothed. Unavailable,
 * with the reason, whenever either speed is (sensor not fitted, powertrain
 * node lost, stale data). Two cases have no ratio to give and log NO_DATA
 * ("nothing to compute right now"), not BAD_MATH: the engine stopped, and
 * the CVT not turning (the clutch is open at idle).
 *
 * CVT_RPM reading 0 while the engine is above clutch engagement and the car
 * moves (GPS speed, or a wheel turning) for CAR_PLAUSIBILITY_S is a dead
 * pickup, not a stopped CVT: the ratio is then SENSOR_FAULT until the CVT
 * reads again.
 */

#define CVT_RATE_HZ 50

LBR_OUTPUT(ratio, "CVT/Ratio", F32, NONE);

static lbr_filter s_ratio;
static float      s_contradiction_s; /* how long CVT_RPM 0 has contradicted the rest */

static void cvt_init(lbr_cycle *c)
{
    (void)c;
    s_ratio           = (lbr_filter){};
    s_contradiction_s = 0.0f;
}

/* The car is surely moving: GPS says so, or a wheel turns. False when nothing says. */
static bool moving(lbr_cycle *c)
{
    const lbr_f32 wheels[] = {
        lbr_get(c, WHEEL_SPEED_FL),
        lbr_get(c, WHEEL_SPEED_FR),
        lbr_get(c, WHEEL_SPEED_BL),
        lbr_get(c, WHEEL_SPEED_BR),
    };
    lbr_f32 fastest = lbr_max_valid(wheels, sizeof wheels / sizeof wheels[0], nullptr);
    lbr_f32 gps     = lbr_get(c, GPS_SPEED);
    return (lbr_ok(gps) && gps.v > CAR_MOVING_MPS) ||
           (lbr_ok(fastest) && fastest.v > CAR_WHEEL_MOVING_RPM);
}

static void cvt_periodic(lbr_cycle *c)
{
    lbr_f32 engine = lbr_get(c, ENGINE_RPM);
    lbr_f32 cvt_n  = lbr_get(c, CVT_RPM);
    lbr_f32 raw    = lbr_div(engine, cvt_n);

    if (lbr_ok(engine) && lbr_ok(cvt_n) && cvt_n.v <= 0.0f) {
        bool contradicted = engine.v > CAR_CVT_ENGAGED_RPM && moving(c);
        s_contradiction_s = contradicted ? s_contradiction_s + lbr_dt_s(c) : 0.0f;
        raw = lbr_f32_missing(s_contradiction_s > CAR_PLAUSIBILITY_S ? LBR_SENSOR_FAULT
                                                                     : LBR_NO_DATA);
    } else {
        s_contradiction_s = 0.0f;
        if (lbr_ok(engine) && engine.v < CAR_ENGINE_RUNNING_RPM) {
            raw = lbr_f32_missing(LBR_NO_DATA); /* engine stopped: no ratio */
        }
    }
    lbr_out(c, &ratio, lbr_lowpass(&s_ratio, raw, 0.3f));
}

LBR_TASK(cvt, .rate_hz = CVT_RATE_HZ, .init = cvt_init, .periodic = cvt_periodic);
