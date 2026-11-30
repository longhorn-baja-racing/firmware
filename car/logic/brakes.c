#include "car_logic.h"

/*
 * Overheat alarms for the four brakes and the CVT. Limits are provisional
 * (TBD with the drivetrain and brake leads). An alarm turns on above its "on"
 * limit and off below its "off" limit, so it does not flicker. While its
 * sensor is unavailable the alarm is logged as unknown, with the reason,
 * never as "off".
 *
 * The four brake thermometers are read as a group, so one dead sensor never
 * hides a hot brake another one sees (lbr_max_valid, lbr_above_any):
 *   - Brakes/HottestC is the hottest brake that reads. With a sensor missing
 *     it is still logged (it is a lower bound: the missing brake could be
 *     hotter), and Brakes/HottestComplete says whether all four were in it.
 *     Unavailable, with the reason, only when no brake reads.
 *   - Alarms/BrakeOverheat is on as soon as any brake that reads is hot; off
 *     only when all four read and none is; otherwise unknown, with the reason
 *     of the first missing sensor.
 */

#define BRAKE_ON_C  300.0f
#define BRAKE_OFF_C 270.0f
#define CVT_ON_C    110.0f
#define CVT_OFF_C   100.0f

LBR_OUTPUT(hottest_brake, "Brakes/HottestC", F32, DEG_C);
LBR_OUTPUT(hottest_complete, "Brakes/HottestComplete", BOOL, NONE);
LBR_OUTPUT(brake_alarm, "Alarms/BrakeOverheat", BOOL, NONE);
LBR_OUTPUT(cvt_alarm, "Alarms/CvtOverheat", BOOL, NONE);

static bool s_brake_hot, s_cvt_hot;

static void brakes_init(lbr_cycle *c)
{
    (void)c;
    s_brake_hot = false;
    s_cvt_hot   = false;
}

static void brakes_periodic(lbr_cycle *c)
{
    const lbr_f32 temps[] = {
        lbr_get(c, TEMP_BRAKE_FL),
        lbr_get(c, TEMP_BRAKE_FR),
        lbr_get(c, TEMP_BRAKE_BL),
        lbr_get(c, TEMP_BRAKE_BR),
    };
    const size_t n       = sizeof temps / sizeof temps[0];
    lbr_status   missing = LBR_OK;
    lbr_f32      hot     = lbr_max_valid(temps, n, &missing);

    lbr_out(c, &hottest_brake, hot);
    lbr_out_bool(c, &hottest_complete, lbr_bool_of(missing == LBR_OK));
    lbr_out_bool(c, &brake_alarm, lbr_above_any(&s_brake_hot, temps, n, BRAKE_ON_C, BRAKE_OFF_C));
    lbr_out_bool(c, &cvt_alarm, lbr_above(&s_cvt_hot, lbr_get(c, TEMP_CVT), CVT_ON_C, CVT_OFF_C));
}

LBR_TASK(brakes, .rate_hz = 10, .init = brakes_init, .periodic = brakes_periodic);
