#include "car_logic.h"

/*
 * Fuel used since the start, from the inline flow sensor (FUEL_FLOW, mL/min):
 * the car has no tank level sender. The flow is sampled and held at the task
 * rate, counting from the first flow sample of the run. While the flow is
 * unavailable the total is too, with the reason; and once a tick goes
 * uncounted "Fuel/UsedComplete" turns false for the rest of the run, so a
 * total with a gap in it never passes for the whole amount.
 */

#define FUEL_RATE_HZ 10

LBR_OUTPUT(used_ml, "Fuel/UsedMl", F32, NONE);
LBR_OUTPUT(used_complete, "Fuel/UsedComplete", BOOL, NONE);

static double s_used_ml;
static bool   s_started; /* a flow sample has come in this run */
static bool   s_gap;     /* a tick since then went uncounted */

static void fuel_init(lbr_cycle *c)
{
    (void)c;
    s_used_ml = 0.0;
    s_started = false;
    s_gap     = false;
}

static void fuel_periodic(lbr_cycle *c)
{
    lbr_f32 flow = lbr_get(c, FUEL_FLOW);
    if (lbr_ok(flow)) {
        s_started = true;
        s_used_ml += (double)flow.v / 60.0 / FUEL_RATE_HZ;
        lbr_out(c, &used_ml, lbr_f32_of((float)s_used_ml));
    } else {
        s_gap = s_gap || s_started;
        lbr_out(c, &used_ml, lbr_f32_missing(flow.st));
    }
    lbr_out_bool(c, &used_complete, lbr_bool_of(!s_gap));
}

LBR_TASK(fuel, .rate_hz = FUEL_RATE_HZ, .init = fuel_init, .periodic = fuel_periodic);
