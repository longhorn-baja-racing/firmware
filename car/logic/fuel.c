#include "car_logic.h"

/*
 * Fuel used since the last refuel, from the inline flow sensor (FUEL_FLOW,
 * mL/min): the car has no tank level sender. The flow is sampled and held at
 * the task rate. While the flow is unavailable the total is too, with the
 * reason; and once a tick goes uncounted "Fuel/UsedComplete" turns false
 * until the next reset, so a total with a gap in it never passes for the
 * whole amount.
 *
 * The total survives a reboot or power cycle of the Central (lbr_save /
 * lbr_restore): it carries on from what was saved, and UsedComplete turns
 * false, because the fuel burned while the Central was down (and in the last
 * seconds before a power cut) was never counted.
 *
 * At a refuel, zero it: "LOGIC RESET fuel" on the Central's USB port (or
 * POST /logic on its WiFi), `logic reset fuel` in the simulator. The total
 * restarts at 0 and UsedComplete at true.
 *
 * Plausibility: a pulse flow sensor that is unplugged or broken reads a
 * valid 0. A flow of 0 while the engine runs (ENGINE_RPM above
 * CAR_ENGINE_RUNNING_RPM) for CAR_PLAUSIBILITY_S is such a fault: the total
 * is then SENSOR_FAULT (and UsedComplete false) until the sensor reads a
 * flow again.
 */

#define FUEL_RATE_HZ 10

#define FUEL_STARTED 0x1u /* a flow sample has come in since the reset */
#define FUEL_GAP     0x2u /* a tick since then went uncounted */

LBR_OUTPUT(used_ml, "Fuel/UsedMl", F32, ML);
LBR_OUTPUT(used_complete, "Fuel/UsedComplete", BOOL, NONE);

/* Kept across restarts (no padding: every byte is set). */
typedef struct {
    double   used_ml;
    uint32_t flags;
    uint32_t reserved;
} fuel_keep_t;

static fuel_keep_t s_keep;
static float       s_dry_s; /* how long the flow has read 0 with the engine running */
static bool        s_fault; /* the flow sensor reads 0 when it cannot: faulty */

static void fuel_init(lbr_cycle *c)
{
    s_keep  = (fuel_keep_t){};
    s_dry_s = 0.0f;
    s_fault = false;
    if (lbr_restore(c, &s_keep, sizeof s_keep)) {
        s_keep.flags |= FUEL_STARTED | FUEL_GAP; /* the Central was down: fuel uncounted */
    }
}

static void fuel_reset(lbr_cycle *c)
{
    s_keep  = (fuel_keep_t){};
    s_dry_s = 0.0f;
    s_fault = false;
    lbr_save(c, &s_keep, sizeof s_keep);
}

static void fuel_periodic(lbr_cycle *c)
{
    lbr_f32 flow   = lbr_get(c, FUEL_FLOW);
    lbr_f32 engine = lbr_get(c, ENGINE_RPM);

    if (lbr_ok(flow) && flow.v > 0.0f) {
        s_dry_s = 0.0f;
        s_fault = false; /* it reads again */
    } else if (lbr_ok(flow) && lbr_ok(engine) && engine.v > CAR_ENGINE_RUNNING_RPM) {
        s_dry_s += lbr_dt_s(c);
        s_fault = s_fault || s_dry_s > CAR_PLAUSIBILITY_S;
    } else {
        s_dry_s = 0.0f;
    }
    if (s_fault) {
        flow = lbr_f32_missing(LBR_SENSOR_FAULT);
    }

    if (lbr_ok(flow)) {
        s_keep.flags |= FUEL_STARTED;
        s_keep.used_ml += (double)flow.v / 60.0 / FUEL_RATE_HZ;
        lbr_out(c, &used_ml, lbr_f32_of((float)s_keep.used_ml));
    } else {
        if (s_keep.flags & FUEL_STARTED) {
            s_keep.flags |= FUEL_GAP;
        }
        lbr_out(c, &used_ml, lbr_f32_missing(flow.st));
    }
    lbr_out_bool(c, &used_complete, lbr_bool_of((s_keep.flags & FUEL_GAP) == 0));
    lbr_save(c, &s_keep, sizeof s_keep);
}

LBR_TASK(fuel, .rate_hz = FUEL_RATE_HZ, .init = fuel_init, .periodic = fuel_periodic,
         .reset = fuel_reset);
