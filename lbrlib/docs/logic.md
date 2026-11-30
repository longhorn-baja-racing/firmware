# Car logic

Car logic turns the bus into answers: a CVT ratio, the hottest brake, an overheat alarm, a lap
time. It runs on the Central as **tasks**, small periodic functions that read any signal on the
car and write named **outputs**. Outputs go into the SD log next to the raw data and onto the
USB/WiFi live stream, so the dashboard plots them like any signal.

```c
#include "car_logic.h"

LBR_OUTPUT(hottest_brake, "Brakes/HottestC", F32, DEG_C);
LBR_OUTPUT(brake_alarm, "Alarms/BrakeOverheat", BOOL, NONE);

static bool s_hot;

static void brakes_init(lbr_cycle *c)
{
    (void)c;
    s_hot = false; /* every start begins cold */
}

static void brakes_periodic(lbr_cycle *c)
{
    const lbr_f32 temps[] = {lbr_get(c, TEMP_BRAKE_FL), lbr_get(c, TEMP_BRAKE_FR),
                             lbr_get(c, TEMP_BRAKE_BL), lbr_get(c, TEMP_BRAKE_BR)};

    /* One dead thermometer must not hide a hot brake another one sees. */
    lbr_out(c, &hottest_brake, lbr_max_valid(temps, 4, nullptr));
    lbr_out_bool(c, &brake_alarm, lbr_above_any(&s_hot, temps, 4, 300.0f, 270.0f));
}

LBR_TASK(brakes, .rate_hz = 10, .init = brakes_init, .periodic = brakes_periodic);
```

## Adding a task

1. Write it in its own file in `car/logic/` (`#include "car_logic.h"`).
2. Declare it in `car/logic/include/car_logic.h`: `extern const lbr_task brakes;`
3. Add it to the list in `car/logic/tasks.c`; tasks run in that order each tick:
   `const lbr_task_list car_logic = LBR_TASK_LIST(&vehicle, &cvt, &brakes, &oil);`
4. Add the file to `SRCS` in `car/logic/CMakeLists.txt` (the host build picks it up by itself).

`ctest` checks the task list (`test_plans`), and the simulator runs it: add a scenario with
`expect out:<key> ...` checks (see `dev/sim/scenarios/car_logic.sim`).

## Tasks

```c
LBR_TASK(name, .rate_hz = 50, .periodic = fn, .init = optional_fn);
```

| | |
| --- | --- |
| `.rate_hz` | 1, 2, 4, 5, 10, 20, 25, 50, or 100 (divides `LBR_LOGIC_TICK_HZ` = 100) |
| `.periodic(c)` | called every 1/rate seconds, on a grid of the shared clock |
| `.init(c)` | optional, once per start before the first `periodic`: reset the task's state here |
| `.reset(c)` | optional: what the `LOGIC RESET <task>` command does (fuel: zero at a refuel) |

A task must be quick and self-contained: no blocking, no I/O, no hardware. Everything it needs
comes in through `lbr_get` and everything it produces goes out through `lbr_out`. Keep its state
in `static` variables in its file and reset them in `.init`, so a run never starts from an
earlier run's state (`.init` runs at every start: a boot, a replay, a simulated reboot). These rules are also what makes a task replayable from a log
later ([logging](logging.md#replay)).

A task that runs late (its next run was already due) is counted, and it rejoins the grid
instead of running twice. A bad task list (a rate that does not fit, two tasks with one name, no
`periodic`) stops the car logic, never the data path: the Central reports `CONFIG_INVALID`
(argument 1) with the reason in its log.

## Reading signals

```c
lbr_f32  x = lbr_get(c, ENGINE_RPM);      /* any catalog signal, by its catalog name */
lbr_bool b = lbr_get_bool(c, COCKPIT_LINK);
lbr_i32  i = lbr_get_i32(c, GPS_LATITUDE);
```

You get the latest value with its **status** and **age**:

| Status | When |
| --- | --- |
| `LBR_OK` | a fresh, valid value |
| `NOT_FITTED`, `SENSOR_FAULT`, `BUS_ERROR`, ... | the sensor node says why it has no value |
| `NO_DATA` | nothing received yet |
| `STALE` | nothing new for 3 of its frame periods (30 ms for a 100 Hz signal) |
| `NODE_LOST` | its node dropped off the bus |
| `NODE_MISSING` | its node was never heard this session |
| `BAD_MATH` | a NaN came in |

Integer, status, and bool signals read as their numeric value through `lbr_get`.

## Doing math

Work on the `lbr_f32` values directly and the status follows the data:

```c
lbr_f32 ratio = lbr_div(lbr_get(c, ENGINE_RPM), lbr_get(c, CVT_RPM));
```

If either speed is unavailable, `ratio` is unavailable with that reason; if the CVT is not
turning, it is `BAD_MATH` (division by zero). It never becomes a number that looks real. (The
car's `cvt.c` goes one step further: a CVT that is not turning, or a stopped engine, is "no
ratio right now", `NO_DATA`, and a CVT pickup that reads 0 while the car moves is
`SENSOR_FAULT`; see "Pulse inputs" below.) The
helpers (`lbr_add`, `lbr_sub`, `lbr_mul`, `lbr_div`, `lbr_scale`, `lbr_min`, `lbr_max`,
`lbr_abs`, `lbr_clamp`, `lbr_gt`, `lbr_lt`, `lbr_and`, `lbr_or`, `lbr_not`, `lbr_above`,
`lbr_below`, `lbr_lowpass`, and `lbr_max_valid` / `lbr_above_any` for groups of sensors) are in
[values and faults](values-and-faults.md).

### Several sensors of one kind

`lbr_max(a, b)` is unavailable when either input is, which is right for a formula but wrong for
"the hottest of four brakes": one dead thermometer would hide a brake another one sees at
400 C. For a group, use `lbr_max_valid` (the hottest that reads, plus which one is missing) and
`lbr_above_any` (an alarm that is on as soon as a sensor that reads says so, off only when all
of them read and none does, unknown otherwise). A value from part of the group is logged as a
plain valid number (a log value is a number or a reason, not both), so say how complete it is
in a companion output, like `Brakes/HottestComplete` next to `Brakes/HottestC`.

To use a plain number, check first, or say what "unknown" means:

```c
if (lbr_ok(ratio)) { ... ratio.v ... }
float shown = lbr_or_else(ratio, 0.0f);
```

## Pulse inputs

A speed or flow sensor on a pulse input (spark pickup, CVT and wheel speed, fuel flow) cannot
tell "stopped" from "broken": an unplugged sensor reads a valid 0. Car logic checks such inputs
against each other, and only when the contradiction lasts (`CAR_PLAUSIBILITY_S`, 3 s), so a
stall or a moment of disagreement is no fault. The car's checks (`car/logic/car_logic.h`):

| Reading | Contradicted by | Then |
| --- | --- | --- |
| `FUEL_FLOW` 0 | the engine running (`ENGINE_RPM` above 1000) | `Fuel/UsedMl` `SENSOR_FAULT`, `Fuel/UsedComplete` 0, until the flow reads again |
| `CVT_RPM` 0 | the engine above clutch engagement (2600 rpm) and the car moving (GPS above 2 m/s, or a wheel above 60 rpm) | `CVT/Ratio` `SENSOR_FAULT` until the CVT reads again |

Not checked, on purpose: wheel speeds (a wheel locked under braking reads 0, one in the air
spins alone) and the spark pickup (a car rolling with the engine off turns the CVT too).

## State that survives a restart, and resets

Most tasks start cold at every boot. A total that must outlive a reboot or a power cycle of
the Central (the fuel used since the refuel) is saved with `lbr_save` and read back in `.init`
with `lbr_restore`, and a task with a `.reset` hook can be reset by a command:

```c
typedef struct { double used_ml; uint32_t flags; uint32_t reserved; } fuel_keep_t; /* no padding */
static fuel_keep_t s_keep;

static void fuel_init(lbr_cycle *c)
{
    s_keep = (fuel_keep_t){};
    if (lbr_restore(c, &s_keep, sizeof s_keep)) { /* carried over from before the restart */ }
}
static void fuel_reset(lbr_cycle *c) { s_keep = (fuel_keep_t){}; lbr_save(c, &s_keep, sizeof s_keep); }
/* in periodic, after changing it: lbr_save(c, &s_keep, sizeof s_keep); */

LBR_TASK(fuel, .rate_hz = 10, .init = fuel_init, .periodic = fuel_periodic, .reset = fuel_reset);
```

- At most `LBR_LOGIC_KEEP_MAX` (32) bytes per task; task names at most 15 characters (the
  Central keeps each task's state in NVS under its name).
- `lbr_save` only copies (call it every run); the Central writes changed state to flash every
  5 s and at once after a reset, so a power cut loses up to the last 5 s. Treat restored state
  as "known up to then" (fuel marks its total incomplete after a restore).
- A restored struct of a different size (a firmware change) reads as nothing saved.
- The reset command: `LOGIC RESET <task>` on USB, `POST /logic` with body `RESET <task>` on
  WiFi, `logic RESET <task>` in the simulator.
- Both are logged (`KEEP` records), so a replay restores and resets exactly as the Central did.

## Outputs

```c
LBR_OUTPUT(var, "Group/Name", TYPE, UNIT);   /* TYPE: F32 or BOOL; UNIT: a catalog unit */

lbr_out(c, &var, value);                      /* an lbr_f32 */
lbr_out_bool(c, &var, flag);                  /* an lbr_bool */
```

Every write is logged with its status: an unavailable value is logged as unavailable, with the
reason, so the log says *why* a derived value is missing. Keys are `Group/Name`, ASCII, with no
spaces, commas, or quotes, at most 48 characters; group them (`Alarms/...`, `Brakes/...`) so the
dashboard can tree them. Up to 64 outputs; one that cannot be registered (a bad key, too many)
is counted in `outputs_refused`, never written silently wrong.

An output is logged on every write. At 50 Hz that is 750 bytes a second, small next to the raw
bus, but write slow-changing values from slower tasks.

## Where the tasks run

The Central's gateway core feeds every decoded sample to the logic runner (`lbr_logic_offer`),
and a 100 Hz tick (`lbr_gw_core_logic_tick`) runs the tasks that are due. Tasks see the bus as of
that tick. The runner is pure C, so the simulator and the host tests run it exactly as the
Central does.
