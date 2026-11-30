# Adding a sensor driver

Sensor parts are chosen per project as the electronics settle. LBRLib is built so that a new
part touches exactly one driver file and one line in its node's `main.c`.

## How a node is put together

```text
car/catalog.toml                      nodes, signals, frames, slots: declared once
car/nodes/<node>/main/<node>_plan.c   generated from the catalog (pure data; do not edit)
car/nodes/<node>/main/main.c          binds a driver to each slot that has a part
lbrlib/components/lbr_core/sensors/   driver kit + part-independent drivers (pure)
lbrlib/components/lbr_hw/             their ESP32 side (ADC, pulse, GPIO, UART)
lbrlib/components/lbr_node/           runtime: timing, timestamps, seq, CAN, logs, heartbeat
```

Until a slot has a driver it runs the **unconfigured** driver: every channel publishes
`valid = false, NOT_FITTED`, so the dashboard already shows the channel as expected but absent.
With `CONFIG_LBR_SENSOR_SIM=y` unbound slots run the simulator instead (bench only; flagged in
every heartbeat and session config).

## Inputs that need no driver code

Many Baja sensors reach a node as a plain voltage, a pulse train, or a switch, whatever part is
picked. Those are wired by configuration alone: each slot of a node has a menuconfig string
(`CONFIG_LBR_IO_<SLOT>`, under "LBR <node> inputs") with one entry per channel, in the slot's
signal order, separated by `;`. Empty means not fitted.

| Entry | Input | Typical sensors |
| --- | --- | --- |
| `-` | not fitted | |
| `adc gpio=1 mv0=310 v0=0 mv1=2980 v1=100` | ADC1 pin, two-point linear calibration | potentiometers (pedals, shock travel), the AS5600's analog output, a battery divider |
| `adc gpio=2 curve=ntc r25=10000 beta=3950 rpull=10000 vsup=3300` | NTC thermistor to ground with a pull-up | a thermistor (none on the 2027 car) |
| `pulse gpio=4 scale=60 stall_ms=1000` | edge-to-edge frequency x `scale` | engine, CVT, or wheel speed (`scale` = 60 / pulses per rev); fuel flow (`scale` = 60000 / pulses per L gives mL/min) |
| `din gpio=4 active=low pull=up` | debounced switch | a bool signal |
| `din gpio=4,5,18,19` | several pins as a bitmask (bit i = i-th pin) | a bitmask signal |

Pins are checked against the node's chip. Every node of the 2027 car is an ESP32-C5: ADC1 is
GPIO 1..6 and GPIO 15..22 belong to flash and PSRAM. (The classic ESP32 table is still in
LBRLib: ADC1 is GPIO 32..39 there and 34..39 have no internal pulls.)

The 2027 car's io slots: powertrain `speeds` (spark plug pickup behind its conditioning circuit,
CVT hall sensor) and `fuel` (fuel flow pulses); driver_input `inputs` (two pedal pots, the
AS5600 analog output); each corner's `wheel` (wheel speed hall sensor, then the shock pot, calibrated in meters:
`v1=0.25` for 250 mm of travel); the cockpit `battery`.

ADC options: `avg=` samples per reading (default 4), `lo=`/`hi=` electrical window in mV (outside
it the channel reads `SENSOR_FAULT`: open or shorted sensor), `min=`/`max=` physical range
(outside it reads `OUT_OF_RANGE`). Pulse options: `edge=rise|fall`, `pull=up|down|none`. Digital
options: `active=low|high`, `pull=`, `debounce_ms=` (default 10). Full grammar:
`lbrlib/components/lbr_core/include/lbr/sensor_io.h`.

For battery slots, use `CONFIG_LBR_IO_BATTERY` and configure the voltage divider's measured
endpoints as voltage-to-percent values (`mv0/v0` and `mv1/v1`). This is a two-point linear
calibration; it does not model a chemistry-specific discharge curve. The selected pack's voltage
versus state-of-charge curve should be measured or taken from its data sheet before setting these
values. Keep the percent range at 0..100 so CAN encoding and warnings have consistent semantics.

The spec is the channel's calibration: it is recorded verbatim in every session config
(`sensor.<n>.params=`) and changes the config CRC. A spec that does not parse (wrong channel
count, a pin used twice, an ADC2 pin, a pull-up on an input-only pin, an `adc` entry on a bool
signal, ...) fails that slot's init, so it reports `SENSOR_INIT_FAIL` and `SENSOR_FAULT` instead of
looking not fitted; the reason is in the node's log output.

Limits of the on-chip ADC: about 150..2450 mV is its accurate range at 12 dB attenuation, so
divide 5 V sensors down; and it is too noisy for strain gauges.

**GPS** (on the `central` node) works with any module that outputs NMEA 0183: set `CONFIG_LBR_GPS_RX_GPIO`
(and baud). GGA, RMC, and GSA from any talker are used; bad checksums are counted and ignored, a
quiet receiver reads `NO_DATA` after 2 s, position needs a 2D fix, altitude a 3D fix, and UTC an
active RMC. With `CONFIG_LBR_GPS_UBLOX_CONFIG` (default) the Central sets a u-blox M10 up at
every boot (UBX-CFG-VALSET to RAM and BBR: `CONFIG_LBR_GPS_BAUD`, default 115200; 10 Hz;
GGA/RMC/GSA on, GSV/GLL/VTG off), sending at 9600 and at the target baud. A receiver that
ignores UBX is used at 9600, and the setup repeats whenever NMEA stops for 3 s. It needs the
GPS TX pin (`CONFIG_LBR_GPS_TX_GPIO`) wired to the receiver's RX, so the MAX-M10S does not need
V_BCKP to keep its settings (V_BCKP only shortens re-acquisition).

## Part drivers

Bound in each node's `main.c`; pins and settings in menuconfig ([`hardware.md`](hardware.md)).
None has run on hardware yet.

| Part | Node, slot | Driver | Notes |
| --- | --- | --- | --- |
| ISM330DHCX | corner `imu` | `lbr_ism330dhcx` | SPI mode 3, 8 MHz; +/-16 g and +/-2000 dps at 208 Hz; accel X/Y/Z m/s^2 then gyro X/Y/Z rad/s, sensor axes. `NO_DATA` for 35 ms after start and when a sensor has no new sample; restarts the part after 20 empty or failed reads. Rates above 1877 deg/s exceed the CAN field (`OUT_OF_RANGE`) |
| MLX90614 | corner `brake`, powertrain `cvt` | `lbr_mlx90614` | SMBus 100 kHz, address 0x5A by default; object temperature Tobj1 in deg C, PEC checked; error flag = `SENSOR_FAULT`; below -70.01 C or at the 382.19 C saturation code = `OUT_OF_RANGE`; `NO_DATA` for 250 ms after start. Set the emissivity on the bench before fitting (EEPROM 0x04, factory 1.0 = 0xFFFF, value = round(65535 x e), Melexis' emissivity application note): the firmware never writes the EEPROM and logs the value it reads at start. 3 V version (MLX90614Bxx), narrow field of view |
| BNO085 | central `chassis` | `lbr_bno085` | SH-2 over I2C, 400 kHz, address 0x4A; accelerometer, calibrated gyroscope, and rotation vector (or the game rotation vector, menuconfig) at 100 Hz, sensor axes. The quaternion reads `NOT_CALIBRATED` while the hub marks it unreliable; a report older than 30 ms reads `NO_DATA`. Wire H_INTN. Confirm its axes against the car during calibration |
| ADS131M08 | stress `stress` | `lbr_ads131m08` | SPI mode 1, 4 MHz, 8.192 MHz CLKIN; 250 SPS (OSR 16384, high resolution), each 100 Hz sample its newest conversion; frame CRC checked (`BUS_ERROR`), no new conversion = `NO_DATA`, clipped input = `OUT_OF_RANGE` |

**Strain (ADS131M08).** Set in menuconfig under "LBR stress node: ADS131M08 strain ADC": PGA
gain (default 32, full scale +/-1.2 V / gain), bridge type (quarter k = 4 default, half k = 2,
full k = 1), excitation in mV as measured on the board (default 3300), gauge factor x 1000
(default 2000), and zero offsets: 8 comma-separated input-referred microvolt values, channels
1..8. Strain is microstrain = 1e6 x k x ((V_in - zero) / V_exc) / GF (linearized: the
quarter-bridge nonlinearity is about 0.1 % per 1000 microstrain; lead resistance is not
compensated). While the zero offsets are empty, values go out relative to 0 V and the heartbeat
shows the slot uncalibrated. To zero a channel, record its unloaded reading and set
zero_uv = microstrain x excitation_mV x GF / (1000 x k). A malformed zero setting puts the node in
`CONFIG_INVALID`. The settings are recorded in every session (`sensor.0.params`). At gain 32,
3.3 V excitation, and GF 2 a quarter bridge clips at about +/-22700 microstrain. The 250 SPS
filter read at 100 Hz lets content from about 50 to 125 Hz alias: an RC anti-alias filter on
the inputs helps.

## Writing a driver

A part with its own protocol (an IMU, a strain amplifier, a thermocouple converter) needs a
driver: an `lbr_driver` table with `start()` and `read()` on a state struct, bound in the node's
`main.c` with `lbr_bind(n, SLOT, &driver, &state)`. The full guide, with an example, is
[`lbrlib/docs/drivers.md`](../lbrlib/docs/drivers.md).

## Rules every driver follows

- **Units:** report the catalog unit for each signal (`catalog.json`), converted from raw
  counts in the driver. Calibration constants come from config, not from code.
- **Sensor frame:** report values in the part's own axes. Mounting transforms are session
  metadata applied by the dashboard.
- **No fake zeros:** a channel without a fresh, trustworthy value is `valid = false` with the
  right reason (`NO_DATA`, `OUT_OF_RANGE`, `NOT_CALIBRATED`, `BUS_ERROR`, ...).
- **Bounded time:** `read()` must finish well inside one sample period. Never block on a bus.
  Missed periods are counted by the runtime as overruns.
- **Pins from Kconfig:** no hard-coded GPIO. Add `CONFIG_LBR_<NODE>_<FUNC>_GPIO` settings
  defaulting to `-1` and refuse to start while unset (see `docs/hardware.md`).

## Changing rates or channels

A slot's rate must equal the rate of the CAN frame its signals travel in, and every field of
that frame must come from the same slot (each sample is published exactly once, nothing is
decimated). Rates, channels, slots, and frames are all declared once, in
[`car/catalog.toml`](../car/catalog.toml) (with DAQ-WIRING.md section 7); a new signal is one
line in its frame. Regenerate and test:

```sh
python3 lbrlib/tools/lbrgen.py car/catalog.toml     # checks the layout, writes plans and tables
ctest --test-dir build-dev                         # test_plans: every plan, producer, bus budget
```

`lbrgen.py` refuses a catalog with a clear message (duplicate id, fields that do not fit the
frame, a slot no frame fills, ...); `test_plans` then checks every plan against the table, that
every frame has a producer, and the whole bus against its 50 % ceiling. A catalog change is a
protocol change: `cmake --build build-dev --target fixtures` and a matching update in the
dashboard app.
