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
| `adc gpio=1 mv0=310 v0=0 mv1=2980 v1=100` | ADC1 pin, two-point linear calibration | potentiometers (pedals), the AS5600's analog output, a battery divider |
| `adc gpio=2 curve=ntc r25=10000 beta=3950 rpull=10000 vsup=3300` | NTC thermistor to ground with a pull-up | a thermistor (none on the 2027 car) |
| `pulse gpio=4 scale=60 stall_ms=1000` | edge-to-edge frequency x `scale`, behind a 500 ns glitch filter | engine, CVT, or wheel speed (`scale` = 60 / pulses per rev); fuel flow (`scale` = 60000 / pulses per L gives mL/min) |
| `din gpio=4 active=low pull=up` | debounced switch | a bool signal |
| `din gpio=4,5,8,9` | several pins as a bitmask (bit i = i-th pin) | a bitmask signal |

**Pin rules.** Every pin, in an input spec or a menuconfig pin setting, is checked against the
node's chip before anything drives it (`lbr/pins.h`; `lbr_pin_ok` in `lbr/board.h`). Every node
of the 2027 car is an ESP32-C5-WROOM-1 (N8R8 / N16R8), which brings out GPIO 0..14 and 23..28
(ESP32-C5-WROOM-1 datasheet v1.3, Table 3-1):

- GPIO 15..22 belong to the module's flash and PSRAM (15 is the PSRAM chip select on R8
  modules): refused.
- GPIO 13/14 are USB D-/D+: refused while the app uses USB-Serial-JTAG (the console or the USB
  link; every 2027 board has its USB-C there for the first flash).
- GPIO 29 and up do not exist on the C5 (menuconfig stops at 28).
- Strapping pins, sampled at reset: GPIO 2, 3, 7, 25, 26, 27, 28 (ESP32-C5 datasheet v1.5,
  section 3). Allowed with a warning in the log: the circuit must not pull them away from their
  boot level while the board resets (27 must be high, 28 low means download mode).
- GPIO 11 is U0TXD: the ROM prints on it at every reset. Allowed, but the CAN TX pin there gets
  a warning (it would put noise on the bus at every boot).
- ADC inputs: ADC1 only, GPIO 1..6.

A refused pin stops that part, bus, or link from starting (the slot reports `SENSOR_FAULT` with a
`SENSOR_INIT_FAIL` fault, CAN reports `CAN_PINS_UNSET`) and says which pin and why in the log.
The ESP32-S3 bench and pit boards use the S3 table (26..32 flash and PSRAM, 33..37 too with
octal parts, USB 19/20, strapping 0, 3, 45, 46). The classic ESP32 table is still in LBRLib
(ADC1 on GPIO 32..39, 34..39 input only).

The 2027 car's io slots: powertrain `speeds` (spark plug pickup behind its conditioning circuit,
CVT hall sensor) and `fuel` (fuel flow pulses); driver_input `inputs` (two pedal pots, the
AS5600 analog output); each corner's `wheel` (wheel speed hall sensor); the cockpit `battery`.

ADC options: `avg=` samples per reading (default 4), `lo=`/`hi=` electrical window in mV (outside
it the channel reads `SENSOR_FAULT`: open or shorted sensor), `min=`/`max=` physical range
(outside it reads `OUT_OF_RANGE`). Pulse options: `edge=rise|fall`, `pull=up|down|none`,
`filter_ns=` (below). Digital options: `active=low|high`, `pull=`, `debounce_ms=` (default 10).
Full grammar: `lbrlib/components/lbr_core/include/lbr/sensor_io.h`.

**Pulse glitch filter.** Every pulse input sits behind a hardware glitch filter: a level counts
only once it has held for `filter_ns` (default 500 ns, 0 = off, at most 800 ns). On the ESP32-C5
it is one of the chip's 8 flex glitch filters (64 cycles of its 80 MHz clock at most, ESP-IDF
`gpio_new_flex_glitch_filter`), so spikes the ignition couples into a pickup line never reach the
edge counter. The fastest real pulses on the car are far longer: a spark pickup at 4000 rpm is
67 Hz, a hall sensor on the CVT or a wheel a few hundred Hz, a fuel flow sensor a few kHz, so
even a 50 % duty pulse lasts about 100 us or more, 200 times the default window. A node can
have at most 8 filtered pulse inputs; a spec beyond that fails the slot's init.

**AS5600 steering sensor.** Program its output stage to the reduced analog range (CONF register
OUTS = 01: 10..90 % of VDD) and fit a pull-down on the ADC input: a working sensor then never
reads below about 330 mV or above about 2970 mV, so `lo=200 hi=3100` turns a broken wire or a
short into `SENSOR_FAULT` instead of a plausible steering angle.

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

Limits of the on-chip ADC: at 12 dB attenuation (ATTEN3, what LBRLib uses) the ESP32-C5 measures
0..3300 mV with a total error of +/-15 mV after calibration (ESP32-C5 datasheet v1.5, Table
5-6), so divide 5 V sensors down; and it is too noisy for strain gauges.

**GPS** (on the `central` node) works with any module that outputs NMEA 0183: set `CONFIG_LBR_GPS_RX_GPIO`
(and baud). GGA, RMC, and GSA from any talker are used; bad checksums are counted and ignored, a
quiet receiver reads `NO_DATA` after 2 s, position needs a 2D fix, altitude a 3D fix, and UTC an
active RMC. With `CONFIG_LBR_GPS_UBLOX_CONFIG` (default) the Central sets a u-blox M10 up at
every boot (UBX-CFG-VALSET to RAM and BBR: `CONFIG_LBR_GPS_BAUD`, default 115200; 10 Hz;
GGA/RMC/GSA on, GSV/GLL/VTG off), sending at 9600 and at the target baud. A receiver that
ignores UBX is used at 9600, and the setup repeats whenever NMEA stops for 3 s. It needs the
GPS TX pin (`CONFIG_LBR_GPS_TX_GPIO`) wired to the receiver's RX, so the MAX-M10S does not need
V_BCKP to keep its settings (V_BCKP only shortens re-acquisition). The setup is two VALSETs: first
the signals, GPS + SBAS + QZSS + Galileo with BeiDou and GLONASS off (the MAX-M10S reaches 10 Hz
only with GPS + Galileo; with its default BeiDou B1I it manages 3 Hz, data sheet UBX-20035208
Table 2), then, once that is acknowledged and the 0.5 s GNSS restart is over (u-blox M10 SPG 5.10
interface description 4.9.21), the rate, baud, and messages. Every UBX-ACK-NAK is logged as an
error and shows the GPS slot uncalibrated in the heartbeat; a refused signal setup drops the rate
to 2 Hz. The settings are in the session config (`sensor.<i>.params`).

## Part drivers

Bound in each node's `main.c`; pins and settings in menuconfig ([`hardware.md`](hardware.md)).
None has run on hardware yet.

| Part | Node, slot | Driver | Notes |
| --- | --- | --- | --- |
| ISM330DHCX | corner `imu` | `lbr_ism330dhcx` | SPI mode 3, 8 MHz; +/-16 g and +/-2000 dps at 416 Hz, low-pass filtered in the part below the 100 Hz slot's 50 Hz Nyquist rate: accelerometer LPF2 at ODR/10 = 41.6 Hz, gyroscope LPF1 at 48 Hz (DS13012 Tables 58 and 61), so vibration above 50 Hz does not alias; accel X/Y/Z m/s^2 then gyro X/Y/Z rad/s, sensor axes. `NO_DATA` for 60 ms after start (turn-on and filter settling) and when a sensor has no new sample; restarts the part after 20 empty or failed reads. Rates above 1877 deg/s exceed the CAN field (`OUT_OF_RANGE`) |
| MLX90614 | corner `brake`, powertrain `cvt` | `lbr_mlx90614` | SMBus 100 kHz, address 0x5A by default; object temperature Tobj1 in deg C, PEC checked; error flag = `SENSOR_FAULT`; below -70.01 C or at the 382.19 C saturation code = `OUT_OF_RANGE`; `NO_DATA` for 250 ms after start. Set the emissivity on the bench before fitting (EEPROM 0x04, factory 1.0 = 0xFFFF, value = round(65535 x e), Melexis' emissivity application note): the firmware never writes the EEPROM; it reads the value at boot into the session config (`sensor.<i>.params`, e.g. `mlx90614 emissivity=0.950`; the factory value shows as `emissivity=1.000 (factory)` with a warning in the log). 3 V version (MLX90614Bxx), narrow field of view |
| BNO085 | central `chassis` | `lbr_bno085` | SH-2 over I2C, 400 kHz, address 0x4A; accelerometer, calibrated gyroscope, and game rotation vector (no magnetometer: the default, the steel frame disturbs it) or rotation vector (menuconfig) at 100 Hz, sensor axes; the choice is in the session config. H_INTN is required (the IMU does not start without it, so a read never waits on an idle hub). The game rotation vector reads `NOT_CALIBRATED` while the hub marks it unreliable; the magnetometer rotation vector's status is the heading's accuracy only, so it never blanks the quaternion and shows in the heartbeat's calibration flag instead; a report older than 30 ms reads `NO_DATA`. Confirm its axes against the car during calibration |
| ADS131M08 | stress `stress` | `lbr_ads131m08` | SPI mode 1, 4 MHz, 8.192 MHz CLKIN; 250 SPS (OSR 16384, high resolution); a collector task reads every conversion and each 100 Hz sample is the mean of the 2 or 3 since the last one (a 10 ms boxcar, nulls at 100, 200, ... Hz); frame CRC checked (dropped and counted; `BUS_ERROR` if a window got nothing else), no new conversion = `NO_DATA`, a clipped conversion in the window = `OUT_OF_RANGE` |

**Strain (ADS131M08).** Set in menuconfig under "LBR stress node: ADS131M08 strain ADC": PGA
gain (default 32, full scale +/-1.2 V / gain), bridge type (quarter k = 4 default, half k = 2,
full k = 1), excitation in mV as measured on the board (default 2500), gauge factor x 1000
(default 2000), and zero offsets: 8 comma-separated input-referred microvolt values, channels
1..8. Strain is microstrain = 1e6 x k x ((V_in - zero) / V_exc) / GF (linearized: the
quarter-bridge nonlinearity is about 0.1 % per 1000 microstrain; lead resistance is not
compensated). While the zero offsets are empty, values go out relative to 0 V and the heartbeat
shows the slot uncalibrated. To zero a channel, record its unloaded reading and set
zero_uv = microstrain x excitation_mV x GF / (1000 x k). A malformed zero setting puts the node in
`CONFIG_INVALID`. The settings are recorded in every session (`sensor.0.params`). At gains of 8
and above the ADS131M08's inputs must stay at or below AVDD - 1.8 V = 1.5 V (datasheet SBAS950B
6.3) and a bridge sits at half its excitation, so the driver refuses to start (`SENSOR_FAULT`,
the reason in the log and as `config_error=` in `sensor.0.params`) when the gain is 8 or more and
the excitation above 3000 mV: lower the excitation or the gain. At gain 32, 2.5 V excitation,
and GF 2 a quarter bridge clips at about +/-30000 microstrain. Averaging each 10 ms window
removes most of what would alias from 50..125 Hz (and all of 100 Hz); an RC anti-alias filter on
the inputs still helps against content near 250 Hz.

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
