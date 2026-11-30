# CAN ID map

Part of protocol version 6. Keep synchronized with the dashboard app and every node's firmware.
The map is the one in [`DAQ-WIRING.md`](../DAQ-WIRING.md) section 7; this file adds the bit-level
rules. The data frames are a schema declared in [`car/catalog.toml`](../car/catalog.toml) (the tables
below are generated from it by `lbrlib/tools/lbrgen.py`), exported as the `frames` table of
`dev/tests/fixtures/catalog.json` and folded into the catalog hash; the codec is
`lbrlib/components/lbr_base/include/lbr/can.h`; `dev/tests/fixtures/can_capture.*` is the byte-level
reference.

## Frames

Every LBR frame is a **classic CAN data frame with an 11-bit standard id**. Lower ids win
arbitration, so the map is ordered by priority: time and commands, events, driver inputs,
powertrain, IMUs, stress, temperatures, Central data, heartbeats, health detail. Every id has
exactly one transmitter, as classic CAN requires, so the sender of a frame follows from its id
(`lbr_can_sender`). Extended-id and remote frames are not LBR traffic; receivers count and ignore
them (`rx_foreign`).

| Id | Sender | Frame | Rate | dlc |
| --- | --- | --- | ---: | ---: |
| 0x001 | Central | `TIME_SYNC` | 10 Hz | 8 |
| 0x002 | Central | `TIME_FOLLOW_UP` | 10 Hz | 8 |
| 0x010 | Central | `COMMAND` | on event | 8 |
| 0x011 | Central | `UPDATE_CTRL` | parked only | 8 |
| 0x012 | Central | `UPDATE_DATA` | parked only | 8 |
| 0x020 + n | node n (1..10) | `EVENT` / `FAULT` | on event | 8 |
| 0x030 + n | node n (1..10) | `UPDATE_STATUS` | parked only | 8 |
| 0x100 .. 0x60A | per table | data frames (below) | per table | per table |
| 0x700 + n | node n | `HEARTBEAT` | 1 Hz | 2 |
| 0x700 + 16 n + p | node n | `HEALTH` page p (0..11) | 1 Hz | 8 |

### Node ids

Ids 1..10 are the CAN nodes and match DAQ-WIRING's "CAN node N" (1 and 4 are retired). The
cockpit (0x0B) is the only node off the bus; it never transmits on CAN.

<!-- lbrgen:nodes -->
| Id | Node | Board | Link | What it does |
| --- | --- | --- | --- | --- |
| 0x02 | `powertrain` | ESP32-C5-WROOM-1-N8R8 | CAN | Powertrain Controller: engine speed, CVT speed, CVT temperature, fuel flow |
| 0x03 | `driver_input` | ESP32-C5-WROOM-1-N8R8 | CAN | Driver Input Controller (the Driver Inputs PCB on CAN): brake pedal, gas pedal, steering angle |
| 0x05 | `stress` | ESP32-C5-WROOM-1-N8R8 | CAN | Stress Controller: strain gauges 1..8 |
| 0x06 | `central` | ESP32-C5-WROOM-1-N16R8 | CAN, pit/cockpit WiFi access point, LoRa, USB, BLE | Central Controller: logger, time master, chassis IMU, GPS, LoRa, cockpit link |
| 0x07 | `corner_fl` | ESP32-C5-WROOM-1-N8R8 | CAN | FL wheel hub: suspension IMU, wheel speed, brake temperature |
| 0x08 | `corner_fr` | ESP32-C5-WROOM-1-N8R8 | CAN | FR wheel hub: suspension IMU, wheel speed, brake temperature |
| 0x09 | `corner_bl` | ESP32-C5-WROOM-1-N8R8 | CAN | BL wheel hub: suspension IMU, wheel speed, brake temperature |
| 0x0A | `corner_br` | ESP32-C5-WROOM-1-N8R8 | CAN | BR wheel hub: suspension IMU, wheel speed, brake temperature |
| 0x0B | `cockpit` | ESP32-C5-WROOM-1-N8R8 | WiFi to the Central | Cockpit Controller (the Cockpit PCB): the driver's display, over WiFi, own battery |
<!-- /lbrgen:nodes -->

## Data frames

The sender of a data frame is also the node that takes its samples.

<!-- lbrgen:frames -->
| Id | Frame | Sender | Rate | dlc | Fields (byte: signal encoding x scale unit) | Counter |
| --- | --- | --- | ---: | ---: | --- | --- |
| 0x100 | `DRIVER_INPUTS` | driver_input | 100 | 8 | 0: BRAKE_PEDAL i16 x 0.01 %, 2: GAS_PEDAL i16 x 0.01 %, 4: STEERING_ANGLE i16 x 0.1 deg | 6 |
| 0x200 | `POWERTRAIN_SPEEDS` | powertrain | 100 | 8 | 0: ENGINE_RPM u16 rpm, 2: CVT_RPM u16 rpm | 6 |
| 0x202 | `FUEL_FLOW` | powertrain | 10 | 8 | 0: FUEL_FLOW u16 x 0.01 mL/min | 6 |
| 0x300 | `IMU_FL_ACCEL` | corner_fl | 100 | 8 | 0: IMU_FL_ACCEL_X i16 x 0.01 m/s^2, 2: IMU_FL_ACCEL_Y i16 x 0.01 m/s^2, 4: IMU_FL_ACCEL_Z i16 x 0.01 m/s^2 | 6 |
| 0x301 | `IMU_FL_GYRO` | corner_fl | 100 | 8 | 0: IMU_FL_GYRO_X i16 x 0.001 rad/s, 2: IMU_FL_GYRO_Y i16 x 0.001 rad/s, 4: IMU_FL_GYRO_Z i16 x 0.001 rad/s | 6 |
| 0x302 | `IMU_FR_ACCEL` | corner_fr | 100 | 8 | 0: IMU_FR_ACCEL_X i16 x 0.01 m/s^2, 2: IMU_FR_ACCEL_Y i16 x 0.01 m/s^2, 4: IMU_FR_ACCEL_Z i16 x 0.01 m/s^2 | 6 |
| 0x303 | `IMU_FR_GYRO` | corner_fr | 100 | 8 | 0: IMU_FR_GYRO_X i16 x 0.001 rad/s, 2: IMU_FR_GYRO_Y i16 x 0.001 rad/s, 4: IMU_FR_GYRO_Z i16 x 0.001 rad/s | 6 |
| 0x304 | `IMU_BL_ACCEL` | corner_bl | 100 | 8 | 0: IMU_BL_ACCEL_X i16 x 0.01 m/s^2, 2: IMU_BL_ACCEL_Y i16 x 0.01 m/s^2, 4: IMU_BL_ACCEL_Z i16 x 0.01 m/s^2 | 6 |
| 0x305 | `IMU_BL_GYRO` | corner_bl | 100 | 8 | 0: IMU_BL_GYRO_X i16 x 0.001 rad/s, 2: IMU_BL_GYRO_Y i16 x 0.001 rad/s, 4: IMU_BL_GYRO_Z i16 x 0.001 rad/s | 6 |
| 0x306 | `IMU_BR_ACCEL` | corner_br | 100 | 8 | 0: IMU_BR_ACCEL_X i16 x 0.01 m/s^2, 2: IMU_BR_ACCEL_Y i16 x 0.01 m/s^2, 4: IMU_BR_ACCEL_Z i16 x 0.01 m/s^2 | 6 |
| 0x307 | `IMU_BR_GYRO` | corner_br | 100 | 8 | 0: IMU_BR_GYRO_X i16 x 0.001 rad/s, 2: IMU_BR_GYRO_Y i16 x 0.001 rad/s, 4: IMU_BR_GYRO_Z i16 x 0.001 rad/s | 6 |
| 0x308 | `IMU_CH_ACCEL` | central | 100 | 8 | 0: IMU_CH_ACCEL_X i16 x 0.01 m/s^2, 2: IMU_CH_ACCEL_Y i16 x 0.01 m/s^2, 4: IMU_CH_ACCEL_Z i16 x 0.01 m/s^2 | 6 |
| 0x309 | `IMU_CH_GYRO` | central | 100 | 8 | 0: IMU_CH_GYRO_X i16 x 0.001 rad/s, 2: IMU_CH_GYRO_Y i16 x 0.001 rad/s, 4: IMU_CH_GYRO_Z i16 x 0.001 rad/s | 6 |
| 0x30E | `CHASSIS_ORIENTATION` | central | 100 | 8 | 0: CHASSIS_QUAT_W i16 x 6.10352e-05, 2: CHASSIS_QUAT_X i16 x 6.10352e-05, 4: CHASSIS_QUAT_Y i16 x 6.10352e-05, 6: CHASSIS_QUAT_Z i16 x 6.10352e-05 | - |
| 0x310 | `WHEEL_FL` | corner_fl | 100 | 8 | 0: WHEEL_SPEED_FL u16 rpm | 6 |
| 0x311 | `WHEEL_FR` | corner_fr | 100 | 8 | 0: WHEEL_SPEED_FR u16 rpm | 6 |
| 0x312 | `WHEEL_BL` | corner_bl | 100 | 8 | 0: WHEEL_SPEED_BL u16 rpm | 6 |
| 0x313 | `WHEEL_BR` | corner_br | 100 | 8 | 0: WHEEL_SPEED_BR u16 rpm | 6 |
| 0x400 | `STRESS_1_3` | stress | 100 | 8 | 0: STRESS_1 i16 ue, 2: STRESS_2 i16 ue, 4: STRESS_3 i16 ue | 6 |
| 0x401 | `STRESS_4_6` | stress | 100 | 8 | 0: STRESS_4 i16 ue, 2: STRESS_5 i16 ue, 4: STRESS_6 i16 ue | 6 |
| 0x402 | `STRESS_7_8` | stress | 100 | 8 | 0: STRESS_7 i16 ue, 2: STRESS_8 i16 ue | 6 |
| 0x502 | `CVT_TEMP` | powertrain | 10 | 8 | 0: TEMP_CVT i16 x 0.1 degC | 6 |
| 0x503 | `BRAKE_TEMP_FL` | corner_fl | 10 | 8 | 0: TEMP_BRAKE_FL i16 x 0.1 degC | 6 |
| 0x504 | `BRAKE_TEMP_FR` | corner_fr | 10 | 8 | 0: TEMP_BRAKE_FR i16 x 0.1 degC | 6 |
| 0x505 | `BRAKE_TEMP_BL` | corner_bl | 10 | 8 | 0: TEMP_BRAKE_BL i16 x 0.1 degC | 6 |
| 0x506 | `BRAKE_TEMP_BR` | corner_br | 10 | 8 | 0: TEMP_BRAKE_BR i16 x 0.1 degC | 6 |
| 0x600 | `GPS_POSITION` | central | 10 | 8 | 0: GPS_LATITUDE i32 deg*1e-7, 4: GPS_LONGITUDE i32 deg*1e-7 | - |
| 0x601 | `GPS_MOTION` | central | 10 | 8 | 0: GPS_SPEED u16 x 0.01 m/s, 2: GPS_COURSE u16 x 0.01 deg, 4: GPS_ALTITUDE i16 x 0.1 m | 6 |
| 0x602 | `GPS_STATUS` | central | 10 | 8 | 0: GPS_UTC u32 unix_s, 4: GPS_FIX u8, 5: GPS_SATELLITES u8 count, 6: GPS_HDOP u16 x 0.01 | - |
| 0x60A | `COCKPIT_STATUS` | central | 1 | 8 | 0: COCKPIT_BATTERY u8 %, 1: COCKPIT_LINK u8 | 6 |
<!-- /lbrgen:frames -->

Scales marked TBD in DAQ-WIRING (pedals, steering, fuel, IMU, stress) are provisional until parts
are chosen. A scale change is a change to `car/catalog.toml`: the catalog hash moves, the fixtures are
regenerated, and the dashboard app updates in step. Every signal travels in exactly one frame, and
every field of a frame comes from one acquisition slot sampled at the frame's rate, so each
sample is published exactly once (checked by `test_plans`).

### Field encodings and unavailable values

Multi-byte values are little-endian. Physical value = raw x scale for `f32` signals; integer
signals travel unscaled.

| Encoding | Valid raw range | Reserved: unavailable, reason = raw - base |
| --- | --- | --- |
| `i16` | -32760 .. 32767 | base -32768 (-32768 .. -32761) |
| `u16` | 0 .. 65527 | base 0xFFF8 |
| `u8` | 0 .. 247 | base 0xF8 |
| `i32` | INT32_MIN + 8 .. INT32_MAX | base INT32_MIN |
| `u32` | 0 .. 0xFFFFFFF7 | base 0xFFFFFFF8 |

Reasons: 0 `UNSPECIFIED`, 1 `NOT_FITTED`, 2 `NO_DATA`, 3 `SENSOR_FAULT`, 4 `OUT_OF_RANGE`,
5 `NOT_CALIBRATED`, 6 `BUS_ERROR`. A valid reading that does not fit its field (or NaN) goes out as
`OUT_OF_RANGE` and is counted in the sender's `rejected_count`. A missing value is never a zero.

### Time grid and sample counter

Every node samples each slot on a grid of the shared clock: sample k of a stream is taken at
shared time k x period (period = 1000000 / rate us), and the platform wakes the slot at each grid
point. The frame's counter is k mod 65536.

- **Frames with a counter:** the receiver takes the k nearest its own receive time with those low
  16 bits (`lbr_can_grid_index`); the sample time is k x period, exact while delivery takes under
  32768 periods (5.5 minutes at 100 Hz). Gaps in k are lost samples, within one timeline of
  the sender's clock: a node's `BOOT`, `TIME_SYNCED` (first sync, new epoch), or `TIME_STEP`
  event, and its first synced frames, start a new one, across which k jumps without a loss
  ([`protocol.md`](protocol.md) "Counting sample gaps" says exactly when a reader restarts).
- **Frames without a counter** (only frames whose fields fill all 8 bytes: the chassis orientation
  quaternion at 100 Hz, GPS position/status at 10 Hz): stamped at the last grid point at or before
  reception, which holds while the frame is delivered within one period (10 ms / 100 ms). Their
  seq is inferred (`seq_inferred`) and per-sample gaps cannot be detected; losses show in the
  sender's heartbeat counters. Every other frame carries a counter (protocol v5; the decision is
  in DAQ-WIRING.md).

### Synced or not

A frame alone does not say whether its sender's clock was on the shared base. Readers track it
(`lbr_bus_decoder_t`, and the same rules in `dev/tools/lbr_decode.py`):

- a node is synced while its latest heartbeat lacks `NOT_SYNCED`;
- the Central is always synced (it is the time master);
- nothing heard yet means not synced;
- a node's `BOOT` event clears its synced state until its next heartbeat says so again, so frames
  from a rebooted node, stamped on its fresh local clock, are not labelled synced by a heartbeat
  sent before the reboot (`BOOT` is a node's first frame after every start);
- `NODE_LOST` / `NODE_FOUND` (the Central's view of a node going quiet and coming back) do not
  change it: a node unplugged from the bus keeps its disciplined clock, so the backlog it sends
  when plugged back in was sampled on the shared base and is labelled synced. (Until protocol 6's
  2026-11-30 revision these events cleared it too, labelling such a backlog `synced = 0`.)

Ids above 0x7FF (11 bits) are never LBR frames, whatever their low bits.

## System frames

| Id | Frame | Payload |
| --- | --- | --- |
| 0x001 | `TIME_SYNC` | 0..3 uint32 ms since the Central booted (coarse, for simple listeners), 4 seq, 5..6 epoch, 7 reserved (0) |
| 0x002 | `TIME_FOLLOW_UP` | 0 seq, 1..7 uint56: shared time (us) at which `TIME_SYNC` seq finished transmitting |
| 0x010 | `COMMAND` | 0 code, 1..7 args. 0x01 `SESSION_START` (args 0..3: Central boot count), 0x02 `SESSION_STOP`, 0x03 `MARK` |
| 0x020 + n | `EVENT` / `FAULT` | 0..1 code, 2..3 arg, 4: bit 0 fault, bit 1 synced, bits 2..7 seq (6 bits, per node), 5..7 low 24 bits of the event time (us) |
| 0x700 + n | `HEARTBEAT` | 0 state (`lbr_node_state_t`), 1 error flags (below) |
| 0x700 + 16 n + p | `HEALTH` | one 8-byte health page (`docs/protocol.md`) |

The event time is rebuilt from the receiver's clock (`lbr_can_unwrap_time`), exact within
+/- 8.38 s. Sensor nodes ignore commands except to count and log them today.

Heartbeats (0x701 .. 0x70A) and health pages share the 0x7xx block: a health id's node is
`(id - 0x700) >> 4`, which is never 0, so the two never overlap. Room is left for 15 CAN nodes
and 16 pages each.

Heartbeat error flags: bit 0 `NOT_SYNCED`, bit 1 `SENSOR` (a slot faulted or uncalibrated), bit 2
`CAN` (error passive, not running, or a bus-off since the last heartbeat), bit 3 `CONFIG`, bit 4
`STORAGE` (an expected log is not being written), bit 5 `SIM` (simulated data), bit 6 `LOSS`
(samples, frames, or records lost since the last heartbeat), bit 7 `LINK` (the Central: the
cockpit's WiFi link is down).

Sensor nodes program their TWAI filter to ids 0x000..0x01F: they only receive the Central's time
sync, commands, and firmware updates. The Central receives everything.

## Firmware update

Sensor nodes are updated over the bus, through the Central, with the car parked
([`deploying.md`](deploying.md) is the operator guide; the code is `lbrlib/components/update`). The
laptop drives every step over the Central's USB link (`UPD` lines); the Central relays each one and
waits for the node's answer. Update traffic is logged like any other frame.

| Id | Frame | Payload |
| --- | --- | --- |
| 0x011 | `UPDATE_CTRL` | 0 op, 1 target node (0xFF = all, for `ACTIVATE` and `ABORT` only), 2..7 args |
| 0x012 | `UPDATE_DATA` | 0 low 8 bits of frame index k, 1..7 image bytes 7k .. 7k+6 (zero padded after the last byte) |
| 0x030 + n | `UPDATE_STATUS` | 0 op answered, 1 result, 2 state, 3..7: for `INFO` 3 = 1 if the running image is not yet confirmed, 4..7 first 4 bytes of its SHA-256 (big endian); otherwise 3..5 next frame k expected (u24), 6 update protocol version (1), 7 = 0 |

Ops: 1 `BEGIN` (args 0..2 image size u24), 2 `QUERY`, 3 `END` (args 0..3 CRC-32 of the image),
4 `ACTIVATE`, 5 `ABORT`, 6 `INFO`. States: 0 `IDLE`, 1 `RECEIVING`, 2 `STAGED`. Results: 0 `OK`,
1 `ERR_STATE`, 2 `ERR_SIZE`, 3 `ERR_LENGTH`, 4 `ERR_CRC`, 5 `ERR_IMAGE`, 6 `ERR_WRONG_FW`,
7 `ERR_FLASH`, 8 `ERR_NO_SLOT`, 9 `ERR_OP`. All of these are exported in `catalog.json`
(`can_ids`, `update`).

- `BEGIN` opens the node's spare OTA slot (the running firmware is never touched). Data frames
  follow in order of k; after each burst the Central sends `QUERY`, and the answer's `next` is where
  the next burst starts. A node that sees a frame out of sequence (its receive queue overflowed)
  ignores data until that `QUERY`, so a resend always starts at the first missing byte.
- `END` checks the CRC-32, then the image itself (header, chip, SHA-256) and that it is firmware for
  this kind of node (same ESP-IDF project). Only then is it `STAGED`.
- `ACTIVATE` to `ALL` boots every staged node at once, so the bus never runs a mix of old and new
  firmware longer than a reboot. Unstaged nodes ignore it.
- The new image must sync to the Central's clock within 60 s or the node rolls back to its previous
  firmware. On its first boot it also checks the board's stored node id (written on every normal
  boot) and rolls back at once if the image is for a different node, e.g. corner_fr firmware sent to
  the corner_fl board.

A transfer is not counted in the bus budget: it only runs parked. It takes up to about half the
bus (bursts of 8 data frames, about 2 ms on the wire, then a 2 ms gap). `UPDATE_DATA` outranks every
data frame, so sensor frames may queue or drop (counted, `LOSS` in the heartbeat) while it runs;
time sync (0x001, 0x002) still wins arbitration.

## Central log record (22 bytes)

The Central logs every frame as `t_us u64, id u32, flags u8 (bit 0 extended id, bit 1 sent by the
Central itself), dlc u8, data[8]` (zero padded). See `docs/protocol.md`.

## Bandwidth budget

Worst-case standard frame size (11-bit id, 8 data bytes, maximum bit stuffing, interframe space)
is **135 bits**. The load is fixed by the frame table: a node can only send its own frames at their
rates, which `lbr_node_config_validate` enforces at boot. `lbrgen.py` refuses a catalog over
the **system ceiling of 50 %** (DAQ-WIRING.md) at the configured bit rate, and the host tests
check the whole bus against it again.

The bus runs classic CAN at **1 Mbit/s** (`CONFIG_LBR_CAN_BITRATE`, protocol v6). The 2027 layout
adds an IMU and wheel speed at 100 Hz on every hub, which would be about 60 % of 500 kbit/s,
over the ceiling. From `test_plans`:

| Node | Load | Share of 1 Mbit/s |
| --- | ---: | ---: |
| `powertrain` | 17.9 kbit/s | 1.8 % |
| `driver_input` | 15.2 kbit/s | 1.5 % |
| `stress` | 42.2 kbit/s | 4.2 % |
| `central` (incl. time sync) | 49.1 kbit/s | 4.9 % |
| `corner_fl` .. `corner_br` | 43.5 kbit/s each | 4.4 % each |
| **total** | **298.5 kbit/s** | **29.9 %** |

The simulator measures about 26 % with real bit stuffing. The Central measures the same way on the
car: the `bus NN.N%` of its status (`STAT`, WiFi `/status`, BLE) is the exact on-wire bits of every
frame it received or sent in the last heartbeat period (stuffing from the real id, data, and CRC,
plus the frame's tail and intermission; `lbr_can_frame_bits`), over the bits the bus could carry
in that time. It does not include error frames, retransmissions after an error or a lost
arbitration, or frames the Central's own controller dropped (those are counted in its heartbeat:
`can_bus_errors`, `can_rx_dropped`). The plan's figure above stays the worst case. If the bus gets tight: lower rates in
the table, or CAN FD. Every node is an ESP32-C5 now, whose TWAI controllers support CAN FD
(ESP-IDF `SOC_TWAI_FD_SUPPORTED`), and the MCP2562FD transceivers are FD-capable, but LBRLib
sends classic frames only: FD would be a protocol change.

Retired ids (a log may hold them; `[retired]` in `car/catalog.toml` keeps them from being
reused): nodes 1 (`imu`) and 4 (`temperature`); frames 0x201 (`FUEL_LEVEL`), 0x30A..0x30D (wheel
hub batteries), 0x500 (`BRAKE_TEMPS`), 0x501 (`CVT_TEMP` from `temperature`); signals 0x0202
(`FUEL_LEVEL`), 0x0320..0x0323 (`CORNER_*_BATTERY`), and 0x0331, 0x0333, 0x0335, 0x0337
(`SHOCK_POS_*`: the shock pots were dropped, 2026-11-30; bytes 2..5 of 0x310..0x313 are now unused). Their event, heartbeat, and health ids
(0x021, 0x024, 0x701, 0x704, ...) stay unused.

Every node's TX queue is 64 frames (`CONFIG_LBR_CAN_TX_QUEUE_LEN`): the worst-case burst (every
slot, the heartbeat, and its 12 health pages due at once) is about 20 frames.

## To confirm with hardware (#15)

- [ ] bit rate (1 Mbit/s) and sample point against harness length and the daisy chain
- [ ] the chain FL hub (end) - driver_input - FR hub - central - stress - powertrain - BL hub -
      BR hub (end) with the termination jumper closed on the two end boards only
- [ ] the harness to each wheel hub across the suspension travel (strain relief, connector,
      flex-rated cable)
- [ ] transceiver part and its standby/silent pin handling
- [ ] measured bus load under 50 %
