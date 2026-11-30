# Longhorn Baja Racing, DAQ System Outline

Author: Cyrus Nilforooshan
Items marked **(proposed)** are a starting design, not settled. Items marked **TBD** are undecided.

## 1. Overview

**2027 layout (2026-11-29, from the electronics team's BOM).** Every controller is a custom PCB
carrying an ESP32-C5-WROOM-1 module.

- 8 controllers on one CAN bus, all powered from the car's 12 V battery through the CAN harness: the Central Controller (logger), the Powertrain, Driver Input, and Stress Controllers, and 4 wheel hub PCBs, one at each corner.
- 1 wireless Cockpit Controller (the driver's display, the BOM's "Cockpit PCB") with its own battery, receiving data over 5 GHz WiFi from the Central Controller. In this project "dashboard" means the pit desktop app.
- The Central Controller logs the whole CAN bus to microSD, sends telemetry off the car over LoRa, and carries the GPS receiver and the chassis IMU.
- Pit: a Heltec WiFi LoRa 32 V3 (915 MHz) receives the LoRa telemetry.
- The IMU Controller (CAN node 1) and the Temperature Controller (CAN node 4) of the 2026 outline are gone: the chassis IMU moved to the Central, the brake temperatures to the wheel hubs, the CVT temperature to the Powertrain. Their node ids are retired, never reused.

## 2. Link types

- **Wired sensor link:** every sensor is wired directly to its controller, with the interface its manufacturer recommends (listed per node in section 4). Pin assignments are **TBD** until the schematics are done; a proposed assignment for every board is in [`docs/gpio-plan.md`](docs/gpio-plan.md).
- **CAN:** backbone between the 8 CAN controllers, wheel hubs included.
- **5 GHz WiFi:** Central Controller to Cockpit Controller only.

## 3. Power

- **Car battery (12 V) powers** every CAN controller through the harness: 4-pin connector (12 V, GND, CAN_H, CAN_L), two identical connectors per board (daisy chain in and out).
- **On every CAN PCB:** reverse polarity and transient protection, a 12 V -> 5 V buck (powers the CAN transceiver), and a 5 V -> 3.3 V regulator (the ESP32 and the sensors). Size the 3.3 V rail for WiFi transmit peaks on the Central (WiFi, LoRa transmit, and SD writes together, roughly 0.6-0.8 A): a 3.3 V buck or a 1 A regulator with copper to spread the heat.
- **Own battery pack:** the Cockpit Controller only (battery, charger/protection, a 3.3 V regulator that works across the cell's range, and a battery sense divider into an ADC1 pin, GPIO 1..6).
- **Rules (2027 Rev A):** lithium packs must be built by a battery manufacturer in a rigid enclosure (B.10.1.1.2) and Li-ion/LiPo may only be charged off the vehicle with the manufacturer's charger (B.10.1.1.6). If the DAQ shares the brake light's battery, engineering calculations showing at least 11 V for the whole endurance event may be requested (B.10.1.2.3). Connectors must be keyed against reverse polarity (B.10.2.3).
- The harness to each wheel hub crosses the suspension travel: flex-rated cable, strain relief, and a sealed connector (**TBD** with the harness).
- **The cockpit battery must last a full Baja endurance race (4 hours) plus margin.** Current draw must be measured to establish runtime. Software reports battery percentage once a second.

## 4. Nodes and what connects to them

### Wheel hub PCB (4x, ESP32-C5-WROOM-1-N8R8, CAN nodes 7 to 10)
- CAN transceiver MCP2562FD
- Suspension IMU, ISM330DHCX (SPI or I2C), mounted on the upright (not the spinning hub)
- Wheel speed, hall effect sensor (pulse input)
- Brake temperature, MLX90614 IR thermometer (I2C/SMBus, 3 V version, narrow field of view; set the emissivity for the rotor)
- One firmware runs on all four; the position (FL, FR, BL, BR) is set at build time. The BOM's RL/RR are the firmware's BL/BR.

### Central Controller, the logger (ESP32-C5-WROOM-1-N16R8, CAN node 6)
- CAN transceiver MCP2562FD
- microSD breakout (SPI): the authoritative log
- Chassis IMU, BNO085 (orientation for "which way the car is facing", plus acceleration and rotation rate)
- GPS, u-blox MAX-M10S (UART, NMEA): position, speed, course. It starts at 9600 baud and 1 Hz; the firmware switches it to 115200 baud and 10 Hz at every boot, so wire the module's RX to the Central's GPS TX pin. V_BCKP (backup supply) is optional: it only shortens re-acquisition
- USB-C to the module's native USB (GPIO 13/14): the laptop link, the console, and flashing. No USB-UART chip needed
- LoRa transmitter, SX1262 915 MHz (SPI, shares the SD card's bus: the C5 has one SPI host)
- 5 GHz WiFi access point for the cockpit and the pit, BLE, USB
- Owns system time sync on CAN; logs every CAN frame

### Powertrain Controller (ESP32-C5-WROOM-1-N8R8, CAN node 2)
- CAN transceiver MCP2562FD
- Engine speed, inductive spark plug pickup (needs a clamp and comparator, or an optocoupler, before the GPIO)
- CVT speed, hall effect sensor (pulse input)
- CVT temperature, MLX90614 IR thermometer
- Fuel flow, inline low-flow sensor (pulse output) on the fuel line to the carburetor, nothing in the tank. Rules B.6.6: above the splash shield, 3/16 in SAE J30 line, metal clamps, gravity fed (no pumps), and it must not increase the fuel system's capacity (confirm with tech inspection)

### Driver Input Controller, the "Driver Inputs PCB" of the BOM (ESP32-C5-WROOM-1-N8R8, CAN node 3)
- CAN transceiver MCP2562FD
- Brake pedal compression, linear potentiometer (ADC1)
- Gas pedal compression, potentiometer (ADC1)
- Steering wheel angle, AS5600 magnetic encoder, read through its analog output (ADC1; one turn, so lock-to-lock must stay under 360 deg)

### Stress Controller, the "Strain PCB" (ESP32-C5-WROOM-1-N8R8, CAN node 5)
- CAN transceiver MCP2562FD
- 8-channel 24-bit ADC ADS131M08 (SPI) with an 8.192 MHz clock oscillator
- 8 strain gauges, each with bridge completion resistors on the PCB (0.1 %, low drift). The ADS131M08 has only an internal 1.2 V reference, so the bridge excitation must be a precision supply
- **Input common mode:** at gains of 8 and above both ADC inputs must stay at or below AVDD - 1.8 V (1.5 V at 3.3 V; datasheet 6.3). A bridge excited at 3.3 V sits at about 1.65 V, so excite the bridges at about 2.5 V or less (or bias them lower, or use gain 4 or below). Optional: a divider of the excitation into REFIN makes the reading ratiometric (needs a firmware change). An RC anti-alias filter per input is recommended (the ADC runs at 250 samples/s, read at 100 Hz)

### Cockpit Controller, the "Cockpit PCB" of the BOM (ESP32-C5-WROOM-1-N8R8, own battery, not on CAN)
- SPI display, 2 buttons, 2 status LEDs
- Battery, charger/protection, battery sense divider
- Receives data from the Central Controller over 5 GHz WiFi

### Pit / base station
- Heltec WiFi LoRa 32 V3 (SX1262, 915 MHz; V3/V3.2, not V4): receives the LoRa telemetry and forwards it to the pit laptop over USB (`car/nodes/pit`)

## 5. Topology

```
FL hub (end) -- Driver Input -- FR hub -- Central -- Stress -- Powertrain -- BL hub -- BR hub (end)
     |                |              |        |          |           |            |         |
 IMU, wheel      pedals,         IMU, ...  SD, GPS,   8 strain   engine, CVT,  IMU, ...  IMU, ...
 speed,          steering                  chassis    gauges     CVT temp,
 brake temp                                IMU, LoRa             fuel flow
                                              ~
                                              ~ 5 GHz WiFi
                                              ~
                                     [Cockpit Controller]  (own battery)

-- = CAN daisy chain (12 V, GND, CAN_H, CAN_L in one 4-pin harness)
~~ = 5 GHz WiFi
```

## 6. CAN bus spec

- One shared bus of 8 nodes, daisy-chained through every PCB in this order: FL hub (end), Driver Input, FR hub, Central, Stress, Powertrain, BL hub, BR hub (end).
- **Bit rate: classic CAN at 1 Mbit/s (decision 2026-11-29).** The 2027 layout adds an IMU and wheel speed at 100 Hz on every hub; at 500 kbit/s the bus would plan about 60 %, over the 50 % ceiling. At 1 Mbit/s it plans about 30 %. The bus is classic CAN even though the transceivers (MCP2562FD) and the ESP32-C5 support CAN FD: FD would be a protocol change.
- Standard 11-bit IDs. Lower ID = higher priority on the bus.
- Each ESP32-C5 uses its built-in CAN controller (TWAI) plus an MCP2562FD transceiver: VDD from the 5 V rail, VIO at 3.3 V so TXD/RXD connect directly to the ESP32, STBY tied low (it has an internal pull-up: left floating the transceiver stays in standby and silent).
- 120 ohm termination on every board behind a solder jumper; close it on the two end boards only (FL hub and BR hub).
- Twisted pair for CAN_H/CAN_L.
- Multi-byte values are little-endian. Signed values are int16 unless noted.
- Target bus load under 50 %. Planned load with the rates below is about 30 % at 1 Mbit/s (worst case); verify on the real bus.
- A broken wheel hub connector in the middle of the chain (FR, BL) splits the bus; the Central reports every node that goes quiet.

## 7. CAN ID map (proposed)

There are no pre-assigned or standard IDs for this system. This scheme groups by priority (safety/driver inputs first, slow data last).

The firmware implements this map as a schema (`car/catalog.toml`, exported to `dev/tests/fixtures/catalog.json`), so the dashboard decodes frames from the table, not from hand-written layouts. Rows marked **(added)** are not in the original proposal: the firmware needs them for precise time sync, events/faults, the GPS on the Central, the cockpit link, and full health reporting. Bit-level details are in `docs/can-ids.md`. Every id has exactly one sender, the node that samples its data.

| ID | Sender | Content | Rate | Payload (bytes) |
|---|---|---|---|---|
| 0x001 | Central | Time sync | 10 Hz | 0-3: uint32 milliseconds since boot, 4: sync seq, 5-6: epoch (changes every Central boot) |
| 0x002 | Central | Time sync follow-up **(added)** | 10 Hz | 0: sync seq, 1-7: exact time (us) the matching 0x001 left the Central |
| 0x010 | Central | Command (start/stop logging, etc.) | on event | 0: command code, 1-7: args |
| 0x021-0x02A | node 2-10 | Event / fault **(added)** | on event | 0-1: code, 2-3: arg, 4: fault/synced/seq bits, 5-7: time (us, low 24 bits) |
| 0x100 | Driver Input | Pedals + steering | 100 Hz | 0-1: brake, 2-3: gas, 4-5: steering angle, 6-7: uint16 sample counter |
| 0x200 | Powertrain | Speeds | 100 Hz | 0-1: uint16 engine RPM, 2-3: uint16 CVT RPM, 6-7: uint16 sample counter |
| 0x202 | Powertrain | Fuel flow | 10 Hz | 0-1: uint16 fuel flow (0.01 mL/min), 6-7: uint16 sample counter |
| 0x300 | FL hub | FL IMU accel | 100 Hz | 0-5: accel X/Y/Z, 6-7: uint16 sample counter |
| 0x301 | FL hub | FL IMU gyro | 100 Hz | 0-5: gyro X/Y/Z, 6-7: uint16 sample counter |
| 0x302 | FR hub | FR IMU accel | 100 Hz | same as 0x300 |
| 0x303 | FR hub | FR IMU gyro | 100 Hz | same as 0x301 |
| 0x304 | BL hub | BL IMU accel | 100 Hz | same as 0x300 |
| 0x305 | BL hub | BL IMU gyro | 100 Hz | same as 0x301 |
| 0x306 | BR hub | BR IMU accel | 100 Hz | same as 0x300 |
| 0x307 | BR hub | BR IMU gyro | 100 Hz | same as 0x301 |
| 0x308 | Central | Chassis IMU accel | 100 Hz | same as 0x300 |
| 0x309 | Central | Chassis IMU gyro | 100 Hz | same as 0x301 |
| 0x30E | Central | Chassis orientation | 100 Hz | 0-7: quaternion w, x, y, z as int16 (1/16384) |
| 0x310 | FL hub | FL wheel | 100 Hz | 0-1: uint16 wheel speed (rpm), 2-5: unused, 6-7: uint16 sample counter |
| 0x311 | FR hub | FR wheel | 100 Hz | same as 0x310 |
| 0x312 | BL hub | BL wheel | 100 Hz | same as 0x310 |
| 0x313 | BR hub | BR wheel | 100 Hz | same as 0x310 |
| 0x400 | Stress | Stress sensors 1-3 | 100 Hz | 0-5: three int16 values, 6-7: uint16 sample counter |
| 0x401 | Stress | Stress sensors 4-6 | 100 Hz | same as 0x400 |
| 0x402 | Stress | Stress sensors 7-8 | 100 Hz | 0-3: two int16 values, 6-7: uint16 sample counter |
| 0x502 | Powertrain | CVT temp | 10 Hz | 0-1: int16 (0.1 deg C units), 6-7: uint16 sample counter |
| 0x503 | FL hub | FL brake temp | 10 Hz | 0-1: int16 (0.1 deg C units), 6-7: uint16 sample counter |
| 0x504 | FR hub | FR brake temp | 10 Hz | same as 0x503 |
| 0x505 | BL hub | BL brake temp | 10 Hz | same as 0x503 |
| 0x506 | BR hub | BR brake temp | 10 Hz | same as 0x503 |
| 0x600 | Central | GPS position **(added)** | 10 Hz | 0-3: int32 latitude, 4-7: int32 longitude (1e-7 deg) |
| 0x601 | Central | GPS motion **(added)** | 10 Hz | 0-1: uint16 speed (0.01 m/s), 2-3: uint16 course (0.01 deg), 4-5: int16 altitude (0.1 m), 6-7: uint16 sample counter |
| 0x602 | Central | GPS status **(added)** | 10 Hz | 0-3: uint32 UTC (Unix s), 4: fix type, 5: satellites, 6-7: uint16 HDOP (0.01) |
| 0x60A | Central | Cockpit status **(added)** | 1 Hz | 0: cockpit battery %, 1: link OK, 6-7: uint16 sample counter |
| 0x702 | Powertrain | Heartbeat | 1 Hz | 0: state, 1: error flags |
| 0x703 | Driver Input | Heartbeat | 1 Hz | same |
| 0x705 | Stress | Heartbeat | 1 Hz | same |
| 0x706 | Central | Heartbeat | 1 Hz | same |
| 0x707-0x70A | FL, FR, BL, BR hub | Heartbeat | 1 Hz | same |
| 0x700 + 16n + p | node n (2-10) | Health detail page p (0-11) **(added)** | 1 Hz | 0-7: one page of the full health record (versions, counters, bus errors, sync error) |

Retired with the 2027 layout (a log may still hold them; never reuse): 0x201 fuel level, 0x30A-0x30D wheel hub batteries, 0x500 brake temps and 0x501 CVT temp from the Temperature Controller, and every id of nodes 1 and 4. The shock position signals (0x0331, 0x0333, 0x0335, 0x0337, once bytes 2-3 of 0x310-0x313) are retired too: the shock linear pots were dropped from the wheel hubs (2026-11-30).

Scaling/units for pedals, steering, fuel flow, IMU, and stress values are **TBD** until the parts are calibrated; the firmware uses provisional scales (pedals 0.01 %, steering 0.1 deg, fuel flow 0.01 mL/min, accel 0.01 m/s^2, gyro 0.001 rad/s, stress 1 microstrain) recorded in the frame table, so changing one is a one-line schema change. Rates are starting points.

Firmware conventions on top of the table:

- **Sample counter = time.** Every node samples on a grid of the shared clock (sample k at k x period), so the uint16 counter is k mod 65536 and the Central rebuilds each sample's exact time from it. Frames without a counter (0x30E, 0x600, 0x602: their 8 bytes are full) are stamped at the last grid point before reception, which holds while a frame is delivered within one period; their losses show in the sender's heartbeat counters.
- **Decision (protocol v5, 2026-11): a counter wherever it fits.** Every frame with two free bytes carries the counter, and the 100 Hz stress data moved from two frames of four values to three frames of up to three values plus a counter (0x400-0x402), so every stress sample has its exact time and every lost one is counted per sample. GPS position/status (0x600, 0x602) stay without: their fields fill the frame and they run at 10 Hz. Since protocol v6 (2027 layout) each brake temperature has its own frame with a counter; the chassis orientation quaternion (0x30E) fills its frame and has none. Revisit with CAN FD.
- **Missing values are never zero.** Each integer field reserves its 8 lowest (signed) or highest (unsigned) raw values for "unavailable, because ...": not fitted, no data, sensor fault, out of range, not calibrated, bus error. A reading that does not fit its field is sent as out of range.
- **Heartbeat error flags** (byte 1 of 0x70n): bit0 clock not synced, bit1 sensor fault, bit2 CAN errors, bit3 config rejected, bit4 storage, bit5 simulated data, bit6 data lost this second, bit7 cockpit WiFi link down (Central).
- **Node presence.** The Central tracks every node by its heartbeat and reports a node that goes quiet (and comes back) as an event, wheel hubs included.
- Planned load from this table: about 30 % of 1 Mbit/s, worst case with bit stuffing (the host tests check it stays under 50 %).

## 8. Wireless links (proposed)

The Cockpit Controller is the only wireless node.

- **Central -> Cockpit:** 5 GHz, UDP, Central pushes display data at a modest rate (e.g. 10-20 Hz). No TCP, to avoid retransmit stalls.
- **Band fallback:** ESP32-C5 is dual-band, so keep the band configurable (5 GHz default, 2.4 GHz fallback) and test both on the car.
- **Battery reporting:** the cockpit reports its battery once a second over WiFi (it is the only
  node on its own battery). The Central logs it, puts it on CAN (0x60A), and includes it in LoRa
  telemetry.
- **Low battery:** the cockpit display warns at 20% and marks 10% or less critical. The thresholds
  are software defaults and must be checked against the selected battery's usable range.
- **WiFi power save:** keep disabled (`WIFI_PS_NONE`) for cockpit display latency. Reconsider only
  if measured runtime is short and the on-car link still meets its latency target with power save.

What the firmware does today (`lbrlib/components/wlink`, exercised by the simulator in `dev/sim`):

- UDP (ports 47801 cockpit, 47802 cockpit status), one CRC-checked packet per datagram with a per-sender sequence number, so lost datagrams are counted.
- The Central sends display data 10 times a second; the cockpit reports its battery once a second.
- A cockpit silent for 3 s is reported lost (event + 0x60A bit) and found again when it comes back.
- Band: 5 GHz by default, 2.4 GHz with one menuconfig switch (`CONFIG_LBR_WIFI_5GHZ`).
- Every CAN node, wheel hubs included, syncs to the Central over CAN within about 50 us.

## 9. LoRa telemetry

- LoRa bandwidth is very low (a few kbit/s at most), so only a summary is sent off-car (RPM, speeds, temps, fuel flow, GPS, cockpit battery, faults: the `[lora]` list in `car/catalog.toml`). Full-rate data is logged on the car.
- Radio: SX1262 on the Central, Heltec WiFi LoRa 32 V3 (also SX1262) in the pit, 915 MHz, up to +22 dBm. The pit receiver (`car/nodes/pit`) forwards every packet to the laptop over USB. Both ends must use the same frequency, SF, BW, CR, and sync word. Tell the firmware whether the Central's SX1262 module has a TCXO on DIO3 (and its voltage), an RF switch on DIO2, and the DC-DC inductor.

## 10. Sensor count summary

- IMUs: 5 (4 suspension IMUs on the wheel hubs, 1 chassis IMU on the Central)
- GPS: 1 (on the Central)
- Wheel hubs: 4 wheel speed, 4 brake temperature
- Powertrain: 4 (engine speed, CVT speed, CVT temperature, fuel flow)
- Driver inputs: 3 (brake pedal, gas pedal, steering angle)
- Strain gauges: 8
- Total: 33 sensors, 8 CAN controllers (4 of them wheel hubs), 1 cockpit node, 1 LoRa radio on the car, 1 LoRa receiver in the pit
- ESP32s: 8x ESP32-C5-WROOM-1-N8R8 (4 wheel hubs, powertrain, driver input, stress, cockpit), 1x ESP32-C5-WROOM-1-N16R8 (Central), 1x Heltec WiFi LoRa 32 V3 (pit)

## 11. Still TBD

- Pin assignments on each PCB (schematics)
- Calibration and scaling of every sensor. At calibration also: confirm the BNO085's axes against the car (the dashboard assumes X forward, Y left, Z up), set each MLX90614's emissivity on the bench, and record the strain zero offsets
- Hardware bring-up of the part drivers (ISM330DHCX, MLX90614, BNO085, ADS131M08, SX1262; written and host-tested, not yet run on hardware) and the cockpit display driver
- Connector part (keyed 4-pin), fuses, and the wheel hub harness (flex cable, strain relief, sealing)
- Cockpit battery capacity (an OEM-built rigid pack, charged off the car)
- Cockpit buttons (2) and status LEDs (2): what each one does, and their pins. The firmware has no
  driver or setting for them yet
- GPS antenna placement
- Fuel flow sensor part (gasoline rated, low flow, low restriction) and tech inspection's view of B.6.6.5
