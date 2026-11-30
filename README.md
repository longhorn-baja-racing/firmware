# LBR Vehicle Firmware

<a href="#monstera"><img src="docs/assets/monstera.svg" alt="Monstera leaf, the mark of Cyrus Nilforooshan" width="120" align="right"></a>

Embedded telemetry and data-logging firmware for Longhorn Baja Racing vehicles.

The architecture ([`DAQ-WIRING.md`](DAQ-WIRING.md), 2027 layout) is a **distributed CAN network
of ESP32-C5 nodes**. Eight controllers each own a different set of sensors and publish their
measurements onto a shared **CAN bus**, including a wheel hub node at each corner that carries
that corner's suspension IMU, wheel speed, and brake temperature. The **Central Controller** records the authoritative log, keeps
the shared clock, carries the GPS and the chassis IMU, and drives the live telemetry links, including the
**cockpit** display over WiFi. The firmware is the vehicle-side half of the telemetry system; the
companion desktop application, the **dashboard** used in the pits to view live data and logs,
lives in [`longhorn-baja-racing/dashboard`](https://github.com/longhorn-baja-racing/dashboard).

The recommended runtime is **C/C++ on ESP-IDF** (Espressif's official framework), using the
ESP32's built-in **TWAI** controller for CAN with an external CAN transceiver.

The car (2027 layout) carries three sensor controllers (**powertrain, driver input, stress**),
four **corner** (wheel hub) nodes, and the **Central** controller (logger, with the GPS and the
chassis IMU), all on one CAN daisy chain, plus the **cockpit** driver display over WiFi. Every
board is a custom PCB with an ESP32-C5-WROOM-1 module.

## LBRLib

The firmware is built on **LBRLib** (`lbrlib/`), a C23 library in the spirit of WPILib: describe
the car once in [`car/catalog.toml`](car/catalog.toml), bind parts to slots in a few lines per
node, and write car logic as periodic tasks whose values carry their status, so a missing sensor
or a lost board is never mistaken for a number. **Start with the
[LBRLib guides](lbrlib/docs/README.md)**: getting started, concepts, the catalog, nodes,
drivers, car logic, values and faults, logging, tools, and the API reference.

## Project status

The framework is in place and tested; sensor parts and pins are not chosen yet. To build,
test, simulate, or flash, see [Getting started](#getting-started).

- **LBRLib** (`lbrlib/components/`): protocol, signal catalog and CAN frame table, CAN
  codec and TWAI adapter, CAN-distributed time sync, recoverable SD logging, heartbeat/health,
  sensor framework, grid-locked acquisition, node runtime, the cockpit WiFi link,
  live transports (USB, LoRa, WiFi, BLE), and the Central's logic. The hardware-independent
  parts run in host tests under ASan/UBSan.
- **Node apps** (`car/nodes/`): one per node of DAQ-WIRING.md. Every node publishes its full
  channel list today; channels without a chosen part report `valid = false / NOT_FITTED` until a
  driver is bound (or simulated data with `CONFIG_LBR_SENSOR_SIM`, bench only). Analog, pulse,
  and switch sensors and any NMEA GPS need no driver code: they are wired and calibrated from
  menuconfig ([`docs/sensors.md`](docs/sensors.md)).
- **Car logic** (`car/logic/`): the Central's tasks (CVT ratio, brake and CVT overheat alarms,
  vehicle speed, fuel used), logged next to the raw data ([`lbrlib/docs/logic.md`](lbrlib/docs/logic.md)).
  The fuel used is kept across restarts of the Central: **at every refuel send `LOGIC RESET fuel`**
  (`python3 dev/tools/lbr_decode.py serial <port> --cmd "LOGIC RESET fuel"`, or `POST /logic` with
  body `RESET fuel` over WiFi) so it counts from the full tank.
- **CI** runs host tests (gcc + clang), formatting, static analysis, the golden-fixture
  replay, and builds every node twice (shipped config and a link-coverage overlay).

Open: hardware bring-up of the part drivers (written and host-tested, never run on a board), the
cockpit display, button, and LED firmware, final per-node GPIO from the schematics (#15; proposed
in [`docs/gpio-plan.md`](docs/gpio-plan.md)), and agreeing the canonical spec location with the
dashboard app (#14). All
pins default to `-1` in Kconfig and the firmware refuses to drive an unset pin.

## 2026 goals

The firmware must:

- acquire every configured sensor measurement at its intended sample rate on the node that owns it;
- timestamp samples against a shared, CAN-distributed monotonic time base;
- publish measurements onto the CAN bus as schema-driven records;
- write a full-fidelity, time-aligned log to microSD on the Central Controller without depending on a live link;
- expose live telemetry over **LoRa** during the race, to the driver on the cockpit display, and over **USB serial / WiFi / BLE** for pit and bench use;
- report packet sequence numbers, heartbeats, per-node sensor status, calibration state, storage health, bus health, and recoverable errors;
- preserve enough session metadata to interpret a log later, including firmware/protocol versions, the node topology, and sensor configuration;
- keep acquisition, logging, and each transport decoupled so no node or link reduces the fidelity of the authoritative log.

## System architecture

```text
   suspension IMU, wheel speed,
                   brake temp (x4) --> [Corner x4] --| CAN (1 Mbit/s, 11-bit ids, one daisy chain:
   engine, CVT speed, CVT temp, fuel flow --> [Powertrain]   FL - driver input - FR - central -
         brake pedal, gas pedal, steering --> [Driver Input] stress - powertrain - BL - BR)
                     strain gauges 1-8 --> [Stress]
                                                     |
                          GPS, chassis IMU --> [Central Controller]
                                                 |-> authoritative microSD log (full fidelity, time-aligned)
                                                 |-> LoRa  -> pit (in-race critical subset)
                                                 |-> WiFi  -> cockpit display (own battery) and pit laptop
                                                 |-> BLE   -> phone/tablet (walk-up diagnostics)
                                                 |-> USB   -> bench (log dump / debug / flash)
```

### Nodes

| Node | Id | Board | Signals (catalog names, rates) | Notes |
| --- | --- | --- | --- | --- |
| `powertrain` | 0x02 | C5 N8R8 | `ENGINE_RPM`, `CVT_RPM` 100 Hz; `FUEL_FLOW`, `TEMP_CVT` 10 Hz | |
| `driver_input` | 0x03 | C5 N8R8 | `BRAKE_PEDAL`, `GAS_PEDAL`, `STEERING_ANGLE` 100 Hz | the BOM's "Driver Inputs PCB", on CAN |
| `stress` | 0x05 | C5 N8R8 | `STRESS_1..8` 100 Hz | ADS131M08 |
| `central` | 0x06 | C5 N16R8 | `IMU_CH_*`, `CHASSIS_QUAT_*` 100 Hz; `GPS_*` 10 Hz; `COCKPIT_BATTERY`, `COCKPIT_LINK` 1 Hz | logger, time master, LoRa, cockpit link |
| `corner_fl/fr/bl/br` | 0x07..0x0A | C5 N8R8 | their `IMU_xx_*`, `WHEEL_SPEED_xx` 100 Hz; `TEMP_BRAKE_xx` 10 Hz | wheel hub, one firmware for all four |
| `cockpit` | 0x0B | C5 N8R8 | `COCKPIT_BATTERY` (reported to the Central) | driver's display (the BOM's "Cockpit PCB"), WiFi only, own battery |

Node ids 1 (`imu`) and 4 (`temperature`) are retired (2027 layout); a log may still hold them.

Nodes, signals, rates, and frames are DAQ-WIRING.md section 7, declared once in
[`car/catalog.toml`](car/catalog.toml); `lbrlib/tools/lbrgen.py` generates the frame table and
each node's plan from it, and the host tests check them together with the bus budget. The `cockpit`
node is the driver's display in the car. "Dashboard" always means the pit/desktop app
([`longhorn-baja-racing/dashboard`](https://github.com/longhorn-baja-racing/dashboard)), never a node.

Each sensor node is an independent, independently testable ESP32 that:

- owns and samples its sensors on a grid of the shared time base;
- publishes schema-driven measurement and health frames onto CAN;
- optionally keeps a **local microSD log** if it is a high-rate or safety-critical node (none in
  the 2026 car; see redundancy below).

Hardware-specific sensor code lives behind narrow interfaces so acquisition, serialization,
queue-pressure, and timing logic can be exercised in host tests without an ESP32 attached.

### Central Controller

The Central fills the gateway/logger role. It:

- sniffs the entire CAN bus and writes the **authoritative, time-aligned, full-fidelity** microSD log;
- is the single source of truth and single pull-point after a run;
- broadcasts the CAN time-sync frames that discipline every node's clock;
- samples its GPS and puts it on CAN like any other node;
- drives all live transports (LoRa, WiFi, BLE, USB) and the cockpit from the logical record stream.

A slow or disconnected live link must **never** reduce the fidelity of the authoritative log.
Acquisition, logging, and each transport use **bounded queues** with explicit overflow/error
counters rather than blocking one another indefinitely.

### Logging and redundancy

- The Central's microSD log is the **authoritative** record: all frames seen on the bus (including the Central's own), plus events, health, and session metadata.
- **Do not put an SD card on every node.** Local node logging is reserved for the few nodes whose native sample rate exceeds what the shared CAN bus should carry, or whose data is too critical to risk losing. The 2026 plans publish every sample on CAN, so no node logs locally.
- When a node logs locally, its log uses the same versioned record/health model as the Central's log so the two can be reconciled afterward.
- The card holds binary `.lbrlog` logs (CRC-checked, recoverable after a power cut). For debugging and
  plotting, export one to CSV with `dev/tools/lbr_decode.py csv` (format in
  [`docs/protocol.md`](docs/protocol.md), "CSV export"); the dashboard app plots those channels.

## CAN bus

CAN is the backbone. Every measurement, event, and health record travels as a schema-driven
CAN frame; nodes are decoupled publishers/subscribers rather than point-to-point links.

- Transport: ESP32-C5 **TWAI** peripheral + an MCP2562FD transceiver (VIO at 3.3 V). Classic CAN at **1 Mbit/s** (DAQ-WIRING.md: the 2027 layout would plan about 60 % of 500 kbit/s). CAN FD (supported by the C5 and the transceivers) is a documented future option.
- The id map is DAQ-WIRING.md section 7 with **11-bit standard ids**, lower id = higher priority. Several values are packed per frame; which signal sits where, in which encoding and scale, is a frame table exported to the shared catalog, so decoders are schema-driven ([`docs/can-ids.md`](docs/can-ids.md)).
- The bus is **bandwidth-limited and shared**: the frame table fixes each node's load, and the host tests check the whole bus (29.9 % of 1 Mbit/s planned, ceiling 50 %).
- Bus bit rate, termination (120 ohm at the two physical ends), and topology, including how the bus reaches the four wheel hubs, are verified against the final harness before bring-up.

## Time, sequence, and freshness

Every sample or batch carries a monotonic timestamp with a documented epoch and unit,
**referenced to the shared time base**, not to laptop or Central packet-arrival time.

- The Central broadcasts a **CAN time-sync frame** pair 10 times a second; every CAN node disciplines its local monotonic clock to it, so every sample shares one timeline.
- Sampling is locked to a grid of that clock (sample k at k x period), so each CAN frame's 16-bit sample counter carries the sample's exact time; CAN latency never becomes measurement time.
- Every live packet and WiFi datagram carries a monotonically increasing **sequence number** (per logical stream) so receivers detect drops, duplicates, and reordering. This matters most on LoRa and WiFi, which are lossy.
- Heartbeat/status records are sent even when measurements are unchanged, and include at minimum:
  - firmware and protocol versions, and node identity;
  - node uptime and reset/boot reason;
  - per-node sensor and (where present) SD-card health;
  - acquisition, logging, and publish rates;
  - queue high-water marks and overflow counts;
  - CAN bus health (error counters, bus-off events, dropped frames);
  - write and transport error counts;
  - calibration state when available;
  - last successful sample and last SD-write age.

Counter widths and rollover behavior are specified in the shared protocol.

## Live transports

All transports implement the **same logical record and health model** behind a transport
interface (one packet framing for every link, including the cockpit WiFi link). Transport-specific framing and bandwidth policy must not change the meaning of a
logged signal. Each link occupies a distinct range/bandwidth/availability niche:

### LoRa - in-race telemetry

The only link assumed live during a race. Long range but **very low bandwidth** (and subject
to regional duty-cycle limits), so it carries a **prioritized, downsampled critical subset**:
health/heartbeat, key temperatures (e.g. engine/CVT/brake), battery/fuel flow, and fault/alarm
**events**. Packets are self-describing, sequence-numbered, and loss-tolerant; framing must let
a receiver resynchronize after dropped or corrupted packets.

### USB serial - wired bench/pit

Fastest, zero-setup wired link from the Central: bulk log dump after a run, bench debugging,
and flashing. Read-only telemetry from the vehicle's perspective for the initial release.

### WiFi - pit / paddock

Short-range, high-bandwidth, power-hungry. The Central's access point (5 GHz by default, 2.4 GHz
fallback) serves the pit: near-full-rate live view when the car is stationary or passing pit,
plus **OTA firmware updates** of the Central and configuration push. Routine deploys use USB and
CAN instead ([`docs/deploying.md`](docs/deploying.md)); the cockpit is never flashed over WiFi.

### Cockpit display - 5 GHz WiFi on the car

The cockpit display, the only node off the CAN bus, joins the Central's access point and gets
display values and node status 10 times a second over UDP; it reports its battery back. Lost
datagrams are counted, never silent. Details: DAQ-WIRING.md section 8 and
[`docs/protocol.md`](docs/protocol.md).

### BLE - walk-up diagnostics

Low-power, phone/tablet range: quick status, calibration state, and configuration at the car
without a cable.

Future radio or CAN-FD adapters must implement the same logical record and health model.

## Shared protocol relationship

The dashboard and firmware must implement **one versioned protocol/log specification**. The
protocol is schema-driven: signal identifiers, value types, units, source/device identity, node
topology, sample rates, and where each value sits in a CAN frame are metadata (the catalog and
frame table), not assumptions baked into a decoder. Different signals may have different sample rates.

Firmware reports **sensor-frame** values faithfully. Per-node sensor-to-vehicle mounting
transforms are stored as session/configuration metadata and applied consistently by the
dashboard, so remounting a node does not require analysis-code changes.

The canonical specification should define:

- signal/schema descriptors and stable identifiers;
- the CAN ID / arbitration map and node identity scheme;
- scalar, vector, boolean, string/event, and status value types;
- canonical units and display metadata;
- device/session/topology metadata;
- the shared time base, monotonic timestamps, sequence numbers, rollover, and ordering;
- record, CAN-frame, and transport framing, checksums/integrity checks, and recovery;
- heartbeat and health fields (including bus health);
- compatibility rules for older logs and unknown future signals/nodes;
- golden binary/log fixtures used by both repositories.

The initial canonical specification may live in the dashboard app, with generated/copied bindings
or golden fixtures consumed here. Do not let independent, incompatible definitions evolve in the
two codebases, or across nodes.

## Hardware and pin mapping

The board set is chosen (custom PCBs with ESP32-C5-WROOM-1 modules, DAQ-WIRING.md); the
schematics are not done. Per-node GPIO assignments must
come from each node's schematic and are **TBD** until the electronics team confirms them. Do not
hard-code pin numbers or assign line semantics in code, docs, or the protocol until confirmed;
use an explicit unconfigured/TBD placeholder if a build needs one.

Each node will minimally need:

| Function | Interface | Notes |
| --- | --- | --- |
| CAN TX / RX | TWAI | To external CAN transceiver; GPIO **TBD** per node |
| Sensor bus(es) | I2C / SPI / analog | Depends on the node's sensors; **TBD** |
| microSD (Central, and local-logging nodes) | SPI (the ESP32-C5 has no SDMMC host) | **TBD** |
| LoRa radio (Central) | SPI (+ control lines) | SX1262 (an SX127x is also supported); pins **TBD** |
| GPS receiver (Central) | UART, NMEA 0183 | u-blox MAX-M10S; pins **TBD** |
| WiFi (Central, cockpit) | ESP32-C5 radio, 5 GHz | 2.4 GHz fallback by menuconfig |

Electrical voltage levels, transceiver choice, pull-ups, bus termination, card-detect,
interrupt, reset, and power-control details must be verified against the final schematic and
harness before any hardware-initialization code is merged.

## Repository layout

```text
lbrlib/                       # LBRLIB: the library every node is built on (flashed with the nodes)
  cmake/                      #   warnings-as-errors policy
  components/                 #   ESP-IDF components in one-way layers (dev/ci/check_layers.py):
    lbr_base/                 #     1 pure: byte order, CRC, COBS, protocol, CAN codec, health, time servo, log format
    lbr_core/                 #     2 pure: sensors + driver kit, node core, Central core, cockpit core, update, car logic
    lbr_hw/                   #     3 ESP32: CAN (TWAI), clock, reset reason, ADC/pulse/GPIO/UART inputs, OTA, SD log
    lbr_links/                #     3 ESP32: USB, LoRa, WiFi, BLE links, UDP
    lbr_node/                 #     4 roles: a sensor node (LBR_NODE_MAIN),
    lbr_central/              #       the Central (LBR_CENTRAL_MAIN),
    lbr_cockpit/              #       the cockpit (LBR_COCKPIT_MAIN)
  tools/lbrgen.py             #   catalog.toml -> signals, nodes, frame table, plans, can-ids.md tables
  docs/                       #   the LBRLib guides (start at lbrlib/docs/README.md)
car/                          # THIS CAR: the 2026 vehicle, built on lbrlib/
  catalog.toml                #   every node, signal, and CAN frame, declared once
  catalog/                    #   generated from catalog.toml (the "catalog" component; do not edit)
  logic/                      #   the Central's car logic tasks (LBR_TASK)
  cmake/                      #   ESP-IDF version pin check
  nodes/                      #   one ESP-IDF app per physical node (DAQ-WIRING.md)
    sdkconfig.common          #     settings shared by every node
    partitions_ota.csv        #     two app slots (CAN updates) for every sensor node
    central/                  #     CAN logger, time master, GPS, chassis IMU, LoRa, cockpit link
    powertrain/ driver_input/ stress/   # sensor controllers
    corner/                   #     one firmware for the four wheel hub nodes
    cockpit/                  #     driver display over WiFi (every node: ESP32-C5)
    pit/                      #     pit LoRa receiver (Heltec WiFi LoRa 32 V3, ESP32-S3); not a catalog node
dev/                          # DEVELOPMENT ONLY: never built into firmware
  CMakeLists.txt              #   host build: unit tests, fixtures, simulator
  sim/                        #   car simulator: real firmware logic on a simulated car + browser UI
  tests/host/                 #   unit tests of the pure logic + fixture generator
  tests/fixtures/             #   golden fixtures shared with the dashboard app
  ci/                         #   CI-only sdkconfig overlays (not pin maps)
  tools/lbr_decode.py         #   reference decoder: logs, CSV export, streams, USB serial, self-test
  tools/lbr_deploy.py         #   build and deploy: USB flash, updates over CAN (docs/deploying.md)
  tools/lbr_bench.py          #   the same in a browser + settings, live health, SD logs (bench/)
docs/                         # protocol, CAN ids, hardware, sensors, deploying
.idf-version                  # the one ESP-IDF release every build must use
.github/workflows/ci.yml
```

**`lbrlib/` and `car/` go on the car; `dev/` never does.** Node builds only see `lbrlib/` and
`car/`, CI fails if anything in either includes or builds from `dev/` (or if `lbrlib/` depends on
`car/`: the library stays generic), and the bench sensor simulator
(`CONFIG_LBR_SENSOR_SIM`) is compiled into a node only when that bench option is on.

The node runtime, the Central, the cockpit link, and the SD session keeper are pure logic
(`node_core.c`, `gw_core.c`, `cockpit_core.c`, `log_keeper.c`) behind small hardware tables; the
`*_esp.c` files only connect
them to FreeRTOS, TWAI, SD, and the radios. That is what lets the host tests and the
simulator run exactly the code that is flashed.

Each node in `car/nodes/` is a self-contained ESP-IDF project (its own top-level `CMakeLists.txt`
+ `main/`) that pulls in the shared `lbrlib/components/` via `EXTRA_COMPONENT_DIRS` and builds only
what its `main` needs. Every app is one line naming its role (`LBR_NODE_MAIN`,
`LBR_CENTRAL_MAIN`, `LBR_COCKPIT_MAIN`): the slots, their signals and rates, and how each is read
(`input = "io"` from menuconfig, the GPS, or a part driver bound in `main.c`) come from the
catalog. LBRLib is a stack of one-way layers (`lbr_base`, `lbr_core`, `lbr_hw` / `lbr_links`,
the roles) that CI keeps from turning into a web (`dev/ci/check_layers.py`). Adding a node means
adding it and its frames to `car/catalog.toml`, running `lbrlib/tools/lbrgen.py`, copying a
`car/nodes/<name>/` directory, and adding its plan to `dev/tests/host/CMakeLists.txt`.

## Getting started

Everything below runs from the repository root unless it says otherwise. Steps 1 to 3 need no
ESP32 and no ESP-IDF; step 4 builds and flashes the firmware.

### 1. Prerequisites

| For | You need |
| --- | --- |
| tests and simulator (`dev/`) | CMake 3.16+, Ninja, a C11 compiler (gcc or clang), Python 3.8+ |
| firmware (`car/`) | ESP-IDF, **exactly the release in [`.idf-version`](.idf-version)** (currently **v6.1**) |

On Windows, use WSL or MSYS2 (MinGW-w64) for the C build; the simulator UI only needs Python.
Debian/Ubuntu: `sudo apt install cmake ninja-build gcc python3`.

ESP-IDF, with Espressif's installer (EIM) or by hand:

```sh
git clone -b v6.1 --recursive https://github.com/espressif/esp-idf.git ~/esp/esp-idf-v6.1
~/esp/esp-idf-v6.1/install.sh esp32c5,esp32s3   # the car (C5), the pit receiver and bench board (S3)
. ~/esp/esp-idf-v6.1/export.sh        # in every new shell before using idf.py
```

Every node build checks the active IDF against `.idf-version` (`car/cmake/idf_version.cmake`)
and stops on any other release, or on an IDF git checkout that is not exactly on that tag, so
every developer and CI build the same firmware. Moving to a new release is a deliberate change:
update `.idf-version` in its own PR (CI reads its `espressif/idf` container tag from the same
file) and rebuild every node.

### 2. Build and run the tests (no hardware)

```sh
cmake -S dev -B build-dev -G Ninja
cmake --build build-dev
ctest --test-dir build-dev --output-on-failure   # unit tests, golden fixtures, simulator scenarios
ctest --test-dir build-dev -R logging            # one suite (or e.g. -R sim_can_faults)
python3 dev/tools/lbr_decode.py --selftest       # independent decoder vs the golden fixtures
```

The host build uses ASan and UBSan by default (`-DLBR_SANITIZE=OFF` to turn them off).
Regenerate the golden fixtures only for an intended format change:
`cmake --build build-dev --target fixtures`.

### 3. Run the simulator

The simulator ([`dev/sim/README.md`](dev/sim/README.md)) runs every node's real firmware logic on
a simulated car. After step 2:

```sh
python3 dev/sim/ui/server.py                     # then open http://127.0.0.1:8765/
python3 dev/sim/ui/server.py --port 9000 --seed 7 --out /tmp/sim-run   # other port, seed, output
```

In the browser:

- the car from above: the eleven nodes where DAQ-WIRING puts them, every sensor where it sits,
  the CAN trunk (with drops to the wheel hubs) with frames moving along it, and the cockpit's
  5 GHz WiFi link; colors show
  state (green ok, amber degraded or no data, red fault or lost, grey not fitted or off);
- **click a node** for its state, time sync, CAN controller or WiFi link, heartbeat, slots, SD
  card, and links, with buttons to unplug its CAN cable, force bus-off, take the cockpit out of
  WiFi range or add loss, reboot, power it off, change its clock drift, unplug a part, or pull the
  Central's SD card; **click a sensor** to override its value or open the
  circuit; **click the bus** to add noise;
- **Trace commands** on a node, then the **Commands** tab, shows every hardware call its firmware
  makes (CAN sends, ADC/GPIO/UART reads, SD writes, time-sync updates, link packets);
- **Events** lists every event and fault on the bus and scenario results; **Cockpit** shows the
  driver's display; **Console** takes any simulator command (`help` lists them);
- the header has pause, step 100 ms, speed (0.05x to 20x), race or pit driving, seed and
  restart, and **Play scenario**.

Without the browser, run a scenario or a timed run directly:

```sh
build-dev/sim/lbr_sim dev/sim/scenarios/sensor_faults.sim                    # exit status = failed checks
build-dev/sim/lbr_sim --trace corner_fl dev/sim/scenarios/can_faults.sim    # with a node's commands
build-dev/sim/lbr_sim --seed 7 --duration 30                                 # run 30 s, print the state
```

The simulated Central writes real files to `sim-out/` (or `--out`): SD session logs
(`00000001.lbrlog`, ...) and the USB stream. Read them like the car's:

```sh
python3 dev/tools/lbr_decode.py log sim-out/00000001.lbrlog
python3 dev/tools/lbr_decode.py csv sim-out/00000001.lbrlog      # -> sim-out/00000001.csv
python3 dev/tools/lbr_decode.py stream sim-out/usb_stream.bin
```

Scenarios are plain text (`at <seconds> <command>`, `expect ...` checks, `end <seconds>`) in
`dev/sim/scenarios/`; every file there runs in `ctest` and in CI. Add one for each behavior you
change. The command and check reference is in [`dev/sim/README.md`](dev/sim/README.md).

### 4. Build and flash the firmware

Each node is its own ESP-IDF project in `car/nodes/<node>` (`central`, `powertrain`,
`driver_input`, `stress`, `corner`, `cockpit`). Its chip (ESP32-C5 for all of them; LBRLib also
supports the classic ESP32) is set in its `sdkconfig.defaults`. With ESP-IDF exported:

```sh
cd car/nodes/central
idf.py build                             # first build picks the node's chip
idf.py -p /dev/ttyACM0 flash monitor     # C5 boards: built-in USB; COM3 on Windows; Ctrl+] leaves
idf.py menuconfig                        # LBR menus: pins, CAN, SD, inputs, links, bench options
```

Build every node from the repository root (warnings are errors, as in CI):

```sh
for n in central powertrain driver_input stress corner cockpit; do
  (cd car/nodes/$n && idf.py build) || break
done
```

- **Pins** are Kconfig settings that default to `-1` until the schematics confirm them
  (`docs/hardware.md`); the firmware refuses to drive an unset pin and reports it. Set them in
  `menuconfig` per node.
- **Sensors** on analog, pulse, or switch inputs and an NMEA GPS are wired and calibrated in
  `menuconfig` with no code (`docs/sensors.md`).
- **Bench only:** `CONFIG_LBR_SENSOR_SIM=y` feeds simulated sensor data (flagged in every
  heartbeat and log; never race with it). WiFi stays off until its password is set locally:
  `CONFIG_LBR_WIFI_PASSWORD` on the Central and the cockpit; never commit it.
- **Corner position:** flash the `corner` firmware four times with `CONFIG_LBR_CORNER_POSITION`
  set to FL, FR, BL, and BR (CAN nodes 7..10).
- **Link check** (what CI also builds; placeholder pins, not a pin map):
  `idf.py -DLBR_SDKCONFIG_EXTRA=$PWD/../../../dev/ci/sdkconfig.linkcheck build` from a node directory.

**Putting a release on the car** (USB for the Central, over CAN for the sensor nodes, USB for the
cockpit) is a separate checklist: follow [`docs/deploying.md`](docs/deploying.md) step by step.

### 5. Bench tools (real Central)

```sh
python3 dev/tools/lbr_decode.py serial /dev/ttyACM0                     # live view over USB (pip install pyserial)
python3 dev/tools/lbr_decode.py serial /dev/ttyACM0 --cmd LIST          # session files on the SD card
python3 dev/tools/lbr_decode.py serial /dev/ttyACM0 --cmd "DUMP 00000012.lbrlog" --out run.lbrlog
python3 dev/tools/lbr_decode.py log run.lbrlog                             # decode a session log
python3 dev/tools/lbr_decode.py csv run.lbrlog                             # export it to run.csv
```

### Troubleshooting

| Symptom | Fix |
| --- | --- |
| `LBR: this project requires ESP-IDF v6.1 ...` | export the IDF from `.idf-version` (`. ~/esp/esp-idf-v6.1/export.sh`) |
| `... is not checked out at the release tag` | `git -C "$IDF_PATH" checkout v6.1 && git -C "$IDF_PATH" submodule update --init --recursive` |
| `lbr_sim not found` from the UI | build step 2 first, or pass `--sim path/to/lbr_sim` |
| UI port already in use | `python3 dev/sim/ui/server.py --port 9000` |
| a node logs `CAN_PINS_UNSET` / `configuration rejected` | set its pins in `menuconfig`; the log line names the bad setting |

## Test workflow

Before merging firmware changes:

1. run host-side unit tests for protocol encoding/decoding, CAN record (de)serialization, timestamp/sequence rollover, time-base sync, queues, log recovery, and configuration validation;
   and the simulator scenarios, adding one for any behavior the change touches;
2. build every affected node with **warnings treated as errors**;
3. run formatting and static-analysis checks;
4. replay golden fixtures through the dashboard compatibility tests;
5. complete hardware-in-the-loop smoke tests - multi-node CAN acquisition, time sync, Central SD logging, the cockpit WiFi link, LoRa/USB/WiFi/BLE framing, node disconnect/reconnect, bus-off recovery, and fault reporting - when hardware behavior changes.

CI (`.github/workflows/ci.yml`) runs all host tests and simulator scenarios with gcc and clang,
formatting, static analysis, the fixture replay, and builds every node on each pull request. Hardware-in-the-loop
tests may run on a dedicated runner or be recorded as a required release checklist when hardware
is unavailable to CI.

## Reliability rules

- Never silently discard samples or frames. Count and report every queue overflow, dropped CAN frame, or rejected record.
- Prefer continuing full-fidelity SD logging when a live link (LoRa/USB/WiFi/BLE) is absent or slow.
- Keep the Central's log authoritative; local node logs are redundancy, not substitutes for a shared time base.
- Start a session only after configuration is validated; persist the exact configuration and node topology with the log.
- Represent unavailable measurements and calibration explicitly rather than substituting zero.
- Make watchdog resets, brownout/boot reasons, and CAN bus-off events observable in the next session.
- Keep protocol compatibility tests synchronized with the dashboard app, and keep every node on one protocol/CAN-ID version.

## Monstera

<p align="center">
  <img src="docs/assets/monstera-card.svg" alt="Cyrus Nil, founding developer of the LBR vehicle firmware" width="100%">
</p>
