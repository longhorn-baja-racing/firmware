# Hardware

> **Status: not finalized.** Per-node GPIO assignments are TBD and must come from each node's
> schematic. Do not hard-code pins or assign line semantics until the electronics team confirms
> them. Every pin below is a Kconfig setting that defaults to `-1`; the firmware refuses to drive
> a pin that is still `-1` and reports it (heartbeat state, `CAN_PINS_UNSET` fault, log text).

## Nodes

The node set, power, and topology are [`DAQ-WIRING.md`](../DAQ-WIRING.md) (2027 layout, from the
electronics team's BOM); the signal list of each node is fixed by its plan (generated from
`car/catalog.toml`). Every node is a custom PCB with an ESP32-C5-WROOM-1 module and, on CAN, an
MCP2562FD transceiver. Nodes 1 (`imu`) and 4 (`temperature`) are retired.

| Node | Module | Power | Links | Sensors | SD card |
| --- | --- | --- | --- | --- | --- |
| `central` | N16R8 | 12 V harness | CAN, LoRa (SX1262), USB, BLE, pit/cockpit WiFi access point | GPS (MAX-M10S, NMEA), chassis IMU (BNO085) | yes (authoritative log) |
| `powertrain` | N8R8 | 12 V harness | CAN | engine speed (spark plug pickup), CVT speed (hall), CVT temperature (MLX90614), fuel flow (pulse) | no |
| `driver_input` | N8R8 | 12 V harness | CAN | brake and gas pedal pots, steering (AS5600 analog out) | no |
| `stress` | N8R8 | 12 V harness | CAN | strain gauges 1..8 (ADS131M08) | no |
| `corner` (x4) | N8R8 | 12 V harness | CAN (FL and BR are the chain ends) | suspension IMU (ISM330DHCX), wheel speed (hall), brake temperature (MLX90614) | no |
| `cockpit` | N8R8 | own battery | WiFi to the Central | own battery level | no |

One `corner` firmware runs on all four wheel hub nodes; `CONFIG_LBR_CORNER_POSITION` (FL, FR, BL,
BR) picks the node id (7..10). Each node's chip is set in its `sdkconfig.defaults`
(`CONFIG_IDF_TARGET`); `idf.py set-target` is only needed to change it.

## Pin settings (Kconfig, all default -1)

Set per node with `idf.py menuconfig` or in that node's `sdkconfig.defaults` once confirmed.

| Function | Settings | Nodes |
| --- | --- | --- |
| CAN (TWAI) | `CONFIG_LBR_CAN_TX_GPIO`, `CONFIG_LBR_CAN_RX_GPIO` (MCP2562FD STBY tied low: no setting) | the eight CAN nodes |
| microSD over SPI | `CONFIG_LBR_SD_SPI_{MOSI,MISO,SCLK,CS}_GPIO`, `CONFIG_LBR_SD_CD_GPIO` | central |
| microSD over SDMMC | `CONFIG_LBR_SD_BUS_SDMMC`, `CONFIG_LBR_SD_SDMMC_4BIT` | only on chips with an SDMMC host (classic ESP32 slot-1 pins); the ESP32-C5 has none, so the car's Central uses SPI |
| LoRa (SPI; radio choice SX1262 (default) or SX127x) | `CONFIG_LBR_LORA_{SCLK,MOSI,MISO,CS,RST}_GPIO`; SX1262: `CONFIG_LBR_LORA_BUSY_GPIO` (required), `CONFIG_LBR_LORA_DIO1_GPIO` (optional, else the IRQ is polled over SPI), `CONFIG_LBR_LORA_TCXO_*` (DIO3 TCXO voltage or none), `CONFIG_LBR_LORA_DIO2_RF_SWITCH`, `CONFIG_LBR_LORA_SX126X_DCDC`; SX127x: `CONFIG_LBR_LORA_DIO0_GPIO` | central (on the C5 it shares the SD card's SPI bus: SCLK/MOSI/MISO must equal the SD pins, own CS; the radio never holds the bus while BUSY is high). TX power up to +22 dBm on the SX1262, +20 on the SX127x |
| USB serial | `CONFIG_LBR_USB_LINK_*`: the C5's built-in USB-Serial-JTAG on GPIO 13/14 (the car; the console too) or UART0 through a bridge chip (`central_s3` bench board; `CONFIG_LBR_USB_BAUD`) | central |
| GPS (NMEA) | `CONFIG_LBR_GPS_{UART_NUM,RX_GPIO,TX_GPIO,BAUD}`, `CONFIG_LBR_GPS_UBLOX_CONFIG` (u-blox M10 setup at boot; needs the TX pin) | central |
| Chassis IMU (BNO085, I2C0 400 kHz) | `CONFIG_LBR_CENTRAL_IMU_{SDA,SCL,INT,RST}_GPIO` (INT = H_INTN, required), `CONFIG_LBR_CENTRAL_IMU_ADDR` (0x4A/0x4B), orientation report choice (game rotation vector by default) | central |
| Wheel hub IMU (ISM330DHCX, SPI2) | `CONFIG_LBR_CORNER_IMU_SPI_{SCLK,MOSI,MISO,CS}_GPIO` | corner |
| IR thermometer (MLX90614, I2C0 100 kHz) | `CONFIG_LBR_CORNER_IR_{SDA,SCL}_GPIO`, `_ADDR`; `CONFIG_LBR_POWERTRAIN_IR_{SDA,SCL}_GPIO`, `_ADDR` | corner (brake), powertrain (CVT) |
| Strain ADC (ADS131M08, SPI2 mode 1, 4 MHz) | `CONFIG_LBR_STRESS_ADC_{SCLK,MOSI,MISO,CS}_GPIO`, `_DRDY_GPIO` and `_SYNC_RST_GPIO` (optional; tie SYNC/RESET high if unwired) | stress |
| On-chip ADC / pulse / digital inputs | `CONFIG_LBR_IO_<SLOT>` input specs (pins inside the spec, see [`sensors.md`](sensors.md)) | powertrain (speeds, fuel flow), driver_input, corner (wheel speed), cockpit battery |

Every pin is a menuconfig setting under the node's own menu (`car/nodes/<app>/main/Kconfig.projbuild`)
or LBRLib's, all -1 until the schematics confirm them. On the ESP32-C5 menuconfig accepts -1..28,
and at start the firmware refuses the flash/PSRAM pins 15..22 and, with USB-Serial-JTAG in use,
USB 13/14, and warns about the strapping pins 2, 3, 7, 25..28 (rules and sources:
[`sensors.md`](sensors.md), "Pin rules"). I2C lines need external 3.3 V pull-ups
(2..4.7 kOhm); the ESP's internal ones are too weak.

`dev/ci/sdkconfig.linkcheck` contains placeholder pins used only so CI can link every
hardware path. It is **not** a pin map (its values follow the proposed GPIO plan and are legal on
a C5 module, but the schematics decide).

Pins exported for one board (for example by the circuit overview) go in
`car/nodes/<app>/sdkconfig.hardware` on the deploy laptop (gitignored, like the sdkconfig).
`dev/tools/lbr_deploy.py` passes that file to every build of the app and refuses to build or deploy
while the sdkconfig holds other values (`--sync-hardware` writes them in); see
[`deploying.md`](deploying.md), section 3.

**ESP32-C5-WROOM-1 pins** (datasheet v1.5): the module brings out GPIO 0..14 and 23..28 only.
GPIO 13/14 are the USB port every board is flashed and watched through (never use them); GPIO 15
is the PSRAM chip select on the R8 modules and 16..22 belong to the flash (not brought out).
GPIO 11/12 are UART0 (the console on the sensor nodes; U0TXD toggles with ROM text at every boot).
Strapping pins: GPIO 26/27/28 select the boot mode (**GPIO28 is BOOT: low at reset = download
mode**; 27 has a pull-up and must be high at reset), 25 and 3 (MTDI) the SDIO edge, 7 the JTAG
source (only with an eFuse set), and 2 is listed too. Keep each one at its reset level: nothing on
the board may pull it the other way while EN rises. The bench tool's Settings page checks a
target's pins against these rules.

## Pit LoRa receiver

`car/nodes/pit` runs on a Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262, V3/V3.2 only: V4 adds an
external PA). Its wiring is fixed by the vendor board and set in its `sdkconfig.defaults`: NSS 8,
SCK 9, MOSI 10, MISO 11, RST 12, BUSY 13, DIO1 14, TCXO on DIO3 at 1.8 V, DIO2 RF switch,
DC-DC. Vext (GPIO 36) powers only the OLED and header and is not used. It forwards every LoRa
packet unchanged over its USB port (the board's CP2102, UART0) and prints a status line once a
second. Its radio settings (frequency, SF, BW, CR, sync word) must match the Central's.

## Wireless

| Setting | Meaning | Nodes |
| --- | --- | --- |
| `CONFIG_LBR_WIFI_5GHZ` | 5 GHz band (default), off = 2.4 GHz | central, cockpit |
| `CONFIG_LBR_WIFI_SSID`, `_PASSWORD`, `_CHANNEL` | the Central's access point (pit link + cockpit) | central, cockpit |
| `CONFIG_LBR_COCKPIT_ENABLE` | push display data to the cockpit | central |

The password defaults to empty, which keeps the network off; set it in a local sdkconfig and never
commit it. The cockpit link is UDP; the protocol is in [`protocol.md`](protocol.md) ("Cockpit
link"). Every other node is on CAN only.

## CAN bus

- Bit rate: `CONFIG_LBR_CAN_BITRATE`, **1 Mbit/s** classic CAN (DAQ-WIRING.md section 6; see the
  budget in [`can-ids.md`](can-ids.md)); every node must match.
- Sample point: `CONFIG_LBR_CAN_SAMPLE_POINT_PERMILL`, 800 (80 %); every node must match. The
  firmware sets the bit timing itself so the C5 boards and the S3 bench board agree exactly: 20
  time quanta of 50 ns, TSEG1 15, TSEG2 4, SJW 4, logged at start.
- One daisy chain of eight nodes: FL hub (end), driver_input, FR hub, central, stress,
  powertrain, BL hub, BR hub (end); twisted pair; a 120 ohm termination behind a solder jumper on
  every board, closed on the two end boards only.
- Transceiver: MCP2562FD on every CAN board: VDD from the 5 V buck, VIO at 3.3 V so TXD/RXD
  connect directly to the ESP32, STBY tied low (internal pull-up: floating means standby). It is
  CAN FD capable; the bus runs classic frames.
- Harness: 12 V, GND, CAN_H, CAN_L in one 4-pin connector, two identical connectors per board,
  keyed against reverse polarity (rules B.10.2.3). Each board: reverse polarity and transient
  protection, 12 V -> 5 V buck, 5 V -> 3.3 V regulator. The run to each wheel hub crosses the
  suspension travel: flex-rated cable, strain relief, and a sealed connector.

## Board and memory

- Modules: ESP32-C5-WROOM-1-N8R8 (8 MB flash, 8 MB PSRAM) everywhere, N16R8 (16 MB flash) on the
  Central; the pit receiver (ESP32-S3FN8) has 8 MB. Flash sizes and partition tables:

  | Board | Flash | Table | App slots | Core dump |
  | --- | --- | --- | --- | --- |
  | sensor nodes (powertrain, driver_input, stress, corner x4) | 8 MB | `car/nodes/partitions_ota.csv` | 2 x 3.5 MB (updates over CAN) | 128 KB |
  | Central (and the `central_s3` bench board, 16 MB) | 16 MB | `car/nodes/central/partitions.csv` | 2 x 7 MB (USB or WiFi) | 256 KB |
  | cockpit | 8 MB | `car/nodes/cockpit/partitions.csv` | 1 x 6 MB (USB only) | 128 KB |
  | pit receiver | 8 MB | `car/nodes/pit/partitions.csv` | 1 x 6 MB (USB only) | 128 KB |

  Today's images are 0.25 to 1.6 MB. A board flashed with an older table (4 MB, no core dump) needs
  one USB flash to get the new one ([`deploying.md`](deploying.md), section 4); updates over CAN
  do not change the table.
- **Core dumps:** a panic writes an ELF core dump (SHA-256 checked) to the board's `coredump`
  partition (`CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH` in `car/nodes/sdkconfig.common`); the reset
  reason (`PANIC`) is reported next boot and the dump stays until read over USB:
  `python dev/tools/lbr_deploy.py coredump <target> --port <port>` ([`deploying.md`](deploying.md),
  section 6).
- **PSRAM:** enabled on the Central (`CONFIG_SPIRAM`, required) and the cockpit (display
  buffers). Measured 2026-11-29 on an ESP32-S3 bench board: the WiFi access point took about 94 KB
  of internal RAM and BLE about 66 KB, leaving about 3 KB, so later tasks could not start; the C5
  Central build has about 111 KB of internal RAM after the image loads. With PSRAM, heap
  allocations above 16 KB and the WiFi/lwIP buffers go there. Measure free internal heap on the
  N16R8 at bring-up. The sensor nodes need no PSRAM (about 30 % of internal RAM).
- Every board needs a way to be flashed the first time ([`deploying.md`](deploying.md)): USB-C on
  the C5's native USB (GPIO 13/14; the laptop sees `/dev/ttyACM0`), plus a BOOT button on GPIO28
  (with its pull-up: low at reset = download mode) and a RESET (EN) button, for a board whose
  firmware no longer answers on USB. Or a UART header with BOOT and EN.
- The Central runs WiFi, BLE, CAN, SD, LoRa, and GPS together; its WiFi IRAM optimizations are
  moved to flash (`car/nodes/central/sdkconfig.defaults`).
- The TWAI interrupt is cache-safe (`CONFIG_TWAI_ISR_CACHE_SAFE`), so CAN reception and time
  sync keep running while flash is written (OTA, config push, boot counter).
- The cockpit is the only battery-powered node and must last a 4 hour endurance race plus margin.
  Battery sizing depends on measured average current; WiFi stays at `WIFI_PS_NONE` for latency,
  and power save is not accepted unless the on-car link meets its latency target with it enabled.
  Software reports its battery once per second; warnings are 20% low and 10% critical. The pack
  must be OEM-built with a rigid enclosure and charged off the car with its OEM charger (rules
  B.10.1.1.2, B.10.1.1.6).

## To verify against the final schematic and harness before bring-up (#15)

- [ ] the Central's internal RAM with WiFi, BLE, SD, LoRa, CAN, and GPS all running (see Board
      and memory: needs PSRAM or fewer links)
- [ ] per-node GPIO for every setting above (ESP32-C5 analog inputs on ADC1 pins 1..6; pins
      15..22 belong to flash and PSRAM; avoid the strapping pins and USB 13/14; see "ESP32-C5-WROOM-1
      pins" above and docs/gpio-plan.md)
- [ ] BOOT (GPIO28) with a pull-up and a button, and RESET (EN), on every board
- [ ] dividers that keep every analog input inside 0..3300 mV (the C5 ADC at 12 dB attenuation,
      which the firmware uses: about +/-15 mV, datasheet Table 5-6), with margin for the
      `lo=`/`hi=` fault windows, and conditioning (pull-ups, filtering) on pulse pickups (the
      firmware adds a 500 ns glitch filter, not a substitute)
- [ ] cockpit buttons (2) and status LEDs (2): function and pins (no firmware or setting yet)
- [ ] voltage levels and pull-ups on CAN, SD, sensor buses
- [ ] CAN at 1 Mbit/s: the 80 % sample point against the measured loop delay, the termination
      jumpers (closed on FL and BR only), and the chain order; MCP2562FD VIO at 3.3 V and STBY
      low; CAN TX not on GPIO 11 (U0TXD prints at every reset)
- [ ] the wheel hub harness: flex life over the suspension travel, connector sealing, and
      shielding near the brakes
- [ ] SD card-detect, SX1262 reset/BUSY/DIO1 wiring, power control of radios and sensors; the
      SX1262 module's TCXO (DIO3, which voltage), RF switch (DIO2), and DC-DC inductor
- [ ] the spark plug pickup's conditioning circuit; pull-ups on the hall and flow sensor outputs
- [ ] MAX-M10S reaches 10 Hz at 115200 after a cold boot without V_BCKP (the Central sets it up
      at every boot; its RX must be wired to the Central's GPS TX pin)
- [ ] BNO085: PS0/PS1 to GND for I2C, BOOTN pulled up, H_INTN to a GPIO (required: the driver
      does not start without it); H_INTN serviced fast enough at 100 Hz (the datasheet wants it
      within about 10 ms: watch the driver's sequence error and gap counters; if they climb, move
      the reads to an H_INTN interrupt task)
- [ ] ADS131M08 input common mode: at gains of 8 and above both inputs must stay at or below
      AVDD - 1.8 V (datasheet 6.3), so excite the bridges at about 2.5 V (the default; the
      driver refuses gain >= 8 above 3000 mV), or use gain 4 or below; consider REFIN from the
      excitation (ratiometric) and an RC anti-alias filter
- [ ] ISM330DHCX INT1 left open or pulled down at power-on (never pulled up)
- [ ] the Central's shared SPI bus (SD card + LoRa radio on the ESP32-C5's one SPI host)
- [ ] brownout threshold vs the vehicle supply (brownout resets are reported next boot)
- [ ] 5 GHz range from the cockpit to the Central, on the car, and the 2.4 GHz fallback
