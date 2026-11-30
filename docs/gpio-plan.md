# GPIO plan (proposed, 2026-11-30)

A pin assignment for every 2027 board, for the electronics team to start the schematics from.
It is a **proposal**: once a schematic is final, the pins in it win, and the firmware takes them
from menuconfig (nothing is hard-coded; every pin setting defaults to -1, "not fitted"). The
menuconfig lines for each board are at the end of its section.

Sources: ESP32-C5 Series datasheet v1.5 (section 2.3 pin restrictions, section 3 boot
configurations), ESP32-C5-WROOM-1/1U datasheet v1.3 (Table 3-1 pin definitions), the ESP-IDF
v6.1 GPIO notes for the C5.

## 1. Rules for every board

**Pins on the module.** The ESP32-C5-WROOM-1 brings out GPIO 0-14 and 23-28 (21 pins). Pin 19 is
NC/IO15: on the N8R8 and N16R8 modules GPIO15 is the PSRAM chip select inside the module, so
leave pin 19 unconnected. GPIO 16-22 are the flash/PSRAM bus and are not on the module pins.

| GPIO | Restriction | Use it for |
| --- | --- | --- |
| 13, 14 | USB D- / D+ (USB-Serial-JTAG) | the USB-C connector on every board, nothing else |
| 28 | boot mode: **low at reset = download mode** (internal pull-up) | the BOOT button only: 10 k pull-up to 3.3 V, button to GND |
| 27 | boot mode: must be high at reset (internal pull-up) | a signal that idles high: an SPI chip select with a 10 k pull-up |
| 26 | boot mode, only when 27 and 28 are both low | free (27 is held high) |
| 25, 3 | SDIO clock edge at reset (no effect on SPI boot) | free |
| 7 | JTAG source at reset (only with an eFuse burnt; ours are not) | free |
| 2 | listed as strapping (JTAG MTMS) | free |
| 11 | UART0 TX: **the ROM prints boot text on it at every reset** | an output that may toggle during boot (a reset line, a chip select). Never CAN TX, never an input |
| 12 | UART0 RX (pull-up at reset) | an input |
| 1-6 | ADC1 channels 0-5 (the C5 has no ADC2) | analog inputs; 0-3300 mV at 12 dB, +/-15 mV |
| 0, 1 | 32 kHz crystal pins (not used) | free |

- **Pulse inputs** (hall sensors, spark pickup, fuel flow) go on non-strapping pins with an
  external pull-up, so a sensor holding its line low at power-up can never change the boot mode.
- **CAN:** TX on GPIO23, RX on GPIO24 on every board. GPIO23 is not driven during boot and the
  MCP2562FD has a pull-up on TXD, so the board stays recessive (silent) while it boots.
- **SPI:** the C5 has one general-purpose SPI host. Use its native pins on every board that has
  SPI: SCLK 6, MOSI 7, MISO 2, first CS 10. Every chip select gets a 10 k pull-up.
- **I2C:** SDA 8, SCL 9, with 4.7 k pull-ups to 3.3 V on the board.
- **Sensor boards** (all but the Central): keep GPIO11/12 free and bring them, GND and 3.3 V out
  to a 4-pin debug header (UART0 console at 115200). The Central uses them (its console is USB).
- **EN:** 10 k pull-up and 1 uF to GND, plus a reset button. Never leave EN floating.
- **Sync probe** (`CONFIG_LBR_SYNC_PROBE_GPIO`, optional): a test pad for scoping time sync.

## 2. Wheel hub PCB (4x, `corner`)

| Signal | GPIO | Notes |
| --- | --- | --- |
| CAN TX / RX | 23 / 24 | MCP2562FD TXD / RXD |
| ISM330DHCX SCLK / MOSI (SDI) / MISO (SDO) / CS | 6 / 7 / 2 / 10 | SPI mode 3; CS 10 k pull-up |
| ISM330DHCX INT1 | not connected | the firmware polls. Leave INT1 unconnected or pulled low: it must not be high at power-up (ISM330DHCX datasheet) |
| MLX90614 SDA / SCL | 8 / 9 | 4.7 k pull-ups to 3.3 V; 3 V part |
| Wheel speed hall | 0 | 10 k pull-up to 3.3 V (open-collector sensor), 1 k series + 1 nF to GND |
| Sync probe pad | 26 | optional |
| BOOT | 28 | |
| USB | 13 / 14 | |
| Debug header | 11 / 12 | UART0 |

Spare: 1, 3, 4, 5, 25, 27.

```
CONFIG_LBR_CAN_TX_GPIO=23
CONFIG_LBR_CAN_RX_GPIO=24
CONFIG_LBR_CORNER_IMU_SPI_SCLK_GPIO=6
CONFIG_LBR_CORNER_IMU_SPI_MOSI_GPIO=7
CONFIG_LBR_CORNER_IMU_SPI_MISO_GPIO=2
CONFIG_LBR_CORNER_IMU_SPI_CS_GPIO=10
CONFIG_LBR_CORNER_IR_SDA_GPIO=8
CONFIG_LBR_CORNER_IR_SCL_GPIO=9
CONFIG_LBR_IO_WHEEL="pulse gpio=0 scale=<60 / pulses per rev> stall_ms=1000"
```

## 3. Central Controller (`central`)

The busiest board: 17 of its 19 usable pins are taken, so follow this closely or re-plan the
whole board. The SD card and the LoRa radio share the one SPI bus.

| Signal | GPIO | Notes |
| --- | --- | --- |
| CAN TX / RX | 23 / 24 | |
| SPI SCLK / MOSI / MISO | 6 / 7 / 2 | shared by the microSD and the SX1262 |
| microSD CS | 10 | 10 k pull-up; also pull up the card's DAT1/DAT2 (unused in SPI mode) |
| microSD card detect | 1 | switch to GND, 10 k pull-up |
| SX1262 NSS | 27 | 10 k pull-up (also keeps GPIO27 high at reset, as it must be) |
| SX1262 NRESET | 26 | |
| SX1262 BUSY | 25 | input |
| SX1262 DIO1 | 12 | input (interrupt) |
| SX1262 DIO2 / DIO3 | not to the ESP | DIO2 drives the module's RF switch, DIO3 its TCXO (tell the firmware the TCXO voltage) |
| GPS TX (to MAX-M10S RXD) | 5 | the firmware configures the GPS at every boot, so this wire is required |
| GPS RX (from MAX-M10S TXD) | 3 | |
| BNO085 SDA / SCL | 8 / 9 | 4.7 k pull-ups; BNO085 PS0 and PS1 to GND (I2C), BOOTN 10 k pull-up |
| BNO085 H_INTN | 4 | required: the driver reads the IMU when it signals data |
| BNO085 NRST | 11 | 10 k pull-up; the ROM boot text on GPIO11 only resets the IMU, which the firmware resets at start anyway |
| Sync probe pad / GPS PPS | 0 | the one spare pin |
| BOOT | 28 | |
| USB | 13 / 14 | USB-C: console, laptop link, flashing |

Spare: 0 (only).

```
CONFIG_LBR_CAN_TX_GPIO=23
CONFIG_LBR_CAN_RX_GPIO=24
CONFIG_LBR_SD_SPI_SCLK_GPIO=6
CONFIG_LBR_SD_SPI_MOSI_GPIO=7
CONFIG_LBR_SD_SPI_MISO_GPIO=2
CONFIG_LBR_SD_SPI_CS_GPIO=10
CONFIG_LBR_SD_CD_GPIO=1
CONFIG_LBR_LORA_SCLK_GPIO=6
CONFIG_LBR_LORA_MOSI_GPIO=7
CONFIG_LBR_LORA_MISO_GPIO=2
CONFIG_LBR_LORA_CS_GPIO=27
CONFIG_LBR_LORA_RST_GPIO=26
CONFIG_LBR_LORA_BUSY_GPIO=25
CONFIG_LBR_LORA_DIO1_GPIO=12
CONFIG_LBR_GPS_TX_GPIO=5
CONFIG_LBR_GPS_RX_GPIO=3
CONFIG_LBR_CENTRAL_IMU_SDA_GPIO=8
CONFIG_LBR_CENTRAL_IMU_SCL_GPIO=9
CONFIG_LBR_CENTRAL_IMU_INT_GPIO=4
CONFIG_LBR_CENTRAL_IMU_RST_GPIO=11
CONFIG_LBR_SYNC_PROBE_GPIO=0
```

## 4. Powertrain Controller (`powertrain`)

| Signal | GPIO | Notes |
| --- | --- | --- |
| CAN TX / RX | 23 / 24 | |
| Engine speed (spark pickup) | 0 | after the clamp/comparator or optocoupler stage, a clean 3.3 V square wave |
| CVT speed hall | 1 | 10 k pull-up, 1 k series + 1 nF |
| Fuel flow pulse | 4 | 10 k pull-up, 1 k series + 1 nF |
| MLX90614 SDA / SCL (CVT temp) | 8 / 9 | 4.7 k pull-ups |
| Sync probe pad | 26 | optional |
| BOOT / USB / debug | 28 / 13, 14 / 11, 12 | |

Spare: 2, 3, 5, 6, 7, 10, 25, 27.

```
CONFIG_LBR_CAN_TX_GPIO=23
CONFIG_LBR_CAN_RX_GPIO=24
CONFIG_LBR_IO_SPEEDS="pulse gpio=0 scale=<60 / sparks per rev>; pulse gpio=1 scale=<60 / pulses per rev>"
CONFIG_LBR_IO_FUEL="pulse gpio=4 scale=<60000 / pulses per L>"
CONFIG_LBR_POWERTRAIN_IR_SDA_GPIO=8
CONFIG_LBR_POWERTRAIN_IR_SCL_GPIO=9
```

## 5. Driver Inputs PCB (`driver_input`)

| Signal | GPIO | Notes |
| --- | --- | --- |
| CAN TX / RX | 23 / 24 | |
| Brake pedal pot | 1 (ADC1_CH0) | pot across the board's 3.3 V and GND (ratiometric), 1 k series + 100 nF at the pin |
| Gas pedal pot | 4 (ADC1_CH3) | same |
| Steering, AS5600 OUT | 5 (ADC1_CH4) | set the AS5600 output to 10-90 % of 3.3 V, so an open wire reads out of range |
| BOOT / USB / debug | 28 / 13, 14 / 11, 12 | |

Spare: 0, 2, 3, 6 (ADC1_CH5), 7, 8, 9, 10, 25, 26, 27.

```
CONFIG_LBR_CAN_TX_GPIO=23
CONFIG_LBR_CAN_RX_GPIO=24
CONFIG_LBR_IO_INPUTS="adc gpio=1 ...; adc gpio=4 ...; adc gpio=5 ..."
```

(the `mv0/v0/mv1/v1` calibration of each channel comes from the bench, docs/sensors.md)

## 6. Strain PCB (`stress`)

| Signal | GPIO | Notes |
| --- | --- | --- |
| CAN TX / RX | 23 / 24 | |
| ADS131M08 SCLK / DIN / DOUT / CS | 6 / 7 / 2 / 10 | SPI mode 1; CS 10 k pull-up |
| ADS131M08 DRDY | 4 | input, active low |
| ADS131M08 SYNC/RESET | 5 | 10 k pull-up so the ADC runs while the ESP boots |
| ADS131M08 CLKIN | not to the ESP | from the 8.192 MHz oscillator |
| BOOT / USB / debug | 28 / 13, 14 / 11, 12 | |

Spare: 0, 1, 3, 8, 9, 25, 26, 27. Bridge excitation 2.5 V or less (DAQ-WIRING.md).

```
CONFIG_LBR_CAN_TX_GPIO=23
CONFIG_LBR_CAN_RX_GPIO=24
CONFIG_LBR_STRESS_ADC_SCLK_GPIO=6
CONFIG_LBR_STRESS_ADC_MOSI_GPIO=7
CONFIG_LBR_STRESS_ADC_MISO_GPIO=2
CONFIG_LBR_STRESS_ADC_CS_GPIO=10
CONFIG_LBR_STRESS_ADC_DRDY_GPIO=4
CONFIG_LBR_STRESS_ADC_SYNC_RST_GPIO=5
```

## 7. Cockpit PCB (`cockpit`)

Not on CAN. The display, button, and LED pins have no menuconfig settings yet (firmware TBD); this
reserves them.

| Signal | GPIO | Notes |
| --- | --- | --- |
| Display SCLK / MOSI / CS | 6 / 7 / 10 | MISO 2 only if the display or a touch controller needs it |
| Display D/C / RESET | 8 / 9 | |
| Display backlight | 0 | PWM (dimming) through a transistor if it draws more than ~20 mA |
| Button 1 / 2 | 4 / 5 | to GND, 10 k pull-up + 100 nF |
| LED 1 / 2 | 23 / 24 | active high through a resistor |
| Battery sense | 1 (ADC1_CH0) | divider so a full cell stays under 3.0 V (e.g. 100 k / 100 k for 1S Li-ion), 100 nF at the pin |
| Charger status (optional) | 3 | open-drain CHG flag, 10 k pull-up |
| BOOT / USB | 28 / 13, 14 | USB-C: flashing (the cockpit is updated over USB only) |

Spare: 2, 11, 12, 25, 26, 27.

```
CONFIG_LBR_IO_BATTERY="adc gpio=1 ..."
```

## 8. Pit receiver (Heltec WiFi LoRa 32 V3)

Fixed by the board; `car/nodes/pit/sdkconfig.defaults` already sets them (SX1262 NSS 8, SCK 9,
MOSI 10, MISO 11, RST 12, BUSY 13, DIO1 14; USB through the CP2102 on UART0).

## 9. Checklist before a schematic is final

- Nothing on GPIO 15-22, pin 19 unconnected.
- GPIO28 only on the BOOT button; GPIO27 pulled up; CAN TX not on GPIO11.
- Every CS line pulled up; I2C pull-ups present; pulse inputs pulled up and filtered.
- One spare GPIO or test pad per board if the layout allows (the Central has exactly one).
- Then put the board's pins in the deploy laptop's sdkconfig (`lbr_deploy.py menuconfig <node>`);
  the bench tool's Settings page checks them against these rules.
