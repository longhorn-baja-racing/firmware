#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Which GPIOs a board may give to a role (a bus line, a chip select, an
 * interrupt input, ...). Pure and host-tested; the ESP side (lbr_pin_ok in
 * lbr/board.h) picks the table for the chip it is built for and checks every
 * pin from Kconfig before any GPIO or bus driver sees it, so a pin that
 * belongs to flash, PSRAM, or the USB port fails the part's start with a
 * clear reason instead of hanging or crashing the board.
 *
 * Sources:
 *   ESP32-C5: ESP32-C5 datasheet v1.5, section 3 (pins, strapping pins);
 *     ESP32-C5-WROOM-1 datasheet v1.3, Table 3-1: the module brings out
 *     GPIO 0..14 and 23..28; GPIO 15..22 serve the in-package flash and PSRAM
 *     (GPIO 15 is the PSRAM CS on the R8 modules, pad NC); GPIO 13/14 are
 *     USB D-/D+; GPIO 11 is U0TXD (ROM boot text at every reset).
 *     Strapping: GPIO 2, 7, 25, 27, 28 (ESP-IDF "GPIO & RTC GPIO", ESP32-C5);
 *     the datasheet also samples GPIO 3 (MTDI) and 26 at reset.
 *   ESP32-S3: ESP32-S3 datasheet, section 2 (pin overview): GPIO 0..21 and
 *     26..48 exist; 26..32 are the SPI flash / PSRAM pins, 33..37 too with
 *     octal flash or PSRAM; 19/20 are USB D-/D+; 43 is U0TXD; strapping
 *     GPIO 0, 3, 45, 46.
 *   ESP32: GPIO 0..39 less 20, 24, 28..31; 6..11 flash; 34..39 input only;
 *     strapping 0, 2, 5, 12, 15; U0TXD 1.
 */

typedef struct {
    const char *name;
    uint64_t    exists;     /* bit g = GPIO g is bonded out */
    uint64_t    flash;      /* flash / PSRAM: never usable */
    uint64_t    usb;        /* USB-Serial-JTAG D-/D+ */
    uint64_t    strap;      /* sampled at reset: usable, with care (warning) */
    uint64_t    input_only; /* no output driver */
    int8_t      uart0_tx;   /* prints ROM text at every reset (-1 = none) */
} lbr_pin_chip_t;

extern const lbr_pin_chip_t lbr_pin_chip_esp32;
extern const lbr_pin_chip_t lbr_pin_chip_esp32c5;
extern const lbr_pin_chip_t lbr_pin_chip_esp32s3;       /* quad flash and PSRAM */
extern const lbr_pin_chip_t lbr_pin_chip_esp32s3_octal; /* octal flash or PSRAM */

enum {
    LBR_PIN_OUTPUT        = 1u << 0, /* the role drives the pin (or is open-drain) */
    LBR_PIN_OPTIONAL      = 1u << 1, /* -1 (not wired) is fine */
    LBR_PIN_USB_IN_USE    = 1u << 2, /* the app uses USB-Serial-JTAG: its pins are taken */
    LBR_PIN_QUIET_AT_BOOT = 1u << 3, /* must not toggle at reset (CAN TX): warn on U0TXD */
};

/*
 * Can `pin` serve a role with `flags` on `chip`? NULL if so (also for -1 with
 * LBR_PIN_OPTIONAL), else a short reason ("unset", "flash/PSRAM pin", ...).
 */
const char *lbr_pin_check(const lbr_pin_chip_t *chip, int pin, unsigned flags);

/*
 * A warning for a pin that passed lbr_pin_check, or NULL: a strapping pin
 * (the board must hold it at its boot level through reset), or U0TXD for a
 * LBR_PIN_QUIET_AT_BOOT role (the ROM prints on it at every reset).
 */
const char *lbr_pin_warning(const lbr_pin_chip_t *chip, int pin, unsigned flags);
