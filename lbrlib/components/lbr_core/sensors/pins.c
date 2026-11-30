#include "lbr/pins.h"

/* Pin tables and checks (lbr/pins.h); sources there. */

#define BIT(g)        (1ull << (g))
#define RANGE(lo, hi) (((hi) >= 63 ? ~0ull : (BIT((hi) + 1) - 1u)) & ~(BIT(lo) - 1u))

const lbr_pin_chip_t lbr_pin_chip_esp32 = {
    .name       = "esp32",
    .exists     = RANGE(0, 39) & ~BIT(20) & ~BIT(24) & ~RANGE(28, 31),
    .flash      = RANGE(6, 11),
    .usb        = 0,
    .strap      = BIT(0) | BIT(2) | BIT(5) | BIT(12) | BIT(15),
    .input_only = RANGE(34, 39),
    .uart0_tx   = 1,
};

const lbr_pin_chip_t lbr_pin_chip_esp32c5 = {
    .name       = "esp32c5",
    .exists     = RANGE(0, 28),
    .flash      = RANGE(15, 22),
    .usb        = BIT(13) | BIT(14),
    .strap      = BIT(2) | BIT(3) | BIT(7) | RANGE(25, 28),
    .input_only = 0,
    .uart0_tx   = 11,
};

const lbr_pin_chip_t lbr_pin_chip_esp32s3 = {
    .name       = "esp32s3",
    .exists     = RANGE(0, 21) | RANGE(26, 48),
    .flash      = RANGE(26, 32),
    .usb        = BIT(19) | BIT(20),
    .strap      = BIT(0) | BIT(3) | BIT(45) | BIT(46),
    .input_only = 0,
    .uart0_tx   = 43,
};

const lbr_pin_chip_t lbr_pin_chip_esp32s3_octal = {
    .name       = "esp32s3 (octal flash/PSRAM)",
    .exists     = RANGE(0, 21) | RANGE(26, 48),
    .flash      = RANGE(26, 37),
    .usb        = BIT(19) | BIT(20),
    .strap      = BIT(0) | BIT(3) | BIT(45) | BIT(46),
    .input_only = 0,
    .uart0_tx   = 43,
};

static bool has(uint64_t set, int pin)
{
    return pin >= 0 && pin < 64 && (set & BIT((unsigned)pin)) != 0;
}

const char *lbr_pin_check(const lbr_pin_chip_t *chip, int pin, unsigned flags)
{
    if (pin < 0) {
        return (flags & LBR_PIN_OPTIONAL) != 0 ? NULL : "unset (-1)";
    }
    if (!has(chip->exists, pin)) {
        return "no such GPIO on this chip";
    }
    if (has(chip->flash, pin)) {
        return "belongs to the flash/PSRAM";
    }
    if ((flags & LBR_PIN_USB_IN_USE) != 0 && has(chip->usb, pin)) {
        return "is a USB-Serial-JTAG pin (D-/D+) and USB is in use";
    }
    if ((flags & LBR_PIN_OUTPUT) != 0 && has(chip->input_only, pin)) {
        return "is input only";
    }
    return NULL;
}

const char *lbr_pin_warning(const lbr_pin_chip_t *chip, int pin, unsigned flags)
{
    if (pin < 0 || lbr_pin_check(chip, pin, flags) != NULL) {
        return NULL;
    }
    if ((flags & LBR_PIN_QUIET_AT_BOOT) != 0 && pin == chip->uart0_tx) {
        return "is U0TXD: the ROM prints boot text on it at every reset";
    }
    if (has(chip->strap, pin)) {
        return "is a strapping pin: the circuit must hold its boot level through reset";
    }
    return NULL;
}
