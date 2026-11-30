#include "lbr/pins.h"
#include "lbr_test.h"

/* Pin rules (lbr/pins.h), against the ESP32-C5 / ESP32-S3 datasheets and the
 * ESP32-C5-WROOM-1 pin table. */

static void test_c5(void)
{
    const lbr_pin_chip_t *c = &lbr_pin_chip_esp32c5;
    /* The module's pins: GPIO 0..14 and 23..28. */
    for (int g = 0; g <= 12; g++) {
        CHECK(lbr_pin_check(c, g, LBR_PIN_OUTPUT | LBR_PIN_USB_IN_USE) == NULL);
    }
    for (int g = 23; g <= 28; g++) {
        CHECK(lbr_pin_check(c, g, LBR_PIN_OUTPUT | LBR_PIN_USB_IN_USE) == NULL);
    }
    /* 15..22: in-package flash and PSRAM (15 = PSRAM CS on the R8 modules). */
    for (int g = 15; g <= 22; g++) {
        CHECK(lbr_pin_check(c, g, 0) != NULL);
    }
    /* 29 and up do not exist (29 GPIOs). */
    CHECK(lbr_pin_check(c, 29, 0) != NULL);
    CHECK(lbr_pin_check(c, 48, 0) != NULL);
    CHECK(lbr_pin_check(c, 64, 0) != NULL);
    /* 13/14 are USB D-/D+: refused only while USB-Serial-JTAG is in use. */
    CHECK(lbr_pin_check(c, 13, LBR_PIN_USB_IN_USE) != NULL);
    CHECK(lbr_pin_check(c, 14, LBR_PIN_USB_IN_USE) != NULL);
    CHECK(lbr_pin_check(c, 13, 0) == NULL);
    /* Unset: refused unless optional. */
    CHECK(lbr_pin_check(c, -1, 0) != NULL);
    CHECK(lbr_pin_check(c, -1, LBR_PIN_OPTIONAL) == NULL);
    CHECK(lbr_pin_warning(c, -1, LBR_PIN_OPTIONAL) == NULL);
    /* Strapping pins pass with a warning: 2, 3, 7, 25, 26, 27, 28. */
    static const int strap[] = {2, 3, 7, 25, 26, 27, 28};
    for (size_t i = 0; i < sizeof strap / sizeof strap[0]; i++) {
        CHECK(lbr_pin_check(c, strap[i], LBR_PIN_OUTPUT) == NULL);
        CHECK(lbr_pin_warning(c, strap[i], LBR_PIN_OUTPUT) != NULL);
    }
    CHECK(lbr_pin_warning(c, 4, LBR_PIN_OUTPUT) == NULL);
    CHECK(lbr_pin_warning(c, 23, LBR_PIN_OUTPUT | LBR_PIN_QUIET_AT_BOOT) == NULL);
    /* U0TXD (11) prints at reset: a warning for CAN TX only. */
    CHECK(lbr_pin_warning(c, 11, LBR_PIN_OUTPUT | LBR_PIN_QUIET_AT_BOOT) != NULL);
    CHECK(lbr_pin_warning(c, 11, LBR_PIN_OUTPUT) == NULL);
    /* No warning for a refused pin (the error says it all). */
    CHECK(lbr_pin_warning(c, 18, 0) == NULL);
}

static void test_s3(void)
{
    const lbr_pin_chip_t *q = &lbr_pin_chip_esp32s3;
    const lbr_pin_chip_t *o = &lbr_pin_chip_esp32s3_octal;
    /* The pit receiver's Heltec V3 wiring: 8..14 are fine. */
    for (int g = 8; g <= 14; g++) {
        CHECK(lbr_pin_check(q, g, LBR_PIN_OUTPUT) == NULL);
    }
    /* 22..25 do not exist; 26..32 flash/PSRAM; 33..37 too with octal parts. */
    for (int g = 22; g <= 32; g++) {
        CHECK(lbr_pin_check(q, g, 0) != NULL);
    }
    CHECK(lbr_pin_check(q, 33, 0) == NULL);
    for (int g = 33; g <= 37; g++) {
        CHECK(lbr_pin_check(o, g, 0) != NULL);
    }
    CHECK(lbr_pin_check(o, 38, 0) == NULL);
    CHECK(lbr_pin_check(q, 48, 0) == NULL);
    CHECK(lbr_pin_check(q, 49, 0) != NULL);
    /* USB 19/20; strapping 0, 3, 45, 46. */
    CHECK(lbr_pin_check(q, 19, LBR_PIN_USB_IN_USE) != NULL);
    CHECK(lbr_pin_check(q, 20, 0) == NULL);
    CHECK(lbr_pin_warning(q, 0, 0) != NULL);
    CHECK(lbr_pin_warning(q, 46, 0) != NULL);
    CHECK(lbr_pin_warning(q, 43, LBR_PIN_QUIET_AT_BOOT) != NULL);
}

static void test_esp32(void)
{
    const lbr_pin_chip_t *c = &lbr_pin_chip_esp32;
    CHECK(lbr_pin_check(c, 6, 0) != NULL);  /* flash */
    CHECK(lbr_pin_check(c, 34, 0) == NULL); /* input only: fine as an input */
    CHECK(lbr_pin_check(c, 34, LBR_PIN_OUTPUT) != NULL);
    CHECK(lbr_pin_check(c, 20, 0) != NULL);   /* not bonded out */
    CHECK(lbr_pin_warning(c, 12, 0) != NULL); /* MTDI strap */
}

int main(void)
{
    RUN(test_c5);
    RUN(test_s3);
    RUN(test_esp32);
    TEST_MAIN_END();
}
