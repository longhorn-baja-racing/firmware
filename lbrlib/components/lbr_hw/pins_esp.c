#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "lbr/board.h"
#include "sdkconfig.h"

/*
 * The ESP side of the pin rules (lbr/pins.h): the table for the chip this
 * image is built for, and whether its USB-Serial-JTAG pins are taken.
 */

static const char *TAG = "lbr_pins";

const lbr_pin_chip_t *lbr_pin_chip(void)
{
#if CONFIG_IDF_TARGET_ESP32C5
    return &lbr_pin_chip_esp32c5;
#elif CONFIG_IDF_TARGET_ESP32S3 && (CONFIG_SPIRAM_MODE_OCT || CONFIG_ESPTOOLPY_OCT_FLASH)
    return &lbr_pin_chip_esp32s3_octal;
#elif CONFIG_IDF_TARGET_ESP32S3
    return &lbr_pin_chip_esp32s3;
#elif CONFIG_IDF_TARGET_ESP32
    return &lbr_pin_chip_esp32;
#else
#error "no pin table for this chip (lbr/pins.h)"
#endif
}

/* USB-Serial-JTAG in use: the console (primary or secondary) or the USB link.
 * Every 2027 board has USB-C on the C5's GPIO 13/14 for its first flash. */
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG ||          \
    CONFIG_LBR_USB_LINK_USB_SERIAL_JTAG
#define USB_FLAGS LBR_PIN_USB_IN_USE
#else
#define USB_FLAGS 0u
#endif

/* Each (role, pin) is reported once per boot: start() retries every 2 s. */
#define SEEN_MAX 32

static struct {
    const char *what;
    int         pin;
} s_seen[SEEN_MAX];
static size_t       s_n_seen;
static portMUX_TYPE s_seen_mux = portMUX_INITIALIZER_UNLOCKED;

static bool first_time(const char *what, int pin)
{
    bool first = true;
    portENTER_CRITICAL(&s_seen_mux);
    for (size_t i = 0; i < s_n_seen; i++) {
        if (s_seen[i].what == what && s_seen[i].pin == pin) {
            first = false;
            break;
        }
    }
    if (first && s_n_seen < SEEN_MAX) {
        s_seen[s_n_seen].what = what;
        s_seen[s_n_seen].pin  = pin;
        s_n_seen++;
    }
    portEXIT_CRITICAL(&s_seen_mux);
    return first;
}

bool lbr_pin_ok(const char *what, int pin, unsigned flags)
{
    const lbr_pin_chip_t *chip = lbr_pin_chip();
    flags |= USB_FLAGS;
    const char *why = lbr_pin_check(chip, pin, flags);
    if (why != NULL) {
        if (first_time(what, pin)) {
            if (pin < 0) {
                ESP_LOGE(TAG, "%s: pin not set (menuconfig); not started", what);
            } else {
                ESP_LOGE(TAG, "%s: GPIO %d %s (%s); not started", what, pin, why, chip->name);
            }
        }
        return false;
    }
    const char *warn = lbr_pin_warning(chip, pin, flags);
    if (warn != NULL && first_time(what, pin)) {
        ESP_LOGW(TAG, "%s: GPIO %d %s", what, pin, warn);
    }
    return true;
}
