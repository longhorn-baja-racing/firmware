#include <stdio.h>

#include "lbr.h"
#include "lbr/part_ads131m08_esp.h"
#include "sdkconfig.h"
#include "stress_plan.h"

/*
 * Stress Controller (ESP32-C5, CAN node 5): strain gauges 1..8 on an ADS131M08
 * bridge ADC (8.192 MHz oscillator on CLKIN, bridge completion on the PCB).
 *
 * Everything is the shared node runtime (lbrlib/components/lbr_node). The
 * ADS131M08 driver (lbr/part_ads131m08_esp.h) reads all eight channels at the
 * slot's 100 Hz; its pins, PGA gain, bridge type, excitation, gauge factor,
 * and zero offsets come from menuconfig (main/Kconfig.projbuild, menu "LBR
 * stress node"). The calibration is recorded in every session
 * (sensor.0.params); while the zero offsets are unset the slot reports
 * uncalibrated in the heartbeat and the values still go out. A malformed
 * zero setting puts the node in CONFIG_INVALID with the reason.
 */

static lbr_ads131m08_t adc = {
    .sclk_gpio     = CONFIG_LBR_STRESS_ADC_SCLK_GPIO,
    .mosi_gpio     = CONFIG_LBR_STRESS_ADC_MOSI_GPIO,
    .miso_gpio     = CONFIG_LBR_STRESS_ADC_MISO_GPIO,
    .cs_gpio       = CONFIG_LBR_STRESS_ADC_CS_GPIO,
    .drdy_gpio     = CONFIG_LBR_STRESS_ADC_DRDY_GPIO,
    .sync_rst_gpio = CONFIG_LBR_STRESS_ADC_SYNC_RST_GPIO,
    .cal =
        {
            .gain               = CONFIG_LBR_STRESS_ADC_GAIN,
            .bridge             = (lbr_bridge_t)CONFIG_LBR_STRESS_BRIDGE_K,
            .excitation_mv      = CONFIG_LBR_STRESS_EXCITATION_MV,
            .gauge_factor_x1000 = CONFIG_LBR_STRESS_GAUGE_FACTOR_X1000,
            .zero_text          = CONFIG_LBR_STRESS_ZERO_UV,
        },
};

static char adc_params[256];
static char zero_error[128];

static void init(lbr_node *n)
{
    char why[80];
    int  zeroed =
        lbr_ads131m08_parse_zero_uv(CONFIG_LBR_STRESS_ZERO_UV, adc.cal.zero_uv, why, sizeof why);
    adc.cal.zeroed = zeroed > 0;
    lbr_bind(n, STRESS_SLOT_STRESS, &lbr_ads131m08, &adc);
    if (zeroed < 0 && n->cfg->app_error == NULL) {
        snprintf(zero_error, sizeof zero_error, "CONFIG_LBR_STRESS_ZERO_UV: %s", why);
        n->cfg->app_error = zero_error;
    }
    /* Record the calibration in the session config (the driver kit records
     * only the part name by itself). */
    if (n->sensors[STRESS_SLOT_STRESS].driver == &lbr_ads131m08) {
        lbr_ads131m08_params(&adc.cal, adc_params, sizeof adc_params);
        n->sensors[STRESS_SLOT_STRESS].params = adc_params;
    }
}

LBR_NODE_MAIN(&lbr_plan_stress, .init = init);
