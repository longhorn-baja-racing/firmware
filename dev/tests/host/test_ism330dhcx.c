#include <math.h>

#include "lbr/part_ism330dhcx.h"
#include "lbr_test.h"

/* ST ISM330DHCX: register values, raw-to-unit math, and channel filling,
 * against datasheet DS13012 Rev 7 (section numbers in lbr/part_ism330dhcx.h). */

static bool near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_register_values(void)
{
    /* CTRL1_XL: ODR_XL[3:0] in bits 7..4 = 0110 (416 Hz), FS[1:0]_XL in bits
     * 3..2 = 01 (+/-16 g), LPF2_XL_EN (bit 1) set, bit 0 clear (Table 41..43). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL1_XL_VALUE, (0x6u << 4) | (0x1u << 2) | (1u << 1));
    /* CTRL2_G: ODR_G = 0110 (416 Hz), FS[1:0]_G = 11 (+/-2000 dps), FS_125 and
     * FS_4000 clear (Table 44..46). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL2_G_VALUE, (0x6u << 4) | (0x3u << 2));
    /* CTRL3_C: BDU (bit 6) and IF_INC (bit 2) only (Table 47). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL3_C_VALUE, (1u << 6) | (1u << 2));
    /* CTRL4_C: I2C_disable (bit 2) and LPF1_SEL_G (bit 1) (Table 49). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL4_C_VALUE, (1u << 2) | (1u << 1));
    /* CTRL6_C: FTYPE[2:0] = 101 in bits 2..0, gyro LPF1 48 Hz at 416 Hz
     * (Table 55, Table 58); XL_HM_MODE (bit 4) clear = high performance. */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL6_C_VALUE, 0x5u);
    /* CTRL8_XL: HPCF_XL[2:0] = 001 in bits 7..5 with HP_SLOPE_XL_EN (bit 2)
     * clear: accel LPF2 at ODR/10 (Table 60/61). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL8_XL_VALUE, 0x1u << 5);
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL7_G_VALUE, 0);
    /* CTRL9_XL: the 0xE0 default plus DEVICE_CONF (bit 1); bit 0 clear (Table 62). */
    CHECK_EQ_U(LBR_ISM330DHCX_CTRL9_XL_VALUE, 0xE0u | (1u << 1));
    /* The cut-offs stay below the 50 Hz Nyquist rate of the 100 Hz slot. */
    CHECK(LBR_ISM330DHCX_ODR_HZ / 10.0 < 50.0);

    /* Interface settings go in first, then the filters, then the sensors on. */
    static const uint8_t order[LBR_ISM330DHCX_CONFIG_WRITES] = {
        LBR_ISM330DHCX_CTRL9_XL, LBR_ISM330DHCX_CTRL4_C, LBR_ISM330DHCX_CTRL3_C,
        LBR_ISM330DHCX_CTRL6_C,  LBR_ISM330DHCX_CTRL7_G, LBR_ISM330DHCX_CTRL8_XL,
        LBR_ISM330DHCX_CTRL1_XL, LBR_ISM330DHCX_CTRL2_G,
    };
    for (size_t i = 0; i < LBR_ISM330DHCX_CONFIG_WRITES; i++) {
        CHECK_EQ_U(lbr_ism330dhcx_config[i].reg, order[i]);
    }
    CHECK_EQ_U(lbr_ism330dhcx_config[6].value, LBR_ISM330DHCX_CTRL1_XL_VALUE);
    CHECK_EQ_U(lbr_ism330dhcx_config[7].value, LBR_ISM330DHCX_CTRL2_G_VALUE);

    const uint8_t good[4] = {0x66, 0x6C, 0x44, 0x06};
    CHECK(lbr_ism330dhcx_config_ok(good));
    const uint8_t after_reset[4] = {0x00, 0x00, 0x04, 0x00}; /* Table 19 defaults */
    CHECK(!lbr_ism330dhcx_config_ok(after_reset));
    const uint8_t no_bdu[4] = {0x66, 0x6C, 0x04, 0x06};
    CHECK(!lbr_ism330dhcx_config_ok(no_bdu));
    const uint8_t unfiltered[4] = {0x64, 0x6C, 0x44, 0x04}; /* LPF2_XL_EN, LPF1_SEL_G off */
    CHECK(!lbr_ism330dhcx_config_ok(unfiltered));

    const uint8_t filters[3] = {0x05, 0x00, 0x20};
    CHECK(lbr_ism330dhcx_filters_ok(filters));
    const uint8_t filters_reset[3] = {0x00, 0x00, 0x00};
    CHECK(!lbr_ism330dhcx_filters_ok(filters_reset));
}

static void test_conversions(void)
{
    /* +/-16 g: 0.488 mg/LSB (Table 2). 1 g is 2049 counts. */
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(0), 0.0f, 0.0f));
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(2049), 2049 * 0.488e-3f * 9.80665f, 1e-4f));
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(2049), 9.8056f, 1e-3f));
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(-2049), -9.8056f, 1e-3f));
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(INT16_MAX), 156.81f, 0.01f));
    CHECK(near(lbr_ism330dhcx_accel_m_per_s2(INT16_MIN), -156.82f, 0.01f));
    /* +/-2000 dps: 70 mdps/LSB (Table 2). 1000 counts = 70 dps = 1.2217 rad/s. */
    CHECK(near(lbr_ism330dhcx_gyro_rad_per_s(1000), 1.22173f, 1e-4f));
    CHECK(near(lbr_ism330dhcx_gyro_rad_per_s(-1000), -1.22173f, 1e-4f));
    /* 2000 dps = 34.907 rad/s at 28571 counts. */
    CHECK(near(lbr_ism330dhcx_gyro_rad_per_s(28571), 34.907f, 0.002f));
}

static void put16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFu);
    p[1] = (uint8_t)((uint16_t)v >> 8);
}

/* A burst as the part sends it: gyro X/Y/Z at 0x22.., accel X/Y/Z at 0x28..,
 * each little-endian (sections 9.28..9.33). */
static void burst(uint8_t data[LBR_ISM330DHCX_DATA_LEN], const int16_t gyro[3],
                  const int16_t accel[3])
{
    for (size_t i = 0; i < 3; i++) {
        put16(&data[2 * i], gyro[i]);
        put16(&data[6 + 2 * i], accel[i]);
    }
}

static void test_decode_order(void)
{
    const int16_t gyro[3]  = {1000, -2000, 3000};
    const int16_t accel[3] = {2049, -4098, 0x1234};
    uint8_t       data[LBR_ISM330DHCX_DATA_LEN];
    burst(data, gyro, accel);
    CHECK_EQ_U(data[0], 0xE8); /* 1000 = 0x03E8, low byte first */
    CHECK_EQ_U(data[1], 0x03);
    float v[6];
    lbr_ism330dhcx_decode(data, v);
    for (size_t i = 0; i < 3; i++) {
        CHECK(near(v[i], lbr_ism330dhcx_accel_m_per_s2(accel[i]), 1e-6f)); /* accel first */
        CHECK(near(v[3 + i], lbr_ism330dhcx_gyro_rad_per_s(gyro[i]), 1e-6f));
    }
    CHECK(v[1] < 0.0f && v[4] < 0.0f);
}

typedef struct {
    lbr_reading_t out[6];
    lbr_channels  ch;
} chans_t;

static void chans_init(chans_t *c)
{
    memset(c, 0, sizeof *c);
    c->ch = (lbr_channels){.out = c->out, .signals = NULL, .n = 6, .t_us = 0};
}

static void test_fill(void)
{
    const int16_t gyro[3]  = {100, 200, 300};
    const int16_t accel[3] = {-2049, 0, 2049};
    uint8_t       data[LBR_ISM330DHCX_DATA_LEN];
    burst(data, gyro, accel);
    unsigned stale = 0;
    chans_t  c;

    /* Both sensors fresh. */
    chans_init(&c);
    CHECK_EQ_I(lbr_ism330dhcx_fill(0x03, data, &stale, &c.ch), 0);
    for (size_t i = 0; i < 6; i++) {
        CHECK(c.out[i].valid);
    }
    CHECK(near(c.out[0].v.f32, -9.8056f, 1e-3f));
    CHECK(near(c.out[3].v.f32, lbr_ism330dhcx_gyro_rad_per_s(100), 1e-6f));

    /* Only the accelerometer has a new sample: the gyro repeats, so NO_DATA. */
    chans_init(&c);
    CHECK_EQ_I(lbr_ism330dhcx_fill(LBR_ISM330DHCX_STATUS_XLDA, data, &stale, &c.ch), 0);
    CHECK(c.out[0].valid && c.out[1].valid && c.out[2].valid);
    for (size_t i = 3; i < 6; i++) {
        CHECK(!c.out[i].valid);
        CHECK_EQ_U(c.out[i].reason, LBR_UNAVAIL_NO_DATA);
    }
    CHECK_EQ_U(stale, 0);

    /* Only the gyro. */
    chans_init(&c);
    CHECK_EQ_I(
        lbr_ism330dhcx_fill(LBR_ISM330DHCX_STATUS_GDA | 0x04u /* TDA */, data, &stale, &c.ch), 0);
    CHECK(!c.out[0].valid && c.out[0].reason == LBR_UNAVAIL_NO_DATA);
    CHECK(c.out[5].valid);

    /* Reserved status bits set: not a real status byte (MISO stuck high). */
    chans_init(&c);
    CHECK_EQ_I(lbr_ism330dhcx_fill(0xFF, data, &stale, &c.ch), 0);
    for (size_t i = 0; i < 6; i++) {
        CHECK(!c.out[i].valid);
        CHECK_EQ_U(c.out[i].reason, LBR_UNAVAIL_BUS_ERROR);
    }
    CHECK_EQ_U(stale, 1);

    /* Nothing new for STALE_LIMIT reads in a row: give up on the part. A
     * fresh sample in between resets the count. */
    stale = 0;
    for (unsigned i = 0; i < LBR_ISM330DHCX_STALE_LIMIT - 1; i++) {
        chans_init(&c);
        CHECK_EQ_I(lbr_ism330dhcx_fill(0x00, data, &stale, &c.ch), 0);
        CHECK(!c.out[0].valid && c.out[0].reason == LBR_UNAVAIL_NO_DATA);
    }
    chans_init(&c);
    CHECK_EQ_I(lbr_ism330dhcx_fill(0x00, data, &stale, &c.ch), -1);
    stale = LBR_ISM330DHCX_STALE_LIMIT - 1;
    CHECK_EQ_I(lbr_ism330dhcx_fill(0x02, data, &stale, &c.ch), 0);
    CHECK_EQ_U(stale, 0);
}

int main(void)
{
    RUN(test_register_values);
    RUN(test_conversions);
    RUN(test_decode_order);
    RUN(test_fill);
    TEST_MAIN_END();
}
