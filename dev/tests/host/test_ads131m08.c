#include <math.h>

#include "lbr/part_ads131m08.h"
#include "lbr_test.h"

/*
 * ADS131M08 pure part. Byte vectors follow the datasheet's frame format
 * (TI SBAS950B 8.5.1.7 / 8.5.1.8: 24-bit words, 16-bit values MSB aligned);
 * the CRC is checked against the published CRC-16/CCITT-FALSE check value and
 * an independent bit-serial polynomial division written here.
 */

/* Independent CRC: long division of the message bits (MSB first) by
 * x^16 + x^12 + x^5 + 1 with the register preset to FFFFh. */
static uint16_t ref_crc(const uint8_t *data, size_t n)
{
    uint32_t reg = 0xFFFFu;
    for (size_t i = 0; i < n * 8u; i++) {
        unsigned bit = (data[i / 8u] >> (7u - i % 8u)) & 1u;
        unsigned top = (reg >> 15) & 1u;
        reg          = (reg << 1) & 0xFFFFu;
        if (top ^ bit) {
            reg ^= 0x1021u;
        }
    }
    return (uint16_t)reg;
}

static void put16(uint8_t *w, uint16_t v)
{
    w[0] = (uint8_t)(v >> 8);
    w[1] = (uint8_t)v;
    w[2] = 0;
}

static void put24(uint8_t *w, int32_t code)
{
    uint32_t u = (uint32_t)code & 0xFFFFFFu;
    w[0]       = (uint8_t)(u >> 16);
    w[1]       = (uint8_t)(u >> 8);
    w[2]       = (uint8_t)u;
}

/* A DOUT frame as the part sends it: response, eight codes, CRC. */
static void make_dout(uint8_t out[LBR_ADS131M08_FRAME_BYTES], uint16_t response,
                      const int32_t codes[8])
{
    memset(out, 0, LBR_ADS131M08_FRAME_BYTES);
    put16(out, response);
    for (size_t c = 0; c < 8; c++) {
        put24(out + 3u * (1u + c), codes[c]);
    }
    put16(out + 27, ref_crc(out, 27));
}

static void test_sign24(void)
{
    CHECK_EQ_I(lbr_ads131m08_sign24(0x000000u), 0);
    CHECK_EQ_I(lbr_ads131m08_sign24(0x000001u), 1);
    CHECK_EQ_I(lbr_ads131m08_sign24(0x7FFFFFu), 8388607);
    CHECK_EQ_I(lbr_ads131m08_sign24(0x800000u), -8388608);
    CHECK_EQ_I(lbr_ads131m08_sign24(0xFFFFFFu), -1);
    CHECK_EQ_I(lbr_ads131m08_sign24(0xFFFFFEu), -2);
    CHECK_EQ_I(lbr_ads131m08_sign24(0xAB800000u), -8388608); /* bits above 23 ignored */
    CHECK_EQ_I(lbr_ads131m08_sign24(0x12000005u), 5);
}

static void test_crc(void)
{
    /* CRC-16/CCITT-FALSE (poly 1021h, init FFFFh, no reflection, no xorout)
     * check value over "123456789" is 29B1h. */
    const uint8_t check[] = "123456789";
    CHECK_EQ_U(lbr_ads131m08_crc16(check, 9), 0x29B1u);
    CHECK_EQ_U(ref_crc(check, 9), 0x29B1u);
    CHECK_EQ_U(lbr_ads131m08_crc16(check, 0), 0xFFFFu); /* the seed */

    /* A STATUS frame at reset with mixed codes, against the reference. */
    uint8_t       f[LBR_ADS131M08_FRAME_BYTES];
    const int32_t codes[8] = {0, 1, -1, 8388607, -8388608, 123456, -654321, 42};
    make_dout(f, 0x0500u, codes);
    CHECK_EQ_U(lbr_ads131m08_crc16(f, 27), ref_crc(f, 27));
    /* No reflection and no final XOR: the CRC over message + CRC is zero. */
    CHECK_EQ_U(lbr_ads131m08_crc16(f, 29), 0);
}

static void test_commands(void)
{
    /* 8.5.1.10, Table 8-11 */
    CHECK_EQ_U(LBR_ADS131M08_CMD_NULL, 0x0000u);
    CHECK_EQ_U(LBR_ADS131M08_CMD_RESET, 0x0011u);
    CHECK_EQ_U(LBR_ADS131M08_RESET_ACK, 0xFF28u);
    /* RREG 101a aaaa annn nnnn */
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_ID, 1), 0xA000u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_STATUS, 1), 0xA080u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_MODE, 1), 0xA100u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_CLOCK, 1), 0xA180u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_GAIN2, 1), 0xA280u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(LBR_ADS131M08_REG_MODE, 4), 0xA103u);
    CHECK_EQ_U(lbr_ads131m08_cmd_rreg(0x3Fu, 128), 0xBFFFu);
    /* WREG 011a aaaa annn nnnn and its acknowledge 010a aaaa ammm mmmm */
    CHECK_EQ_U(lbr_ads131m08_cmd_wreg(LBR_ADS131M08_REG_MODE, 4), 0x6103u);
    CHECK_EQ_U(lbr_ads131m08_cmd_wreg(LBR_ADS131M08_REG_CLOCK, 1), 0x6180u);
    CHECK_EQ_U(lbr_ads131m08_wreg_ack(LBR_ADS131M08_REG_MODE, 4), 0x4103u);
}

static void test_frame_build(void)
{
    uint8_t        f[LBR_ADS131M08_FRAME_BYTES];
    const uint16_t regs[4] = {0x0110u, 0xFF9Eu, 0x5555u, 0x5555u};
    memset(f, 0xAA, sizeof f);
    lbr_ads131m08_frame(f, 0x6103u, regs, 4);
    const uint8_t want[LBR_ADS131M08_FRAME_BYTES] = {
        0x61, 0x03, 0, 0x01, 0x10, 0, 0xFF, 0x9E, 0, 0x55, 0x55, 0, 0x55, 0x55, 0,
        0,    0,    0, 0,    0,    0, 0,    0,    0, 0,    0,    0, 0,    0,    0,
    };
    CHECK(memcmp(f, want, sizeof want) == 0);

    lbr_ads131m08_frame(f, LBR_ADS131M08_CMD_RESET, NULL, 0);
    CHECK_EQ_U(f[0], 0x00);
    CHECK_EQ_U(f[1], 0x11);
    for (size_t i = 2; i < sizeof f; i++) {
        CHECK_EQ_U(f[i], 0);
    }
}

static void test_frame_decode(void)
{
    uint8_t               f[LBR_ADS131M08_FRAME_BYTES];
    const int32_t         codes[8] = {0, 1, -1, 8388607, -8388608, 123456, -654321, 42};
    lbr_ads131m08_frame_t d;
    make_dout(f, 0x05FFu, codes);
    CHECK(lbr_ads131m08_decode(f, &d));
    CHECK(d.crc_ok);
    CHECK_EQ_U(d.response, 0x05FFu);
    for (size_t c = 0; c < 8; c++) {
        CHECK_EQ_I(d.code[c], codes[c]);
    }
    CHECK_EQ_U(d.crc, ref_crc(f, 27));

    /* Any flipped bit in the covered words or the CRC fails the check. */
    for (size_t bit = 0; bit < 29u * 8u; bit += 7u) {
        uint8_t g[LBR_ADS131M08_FRAME_BYTES];
        memcpy(g, f, sizeof g);
        g[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        CHECK(!lbr_ads131m08_decode(g, &d));
    }
    /* The padding byte after the CRC is not part of it. */
    f[29] ^= 0xFFu;
    CHECK(lbr_ads131m08_decode(f, &d));
    /* MISO stuck low or high: the frame fails its CRC. */
    uint8_t zero[LBR_ADS131M08_FRAME_BYTES] = {0};
    CHECK(!lbr_ads131m08_decode(zero, &d));
    uint8_t ones[LBR_ADS131M08_FRAME_BYTES];
    memset(ones, 0xFF, sizeof ones);
    CHECK(!lbr_ads131m08_decode(ones, &d));
}

static void test_registers(void)
{
    CHECK_EQ_I(lbr_ads131m08_gain_code(1), 0);
    CHECK_EQ_I(lbr_ads131m08_gain_code(2), 1);
    CHECK_EQ_I(lbr_ads131m08_gain_code(32), 5);
    CHECK_EQ_I(lbr_ads131m08_gain_code(128), 7);
    CHECK_EQ_I(lbr_ads131m08_gain_code(0), -1);
    CHECK_EQ_I(lbr_ads131m08_gain_code(3), -1);
    CHECK_EQ_I(lbr_ads131m08_gain_code(256), -1);
    CHECK_EQ_U(lbr_ads131m08_gain_reg(0), 0x0000u);
    CHECK_EQ_U(lbr_ads131m08_gain_reg(5), 0x5555u);
    CHECK_EQ_U(lbr_ads131m08_gain_reg(7), 0x7777u);
    /* CLOCK: CHn_EN all 1, XTAL_DIS 1, EXTREF_EN 0, OSR 111b, PWR 10b. */
    CHECK_EQ_U(lbr_ads131m08_clock_reg(LBR_ADS131M08_OSR_16384), 0xFF9Eu);
    /* The reset value FF0Eh is the same with XTAL on and OSR 011b. */
    CHECK_EQ_U(lbr_ads131m08_clock_reg(3) & (uint16_t)~LBR_ADS131M08_CLOCK_XTAL_DIS, 0xFF0Eu);
    /* MODE reset 0510h with RESET written 0. */
    CHECK_EQ_U(LBR_ADS131M08_MODE_VALUE, 0x0510u & (uint16_t)~LBR_ADS131M08_MODE_RESET_BIT);
}

static bool near(double a, double b, double tol)
{
    return fabs(a - b) <= tol;
}

static void test_voltage(void)
{
    /* +FSR / 2^23 per code: 1.2 V / gain full scale. */
    CHECK(near(lbr_ads131m08_code_to_uv(0x400000, 1), 600000.0, 0.01));
    CHECK(near(lbr_ads131m08_code_to_uv(-8388608, 1), -1200000.0, 0.01));
    CHECK(near(lbr_ads131m08_code_to_uv(8388607, 32), 37500.0 - 37500.0 / 8388608.0, 0.001));
    CHECK(near(lbr_ads131m08_code_to_uv(1, 128), 9375.0 / 8388608.0, 1e-6));
    CHECK(lbr_ads131m08_clipped(0x7FFFFF));
    CHECK(lbr_ads131m08_clipped(-0x800000));
    CHECK(!lbr_ads131m08_clipped(0x7FFFFE));
    CHECK(!lbr_ads131m08_clipped(-0x7FFFFF));
    CHECK(!lbr_ads131m08_clipped(0));
}

static lbr_ads131m08_cal_t cal_default(void)
{
    return (lbr_ads131m08_cal_t){
        .gain               = 32,
        .bridge             = LBR_BRIDGE_QUARTER,
        .excitation_mv      = 3300,
        .gauge_factor_x1000 = 2000,
    };
}

/* The strain formula computed independently, in double. */
static double ref_microstrain(int32_t code, unsigned gain, double zero_uv, double exc_v, double gf,
                              double k)
{
    double v_in = (double)code * (1.2 / gain) / 8388608.0; /* volts */
    double vr   = (v_in - zero_uv * 1e-6) / exc_v;
    return 1e6 * k * vr / gf;
}

static void test_strain(void)
{
    lbr_ads131m08_cal_t cal = cal_default();
    CHECK(lbr_ads131m08_cal_valid(&cal));
    const int32_t codes[] = {0, 1, -1, 223696, -223696, 1000000, -8388607, 8388606};
    for (size_t i = 0; i < sizeof codes / sizeof codes[0]; i++) {
        double want = ref_microstrain(codes[i], 32, 0.0, 3.3, 2.0, 4.0);
        CHECK(near(lbr_ads131m08_microstrain(&cal, 0, codes[i]), want, fabs(want) * 1e-5 + 1e-3));
    }
    /* Quarter bridge, 3.3 V, GF 2: 1.65 uV of bridge output per microstrain.
     * 223696 codes at gain 32 = 1000.0 uV -> 606.06 microstrain. */
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, 223696), 1000.0 / 1.65, 0.05));

    /* Half and full bridges: k = 2 and 1, so half and a quarter of it. */
    float quarter = lbr_ads131m08_microstrain(&cal, 0, 500000);
    cal.bridge    = LBR_BRIDGE_HALF;
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, 500000), quarter / 2.0, 0.01));
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, 500000),
               ref_microstrain(500000, 32, 0.0, 3.3, 2.0, 2.0), 0.01));
    cal.bridge = LBR_BRIDGE_FULL;
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, 500000), quarter / 4.0, 0.01));
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, 500000),
               ref_microstrain(500000, 32, 0.0, 3.3, 2.0, 1.0), 0.01));

    /* Other excitation, gauge factor, gain. */
    cal                    = cal_default();
    cal.excitation_mv      = 2500;
    cal.gauge_factor_x1000 = 2130;
    cal.gain               = 8;
    CHECK(near(lbr_ads131m08_microstrain(&cal, 0, -123456),
               ref_microstrain(-123456, 8, 0.0, 2.5, 2.13, 4.0), 0.01));

    /* Zero offsets are per channel and only apply when zeroed. */
    cal            = cal_default();
    cal.zero_uv[3] = 1000.0f;
    CHECK(near(lbr_ads131m08_microstrain(&cal, 3, 223696), 1000.0 / 1.65, 0.05)); /* not zeroed */
    cal.zeroed = true;
    CHECK(near(lbr_ads131m08_microstrain(&cal, 3, 223696), 0.0, 0.05));
    CHECK(near(lbr_ads131m08_microstrain(&cal, 2, 223696), 1000.0 / 1.65, 0.05));
    CHECK(near(lbr_ads131m08_microstrain(&cal, 3, 0), -1000.0 / 1.65, 0.05));

    /* Invalid calibrations. */
    cal      = cal_default();
    cal.gain = 3;
    CHECK(!lbr_ads131m08_cal_valid(&cal));
    cal        = cal_default();
    cal.bridge = (lbr_bridge_t)3;
    CHECK(!lbr_ads131m08_cal_valid(&cal));
    cal               = cal_default();
    cal.excitation_mv = 0;
    CHECK(!lbr_ads131m08_cal_valid(&cal));
    cal                    = cal_default();
    cal.gauge_factor_x1000 = 0;
    CHECK(!lbr_ads131m08_cal_valid(&cal));
    CHECK(!lbr_ads131m08_cal_valid(NULL));
}

static void test_parse_zero(void)
{
    float z[8];
    char  err[80];

    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("120.5,-33,0,12,8,-7.25,40,3", z, err, sizeof err), 1);
    CHECK(z[0] == 120.5f && z[1] == -33.0f && z[2] == 0.0f && z[3] == 12.0f);
    CHECK(z[4] == 8.0f && z[5] == -7.25f && z[6] == 40.0f && z[7] == 3.0f);
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv(" 1 , +2,.5, -.5,0.,  6,7 ,8 ", z, err, sizeof err), 1);
    CHECK(z[1] == 2.0f && z[2] == 0.5f && z[3] == -0.5f && z[4] == 0.0f && z[7] == 8.0f);
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("1200000,-1200000,0,0,0,0,0,0", z, NULL, 0), 1);

    /* Empty: not zeroed, all zero. */
    z[0] = 9.0f;
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("", z, err, sizeof err), 0);
    CHECK(z[0] == 0.0f);
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("   ", z, err, sizeof err), 0);
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv(NULL, z, err, sizeof err), 0);

    /* Bad input: -1, out[] untouched by partial parses (all zero), and a reason. */
    static const char *const bad[] = {
        "1,2,3,4,5,6,7",               /* seven */
        "1,2,3,4,5,6,7,8,9",           /* nine */
        "1,2,3,4,5,6,7,8,",            /* trailing comma */
        "1,,3,4,5,6,7,8",              /* empty entry */
        "a,2,3,4,5,6,7,8",             /* not a number */
        "1;2;3;4;5;6;7;8",             /* wrong separator */
        "1e3,2,3,4,5,6,7,8",           /* exponent */
        "nan,2,3,4,5,6,7,8",           /* not finite */
        "inf,2,3,4,5,6,7,8",           /* not finite */
        "0x10,2,3,4,5,6,7,8",          /* hex */
        "1200001,2,3,4,5,6,7,8",       /* beyond full scale */
        "-,2,3,4,5,6,7,8",             /* sign only */
        ".,2,3,4,5,6,7,8",             /* point only */
        "1 2,3,4,5,6,7,8,9",           /* space inside a number */
        "1,2,3,4,5,6,7,8 x",           /* trailing junk */
        "1,2,3,4,5,6,7,1234567890123", /* too many digits */
        "1,2,3,4,5,6,7,\t8",           /* tab */
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        for (size_t c = 0; c < 8; c++) {
            z[c] = 5.0f;
        }
        err[0] = '\0';
        int r  = lbr_ads131m08_parse_zero_uv(bad[i], z, err, sizeof err);
        if (r != -1) {
            fprintf(stderr, "accepted bad zero setting \"%s\"\n", bad[i]);
        }
        CHECK_EQ_I(r, -1);
        CHECK(err[0] != '\0');
        for (size_t c = 0; c < 8; c++) {
            CHECK(z[c] == 0.0f);
        }
    }
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("1,2,3,4,5,6,7", z, err, sizeof err), -1);
    CHECK(strcmp(err, "zero offset 8: missing (eight are needed)") == 0);
    CHECK_EQ_I(lbr_ads131m08_parse_zero_uv("1,2,x,4,5,6,7,8", z, err, sizeof err), -1);
    CHECK(strcmp(err, "zero offset 3: not a decimal number of microvolts") == 0);
}

static void test_params(void)
{
    lbr_ads131m08_cal_t cal = cal_default();
    cal.excitation_mv       = 2500;
    char   buf[320];
    size_t n = lbr_ads131m08_params(&cal, buf, sizeof buf);
    CHECK(strcmp(buf, "ads131m08 gain=32 osr=16384 odr_sps=250 avg=window bridge=quarter "
                      "excitation_mv=2500 gf_x1000=2000 zero_uv=none") == 0);
    CHECK_EQ_U(n, strlen(buf));

    cal.bridge    = LBR_BRIDGE_HALF;
    cal.zeroed    = true;
    cal.zero_text = "1,2,3,4,5,6,7,8";
    lbr_ads131m08_params(&cal, buf, sizeof buf);
    CHECK(strcmp(buf, "ads131m08 gain=32 osr=16384 odr_sps=250 avg=window bridge=half "
                      "excitation_mv=2500 gf_x1000=2000 zero_uv=1,2,3,4,5,6,7,8") == 0);
    for (const char *p = buf; *p; p++) {
        CHECK(*p >= 0x20 && *p <= 0x7E);
    }

    /* A refused calibration says why in the session params. */
    cal.excitation_mv = 3300;
    lbr_ads131m08_params(&cal, buf, sizeof buf);
    CHECK(strstr(buf, "excitation_mv=3300") != NULL);
    CHECK(strstr(buf, " config_error=") != NULL);
    CHECK(strstr(buf, "1500mV") != NULL);
    for (const char *p = buf; *p; p++) {
        CHECK(*p >= 0x20 && *p <= 0x7E);
    }

    char small[10];
    n = lbr_ads131m08_params(&cal, small, sizeof small);
    CHECK_EQ_U(n, 9);
    CHECK(strcmp(small, "ads131m08") == 0);
}

/* SBAS950B 6.3: at gain >= 8 the inputs must stay at or below AVDD - 1.8 V
 * = 1500 mV; a bridge sits at half its excitation. */
static void test_common_mode(void)
{
    lbr_ads131m08_cal_t cal = cal_default();
    cal.excitation_mv       = 3300; /* 1650 mV at gain 32 */
    CHECK(lbr_ads131m08_common_mode_error(&cal) != NULL);
    cal.excitation_mv = 3002; /* 1501 mV */
    CHECK(lbr_ads131m08_common_mode_error(&cal) != NULL);
    cal.excitation_mv = 3000; /* 1500 mV: at the limit */
    CHECK(lbr_ads131m08_common_mode_error(&cal) == NULL);
    cal.excitation_mv = 2500; /* the default */
    CHECK(lbr_ads131m08_common_mode_error(&cal) == NULL);
    cal.excitation_mv = 3300;
    for (unsigned g = 1; g <= 128; g *= 2) {
        cal.gain = (uint8_t)g;
        CHECK((lbr_ads131m08_common_mode_error(&cal) != NULL) == (g >= 8));
    }
}

/* A frame as the collector reads it, decoded. */
static lbr_ads131m08_frame_t frame(uint16_t status, int32_t code0, int32_t code1, bool crc_ok)
{
    lbr_ads131m08_frame_t f = {.response = status, .crc_ok = crc_ok};
    f.code[0]               = code0;
    f.code[1]               = code1;
    return f;
}

static void test_average(void)
{
    lbr_ads131m08_cal_t cal = cal_default();
    lbr_reading_t       out[LBR_ADS131M08_CHANNELS];
    lbr_channels        ch  = {.out = out, .n = LBR_ADS131M08_CHANNELS};
    const uint16_t      ok2 = LBR_ADS131M08_STATUS_WL_24 | 0x03u; /* DRDY0, DRDY1 */

    /* Three conversions in a window: the mean, not the newest. */
    lbr_ads131m08_acc_t   a  = {0};
    lbr_ads131m08_frame_t f1 = frame(ok2, 100000, -10, true);
    lbr_ads131m08_frame_t f2 = frame(ok2, 200000, -20, true);
    lbr_ads131m08_frame_t f3 = frame(ok2, 600000, -30, true);
    lbr_ads131m08_acc_add(&a, &f1);
    lbr_ads131m08_acc_add(&a, &f2);
    lbr_ads131m08_acc_add(&a, &f3);
    /* A frame read before the next conversion: no DRDY bits, not counted. */
    lbr_ads131m08_frame_t idle = frame(LBR_ADS131M08_STATUS_WL_24, 999999, 999999, true);
    lbr_ads131m08_acc_add(&a, &idle);
    CHECK_EQ_U(a.n[0], 3);
    CHECK_EQ_U(a.frames, 4);
    CHECK_EQ_I(lbr_ads131m08_acc_fill(&a, &cal, &ch), 0);
    CHECK(out[0].valid);
    CHECK(fabsf(out[0].v.f32 - lbr_ads131m08_microstrain(&cal, 0, 300000)) < 1e-3f);
    CHECK(out[1].valid);
    CHECK(fabsf(out[1].v.f32 - lbr_ads131m08_microstrain(&cal, 1, -20)) < 1e-3f);
    /* Channels with no conversion in the window: NO_DATA, never zero. */
    CHECK(!out[2].valid);
    CHECK_EQ_U(out[2].reason, LBR_UNAVAIL_NO_DATA);

    /* A mean that is not a whole code keeps its fraction. */
    lbr_ads131m08_acc_t   b  = {0};
    lbr_ads131m08_frame_t g1 = frame(ok2, 1, 0, true);
    lbr_ads131m08_frame_t g2 = frame(ok2, 2, 0, true);
    lbr_ads131m08_acc_add(&b, &g1);
    lbr_ads131m08_acc_add(&b, &g2);
    lbr_ads131m08_acc_fill(&b, &cal, &ch);
    CHECK(fabsf(out[0].v.f32 - lbr_ads131m08_microstrain_f(&cal, 0, 1.5f)) < 1e-6f);
    CHECK(out[0].v.f32 > lbr_ads131m08_microstrain(&cal, 0, 1));

    /* One clipped conversion makes the channel OUT_OF_RANGE for the window;
     * a bad CRC is dropped (and alone leaves BUS_ERROR). */
    lbr_ads131m08_acc_t   c  = {0};
    lbr_ads131m08_frame_t h1 = frame(ok2, LBR_ADS131M08_CODE_MAX, 5, true);
    lbr_ads131m08_frame_t h2 = frame(ok2, 10, 5, true);
    lbr_ads131m08_frame_t h3 = frame(ok2, 10, 5, false);
    lbr_ads131m08_acc_add(&c, &h1);
    lbr_ads131m08_acc_add(&c, &h2);
    lbr_ads131m08_acc_add(&c, &h3);
    CHECK_EQ_U(c.bad_crc, 1);
    CHECK_EQ_I(lbr_ads131m08_acc_fill(&c, &cal, &ch), 0);
    CHECK_EQ_U(out[0].reason, LBR_UNAVAIL_OUT_OF_RANGE);
    CHECK(!out[0].valid);
    CHECK(out[1].valid);
    lbr_ads131m08_acc_t d = {0};
    lbr_ads131m08_acc_add(&d, &h3);
    lbr_ads131m08_acc_fill(&d, &cal, &ch);
    CHECK_EQ_U(out[0].reason, LBR_UNAVAIL_BUS_ERROR);
    lbr_ads131m08_acc_t e = {.bad_xfer = 1};
    lbr_ads131m08_acc_fill(&e, &cal, &ch);
    CHECK_EQ_U(out[0].reason, LBR_UNAVAIL_BUS_ERROR);

    /* A STATUS showing a reset (or 16-bit words): the part must be restarted. */
    lbr_ads131m08_acc_t   r   = {0};
    lbr_ads131m08_frame_t rst = frame(ok2 | LBR_ADS131M08_STATUS_RESET, 1, 1, true);
    lbr_ads131m08_acc_add(&r, &rst);
    CHECK(lbr_ads131m08_acc_fill(&r, &cal, &ch) < 0);
    CHECK_EQ_U(r.last_bad_status, ok2 | LBR_ADS131M08_STATUS_RESET);
    CHECK(!lbr_ads131m08_status_ok(0x0003u)); /* WLENGTH 00 = 16 bit */
    CHECK(lbr_ads131m08_status_ok(ok2));

    /* The window's response: a 10 ms boxcar has a null at 100 Hz. At 250 SPS
     * over 0.1 s (ten windows of 2 or 3 conversions alternating as the
     * phases fall), a 100 Hz tone averages to almost nothing per window,
     * while the newest-sample read would return its full swing. */
    double worst = 0.0;
    int    k     = 0;
    for (int w = 0; w < 10; w++) {
        lbr_ads131m08_acc_t acc = {0};
        for (; k * 4 < (w + 1) * 10; k++) { /* conversions at 4 ms, windows of 10 ms */
            double  t  = k * 0.004;
            int32_t cd = (int32_t)(100000.0 * sin(2.0 * 3.14159265358979 * 100.0 * t));
            lbr_ads131m08_frame_t fr = frame(ok2, cd, 0, true);
            lbr_ads131m08_acc_add(&acc, &fr);
        }
        lbr_ads131m08_acc_fill(&acc, &cal, &ch);
        double amp = fabs(out[0].v.f32) / fabs(lbr_ads131m08_microstrain(&cal, 0, 100000));
        worst      = amp > worst ? amp : worst;
    }
    CHECK(worst < 0.6); /* a lone sample would reach up to 0.95 */
}

int main(void)
{
    RUN(test_sign24);
    RUN(test_crc);
    RUN(test_commands);
    RUN(test_frame_build);
    RUN(test_frame_decode);
    RUN(test_registers);
    RUN(test_voltage);
    RUN(test_strain);
    RUN(test_parse_zero);
    RUN(test_params);
    RUN(test_common_mode);
    RUN(test_average);
    TEST_MAIN_END();
}
