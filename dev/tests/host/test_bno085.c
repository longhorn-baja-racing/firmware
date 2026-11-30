#include <math.h>

#include "lbr/part_bno085.h"
#include "lbr/signals.h"
#include "lbr_test.h"

/*
 * BNO085 SHTP / SH-2 parsing (lbr/part_bno085.h). Byte vectors follow the
 * BNO08X data sheet (1000-3927) Figures 1-26, 5-1, 5-2 and the SH-2
 * Reference Manual (1000-3625) sections 6.5 and 7.2.
 */

static const lbr_signal_id_t k_sig[LBR_BNO085_CHANNELS] = {
    LBR_SIG_IMU_CH_ACCEL_X, LBR_SIG_IMU_CH_ACCEL_Y, LBR_SIG_IMU_CH_ACCEL_Z, LBR_SIG_IMU_CH_GYRO_X,
    LBR_SIG_IMU_CH_GYRO_Y,  LBR_SIG_IMU_CH_GYRO_Z,  LBR_SIG_CHASSIS_QUAT_W, LBR_SIG_CHASSIS_QUAT_X,
    LBR_SIG_CHASSIS_QUAT_Y, LBR_SIG_CHASSIS_QUAT_Z,
};

static lbr_reading_t r[LBR_BNO085_CHANNELS];

static void fill(const lbr_bno085_t *s, uint64_t now, uint64_t stale)
{
    lbr_channels ch = {.out = r, .signals = k_sig, .n = LBR_BNO085_CHANNELS, .t_us = now};
    memset(r, 0x55, sizeof r);
    lbr_bno085_fill(s, now, stale, &ch);
}

static bool near(float a, float b)
{
    return fabsf(a - b) < 1e-4f;
}

/* Wrap a cargo in an SHTP header (length LSB/MSB, channel, sequence). */
static size_t xfer(uint8_t *out, uint8_t channel, uint8_t seq, const uint8_t *cargo, size_t n)
{
    return lbr_shtp_build(out, 512, channel, seq, cargo, n);
}

static void test_header(void)
{
    lbr_shtp_header_t h;
    const uint8_t     a[4] = {0x13, 0x00, 0x03, 0x07}; /* [DS] Figure 5-2: 19 bytes, channel 3 */
    CHECK(lbr_shtp_parse_header(a, &h));
    CHECK_EQ_U(h.len, 19);
    CHECK(!h.continuation);
    CHECK_EQ_U(h.channel, 3);
    CHECK_EQ_U(h.seq, 7);

    const uint8_t b[4] = {0x05, 0x81, 0x02, 0xFF}; /* bit 15: continuation, length 0x105 */
    CHECK(lbr_shtp_parse_header(b, &h));
    CHECK_EQ_U(h.len, 0x105);
    CHECK(h.continuation);

    const uint8_t dead[4] = {0xFF, 0xFF, 0xFF, 0xFF}; /* reserved: a failed peripheral */
    CHECK(!lbr_shtp_parse_header(dead, &h));
}

static void test_set_feature_matches_datasheet(void)
{
    /* [DS] Figure 5-1: the accelerometer at 60 ms (0x0000EA60), sequence 0. */
    static const uint8_t want[21] = {0x15, 0x00, 0x02, 0x00, 0xFD, 0x01, 0, 0, 0, 0x60, 0xEA,
                                     0,    0,    0,    0,    0,    0,    0, 0, 0, 0};
    uint8_t              cmd[LBR_SH2_SET_FEATURE_SIZE];
    uint8_t              out[32];
    lbr_sh2_set_feature(cmd, LBR_SH2_ACCELEROMETER, 60000, 0);
    size_t n = lbr_shtp_build(out, sizeof out, LBR_SHTP_CH_CONTROL, 0, cmd, sizeof cmd);
    CHECK_EQ_U(n, sizeof want);
    CHECK(memcmp(out, want, sizeof want) == 0);

    /* 100 Hz with a batch interval: little-endian fields at bytes 5 and 9. */
    lbr_sh2_set_feature(cmd, LBR_SH2_ROTATION_VECTOR, 10000, 0x01020304);
    CHECK_EQ_U(cmd[1], 0x05);
    CHECK_EQ_U(cmd[5], 0x10);
    CHECK_EQ_U(cmd[6], 0x27);
    CHECK_EQ_U(cmd[9], 0x04);
    CHECK_EQ_U(cmd[12], 0x01);

    CHECK_EQ_U(lbr_shtp_build(out, 8, 2, 0, cmd, sizeof cmd), 0); /* does not fit */
}

static void test_report_lengths(void)
{
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_ACCELEROMETER), 10);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_GYRO_CALIBRATED), 10);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_ROTATION_VECTOR), 14);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_GAME_ROTATION), 12);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_BASE_TIMESTAMP), 5);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_TIMESTAMP_REBASE), 5);
    CHECK_EQ_U(lbr_sh2_report_len(LBR_SH2_GET_FEATURE_RESP), 17);
    CHECK_EQ_U(lbr_sh2_report_len(0x99), 0);
}

/* The Figure 5-2 example, then gyro and rotation vector in one cargo. */
static void test_input_reports(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_ROTATION);
    uint8_t buf[128];

    /* Base delta 5 ticks; accelerometer seq 9, status 3, delay 2 ticks;
     * x = 256 (1 m/s^2, Q8), y = -2560 (-10), z = 2509 (9.80078). */
    const uint8_t accel[] = {0xFB, 5, 0, 0, 0, 0x01, 9, 0x03, 2, 0x00, 1, 0x00, 0xF6, 0xCD, 0x09};
    size_t        n       = xfer(buf, LBR_SHTP_CH_INPUT, 0, accel, sizeof accel);
    CHECK_EQ_U(n, 19);
    lbr_bno085_on_transfer(&s, buf, n, 1000000);
    CHECK_EQ_U(s.packets, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].reports, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].at_us, 1000000 - 300); /* (5 - 2) x 100 us ago */

    /* Gyro x = 512 (1 rad/s, Q9), y = -256 (-0.5), z = 0; rotation vector
     * i = j = 0, k = 11585, real = 11585 (90 deg about z, Q14), accuracy. */
    const uint8_t rest[] = {0xFB, 0,    0,    0,    0,    0x02, 1,    0x02, 0,   0x00,
                            0x02, 0x00, 0xFF, 0x00, 0x00, 0x05, 4,    0x03, 0,   0,
                            0,    0,    0,    0x41, 0x2D, 0x41, 0x2D, 0x00, 0x08};
    n                    = xfer(buf, LBR_SHTP_CH_INPUT, 1, rest, sizeof rest);
    lbr_bno085_on_transfer(&s, buf, n, 1000500);
    CHECK_EQ_U(s.seq_errors, 0);
    CHECK_EQ_U(s.unknown_ids, 0);

    fill(&s, 1001000, 30000);
    for (size_t i = 0; i < LBR_BNO085_CHANNELS; i++) {
        CHECK(r[i].valid);
    }
    CHECK(near(r[0].v.f32, 1.0f));
    CHECK(near(r[1].v.f32, -10.0f));
    CHECK(near(r[2].v.f32, 2509.0f / 256.0f));
    CHECK(near(r[3].v.f32, 1.0f));
    CHECK(near(r[4].v.f32, -0.5f));
    CHECK(near(r[5].v.f32, 0.0f));
    CHECK(near(r[6].v.f32, 11585.0f / 16384.0f)); /* w = real */
    CHECK(near(r[7].v.f32, 0.0f));
    CHECK(near(r[8].v.f32, 0.0f));
    CHECK(near(r[9].v.f32, 11585.0f / 16384.0f)); /* z = k */
    CHECK(lbr_bno085_calibrated(&s));             /* statuses 3, 2, 3 */

    /* Three periods later every group is stale: NO_DATA, never the old value. */
    fill(&s, 1000000 + 30000 + 1, 30000);
    for (size_t i = 0; i < 3; i++) {
        CHECK(!r[i].valid);
        CHECK_EQ_U(r[i].reason, LBR_UNAVAIL_NO_DATA);
    }
    CHECK(r[3].valid); /* the gyro report came 500 us later */
}

static void test_status_and_delay_bits(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_ROTATION);
    uint8_t buf[64];
    /* Status 0x07: accuracy 3, delay upper bits 1 -> delay 256 + 4 = 260
     * ticks; base 300 ticks -> 40 ticks (4 ms) old. */
    const uint8_t c[] = {0xFB, 0x2C, 0x01, 0, 0, 0x01, 0, 0x07, 4, 0, 0, 0, 0, 0, 0};
    size_t        n   = xfer(buf, LBR_SHTP_CH_INPUT, 0, c, sizeof c);
    lbr_bno085_on_transfer(&s, buf, n, 500000);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].status, 3);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].at_us, 500000 - 4000);

    /* Rebase ([SH2] 7.2.2): base 100, rebase 90, delay 5 -> 5 ticks old. */
    const uint8_t d[] = {0xFB, 100, 0, 0, 0, 0xFA, 90, 0, 0, 0, 0x01, 1, 0x03, 5, 0, 0, 0, 0, 0, 0};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 1, d, sizeof d);
    lbr_bno085_on_transfer(&s, buf, n, 600000);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].at_us, 600000 - 500);

    /* A report "from the future" (delay beyond the base) is clamped to now. */
    const uint8_t e[] = {0xFB, 0, 0, 0, 0, 0x01, 2, 0x03, 50, 0, 0, 0, 0, 0, 0};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 2, e, sizeof e);
    lbr_bno085_on_transfer(&s, buf, n, 700000);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].at_us, 700000);

    /* The reserved base delta: no time, so the report is not taken. */
    const uint8_t f[] = {0xFB, 0xFF, 0xFF, 0xFF, 0x7F, 0x01, 3, 0x03, 0, 9, 0, 0, 0, 0, 0};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 3, f, sizeof f);
    lbr_bno085_on_transfer(&s, buf, n, 800000);
    CHECK_EQ_U(s.bad_timestamps, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].raw[0], 0);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].seq_gaps, 0);
}

static void test_quaternion_checks(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_ROTATION);
    uint8_t buf[64];
    /* Unit quaternion, status 0: with the magnetometer rotation vector that
     * is the heading's accuracy only, so the quaternion is still reported
     * (pitch and roll are good); the low accuracy shows in calibrated(). */
    const uint8_t a[] = {0x05, 0, 0x00, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x40, 0, 0};
    size_t        n   = xfer(buf, LBR_SHTP_CH_INPUT, 0, a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n, 100000);
    fill(&s, 100000, 30000);
    for (size_t i = 6; i < 10; i++) {
        CHECK(r[i].valid);
    }
    CHECK(near(r[6].v.f32, 1.0f));
    CHECK(!lbr_bno085_calibrated(&s));

    /* Far from unit length (real = 0.5): OUT_OF_RANGE. */
    const uint8_t b[] = {0x05, 1, 0x01, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x20, 0, 0};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 1, b, sizeof b);
    lbr_bno085_on_transfer(&s, buf, n, 110000);
    fill(&s, 110000, 30000);
    CHECK(!r[6].valid);
    CHECK_EQ_U(r[6].reason, LBR_UNAVAIL_OUT_OF_RANGE);
    CHECK(lbr_bno085_calibrated(&s));

    /* The game rotation vector is ignored while the rotation vector runs. */
    const uint8_t g[] = {0x08, 0, 0x03, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x40};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 2, g, sizeof g);
    lbr_bno085_on_transfer(&s, buf, n, 120000);
    CHECK_EQ_U(s.g[LBR_BNO085_QUAT].reports, 2);
}

static void test_game_rotation_vector(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_GAME);
    CHECK_EQ_U(lbr_bno085_rv_report(&s), LBR_SH2_GAME_ROTATION);
    uint8_t buf[64];
    /* real = -1 (0xC000): still a unit quaternion. */
    const uint8_t g[] = {0x08, 0, 0x03, 0, 0, 0, 0, 0, 0, 0, 0x00, 0xC0};
    size_t        n   = xfer(buf, LBR_SHTP_CH_WAKE, 0, g, sizeof g);
    lbr_bno085_on_transfer(&s, buf, n, 5000);
    fill(&s, 5000, 30000);
    CHECK(r[6].valid);
    CHECK(near(r[6].v.f32, -1.0f));
    CHECK(!r[0].valid);
    CHECK_EQ_U(r[0].reason, LBR_UNAVAIL_NO_DATA);
    const uint8_t rv[] = {0x05, 0, 0x03, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x40, 0, 0};
    n                  = xfer(buf, LBR_SHTP_CH_INPUT, 0, rv, sizeof rv);
    lbr_bno085_on_transfer(&s, buf, n, 6000);
    CHECK_EQ_U(s.g[LBR_BNO085_QUAT].reports, 1);

    /* The game rotation vector marked unreliable (status 0: accelerometer
     * and gyroscope not trusted yet) reads NOT_CALIBRATED. */
    const uint8_t u[] = {0x08, 1, 0x00, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x40};
    n                 = xfer(buf, LBR_SHTP_CH_WAKE, 1, u, sizeof u);
    lbr_bno085_on_transfer(&s, buf, n, 7000);
    fill(&s, 7000, 30000);
    for (size_t i = 6; i < 10; i++) {
        CHECK(!r[i].valid);
        CHECK_EQ_U(r[i].reason, LBR_UNAVAIL_NOT_CALIBRATED);
    }
    CHECK(!lbr_bno085_calibrated(&s));
}

/* SHTP 1000-3535 2.3.1: the hub numbers every read, so on I2C the 4-byte
 * header read and the full read that follows use consecutive numbers. */
static void test_header_read_sequence(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_GAME);
    uint8_t       buf[64];
    const uint8_t a[] = {0x01, 0, 0x03, 0, 0, 0, 0, 0, 0, 0};
    uint8_t       seq = 10;
    for (int k = 0; k < 5; k++) {
        size_t n = xfer(buf, LBR_SHTP_CH_INPUT, seq, a, sizeof a);
        lbr_bno085_on_header(&s, buf); /* header read: seq */
        n      = xfer(buf, LBR_SHTP_CH_INPUT, (uint8_t)(seq + 1u), a, sizeof a);
        buf[1] = (uint8_t)(buf[1] | 0x80u); /* the rest, as a continuation */
        lbr_bno085_on_transfer(&s, buf, n, 1000u * (unsigned)k);
        seq = (uint8_t)(seq + 2u);
    }
    CHECK_EQ_U(s.seq_errors, 0);
    CHECK_EQ_U(s.packets, 5);
    /* A hub that repeats the number on the full read is fine too. */
    for (int k = 0; k < 3; k++) {
        size_t n = xfer(buf, LBR_SHTP_CH_INPUT, seq, a, sizeof a);
        lbr_bno085_on_header(&s, buf);
        lbr_bno085_on_transfer(&s, buf, n, 10000);
        seq = (uint8_t)(seq + 1u);
    }
    CHECK_EQ_U(s.seq_errors, 0);
    /* A real gap is still counted (once), on the header read. */
    seq      = (uint8_t)(seq + 3u);
    size_t n = xfer(buf, LBR_SHTP_CH_INPUT, seq, a, sizeof a);
    lbr_bno085_on_header(&s, buf);
    n = xfer(buf, LBR_SHTP_CH_INPUT, (uint8_t)(seq + 1u), a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n, 20000);
    CHECK_EQ_U(s.seq_errors, 1);
    /* An empty header (nothing queued) is not a transfer. */
    const uint8_t empty[4] = {0, 0, 0, 0};
    lbr_bno085_on_header(&s, empty);
    CHECK(!s.hdr_pending);
    /* The full read must follow its own header: a transfer on another
     * channel after a header is checked on its own. */
    n = xfer(buf, LBR_SHTP_CH_INPUT, (uint8_t)(seq + 2u), a, sizeof a);
    lbr_bno085_on_header(&s, buf);
    n = xfer(buf, LBR_SHTP_CH_CONTROL, 77, a, 0);
    lbr_bno085_on_transfer(&s, buf, n, 30000);
    CHECK_EQ_U(s.seq_errors, 1); /* control channel not seen before: no error */
}

static void test_reset_and_control(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_ROTATION);
    uint8_t       buf[64];
    const uint8_t accel[] = {0x01, 0, 0x03, 0, 1, 0, 0, 0, 0, 0};
    size_t        n       = xfer(buf, LBR_SHTP_CH_INPUT, 0, accel, sizeof accel);
    lbr_bno085_on_transfer(&s, buf, n, 1000);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].reports, 1);

    /* Advertisement on channel 0, then "reset complete" on channel 1. */
    const uint8_t adv[] = {0x00, 0x01, 0x04, 0x01, 0x00, 0x00, 0x00};
    n                   = xfer(buf, LBR_SHTP_CH_COMMAND, 0, adv, sizeof adv);
    lbr_bno085_on_transfer(&s, buf, n, 2000);
    CHECK_EQ_U(s.adverts, 1);
    const uint8_t done = LBR_SHTP_EXEC_RESET_COMPLETE;
    n                  = xfer(buf, LBR_SHTP_CH_EXECUTABLE, 0, &done, 1);
    lbr_bno085_on_transfer(&s, buf, n, 3000);
    CHECK(s.reset_complete);
    CHECK_EQ_U(s.resets, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].reports, 0);
    fill(&s, 3000, 30000);
    CHECK(!r[0].valid);

    /* The hub's sequence numbers restart: no error for the first cargo. */
    const uint8_t resp[] = {0xFC, 0x02, 0, 0, 0, 0x10, 0x27, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    n                    = xfer(buf, LBR_SHTP_CH_CONTROL, 0, resp, sizeof resp);
    lbr_bno085_on_transfer(&s, buf, n, 4000);
    CHECK_EQ_U(s.granted_us[LBR_BNO085_GYRO], 10000);
    n = xfer(buf, LBR_SHTP_CH_INPUT, 0, accel, sizeof accel);
    lbr_bno085_on_transfer(&s, buf, n, 5000);
    CHECK_EQ_U(s.seq_errors, 0);
}

static void test_counters(void)
{
    lbr_bno085_t s;
    lbr_bno085_init(&s, LBR_BNO085_RV_ROTATION);
    uint8_t buf[64];

    /* A skipped SHTP sequence number, and skipped report sequence numbers. */
    uint8_t a[] = {0x01, 5, 0x03, 0, 0, 0, 0, 0, 0, 0};
    size_t  n   = xfer(buf, LBR_SHTP_CH_INPUT, 0, a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n, 1000);
    a[1] = 8;
    n    = xfer(buf, LBR_SHTP_CH_INPUT, 2, a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n, 2000);
    CHECK_EQ_U(s.seq_errors, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].seq_gaps, 2);

    /* An unknown report id cuts the rest of the cargo; the report before it counts. */
    const uint8_t u[] = {0x01, 9, 0x03, 0, 0, 0, 0, 0, 0, 0, 0x99, 1, 2, 3};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 3, u, sizeof u);
    lbr_bno085_on_transfer(&s, buf, n, 3000);
    CHECK_EQ_U(s.unknown_ids, 1);
    CHECK_EQ_U(s.g[LBR_BNO085_ACCEL].reports, 3);

    /* A report cut by the end of the cargo, a transfer cut short, a bad
     * header, an empty BNO086 answer (ignored). */
    const uint8_t t[] = {0x01, 10, 0x03, 0, 0};
    n                 = xfer(buf, LBR_SHTP_CH_INPUT, 4, t, sizeof t);
    lbr_bno085_on_transfer(&s, buf, n, 4000);
    CHECK_EQ_U(s.short_packets, 1);
    n = xfer(buf, LBR_SHTP_CH_INPUT, 5, a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n - 1, 5000);
    CHECK_EQ_U(s.short_packets, 2);
    const uint8_t bad[4] = {0x02, 0x00, 0x03, 0x00};
    lbr_bno085_on_transfer(&s, bad, 4, 6000);
    CHECK_EQ_U(s.short_packets, 3);
    const uint8_t empty[4] = {0, 0, 0, 0};
    lbr_bno085_on_transfer(&s, empty, 4, 7000);
    CHECK_EQ_U(s.short_packets, 3);

    /* An oversized transfer read in chunks: counted once, sequence kept. */
    const uint8_t big0[4] = {0x2C, 0x01, LBR_SHTP_CH_INPUT, 7};
    const uint8_t big1[4] = {0x34, 0x80, LBR_SHTP_CH_INPUT, 8};
    lbr_bno085_skipped(&s, big0, true);
    lbr_bno085_skipped(&s, big0, false);
    lbr_bno085_skipped(&s, big1, false);
    CHECK_EQ_U(s.oversize, 1);
    uint32_t before = s.seq_errors;
    n               = xfer(buf, LBR_SHTP_CH_INPUT, 9, a, sizeof a);
    lbr_bno085_on_transfer(&s, buf, n, 8000);
    CHECK_EQ_U(s.seq_errors, before);
}

int main(void)
{
    RUN(test_header);
    RUN(test_set_feature_matches_datasheet);
    RUN(test_report_lengths);
    RUN(test_input_reports);
    RUN(test_status_and_delay_bits);
    RUN(test_quaternion_checks);
    RUN(test_game_rotation_vector);
    RUN(test_header_read_sequence);
    RUN(test_reset_and_control);
    RUN(test_counters);
    TEST_MAIN_END();
}
