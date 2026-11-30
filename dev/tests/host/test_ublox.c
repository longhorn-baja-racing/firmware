#include "lbr/part_ublox.h"
#include "lbr_test.h"

/*
 * u-blox M10 UBX frames and the GPS boot sequence (lbr/part_ublox.h).
 * Frame layout and checksum: u-blox M10 SPG 5.10 Interface Description
 * (UBX-21035062) 3.2, 3.4, 3.10.5; keys from its section 4.9.
 */

static void test_checksum_vectors(void)
{
    /* UBX-MON-VER poll and the UBX-ACK-ACK of a UBX-CFG-VALSET: frames
     * whose checksums are widely published. */
    uint8_t       out[16];
    const uint8_t mon_ver[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};
    CHECK_EQ_U(lbr_ubx_frame(out, sizeof out, 0x0A, 0x04, NULL, 0), sizeof mon_ver);
    CHECK(memcmp(out, mon_ver, sizeof mon_ver) == 0);

    const uint8_t ack_body[] = {0x06, 0x8A};
    const uint8_t ack[]      = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8A, 0x98, 0xC1};
    CHECK_EQ_U(lbr_ubx_frame(out, sizeof out, 0x05, 0x01, ack_body, 2), sizeof ack);
    CHECK(memcmp(out, ack, sizeof ack) == 0);

    CHECK_EQ_U(lbr_ubx_frame(out, 9, 0x05, 0x01, ack_body, 2), 0); /* does not fit */
}

static void test_keys(void)
{
    uint8_t p[32];
    size_t  n = 0;
    /* Value size from bits 30..28: L (1), U1 (2), U2 (3), U4 (4). */
    CHECK(lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_UART1OUTPROT_NMEA, 1));
    CHECK_EQ_U(n, 5);
    CHECK(lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_MSGOUT_GSV_UART1, 0));
    CHECK_EQ_U(n, 10);
    CHECK(lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_RATE_MEAS, 100));
    CHECK_EQ_U(n, 16);
    CHECK(lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_UART1_BAUDRATE, 115200));
    CHECK_EQ_U(n, 24);
    const uint8_t want[24] = {0x02, 0x00, 0x74, 0x10, 0x01, 0xC5, 0x00, 0x91,
                              0x20, 0x00, 0x01, 0x00, 0x21, 0x30, 0x64, 0x00,
                              0x01, 0x00, 0x52, 0x40, 0x00, 0xC2, 0x01, 0x00};
    CHECK(memcmp(p, want, sizeof want) == 0);
    CHECK(!lbr_ubx_add_key(p, 30, &n, LBR_UBX_KEY_UART1_BAUDRATE, 1));  /* full */
    CHECK(!lbr_ubx_add_key(p, sizeof p, &(size_t){0}, 0x50000001u, 1)); /* 8-byte: no */
}

static void test_nmea_config_frame(void)
{
    uint8_t out[LBR_UBX_CONFIG_MAX];
    size_t  n =
        lbr_ublox_nmea_config(out, sizeof out, 115200, 100, LBR_UBX_LAYER_RAM | LBR_UBX_LAYER_BBR);
    /* 4 header bytes, baud 8, NMEA out 5, rate meas 6, rate nav 6, six
     * message rates 5 each: 59 payload bytes. */
    CHECK_EQ_U(n, 59 + LBR_UBX_OVERHEAD);
    const uint8_t head[] = {0xB5, 0x62, 0x06, 0x8A, 59,   0x00, 0x00, 0x03, 0x00,
                            0x00, 0x01, 0x00, 0x52, 0x40, 0x00, 0xC2, 0x01, 0x00, /* baud */
                            0x02, 0x00, 0x74, 0x10, 0x01,                         /* NMEA out */
                            0x01, 0x00, 0x21, 0x30, 0x64, 0x00,                   /* 100 ms */
                            0x02, 0x00, 0x21, 0x30, 0x01, 0x00,                   /* nav 1 */
                            0xBB, 0x00, 0x91, 0x20, 0x01,                         /* GGA 1 */
                            0xAC, 0x00, 0x91, 0x20, 0x01,                         /* RMC 1 */
                            0xC0, 0x00, 0x91, 0x20, 0x01,                         /* GSA 1 */
                            0xC5, 0x00, 0x91, 0x20, 0x00,                         /* GSV 0 */
                            0xCA, 0x00, 0x91, 0x20, 0x00,                         /* GLL 0 */
                            0xB1, 0x00, 0x91, 0x20, 0x00};                        /* VTG 0 */
    CHECK_EQ_U(sizeof head, n - 2);
    CHECK(memcmp(out, head, sizeof head) == 0);
    uint8_t a = 0, b = 0; /* the Fletcher sums, written out ([M10] 3.4) */
    for (size_t i = 2; i < n - 2; i++) {
        a = (uint8_t)(a + out[i]);
        b = (uint8_t)(b + a);
    }
    CHECK_EQ_U(out[n - 2], a);
    CHECK_EQ_U(out[n - 1], b);
    CHECK_EQ_U(lbr_ublox_nmea_config(out, 40, 115200, 100, 1), 0);
}

static void test_ack_scanner(void)
{
    lbr_ubx_ack_t s = {0};
    /* NMEA around an ACK, a NAK, an ACK for another message, a bad checksum. */
    const uint8_t stream[] = {'$',  'G',  'N',  '\r', '\n', 0xB5, 0x62, 0x05, 0x01, 0x02,
                              0x00, 0x06, 0x8A, 0x98, 0xC1, 0xB5, 0xB5, 0x62, 0x05, 0x00,
                              0x02, 0x00, 0x06, 0x8A, 0x97, 0xBC, 0xB5, 0x62, 0x05, 0x01,
                              0x02, 0x00, 0x06, 0x01, 0x0F, 0x38, 0xB5, 0x62, 0x05, 0x01,
                              0x02, 0x00, 0x06, 0x8A, 0x98, 0xC2, '$'};
    lbr_ubx_ack_feed(&s, stream, 10); /* split anywhere */
    lbr_ubx_ack_feed(&s, stream + 10, sizeof stream - 10);
    CHECK_EQ_U(s.acks, 1);
    CHECK_EQ_U(s.naks, 1);
}

static void test_setup_ublox(void)
{
    lbr_ubx_setup_t  s;
    lbr_ubx_action_t a;
    lbr_ubx_setup_init(&s, 115200, 0);

    a = lbr_ubx_setup_step(&s, 0, 0, true); /* 9600 first */
    CHECK_EQ_U(a.set_baud, 9600);
    CHECK(a.send);
    a = lbr_ubx_setup_step(&s, 100000, 0, false); /* still sending: wait */
    CHECK_EQ_U(a.set_baud, 0);
    CHECK(!a.send);
    a = lbr_ubx_setup_step(&s, 200000, 0, true); /* then at the target */
    CHECK_EQ_U(a.set_baud, 115200);
    CHECK(a.send);
    a = lbr_ubx_setup_step(&s, 300000, 0, true); /* listen there */
    CHECK_EQ_U(a.set_baud, 0);
    CHECK(!a.send);
    CHECK_EQ_U(s.phase, LBR_UBX_LISTEN);
    a = lbr_ubx_setup_step(&s, 400000, 3, true);
    CHECK_EQ_U(s.phase, LBR_UBX_RUNNING);
    CHECK(s.ublox);
    CHECK_EQ_U(s.attempts, 1);

    /* Sentences keep it running; silence for LBR_UBX_LISTEN_US starts over. */
    lbr_ubx_setup_step(&s, 2000000, 9, true);
    lbr_ubx_setup_step(&s, 2000000 + LBR_UBX_LISTEN_US - 1, 9, true);
    CHECK_EQ_U(s.phase, LBR_UBX_RUNNING);
    a = lbr_ubx_setup_step(&s, 2000000 + LBR_UBX_LISTEN_US, 9, true);
    CHECK_EQ_U(a.set_baud, 9600);
    CHECK(a.send);
    CHECK_EQ_U(s.attempts, 2);
}

static void test_setup_other_make(void)
{
    lbr_ubx_setup_t  s;
    lbr_ubx_action_t a;
    lbr_ubx_setup_init(&s, 115200, 0);
    lbr_ubx_setup_step(&s, 0, 0, true);
    lbr_ubx_setup_step(&s, 100000, 0, true);
    lbr_ubx_setup_step(&s, 200000, 0, true);
    CHECK_EQ_U(s.phase, LBR_UBX_LISTEN);
    /* Nothing at the target baud: listen at 9600 instead. */
    a = lbr_ubx_setup_step(&s, 200000 + LBR_UBX_LISTEN_US, 0, true);
    CHECK_EQ_U(a.set_baud, 9600);
    CHECK(!a.send);
    CHECK_EQ_U(s.phase, LBR_UBX_FALLBACK);
    a = lbr_ubx_setup_step(&s, 4000000, 2, true);
    CHECK_EQ_U(s.phase, LBR_UBX_RUNNING);
    CHECK(!s.ublox);
    CHECK_EQ_U(s.baud, 9600);

    /* Nothing at 9600 either: start over, already at 9600. */
    lbr_ubx_setup_init(&s, 115200, 0);
    lbr_ubx_setup_step(&s, 0, 0, true);
    lbr_ubx_setup_step(&s, 1, 0, true);
    lbr_ubx_setup_step(&s, 2, 0, true);
    lbr_ubx_setup_step(&s, 2 + LBR_UBX_LISTEN_US, 0, true);
    a = lbr_ubx_setup_step(&s, 2 + 2 * LBR_UBX_LISTEN_US, 0, true);
    CHECK_EQ_U(a.set_baud, 0);
    CHECK(a.send);
    CHECK_EQ_U(s.attempts, 2);
}

static void test_setup_target_9600(void)
{
    lbr_ubx_setup_t  s;
    lbr_ubx_action_t a;
    lbr_ubx_setup_init(&s, 9600, 0);
    a = lbr_ubx_setup_step(&s, 0, 0, true);
    CHECK_EQ_U(a.set_baud, 9600);
    CHECK(a.send);
    a = lbr_ubx_setup_step(&s, 1, 0, true); /* one baud only: listen */
    CHECK(!a.send);
    CHECK_EQ_U(s.phase, LBR_UBX_LISTEN);
    a = lbr_ubx_setup_step(&s, 1 + LBR_UBX_LISTEN_US, 0, true); /* no fallback: resend */
    CHECK(a.send);
    CHECK_EQ_U(a.set_baud, 0);
}

int main(void)
{
    RUN(test_checksum_vectors);
    RUN(test_keys);
    RUN(test_nmea_config_frame);
    RUN(test_ack_scanner);
    RUN(test_setup_ublox);
    RUN(test_setup_other_make);
    RUN(test_setup_target_9600);
    TEST_MAIN_END();
}
