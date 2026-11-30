/* SX1261/2 parameter encodings (lbr/part_sx126x.h) against the byte values in
 * Semtech's "SX1261/2 Data Sheet" Rev 2.2 (DS). */

#include "lbr/part_sx126x.h"
#include "lbr_test.h"

static void test_rf_freq(void)
{
    /* DS 13.4.1: RfFreq = f * 2^25 / 32 MHz. */
    CHECK_EQ_U(lbr_sx126x_rf_freq(915000000u), 0x39300000u);
    CHECK_EQ_U(lbr_sx126x_rf_freq(868000000u), 0x36400000u);
    CHECK_EQ_U(lbr_sx126x_rf_freq(902300000u),
               (902300000ull * 33554432ull + 16000000u) / 32000000u);
    /* Rounded to the nearest step: 1 Hz is 1.048576 steps. */
    CHECK_EQ_U(lbr_sx126x_rf_freq(915000001u), 0x39300001u);
}

static void test_image_cal(void)
{
    uint8_t c[2];
    lbr_sx126x_image_cal(915000000u, c); /* DS Table 9-2, 902-928 MHz */
    CHECK_EQ_U(c[0], 0xE1u);
    CHECK_EQ_U(c[1], 0xE9u);
    lbr_sx126x_image_cal(902300000u, c);
    CHECK_EQ_U(c[0], 0xE1u);
    lbr_sx126x_image_cal(927900000u, c);
    CHECK_EQ_U(c[1], 0xE9u);
    lbr_sx126x_image_cal(868000000u, c); /* 863-870 MHz */
    CHECK_EQ_U(c[0], 0xD7u);
    CHECK_EQ_U(c[1], 0xDBu);
    lbr_sx126x_image_cal(433000000u, c); /* 430-440 MHz */
    CHECK_EQ_U(c[0], 0x6Bu);
    CHECK_EQ_U(c[1], 0x6Fu);
    lbr_sx126x_image_cal(150000000u, c); /* outside the table: 4 MHz steps */
    CHECK_EQ_U(c[0], 37u);
    CHECK_EQ_U(c[1], 38u);
    lbr_sx126x_image_cal(152000000u, c); /* on a step: still a non-empty range */
    CHECK_EQ_U(c[0], 38u);
    CHECK_EQ_U(c[1], 39u);
}

static void test_sync_word(void)
{
    CHECK_EQ_U(lbr_sx126x_sync_word(0x12), 0x1424u); /* private (DS Table 12-1) */
    CHECK_EQ_U(lbr_sx126x_sync_word(0x34), 0x3444u); /* public (LoRaWAN) */
    CHECK_EQ_U(lbr_sx126x_sync_word(0xAB), 0xA4B4u);
    CHECK_EQ_U(lbr_sx126x_sync_word(0x00), 0x0404u);
}

static void test_modulation(void)
{
    lbr_lora_modem_t m = {.sf = 9, .bw_hz = 125000, .cr = 1, .preamble = 8, .crc = true};
    uint8_t          p[4];
    CHECK_EQ_U(lbr_sx126x_modulation_params(&m, p), 4u);
    CHECK_EQ_U(p[0], 0x09u); /* SF9, Table 13-47 */
    CHECK_EQ_U(p[1], 0x04u); /* BW 125 kHz, Table 13-48 */
    CHECK_EQ_U(p[2], 0x01u); /* CR 4/5, Table 13-49 */
    CHECK_EQ_U(p[3], 0x00u); /* LDRO off: 4.1 ms symbols */

    m.sf = 11; /* 16.384 ms symbols: LDRO on (DS 13.4.5: SF11 and SF12 at 125 kHz) */
    lbr_sx126x_modulation_params(&m, p);
    CHECK_EQ_U(p[3], 0x01u);
    m.sf    = 12;
    m.bw_hz = 250000; /* SF12 at 250 kHz: also on */
    lbr_sx126x_modulation_params(&m, p);
    CHECK_EQ_U(p[1], 0x05u);
    CHECK_EQ_U(p[3], 0x01u);
    m.sf = 11; /* SF11 at 250 kHz: 8.2 ms, off */
    lbr_sx126x_modulation_params(&m, p);
    CHECK_EQ_U(p[3], 0x00u);
    m.sf    = 7;
    m.bw_hz = 500000;
    m.cr    = 4;
    lbr_sx126x_modulation_params(&m, p);
    CHECK_EQ_U(p[1], 0x06u);
    CHECK_EQ_U(p[2], 0x04u); /* CR 4/8 */

    CHECK_EQ_I(lbr_sx126x_bw_code(62500), 0x03);
    CHECK_EQ_I(lbr_sx126x_bw_code(31250), 0x02);
    CHECK_EQ_I(lbr_sx126x_bw_code(100000), -1);
    m.bw_hz = 100000; /* not a LoRa bandwidth */
    CHECK_EQ_U(lbr_sx126x_modulation_params(&m, p), 0u);
    m.bw_hz = 125000;
    m.cr    = 5; /* long interleaver codes are not used */
    CHECK_EQ_U(lbr_sx126x_modulation_params(&m, p), 0u);
    m.cr = 1;
    m.sf = 13;
    CHECK_EQ_U(lbr_sx126x_modulation_params(&m, p), 0u);
}

static void test_packet_params(void)
{
    lbr_lora_modem_t m = {.sf = 9, .bw_hz = 125000, .cr = 1, .preamble = 8, .crc = true};
    uint8_t          p[6];
    CHECK_EQ_U(lbr_sx126x_packet_params(&m, 87, false, p), 6u);
    const uint8_t want[6] = {0x00, 0x08, 0x00, 87, 0x01, 0x00}; /* Tables 13-66..13-70 */
    CHECK(memcmp(p, want, sizeof want) == 0);
    m.preamble = 0x1234;
    m.implicit = true;
    m.crc      = false;
    lbr_sx126x_packet_params(&m, 255, true, p);
    const uint8_t want2[6] = {0x12, 0x34, 0x01, 255, 0x00, 0x01};
    CHECK(memcmp(p, want2, sizeof want2) == 0);
}

static void test_tx_config(void)
{
    uint8_t pa[4], tx[2];
    lbr_sx126x_tx_config(22, pa, tx);
    const uint8_t want_pa[4] = {0x04, 0x07, 0x00, 0x01}; /* DS Table 13-21, +22 dBm */
    CHECK(memcmp(pa, want_pa, sizeof want_pa) == 0);
    CHECK_EQ_U(tx[0], 0x16u); /* +22 dBm (DS 13.4.4) */
    CHECK_EQ_U(tx[1], 0x04u); /* 200 us ramp (Table 13-41) */
    lbr_sx126x_tx_config(17, pa, tx);
    CHECK_EQ_U(tx[0], 17u);
    lbr_sx126x_tx_config(30, pa, tx); /* clamped */
    CHECK_EQ_U(tx[0], 0x16u);
    lbr_sx126x_tx_config(-9, pa, tx);
    CHECK_EQ_U(tx[0], 0xF7u);
    lbr_sx126x_tx_config(-20, pa, tx);
    CHECK_EQ_U(tx[0], 0xF7u);
}

static void test_tcxo_and_time(void)
{
    CHECK_EQ_I(lbr_sx126x_tcxo_code(1600), 0x00); /* DS Table 13-35 */
    CHECK_EQ_I(lbr_sx126x_tcxo_code(1800), 0x02);
    CHECK_EQ_I(lbr_sx126x_tcxo_code(2200), 0x03);
    CHECK_EQ_I(lbr_sx126x_tcxo_code(3300), 0x07);
    CHECK_EQ_I(lbr_sx126x_tcxo_code(2000), -1);
    CHECK_EQ_I(lbr_sx126x_tcxo_code(0), -1);

    CHECK_EQ_U(lbr_sx126x_time_steps(5000), 320u); /* 5 ms / 15.625 us */
    CHECK_EQ_U(lbr_sx126x_time_steps(15625), 1000u);
    CHECK_EQ_U(lbr_sx126x_time_steps(1), 1u); /* rounded up, never 0 = "no timeout" */
    CHECK_EQ_U(lbr_sx126x_time_steps(0), 0u);
    CHECK_EQ_U(lbr_sx126x_time_steps(4000000000u), 0xFFFFFEu); /* capped below continuous */
}

static void test_errata(void)
{
    CHECK_EQ_U(lbr_sx126x_tx_modulation_fix(0x01, 125000), 0x05u); /* DS 15.1 */
    CHECK_EQ_U(lbr_sx126x_tx_modulation_fix(0x05, 500000), 0x01u);
    CHECK_EQ_U(lbr_sx126x_tx_clamp_fix(0xC8), 0xDEu);           /* DS 15.2: reset 0xC8 */
    CHECK_EQ_U(lbr_sx126x_iq_polarity_fix(0x0D, false), 0x0Du); /* DS 15.4: reset 0x0D */
    CHECK_EQ_U(lbr_sx126x_iq_polarity_fix(0x09, false), 0x0Du);
    CHECK_EQ_U(lbr_sx126x_iq_polarity_fix(0x0D, true), 0x09u);
}

static void test_packet_status(void)
{
    lbr_sx126x_packet_status_t st;
    const uint8_t              raw[3] = {184, 0xF6, 190}; /* -92 dBm, -2.5 dB, -95 dBm */
    lbr_sx126x_packet_status(raw, &st);
    CHECK_EQ_I(st.rssi_x2, -184);
    CHECK_EQ_I(st.snr_x4, -10);
    CHECK_EQ_I(st.signal_rssi_x2, -190);
    const uint8_t strong[3] = {60, 40, 61}; /* -30 dBm, +10 dB */
    lbr_sx126x_packet_status(strong, &st);
    CHECK_EQ_I(st.rssi_x2, -60);
    CHECK_EQ_I(st.snr_x4, 40);
}

static void test_ldro_matches_airtime(void)
{
    /* The airtime math and the radio settings share one LDRO rule. */
    lbr_lora_modem_t m = {.sf = 10, .bw_hz = 125000, .cr = 1, .preamble = 8, .crc = true};
    CHECK(!lbr_lora_ldro(&m));
    m.sf = 11;
    CHECK(lbr_lora_ldro(&m));
    m.bw_hz = 500000;
    m.sf    = 12;
    CHECK(!lbr_lora_ldro(&m));
}

int main(void)
{
    RUN(test_rf_freq);
    RUN(test_image_cal);
    RUN(test_sync_word);
    RUN(test_modulation);
    RUN(test_packet_params);
    RUN(test_tx_config);
    RUN(test_tcxo_and_time);
    RUN(test_errata);
    RUN(test_packet_status);
    RUN(test_ldro_matches_airtime);
    TEST_MAIN_END();
}
