#include <math.h>

#include "lbr/part_mlx90614.h"
#include "lbr_test.h"

/* Melexis MLX90614: SMBus PEC, Read Word framing, and Tobj conversion, with
 * the datasheet's own examples (DOC#3901090614, Datasheet Rev 021). */

static bool near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_pec_datasheet_examples(void)
{
    /* Figure 6, read word: SA 0x5A, read RAM 0x07, result 0x3AD2, PEC 0x30. */
    const uint8_t read_word[] = {0xB4, 0x07, 0xB5, 0xD2, 0x3A};
    CHECK_EQ_U(lbr_smbus_pec(read_word, sizeof read_word), 0x30);
    /* Figure 7, write word: write EEPROM 0x02, data 0xC807, PEC 0x48. */
    const uint8_t write_word[] = {0xB4, 0x22, 0x07, 0xC8};
    CHECK_EQ_U(lbr_smbus_pec(write_word, sizeof write_word), 0x48);
    /* Figure 8, enter sleep: command 0xFF, PEC 0xE8. */
    const uint8_t sleep[] = {0xB4, 0xFF};
    CHECK_EQ_U(lbr_smbus_pec(sleep, sizeof sleep), 0xE8);
    /* CRC-8 basics: empty message is the initial value 0; one byte 0x01 is
     * the polynomial itself. */
    CHECK_EQ_U(lbr_smbus_pec(NULL, 0), 0x00);
    const uint8_t one[] = {0x01};
    CHECK_EQ_U(lbr_smbus_pec(one, 1), 0x07);
}

static void test_read_word(void)
{
    uint16_t      w     = 0;
    const uint8_t ok[3] = {0xD2, 0x3A, 0x30}; /* Figure 6 */
    CHECK(lbr_mlx90614_word(0x5A, LBR_MLX90614_CMD_RAM_TOBJ1, ok, &w));
    CHECK_EQ_U(w, 0x3AD2);

    /* A flipped data bit, a wrong PEC, or the reply of another address or
     * command fails the check and leaves *word alone. */
    w                      = 0x1111;
    const uint8_t flip[3]  = {0xD3, 0x3A, 0x30};
    const uint8_t badp[3]  = {0xD2, 0x3A, 0x31};
    const uint8_t stuck[3] = {0xFF, 0xFF, 0xFF}; /* SDA held high */
    CHECK(!lbr_mlx90614_word(0x5A, 0x07, flip, &w));
    CHECK(!lbr_mlx90614_word(0x5A, 0x07, badp, &w));
    CHECK(!lbr_mlx90614_word(0x5A, 0x07, stuck, &w));
    CHECK(!lbr_mlx90614_word(0x5B, 0x07, ok, &w));
    CHECK(!lbr_mlx90614_word(0x5A, 0x06, ok, &w));
    CHECK_EQ_U(w, 0x1111);

    /* Another address: the PEC follows it. */
    const uint8_t msg[]   = {0x5B << 1, 0x07, (0x5B << 1) | 1, 0xD2, 0x3A};
    const uint8_t at5b[3] = {0xD2, 0x3A, lbr_smbus_pec(msg, sizeof msg)};
    CHECK(lbr_mlx90614_word(0x5B, 0x07, at5b, &w));
    CHECK_EQ_U(w, 0x3AD2);
}

static void test_tobj(void)
{
    float                c   = 0.0f;
    lbr_unavail_reason_t why = LBR_UNAVAIL_UNSPECIFIED;

    /* Section 4.1.8.2 examples. */
    CHECK(lbr_mlx90614_tobj_c(0x3AF7, &c, &why));
    CHECK(near(c, 28.75f, 0.005f));
    CHECK(lbr_mlx90614_tobj_c(0x3AF8, &c, &why));
    CHECK(near(c, 28.77f, 0.005f));
    CHECK(lbr_mlx90614_tobj_c(0x3AD2, &c, &why)); /* Figure 6 */
    CHECK(near(c, 28.01f, 0.005f));
    CHECK(lbr_mlx90614_tobj_c(0x27AD, &c, &why)); /* linearization floor */
    CHECK(near(c, -70.01f, 0.005f));
    CHECK(lbr_mlx90614_tobj_c(0x7FFE, &c, &why)); /* last code below saturation */
    CHECK(near(c, 382.17f, 0.005f));
    /* 0.02 K/LSB: one count is 0.02 deg C. */
    float c1 = 0.0f;
    CHECK(lbr_mlx90614_tobj_c(0x3AF9, &c1, &why));
    CHECK(near(c1 - 28.77f, 0.02f, 0.005f));

    /* Error flag (bit 15): SENSOR_FAULT, whatever the rest says. */
    c = 123.0f;
    CHECK(!lbr_mlx90614_tobj_c(0x8000, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_SENSOR_FAULT);
    CHECK(!lbr_mlx90614_tobj_c(0x8000 | 0x3AF7, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_SENSOR_FAULT);
    CHECK(!lbr_mlx90614_tobj_c(0xFFFF, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_SENSOR_FAULT);
    CHECK(near(c, 123.0f, 0.0f)); /* never written on failure */

    /* Outside the part's range: below the floor, and the saturation code. */
    CHECK(!lbr_mlx90614_tobj_c(0x27AC, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_OUT_OF_RANGE);
    CHECK(!lbr_mlx90614_tobj_c(0x0000, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_OUT_OF_RANGE);
    CHECK(!lbr_mlx90614_tobj_c(0x7FFF, &c, &why));
    CHECK_EQ_U(why, LBR_UNAVAIL_OUT_OF_RANGE);
}

static void test_emissivity(void)
{
    /* Section 4.1.3.3: 0xFFFF = 1.0 (factory), word = round(65535 x e). */
    CHECK(near(lbr_mlx90614_emissivity(0xFFFF), 1.0f, 1e-6f));
    CHECK(near(lbr_mlx90614_emissivity(0xF332), 0.95f, 1e-5f)); /* round(65535 x 0.95) */
    CHECK(near(lbr_mlx90614_emissivity(0x199A), 0.1f, 1e-5f));
}

int main(void)
{
    RUN(test_pec_datasheet_examples);
    RUN(test_read_word);
    RUN(test_tobj);
    RUN(test_emissivity);
    TEST_MAIN_END();
}
