#include "lbr/part_ism330dhcx.h"

/* ST ISM330DHCX register values and conversions (lbr/part_ism330dhcx.h). */

/* Bus-mode settings first (datasheet section 7, note under Table 18), then
 * the data path and its filters, then the sensors on. */
const lbr_ism330dhcx_write_t lbr_ism330dhcx_config[LBR_ISM330DHCX_CONFIG_WRITES] = {
    {LBR_ISM330DHCX_CTRL9_XL, LBR_ISM330DHCX_CTRL9_XL_VALUE},
    {LBR_ISM330DHCX_CTRL4_C, LBR_ISM330DHCX_CTRL4_C_VALUE},
    {LBR_ISM330DHCX_CTRL3_C, LBR_ISM330DHCX_CTRL3_C_VALUE},
    {LBR_ISM330DHCX_CTRL6_C, LBR_ISM330DHCX_CTRL6_C_VALUE},
    {LBR_ISM330DHCX_CTRL7_G, LBR_ISM330DHCX_CTRL7_G_VALUE},
    {LBR_ISM330DHCX_CTRL8_XL, LBR_ISM330DHCX_CTRL8_XL_VALUE},
    {LBR_ISM330DHCX_CTRL1_XL, LBR_ISM330DHCX_CTRL1_XL_VALUE},
    {LBR_ISM330DHCX_CTRL2_G, LBR_ISM330DHCX_CTRL2_G_VALUE},
};

bool lbr_ism330dhcx_config_ok(const uint8_t ctrl1_to_4[4])
{
    return ctrl1_to_4[0] == LBR_ISM330DHCX_CTRL1_XL_VALUE &&
           ctrl1_to_4[1] == LBR_ISM330DHCX_CTRL2_G_VALUE &&
           ctrl1_to_4[2] == LBR_ISM330DHCX_CTRL3_C_VALUE &&
           ctrl1_to_4[3] == LBR_ISM330DHCX_CTRL4_C_VALUE;
}

bool lbr_ism330dhcx_filters_ok(const uint8_t ctrl6_to_8[3])
{
    return ctrl6_to_8[0] == LBR_ISM330DHCX_CTRL6_C_VALUE &&
           ctrl6_to_8[1] == LBR_ISM330DHCX_CTRL7_G_VALUE &&
           ctrl6_to_8[2] == LBR_ISM330DHCX_CTRL8_XL_VALUE;
}

float lbr_ism330dhcx_accel_m_per_s2(int16_t raw)
{
    return (float)raw * LBR_ISM330DHCX_ACCEL_M_S2_PER_LSB;
}

float lbr_ism330dhcx_gyro_rad_per_s(int16_t raw)
{
    return (float)raw * LBR_ISM330DHCX_GYRO_RAD_S_PER_LSB;
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)(uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

void lbr_ism330dhcx_decode(const uint8_t data[LBR_ISM330DHCX_DATA_LEN], float out[6])
{
    for (size_t i = 0; i < 3; i++) {
        out[i]     = lbr_ism330dhcx_accel_m_per_s2(le16(&data[6 + 2 * i])); /* OUTX_L_A.. */
        out[3 + i] = lbr_ism330dhcx_gyro_rad_per_s(le16(&data[2 * i]));     /* OUTX_L_G.. */
    }
}

int lbr_ism330dhcx_fill(uint8_t status, const uint8_t data[LBR_ISM330DHCX_DATA_LEN],
                        unsigned *stale, lbr_channels *ch)
{
    if ((status & LBR_ISM330DHCX_STATUS_RESERVED) != 0) {
        lbr_ch_missing_all(ch, LBR_UNAVAIL_BUS_ERROR); /* not a status byte: MISO stuck or noise */
        status = 0;
    } else {
        float v[6];
        lbr_ism330dhcx_decode(data, v);
        bool xl = (status & LBR_ISM330DHCX_STATUS_XLDA) != 0;
        bool g  = (status & LBR_ISM330DHCX_STATUS_GDA) != 0;
        for (size_t i = 0; i < 3; i++) {
            if (xl) {
                lbr_ch_f32(ch, i, v[i]);
            } else {
                lbr_ch_missing(ch, i, LBR_UNAVAIL_NO_DATA);
            }
            if (g) {
                lbr_ch_f32(ch, 3 + i, v[3 + i]);
            } else {
                lbr_ch_missing(ch, 3 + i, LBR_UNAVAIL_NO_DATA);
            }
        }
    }
    if ((status & (LBR_ISM330DHCX_STATUS_XLDA | LBR_ISM330DHCX_STATUS_GDA)) != 0) {
        *stale = 0;
        return 0;
    }
    if (*stale < LBR_ISM330DHCX_STALE_LIMIT) {
        (*stale)++;
    }
    return *stale >= LBR_ISM330DHCX_STALE_LIMIT ? -1 : 0;
}
