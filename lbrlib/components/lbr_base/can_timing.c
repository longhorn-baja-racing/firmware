#include "lbr/can_timing.h"

/* CAN bit timing (lbr/can_timing.h). */

bool lbr_can_timing(uint32_t src_hz, uint32_t bitrate, uint16_t sp_permill, lbr_can_timing_t *out)
{
    if (bitrate == 0 || src_hz < bitrate || sp_permill < 500 || sp_permill > 950) {
        return false;
    }
    bool     found    = false;
    uint32_t best_err = 0;
    for (uint32_t tq = LBR_CAN_TQ_MAX; tq >= LBR_CAN_TQ_MIN; tq--) {
        uint64_t per_bit = (uint64_t)bitrate * tq;
        if (src_hz % per_bit != 0) {
            continue;
        }
        uint32_t brp = (uint32_t)(src_hz / per_bit);
        if (brp < 2 || (brp & 1u) != 0) {
            continue; /* the S3's prescaler counts in twos */
        }
        /* Sample point after SYNC + TSEG1 quanta: nearest whole quantum. */
        uint32_t at    = (tq * sp_permill + 500u) / 1000u;
        uint32_t tseg1 = at - 1u;
        uint32_t tseg2 = tq - at;
        if (tseg1 < 1 || tseg1 > LBR_CAN_TSEG1_MAX || tseg2 < LBR_CAN_TSEG2_MIN ||
            tseg2 > LBR_CAN_TSEG2_MAX) {
            continue;
        }
        uint32_t sp  = at * 1000u / tq;
        uint32_t err = sp > sp_permill ? sp - sp_permill : sp_permill - sp;
        if (!found || err < best_err) { /* ties keep the larger tq count (seen first) */
            found    = true;
            best_err = err;
            *out     = (lbr_can_timing_t){
                .brp        = brp,
                .tseg1      = (uint8_t)tseg1,
                .tseg2      = (uint8_t)tseg2,
                .sjw        = (uint8_t)(tseg2 < LBR_CAN_SJW_MAX ? tseg2 : LBR_CAN_SJW_MAX),
                .tq_per_bit = (uint8_t)tq,
                .sp_permill = (uint16_t)sp,
            };
        }
    }
    return found;
}
