#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * CAN bit timing (pure; host-tested). Every board computes its timing here
 * instead of leaving it to the driver, so the ESP32-C5 boards (TWAI-FD core,
 * 80 MHz PLL clock, prescaler from 1) and the ESP32-S3 bench board (SJA1000
 * core, 80 MHz APB clock, even prescaler, TSEG1 <= 16, TSEG2 <= 8, SJW <= 4)
 * get identical bit timing, not just the same bit rate.
 *
 * One bit = SYNC (1 tq) + TSEG1 (propagation + phase 1) + TSEG2 (phase 2);
 * the bus is sampled at the end of TSEG1. The limits below are the
 * intersection of both cores' register ranges, so a timing valid here is
 * valid on either. TSEG2 is at least 2 tq, so resynchronization always has
 * room (a single-quantum phase 2 would leave SJW at 1); SJW is TSEG2 up to
 * 4 tq, as large as the phase buffer allows.
 */

#define LBR_CAN_TSEG1_MAX 16u
#define LBR_CAN_TSEG2_MIN 2u
#define LBR_CAN_TSEG2_MAX 8u
#define LBR_CAN_SJW_MAX   4u
#define LBR_CAN_TQ_MIN    8u  /* time quanta per bit considered */
#define LBR_CAN_TQ_MAX    25u /* 1 + 16 + 8 */

typedef struct {
    uint32_t brp;        /* source clock cycles per time quantum (even) */
    uint8_t  tseg1;      /* tq, propagation + phase 1 */
    uint8_t  tseg2;      /* tq, phase 2 */
    uint8_t  sjw;        /* tq */
    uint8_t  tq_per_bit; /* 1 + tseg1 + tseg2 */
    uint16_t sp_permill; /* sample point actually reached, 1/1000 of a bit */
} lbr_can_timing_t;

/*
 * The timing for `bitrate` from a `src_hz` clock with the sample point
 * nearest `sp_permill`: among the quanta counts that divide the clock
 * exactly, the one whose sample point is closest, then the one with the
 * most quanta. False if none divides exactly or the sample point is outside
 * 500..950 permill.
 */
bool lbr_can_timing(uint32_t src_hz, uint32_t bitrate, uint16_t sp_permill, lbr_can_timing_t *out);
