#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/driver.h"

/*
 * CEVA BNO085 / BNO086 sensor hub: the SHTP transport and the SH-2 reports
 * the chassis IMU uses (pure, host-tested; sensor_bno085_esp.c owns the I2C).
 *
 * Sources (cited next to each constant below):
 *   [DS]   BNO08X Data Sheet, 1000-3927 v1.17 (2023)
 *   [SH2]  SH-2 Reference Manual, 1000-3625 v1.9 (June 2021)
 *   [SHTP] SH-2 SHTP Reference Manual, 1000-3600 v1.6 (2017)
 *   [LIB]  CEVA's reference driver, github.com/ceva-dsp/sh2 (sh2.c, shtp.c),
 *          for the report-length table the hub also advertises at reset
 *
 * SHTP ([DS] 1.3.1): every transfer starts with a 4-byte header, length LSB,
 * length MSB (bit 15 = continuation of an earlier transfer, bits 14:0 the
 * cargo length plus the 4 header bytes), channel, and a per-channel,
 * per-direction sequence number that increments once per cargo or cargo
 * continuation. On I2C a read may be shorter than the length: the hub sends
 * the rest on later reads, each again behind a header, so a host reads the
 * 4-byte header first and then the whole transfer.
 *
 * The values kept are the latest of each report, in the part's own axes and
 * the SH-2 units: acceleration m/s^2 (Q8), calibrated angular rate rad/s
 * (Q9), orientation unit quaternion (Q14).
 */

/* [DS] 1.3.1, Figure 1-26. */
#define LBR_SHTP_HEADER_SIZE  4u
#define LBR_SHTP_CONTINUATION 0x8000u
#define LBR_SHTP_LEN_MASK     0x7FFFu

/* Channels ([DS] 1.3.1; [SHTP] 2.2 with N = 1 on the BNO08X). */
enum {
    LBR_SHTP_CH_COMMAND    = 0, /* SHTP command: the advertisement at reset */
    LBR_SHTP_CH_EXECUTABLE = 1, /* device commands (reset) and "reset complete" */
    LBR_SHTP_CH_CONTROL    = 2, /* SH-2 control: set feature, responses */
    LBR_SHTP_CH_INPUT      = 3, /* input reports (non-wake) */
    LBR_SHTP_CH_WAKE       = 4, /* input reports of wake sensors */
    LBR_SHTP_CH_GYRO_RV    = 5, /* gyro-integrated rotation vector (not used) */
    LBR_SHTP_CHANNELS      = 6,
};

/* Executable channel, one-byte cargoes ([DS] Figure 1-27; [SHTP] Figure 2). */
#define LBR_SHTP_EXEC_RESET          0x01u /* host -> hub: reset */
#define LBR_SHTP_EXEC_RESET_COMPLETE 0x01u /* hub -> host: reset complete */

/* SH-2 report ids ([SH2] 6.5.4, 6.5.5, 6.5.9, 6.5.13, 6.5.18, 6.5.19, 7.2). */
#define LBR_SH2_SET_FEATURE      0xFDu /* Set Feature Command, 17 bytes */
#define LBR_SH2_GET_FEATURE_RESP 0xFCu /* Get Feature Response, 17 bytes */
#define LBR_SH2_BASE_TIMESTAMP   0xFBu /* Base Timestamp Reference, 5 bytes */
#define LBR_SH2_TIMESTAMP_REBASE 0xFAu /* Timestamp Rebase, 5 bytes */
#define LBR_SH2_ACCELEROMETER    0x01u /* 10 bytes, m/s^2, Q8 */
#define LBR_SH2_GYRO_CALIBRATED  0x02u /* 10 bytes, rad/s, Q9 */
#define LBR_SH2_ROTATION_VECTOR  0x05u /* 14 bytes, unit quaternion Q14 + accuracy Q12 */
#define LBR_SH2_GAME_ROTATION    0x08u /* 12 bytes, unit quaternion Q14 (no magnetometer) */

#define LBR_SH2_SET_FEATURE_SIZE 17u
#define LBR_SH2_BASE_TS_INVALID  0x7FFFFFFF /* [SH2] 7.2.1: base delta overflowed */

/* Q points ([SH2] 6.5.9, 6.5.13, 6.5.18). */
#define LBR_SH2_ACCEL_Q 8
#define LBR_SH2_GYRO_Q  9
#define LBR_SH2_QUAT_Q  14

/* Length of SH-2 report `id` including the id byte, 0 if unknown ([LIB] sh2.c
 * sh2ReportLens; [SHTP] 2.3: lengths are fixed per report id). */
size_t lbr_sh2_report_len(uint8_t id);

typedef struct {
    uint16_t len;          /* cargo + header bytes (bits 14:0) */
    bool     continuation; /* bit 15 */
    uint8_t  channel;
    uint8_t  seq;
} lbr_shtp_header_t;

/* Decode a header. False for the reserved length 0xFFFF ([DS] 1.3.1: what a
 * failed peripheral produces). */
bool lbr_shtp_parse_header(const uint8_t h[LBR_SHTP_HEADER_SIZE], lbr_shtp_header_t *out);

/* Build one host -> hub transfer (the hub accepts no fragmented writes,
 * [DS] 1.3.1). Returns its length, or 0 if it does not fit in `cap`. */
size_t lbr_shtp_build(uint8_t *out, size_t cap, uint8_t channel, uint8_t seq, const uint8_t *cargo,
                      size_t n);

/* The Set Feature Command for one sensor ([SH2] 6.5.4): no change
 * sensitivity, not a wake or always-on sensor, report interval and batch
 * interval in microseconds (batch 0 = do not delay, [SH2] 6.5.1). */
void lbr_sh2_set_feature(uint8_t out[LBR_SH2_SET_FEATURE_SIZE], uint8_t report_id,
                         uint32_t interval_us, uint32_t batch_us);

/* Which orientation report the hub runs. */
typedef enum : uint8_t {
    LBR_BNO085_RV_ROTATION = 0, /* Rotation Vector: accel + gyro + magnetometer (heading) */
    LBR_BNO085_RV_GAME = 1, /* Game Rotation Vector: no magnetometer, heading drifts (default) */
} lbr_bno085_rv_t;

/* The three report groups, in channel order. */
enum {
    LBR_BNO085_ACCEL,
    LBR_BNO085_GYRO,
    LBR_BNO085_QUAT,
    LBR_BNO085_GROUPS,
};

#define LBR_BNO085_CHANNELS 10u /* accel x y z, gyro x y z, quat w x y z */

typedef struct {
    int16_t  raw[4];   /* accel/gyro: x y z; quat: i j k real (the SH-2 order) */
    uint8_t  status;   /* [SH2] 6.5.1 status bits 1:0: 0 unreliable .. 3 high */
    uint8_t  seq;      /* report sequence number */
    uint64_t at_us;    /* local time the hub sampled it (0 = none yet) */
    uint32_t reports;  /* reports received (wraps) */
    uint32_t seq_gaps; /* reports the sequence numbers say were missed */
} lbr_bno085_group_t;

typedef struct {
    lbr_bno085_rv_t    rv;
    lbr_bno085_group_t g[LBR_BNO085_GROUPS];

    /* Hub state. */
    bool     reset_complete;                /* "reset complete" seen since the last clear */
    uint32_t resets;                        /* "reset complete" responses (hub resets) */
    uint32_t adverts;                       /* SHTP advertisements */
    uint32_t granted_us[LBR_BNO085_GROUPS]; /* report interval in the last Get Feature Response */

    /* Transport counters (wrap). */
    uint32_t packets;        /* transfers parsed */
    uint32_t seq_errors;     /* transfers whose SHTP sequence number skipped */
    uint32_t short_packets;  /* length below 4 or beyond the bytes read, bad channel */
    uint32_t unknown_ids;    /* cargoes cut at an unknown report id */
    uint32_t bad_timestamps; /* base delta reserved (0x7FFFFFFF): reports with no time */
    uint32_t oversize;       /* transfers longer than the host buffer, discarded */
    uint8_t  next_seq[LBR_SHTP_CHANNELS];
    bool     seq_known[LBR_SHTP_CHANNELS];
    bool     hdr_pending; /* a header-only read was checked; its full read follows */
    uint8_t  hdr_channel;
    uint8_t  hdr_seq;
} lbr_bno085_t;

void lbr_bno085_init(lbr_bno085_t *s, lbr_bno085_rv_t rv);

/* The orientation report id this state runs (rotation or game rotation). */
uint8_t lbr_bno085_rv_report(const lbr_bno085_t *s);

/*
 * Parse one complete transfer (header + cargo) read at local time `now_us`.
 * `n` is the number of bytes read: at least the header's length (extra
 * bytes are ignored). A "reset complete" clears every group (the hub starts
 * with all sensors off, [DS] 5.2) and sets reset_complete.
 */
void lbr_bno085_on_transfer(lbr_bno085_t *s, const uint8_t *buf, size_t n, uint64_t now_us);

/*
 * The 4-byte header read that precedes each full read on I2C ([DS] 1.3.1).
 * The hub numbers every read it answers: SHTP 1000-3535 2.3.1, "the sequence
 * number is incremented for each read", so the header-only read uses one
 * number and the full read that follows (the rest, behind a continuation
 * header) the next. CEVA's reference receiver ([LIB] shtp.c rxAssemble)
 * checks every header it gets against the expected number. This checks the
 * header read and lets the full read that follows carry either the same
 * number (a hub that repeats the transfer) or the next one, so neither
 * behavior counts a false sequence error. Empty headers (length 0) are not
 * transfers and are ignored.
 */
void lbr_bno085_on_header(lbr_bno085_t *s, const uint8_t hdr[LBR_SHTP_HEADER_SIZE]);

/* A transfer too long for the host buffer, read in chunks and discarded:
 * `hdr` is the header of each chunk read (`first` for the first), which keeps
 * the sequence check in step and counts the transfer once in `oversize`. */
void lbr_bno085_skipped(lbr_bno085_t *s, const uint8_t hdr[LBR_SHTP_HEADER_SIZE], bool first);

/* Forget every report (a reset of the hub or of the host side). */
void lbr_bno085_clear(lbr_bno085_t *s);

/*
 * Fill the 10 channels from the latest reports at local time `now_us`: a
 * group older than `stale_us` (or never seen) reads NO_DATA; a quaternion
 * far from unit length OUT_OF_RANGE. A Game Rotation Vector the hub marks
 * unreliable (status 0: accelerometer and gyroscope not yet trusted) reads
 * NOT_CALIBRATED. The magnetometer Rotation Vector's status tracks the
 * heading accuracy alone ([SH2] 6.5.18: the accuracy estimate is the
 * heading's), which near the steel frame stays low while pitch and roll are
 * fine, so its quaternion is reported whatever its status; like
 * acceleration and rate, the status only feeds lbr_bno085_calibrated (the
 * heartbeat's calibration flag).
 */
void lbr_bno085_fill(const lbr_bno085_t *s, uint64_t now_us, uint64_t stale_us, lbr_channels *ch);

/* False while any group's latest report has status 0 (unreliable). */
bool lbr_bno085_calibrated(const lbr_bno085_t *s);

/* True if group `g` has a report newer than `stale_us` at `now_us`. */
bool lbr_bno085_fresh(const lbr_bno085_t *s, size_t g, uint64_t now_us, uint64_t stale_us);
