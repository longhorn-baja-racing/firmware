#include "lbr/part_bno085.h"

#include <math.h>
#include <string.h>

#include "lbr/bytes.h"

/* Report lengths including the id byte. [LIB] sh2.c sh2ReportLens (the same
 * table the hub advertises at reset, [SHTP] 2.3); input and control reports
 * share one id space ([SH2] 6.1). Every report the hub can put in a cargo is
 * listed so one we did not ask for is skipped, not mistaken for the end. */
static const struct {
    uint8_t id;
    uint8_t len;
} k_report_len[] = {
    {0x01, 10}, /* accelerometer */
    {0x02, 10}, /* gyroscope calibrated */
    {0x03, 10}, /* magnetic field calibrated */
    {0x04, 10}, /* linear acceleration */
    {0x05, 14}, /* rotation vector */
    {0x06, 10}, /* gravity */
    {0x07, 16}, /* gyroscope uncalibrated */
    {0x08, 12}, /* game rotation vector */
    {0x09, 14}, /* geomagnetic rotation vector */
    {0x0A, 8},  /* pressure */
    {0x0B, 8},  /* ambient light */
    {0x0C, 6},  /* humidity */
    {0x0D, 6},  /* proximity */
    {0x0E, 6},  /* temperature */
    {0x0F, 16}, /* magnetic field uncalibrated */
    {0x10, 5},  /* tap detector */
    {0x11, 12}, /* step counter */
    {0x12, 6},  /* significant motion */
    {0x13, 6},  /* stability classifier */
    {0x14, 16}, /* raw accelerometer */
    {0x15, 16}, /* raw gyroscope */
    {0x16, 16}, /* raw magnetometer */
    {0x18, 8},  /* step detector */
    {0x19, 6},  /* shake detector */
    {0x1A, 6},  /* flip detector */
    {0x1B, 8},  /* pickup detector */
    {0x1C, 6},  /* stability detector */
    {0x1E, 16}, /* personal activity classifier */
    {0x1F, 6},  /* sleep detector */
    {0x20, 6},  /* tilt detector */
    {0x21, 6},  /* pocket detector */
    {0x22, 6},  /* circle detector */
    {0x23, 6},  /* heart rate monitor */
    {0x28, 14}, /* ARVR-stabilized rotation vector */
    {0x29, 12}, /* ARVR-stabilized game rotation vector */
    {0x2A, 14}, /* gyro-integrated rotation vector */
    {0x2B, 6},  /* IZRO motion request */
    {0xEF, 2},  /* flush completed */
    {0xF1, 16}, /* command response */
    {0xF3, 16}, /* FRS read response */
    {0xF5, 4},  /* FRS write response */
    {0xF8, 16}, /* product id response */
    {0xFA, 5},  /* timestamp rebase */
    {0xFB, 5},  /* base timestamp reference */
    {0xFC, 17}, /* get feature response */
};

/* Quaternions further than this from unit length (squared norm) are not
 * trusted: Q14 rounding moves a true unit quaternion by far less. */
#define QUAT_NORM2_TOLERANCE 0.1f

size_t lbr_sh2_report_len(uint8_t id)
{
    for (size_t i = 0; i < sizeof k_report_len / sizeof k_report_len[0]; i++) {
        if (k_report_len[i].id == id) {
            return k_report_len[i].len;
        }
    }
    return 0;
}

bool lbr_shtp_parse_header(const uint8_t h[LBR_SHTP_HEADER_SIZE], lbr_shtp_header_t *out)
{
    uint16_t raw = lbr_get_u16(h);
    if (raw == 0xFFFFu) {
        return false;
    }
    *out = (lbr_shtp_header_t){
        .len          = (uint16_t)(raw & LBR_SHTP_LEN_MASK),
        .continuation = (raw & LBR_SHTP_CONTINUATION) != 0,
        .channel      = h[2],
        .seq          = h[3],
    };
    return true;
}

size_t lbr_shtp_build(uint8_t *out, size_t cap, uint8_t channel, uint8_t seq, const uint8_t *cargo,
                      size_t n)
{
    size_t total = LBR_SHTP_HEADER_SIZE + n;
    if (total > cap || total > LBR_SHTP_LEN_MASK) {
        return 0;
    }
    lbr_put_u16(out, (uint16_t)total); /* bit 15 clear: never a continuation */
    out[2] = channel;
    out[3] = seq;
    if (n > 0) {
        memcpy(out + LBR_SHTP_HEADER_SIZE, cargo, n);
    }
    return total;
}

void lbr_sh2_set_feature(uint8_t out[LBR_SH2_SET_FEATURE_SIZE], uint8_t report_id,
                         uint32_t interval_us, uint32_t batch_us)
{
    /* [SH2] 6.5.4 Figure 78. Flags 0 ([SH2] 6.5.1): absolute change
     * sensitivity, disabled; not a wake-up or always-on sensor. */
    memset(out, 0, LBR_SH2_SET_FEATURE_SIZE);
    out[0] = LBR_SH2_SET_FEATURE;
    out[1] = report_id;
    out[2] = 0;              /* feature flags */
    lbr_put_u16(out + 3, 0); /* change sensitivity */
    lbr_put_u32(out + 5, interval_us);
    lbr_put_u32(out + 9, batch_us);
    lbr_put_u32(out + 13, 0); /* sensor-specific configuration word */
}

void lbr_bno085_clear(lbr_bno085_t *s)
{
    memset(s->g, 0, sizeof s->g);
    memset(s->granted_us, 0, sizeof s->granted_us);
}

void lbr_bno085_init(lbr_bno085_t *s, lbr_bno085_rv_t rv)
{
    memset(s, 0, sizeof *s);
    s->rv = rv;
}

uint8_t lbr_bno085_rv_report(const lbr_bno085_t *s)
{
    return s->rv == LBR_BNO085_RV_GAME ? LBR_SH2_GAME_ROTATION : LBR_SH2_ROTATION_VECTOR;
}

/* The group a report id feeds, or -1. */
static int group_of(const lbr_bno085_t *s, uint8_t id)
{
    if (id == LBR_SH2_ACCELEROMETER) {
        return LBR_BNO085_ACCEL;
    }
    if (id == LBR_SH2_GYRO_CALIBRATED) {
        return LBR_BNO085_GYRO;
    }
    if (id == lbr_bno085_rv_report(s)) {
        return LBR_BNO085_QUAT;
    }
    return -1;
}

static void on_sensor_report(lbr_bno085_t *s, int gi, const uint8_t *r, int64_t age_ticks,
                             uint64_t now_us)
{
    /* [SH2] 6.5.1: status bits 1:0 accuracy, bits 7:2 the delay's upper 6
     * bits; byte 3 the delay's lower 8 bits; units 100 us. */
    int64_t delay = ((int64_t)(r[2] & 0xFCu) << 6) | r[3];
    int64_t age   = (age_ticks - delay) * 100;
    if (age < 0) {
        age = 0;
    }
    uint64_t at = now_us > (uint64_t)age ? now_us - (uint64_t)age : 1u; /* 0 means none */

    lbr_bno085_group_t *g = &s->g[gi];
    if (g->reports > 0 && r[1] != (uint8_t)(g->seq + 1u)) {
        g->seq_gaps += (uint8_t)(r[1] - g->seq - 1u);
    }
    g->seq = r[1];
    g->reports++;
    if (at < g->at_us) {
        return; /* older than what we hold */
    }
    size_t n = gi == LBR_BNO085_QUAT ? 4 : 3;
    for (size_t i = 0; i < n; i++) {
        g->raw[i] = (int16_t)lbr_get_u16(r + 4 + 2 * i);
    }
    g->status = r[2] & 0x03u;
    g->at_us  = at;
}

static void parse_input(lbr_bno085_t *s, const uint8_t *c, size_t n, uint64_t now_us)
{
    /* [SH2] 7.2: a sample happened at  HINT - base + rebase + delay, so its
     * age at the time we read the cargo is about  base - rebase - delay
     * (100 us ticks; the read follows HINT within a period). */
    int64_t base    = 0;
    bool    base_ok = true;
    for (size_t at = 0; at < n;) {
        uint8_t id  = c[at];
        size_t  len = lbr_sh2_report_len(id);
        if (len == 0) {
            s->unknown_ids++; /* the rest of the cargo cannot be framed */
            return;
        }
        if (at + len > n) {
            s->short_packets++;
            return;
        }
        const uint8_t *r = c + at;
        if (id == LBR_SH2_BASE_TIMESTAMP) {
            int32_t v = (int32_t)lbr_get_u32(r + 1);
            base_ok   = v != LBR_SH2_BASE_TS_INVALID;
            base      = v;
        } else if (id == LBR_SH2_TIMESTAMP_REBASE) {
            base -= (int32_t)lbr_get_u32(r + 1);
        } else {
            int gi = group_of(s, id);
            if (gi >= 0) {
                if (base_ok) {
                    on_sensor_report(s, gi, r, base, now_us);
                } else {
                    s->bad_timestamps++;
                }
            }
        }
        at += len;
    }
}

static void parse_control(lbr_bno085_t *s, const uint8_t *c, size_t n)
{
    for (size_t at = 0; at < n;) {
        size_t len = lbr_sh2_report_len(c[at]);
        if (len == 0) {
            s->unknown_ids++;
            return;
        }
        if (at + len > n) {
            s->short_packets++;
            return;
        }
        if (c[at] == LBR_SH2_GET_FEATURE_RESP) {
            /* [SH2] 6.5.5 Figure 79: byte 1 the sensor, bytes 5..8 the interval. */
            int gi = group_of(s, c[at + 1]);
            if (gi >= 0) {
                s->granted_us[gi] = lbr_get_u32(c + at + 5);
            }
        }
        at += len;
    }
}

void lbr_bno085_on_transfer(lbr_bno085_t *s, const uint8_t *buf, size_t n, uint64_t now_us)
{
    lbr_shtp_header_t h;
    if (n < LBR_SHTP_HEADER_SIZE || !lbr_shtp_parse_header(buf, &h)) {
        s->short_packets++;
        return;
    }
    if (h.len == 0) {
        return; /* nothing to send (the BNO086 answers an idle poll so, [DS] 1.2.2.2) */
    }
    if (h.len < LBR_SHTP_HEADER_SIZE || n < h.len || h.channel >= LBR_SHTP_CHANNELS) {
        s->short_packets++;
        return;
    }
    /* The continuation bit is not checked: after a 4-byte header read the
     * hub may mark the repeated read as the continuation of that one
     * ([DS] 1.3.1, "the length will be updated on a subsequent read"), and
     * CEVA's own receiver ([LIB] shtp.c rxAssemble) starts a new cargo on
     * one too. The driver itself never leaves a transfer half read except an
     * oversized one, which it discards (lbr_bno085_skipped). */
    bool after_hdr = s->hdr_pending && h.channel == s->hdr_channel &&
                     (h.seq == s->hdr_seq || h.seq == (uint8_t)(s->hdr_seq + 1u));
    s->hdr_pending = false;
    if (!after_hdr && s->seq_known[h.channel] && h.seq != s->next_seq[h.channel]) {
        s->seq_errors++;
    }
    s->next_seq[h.channel]  = (uint8_t)(h.seq + 1u);
    s->seq_known[h.channel] = true;
    s->packets++;

    const uint8_t *c  = buf + LBR_SHTP_HEADER_SIZE;
    size_t         cn = h.len - LBR_SHTP_HEADER_SIZE;
    switch (h.channel) {
        case LBR_SHTP_CH_COMMAND:
            /* The hub sends only its advertisement here ([DS] 5.2.1). */
            s->adverts++;
            break;
        case LBR_SHTP_CH_EXECUTABLE:
            if (cn == 1 && c[0] == LBR_SHTP_EXEC_RESET_COMPLETE) {
                /* The hub restarted: every sensor is off again ([DS] 5.2.2),
                 * and its sequence numbers start over. */
                lbr_bno085_clear(s);
                s->reset_complete = true;
                s->resets++;
                for (size_t i = 0; i < LBR_SHTP_CHANNELS; i++) {
                    s->seq_known[i] = i == LBR_SHTP_CH_EXECUTABLE;
                }
            }
            break;
        case LBR_SHTP_CH_CONTROL:
            parse_control(s, c, cn);
            break;
        case LBR_SHTP_CH_INPUT:
        case LBR_SHTP_CH_WAKE:
            parse_input(s, c, cn, now_us);
            break;
        default:
            break; /* gyro-integrated rotation vector: never enabled */
    }
}

void lbr_bno085_on_header(lbr_bno085_t *s, const uint8_t hdr[LBR_SHTP_HEADER_SIZE])
{
    lbr_shtp_header_t h;
    s->hdr_pending = false;
    if (!lbr_shtp_parse_header(hdr, &h) || h.len == 0 || h.channel >= LBR_SHTP_CHANNELS) {
        return;
    }
    if (s->seq_known[h.channel] && h.seq != s->next_seq[h.channel]) {
        s->seq_errors++;
    }
    s->next_seq[h.channel]  = (uint8_t)(h.seq + 1u);
    s->seq_known[h.channel] = true;
    s->hdr_pending          = true;
    s->hdr_channel          = h.channel;
    s->hdr_seq              = h.seq;
}

void lbr_bno085_skipped(lbr_bno085_t *s, const uint8_t hdr[LBR_SHTP_HEADER_SIZE], bool first)
{
    lbr_shtp_header_t h;
    if (!lbr_shtp_parse_header(hdr, &h) || h.channel >= LBR_SHTP_CHANNELS) {
        return;
    }
    if (first) {
        s->oversize++;
        if (h.channel == LBR_SHTP_CH_COMMAND) {
            s->adverts++; /* the advertisement can be longer than the buffer */
        }
    }
    s->next_seq[h.channel]  = (uint8_t)(h.seq + 1u);
    s->seq_known[h.channel] = true;
}

bool lbr_bno085_fresh(const lbr_bno085_t *s, size_t g, uint64_t now_us, uint64_t stale_us)
{
    uint64_t at = s->g[g].at_us;
    return at != 0 && (now_us <= at || now_us - at <= stale_us);
}

void lbr_bno085_fill(const lbr_bno085_t *s, uint64_t now_us, uint64_t stale_us, lbr_channels *ch)
{
    static const float k_scale[2] = {1.0f / (1 << LBR_SH2_ACCEL_Q), 1.0f / (1 << LBR_SH2_GYRO_Q)};
    for (size_t gi = 0; gi < 2; gi++) {
        const lbr_bno085_group_t *g  = &s->g[gi];
        bool                      ok = lbr_bno085_fresh(s, gi, now_us, stale_us);
        for (size_t i = 0; i < 3; i++) {
            if (ok) {
                lbr_ch_f32(ch, 3 * gi + i, (float)g->raw[i] * k_scale[gi]);
            } else {
                lbr_ch_missing(ch, 3 * gi + i, LBR_UNAVAIL_NO_DATA);
            }
        }
    }

    const lbr_bno085_group_t *q = &s->g[LBR_BNO085_QUAT];
    const float               k = 1.0f / (1 << LBR_SH2_QUAT_Q);
    /* SH-2 order i, j, k, real; the catalog's w, x, y, z. */
    float                v[4] = {q->raw[3] * k, q->raw[0] * k, q->raw[1] * k, q->raw[2] * k};
    float                n2   = v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3];
    lbr_unavail_reason_t why  = LBR_UNAVAIL_UNSPECIFIED;
    if (!lbr_bno085_fresh(s, LBR_BNO085_QUAT, now_us, stale_us)) {
        why = LBR_UNAVAIL_NO_DATA;
    } else if (q->status == 0 && s->rv == LBR_BNO085_RV_GAME) {
        why = LBR_UNAVAIL_NOT_CALIBRATED; /* [SH2] 6.5.1: 0 = unreliable */
    } else if (fabsf(n2 - 1.0f) > QUAT_NORM2_TOLERANCE) {
        why = LBR_UNAVAIL_OUT_OF_RANGE;
    }
    for (size_t i = 0; i < 4; i++) {
        if (why == LBR_UNAVAIL_UNSPECIFIED) {
            lbr_ch_f32(ch, 6 + i, v[i]);
        } else {
            lbr_ch_missing(ch, 6 + i, why);
        }
    }
}

bool lbr_bno085_calibrated(const lbr_bno085_t *s)
{
    for (size_t i = 0; i < LBR_BNO085_GROUPS; i++) {
        if (s->g[i].at_us != 0 && s->g[i].status == 0) {
            return false;
        }
    }
    return true;
}
