#include "lbr/part_ublox.h"

#include <string.h>

#include "lbr/bytes.h"

void lbr_ubx_checksum(const uint8_t *p, size_t n, uint8_t *ck_a, uint8_t *ck_b)
{
    /* [M10] 3.4: 8-bit Fletcher, both sums kept to 8 bits. */
    uint8_t a = 0, b = 0;
    for (size_t i = 0; i < n; i++) {
        a = (uint8_t)(a + p[i]);
        b = (uint8_t)(b + a);
    }
    *ck_a = a;
    *ck_b = b;
}

size_t lbr_ubx_frame(uint8_t *out, size_t cap, uint8_t cls, uint8_t id, const uint8_t *payload,
                     size_t n)
{
    /* [M10] 3.2: sync 0xB5 0x62, class, id, U2 little-endian payload length,
     * payload, CK_A, CK_B over class..payload. */
    if (n > 0xFFFFu || n + LBR_UBX_OVERHEAD > cap) {
        return 0;
    }
    out[0] = LBR_UBX_SYNC1;
    out[1] = LBR_UBX_SYNC2;
    out[2] = cls;
    out[3] = id;
    lbr_put_u16(out + 4, (uint16_t)n);
    if (n > 0) {
        memcpy(out + 6, payload, n);
    }
    lbr_ubx_checksum(out + 2, 4 + n, &out[6 + n], &out[7 + n]);
    return n + LBR_UBX_OVERHEAD;
}

bool lbr_ubx_add_key(uint8_t *payload, size_t cap, size_t *len, uint32_t key, uint32_t value)
{
    /* [M10] 4.2: bits 30..28 give the value's storage size: 1 = one bit (in
     * a byte), 2 = one byte, 3 = two, 4 = four, 5 = eight bytes. */
    static const uint8_t k_size[8] = {0, 1, 1, 2, 4, 0, 0, 0};
    size_t               vs        = k_size[(key >> 28) & 0x7u];
    if (vs == 0 || *len + 4 + vs > cap) {
        return false;
    }
    lbr_put_u32(payload + *len, key);
    for (size_t i = 0; i < vs; i++) {
        payload[*len + 4 + i] = (uint8_t)(value >> (8 * i));
    }
    *len += 4 + vs;
    return true;
}

size_t lbr_ublox_nmea_config(uint8_t *out, size_t cap, uint32_t baud, uint16_t meas_ms,
                             uint8_t layers)
{
    static const struct {
        uint32_t key;
        uint8_t  rate;
    } k_msgs[] = {
        {LBR_UBX_KEY_MSGOUT_GGA_UART1, 1}, {LBR_UBX_KEY_MSGOUT_RMC_UART1, 1},
        {LBR_UBX_KEY_MSGOUT_GSA_UART1, 1}, {LBR_UBX_KEY_MSGOUT_GSV_UART1, 0},
        {LBR_UBX_KEY_MSGOUT_GLL_UART1, 0}, {LBR_UBX_KEY_MSGOUT_VTG_UART1, 0},
    };
    /* [M10] 3.10.5.1: version 0, layers, two reserved bytes, then the
     * key/value pairs, all applied together once the message is in. */
    uint8_t p[LBR_UBX_CONFIG_MAX];
    size_t  n = 4;
    p[0]      = 0;
    p[1]      = layers;
    p[2]      = 0;
    p[3]      = 0;
    bool ok   = lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_UART1_BAUDRATE, baud) &&
                lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_UART1OUTPROT_NMEA, 1) &&
                lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_RATE_MEAS, meas_ms) &&
                lbr_ubx_add_key(p, sizeof p, &n, LBR_UBX_KEY_RATE_NAV, 1);
    for (size_t i = 0; ok && i < sizeof k_msgs / sizeof k_msgs[0]; i++) {
        ok = lbr_ubx_add_key(p, sizeof p, &n, k_msgs[i].key, k_msgs[i].rate);
    }
    if (!ok) {
        return 0;
    }
    return lbr_ubx_frame(out, cap, LBR_UBX_CLASS_CFG, LBR_UBX_CFG_VALSET, p, n);
}

size_t lbr_ublox_signal_config(uint8_t *out, size_t cap, uint8_t layers)
{
    static const struct {
        uint32_t key;
        uint8_t  on;
    } k_signals[] = {
        {LBR_UBX_KEY_SIGNAL_GPS_ENA, 1},     {LBR_UBX_KEY_SIGNAL_GPS_L1CA_ENA, 1},
        {LBR_UBX_KEY_SIGNAL_SBAS_ENA, 1},    {LBR_UBX_KEY_SIGNAL_SBAS_L1CA_ENA, 1},
        {LBR_UBX_KEY_SIGNAL_QZSS_ENA, 1},    {LBR_UBX_KEY_SIGNAL_QZSS_L1CA_ENA, 1},
        {LBR_UBX_KEY_SIGNAL_GAL_ENA, 1},     {LBR_UBX_KEY_SIGNAL_GAL_E1_ENA, 1},
        {LBR_UBX_KEY_SIGNAL_BDS_ENA, 0},     {LBR_UBX_KEY_SIGNAL_BDS_B1_ENA, 0},
        {LBR_UBX_KEY_SIGNAL_BDS_B1C_ENA, 0}, {LBR_UBX_KEY_SIGNAL_GLO_ENA, 0},
    };
    /* In its own VALSET: a signal change restarts the GNSS subsystem
     * ([M10] 4.9.21), which must not take the port settings with it. */
    uint8_t p[LBR_UBX_CONFIG_MAX];
    size_t  n = 4;
    p[0]      = 0;
    p[1]      = layers;
    p[2]      = 0;
    p[3]      = 0;
    bool ok   = true;
    for (size_t i = 0; ok && i < sizeof k_signals / sizeof k_signals[0]; i++) {
        ok = lbr_ubx_add_key(p, sizeof p, &n, k_signals[i].key, k_signals[i].on);
    }
    if (!ok) {
        return 0;
    }
    return lbr_ubx_frame(out, cap, LBR_UBX_CLASS_CFG, LBR_UBX_CFG_VALSET, p, n);
}

/* ------------------------------------------------------------------------ */
/* ACK / NAK scanner                                                         */

enum { ACK_SYNC1, ACK_SYNC2, ACK_HDR, ACK_BODY, ACK_CK };

void lbr_ubx_ack_feed(lbr_ubx_ack_t *s, const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint8_t c = data[i];
        switch (s->state) {
            case ACK_SYNC1:
                s->state = c == LBR_UBX_SYNC1 ? ACK_SYNC2 : ACK_SYNC1;
                break;
            case ACK_SYNC2:
                s->state =
                    c == LBR_UBX_SYNC2 ? ACK_HDR : (c == LBR_UBX_SYNC1 ? ACK_SYNC2 : ACK_SYNC1);
                s->got = 0;
                break;
            case ACK_HDR:
                s->hdr[s->got++] = c;
                if (s->got == 4) {
                    /* Only the 2-byte ACK class is of interest; anything
                     * else (or a corrupt length) goes back to hunting. */
                    bool ack = s->hdr[0] == LBR_UBX_CLASS_ACK && lbr_get_u16(s->hdr + 2) == 2;
                    s->state = ack ? ACK_BODY : ACK_SYNC1;
                    s->got   = 0;
                }
                break;
            case ACK_BODY:
                s->body[s->got++] = c;
                if (s->got == 2) {
                    s->state = ACK_CK;
                    s->got   = 0;
                }
                break;
            default: { /* ACK_CK */
                s->ck[s->got++] = c;
                if (s->got < 2) {
                    break;
                }
                uint8_t buf[6], a, b;
                memcpy(buf, s->hdr, 4);
                memcpy(buf + 4, s->body, 2);
                lbr_ubx_checksum(buf, sizeof buf, &a, &b);
                if (a == s->ck[0] && b == s->ck[1] && s->body[0] == LBR_UBX_CLASS_CFG &&
                    s->body[1] == LBR_UBX_CFG_VALSET) {
                    if (s->hdr[1] == LBR_UBX_ACK_ACK) {
                        s->acks++;
                    } else if (s->hdr[1] == LBR_UBX_ACK_NAK) {
                        s->naks++;
                    }
                }
                s->state = ACK_SYNC1;
                break;
            }
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Boot sequence                                                             */

void lbr_ubx_setup_init(lbr_ubx_setup_t *s, uint32_t target_baud, uint64_t now_us)
{
    memset(s, 0, sizeof *s);
    s->target_baud = target_baud;
    s->bauds[0]    = LBR_UBX_BAUD_FACTORY;
    s->n_bauds     = 1;
    if (target_baud != LBR_UBX_BAUD_FACTORY) {
        s->bauds[s->n_bauds++] = target_baud;
    }
    s->phase    = LBR_UBX_SEND;
    s->since_us = now_us;
}

static lbr_ubx_action_t go_baud(lbr_ubx_setup_t *s, uint32_t baud)
{
    lbr_ubx_action_t a = {.set_baud = s->baud != baud ? baud : 0, .send = LBR_UBX_FRAME_NONE};
    s->baud            = baud;
    return a;
}

static void wait_for(lbr_ubx_setup_t *s, lbr_ubx_phase_t phase, uint64_t now_us, uint32_t sentences)
{
    s->phase     = phase;
    s->since_us  = now_us;
    s->sentences = sentences;
}

lbr_ubx_action_t lbr_ubx_setup_step(lbr_ubx_setup_t *s, uint64_t now_us, uint32_t sentences,
                                    const lbr_ubx_ack_t *ack, bool tx_idle)
{
    lbr_ubx_action_t none      = {0};
    bool             heard     = sentences != s->sentences;
    bool             timed_out = now_us - s->since_us >= LBR_UBX_LISTEN_US;
    uint32_t         acks      = ack != NULL ? ack->acks : 0;
    uint32_t         naks      = ack != NULL ? ack->naks : 0;
    switch (s->phase) {
        case LBR_UBX_SEND:
            if (!tx_idle) {
                return none; /* the previous frame is still going out */
            }
            if (s->step < 2u * s->n_bauds) {
                if (s->step == 0) {
                    s->attempts++;
                }
                lbr_ubx_action_t a = go_baud(s, s->bauds[s->step / 2u]);
                a.send             = s->step % 2u == 0 ? LBR_UBX_FRAME_SIGNALS : LBR_UBX_FRAME_NMEA;
                s->sent            = a.send;
                s->step++;
                s->base_acks = acks;
                s->base_naks = naks;
                wait_for(s, LBR_UBX_ACK_WAIT, now_us, sentences);
                return a;
            }
            wait_for(s, LBR_UBX_LISTEN, now_us, sentences);
            return go_baud(s, s->target_baud);
        case LBR_UBX_ACK_WAIT:
            /* Frames go out one at a time, so the next answer to a VALSET
             * is this frame's ([M10] 3.9). */
            if (naks != s->base_naks) {
                s->naks[s->sent]++;
                if (s->sent == LBR_UBX_FRAME_SIGNALS) {
                    s->signals_rejected = true;
                }
                wait_for(s, LBR_UBX_SEND, now_us, sentences);
            } else if (acks != s->base_acks) {
                s->acks[s->sent]++;
                if (s->sent == LBR_UBX_FRAME_SIGNALS) {
                    s->signals_rejected = false;
                    wait_for(s, LBR_UBX_SETTLE, now_us, sentences); /* GNSS restarting */
                    return none;
                }
                wait_for(s, LBR_UBX_SEND, now_us, sentences);
            } else if (now_us - s->since_us >= LBR_UBX_ACK_US) {
                s->unanswered[s->sent]++; /* not at this baud, or not a u-blox */
                wait_for(s, LBR_UBX_SEND, now_us, sentences);
            } else {
                return none;
            }
            return lbr_ubx_setup_step(s, now_us, sentences, ack, tx_idle);
        case LBR_UBX_SETTLE:
            if (now_us - s->since_us < LBR_UBX_SIGNAL_SETTLE_US) {
                return none;
            }
            wait_for(s, LBR_UBX_SEND, now_us, sentences);
            return lbr_ubx_setup_step(s, now_us, sentences, ack, tx_idle);
        case LBR_UBX_LISTEN:
            if (heard) {
                s->ublox = true;
                wait_for(s, LBR_UBX_RUNNING, now_us, sentences);
            } else if (timed_out) {
                if (s->target_baud == LBR_UBX_BAUD_FACTORY) {
                    break; /* nothing to fall back to: start over */
                }
                wait_for(s, LBR_UBX_FALLBACK, now_us, sentences);
                return go_baud(s, LBR_UBX_BAUD_FACTORY);
            }
            return none;
        case LBR_UBX_FALLBACK:
            if (heard) {
                s->ublox = false; /* NMEA at 9600 that ignored the UBX frame */
                wait_for(s, LBR_UBX_RUNNING, now_us, sentences);
            } else if (timed_out) {
                break;
            }
            return none;
        default: /* LBR_UBX_RUNNING */
            if (heard) {
                wait_for(s, LBR_UBX_RUNNING, now_us, sentences);
            } else if (timed_out) {
                break; /* silent: the receiver restarted at its default */
            }
            return none;
    }
    /* Start over. */
    s->step = 0;
    wait_for(s, LBR_UBX_SEND, now_us, sentences);
    return lbr_ubx_setup_step(s, now_us, sentences, ack, tx_idle);
}
