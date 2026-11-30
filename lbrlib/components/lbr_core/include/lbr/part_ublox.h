#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * u-blox M10 GNSS receivers (the car's MAX-M10S): UBX frames, the boot-time
 * configuration the NMEA GPS driver sends, and the sequence that gets it
 * there (pure, host-tested; sensor_gps_nmea_esp.c owns the UART).
 *
 * Sources: u-blox M10 SPG 5.10 Interface Description, UBX-21035062 R03
 * (protocol 34.10), cited as [M10] with its section numbers; MAX-M10S data
 * sheet, UBX-20035208 R08, cited as [MAX] (the module runs ROM SPG 5.10).
 *
 * The M10 is configured only through the configuration interface
 * (UBX-CFG-VALSET / VALGET / VALDEL, [M10] 1.3): its UBX-CFG class lists no
 * CFG-PRT, CFG-RATE or CFG-MSG ([M10] 3.10), and the legacy table ([M10]
 * 4.10) warns that legacy messages "may not be available for certain
 * products". The MAX-M10S has no flash, so a receiver without backup power
 * (V_BCKP) boots at its default baud and 1 Hz every time.
 *
 * NMEA receivers of other makes ignore UBX frames; see lbr_ubx_setup_t for
 * how the driver falls back to them.
 */

/* [M10] 3.2 UBX frame structure, 3.4 checksum. */
#define LBR_UBX_SYNC1      0xB5u
#define LBR_UBX_SYNC2      0x62u
#define LBR_UBX_OVERHEAD   8u /* sync x2, class, id, length x2, CK_A, CK_B */
#define LBR_UBX_CLASS_ACK  0x05u
#define LBR_UBX_ACK_ACK    0x01u /* [M10] 3.9.1 */
#define LBR_UBX_ACK_NAK    0x00u /* [M10] 3.9.2 */
#define LBR_UBX_CLASS_CFG  0x06u
#define LBR_UBX_CFG_VALSET 0x8Au /* [M10] 3.10.5 */

/* UBX-CFG-VALSET layers ([M10] 3.10.5.1). */
#define LBR_UBX_LAYER_RAM   0x01u
#define LBR_UBX_LAYER_BBR   0x02u
#define LBR_UBX_LAYER_FLASH 0x04u

/* Configuration keys ([M10] 4.9; the value size is bits 30..28 of the key, 4.2). */
#define LBR_UBX_KEY_UART1_BAUDRATE    0x40520001u /* U4 ([M10] 4.9.27 CFG-UART1) */
#define LBR_UBX_KEY_UART1OUTPROT_NMEA 0x10740002u /* L ([M10] 4.9.29 CFG-UART1OUTPROT) */
#define LBR_UBX_KEY_RATE_MEAS         0x30210001u /* U2, ms ([M10] 4.9.17 CFG-RATE) */
#define LBR_UBX_KEY_RATE_NAV          0x30210002u /* U2, measurements per solution */
/* U1 output rates per navigation solution on UART1 ([M10] 4.9.11 CFG-MSGOUT). */
#define LBR_UBX_KEY_MSGOUT_GGA_UART1 0x209100BBu
#define LBR_UBX_KEY_MSGOUT_RMC_UART1 0x209100ACu
#define LBR_UBX_KEY_MSGOUT_GSA_UART1 0x209100C0u
#define LBR_UBX_KEY_MSGOUT_GSV_UART1 0x209100C5u
#define LBR_UBX_KEY_MSGOUT_GLL_UART1 0x209100CAu
#define LBR_UBX_KEY_MSGOUT_VTG_UART1 0x209100B1u
/* L, constellation and signal enables ([M10] 4.9.21 CFG-SIGNAL, Table 42). */
#define LBR_UBX_KEY_SIGNAL_GPS_ENA       0x1031001Fu
#define LBR_UBX_KEY_SIGNAL_GPS_L1CA_ENA  0x10310001u
#define LBR_UBX_KEY_SIGNAL_SBAS_ENA      0x10310020u
#define LBR_UBX_KEY_SIGNAL_SBAS_L1CA_ENA 0x10310005u
#define LBR_UBX_KEY_SIGNAL_GAL_ENA       0x10310021u
#define LBR_UBX_KEY_SIGNAL_GAL_E1_ENA    0x10310007u
#define LBR_UBX_KEY_SIGNAL_BDS_ENA       0x10310022u
#define LBR_UBX_KEY_SIGNAL_BDS_B1_ENA    0x1031000Du /* B1I */
#define LBR_UBX_KEY_SIGNAL_BDS_B1C_ENA   0x1031000Fu
#define LBR_UBX_KEY_SIGNAL_QZSS_ENA      0x10310024u
#define LBR_UBX_KEY_SIGNAL_QZSS_L1CA_ENA 0x10310012u
#define LBR_UBX_KEY_SIGNAL_GLO_ENA       0x10310025u

/* The MAX-M10S UART default: 9600 baud 8N1, NMEA and UBX in ([MAX] 5.3).
 * (The firmware's own default in [M10] "Configuration defaults" is 38400;
 * the module's setting wins, as [MAX] states for ROM SPG 5.10.) */
#define LBR_UBX_BAUD_FACTORY 9600u
#define LBR_UBX_CONFIG_MAX   80u /* bytes of either configuration frame */

/*
 * Navigation rate. The MAX-M10S reaches 10 Hz only with GPS + Galileo (GPS
 * always with SBAS and QZSS): with its default GPS + Galileo + BeiDou B1I it
 * tops out at 3 Hz ([MAX] Table 2, default CPU clock, >= 98 % fix rate). So
 * the setup first turns BeiDou (and GLONASS) off; if the receiver refuses
 * that (UBX-ACK-NAK), the rate setting asks for LBR_UBX_SLOW_MEAS_MS instead.
 */
#define LBR_UBX_FAST_MEAS_MS 100u /* 10 Hz, GPS + Galileo */
#define LBR_UBX_SLOW_MEAS_MS 500u /* 2 Hz, inside the 3 Hz of any default set */

/* 8-bit Fletcher over `n` bytes ([M10] 3.4): class, id, length, payload. */
void lbr_ubx_checksum(const uint8_t *p, size_t n, uint8_t *ck_a, uint8_t *ck_b);

/* Frame a UBX message. Returns its length, or 0 if it does not fit. */
size_t lbr_ubx_frame(uint8_t *out, size_t cap, uint8_t cls, uint8_t id, const uint8_t *payload,
                     size_t n);

/* Append one key/value pair to a VALSET payload at *len (value size from the
 * key, little-endian). False if it does not fit or the key's size is not 1,
 * 2 or 4 bytes. */
bool lbr_ubx_add_key(uint8_t *payload, size_t cap, size_t *len, uint32_t key, uint32_t value);

/*
 * The first UBX-CFG-VALSET the GPS driver sends at boot, applied to
 * `layers`: GPS L1C/A, SBAS, QZSS L1C/A, and Galileo E1 on; BeiDou (B1I and
 * B1C) and GLONASS off. Every key is set explicitly: the product defaults
 * differ from the firmware's table ([MAX] 1.3 vs [M10] Table 79). A change
 * to CFG-SIGNAL restarts the GNSS subsystem: the host waits for the ACK and
 * then LBR_UBX_SIGNAL_SETTLE_US before the next command ([M10] 4.9.21).
 * Returns its length, or 0 if it does not fit.
 */
size_t lbr_ublox_signal_config(uint8_t *out, size_t cap, uint8_t layers);

/*
 * The second UBX-CFG-VALSET frame the GPS driver sends at boot, applied to
 * `layers`: UART1 at `baud`, NMEA output on UART1 on, one measurement every
 * `meas_ms` with a solution each, GGA, RMC and GSA once per solution, GSV,
 * GLL and VTG off. Returns its length (at most LBR_UBX_CONFIG_MAX), or 0 if
 * it does not fit.
 */
size_t lbr_ublox_nmea_config(uint8_t *out, size_t cap, uint32_t baud, uint16_t meas_ms,
                             uint8_t layers);

/* Finds UBX-ACK-ACK / NAK replies to UBX-CFG-VALSET in a byte stream (the
 * NMEA parser skips the binary bytes between sentences). */
typedef struct {
    uint8_t  state;
    uint8_t  hdr[4]; /* class, id, length */
    uint8_t  body[2];
    uint8_t  ck[2];
    uint16_t got;
    uint32_t acks, naks;
} lbr_ubx_ack_t;

void lbr_ubx_ack_feed(lbr_ubx_ack_t *s, const uint8_t *data, size_t n);

/*
 * The boot sequence, one step per read() of the GPS driver:
 *
 *   send the configuration at 9600 (the MAX-M10S as shipped), then at the
 *   target baud (a receiver that kept its settings on V_BCKP); then listen
 *   at the target baud. At each baud the configuration is two frames: the
 *   signal setup, then (after its ACK and LBR_UBX_SIGNAL_SETTLE_US, or
 *   LBR_UBX_ACK_US without an answer: the receiver is not at this baud) the
 *   NMEA/rate/baud setup, again waiting up to LBR_UBX_ACK_US for its answer.
 *   Every ACK and NAK is counted per frame (a NAK is a fault: the receiver
 *   refused the setting); a NAK of the signal setup sets signals_rejected,
 *   and the driver then sends the slow-rate NMEA frame.
 *   No sentence there within LBR_UBX_LISTEN_US: listen at 9600; sentences
 *   there mean a receiver that ignores UBX (another make): stay at 9600.
 *   Nothing either way: start over (the receiver may still be booting).
 *   Running, and no sentence for LBR_UBX_LISTEN_US (the receiver lost power
 *   and came back at its default): start over.
 *
 * A baud is never changed while bytes are still going out (`tx_idle`).
 */
#define LBR_UBX_LISTEN_US        3000000u
#define LBR_UBX_ACK_US           1000000u /* [M10] 3.9: ACK/NAK "within one second" */
#define LBR_UBX_SIGNAL_SETTLE_US 500000u  /* [M10] 4.9.21: 0.5 s after the ACK */

typedef enum : uint8_t {
    LBR_UBX_SEND,     /* send frame step % 2 at bauds[step / 2] */
    LBR_UBX_ACK_WAIT, /* waiting for the answer to the frame just sent */
    LBR_UBX_SETTLE,   /* signal setup acknowledged: GNSS restarting */
    LBR_UBX_LISTEN,   /* at the target baud, waiting for a sentence */
    LBR_UBX_FALLBACK, /* at 9600, waiting for a sentence */
    LBR_UBX_RUNNING,  /* sentences arriving at `baud` */
} lbr_ubx_phase_t;

typedef enum : uint8_t {
    LBR_UBX_FRAME_NONE    = 0,
    LBR_UBX_FRAME_SIGNALS = 1, /* lbr_ublox_signal_config */
    LBR_UBX_FRAME_NMEA    = 2, /* lbr_ublox_nmea_config */
} lbr_ubx_frame_t;

typedef struct {
    uint32_t        target_baud;
    uint32_t        baud; /* what the host UART runs at now */
    lbr_ubx_phase_t phase;
    uint8_t         step;
    uint8_t         n_bauds;
    uint32_t        bauds[2];
    uint64_t        since_us;  /* start of the current wait */
    uint32_t        sentences; /* NMEA sentences counted at its start */
    uint32_t        attempts;  /* configuration rounds sent (wraps) */
    bool            ublox;     /* the receiver answered at the target baud */

    /* Answers to the frames sent, indexed by lbr_ubx_frame_t (wrap). */
    lbr_ubx_frame_t sent;      /* the frame awaiting its answer */
    uint32_t        base_acks; /* scanner counts when it was sent */
    uint32_t        base_naks;
    uint32_t        acks[3];          /* acknowledged */
    uint32_t        naks[3];          /* refused: a fault */
    uint32_t        unanswered[3];    /* no answer within LBR_UBX_ACK_US */
    bool            signals_rejected; /* the last signal setup was refused */
} lbr_ubx_setup_t;

typedef struct {
    uint32_t        set_baud; /* nonzero: switch the host UART to this first */
    lbr_ubx_frame_t send;     /* then send this frame */
} lbr_ubx_action_t;

void lbr_ubx_setup_init(lbr_ubx_setup_t *s, uint32_t target_baud, uint64_t now_us);

/* One step. `sentences` is the NMEA parser's running count of good
 * sentences; `ack` the scanner fed with every byte received; `tx_idle` that
 * the UART has sent everything queued. */
lbr_ubx_action_t lbr_ubx_setup_step(lbr_ubx_setup_t *s, uint64_t now_us, uint32_t sentences,
                                    const lbr_ubx_ack_t *ack, bool tx_idle);
