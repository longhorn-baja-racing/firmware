#pragma once

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/can.h"
#include "lbr/cockpit_link.h"
#include "lbr/gw_config.h"
#include "lbr/health.h"
#include "lbr/logging.h"
#include "lbr/logic.h"
#include "lbr/lora_policy.h"
#include "lbr/node_core.h"
#include "lbr/node_table.h"
#include "lbr/packet.h"
#include "lbr/transport.h"
#include "lbr/value_table.h"

/*
 * Central Controller (gateway / logger) logic, independent of the platform.
 *
 * Every frame on the bus (and every frame the Central sends) goes to the
 * authoritative log first, then to the USB/WiFi stream, the LoRa policy, and
 * the cockpit display's view. The Central is the time master, tracks node
 * presence and health, samples its own GPS (and the cockpit link state)
 * into ordinary data frames, and pushes display data to the cockpit over
 * WiFi. The hardware is reached only through lbr_gw_hal_t, so the same code
 * runs on the ESP32-C5 (car/nodes/central) and in the simulator (dev/sim).
 *
 * Threading: on target, CAN RX, time sync, each acquisition slot, stream
 * flush, LoRa, the cockpit link, and the heartbeat are separate tasks.
 * Shared state is guarded by hal.lock with one of the lock ids below;
 * counters are atomic.
 */

typedef enum {
    LBR_GW_LOCK_STATE = 0, /* node table, decoder, LoRa policy, cockpit link, last heartbeat */
    LBR_GW_LOCK_STREAM,    /* USB/WiFi stream batcher */
    LBR_GW_LOCK_EVENT,     /* event sequence */
    LBR_GW_LOCK_COUNT_
} lbr_gw_lock_t;

typedef struct {
    void *ctx;

    /* Clocks: the Central is the time master, so shared time is its local
     * clock (monotonic guard applied by now_us). */
    uint64_t (*mono_us)(void *ctx);
    uint64_t (*now_us)(void *ctx);
    uint64_t (*local_to_shared)(void *ctx, uint64_t local_us);

    /* CAN controller. sync_arm is called right before TIME_SYNC is queued,
     * so the platform can capture its TX-done time for the FOLLOW_UP. */
    bool (*can_send)(void *ctx, const lbr_can_frame_t *f);
    void (*can_stats)(void *ctx, lbr_can_stats_t *out);
    void (*sync_arm)(void *ctx);

    /* SD card present (authoritative log). */
    bool (*sd_present)(void *ctx);

    /* LoRa radio free and inside its duty budget. */
    bool (*lora_ready)(void *ctx);

    void (*lock)(void *ctx, lbr_gw_lock_t which);
    void (*unlock)(void *ctx, lbr_gw_lock_t which);

    void (*log)(void *ctx, lbr_log_level_t level, const char *text);

    /* Car logic state kept across restarts (lbr_save / lbr_restore), one
     * blob per task name; optional (NULL: nothing survives a restart).
     * keep_load returns the bytes read into buf (0: none saved); keep_save
     * returns false if it could not write (counted). On target: NVS. */
    size_t (*keep_load)(void *ctx, const char *task, uint8_t *buf, size_t cap);
    bool (*keep_save)(void *ctx, const char *task, const uint8_t *buf, size_t len);
} lbr_gw_hal_t;

typedef struct {
    lbr_reset_reason_t reset_reason;
    uint32_t           boot_count;
    uint16_t           epoch;        /* new random timeline id every boot (never 0) */
    bool               config_valid; /* stored Central config passed validation */
    uint32_t           can_bitrate;  /* for the measured bus load (status); 0 = unknown */
    const char        *config_text;  /* session config; must outlive the core */

    /* The Central's own acquisition slots (GPS, cockpit status), from its
     * plan; their sensors must outlive the core. May be empty. */
    const lbr_acq_t *acq;
    size_t           n_acq;

    /* The car's logic tasks (lbr/logic.h), run by lbr_gw_core_logic_tick in
     * list order; must outlive the core. May be empty. */
    const lbr_task *const *tasks;
    size_t                 n_tasks;
} lbr_gw_boot_t;

/* Live links; any may be NULL (disabled or unavailable). */
typedef struct {
    lbr_transport_t *usb;
    lbr_transport_t *wifi;
    lbr_transport_t *lora;
    lbr_transport_t *ble;
    lbr_transport_t *cockpit; /* datagrams to the cockpit display */
} lbr_gw_links_t;

#define LBR_GW_HEALTH_PERIOD_MS  1000u
#define LBR_GW_KEEP_PERIOD_MS    5000u /* car logic state to flash at most this often */
#define LBR_GW_STREAM_SESSION_MS 5000u /* SESSION record on the USB/WiFi stream */

/* CONFIG_INVALID event argument when the car logic task list is rejected
 * (lbr_logic_check); 0 means the Central's stored configuration. */
#define LBR_GW_INVALID_LOGIC    1u
#define LBR_GW_COCKPIT_STALE_US 2000000u

typedef struct {
    lbr_gw_hal_t    hal;
    lbr_gw_config_t cfg;
    lbr_gw_boot_t   boot;
    uint32_t        config_crc;
    bool            can_up;
    bool            sim;
    lbr_logger_t   *log;
    lbr_gw_links_t  links;

    /* Own acquisition (each slot touched only by its caller). */
    lbr_node_slot_state_t slot[LBR_NODE_MAX_SENSORS];

    /* LBR_GW_LOCK_STATE */
    lbr_node_table_t    nodes;
    lbr_bus_decoder_t   decoder;
    lbr_lora_policy_t   lora_policy;
    lbr_value_table_t   cockpit_values;
    lbr_cockpit_link_t  cockpit;
    lbr_health_record_t last_health;
    uint16_t            bus_load_permille; /* measured over the last heartbeat period */
    uint64_t            bus_load_since_us; /* start of that period (heartbeat caller) */
    lbr_logic_t         logic;

    /* LBR_GW_LOCK_STREAM */
    uint8_t           stream_pkt[LBR_PKT_MAX_SIZE];
    lbr_pkt_builder_t stream;
    bool              stream_open;

    /* LBR_GW_LOCK_EVENT */
    uint32_t          evt_seq;
    bool              started; /* events raised before start are held, then sent */
    lbr_early_event_t early[LBR_EARLY_EVENTS];
    size_t            n_early;
    uint32_t          early_dropped;

    /* Time-sync caller only. */
    uint8_t sync_seq;

    /* Heartbeat caller only. */
    uint32_t prev_rx, prev_logged, last_bus_off, prev_loss, prev_bus_bits;
    uint64_t keep_due_us;     /* next write of changed car logic state */
    uint64_t session_due_us;  /* next SESSION record on the live stream */
    uint64_t listen_since_us; /* shared time the bus started being watched (start) */

    atomic_uint   frames_rx;
    atomic_uint   bus_bits; /* every frame received or sent, exact on-wire bits */
    atomic_uint   frames_logged;
    atomic_uint   sync_tx_fail;
    atomic_uint   overruns;
    atomic_uint   out_of_range;
    atomic_uint   cockpit_sent;
    atomic_uint   tasks_failed; /* optional tasks that could not start: DEGRADED */
    atomic_uint   keep_errors;  /* car logic state that could not be written to flash */
    atomic_ullong last_sample_us;
} lbr_gw_core_t;

void lbr_gw_core_init(lbr_gw_core_t *c, const lbr_gw_hal_t *hal, const lbr_gw_config_t *cfg,
                      const lbr_gw_boot_t *boot);

/* After the platform started the log, the links, and CAN, and bound the
 * drivers of boot->acq: set up the slots, emit the boot events and
 * SESSION_START. `log` is the authoritative logger (may be NULL if it
 * failed). */
void lbr_gw_core_start(lbr_gw_core_t *c, lbr_logger_t *log, const lbr_gw_links_t *links,
                       bool can_up, bool can_pins_unset);

/* A frame received from the bus, with its local receive time. */
void lbr_gw_core_on_rx(lbr_gw_core_t *c, const lbr_can_frame_t *f, uint64_t rx_local_us);

/* Time sync, LBR_TIME_SYNC_HZ times per second: send TIME_SYNC and return
 * its seq; the platform then reports when it finished transmitting (local
 * clock), or that it did not (no ACK, bus-off), with sync_done. */
uint8_t lbr_gw_core_sync_send(lbr_gw_core_t *c);
void    lbr_gw_core_sync_done(lbr_gw_core_t *c, bool sent, uint64_t tx_local_us);

/* Own acquisition slot i (GPS, cockpit status): as for sensor nodes. */
void     lbr_gw_core_slot_start(lbr_gw_core_t *c, size_t i);
void     lbr_gw_core_slot_tick(lbr_gw_core_t *c, size_t i);
uint64_t lbr_gw_core_slot_next_due(lbr_gw_core_t *c, size_t i);

/* Every stream_batch_ms: push the pending USB/WiFi batch. */
void lbr_gw_core_stream_flush(lbr_gw_core_t *c);

/* Put a SESSION record on the USB/WiFi stream now (the WiFi link calls it
 * when a client connects; the core also sends one at start and every
 * LBR_GW_STREAM_SESSION_MS): the log's SESSION record without its config
 * text (a stream record holds at most 255 bytes), so a live reader can
 * check the protocol version and catalog hash. config_crc is still the
 * CRC of the full config text, as in the log; start_time_us is when the
 * Central started listening to the bus. */
void lbr_gw_core_stream_session(lbr_gw_core_t *c);

/* Every lora_period_ms: build and send one LoRa packet if the radio is ready. */
void lbr_gw_core_lora_tick(lbr_gw_core_t *c);

/* Every cockpit_period_ms: link timeout and one display datagram. */
void lbr_gw_core_cockpit_tick(lbr_gw_core_t *c);

/* A datagram from the cockpit display, with its local receive time. */
void lbr_gw_core_on_cockpit_packet(lbr_gw_core_t *c, const uint8_t *buf, size_t len,
                                   uint64_t rx_local_us);

/* The COCKPIT_STATUS driver needs the state lock; these take it. */
void lbr_gw_core_lock_state(void *core);
void lbr_gw_core_unlock_state(void *core);

/* The car logic tick (LBR_LOGIC_TICK_HZ, every 10 ms): runs the tasks that are
 * due on the shared clock. Their outputs go to the log and the live stream. */
void lbr_gw_core_logic_tick(lbr_gw_core_t *c);

/* Every LBR_GW_HEALTH_PERIOD_MS: own heartbeat, node expiry. */
void lbr_gw_core_heartbeat(lbr_gw_core_t *c, lbr_health_record_t *out);

/* Central EVENT / FAULT (sent on CAN and logged like any frame). */
void lbr_gw_core_event(lbr_gw_core_t *c, lbr_event_code_t code, uint16_t arg, bool fault);

/* COMMAND frame to every node (lbr_command_t). */
void lbr_gw_core_command(lbr_gw_core_t *c, uint8_t code, const uint8_t args[7]);

/* Queue one of the Central's own frames (the firmware-update relay) and
 * record it like any other. false, and nothing logged, if CAN is down or the
 * TX queue had no room: the caller retries. */
bool lbr_gw_core_send(lbr_gw_core_t *c, const lbr_can_frame_t *f);

/* The platform could not start one of the Central's optional tasks (live
 * stream, car logic, cockpit, LoRa; usually out of memory): said in the log
 * and the Central reports DEGRADED from the next heartbeat on. */
void lbr_gw_core_task_failed(lbr_gw_core_t *c, const char *task);

/* A car logic command from a link (the text after "LOGIC "): today
 * "RESET <task>" (zero the fuel used at a refuel: RESET fuel). Runs it
 * between logic ticks, logs it (KEEP record) so a replay does the same, and
 * writes the task's new state to flash at once. Writes a one-line reply
 * ("OK ..." or "ERR ..."); returns its length. */
size_t lbr_gw_core_logic_command(lbr_gw_core_t *c, const char *line, char *reply, size_t cap);

/* Write car logic state that changed to flash (the heartbeat does it every
 * LBR_GW_KEEP_PERIOD_MS; call it before a planned reboot). */
void lbr_gw_core_keep_flush(lbr_gw_core_t *c);

/* Status text for the links (STAT, HTTP, BLE). */
size_t lbr_gw_core_status(lbr_gw_core_t *c, const char *log_name, char *buf, size_t cap);
