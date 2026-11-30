#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lbr/health.h"
#include "lbr/node_table.h"

/*
 * Human-readable bus status: one line for the gateway, then one per node,
 * then the cockpit display (on WiFi, not on CAN).
 * Shared by the BLE status characteristic, the WiFi status page, and the
 * USB STAT command so all three show the same thing. ASCII only.
 *
 *   central RUN sync sd up 1234s log=00000012.lbrlog can tec0 boff0 bus 26.3%
 *   powertrain RUN sync up 1200s sens 3 cal 2 fw 0.2.0 SIM
 *   stress LOST 12s
 *   corner_bl MISSING (never heard)
 *   cockpit up battery 87%
 *
 * bus_load_permille: the measured bus load (LBR_STATUS_LOAD_UNKNOWN: not
 * shown): the exact bits of every frame the Central received or sent in the
 * last heartbeat period over the bus capacity. Error frames and
 * retransmissions are not in it.
 */
#define LBR_STATUS_LOAD_UNKNOWN 0xFFFFu

/* The cockpit link as the status shows it ("cockpit up", "cockpit LOST 12s",
 * "cockpit MISSING (never heard)"). */
typedef struct {
    bool     enabled; /* the Central runs the cockpit link; false: no line */
    bool     seen;    /* heard since the Central started */
    bool     up;
    uint64_t last_rx_us;
    bool     battery_valid;
    float    battery_pct;
} lbr_status_cockpit_t;

size_t lbr_status_format(const lbr_health_record_t *gw, const char *log_name,
                         uint16_t bus_load_permille, const lbr_node_table_t *nodes,
                         const lbr_status_cockpit_t *cockpit, uint64_t now_us, char *buf,
                         size_t cap);

const char *lbr_node_state_name(uint8_t state);
