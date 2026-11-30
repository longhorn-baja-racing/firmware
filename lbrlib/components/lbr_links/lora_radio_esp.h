#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "lbr/lora_policy.h"
#include "lbr/transport_links.h"

/*
 * The radio behind the LoRa link (link_lora_esp.c), internal to lbr_links.
 * The Kconfig choice CONFIG_LBR_LORA_RADIO picks the one file that implements
 * these: lora_sx126x_esp.c (SX1262) or lora_sx127x_esp.c (SX1276 family).
 *
 * One task owns the radio (the link's TX task, or the receiver's task): none of
 * these is reentrant. Each SPI transaction is a polling transaction on the
 * radio's own device (own chip select), so the shared bus is held only while
 * bytes move, never while the radio works.
 */

/* "SX126x" / "SX127x", for log lines. */
extern const char *const lora_radio_name;

/* How often the link polls the radio while waiting (ms): short when an IRQ
 * line is wired (a GPIO read), longer when every poll is an SPI read. */
extern const uint32_t lora_radio_poll_ms;

/* Reset (if wired) and configure the radio for `m` and the Kconfig frequency,
 * power, and sync word; leave it in standby. False if no radio answers. */
bool lora_radio_init(spi_device_handle_t spi, const lbr_lora_modem_t *m);

/* Send one packet and wait for TxDone (bounded by about 2x airtime). */
bool lora_radio_transmit(const uint8_t *data, size_t len, uint32_t airtime_us);

/* Enter continuous receive. False if the radio has no receive path here. */
bool lora_radio_rx_start(void);

/* Non-blocking: report the next receive event, if any. */
lbr_lora_rx_status_t lora_radio_rx_poll(lbr_lora_rx_packet_t *out);
