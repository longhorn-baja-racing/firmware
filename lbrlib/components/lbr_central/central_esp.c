#include "lbr/central_app.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "gw_store.h"
#include "lbr/board.h"
#include "lbr/can_bus.h"
#include "lbr/cockpit_link.h"
#include "lbr/gw_core.h"
#include "lbr/log_service.h"
#include "lbr/nmea.h"
#include "lbr/nodes.h"
#include "lbr/timebase.h"
#include "lbr/transport_links.h"
#include "lbr/update.h"
#include "lbr/update_esp.h"
#include "lbr/version.h"
#include "lbr/wlink.h"
#include "lbr/wlink_esp.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

/*
 * ESP32-C5 platform for the Central Controller: FreeRTOS tasks, TWAI, SD log
 * service, the live links, its GPS and cockpit-status slots, the cockpit
 * datagrams, NVS config, and OTA confirmation. All decisions are in
 * gw_core.c, which the simulator runs unchanged.
 */

static const char *TAG = "central";

#define RX_TASK_PRIO      12
#define SYNC_TASK_PRIO    11
#define STREAM_TASK_PRIO  7
#define HEALTH_TASK_PRIO  6
#define LORA_TASK_PRIO    5
#define ACQ_TASK_PRIO     10
#define COCKPIT_TASK_PRIO 5
#define LOGIC_TASK_PRIO   8
#define CONFIG_TEXT_MAX   2048

static lbr_gw_core_t     s_core;
static lbr_gw_config_t   s_gw;
static char              s_config_text[CONFIG_TEXT_MAX];
static lbr_logger_t     *s_log;
static lbr_transport_t  *s_usb;
static SemaphoreHandle_t s_locks[LBR_GW_LOCK_COUNT_];

/* The Central's own slots (GPS, chassis IMU, cockpit status). */
static const lbr_central_app_t *s_app;
static lbr_sensor_t             s_sensors[LBR_NODE_MAX_SENSORS];
static lbr_acq_t                s_acq[LBR_NODE_MAX_SENSORS];
static lbr_node_config_t        s_plan_cfg;

typedef struct {
    size_t             index;
    TaskHandle_t       task;
    esp_timer_handle_t timer;
} acq_task_t;

static acq_task_t s_acq_tasks[LBR_NODE_MAX_SENSORS];

/* Firmware-update replies from the nodes, for the USB relay. */
#define UPD_STATUS_QUEUE 16
static QueueHandle_t s_upd_status;

/* Cockpit datagrams over the pit access point. */
static lbr_udp_t            *s_cockpit_udp;
static lbr_transport_t       s_cockpit;
static lbr_transport_stats_t s_cockpit_st;

/* ------------------------------------------------------------------------ */
/* HAL                                                                       */

static uint64_t hal_mono_us(void *ctx)
{
    (void)ctx;
    return lbr_time_mono_us();
}

static uint64_t hal_now_us(void *ctx)
{
    (void)ctx;
    return lbr_time_now_us();
}

static uint64_t hal_local_to_shared(void *ctx, uint64_t local_us)
{
    (void)ctx;
    return lbr_time_local_to_shared(local_us);
}

static bool hal_can_send(void *ctx, const lbr_can_frame_t *f)
{
    (void)ctx;
    return lbr_can_bus_send(f);
}

static void hal_can_stats(void *ctx, lbr_can_stats_t *out)
{
    (void)ctx;
    lbr_can_bus_get_stats(out);
}

static void hal_sync_arm(void *ctx)
{
    (void)ctx;
    lbr_can_bus_arm_sync_tx();
}

static bool hal_sd_present(void *ctx)
{
    (void)ctx;
    return lbr_log_service_sd_present();
}

static bool hal_lora_ready(void *ctx)
{
    (void)ctx;
    return lbr_link_lora_ready();
}

static void hal_lock(void *ctx, lbr_gw_lock_t which)
{
    (void)ctx;
    xSemaphoreTake(s_locks[which], portMAX_DELAY);
}

static void hal_unlock(void *ctx, lbr_gw_lock_t which)
{
    (void)ctx;
    xSemaphoreGive(s_locks[which]);
}

static void hal_log(void *ctx, lbr_log_level_t level, const char *text)
{
    (void)ctx;
    if (level == LBR_LOG_LVL_ERROR) {
        ESP_LOGE(TAG, "%s", text);
    } else if (level == LBR_LOG_LVL_WARN) {
        ESP_LOGW(TAG, "%s", text);
    } else {
        ESP_LOGI(TAG, "%s", text);
    }
}

/* Car logic state kept across restarts: NVS namespace "lbr_logic", one blob
 * per task name (at most 15 characters, the NVS key limit). */
#define KEEP_NVS_NS "lbr_logic"

static size_t hal_keep_load(void *ctx, const char *task, uint8_t *buf, size_t cap)
{
    (void)ctx;
    nvs_handle_t h;
    size_t       len = cap;
    if (nvs_open(KEEP_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return 0; /* nothing saved yet */
    }
    esp_err_t err = nvs_get_blob(h, task, buf, &len);
    nvs_close(h);
    return err == ESP_OK ? len : 0;
}

static bool hal_keep_save(void *ctx, const char *task, const uint8_t *buf, size_t len)
{
    (void)ctx;
    nvs_handle_t h;
    if (nvs_open(KEEP_NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_blob(h, task, buf, len);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err == ESP_OK;
}

static const lbr_gw_hal_t k_hal = {
    .mono_us         = hal_mono_us,
    .now_us          = hal_now_us,
    .local_to_shared = hal_local_to_shared,
    .can_send        = hal_can_send,
    .can_stats       = hal_can_stats,
    .sync_arm        = hal_sync_arm,
    .sd_present      = hal_sd_present,
    .lora_ready      = hal_lora_ready,
    .lock            = hal_lock,
    .unlock          = hal_unlock,
    .log             = hal_log,
    .keep_load       = hal_keep_load,
    .keep_save       = hal_keep_save,
};

/* ------------------------------------------------------------------------ */
/* Tasks                                                                     */

static void rx_task(void *arg)
{
    (void)arg;
    lbr_can_rx_t rx;
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        if (lbr_can_bus_receive(&rx, 500)) {
            lbr_gw_core_on_rx(&s_core, &rx.frame, rx.rx_local_us);
            lbr_upd_status_t st;
            if (s_upd_status != NULL && lbr_upd_decode_status(&rx.frame, &st)) {
                xQueueSend(s_upd_status, &st, 0); /* full: the relay times out and asks again */
            }
        }
    }
}

static void sync_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    esp_task_wdt_add(NULL);
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / LBR_TIME_SYNC_HZ));
        esp_task_wdt_reset();
        uint64_t tx_local = 0;
        uint8_t  seq      = lbr_gw_core_sync_send(&s_core);
        bool     sent     = lbr_can_bus_wait_sync_tx_done(seq, &tx_local, 50);
        lbr_gw_core_sync_done(&s_core, sent, tx_local);
    }
}

static void stream_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(s_gw.stream_batch_ms));
        lbr_gw_core_stream_flush(&s_core);
    }
}

static void lora_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(s_gw.lora_period_ms));
        lbr_gw_core_lora_tick(&s_core);
    }
}

static void acq_timer_cb(void *arg)
{
    acq_task_t *t = arg;
    xTaskNotifyGive(t->task);
}

/* As node_esp.c: wake at each grid point of the shared clock. */
static void acq_task(void *arg)
{
    acq_task_t *t = arg;
    esp_task_wdt_add(NULL);
    lbr_gw_core_slot_start(&s_core, t->index);
    for (;;) {
        uint64_t due = lbr_gw_core_slot_next_due(&s_core, t->index);
        uint64_t now = lbr_time_now_us();
        esp_timer_start_once(t->timer, due > now ? due - now : 1u);
        uint32_t woke = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
        esp_task_wdt_reset();
        if (woke > 0) {
            lbr_gw_core_slot_tick(&s_core, t->index);
        } else {
            esp_timer_stop(t->timer);
        }
    }
}

static void cockpit_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(s_gw.cockpit_period_ms));
        lbr_gw_core_cockpit_tick(&s_core);
    }
}

/* The car logic tick (lbr/logic.h): every task due on the shared clock. */
static void logic_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000u / LBR_LOGIC_TICK_HZ));
        lbr_gw_core_logic_tick(&s_core);
    }
}

/*
 * A new image (the first boot after a WiFi OTA) confirms itself only once the
 * Central does its job, else the bootloader takes the old one back:
 *   - CAN: the TWAI driver running and not bus-off (or no CAN pins set);
 *   - the SD log: a session file open (or no card fitted: the SD pins unset,
 *     or the card-detect pin wired and reporting no card).
 * Not both within LBR_UPDATE_CONFIRM_TIMEOUT_S: the session is closed and the
 * board rolls back and reboots (docs/deploying.md).
 */
static bool    s_ota_pending;
static bool    s_can_unconfigured;
static int64_t s_boot_us;

static bool sd_not_fitted(void)
{
#if CONFIG_LBR_SD_BUS_SPI
    if (CONFIG_LBR_SD_SPI_MOSI_GPIO < 0 || CONFIG_LBR_SD_SPI_MISO_GPIO < 0 ||
        CONFIG_LBR_SD_SPI_SCLK_GPIO < 0 || CONFIG_LBR_SD_SPI_CS_GPIO < 0) {
        return true;
    }
#endif
    /* Card-detect: low with a card in (the sdspi/sdmmc driver convention). */
    return CONFIG_LBR_SD_CD_GPIO >= 0 && gpio_get_level(CONFIG_LBR_SD_CD_GPIO) != 0;
}

static void ota_confirm_tick(void)
{
    if (!s_ota_pending) {
        return;
    }
    lbr_can_stats_t cs;
    lbr_can_bus_get_stats(&cs);
    char name[LBR_SD_NAME_MAX];
    lbr_log_service_file_name(name);
    bool can_ok = s_can_unconfigured || (s_core.can_up && cs.running);
    bool sd_ok  = name[0] != '\0' || sd_not_fitted();
    if (can_ok && sd_ok) {
        esp_ota_mark_app_valid_cancel_rollback();
        s_ota_pending = false;
        ESP_LOGI(TAG, "new image confirmed (CAN %s, SD log %s)",
                 s_can_unconfigured ? "not configured" : "running",
                 name[0] != '\0' ? name : "not fitted");
        return;
    }
    if (esp_timer_get_time() - s_boot_us > (int64_t)LBR_UPDATE_CONFIRM_TIMEOUT_S * 1000000) {
        ESP_LOGE(TAG, "new image not healthy after %u s (%s%s): rolling back",
                 LBR_UPDATE_CONFIRM_TIMEOUT_S, can_ok ? "" : "CAN not running ",
                 sd_ok ? "" : "no SD session");
        (void)lbr_log_service_close(1000);
        esp_ota_mark_app_invalid_rollback_and_reboot();
    }
}

static void health_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    esp_task_wdt_add(NULL);
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LBR_GW_HEALTH_PERIOD_MS));
        esp_task_wdt_reset();
        lbr_gw_core_heartbeat(&s_core, NULL);
        ota_confirm_tick();
    }
}

/* ------------------------------------------------------------------------ */
/* Link hooks                                                                */

static size_t hook_status(char *buf, size_t cap)
{
    char name[LBR_SD_NAME_MAX];
    lbr_log_service_file_name(name);
    return lbr_gw_core_status(&s_core, name, buf, cap);
}

/* Firmware-update relay: USB "UPD" lines onto the bus (lbr/update.h). */
static bool upd_send(void *ctx, const lbr_can_frame_t *f)
{
    (void)ctx;
    return lbr_gw_core_send(&s_core, f);
}

static bool upd_wait_status(void *ctx, uint32_t timeout_ms, lbr_upd_status_t *out)
{
    (void)ctx;
    return s_upd_status != NULL &&
           xQueueReceive(s_upd_status, out, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static void upd_flush_status(void *ctx)
{
    (void)ctx;
    if (s_upd_status != NULL) {
        xQueueReset(s_upd_status);
    }
}

static void upd_sleep_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms) > 0 ? pdMS_TO_TICKS(ms) : 1);
}

static uint32_t upd_now_ms(void *ctx)
{
    (void)ctx;
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static size_t hook_update(const char *line, char *reply, size_t cap)
{
    static const lbr_upd_relay_hal_t hal = {
        .send         = upd_send,
        .wait_status  = upd_wait_status,
        .flush_status = upd_flush_status,
        .sleep_ms     = upd_sleep_ms,
        .now_ms       = upd_now_ms,
    };
    return lbr_upd_relay_line(&hal, line, reply, cap);
}

static void hook_stream_connected(void)
{
    lbr_gw_core_stream_session(&s_core);
}

static size_t hook_logic(const char *line, char *reply, size_t cap)
{
    return lbr_gw_core_logic_command(&s_core, line, reply, cap);
}

static void hook_before_reboot(void)
{
    lbr_gw_core_keep_flush(&s_core);
    if (!lbr_log_service_close(3000)) {
        ESP_LOGE(TAG, "log did not close cleanly before reboot");
    }
}

static int log_vprintf(const char *fmt, va_list ap)
{
    /* Log lines go to the USB link (when up) and into the authoritative log. */
    char    line[192];
    va_list copy;
    va_copy(copy, ap);
    int n = vsnprintf(line, sizeof line, fmt, copy);
    va_end(copy);
    if (n > 0 && s_log != NULL) {
        size_t len = (size_t)n < sizeof line ? (size_t)n : sizeof line - 1;
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }
        lbr_log_append_text(s_log, line);
    }
    return s_usb != NULL ? lbr_usb_log_vprintf(fmt, ap) : vprintf(fmt, ap);
}

static void on_log_event(uint16_t code, bool fault)
{
    lbr_gw_core_event(&s_core, (lbr_event_code_t)code, 0, fault);
}

/* ------------------------------------------------------------------------ */
/* Cockpit link                                                            */

static int cockpit_send(lbr_transport_t *self, const uint8_t *pkt, size_t len)
{
    (void)self;
    /* The cockpit is the only listener on its port: broadcast on the AP. */
    if (!lbr_udp_send(s_cockpit_udp, LBR_UDP_BROADCAST, LBR_WLINK_COCKPIT_PORT, pkt, len)) {
        s_cockpit_st.packets_dropped++;
        return -1;
    }
    s_cockpit_st.packets_sent++;
    s_cockpit_st.bytes_sent += (uint32_t)len;
    return 0;
}

static void cockpit_stats(lbr_transport_t *self, lbr_transport_stats_t *out)
{
    (void)self;
    *out = s_cockpit_st;
}

static void on_cockpit_datagram(lbr_udp_t *self, const uint8_t *buf, size_t len, uint32_t ip,
                                uint16_t port, uint64_t rx_local_us, void *ctx)
{
    (void)self;
    (void)ip;
    (void)port;
    (void)ctx;
    lbr_gw_core_on_cockpit_packet(&s_core, buf, len, rx_local_us);
}

static lbr_transport_t *start_cockpit_link(bool wifi_up)
{
#if CONFIG_LBR_COCKPIT_ENABLE
    if (!s_gw.cockpit_enable || !wifi_up) {
        ESP_LOGW(TAG, "cockpit link off (needs the WiFi pit link)");
        return NULL;
    }
    s_cockpit_udp = lbr_udp_open(LBR_WLINK_STATUS_PORT, on_cockpit_datagram, NULL);
    if (s_cockpit_udp == NULL) {
        return NULL;
    }
    s_cockpit = (lbr_transport_t){.name      = "cockpit",
                                  .kind      = LBR_LINK_COCKPIT,
                                  .send      = cockpit_send,
                                  .get_stats = cockpit_stats};
    return &s_cockpit;
#else
    (void)wifi_up;
    return NULL;
#endif
}

/* ------------------------------------------------------------------------ */
/* Own slots                                                                 */

/* Bind every slot as the catalog says it is read (slot "input"). */
static void bind_slots(void)
{
    const lbr_node_plan_t *plan = s_app->plan;
    lbr_node_build(plan, LBR_UNBOUND_DRIVER, s_sensors, s_acq, &s_plan_cfg);
    lbr_node node = {.plan = plan, .cfg = &s_plan_cfg, .sensors = s_sensors};
    for (size_t i = 0; i < plan->n_slots; i++) {
        const lbr_slot_t *slot = &plan->slots[i];
        switch (slot->input) {
            case LBR_INPUT_IO:
                lbr_bind_io(&node, i, slot->io_spec);
                break;
            case LBR_INPUT_GPS:
#if CONFIG_LBR_GPS_RX_GPIO >= 0
            {
                /* Any NMEA 0183 module on a UART (CONFIG_LBR_GPS_*). */
                static const lbr_gps_uart_cfg_t gps = {
                    .uart_num = CONFIG_LBR_GPS_UART_NUM,
                    .rx_gpio  = CONFIG_LBR_GPS_RX_GPIO,
                    .tx_gpio  = CONFIG_LBR_GPS_TX_GPIO,
                    .baud     = CONFIG_LBR_GPS_BAUD,
#if CONFIG_LBR_GPS_UBLOX_CONFIG
                    .ublox_config = true,
#endif
                };
                lbr_sensor_gps_nmea(&s_sensors[i], "gps_nmea", slot->signals, slot->n_signals,
                                    &gps);
            }
#endif
            break;
            default:
                break; /* cockpit link: bound once the core exists (central_main) */
        }
    }
    if (s_app->init != NULL) {
        s_app->init(&node);
    }
    lbr_node_finish(&node);
    if (s_plan_cfg.app_error != NULL) {
        ESP_LOGE(TAG, "app setup: %s", s_plan_cfg.app_error);
    }
}

/* The cockpit-status slot reads this core's own cockpit link state. */
static void bind_cockpit_link(void)
{
    const lbr_node_plan_t *plan = s_app->plan;
    for (size_t i = 0; i < plan->n_slots; i++) {
        const lbr_slot_t *slot = &plan->slots[i];
        if (slot->input == LBR_INPUT_COCKPIT_LINK) {
            lbr_sensor_cockpit_link(&s_sensors[i], slot->name, slot->signals, slot->n_signals,
                                    &s_core.cockpit, lbr_gw_core_lock_state,
                                    lbr_gw_core_unlock_state, &s_core);
        }
    }
}

static void start_optional(void (*fn)(void *), const char *name, uint32_t stack, unsigned prio)
{
    if (xTaskCreate(fn, name, stack, NULL, prio, NULL) != pdPASS) {
        lbr_gw_core_task_failed(&s_core, name);
    }
}

static void start_slots(void)
{
    for (size_t i = 0; i < s_app->plan->n_slots; i++) {
        acq_task_t *t                 = &s_acq_tasks[i];
        t->index                      = i;
        esp_timer_create_args_t targs = {
            .callback = acq_timer_cb,
            .arg      = t,
            .name     = "central_acq",
        };
        char name[16];
        snprintf(name, sizeof name, "acq_%u", (unsigned)i);
        if (esp_timer_create(&targs, &t->timer) != ESP_OK ||
            xTaskCreate(acq_task, name, 4096, t, ACQ_TASK_PRIO, &t->task) != pdPASS) {
            ESP_LOGE(TAG, "cannot start slot %s", s_acq[i].sensor->name);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Bring-up                                                                  */

static void build_config_text(void)
{
    const esp_app_desc_t *app = esp_app_get_description();
    lbr_can_bus_config_t  can = lbr_can_bus_default_config();
    int n = snprintf(s_config_text, sizeof s_config_text,
                     "node=central\nnode_id=%u\nfw_version=%u.%u.%u\nbuild=%s\nidf=%s\n"
                     "protocol_version=%u\ncatalog_hash=%08lx\ncan_bitrate=%lu\n"
                     "time_sync_hz=%u\nlora_freq_hz=%d\nlora_sf=%d\nlora_bw_khz=%d\n"
                     "lora_cr=4/%d\nlora_tx_dbm=%d\nexpected_nodes=",
                     LBR_NODE_CENTRAL, LBR_FW_VERSION_MAJOR, LBR_FW_VERSION_MINOR,
                     LBR_FW_VERSION_PATCH, app->version, app->idf_ver, LBR_PROTOCOL_VERSION,
                     (unsigned long)lbr_catalog_hash(), (unsigned long)can.bitrate,
                     LBR_TIME_SYNC_HZ, CONFIG_LBR_LORA_FREQ_HZ, CONFIG_LBR_LORA_SF,
                     CONFIG_LBR_LORA_BW_KHZ, CONFIG_LBR_LORA_CR + 4, CONFIG_LBR_LORA_TX_DBM);
    for (size_t i = 0; i < lbr_node_count() && n > 0 && (size_t)n < sizeof s_config_text; i++) {
        n += snprintf(s_config_text + n, sizeof s_config_text - (size_t)n, "%s%s", i ? "," : "",
                      lbr_node_name(lbr_node_id_at(i)));
    }
    for (size_t i = 0; i < s_app->plan->n_slots && n > 0 && (size_t)n < sizeof s_config_text; i++) {
        const lbr_sensor_t *s = s_acq[i].sensor;
        n += snprintf(s_config_text + n, sizeof s_config_text - (size_t)n,
                      "\nsensor.%u=%s rate_hz=%u sim=%u", (unsigned)i, s->name,
                      (unsigned)s_acq[i].rate_hz, s->simulated ? 1u : 0u);
    }
    if (n > 0 && (size_t)n < sizeof s_config_text) {
        n += snprintf(s_config_text + n, sizeof s_config_text - (size_t)n, "\n");
        gw_store_get(s_config_text + n, sizeof s_config_text - (size_t)n);
    }
}

static void start_links(lbr_gw_links_t *links)
{
    static const lbr_link_hooks_t hooks = {
        .status           = hook_status,
        .config_get       = gw_store_get,
        .config_put       = gw_store_put,
        .before_reboot    = hook_before_reboot,
        .update           = hook_update,
        .logic            = hook_logic,
        .stream_connected = hook_stream_connected,
    };
    if (s_gw.usb_enable && (links->usb = lbr_link_usb_start(&hooks)) == NULL) {
        ESP_LOGE(TAG, "USB link unavailable");
    }
    if (s_gw.wifi_enable && (links->wifi = lbr_link_wifi_start(&hooks)) == NULL) {
        ESP_LOGW(TAG, "WiFi link unavailable");
    }
    if (s_gw.ble_enable && (links->ble = lbr_link_ble_start(&hooks)) == NULL) {
        ESP_LOGW(TAG, "BLE link unavailable");
    }
    if (s_gw.lora_enable && (links->lora = lbr_link_lora_start(s_gw.lora_duty_permille)) == NULL) {
        ESP_LOGW(TAG, "LoRa link unavailable (pins TBD?)");
    }
    links->cockpit = start_cockpit_link(links->wifi != NULL);
    s_usb          = links->usb;
}

void lbr_central_main(const lbr_central_app_t *app)
{
    s_app     = app;
    s_boot_us = esp_timer_get_time();
    lbr_board_print_mark();
    esp_ota_img_states_t ota_state;
    s_ota_pending =
        esp_ota_get_state_partition(esp_ota_get_running_partition(), &ota_state) == ESP_OK &&
        ota_state == ESP_OTA_IMG_PENDING_VERIFY;
    if (s_ota_pending) {
        ESP_LOGW(TAG, "first boot of a new image: confirming once CAN and the SD log run (%u s)",
                 LBR_UPDATE_CONFIRM_TIMEOUT_S);
    }

    esp_err_t nvs = nvs_flash_init();
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES || nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    for (int i = 0; i < LBR_GW_LOCK_COUNT_; i++) {
        s_locks[i] = xSemaphoreCreateMutex();
    }
    s_upd_status = xQueueCreate(UPD_STATUS_QUEUE, sizeof(lbr_upd_status_t));
    lbr_time_set_master();

    /* Validate configuration before the session starts. */
    bool config_valid = gw_store_load(&s_gw) >= 0;
    bind_slots();
    build_config_text();
    lbr_gw_boot_t boot = {
        .reset_reason = lbr_health_reset_reason(),
        .boot_count   = lbr_health_boot_count(),
        .epoch        = (uint16_t)(esp_random() | 1u), /* new timeline every boot */
        .config_valid = config_valid,
        .can_bitrate  = lbr_can_bus_default_config().bitrate,
        .config_text  = s_config_text,
        .acq          = s_acq,
        .n_acq        = app->plan->n_slots,
        .tasks        = app->logic != NULL ? app->logic->tasks : NULL,
        .n_tasks      = app->logic != NULL ? app->logic->n : 0,
    };
    lbr_gw_core_init(&s_core, &k_hal, &s_gw, &boot);
    bind_cockpit_link();

    /* Authoritative log first: everything after this point is recorded. */
    lbr_log_service_config_t lc = {
        .node_id          = LBR_NODE_CENTRAL,
        .reset_reason     = (uint8_t)boot.reset_reason,
        .boot_count       = boot.boot_count,
        .config_text      = s_config_text,
        .queue_size       = (size_t)CONFIG_LBR_LOG_QUEUE_KB * 1024u,
        .sync_interval_ms = CONFIG_LBR_LOG_SYNC_INTERVAL_MS,
        .now_us           = lbr_time_now_us,
        .on_event         = on_log_event,
    };
    if (!lbr_log_service_start(&lc)) {
        ESP_LOGE(TAG, "log service failed to start");
    }
    s_log = lbr_log_service_logger();

    lbr_gw_links_t links = {0};
    start_links(&links);
    esp_log_set_vprintf(log_vprintf);

    lbr_can_bus_config_t can = lbr_can_bus_default_config();
    can.accept_all           = true;
    lbr_can_err_t can_rc     = lbr_can_bus_start(&can);
    s_can_unconfigured       = CONFIG_LBR_CAN_TX_GPIO < 0 || CONFIG_LBR_CAN_RX_GPIO < 0;

    lbr_gw_core_start(&s_core, s_log, &links, can_rc == LBR_CAN_OK,
                      can_rc == LBR_CAN_ERR_PINS_UNSET);

    /* The tasks the Central cannot run without come first, while memory is
     * there; the board restarts if one cannot start. The rest only degrade. */
    if (s_core.can_up) {
        lbr_task_start_essential(rx_task, "gw_rx", 4096, NULL, RX_TASK_PRIO);
        lbr_task_start_essential(sync_task, "gw_sync", 4096, NULL, SYNC_TASK_PRIO);
    }
    lbr_task_start_essential(health_task, "gw_health", 4096, NULL, HEALTH_TASK_PRIO);
    start_slots();
    if (links.cockpit != NULL) {
        start_optional(cockpit_task, "gw_cockpit", 6144, COCKPIT_TASK_PRIO);
    }
    if (links.lora != NULL) {
        start_optional(lora_task, "gw_lora", 4096, LORA_TASK_PRIO);
    }
    start_optional(stream_task, "gw_stream", 4096, STREAM_TASK_PRIO);
    start_optional(logic_task, "gw_logic", 4096, LOGIC_TASK_PRIO);
    lbr_sync_probe_start(); /* bench aid; off unless CONFIG_LBR_SYNC_PROBE_GPIO is set */

    /* A new image confirms itself from the health task (ota_confirm_tick). */

    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
}
