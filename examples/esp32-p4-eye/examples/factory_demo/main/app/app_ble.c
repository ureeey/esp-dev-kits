/*
 * app_ble.c - BLE central over esp-hosted (BT controller on the C6,
 * NimBLE host on the P4). Scans for and connects to BLE scales.
 *
 * Flow (all lazy, first use only):
 *   app_ble_init() -> app_hosted_ensure_link() (SDIO to C6)
 *                  -> esp_hosted_bt_host_stack_setup() (CP controller + HCI
 *                     wired to NimBLE transport)
 *                  -> nimble_port_init() + host task
 * Then standard NimBLE central APIs: GAP scan -> connect -> GATT discovery.
 *
 * Scale data: the standard Weight Scale Service (0x181D) Weight Measurement
 * characteristic (0x2A9D, notify) is parsed into grams and stored as the
 * "last weight". Unknown/proprietary services still get connected and
 * subscribed where possible; their raw notify payloads are logged for
 * protocol reverse-engineering once a real scale model is chosen (M5b).
 *
 * Memory note: internal RAM is scarce (~20KB free), so NimBLE mempools are
 * in PSRAM (CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL); this module keeps
 * only small static arrays.
 */

#include <string.h>
#include <stdio.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "esp_hosted_bt_host_stack.h"

#include "app_hosted.h"
#include "app_ble.h"

static const char *TAG = "app_ble";

/* ---------- state ---------- */

#define BLE_WSS_SVC_UUID     0x181D   /* Weight Scale Service */
#define BLE_WSS_WM_CHR_UUID  0x2A9D   /* Weight Measurement (notify) */

#define MAX_CONN             3        /* matches CONFIG_BT_NIMBLE_MAX_CONNECTIONS */

typedef struct {
    ble_addr_t     addr;
    int8_t         rssi;
    char           name[32];
    bool           valid;
} ble_dev_t;

typedef struct {
    ble_addr_t     addr;        /* peer we (re)connect to */
    uint16_t       conn_handle; /* BLE_HS_CONN_HANDLE_NONE when down */
    uint16_t       wm_handle;   /* WSS Weight Measurement value handle, 0 = n/a */
    bool           wm_enabled;  /* WSS notify subscribed */
    uint32_t       reconnect_ms;/* backoff for the retry timer, 0 = none */
} ble_conn_t;

static bool          s_initialized = false;
static bool          s_synced = false;
static bool          s_scanning = false;
static uint8_t       s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

static ble_dev_t     s_devs[APP_BLE_MAX_DEVICES];
static int           s_dev_count = 0;

static ble_conn_t    s_conns[MAX_CONN];

static volatile int  s_last_weight_g = 0;   /* parsed from 0x2A9D */
static int64_t       s_last_weight_us = 0;  /* esp_timer_get_time() */

static EventGroupHandle_t s_evt = NULL;
#define EVT_SYNC       BIT0   /* NimBLE host synced with controller */
#define EVT_SCAN_DONE  BIT1   /* scan window finished */
#define EVT_CONN_RES   BIT2   /* connect attempt concluded (success or fail) */

static TimerHandle_t s_reconnect_timer = NULL;
static int64_t s_reconnect_due[MAX_CONN];   /* esp_timer deadline, 0 = inactive */

static ble_dev_t *s_pending_dev = NULL;     /* connect attempt in flight (v5.5
                                               connect event carries no addr) */

/* NimBLE host task runs on a PSRAM stack: the internal heap's largest free
 * block can drop below 4KB once the hosted stack is up (v5.5 allocates task
 * stacks from internal RAM only), and nimble_port_freertos_init() would fail
 * silently - so we create the host task ourselves. */
static StackType_t  *s_host_stack = NULL;   /* PSRAM, allocated once */
static StaticTask_t  s_host_tcb;

/* ---------- small helpers ---------- */

static ble_conn_t *conn_by_handle(uint16_t handle)
{
    for (int i = 0; i < MAX_CONN; i++) {
        if (s_conns[i].conn_handle == handle) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static ble_conn_t *conn_by_addr(const ble_addr_t *addr)
{
    for (int i = 0; i < MAX_CONN; i++) {
        if (memcmp(s_conns[i].addr.val, addr->val, 6) == 0 &&
            s_conns[i].addr.type == addr->type) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static ble_conn_t *free_slot(void)
{
    for (int i = 0; i < MAX_CONN; i++) {
        if (s_conns[i].conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static int active_conns(void)
{
    int n = 0;
    for (int i = 0; i < MAX_CONN; i++) {
        if (s_conns[i].conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            n++;
        }
    }
    return n;
}

/* ---------- Weight Scale Service ---------- */

/* Weight Measurement: flags(1) weight(2) [timestamp(7) | user/BMIs...] */
static void parse_weight_measurement(struct os_mbuf *om)
{
    uint8_t pkt[16];
    uint16_t len = os_mbuf_len(om);
    if (len > sizeof(pkt)) {
        len = sizeof(pkt);
    }
    os_mbuf_copydata(om, 0, len, pkt);
    if (len < 3) {
        ESP_LOGW(TAG, "WSS notify too short: %u bytes", len);
        return;
    }
    uint8_t flags = pkt[0];
    uint16_t raw = (uint16_t)pkt[1] | ((uint16_t)pkt[2] << 8);
    int grams;
    if (flags & 0x01) {          /* imperial: lb, resolution 0.01 */
        grams = (int)(raw * 4.5359237f + 0.5f);
    } else {                     /* SI: kg, resolution 0.005 */
        grams = raw * 5;
    }
    s_last_weight_g = grams;
    s_last_weight_us = esp_timer_get_time();
    ESP_LOGI(TAG, "weight event: %d g (%s), flags=0x%02x",
             grams, (flags & 0x01) ? "lb" : "kg", flags);
    /* TODO(M3): emit a timestamped weight event into the unified event log */
}

/* ---------- GATT discovery: find WSS and subscribe its notify ---------- */

static int wss_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *err,
                           const struct ble_gatt_chr *chr, void *arg)
{
    if (err->status == BLE_HS_EDONE) {
        return 0;   /* discovery finished, nothing more to do here */
    }
    if (err->status != 0) {
        return 0;
    }
    if (chr->uuid.u.type != BLE_UUID_TYPE_16 || chr->uuid.u16.value != BLE_WSS_WM_CHR_UUID) {
        return 0;
    }
    ble_conn_t *c = conn_by_handle(conn_handle);
    if (c == NULL) {
        return 0;
    }
    if (!(chr->properties & BLE_GATT_CHR_PROP_NOTIFY)) {
        ESP_LOGW(TAG, "Weight Measurement on %02x:%02x... has no notify, skipping",
                 c->addr.val[5], c->addr.val[4]);
        return 0;
    }
    /* Enable notifications via the CCCD right after the value handle */
    uint8_t cccd[2] = {0x01, 0x00};
    int rc = ble_gattc_write_flat(conn_handle, chr->val_handle + 1,
                                  cccd, sizeof(cccd), NULL, NULL);
    if (rc == 0) {
        c->wm_enabled = true;
        c->wm_handle = chr->val_handle;
        ESP_LOGI(TAG, "WSS notify subscribed (handle %u)", chr->val_handle);
    } else {
        ESP_LOGE(TAG, "CCCD write failed: %d", rc);
    }
    return 0;
}

static int wss_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *err,
                           const struct ble_gatt_svc *svc, void *arg)
{
    if (err->status == BLE_HS_EDONE) {
        return 0;
    }
    if (err->status != 0) {
        return 0;
    }
    if (svc->uuid.u.type == BLE_UUID_TYPE_16 && svc->uuid.u16.value == BLE_WSS_SVC_UUID) {
        ESP_LOGI(TAG, "Weight Scale Service found, discovering characteristics");
        ble_gattc_disc_all_chrs(conn_handle, svc->start_handle, svc->end_handle,
                                wss_disc_chr_cb, NULL);
    }
    return 0;
}

static void start_wss_discovery(uint16_t conn_handle)
{
    int rc = ble_gattc_disc_all_svcs(conn_handle, wss_disc_svc_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "GATT service discovery failed: %d", rc);
    }
}

/* ---------- reconnect (auto-retry lost scales) ---------- */

static int gap_event_cb(struct ble_gap_event *event, void *arg);

static void reconnect_timer_cb(TimerHandle_t t)
{
    struct ble_gap_conn_params params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = 24,          /* 30ms */
        .itvl_max = 40,          /* 50ms */
        .latency = 0,
        .supervision_timeout = 600,
        .min_ce_len = 0,
        .max_ce_len = 0,
    };
    if (s_pending_dev != NULL) {
        return;   /* a connect attempt is already in flight */
    }
    for (int i = 0; i < MAX_CONN; i++) {
        ble_conn_t *c = &s_conns[i];
        if (c->conn_handle != BLE_HS_CONN_HANDLE_NONE || c->reconnect_ms == 0) {
            continue;
        }
        if (s_reconnect_due[i] != 0 && esp_timer_get_time() < s_reconnect_due[i]) {
            continue;
        }
        ble_addr_t peer = c->addr;
        int rc = ble_gap_connect(s_own_addr_type, &peer, 30000, &params,
                                 gap_event_cb, NULL);
        if (rc == 0) {
            ESP_LOGI(TAG, "reconnecting to %02x:%02x:%02x:%02x:%02x:%02x ...",
                     peer.val[5], peer.val[4], peer.val[3],
                     peer.val[2], peer.val[1], peer.val[0]);
            s_reconnect_due[i] = 0;   /* re-armed on failure/disconnect */
        }
    }
}

/* ---------- GAP events ---------- */

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        struct ble_gap_disc_desc *d = &event->disc;
        if (s_dev_count < APP_BLE_MAX_DEVICES) {
            ble_dev_t *dev = &s_devs[s_dev_count];
            dev->addr = d->addr;
            dev->rssi = d->rssi;
            dev->valid = true;
            /* Best-effort name from advertising data */
            struct ble_hs_adv_fields fields;
            memset(&fields, 0, sizeof(fields));
            dev->name[0] = '\0';
            if (ble_hs_adv_parse_fields(&fields, d->data, d->length_data) == 0 &&
                fields.name != NULL && fields.name_len > 0) {
                size_t n = fields.name_len < sizeof(dev->name) - 1
                           ? fields.name_len : sizeof(dev->name) - 1;
                memcpy(dev->name, fields.name, n);
                dev->name[n] = '\0';
            }
            s_dev_count++;
        }
        return 0;
    }
    case BLE_GAP_EVENT_DISC_COMPLETE:
        s_scanning = false;
        xEventGroupSetBits(s_evt, EVT_SCAN_DONE);
        return 0;

    case BLE_GAP_EVENT_CONNECT: {
        /* v5.5: the connect event carries status + conn_handle only; the
         * peer address comes from the pending connect request / conn desc */
        ble_dev_t *pending = s_pending_dev;
        s_pending_dev = NULL;
        if (event->connect.status == 0) {
            ble_conn_t *c = (pending != NULL) ? conn_by_addr(&pending->addr) : NULL;
            if (c == NULL) {
                c = free_slot();
            }
            if (c != NULL) {
                int i = (int)(c - s_conns);
                c->conn_handle = event->connect.conn_handle;
                c->reconnect_ms = 0;
                s_reconnect_due[i] = 0;
                struct ble_gap_conn_desc desc;
                if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
                    c->addr = desc.peer_ota_addr;
                } else if (pending != NULL) {
                    c->addr = pending->addr;
                }
                ESP_LOGI(TAG, "connected: %02x:%02x:%02x:%02x:%02x:%02x handle=%u",
                         c->addr.val[5], c->addr.val[4], c->addr.val[3],
                         c->addr.val[2], c->addr.val[1], c->addr.val[0],
                         c->conn_handle);
                start_wss_discovery(c->conn_handle);
            }
        } else {
            /* Failed attempt: re-arm the backoff if this was a reconnect */
            ble_conn_t *c = (pending != NULL) ? conn_by_addr(&pending->addr) : NULL;
            if (c != NULL && c->conn_handle == BLE_HS_CONN_HANDLE_NONE &&
                c->reconnect_ms != 0) {
                int i = (int)(c - s_conns);
                c->reconnect_ms = c->reconnect_ms < 60000
                                  ? c->reconnect_ms * 2 : 60000;
                s_reconnect_due[i] = esp_timer_get_time() +
                                     (int64_t)c->reconnect_ms * 1000;
                ESP_LOGW(TAG, "connect failed (status=%d), retry in %" PRIu32 "ms",
                         event->connect.status, c->reconnect_ms);
            }
        }
        xEventGroupSetBits(s_evt, EVT_CONN_RES);
        return 0;
    }

    case BLE_GAP_EVENT_DISCONNECT: {
        ble_conn_t *c = conn_by_handle(event->disconnect.conn.conn_handle);
        if (c != NULL) {
            int i = (int)(c - s_conns);
            ESP_LOGW(TAG, "disconnected (reason=%d), auto-reconnect in 5s",
                     event->disconnect.reason);
            c->conn_handle = BLE_HS_CONN_HANDLE_NONE;
            c->wm_enabled = false;
            c->wm_handle = 0;
            c->reconnect_ms = 5000;
            s_reconnect_due[i] = esp_timer_get_time() + 5000000;
        }
        return 0;
    }

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint16_t handle = event->notify_rx.attr_handle;
        ble_conn_t *c = conn_by_handle(event->notify_rx.conn_handle);
        if (c != NULL && c->wm_enabled && c->wm_handle == handle) {
            /* Standard Weight Scale Service payload */
            parse_weight_measurement(event->notify_rx.om);
        } else {
            /* Proprietary scale protocol: dump raw payload for M5b analysis */
            uint8_t raw[32];
            uint16_t len = os_mbuf_len(event->notify_rx.om);
            if (len > sizeof(raw)) {
                len = sizeof(raw);
            }
            os_mbuf_copydata(event->notify_rx.om, 0, len, raw);
            char hex[sizeof(raw) * 3 + 1];
            int off = 0;
            for (uint16_t k = 0; k < len; k++) {
                off += snprintf(hex + off, sizeof(hex) - off, "%02x ", raw[k]);
            }
            ESP_LOGI(TAG, "notify h=0x%04x len=%u: %s", handle, len, hex);
        }
        return 0;
    }

    default:
        return 0;
    }
}

/* ---------- lifecycle ---------- */

static void on_sync(void)
{
    ESP_LOGI(TAG, "NimBLE host synced with controller");
    s_synced = true;
    xEventGroupSetBits(s_evt, EVT_SYNC);
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE stack reset: reason=%d", reason);
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t app_ble_init(void)
{
    if (s_initialized) {
        return s_synced ? ESP_OK : ESP_FAIL;
    }
    s_initialized = true;

    /* SDIO link to the C6 (shared with WiFi; idempotent) */
    if (app_hosted_ensure_link() != ESP_OK) {
        ESP_LOGE(TAG, "esp-hosted SDIO link bring-up failed");
        return ESP_FAIL;
    }

    s_evt = xEventGroupCreate();

    /* CP BT controller + HCI wired to NimBLE transport.
     *
     * The factory C6 CP image advertises HCI/BLE (caps=0x0d) but does NOT
     * implement the Req_FeatureControl RPC the controller bring-up path
     * uses ("request: no response msg_id=387" forever) - so skip it and
     * bind the HCI byte-pipe directly: the CP-side BT controller is
     * already running at CP boot. */
    esp_hosted_bt_host_stack_cfg_t bt = ESP_HOSTED_BT_HOST_STACK_CONFIG_DEFAULT();
    bt.bring_up_controller = false;
    esp_err_t err = esp_hosted_bt_host_stack_setup(&bt);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_hosted_bt_host_stack_setup failed: %s",
                 esp_err_to_name(err));
        return ESP_FAIL;
    }

    int rc = nimble_port_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", rc);
        return ESP_FAIL;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    for (int i = 0; i < MAX_CONN; i++) {
        s_conns[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_reconnect_due[i] = 0;
    }

    s_reconnect_timer = xTimerCreate("ble_rconn", pdMS_TO_TICKS(1000),
                                     pdTRUE, NULL, reconnect_timer_cb);
    if (s_reconnect_timer != NULL) {
        xTimerStart(s_reconnect_timer, 0);
    }

    /* Create the NimBLE host task (PSRAM stack, same params as
     * nimble_port_freertos_init() would use: NIMBLE_HS_STACK_SIZE,
     * configMAX_PRIORITIES - 4, NIMBLE_CORE). */
    if (s_host_stack == NULL) {
        s_host_stack = heap_caps_malloc(NIMBLE_HS_STACK_SIZE,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_host_stack == NULL) {
            ESP_LOGE(TAG, "no PSRAM for nimble host stack");
            return ESP_FAIL;
        }
    }
    if (xTaskCreateStaticPinnedToCore(host_task, "nimble_host",
                                      NIMBLE_HS_STACK_SIZE / sizeof(StackType_t),
                                      NULL, configMAX_PRIORITIES - 4,
                                      s_host_stack, &s_host_tcb,
                                      NIMBLE_CORE) == NULL) {
        ESP_LOGE(TAG, "nimble host task create failed");
        return ESP_FAIL;
    }

    /* Wait (bounded) for the stack to sync so later API calls succeed */
    xEventGroupWaitBits(s_evt, EVT_SYNC, pdFALSE, pdTRUE,
                        pdMS_TO_TICKS(10000));
    if (!s_synced) {
        ESP_LOGE(TAG, "NimBLE stack did not sync in time");
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool app_ble_is_up(void)
{
    return s_initialized && s_synced;
}

/* ---------- scanning ---------- */

int app_ble_scan(uint32_t duration_ms)
{
    if (app_ble_init() != ESP_OK) {
        return -1;
    }

    s_dev_count = 0;
    s_scanning = true;
    xEventGroupClearBits(s_evt, EVT_SCAN_DONE);

    struct ble_gap_disc_params params = {
        .filter_duplicates = 1,
        .passive = 0,
        .limited = 0,
        .filter_policy = 0,
    };
    int rc = ble_gap_disc(s_own_addr_type, (int32_t)duration_ms, &params,
                          gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_disc failed: %d", rc);
        s_scanning = false;
        return -1;
    }

    /* Wait for the scan window to finish (plus a small grace period) */
    xEventGroupWaitBits(s_evt, EVT_SCAN_DONE, pdFALSE, pdFALSE,
                        pdMS_TO_TICKS(duration_ms + 1000));
    s_scanning = false;

    ESP_LOGI(TAG, "scan done: %d device(s)", s_dev_count);
    return s_dev_count;
}

int app_ble_get_dev_count(void)
{
    return s_dev_count;
}

bool app_ble_get_dev(int idx, char *name, size_t name_len,
                     uint8_t addr[6], int8_t *rssi)
{
    if (idx < 0 || idx >= s_dev_count || !s_devs[idx].valid) {
        return false;
    }
    if (name != NULL && name_len > 0) {
        if (s_devs[idx].name[0] != '\0') {
            snprintf(name, name_len, "%s", s_devs[idx].name);
        } else {
            snprintf(name, name_len, "%02x:%02x:%02x:%02x:%02x:%02x",
                     s_devs[idx].addr.val[5], s_devs[idx].addr.val[4],
                     s_devs[idx].addr.val[3], s_devs[idx].addr.val[2],
                     s_devs[idx].addr.val[1], s_devs[idx].addr.val[0]);
        }
    }
    if (addr != NULL) {
        memcpy(addr, s_devs[idx].addr.val, 6);
    }
    if (rssi != NULL) {
        *rssi = s_devs[idx].rssi;
    }
    return true;
}

/* ---------- connections ---------- */

esp_err_t app_ble_connect(int dev_idx)
{
    if (app_ble_init() != ESP_OK) {
        return ESP_FAIL;
    }
    if (dev_idx < 0 || dev_idx >= s_dev_count || !s_devs[dev_idx].valid) {
        return ESP_ERR_INVALID_ARG;
    }
    if (active_conns() >= MAX_CONN) {
        ESP_LOGW(TAG, "connection slots full (%d)", MAX_CONN);
        return ESP_ERR_NO_MEM;
    }
    ble_addr_t *peer = &s_devs[dev_idx].addr;
    if (conn_by_addr(peer) != NULL) {
        ESP_LOGW(TAG, "already connected to %02x:%02x:%02x:%02x:%02x:%02x",
                 peer->val[5], peer->val[4], peer->val[3],
                 peer->val[2], peer->val[1], peer->val[0]);
        return ESP_OK;
    }

    struct ble_gap_conn_params params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = 24,          /* 30ms */
        .itvl_max = 40,          /* 50ms */
        .latency = 0,
        .supervision_timeout = 600,
        .min_ce_len = 0,
        .max_ce_len = 0,
    };
    s_pending_dev = &s_devs[dev_idx];
    int rc = ble_gap_connect(s_own_addr_type, peer, 30000, &params,
                             gap_event_cb, NULL);
    if (rc != 0) {
        s_pending_dev = NULL;
        ESP_LOGE(TAG, "ble_gap_connect failed: %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "connecting to %02x:%02x:%02x:%02x:%02x:%02x ...",
             peer->val[5], peer->val[4], peer->val[3],
             peer->val[2], peer->val[1], peer->val[0]);
    return ESP_OK;
}

esp_err_t app_ble_disconnect(int idx)
{
    int rc = ESP_OK;
    for (int i = 0; i < MAX_CONN; i++) {
        ble_conn_t *c = &s_conns[i];
        if (c->conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            continue;
        }
        if (idx >= 0 && idx != i) {
            continue;
        }
        int r = ble_gap_terminate(c->conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (r != 0) {
            ESP_LOGW(TAG, "terminate handle %u failed: %d", c->conn_handle, r);
            rc = ESP_FAIL;
        }
    }
    return rc;
}

int app_ble_get_connected_count(void)
{
    return active_conns();
}

int app_ble_get_last_weight_grams(void)
{
    return s_last_weight_g;
}

void app_ble_status_str(char *buf, size_t len)
{
    if (!s_initialized) {
        snprintf(buf, len, "BLE off");
    } else if (!s_synced) {
        snprintf(buf, len, "BLE starting...");
    } else if (s_scanning) {
        snprintf(buf, len, "scanning...");
    } else if (s_last_weight_g > 0) {
        int64_t age_s = (esp_timer_get_time() - s_last_weight_us) / 1000000;
        snprintf(buf, len, "%d connected, last: %d g (%llds ago)",
                 active_conns(), s_last_weight_g, age_s);
    } else {
        snprintf(buf, len, "%d connected", active_conns());
    }
}
