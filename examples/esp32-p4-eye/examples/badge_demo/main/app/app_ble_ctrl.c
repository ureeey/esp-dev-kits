/*
 * app_ble_ctrl.c - BLE central control for the electronic badge demo.
 *
 * Flow:
 *   app_ble_ctrl_init()
 *     -> NVS: load up to 5 paired devices + "current" device
 *     -> PSRAM-stack worker: esp-hosted SDIO link -> C6 BT controller setup
 *        -> nimble_port_init() + PSRAM-stack NimBLE host task
 *     -> 1 Hz timer drives automatic reconnect of the current device
 *
 * Scan/connect arbitration:
 *   NimBLE's controller does not allow discovery while a connect procedure
 *   is in flight (BLE_HOST_ALLOW_CONNECT_WITH_SCAN is off).  Scan and
 *   connect therefore hand off through pending flags: cancel the in-flight
 *   procedure and start the queued one from its completion event.
 */

#include <string.h>
#include <strings.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_hosted.h"
#include "esp_hosted_bt_host_stack.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "nvs.h"

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "os/os_mbuf.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "app_ble_ctrl.h"

static const char *TAG = "ble_ctrl";

#define NVS_NAMESPACE       "ebadge"
#define NVS_KEY_PAIRED      "paired"
#define STORE_VERSION       1

#define AUTO_CONNECT_TIMEOUT_MS    5000
#define MANUAL_CONNECT_TIMEOUT_MS  10000
#define AUTO_RETRY_DELAY_US (5LL * 1000 * 1000)
#define WORKER_STACK_BYTES  8192

#define GATT_DISC_TIMEOUT_US     (5LL * 1000 * 1000)
#define CMD_NOTIFY_TIMEOUT_MS    5000
#define CMD_NOTIFY_SETTLE_US     (300LL * 1000)
#define GATT_MAX_SVCS            16
#define GATT_MAX_CHRS            64
#define GATT_MAX_DSCS            16
#define NOTIFY_Q_LEN             8
#define NOTIFY_DATA_MAX          8

/* Treadmill GATT protocol (from the vendor BLE debug screenshots):
 *   service 0000fe70-...   -> write char 00000001-... (WRITE NO RESPONSE)
 *                             notify char 00000002-... (NOTIFY + CCCD 0x2902)
 *   command: one byte 0x01 = pause, 0x02 = resume, 0x03 = stop/end run
 *   feedback via notify: 0x01 = success, 0x00 = failure
 */
#define TREADMILL_SVC_UUID16         0xFE70
#define TREADMILL_CMD_CHR_UUID16     0x0001
#define TREADMILL_NTF_CHR_UUID16     0x0002
#define GATT_CCCD_UUID16         0x2902

#define EVT_SYNC            BIT0

typedef struct {
    uint8_t version;
    uint8_t count;
    uint8_t current;      /* index into devs[], 0xFF = none */
    uint8_t reserved;
    ble_ctrl_dev_t devs[BLE_CTRL_MAX_PAIRED];
} paired_store_t;

typedef struct {
    ble_ctrl_dev_t dev;
    int8_t         rssi;
    bool           valid;
} scan_entry_t;

/* Commands executed by the BLE worker task (never from button/timer tasks). */
typedef enum {
    BLE_CMD_WAKE = 0,
    BLE_CMD_SCAN_START,
    BLE_CMD_SCAN_STOP,
    BLE_CMD_CONNECT_SCAN,
    BLE_CMD_DELETE_PAIRED,
    BLE_CMD_SELECT_PAIRED,
    BLE_CMD_SEND_CMD,
} ble_cmd_type_t;

typedef struct {
    uint8_t type;
    int32_t arg;
} ble_cmd_t;

static SemaphoreHandle_t s_lock = NULL;
static bool              s_inited = false;
static bool              s_synced = false;
static bool              s_stack_ready = false;
static bool              s_stack_failed = false;
static uint8_t           s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

static EventGroupHandle_t s_evt = NULL;
static QueueHandle_t      s_cmd_q = NULL;

/* PSRAM stacks */
static StackType_t      *s_worker_stack = NULL;
static StaticTask_t      s_worker_tcb;
static StackType_t      *s_host_stack = NULL;
static StaticTask_t      s_host_tcb;

/* paired-device store */
static paired_store_t    s_store;
static uint8_t           s_select_pending_idx = 0xFF; /* user wheel selection awaiting connect */

/* scan state */
static scan_entry_t      s_scan_devs[BLE_CTRL_MAX_SCAN];
static int               s_scan_count = 0;
static bool              s_scanning = false;      /* DISCOVERY active */
static bool              s_scan_page = false;     /* scan UI open */
static bool              s_scan_pending = false;  /* start scan when possible */
static bool              s_scan_done = false;

/* connection state (single active link) */
static bool              s_connected = false;
static uint16_t          s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static ble_ctrl_dev_t    s_conn_dev;

static bool              s_connecting = false;    /* connect procedure active / waiting old link down */
static bool              s_connect_manual = false;/* this attempt came from the scan page */
static bool              s_waiting_old_disc = false;
static bool              s_connect_abort = false;
static bool              s_connect_cancel_pending = false; /* ble_gap_conn_cancel() accepted, waiting for CONNECT event */
static ble_ctrl_dev_t    s_connect_target;
static bool              s_connect_link_due = false;
static bool              s_connect_link_manual = false;
static ble_ctrl_dev_t    s_connect_link_target;

/* a connect request waiting for a scan/connect cancel to complete */
static bool              s_pending_connect_valid = false;
static bool              s_pending_connect_manual = false;
static ble_ctrl_dev_t    s_pending_connect_dev;

/* next automatic reconnect deadline (esp_timer_get_time) */
static int64_t           s_auto_retry_due_us = 0;
static int64_t           s_connect_deadline_us = 0;   /* watchdog for a stuck connect procedure */

/* ---------- GATT discovery / command write state ---------- */
typedef enum {
    GATT_ST_IDLE = 0,
    GATT_ST_DISCOVERING_SVCS,
    GATT_ST_DISCOVERING_CHRS,
    GATT_ST_DISCOVERING_DSCS,
    GATT_ST_ENABLING_NOTIFY,
    GATT_ST_READY,
    GATT_ST_FAILED,
} gatt_state_t;

typedef enum {
    GATT_CHR_ROLE_NONE = 0,
    GATT_CHR_ROLE_CMD,
    GATT_CHR_ROLE_NOTIFY,
} gatt_chr_role_t;

typedef struct {
    uint16_t       start_handle;
    uint16_t       end_handle;
    ble_uuid_any_t uuid;
} gatt_svc_rec_t;

typedef struct {
    uint16_t       def_handle;
    uint16_t       val_handle;
    uint8_t        properties;
    uint8_t        svc_index;
    uint8_t        role;
    ble_uuid_any_t uuid;
} gatt_chr_rec_t;

typedef struct {
    uint16_t       handle;
    ble_uuid_any_t uuid;
    bool           cccd;
} gatt_dsc_rec_t;

typedef struct {
    uint16_t conn_handle;
    uint16_t attr_handle;
    uint16_t len;
    uint8_t  data[NOTIFY_DATA_MAX];
    bool     truncated;
} notify_evt_t;

static gatt_state_t s_gatt_state = GATT_ST_IDLE;
static bool         s_gatt_need_discover = false;
static bool         s_gatt_svc_done = false;
static bool         s_gatt_chr_done = false;
static bool         s_gatt_dsc_done = false;
static bool         s_gatt_notify_enable_done = false;
static int          s_gatt_notify_enable_status = 0;
static uint16_t     s_gatt_disc_err = 0;
static int          s_gatt_svc_index = 0;
static int          s_gatt_svc_count = 0;
static int          s_gatt_chr_count = 0;
static int          s_gatt_dsc_count = 0;
static bool         s_gatt_svc_truncated = false;
static bool         s_gatt_chr_truncated = false;
static bool         s_gatt_dsc_truncated = false;
static int64_t      s_gatt_deadline_us = 0;
static gatt_svc_rec_t s_gatt_svcs[GATT_MAX_SVCS];
static gatt_chr_rec_t s_gatt_chrs[GATT_MAX_CHRS];
static gatt_dsc_rec_t s_gatt_dscs[GATT_MAX_DSCS];

static bool           s_gatt_svc_found = false;
static bool           s_gatt_cmd_found = false;
static bool           s_gatt_notify_found = false;
static uint16_t       s_cmd_val_handle = 0;
static uint8_t        s_cmd_props = 0;
static ble_uuid_any_t s_cmd_uuid;
static uint16_t       s_notify_val_handle = 0;
static uint16_t       s_notify_def_handle = 0;
static uint16_t       s_notify_svc_end_handle = 0;
static uint8_t        s_notify_svc_index = 0;
static uint8_t        s_notify_props = 0;
static ble_uuid_any_t s_notify_uuid;
static uint16_t       s_cccd_handle = 0;

static bool           s_cmd_awaiting_notify = false;
static int            s_awaiting_cmd_id = 0;
static int64_t        s_notify_deadline_us = 0;
static int64_t        s_notify_settle_until_us = 0;
static bool           s_pending_cmd_valid = false;
static int            s_pending_cmd_id = 0;

static notify_evt_t   s_notify_q[NOTIFY_Q_LEN];
static uint8_t        s_notify_q_head = 0;
static uint8_t        s_notify_q_tail = 0;
static uint8_t        s_notify_q_count = 0;
static uint32_t       s_notify_q_dropped = 0;

/* Last command feedback: 1 = success, 0 = failure */
static bool           s_cmd_feedback_log_pending = false;
static int            s_cmd_feedback_detail = 0;
static uint32_t       s_cmd_feedback_seq = 0;
static int            s_cmd_feedback_cmd = 0;
static int            s_cmd_feedback_result = -1;
static ble_cmd_feedback_source_t s_cmd_feedback_source = BLE_CMD_FB_SOURCE_NONE;

/* ---------- small helpers ---------- */

static bool dev_addr_equal(const ble_ctrl_dev_t *a, const ble_ctrl_dev_t *b)
{
    return (a->addr_type == b->addr_type) &&
           (memcmp(a->addr, b->addr, sizeof(a->addr)) == 0);
}

static void copy_name_sanitized(char *dst, size_t dst_len,
                                const char *src, size_t src_len)
{
    if (dst_len == 0) {
        return;
    }
    size_t out = 0;
    if (src != NULL) {
        for (size_t i = 0; i < src_len && out + 1 < dst_len; i++) {
            unsigned char c = (unsigned char)src[i];
            if (c >= 0x20 && c != 0x7F) {
                dst[out++] = (char)c;
            }
        }
    }
    dst[out] = '\0';
}

void app_ble_ctrl_format_name(const ble_ctrl_dev_t *dev, char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    if (dev == NULL) {
        buf[0] = '\0';
        return;
    }
    if (dev->name[0] != '\0') {
        snprintf(buf, len, "%s", dev->name);
    } else {
        snprintf(buf, len, "%02X:%02X:%02X:%02X:%02X:%02X",
                 dev->addr[5], dev->addr[4], dev->addr[3],
                 dev->addr[2], dev->addr[1], dev->addr[0]);
    }
}

static void uuid_to_string(const ble_uuid_any_t *uuid, char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    if (uuid == NULL) {
        buf[0] = '\0';
        return;
    }
    char tmp[BLE_UUID_STR_LEN];
    ble_uuid_to_str(&uuid->u, tmp);
    snprintf(buf, len, "%s", tmp);
}

/* Match a 16-bit UUID against either NimBLE's short form or the expanded
 * Bluetooth base UUID form 0000xxxx-0000-1000-8000-00805f9b34fb. */
static bool uuid_is_16(const ble_uuid_any_t *uuid, uint16_t value)
{
    if (uuid == NULL) {
        return false;
    }
    if (uuid->u.type == BLE_UUID_TYPE_16) {
        return uuid->u16.value == value;
    }
    if (uuid->u.type == BLE_UUID_TYPE_128) {
        static const uint8_t base[12] = {
            0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00,
            0x00, 0x80, 0x00, 0x10, 0x00, 0x00,
        };
        return memcmp(uuid->u128.value, base, sizeof(base)) == 0 &&
               uuid->u128.value[12] == (uint8_t)(value & 0xFF) &&
               uuid->u128.value[13] == (uint8_t)(value >> 8) &&
               uuid->u128.value[14] == 0x00 &&
               uuid->u128.value[15] == 0x00;
    }
    return false;
}

static void gatt_reset_locked(void)
{
    /* A disconnect/switch while waiting for the notify feedback must still
     * produce a failure feedback (0) so the UI does not stay on "sending". */
    if (s_cmd_awaiting_notify && s_awaiting_cmd_id >= 1) {
        s_cmd_feedback_seq++;
        s_cmd_feedback_cmd = s_awaiting_cmd_id;
        s_cmd_feedback_result = 0;
        s_cmd_feedback_detail = BLE_HS_ENOTCONN;
        s_cmd_feedback_source = BLE_CMD_FB_SOURCE_DISCONNECT;
        s_cmd_feedback_log_pending = true;
    }

    s_gatt_state = GATT_ST_IDLE;
    s_gatt_need_discover = false;
    s_gatt_svc_done = false;
    s_gatt_chr_done = false;
    s_gatt_dsc_done = false;
    s_gatt_notify_enable_done = false;
    s_gatt_notify_enable_status = 0;
    s_gatt_disc_err = 0;
    s_gatt_svc_index = 0;
    s_gatt_deadline_us = 0;
    s_gatt_svc_found = false;
    s_gatt_cmd_found = false;
    s_gatt_notify_found = false;
    s_cmd_val_handle = 0;
    s_cmd_props = 0;
    s_notify_val_handle = 0;
    s_notify_def_handle = 0;
    s_notify_svc_end_handle = 0;
    s_notify_props = 0;
    s_cccd_handle = 0;
    s_cmd_awaiting_notify = false;
    s_awaiting_cmd_id = 0;
    s_notify_deadline_us = 0;
    s_notify_settle_until_us = 0;
    s_pending_cmd_valid = false;
    s_pending_cmd_id = 0;
    s_notify_q_head = 0;
    s_notify_q_tail = 0;
    s_notify_q_count = 0;
    s_notify_q_dropped = 0;
}

static void store_reset(void)
{
    memset(&s_store, 0, sizeof(s_store));
    s_store.version = STORE_VERSION;
    s_store.current = 0xFF;
}

static esp_err_t store_load(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            store_reset();
            return ESP_OK;
        }
        return err;
    }

    paired_store_t tmp;
    size_t sz = sizeof(tmp);
    err = nvs_get_blob(h, NVS_KEY_PAIRED, &tmp, &sz);
    nvs_close(h);

    if (err != ESP_OK) {
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            store_reset();
            return ESP_OK;
        }
        return err;
    }

    if (sz != sizeof(tmp) || tmp.version != STORE_VERSION ||
        tmp.count > BLE_CTRL_MAX_PAIRED ||
        (tmp.current != 0xFF && tmp.current >= tmp.count)) {
        ESP_LOGW(TAG, "paired store invalid (size=%u count=%u current=%u), resetting",
                 (unsigned)sz, tmp.count, tmp.current);
        store_reset();
        return ESP_ERR_INVALID_STATE;
    }

    memcpy(&s_store, &tmp, sizeof(s_store));
    for (int i = 0; i < BLE_CTRL_MAX_PAIRED; i++) {
        s_store.devs[i].name[BLE_CTRL_NAME_LEN - 1] = '\0';
    }
    return ESP_OK;
}

static esp_err_t store_save_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_PAIRED, &s_store, sizeof(s_store));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs save paired store failed: %s", esp_err_to_name(err));
    }
    return err;
}

/* Insert/update a device in the paired store.  When set_current is true the
 * device also becomes the saved current device. */
static int store_upsert_locked(const ble_ctrl_dev_t *dev, bool set_current)
{
    int idx = -1;
    for (int i = 0; i < s_store.count; i++) {
        if (dev_addr_equal(&s_store.devs[i], dev)) {
            idx = i;
            break;
        }
    }

    if (idx < 0) {
        if (s_store.count >= BLE_CTRL_MAX_PAIRED) {
            /* Store full: drop the oldest (index 0). */
            memmove(&s_store.devs[0], &s_store.devs[1],
                    sizeof(ble_ctrl_dev_t) * (BLE_CTRL_MAX_PAIRED - 1));
            memset(&s_store.devs[BLE_CTRL_MAX_PAIRED - 1], 0,
                   sizeof(ble_ctrl_dev_t));
            s_store.count = BLE_CTRL_MAX_PAIRED - 1;
            if (s_store.current == 0) {
                s_store.current = 0xFF;
            } else if (s_store.current != 0xFF) {
                s_store.current--;
            }
            ESP_LOGW(TAG, "paired store full, evicted oldest device");
        }
        idx = s_store.count++;
    }

    ble_ctrl_dev_t merged = *dev;
    if (merged.name[0] == '\0' && s_store.devs[idx].name[0] != '\0') {
        memcpy(merged.name, s_store.devs[idx].name, sizeof(merged.name));
    }
    merged.name[BLE_CTRL_NAME_LEN - 1] = '\0';
    memset(&s_store.devs[idx], 0, sizeof(ble_ctrl_dev_t));
    s_store.devs[idx] = merged;
    if (set_current) {
        s_store.current = (uint8_t)idx;
    }
    store_save_locked();
    return idx;
}

/* ---------- esp-hosted SDIO link ---------- */

static esp_err_t ensure_hosted_link(void)
{
    ESP_LOGI(TAG, "bringing up esp-hosted SDIO link...");
    if (esp_hosted_init() != 0) {
        ESP_LOGE(TAG, "esp_hosted_init failed - is the C6 running hosted CP firmware?");
        return ESP_FAIL;
    }
    if (esp_hosted_connect_to_slave() != 0) {
        ESP_LOGE(TAG, "esp_hosted_connect_to_slave failed (SDIO handshake timed out)");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "esp-hosted SDIO link up");
    return ESP_OK;
}

/* ---------- forwards ---------- */

static int  gap_event_cb(struct ble_gap_event *event, void *arg);
static void scan_try_start(void);
static void scan_cancel_done(void);
static void start_pending_connect(void);
static void ble_start_connect_link(const ble_ctrl_dev_t *dev, uint32_t timeout_ms);
static void ble_worker_wake(void);
static bool ble_worker_deferred(void);
static bool ble_gatt_deferred(void);
static void gatt_reset_locked(void);
static int  gatt_svc_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                             const struct ble_gatt_svc *service, void *arg);
static int  gatt_chr_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                             const struct ble_gatt_chr *chr, void *arg);
static int  gatt_dsc_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                             uint16_t chr_val_handle, const struct ble_gatt_dsc *dsc,
                             void *arg);
static int  gatt_cccd_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                               struct ble_gatt_attr *attr, void *arg);
static bool ble_process_one_notify(void);
static void ble_do_scan_start(void);
static void ble_do_scan_stop(void);
static void ble_do_connect_scan_dev(int idx);
static void ble_do_delete_paired(int idx);
static void ble_do_select_paired(int idx);
static void ble_do_send_cmd(int cmd_id);

/* ---------- scan result table ---------- */

/* Hide unnamed devices (otherwise rendered as their MAC address), literal
 * "N/A" names, and the long random-looking names starting with N or M
 * emitted by some phones/accessories. */
static bool scan_name_is_filtered(const char *name)
{
    if (name == NULL || name[0] == '\0') {
        return true;
    }
    if (strcasecmp(name, "N/A") == 0) {
        return true;
    }
    if (strlen(name) >= 20 && (name[0] == 'N' || name[0] == 'M')) {
        return true;
    }
    return false;
}

static void scan_add_or_update(const ble_addr_t *addr, int8_t rssi,
                               const char *name, size_t name_len)
{
    char clean[BLE_CTRL_NAME_LEN];
    copy_name_sanitized(clean, sizeof(clean), name, name_len);

    xSemaphoreTake(s_lock, portMAX_DELAY);

    int idx = -1;
    for (int i = 0; i < s_scan_count; i++) {
        if (s_scan_devs[i].valid &&
            s_scan_devs[i].dev.addr_type == addr->type &&
            memcmp(s_scan_devs[i].dev.addr, addr->val, 6) == 0) {
            idx = i;
            break;
        }
    }

    if (idx >= 0) {
        scan_entry_t *e = &s_scan_devs[idx];
        e->rssi = rssi;
        if (!scan_name_is_filtered(clean)) {
            snprintf(e->dev.name, sizeof(e->dev.name), "%s", clean);
        }
        xSemaphoreGive(s_lock);
        return;
    }

    if (scan_name_is_filtered(clean) || s_scan_count >= BLE_CTRL_MAX_SCAN) {
        xSemaphoreGive(s_lock);
        return;
    }

    scan_entry_t *e = &s_scan_devs[s_scan_count++];
    memset(e, 0, sizeof(*e));
    e->valid = true;
    e->dev.addr_type = addr->type;
    memcpy(e->dev.addr, addr->val, 6);
    e->rssi = rssi;
    snprintf(e->dev.name, sizeof(e->dev.name), "%s", clean);

    xSemaphoreGive(s_lock);
}

/* ---------- connect helpers ---------- */

static void ble_start_connect_link(const ble_ctrl_dev_t *dev, uint32_t timeout_ms)
{
    ble_addr_t peer;
    memset(&peer, 0, sizeof(peer));
    peer.type = dev->addr_type;
    memcpy(peer.val, dev->addr, sizeof(peer.val));

    struct ble_gap_conn_params params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = 24,             /* 30 ms */
        .itvl_max = 40,             /* 50 ms */
        .latency = 0,
        .supervision_timeout = 600, /* 6 s */
        .min_ce_len = 0,
        .max_ce_len = 0,
    };

    int rc = ble_gap_connect(s_own_addr_type, &peer, (int32_t)timeout_ms,
                             &params, gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_connect failed: %d (%02x:%02x:%02x:%02x:%02x:%02x)",
                 rc, dev->addr[5], dev->addr[4], dev->addr[3],
                 dev->addr[2], dev->addr[1], dev->addr[0]);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_connecting = false;
        s_waiting_old_disc = false;
        s_connect_abort = false;
        s_connect_cancel_pending = false;
        s_connect_deadline_us = 0;
        if (s_store.current < s_store.count) {
            s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
        }
        xSemaphoreGive(s_lock);
        /* The worker loop will pick up any queued connect/scan request. */
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_connect_deadline_us = esp_timer_get_time() +
                            ((int64_t)timeout_ms + 2000) * 1000;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "connecting to %02x:%02x:%02x:%02x:%02x:%02x (timeout %ums)",
             dev->addr[5], dev->addr[4], dev->addr[3],
             dev->addr[2], dev->addr[1], dev->addr[0], (unsigned)timeout_ms);
}

/*
 * Start the next queued connect request.  If a link to another device is
 * still up it is terminated first and the connect itself is started from
 * the disconnect event.
 */
static void start_pending_connect(void)
{
    ble_ctrl_dev_t dev;
    bool manual = false;
    bool proceed = false;
    uint16_t old_handle = BLE_HS_CONN_HANDLE_NONE;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_pending_connect_valid && s_stack_ready) {
        dev = s_pending_connect_dev;
        manual = s_pending_connect_manual;
        s_pending_connect_valid = false;

        if (s_connecting) {
            /* An attempt is still in flight; keep the request queued. */
            s_pending_connect_valid = true;
            ESP_LOGW(TAG, "connect already in progress, request kept queued");
        } else if (s_connected && dev_addr_equal(&dev, &s_conn_dev)) {
            ESP_LOGI(TAG, "already connected to requested device");
        } else {
            s_connecting = true;
            s_connect_manual = manual;
            s_connect_target = dev;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_scan_pending = false;
            gatt_reset_locked();
            if (s_connected) {
                s_waiting_old_disc = true;
                old_handle = s_conn_handle;
            }
            proceed = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (!proceed) {
        return;
    }

    if (old_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "terminating old link handle=%u before connecting new device",
                 old_handle);
        int rc = ble_gap_terminate(old_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gap_terminate failed: %d", rc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_waiting_old_disc = false;
            s_connecting = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            if (s_store.current < s_store.count) {
                s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
            }
            xSemaphoreGive(s_lock);
        }
        return;
    }

    ble_start_connect_link(&dev, manual ? MANUAL_CONNECT_TIMEOUT_MS
                                        : AUTO_CONNECT_TIMEOUT_MS);
}

/* ---------- scanning ---------- */

static void scan_try_start(void)
{
    bool start = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_stack_ready && s_scan_page && s_scan_pending &&
        !s_scanning && !s_connecting && !s_waiting_old_disc) {
        s_scan_pending = false;
        s_scanning = true;
        s_scan_count = 0;
        s_scan_done = false;
        start = true;
    }
    xSemaphoreGive(s_lock);

    if (!start) {
        return;
    }

    struct ble_gap_disc_params params = {
        .filter_duplicates = 0,   /* dedupe ourselves so scan-response names merge */
        .passive = 0,
        .limited = 0,
        .filter_policy = 0,
    };
    /* Continuous scan while the scan page is open; it is cancelled when
     * the user connects to a device or leaves the page. */
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &params,
                          gap_event_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_disc failed: %d", rc);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_scanning = false;
        xSemaphoreGive(s_lock);
        return;
    }
    ESP_LOGI(TAG, "scan started (continuous)");
}

/*
 * ble_gap_disc_cancel() resets the NimBLE discovery state without emitting
 * BLE_GAP_EVENT_DISC_COMPLETE (only a natural scan timeout reports that
 * event).  Finish the cancellation locally and kick the queued action.
 */
static void scan_cancel_done(void)
{
    bool pending = false;
    bool want_scan = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_scanning = false;
    pending = s_pending_connect_valid;
    want_scan = s_scan_page && s_scan_pending;
    xSemaphoreGive(s_lock);

    if (pending) {
        start_pending_connect();
    } else if (want_scan) {
        scan_try_start();
    }
}

static void ble_do_scan_start(void)
{
    bool cancel_scan = false;
    bool cancel_conn = false;
    bool wait_old = false;
    bool waiting_cancel = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_scan_page = true;
    s_scan_pending = true;
    s_scan_count = 0;
    s_scan_done = false;
    s_pending_connect_valid = false;
    s_select_pending_idx = 0xFF;

    if (s_scanning) {
        cancel_scan = true;
    } else if (s_connecting) {
        /* Entering/restarting the scan page aborts any in-flight connect
         * (including a manual pairing attempt from the previous visit). */
        s_connect_abort = true;
        if (s_connect_cancel_pending) {
            waiting_cancel = true;
        } else if (s_waiting_old_disc) {
            wait_old = true;
        } else {
            cancel_conn = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (cancel_scan) {
        int rc = ble_gap_disc_cancel();
        if (rc != 0 && rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_disc_cancel failed: %d", rc);
        }
        scan_cancel_done();
    } else if (cancel_conn) {
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
            /* Wait for the cancelled CONNECT event, then worker scans. */
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            /* NimBLE is no longer connecting: clear our state and scan now. */
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            xSemaphoreGive(s_lock);
            scan_try_start();
        }
    } else if (!wait_old && !waiting_cancel) {
        scan_try_start();
    }
    /* If waiting for an old disconnect or a cancel event, the matching GAP
     * event wakes the worker, which then starts the scan. */
}

esp_err_t app_ble_ctrl_scan_start(void)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Update UI-visible state immediately; the BLE worker does the NimBLE work. */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_scan_page = true;
    s_scan_pending = true;
    s_scan_count = 0;
    s_scan_done = false;
    s_pending_connect_valid = false;
    s_select_pending_idx = 0xFF;
    xSemaphoreGive(s_lock);

    ble_cmd_t cmd = { .type = BLE_CMD_SCAN_START, .arg = 0 };
    if (s_cmd_q != NULL) {
        (void)xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20));
    }
    return ESP_OK;
}

static void ble_do_scan_stop(void)
{
    bool was_scanning = false;
    bool cancel_conn = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_scan_page = false;
    s_scan_pending = false;
    was_scanning = s_scanning;
    if (s_connecting && s_connect_manual) {
        /* Leaving the scan page aborts an in-progress manual pairing. */
        s_connect_abort = true;
        if (!s_waiting_old_disc && !s_connect_cancel_pending) {
            cancel_conn = true;
        }
    }
    if (!s_connected && !s_connecting && s_store.current < s_store.count) {
        s_auto_retry_due_us = esp_timer_get_time() + 200000;
    }
    xSemaphoreGive(s_lock);

    if (was_scanning) {
        int rc = ble_gap_disc_cancel();
        if (rc != 0 && rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_disc_cancel failed: %d", rc);
        }
        scan_cancel_done();
    }

    if (cancel_conn) {
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
            /* rc == 0: the cancelled CONNECT event clears the connecting flag. */
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            if (!s_connected && s_store.current < s_store.count) {
                s_auto_retry_due_us = esp_timer_get_time() + 200000;
            }
            xSemaphoreGive(s_lock);
        }
    }
}

void app_ble_ctrl_scan_stop(void)
{
    if (s_lock == NULL) {
        return;
    }

    /* Update UI-visible state immediately; the BLE worker cancels the scan. */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_scan_page = false;
    s_scan_pending = false;
    if (!s_connected && !s_connecting && s_store.current < s_store.count) {
        s_auto_retry_due_us = esp_timer_get_time() + 200000;
    }
    xSemaphoreGive(s_lock);

    ble_cmd_t cmd = { .type = BLE_CMD_SCAN_STOP, .arg = 0 };
    if (s_cmd_q != NULL) {
        (void)xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20));
    }
}

bool app_ble_ctrl_is_scanning(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool active = s_scanning || (s_scan_page && s_scan_pending);
    xSemaphoreGive(s_lock);
    return active;
}

int app_ble_ctrl_scan_count(void)
{
    if (s_lock == NULL) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_scan_count;
    xSemaphoreGive(s_lock);
    return n;
}

bool app_ble_ctrl_scan_get(int idx, ble_ctrl_dev_t *out, int8_t *rssi)
{
    if (s_lock == NULL || out == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (idx >= 0 && idx < s_scan_count && s_scan_devs[idx].valid);
    if (ok) {
        *out = s_scan_devs[idx].dev;
        if (rssi != NULL) {
            *rssi = s_scan_devs[idx].rssi;
        }
    }
    xSemaphoreGive(s_lock);
    return ok;
}

static void ble_do_connect_scan_dev(int idx)
{
    ble_ctrl_dev_t dev;
    bool found = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (idx >= 0 && idx < s_scan_count && s_scan_devs[idx].valid) {
        dev = s_scan_devs[idx].dev;
        found = true;
    }
    xSemaphoreGive(s_lock);

    if (!found) {
        return;
    }

    bool cancel_scan = false;
    bool cancel_conn = false;
    bool wait_old = false;
    bool immediate = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_stack_ready) {
        xSemaphoreGive(s_lock);
        return;
    }
    if (s_connected && dev_addr_equal(&dev, &s_conn_dev)) {
        xSemaphoreGive(s_lock);
        return;
    }
    if (s_pending_connect_valid && dev_addr_equal(&dev, &s_pending_connect_dev)) {
        xSemaphoreGive(s_lock);
        return;
    }
    if (s_connecting && s_connect_manual) {
        xSemaphoreGive(s_lock);
        return;
    }

    s_pending_connect_valid = true;
    s_pending_connect_dev = dev;
    s_pending_connect_manual = true;
    s_scan_pending = false;

    if (s_scanning) {
        cancel_scan = true;
    } else if (s_waiting_old_disc) {
        s_connect_abort = true;
        wait_old = true;
    } else if (s_connecting) {
        /* Automatic reconnect attempt in flight: cancel and queue manual. */
        s_connect_abort = true;
        cancel_conn = true;
    } else {
        immediate = true;
    }
    xSemaphoreGive(s_lock);

    if (cancel_scan) {
        int rc = ble_gap_disc_cancel();
        if (rc != 0 && rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_disc_cancel failed: %d", rc);
        }
        scan_cancel_done();
        return;
    }
    if (cancel_conn) {
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            xSemaphoreGive(s_lock);
            start_pending_connect();
        }
        return;
    }
    if (wait_old) {
        return;
    }
    if (immediate) {
        start_pending_connect();
    }
    return;
}


esp_err_t app_ble_ctrl_connect_scan_dev(int idx)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    ble_ctrl_dev_t dev;
    bool found = false;
    bool ready = false;
    bool already = false;
    bool pending_same = false;
    bool manual_busy = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (idx >= 0 && idx < s_scan_count && s_scan_devs[idx].valid) {
        dev = s_scan_devs[idx].dev;
        found = true;
    }
    ready = s_stack_ready;
    if (found && ready) {
        if (s_connected && dev_addr_equal(&dev, &s_conn_dev)) {
            already = true;
        } else if (s_pending_connect_valid && dev_addr_equal(&dev, &s_pending_connect_dev)) {
            pending_same = true;
        } else if (s_connecting && s_connect_manual) {
            manual_busy = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (!found) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (already || pending_same) {
        return ESP_OK;
    }
    if (manual_busy) {
        return ESP_ERR_INVALID_STATE;
    }

    ble_cmd_t cmd = { .type = BLE_CMD_CONNECT_SCAN, .arg = idx };
    if (s_cmd_q == NULL || xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20)) != pdTRUE) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void ble_do_select_paired(int idx)
{
    ble_ctrl_dev_t dev;
    bool valid = false;
    bool already = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (idx >= 0 && idx < s_store.count &&
        idx == (int)s_store.current &&
        (s_select_pending_idx == 0xFF || s_select_pending_idx == (uint8_t)idx)) {
        dev = s_store.devs[idx];
        store_save_locked();
        already = s_connected && dev_addr_equal(&dev, &s_conn_dev) &&
                  !s_connecting && !s_pending_connect_valid &&
                  !s_connect_link_due;
        if (already && s_select_pending_idx == (uint8_t)idx) {
            s_select_pending_idx = 0xFF;
        }
        valid = true;
    }
    xSemaphoreGive(s_lock);

    if (!valid) {
        return;
    }

    char display[BLE_CTRL_NAME_LEN];
    app_ble_ctrl_format_name(&dev, display, sizeof(display));

    if (already) {
        ESP_LOGI(TAG, "already on selected paired device: %s", display);
        return;
    }

    bool cancel_scan = false;
    bool cancel_conn = false;
    bool wait_old = false;
    bool immediate = false;
    bool same_attempt = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_stack_ready) {
        xSemaphoreGive(s_lock);
        return;
    }
    if (s_connecting && !s_waiting_old_disc && !s_connect_link_due &&
        !s_connect_cancel_pending && !s_connect_abort &&
        dev_addr_equal(&dev, &s_connect_target)) {
        same_attempt = true;
    } else {
        s_pending_connect_valid = true;
        s_pending_connect_dev = dev;
        s_pending_connect_manual = true;
        s_scan_pending = false;

        if (s_scanning) {
            cancel_scan = true;
        } else if (s_connect_link_due) {
            /* Old link already down; drop the queued link and start this one. */
            s_connect_link_due = false;
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            immediate = true;
        } else if (s_waiting_old_disc) {
            s_connect_abort = true;
            wait_old = true;
        } else if (s_connect_cancel_pending) {
            s_connect_abort = true;
            /* Wait for the cancelled CONNECT event / watchdog. */
        } else if (s_connecting) {
            s_connect_abort = true;
            cancel_conn = true;
        } else {
            immediate = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (same_attempt) {
        return;
    }

    ESP_LOGI(TAG, "switching to paired device %d: %s", idx + 1, display);

    if (cancel_scan) {
        int rc = ble_gap_disc_cancel();
        if (rc != 0 && rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_disc_cancel failed: %d", rc);
        }
        scan_cancel_done();
        return;
    }
    if (cancel_conn) {
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            xSemaphoreGive(s_lock);
            start_pending_connect();
        }
        return;
    }
    if (wait_old) {
        return;
    }
    if (immediate) {
        start_pending_connect();
    }
}

/* ---------- GATT discovery / command write ---------- */

static const char *gatt_state_name(gatt_state_t st)
{
    switch (st) {
    case GATT_ST_IDLE:              return "idle";
    case GATT_ST_DISCOVERING_SVCS:  return "discovering-services";
    case GATT_ST_DISCOVERING_CHRS:  return "discovering-characteristics";
    case GATT_ST_DISCOVERING_DSCS:  return "discovering-descriptors";
    case GATT_ST_ENABLING_NOTIFY:   return "enabling-notify";
    case GATT_ST_READY:             return "ready";
    case GATT_ST_FAILED:            return "failed";
    default:                        return "?";
    }
}

static int gatt_svc_disc_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            const struct ble_gatt_svc *service, void *arg)
{
    (void)arg;
    bool wake = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (conn_handle == s_conn_handle &&
        s_gatt_state == GATT_ST_DISCOVERING_SVCS) {
        if (error->status == 0 && service != NULL) {
            if (s_gatt_svc_count < GATT_MAX_SVCS) {
                gatt_svc_rec_t *rec = &s_gatt_svcs[s_gatt_svc_count++];
                rec->start_handle = service->start_handle;
                rec->end_handle = service->end_handle;
                rec->uuid = service->uuid;
            } else {
                s_gatt_svc_truncated = true;
            }
        } else {
            s_gatt_disc_err = error->status;
            s_gatt_svc_done = true;
            wake = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (wake) {
        ble_worker_wake();
    }
    return 0;
}

static int gatt_chr_disc_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    bool wake = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (conn_handle == s_conn_handle &&
        s_gatt_state == GATT_ST_DISCOVERING_CHRS) {
        if (error->status == 0 && chr != NULL) {
            bool in_treadmill_svc =
                (s_gatt_svc_index >= 0 && s_gatt_svc_index < s_gatt_svc_count &&
                 uuid_is_16(&s_gatt_svcs[s_gatt_svc_index].uuid,
                            TREADMILL_SVC_UUID16));
            uint8_t role = GATT_CHR_ROLE_NONE;
            if (in_treadmill_svc && uuid_is_16(&chr->uuid, TREADMILL_CMD_CHR_UUID16)) {
                role = GATT_CHR_ROLE_CMD;
                if (!s_gatt_cmd_found) {
                    s_gatt_cmd_found = true;
                    s_cmd_val_handle = chr->val_handle;
                    s_cmd_props = chr->properties;
                    s_cmd_uuid = chr->uuid;
                }
            } else if (in_treadmill_svc &&
                       uuid_is_16(&chr->uuid, TREADMILL_NTF_CHR_UUID16)) {
                role = GATT_CHR_ROLE_NOTIFY;
                if (!s_gatt_notify_found) {
                    s_gatt_notify_found = true;
                    s_notify_val_handle = chr->val_handle;
                    s_notify_def_handle = chr->def_handle;
                    s_notify_svc_index = (uint8_t)s_gatt_svc_index;
                    s_notify_svc_end_handle =
                        s_gatt_svcs[s_gatt_svc_index].end_handle;
                    s_notify_props = chr->properties;
                    s_notify_uuid = chr->uuid;
                }
            }
            if (s_gatt_chr_count < GATT_MAX_CHRS) {
                gatt_chr_rec_t *rec = &s_gatt_chrs[s_gatt_chr_count++];
                rec->def_handle = chr->def_handle;
                rec->val_handle = chr->val_handle;
                rec->properties = chr->properties;
                rec->svc_index = (uint8_t)s_gatt_svc_index;
                rec->role = role;
                rec->uuid = chr->uuid;
            } else {
                s_gatt_chr_truncated = true;
            }
        } else {
            s_gatt_disc_err = error->status;
            s_gatt_chr_done = true;
            wake = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (wake) {
        ble_worker_wake();
    }
    return 0;
}

static int gatt_dsc_disc_cb(uint16_t conn_handle,
                            const struct ble_gatt_error *error,
                            uint16_t chr_val_handle,
                            const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)chr_val_handle;
    (void)arg;
    bool wake = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (conn_handle == s_conn_handle &&
        s_gatt_state == GATT_ST_DISCOVERING_DSCS) {
        if (error->status == 0 && dsc != NULL) {
            bool is_cccd = uuid_is_16(&dsc->uuid, GATT_CCCD_UUID16);
            if (is_cccd && s_cccd_handle == 0) {
                s_cccd_handle = dsc->handle;
            }
            if (s_gatt_dsc_count < GATT_MAX_DSCS) {
                gatt_dsc_rec_t *rec = &s_gatt_dscs[s_gatt_dsc_count++];
                rec->handle = dsc->handle;
                rec->uuid = dsc->uuid;
                rec->cccd = is_cccd;
            } else {
                s_gatt_dsc_truncated = true;
            }
        } else {
            s_gatt_disc_err = error->status;
            s_gatt_dsc_done = true;
            wake = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (wake) {
        ble_worker_wake();
    }
    return 0;
}

static int gatt_cccd_write_cb(uint16_t conn_handle,
                              const struct ble_gatt_error *error,
                              struct ble_gatt_attr *attr, void *arg)
{
    (void)attr;
    (void)arg;
    bool wake = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (conn_handle == s_conn_handle &&
        s_gatt_state == GATT_ST_ENABLING_NOTIFY) {
        s_gatt_notify_enable_status = (error != NULL) ? error->status : -1;
        s_gatt_notify_enable_done = true;
        wake = true;
    }
    xSemaphoreGive(s_lock);

    if (wake) {
        ble_worker_wake();
    }
    return 0;
}

/*
 * Dequeue and handle one raw notification. Called from the BLE worker only.
 * Returns true if an event was processed (so the worker loops immediately).
 */
static bool ble_process_one_notify(void)
{
    notify_evt_t evt;
    bool have = false;
    bool target = false;
    bool ignored_no_pending = false;
    bool ignored_invalid = false;
    int64_t now = esp_timer_get_time();

    memset(&evt, 0, sizeof(evt));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_notify_q_count > 0) {
        evt = s_notify_q[s_notify_q_head];
        s_notify_q_head = (uint8_t)((s_notify_q_head + 1) % NOTIFY_Q_LEN);
        s_notify_q_count--;
        have = true;

        target = (evt.conn_handle == s_conn_handle &&
                  s_notify_val_handle != 0 &&
                  evt.attr_handle == s_notify_val_handle);
        if (target) {
            if (!s_cmd_awaiting_notify) {
                ignored_no_pending = true;
            } else if (evt.len == 0 ||
                       (evt.data[0] != 0x00 && evt.data[0] != 0x01)) {
                ignored_invalid = true;
            } else {
                int cmd = s_awaiting_cmd_id;
                int result = (evt.data[0] == 0x01) ? 1 : 0;
                s_cmd_awaiting_notify = false;
                s_awaiting_cmd_id = 0;
                s_notify_deadline_us = 0;
                s_notify_settle_until_us = now + CMD_NOTIFY_SETTLE_US;
                s_cmd_feedback_seq++;
                s_cmd_feedback_cmd = cmd;
                s_cmd_feedback_result = result;
                s_cmd_feedback_source = BLE_CMD_FB_SOURCE_NOTIFY;
                s_cmd_feedback_detail = evt.data[0];
                s_cmd_feedback_log_pending = true;
            }
        }
    }
    xSemaphoreGive(s_lock);

    if (!have) {
        return false;
    }

    char hex[NOTIFY_DATA_MAX * 3 + 4];
    size_t pos = 0;
    hex[0] = '\0';
    uint16_t shown = evt.len;
    if (shown > NOTIFY_DATA_MAX) {
        shown = NOTIFY_DATA_MAX;
    }
    for (uint16_t i = 0; i < shown; i++) {
        int n = snprintf(hex + pos, sizeof(hex) - pos, "%s%02x",
                         i ? " " : "", evt.data[i]);
        if (n <= 0 || (size_t)n >= sizeof(hex) - pos) {
            break;
        }
        pos += (size_t)n;
    }
    if (evt.len == 0) {
        snprintf(hex, sizeof(hex), "(empty)");
    }
    ESP_LOGI(TAG, "notify rx: handle=%u len=%u data=%s%s",
             evt.attr_handle, (unsigned)evt.len, hex,
             evt.truncated ? "..." : "");

    if (!target) {
        ESP_LOGI(TAG, "notify ignored: unexpected handle (conn=0x%04x)",
                 evt.conn_handle);
    } else if (ignored_no_pending) {
        ESP_LOGI(TAG, "notify ignored: no command awaiting feedback");
    } else if (ignored_invalid) {
        ESP_LOGI(TAG, "notify ignored: invalid feedback payload (len=%u)",
                 (unsigned)evt.len);
    }
    return true;
}

/*
 * GATT discovery state machine and deferred command dispatch.  All NimBLE
 * procedure initiation stays on the BLE worker; callbacks only collect
 * results and wake the worker.
 */
static bool ble_gatt_deferred(void)
{
    if (ble_process_one_notify()) {
        return true;
    }

    enum {
        GATT_ACT_NONE = 0,
        GATT_ACT_START_SVCS,
        GATT_ACT_START_CHRS,
        GATT_ACT_START_DSCS,
        GATT_ACT_ENABLE_NOTIFY,
        GATT_ACT_FAIL,
        GATT_ACT_READY,
    } action = GATT_ACT_NONE;

    uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
    uint16_t chr_start = 0;
    uint16_t chr_end = 0;
    uint16_t dsc_start = 0;
    uint16_t dsc_end = 0;
    uint16_t enable_cccd_handle = 0;
    uint16_t ready_cmd_handle = 0;
    uint16_t ready_notify_handle = 0;
    uint16_t ready_cccd_handle = 0;
    uint8_t  ready_cmd_props = 0;
    uint8_t  ready_notify_props = 0;
    const char *fail_why = NULL;
    int fail_detail = 0;
    bool fail_has_detail = false;

    bool log_feedback = false;
    int feedback_cmd = 0;
    int feedback_result = 0;
    int feedback_detail = 0;
    ble_cmd_feedback_source_t feedback_source = BLE_CMD_FB_SOURCE_NONE;

    bool send_pending = false;
    int pending_cmd = 0;

    bool notify_timeout = false;
    int timeout_cmd = 0;

    int64_t now = esp_timer_get_time();

    xSemaphoreTake(s_lock, portMAX_DELAY);

    if (s_cmd_feedback_log_pending) {
        s_cmd_feedback_log_pending = false;
        feedback_cmd = s_cmd_feedback_cmd;
        feedback_result = s_cmd_feedback_result;
        feedback_detail = s_cmd_feedback_detail;
        feedback_source = s_cmd_feedback_source;
        log_feedback = true;
    }

    if (s_cmd_awaiting_notify && s_notify_deadline_us != 0 &&
        now >= s_notify_deadline_us) {
        timeout_cmd = s_awaiting_cmd_id;
        s_cmd_awaiting_notify = false;
        s_awaiting_cmd_id = 0;
        s_notify_deadline_us = 0;
        s_pending_cmd_valid = false;
        s_pending_cmd_id = 0;
        s_notify_settle_until_us = now + CMD_NOTIFY_SETTLE_US;
        s_cmd_feedback_seq++;
        s_cmd_feedback_cmd = timeout_cmd;
        s_cmd_feedback_result = 0;
        s_cmd_feedback_detail = BLE_HS_ETIMEOUT;
        s_cmd_feedback_source = BLE_CMD_FB_SOURCE_TIMEOUT;
        notify_timeout = true;
    }

    if (s_gatt_state == GATT_ST_IDLE && s_gatt_need_discover &&
        s_connected && !s_connecting && !s_waiting_old_disc) {
        s_gatt_need_discover = false;
        s_gatt_state = GATT_ST_DISCOVERING_SVCS;
        s_gatt_svc_done = false;
        s_gatt_chr_done = false;
        s_gatt_dsc_done = false;
        s_gatt_notify_enable_done = false;
        s_gatt_notify_enable_status = 0;
        s_gatt_disc_err = 0;
        s_gatt_svc_index = 0;
        s_gatt_svc_count = 0;
        s_gatt_chr_count = 0;
        s_gatt_dsc_count = 0;
        s_gatt_svc_truncated = false;
        s_gatt_chr_truncated = false;
        s_gatt_dsc_truncated = false;
        s_gatt_svc_found = false;
        s_gatt_cmd_found = false;
        s_gatt_notify_found = false;
        s_cmd_val_handle = 0;
        s_cmd_props = 0;
        s_notify_val_handle = 0;
        s_notify_def_handle = 0;
        s_notify_svc_end_handle = 0;
        s_notify_props = 0;
        s_cccd_handle = 0;
        s_gatt_deadline_us = now + GATT_DISC_TIMEOUT_US;
        conn_handle = s_conn_handle;
        action = GATT_ACT_START_SVCS;
    } else if (s_gatt_state == GATT_ST_DISCOVERING_SVCS && s_gatt_svc_done) {
        s_gatt_svc_done = false;
        if ((s_gatt_disc_err != 0 && s_gatt_disc_err != BLE_HS_EDONE) ||
            s_gatt_svc_count <= 0) {
            s_gatt_state = GATT_ST_FAILED;
            s_gatt_deadline_us = 0;
            fail_why = "service discovery error or no services";
            action = GATT_ACT_FAIL;
        } else {
            for (int i = 0; i < s_gatt_svc_count; i++) {
                if (uuid_is_16(&s_gatt_svcs[i].uuid, TREADMILL_SVC_UUID16)) {
                    s_gatt_svc_found = true;
                    break;
                }
            }
            s_gatt_svc_index = 0;
            s_gatt_state = GATT_ST_DISCOVERING_CHRS;
            s_gatt_chr_done = false;
            s_gatt_disc_err = 0;
            chr_start = s_gatt_svcs[0].start_handle;
            chr_end = s_gatt_svcs[0].end_handle;
            s_gatt_deadline_us = now + GATT_DISC_TIMEOUT_US;
            conn_handle = s_conn_handle;
            action = GATT_ACT_START_CHRS;
        }
    } else if (s_gatt_state == GATT_ST_DISCOVERING_CHRS && s_gatt_chr_done) {
        s_gatt_chr_done = false;
        if (s_gatt_disc_err != 0 && s_gatt_disc_err != BLE_HS_EDONE) {
            s_gatt_state = GATT_ST_FAILED;
            s_gatt_deadline_us = 0;
            fail_why = "characteristic discovery error";
            action = GATT_ACT_FAIL;
        } else {
            s_gatt_svc_index++;
            if (s_gatt_svc_index < s_gatt_svc_count) {
                chr_start = s_gatt_svcs[s_gatt_svc_index].start_handle;
                chr_end = s_gatt_svcs[s_gatt_svc_index].end_handle;
                s_gatt_disc_err = 0;
                s_gatt_deadline_us = now + GATT_DISC_TIMEOUT_US;
                conn_handle = s_conn_handle;
                action = GATT_ACT_START_CHRS;
            } else if (!s_gatt_svc_found) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
                fail_why = "service 0xfe70 not found";
                action = GATT_ACT_FAIL;
            } else if (!s_gatt_cmd_found || s_cmd_val_handle == 0) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
                fail_why = "command characteristic 0001 not found";
                action = GATT_ACT_FAIL;
            } else if ((s_cmd_props & BLE_GATT_CHR_PROP_WRITE_NO_RSP) == 0) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
                fail_why = "command characteristic does not support WRITE_NO_RSP";
                fail_detail = s_cmd_props;
                fail_has_detail = true;
                action = GATT_ACT_FAIL;
            } else if (!s_gatt_notify_found || s_notify_val_handle == 0) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
                fail_why = "notify characteristic 0002 not found";
                action = GATT_ACT_FAIL;
            } else if ((s_notify_props & BLE_GATT_CHR_PROP_NOTIFY) == 0) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
                fail_why = "notify characteristic does not support NOTIFY";
                fail_detail = s_notify_props;
                fail_has_detail = true;
                action = GATT_ACT_FAIL;
            } else {
                uint16_t notify_end = s_notify_svc_end_handle;
                for (int i = 0; i < s_gatt_chr_count; i++) {
                    if (s_gatt_chrs[i].svc_index == s_notify_svc_index &&
                        s_gatt_chrs[i].def_handle > s_notify_def_handle &&
                        s_gatt_chrs[i].def_handle != 0 &&
                        (uint16_t)(s_gatt_chrs[i].def_handle - 1) < notify_end) {
                        notify_end = (uint16_t)(s_gatt_chrs[i].def_handle - 1);
                    }
                }
                if (notify_end < s_notify_val_handle) {
                    notify_end = s_notify_svc_end_handle;
                }
                s_gatt_state = GATT_ST_DISCOVERING_DSCS;
                s_gatt_dsc_done = false;
                s_gatt_disc_err = 0;
                s_gatt_dsc_count = 0;
                s_gatt_dsc_truncated = false;
                s_cccd_handle = 0;
                dsc_start = s_notify_val_handle;
                dsc_end = notify_end;
                s_gatt_deadline_us = now + GATT_DISC_TIMEOUT_US;
                conn_handle = s_conn_handle;
                action = GATT_ACT_START_DSCS;
            }
        }
    } else if (s_gatt_state == GATT_ST_DISCOVERING_DSCS && s_gatt_dsc_done) {
        s_gatt_dsc_done = false;
        if (s_gatt_disc_err != 0 && s_gatt_disc_err != BLE_HS_EDONE) {
            s_gatt_state = GATT_ST_FAILED;
            s_gatt_deadline_us = 0;
            fail_why = "descriptor discovery error";
            action = GATT_ACT_FAIL;
        } else if (s_cccd_handle == 0) {
            s_gatt_state = GATT_ST_FAILED;
            s_gatt_deadline_us = 0;
            fail_why = "notify CCCD (0x2902) not found";
            action = GATT_ACT_FAIL;
        } else {
            s_gatt_state = GATT_ST_ENABLING_NOTIFY;
            s_gatt_notify_enable_done = false;
            s_gatt_notify_enable_status = 0;
            s_gatt_deadline_us = now + GATT_DISC_TIMEOUT_US;
            enable_cccd_handle = s_cccd_handle;
            conn_handle = s_conn_handle;
            action = GATT_ACT_ENABLE_NOTIFY;
        }
    } else if (s_gatt_state == GATT_ST_ENABLING_NOTIFY &&
               s_gatt_notify_enable_done) {
        s_gatt_notify_enable_done = false;
        if (s_gatt_notify_enable_status != 0) {
            s_gatt_state = GATT_ST_FAILED;
            s_gatt_deadline_us = 0;
            fail_why = "enable notify write failed";
            fail_detail = s_gatt_notify_enable_status;
            fail_has_detail = true;
            action = GATT_ACT_FAIL;
        } else {
            s_gatt_state = GATT_ST_READY;
            s_gatt_deadline_us = 0;
            ready_cmd_handle = s_cmd_val_handle;
            ready_notify_handle = s_notify_val_handle;
            ready_cccd_handle = s_cccd_handle;
            ready_cmd_props = s_cmd_props;
            ready_notify_props = s_notify_props;
            action = GATT_ACT_READY;
        }
    } else if ((s_gatt_state == GATT_ST_DISCOVERING_SVCS ||
                s_gatt_state == GATT_ST_DISCOVERING_CHRS ||
                s_gatt_state == GATT_ST_DISCOVERING_DSCS ||
                s_gatt_state == GATT_ST_ENABLING_NOTIFY) &&
               s_gatt_deadline_us != 0 && now >= s_gatt_deadline_us) {
        s_gatt_state = GATT_ST_FAILED;
        s_gatt_deadline_us = 0;
        fail_why = "GATT discovery timed out";
        action = GATT_ACT_FAIL;
    }

    if (action == GATT_ACT_NONE && s_gatt_state == GATT_ST_READY &&
        s_pending_cmd_valid && !s_cmd_awaiting_notify && s_connected &&
        s_conn_handle != BLE_HS_CONN_HANDLE_NONE &&
        now >= s_notify_settle_until_us) {
        pending_cmd = s_pending_cmd_id;
        s_pending_cmd_valid = false;
        send_pending = true;
    }
    xSemaphoreGive(s_lock);

    if (log_feedback) {
        switch (feedback_source) {
        case BLE_CMD_FB_SOURCE_NOTIFY:
            ESP_LOGI(TAG, "cmd %d notify feedback: %d (%s), raw=0x%02x",
                     feedback_cmd, feedback_result,
                     feedback_result ? "success" : "fail",
                     (unsigned)(feedback_detail & 0xFF));
            break;
        case BLE_CMD_FB_SOURCE_LOCAL_SEND:
            ESP_LOGW(TAG, "cmd %d write-no-rsp failed: %d (0)",
                     feedback_cmd, feedback_detail);
            break;
        case BLE_CMD_FB_SOURCE_DISCONNECT:
            ESP_LOGI(TAG, "cmd %d notify aborted: disconnected (0)",
                     feedback_cmd);
            break;
        case BLE_CMD_FB_SOURCE_TIMEOUT:
            ESP_LOGW(TAG, "cmd %d notify timeout (0)", feedback_cmd);
            break;
        default:
            break;
        }
    }

    if (notify_timeout) {
        ESP_LOGW(TAG, "cmd %d notify timeout after %d ms (0), keeping link",
                 timeout_cmd, CMD_NOTIFY_TIMEOUT_MS);
    }

    if (action == GATT_ACT_FAIL) {
        if (fail_has_detail) {
            ESP_LOGW(TAG, "GATT discovery failed: %s (0x%02x)",
                     fail_why ? fail_why : "unknown", fail_detail);
        } else {
            ESP_LOGW(TAG, "GATT discovery failed: %s",
                     fail_why ? fail_why : "unknown");
        }
        app_ble_ctrl_dump_gatt();
        return true;
    }
    if (action == GATT_ACT_READY) {
        ESP_LOGI(TAG, "GATT ready: svc=0xfe70 cmd_handle=%u notify_handle=%u cccd_handle=%u (cmd_props=0x%02x notify_props=0x%02x)",
                 ready_cmd_handle, ready_notify_handle, ready_cccd_handle,
                 ready_cmd_props, ready_notify_props);
        return true;
    }
    if (action == GATT_ACT_START_SVCS) {
        int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_svc_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "GATT service discovery start failed: %d", rc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_gatt_state == GATT_ST_DISCOVERING_SVCS) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
            }
            xSemaphoreGive(s_lock);
            app_ble_ctrl_dump_gatt();
        }
        return true;
    }
    if (action == GATT_ACT_START_CHRS) {
        int rc = ble_gattc_disc_all_chrs(conn_handle, chr_start, chr_end,
                                         gatt_chr_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "GATT characteristic discovery start failed: %d", rc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_gatt_state == GATT_ST_DISCOVERING_CHRS) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
            }
            xSemaphoreGive(s_lock);
            app_ble_ctrl_dump_gatt();
        }
        return true;
    }
    if (action == GATT_ACT_START_DSCS) {
        int rc = ble_gattc_disc_all_dscs(conn_handle, dsc_start, dsc_end,
                                         gatt_dsc_disc_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "GATT descriptor discovery start failed: %d", rc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_gatt_state == GATT_ST_DISCOVERING_DSCS) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
            }
            xSemaphoreGive(s_lock);
            app_ble_ctrl_dump_gatt();
        }
        return true;
    }
    if (action == GATT_ACT_ENABLE_NOTIFY) {
        static const uint8_t cccd_enable[2] = { 0x01, 0x00 };
        int rc = ble_gattc_write_flat(conn_handle, enable_cccd_handle,
                                      cccd_enable, sizeof(cccd_enable),
                                      gatt_cccd_write_cb, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "enable notify write start failed: %d", rc);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (s_gatt_state == GATT_ST_ENABLING_NOTIFY) {
                s_gatt_state = GATT_ST_FAILED;
                s_gatt_deadline_us = 0;
            }
            xSemaphoreGive(s_lock);
            app_ble_ctrl_dump_gatt();
        }
        return true;
    }
    if (send_pending) {
        ble_do_send_cmd(pending_cmd);
        return true;
    }
    return false;
}

/* ---------- GAP events ---------- */

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        struct ble_gap_disc_desc *d = &event->disc;
        struct ble_hs_adv_fields fields;
        memset(&fields, 0, sizeof(fields));
        const char *name = NULL;
        size_t name_len = 0;
        if (ble_hs_adv_parse_fields(&fields, d->data, d->length_data) == 0 &&
            fields.name != NULL && fields.name_len > 0) {
            name = (const char *)fields.name;
            name_len = fields.name_len;
        }
        scan_add_or_update(&d->addr, d->rssi, name, name_len);
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE: {
        int count = 0;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_scanning = false;
        s_scan_done = true;
        count = s_scan_count;
        xSemaphoreGive(s_lock);

        ESP_LOGI(TAG, "scan done: %d device(s)", count);
        ble_worker_wake();
        return 0;
    }

    case BLE_GAP_EVENT_CONNECT: {
        if (event->connect.status == 0) {
            bool manual = false;
            char display[BLE_CTRL_NAME_LEN];
            int paired_idx = -1;
            int target_idx = -1;
            bool set_current = true;

            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connected = true;
            s_conn_handle = event->connect.conn_handle;
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_conn_dev = s_connect_target;
            s_conn_dev.name[BLE_CTRL_NAME_LEN - 1] = '\0';
            s_auto_retry_due_us = 0;
            s_connect_deadline_us = 0;
            s_connect_cancel_pending = false;
            s_connect_link_due = false;
            manual = s_connect_manual;
            gatt_reset_locked();
            s_gatt_need_discover = true;

            for (int i = 0; i < s_store.count; i++) {
                if (dev_addr_equal(&s_store.devs[i], &s_conn_dev)) {
                    target_idx = i;
                    break;
                }
            }
            if (s_select_pending_idx != 0xFF) {
                if (target_idx >= 0 && target_idx == (int)s_select_pending_idx) {
                    s_select_pending_idx = 0xFF;
                } else {
                    /* A stale connect completed while another wheel selection
                     * is pending: do not clobber the saved current device. */
                    set_current = false;
                }
            }
            paired_idx = store_upsert_locked(&s_conn_dev, set_current);
            app_ble_ctrl_format_name(&s_conn_dev, display, sizeof(display));
            xSemaphoreGive(s_lock);

            ESP_LOGI(TAG, "connected: %s (handle=%u, paired_idx=%d, %s)",
                     display, event->connect.conn_handle, paired_idx,
                     manual ? "manual" : "auto");
            ble_worker_wake();
        } else {
            int status = event->connect.status;
            bool manual = false;

            xSemaphoreTake(s_lock, portMAX_DELAY);
            manual = s_connect_manual;
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            s_connected = false;
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            gatt_reset_locked();
            if (s_store.current < s_store.count) {
                s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
            }
            xSemaphoreGive(s_lock);

            ESP_LOGW(TAG, "connect failed: status=%d (%s)", status,
                     manual ? "manual" : "auto");
            ble_worker_wake();
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISCONNECT: {
        uint16_t handle = event->disconnect.conn.conn_handle;
        int reason = event->disconnect.reason;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (handle != s_conn_handle) {
            xSemaphoreGive(s_lock);
            ESP_LOGD(TAG, "disconnect for untracked handle=%u reason=%d", handle, reason);
            return 0;
        }

        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_connected = false;
        s_connect_deadline_us = 0;
        s_connect_cancel_pending = false;
        gatt_reset_locked();

        if (s_waiting_old_disc) {
            s_waiting_old_disc = false;
            if (s_connect_abort) {
                s_connecting = false;
                s_connect_abort = false;
            } else if (s_connecting) {
                /* Worker starts the new link from its loop (never the host task). */
                s_connect_link_due = true;
                s_connect_link_target = s_connect_target;
                s_connect_link_manual = s_connect_manual;
            }
        } else if (s_store.current < s_store.count) {
            s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
        }
        xSemaphoreGive(s_lock);

        ESP_LOGW(TAG, "disconnected handle=%u reason=%d", handle, reason);
        ble_worker_wake();
        return 0;
    }

    case BLE_GAP_EVENT_NOTIFY_RX: {
        struct os_mbuf *om = event->notify_rx.om;
        uint16_t total = (om != NULL) ? OS_MBUF_PKTLEN(om) : 0;
        notify_evt_t evt;
        memset(&evt, 0, sizeof(evt));
        evt.conn_handle = event->notify_rx.conn_handle;
        evt.attr_handle = event->notify_rx.attr_handle;
        evt.len = total;
        evt.truncated = total > NOTIFY_DATA_MAX;
        if (om != NULL && total > 0) {
            uint16_t copy_len = total > NOTIFY_DATA_MAX
                                    ? NOTIFY_DATA_MAX : total;
            if (os_mbuf_copydata(om, 0, copy_len, evt.data) != 0) {
                evt.len = 0;
            }
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_notify_q_count < NOTIFY_Q_LEN) {
            s_notify_q[s_notify_q_tail] = evt;
            s_notify_q_tail =
                (uint8_t)((s_notify_q_tail + 1) % NOTIFY_Q_LEN);
            s_notify_q_count++;
        } else {
            s_notify_q_dropped++;
        }
        xSemaphoreGive(s_lock);
        ble_worker_wake();
        return 0;
    }

    default:
        return 0;
    }
}

/* ---------- worker task helpers ---------- */

static void ble_worker_wake(void)
{
    if (s_cmd_q == NULL) {
        return;
    }
    ble_cmd_t cmd = { .type = BLE_CMD_WAKE, .arg = 0 };
    (void)xQueueSend(s_cmd_q, &cmd, 0);
}

/*
 * Run one deferred BLE action.  All NimBLE calls originate here or from the
 * NimBLE host task, never from FreeRTOS timer/esp_timer/button callbacks
 * (Tmr Svc has only a 2 KB stack and timer callbacks must not block).
 * Returns true if an action was started.
 */
static bool ble_worker_deferred(void)
{
    /* 0. Watchdog: NimBLE's connect timeout reports via a cancelled HCI
     * connection-complete event; if that event never arrives, recover. */
    bool wd_due = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t wd_now = esp_timer_get_time();
    if (s_connecting && !s_waiting_old_disc &&
        s_connect_deadline_us != 0 && wd_now >= s_connect_deadline_us) {
        s_connect_deadline_us = wd_now + 3000000;  /* re-check in 3 s if cancel is still pending */
        wd_due = true;
    }
    xSemaphoreGive(s_lock);
    if (wd_due) {
        ESP_LOGW(TAG, "connect watchdog expired, cancelling stale connect attempt");
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            if (!s_connected && s_store.current < s_store.count) {
                s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
            }
            xSemaphoreGive(s_lock);
        }
        return true;
    }

    /* 0.5 GATT discovery and deferred command write/feedback. */
    if (ble_gatt_deferred()) {
        return true;
    }

    /* 1. A queued connect waiting for the old link to go down. */
    bool do_link = false;
    ble_ctrl_dev_t dev;
    bool manual = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_connect_link_due && s_stack_ready) {
        s_connect_link_due = false;
        dev = s_connect_link_target;
        manual = s_connect_link_manual;
        do_link = true;
    }
    xSemaphoreGive(s_lock);
    if (do_link) {
        ble_start_connect_link(&dev, manual ? MANUAL_CONNECT_TIMEOUT_MS
                                            : AUTO_CONNECT_TIMEOUT_MS);
        return true;
    }

    /* 2. Start a queued connect request. */
    bool start_pending = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_stack_ready && s_pending_connect_valid && !s_connecting) {
        start_pending = true;
    }
    xSemaphoreGive(s_lock);
    if (start_pending) {
        start_pending_connect();
        return true;
    }

    /* 3. Start a queued scan. */
    bool start_scan = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_stack_ready && s_scan_page && s_scan_pending &&
        !s_scanning && !s_connecting && !s_waiting_old_disc) {
        start_scan = true;
    }
    xSemaphoreGive(s_lock);
    if (start_scan) {
        scan_try_start();
        return true;
    }

    /* 4. Automatic reconnect of the current paired device. */
    bool auto_start = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    if (s_stack_ready && !s_scan_page && !s_scanning &&
        !s_connected && !s_connecting && !s_pending_connect_valid &&
        s_store.current < s_store.count &&
        now >= s_auto_retry_due_us) {
        s_pending_connect_valid = true;
        s_pending_connect_dev = s_store.devs[s_store.current];
        s_pending_connect_manual = false;
        auto_start = true;
    }
    xSemaphoreGive(s_lock);
    if (auto_start) {
        start_pending_connect();
        return true;
    }

    return false;
}

static void ble_handle_cmd(const ble_cmd_t *cmd)
{
    switch (cmd->type) {
    case BLE_CMD_SCAN_START:
        ble_do_scan_start();
        break;
    case BLE_CMD_SCAN_STOP:
        ble_do_scan_stop();
        break;
    case BLE_CMD_CONNECT_SCAN:
        ble_do_connect_scan_dev(cmd->arg);
        break;
    case BLE_CMD_DELETE_PAIRED:
        ble_do_delete_paired(cmd->arg);
        break;
    case BLE_CMD_SELECT_PAIRED:
        ble_do_select_paired(cmd->arg);
        break;
    case BLE_CMD_SEND_CMD:
        ble_do_send_cmd(cmd->arg);
        break;
    default:
        break;
    }
}

/* ---------- NimBLE lifecycle ---------- */

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_hs_util_ensure_addr failed: %d", rc);
    }
    uint8_t own = BLE_OWN_ADDR_PUBLIC;
    rc = ble_hs_id_infer_auto(0, &own);
    if (rc == 0) {
        s_own_addr_type = own;
    } else {
        ESP_LOGW(TAG, "ble_hs_id_infer_auto failed: %d, using public address", rc);
    }
    s_synced = true;
    ESP_LOGI(TAG, "NimBLE host synced with controller (own_addr_type=%u)",
             s_own_addr_type);
    if (s_evt != NULL) {
        xEventGroupSetBits(s_evt, EVT_SYNC);
    }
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

static void ble_worker_fail(const char *why)
{
    ESP_LOGE(TAG, "BLE bring-up failed: %s", why);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stack_failed = true;
    s_stack_ready = false;
    xSemaphoreGive(s_lock);
}

static void ble_worker_task(void *arg)
{
    (void)arg;

    if (ensure_hosted_link() != ESP_OK) {
        ble_worker_fail("esp-hosted link");
        vTaskDelete(NULL);
        return;
    }

    /* The factory C6 CP image advertises HCI/BLE but does not implement the
     * feature-control RPC used by the controller bring-up path, so bind the
     * already-running CP BT controller HCI byte-pipe directly. */
    esp_hosted_bt_host_stack_cfg_t bt = ESP_HOSTED_BT_HOST_STACK_CONFIG_DEFAULT();
    bt.bring_up_controller = false;
    esp_err_t err = esp_hosted_bt_host_stack_setup(&bt);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_hosted_bt_host_stack_setup failed: %s", esp_err_to_name(err));
        ble_worker_fail("hosted BT setup");
        vTaskDelete(NULL);
        return;
    }

    int rc = nimble_port_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", rc);
        ble_worker_fail("nimble_port_init");
        vTaskDelete(NULL);
        return;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    /* NimBLE host task on a PSRAM stack (on-chip SRAM largest block is small). */
    s_host_stack = heap_caps_malloc(NIMBLE_HS_STACK_SIZE,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_host_stack == NULL) {
        ble_worker_fail("no PSRAM for NimBLE host stack");
        vTaskDelete(NULL);
        return;
    }
    if (xTaskCreateStaticPinnedToCore(host_task, "nimble_host",
                                      NIMBLE_HS_STACK_SIZE / sizeof(StackType_t),
                                      NULL, configMAX_PRIORITIES - 4,
                                      s_host_stack, &s_host_tcb,
                                      NIMBLE_CORE) == NULL) {
        ble_worker_fail("NimBLE host task create");
        vTaskDelete(NULL);
        return;
    }

    xEventGroupWaitBits(s_evt, EVT_SYNC, pdFALSE, pdTRUE, pdMS_TO_TICKS(10000));
    if (!s_synced) {
        ble_worker_fail("NimBLE sync timeout");
        vTaskDelete(NULL);
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stack_ready = true;
    s_stack_failed = false;
    s_auto_retry_due_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "BLE stack ready (%d paired device(s), current=%d)",
             s_store.count, s_store.current);

    /* Stay alive as the single executor for BLE/console operations and
     * automatic reconnect (PSRAM stack, 8 KB). */
    bool fast = true;
    for (;;) {
        ble_cmd_t cmd;
        bool did_work = false;
        TickType_t wait = fast ? 0 : pdMS_TO_TICKS(100);
        if (xQueueReceive(s_cmd_q, &cmd, wait) == pdTRUE) {
            if (cmd.type != BLE_CMD_WAKE) {
                ble_handle_cmd(&cmd);
            }
            did_work = true;
        }
        if (ble_worker_deferred()) {
            did_work = true;
        }
        fast = did_work;
    }
}

/* ---------- public API ---------- */

esp_err_t app_ble_ctrl_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_inited = true;

    store_reset();
    s_select_pending_idx = 0xFF;
    esp_err_t err = store_load();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "paired store load failed (%s), starting empty", esp_err_to_name(err));
        store_reset();
    }

    s_evt = xEventGroupCreate();
    if (s_evt == NULL) {
        return ESP_ERR_NO_MEM;
    }

    s_cmd_q = xQueueCreate(16, sizeof(ble_cmd_t));
    if (s_cmd_q == NULL) {
        return ESP_ERR_NO_MEM;
    }

    s_worker_stack = heap_caps_malloc(WORKER_STACK_BYTES,
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_worker_stack == NULL) {
        ESP_LOGE(TAG, "no PSRAM for BLE worker stack");
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreateStaticPinnedToCore(ble_worker_task, "ble_worker",
                                      WORKER_STACK_BYTES / sizeof(StackType_t),
                                      NULL, 5, s_worker_stack, &s_worker_tcb,
                                      0) == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "BLE controller starting (%d paired, current=%d)",
             s_store.count, s_store.current);
    return ESP_OK;
}

bool app_ble_ctrl_is_ready(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_stack_ready;
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_is_failed(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_stack_failed;
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_is_connecting(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_connecting || s_pending_connect_valid;
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_is_connected(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_connected;
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_connected_is(const ble_ctrl_dev_t *dev)
{
    if (s_lock == NULL || dev == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_connected && dev_addr_equal(dev, &s_conn_dev);
    xSemaphoreGive(s_lock);
    return v;
}

void app_ble_ctrl_get_connected_name(char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    buf[0] = '\0';
    if (s_lock == NULL) {
        return;
    }
    ble_ctrl_dev_t dev;
    bool connected = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    connected = s_connected;
    dev = s_conn_dev;
    xSemaphoreGive(s_lock);
    if (connected) {
        app_ble_ctrl_format_name(&dev, buf, len);
    }
}

bool app_ble_ctrl_is_gatt_ready(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = (s_gatt_state == GATT_ST_READY);
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_is_gatt_failed(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = (s_gatt_state == GATT_ST_FAILED);
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_is_notify_enabled(void)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = (s_gatt_state == GATT_ST_READY && s_cccd_handle != 0);
    xSemaphoreGive(s_lock);
    return v;
}

bool app_ble_ctrl_get_pending_cmd(int *cmd_id)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool pending = s_cmd_awaiting_notify || s_pending_cmd_valid;
    if (pending && cmd_id != NULL) {
        *cmd_id = s_cmd_awaiting_notify ? s_awaiting_cmd_id : s_pending_cmd_id;
    }
    xSemaphoreGive(s_lock);
    return pending;
}

bool app_ble_ctrl_get_cmd_feedback(uint32_t *seq, int *cmd_id, int *result,
                                   ble_cmd_feedback_source_t *source)
{
    if (s_lock == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool have = (s_cmd_feedback_seq != 0);
    if (have) {
        if (seq != NULL) {
            *seq = s_cmd_feedback_seq;
        }
        if (cmd_id != NULL) {
            *cmd_id = s_cmd_feedback_cmd;
        }
        if (result != NULL) {
            *result = s_cmd_feedback_result;
        }
        if (source != NULL) {
            *source = s_cmd_feedback_source;
        }
    }
    xSemaphoreGive(s_lock);
    return have;
}

void app_ble_ctrl_dump_gatt(void)
{
    if (s_lock == NULL) {
        return;
    }

    gatt_state_t state;
    int svc_count;
    int chr_count;
    int dsc_count;
    bool svc_trunc;
    bool chr_trunc;
    bool dsc_trunc;
    uint16_t cmd_handle = 0;
    uint8_t cmd_props = 0;
    ble_uuid_any_t cmd_uuid;
    uint16_t notify_handle = 0;
    uint8_t notify_props = 0;
    ble_uuid_any_t notify_uuid;
    uint16_t cccd_handle = 0;
    memset(&cmd_uuid, 0, sizeof(cmd_uuid));
    memset(&notify_uuid, 0, sizeof(notify_uuid));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    state = s_gatt_state;
    svc_count = s_gatt_svc_count;
    chr_count = s_gatt_chr_count;
    dsc_count = s_gatt_dsc_count;
    svc_trunc = s_gatt_svc_truncated;
    chr_trunc = s_gatt_chr_truncated;
    dsc_trunc = s_gatt_dsc_truncated;
    cmd_handle = s_cmd_val_handle;
    cmd_props = s_cmd_props;
    cmd_uuid = s_cmd_uuid;
    notify_handle = s_notify_val_handle;
    notify_props = s_notify_props;
    notify_uuid = s_notify_uuid;
    cccd_handle = s_cccd_handle;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "GATT table: state=%s services=%d chars=%d descriptors=%d%s%s%s",
             gatt_state_name(state), svc_count, chr_count, dsc_count,
             svc_trunc ? " (services truncated)" : "",
             chr_trunc ? " (chars truncated)" : "",
             dsc_trunc ? " (descs truncated)" : "");
    if (cmd_handle != 0) {
        char cmd_str[BLE_UUID_STR_LEN];
        uuid_to_string(&cmd_uuid, cmd_str, sizeof(cmd_str));
        ESP_LOGI(TAG, "  selected cmd char: uuid=%s val_handle=%u props=0x%02x",
                 cmd_str, cmd_handle, cmd_props);
    }
    if (notify_handle != 0) {
        char ntf_str[BLE_UUID_STR_LEN];
        uuid_to_string(&notify_uuid, ntf_str, sizeof(ntf_str));
        ESP_LOGI(TAG, "  selected notify char: uuid=%s val_handle=%u props=0x%02x cccd_handle=%u",
                 ntf_str, notify_handle, notify_props, cccd_handle);
    }

    if (svc_count > GATT_MAX_SVCS) {
        svc_count = GATT_MAX_SVCS;
    }
    for (int i = 0; i < svc_count; i++) {
        gatt_svc_rec_t rec;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        rec = s_gatt_svcs[i];
        xSemaphoreGive(s_lock);
        char uuid[BLE_UUID_STR_LEN];
        uuid_to_string(&rec.uuid, uuid, sizeof(uuid));
        ESP_LOGI(TAG, "  svc[%d] uuid=%s handles=%u..%u",
                 i, uuid, rec.start_handle, rec.end_handle);
    }

    if (chr_count > GATT_MAX_CHRS) {
        chr_count = GATT_MAX_CHRS;
    }
    for (int i = 0; i < chr_count; i++) {
        gatt_chr_rec_t rec;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        rec = s_gatt_chrs[i];
        xSemaphoreGive(s_lock);
        char uuid[BLE_UUID_STR_LEN];
        uuid_to_string(&rec.uuid, uuid, sizeof(uuid));
        bool writable =
            (rec.properties &
             (BLE_GATT_CHR_PROP_WRITE | BLE_GATT_CHR_PROP_WRITE_NO_RSP)) != 0;
        const char *role = "";
        if (rec.role == GATT_CHR_ROLE_CMD) {
            role = " [cmd char]";
        } else if (rec.role == GATT_CHR_ROLE_NOTIFY) {
            role = " [notify char]";
        }
        ESP_LOGI(TAG, "  chr[%d] svc=%u uuid=%s val_handle=%u props=0x%02x%s%s",
                 i, (unsigned)rec.svc_index, uuid, rec.val_handle,
                 rec.properties, writable ? " [writable]" : "", role);
    }

    if (dsc_count > GATT_MAX_DSCS) {
        dsc_count = GATT_MAX_DSCS;
    }
    for (int i = 0; i < dsc_count; i++) {
        gatt_dsc_rec_t rec;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        rec = s_gatt_dscs[i];
        xSemaphoreGive(s_lock);
        char uuid[BLE_UUID_STR_LEN];
        uuid_to_string(&rec.uuid, uuid, sizeof(uuid));
        ESP_LOGI(TAG, "  dsc[%d] handle=%u uuid=%s%s",
                 i, rec.handle, uuid, rec.cccd ? " [CCCD]" : "");
    }
}

int app_ble_ctrl_paired_count(void)
{
    if (s_lock == NULL) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_store.count;
    xSemaphoreGive(s_lock);
    return n;
}

bool app_ble_ctrl_paired_get(int idx, ble_ctrl_dev_t *out,
                             bool *is_current, bool *is_connected)
{
    if (s_lock == NULL || out == NULL) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (idx >= 0 && idx < s_store.count);
    if (ok) {
        *out = s_store.devs[idx];
        if (is_current != NULL) {
            *is_current = (s_store.current == idx);
        }
        if (is_connected != NULL) {
            *is_connected = s_connected && dev_addr_equal(&s_store.devs[idx], &s_conn_dev);
        }
    }
    xSemaphoreGive(s_lock);
    return ok;
}

static void ble_do_delete_paired(int idx)
{
    bool need_term = false;
    bool need_cancel_conn = false;
    uint16_t term_handle = BLE_HS_CONN_HANDLE_NONE;
    ble_ctrl_dev_t removed;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (idx < 0 || idx >= s_store.count) {
        xSemaphoreGive(s_lock);
        return;
    }

    removed = s_store.devs[idx];
    for (int i = idx; i < s_store.count - 1; i++) {
        s_store.devs[i] = s_store.devs[i + 1];
    }
    s_store.count--;
    memset(&s_store.devs[s_store.count], 0, sizeof(ble_ctrl_dev_t));

    if (s_store.current == idx) {
        s_store.current = 0xFF;
    } else if (s_store.current != 0xFF && s_store.current > idx) {
        s_store.current--;
    }
    if (s_select_pending_idx != 0xFF) {
        if (s_select_pending_idx == (uint8_t)idx) {
            s_select_pending_idx = 0xFF;
        } else if (s_select_pending_idx > (uint8_t)idx) {
            s_select_pending_idx--;
        }
    }

    if (s_pending_connect_valid && dev_addr_equal(&s_pending_connect_dev, &removed)) {
        s_pending_connect_valid = false;
    }

    if (s_connect_link_due && dev_addr_equal(&s_connect_link_target, &removed)) {
        s_connect_link_due = false;
        s_connecting = false;
        s_connect_abort = false;
    }

    if (s_connecting && dev_addr_equal(&s_connect_target, &removed)) {
        s_connect_abort = true;
        if (!s_waiting_old_disc && !s_connect_cancel_pending) {
            need_cancel_conn = true;
        } else {
            /* An old link disconnect or a cancel event is already pending;
             * keep the watchdog alive so the UI cannot stick in "connecting". */
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
        }
    }

    if (s_connected && dev_addr_equal(&s_conn_dev, &removed) &&
        s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        need_term = true;
        term_handle = s_conn_handle;
        /* Pre-clear so the disconnect handler does not try to reconnect. */
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_connected = false;
        gatt_reset_locked();
    }

    s_auto_retry_due_us = 0;
    store_save_locked();
    xSemaphoreGive(s_lock);

    if (need_cancel_conn) {
        int rc = ble_gap_conn_cancel();
        if (rc == 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connect_cancel_pending = true;
            s_connect_deadline_us = esp_timer_get_time() + 2000000;
            xSemaphoreGive(s_lock);
        } else {
            if (rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_conn_cancel failed: %d", rc);
            }
            /* NimBLE is no longer connecting (or cancel failed): clear the
             * stale flags so control page does not stay on "connecting". */
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connecting = false;
            s_waiting_old_disc = false;
            s_connect_abort = false;
            s_connect_cancel_pending = false;
            s_connect_deadline_us = 0;
            if (!s_connected && s_store.current < s_store.count) {
                s_auto_retry_due_us = esp_timer_get_time() + AUTO_RETRY_DELAY_US;
            }
            xSemaphoreGive(s_lock);
        }
    }
    if (need_term) {
        int rc = ble_gap_terminate(term_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gap_terminate failed: %d", rc);
        }
    }

    char display[BLE_CTRL_NAME_LEN];
    app_ble_ctrl_format_name(&removed, display, sizeof(display));
    ESP_LOGI(TAG, "deleted paired device: %s", display);
}

esp_err_t app_ble_ctrl_delete_paired(int idx)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = (idx >= 0 && idx < s_store.count);
    xSemaphoreGive(s_lock);
    if (!ok) {
        return ESP_ERR_INVALID_ARG;
    }

    ble_cmd_t cmd = { .type = BLE_CMD_DELETE_PAIRED, .arg = idx };
    if (s_cmd_q == NULL || xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20)) != pdTRUE) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

int app_ble_ctrl_current_index(void)
{
    if (s_lock == NULL) {
        return -1;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int idx = (s_store.current < s_store.count) ? (int)s_store.current : -1;
    xSemaphoreGive(s_lock);
    return idx;
}

esp_err_t app_ble_ctrl_select_paired(int idx)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (idx < 0 || idx >= s_store.count) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t prev_current = s_store.current;
    uint8_t prev_pending = s_select_pending_idx;
    s_store.current = (uint8_t)idx;
    s_select_pending_idx = (uint8_t)idx;
    xSemaphoreGive(s_lock);

    ble_cmd_t cmd = { .type = BLE_CMD_SELECT_PAIRED, .arg = idx };
    if (s_cmd_q == NULL || xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20)) != pdTRUE) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_store.current == (uint8_t)idx &&
            s_select_pending_idx == (uint8_t)idx) {
            s_store.current = prev_current;
            s_select_pending_idx = prev_pending;
        }
        xSemaphoreGive(s_lock);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void ble_do_send_cmd(int cmd_id)
{
    if (cmd_id < 1 || cmd_id > 3) {
        return;
    }

    int64_t now = esp_timer_get_time();
    bool connected = false;
    bool gatt_ready = false;
    bool queued = false;
    bool send_now = false;
    uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
    uint16_t val_handle = 0;
    uint8_t props = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    connected = s_connected;
    gatt_ready = (s_gatt_state == GATT_ST_READY && s_cmd_val_handle != 0 &&
                  s_notify_val_handle != 0 && s_cccd_handle != 0);
    conn_handle = s_conn_handle;
    val_handle = s_cmd_val_handle;
    props = s_cmd_props;
    if (connected && gatt_ready) {
        if (s_cmd_awaiting_notify || s_pending_cmd_valid ||
            s_notify_q_count > 0 || now < s_notify_settle_until_us) {
            /* Keep one command queued behind the current feedback or settle
             * window so a duplicate notification cannot be misattributed. */
            s_pending_cmd_valid = true;
            s_pending_cmd_id = cmd_id;
            queued = true;
        } else {
            /* Reserve the single in-flight slot before releasing the lock so
             * an immediate notification cannot race with the write call. */
            s_cmd_awaiting_notify = true;
            s_awaiting_cmd_id = cmd_id;
            s_notify_deadline_us = now +
                                   (int64_t)CMD_NOTIFY_TIMEOUT_MS * 1000;
            send_now = true;
        }
    }
    xSemaphoreGive(s_lock);

    if (!connected) {
        ESP_LOGW(TAG, "cmd %d not sent: no connected device", cmd_id);
        return;
    }
    if (!gatt_ready) {
        ESP_LOGW(TAG, "cmd %d not sent: GATT/notify not ready", cmd_id);
        return;
    }
    if (queued) {
        ESP_LOGI(TAG, "cmd %d queued (feedback pending or settle window)", cmd_id);
        return;
    }
    if (!send_now) {
        return;
    }

    if ((props & BLE_GATT_CHR_PROP_WRITE_NO_RSP) == 0) {
        ESP_LOGW(TAG, "cmd %d not sent: cmd char lacks WRITE_NO_RSP (props=0x%02x)",
                 cmd_id, props);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_cmd_awaiting_notify && s_awaiting_cmd_id == cmd_id) {
            s_cmd_awaiting_notify = false;
            s_awaiting_cmd_id = 0;
            s_notify_deadline_us = 0;
            s_cmd_feedback_seq++;
            s_cmd_feedback_cmd = cmd_id;
            s_cmd_feedback_result = 0;
            s_cmd_feedback_detail = -1;
            s_cmd_feedback_source = BLE_CMD_FB_SOURCE_LOCAL_SEND;
            s_cmd_feedback_log_pending = true;
        }
        xSemaphoreGive(s_lock);
        ble_worker_wake();
        return;
    }

    uint8_t value = (uint8_t)cmd_id;   /* hex 0x01 / 0x02 / 0x03 */
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, val_handle,
                                         &value, sizeof(value));
    if (rc != 0) {
        ESP_LOGW(TAG, "cmd %d write-no-rsp failed: rc=%d", cmd_id, rc);
        bool still_awaiting = false;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_cmd_awaiting_notify && s_awaiting_cmd_id == cmd_id) {
            still_awaiting = true;
            s_cmd_awaiting_notify = false;
            s_awaiting_cmd_id = 0;
            s_notify_deadline_us = 0;
            s_cmd_feedback_seq++;
            s_cmd_feedback_cmd = cmd_id;
            s_cmd_feedback_result = 0;
            s_cmd_feedback_detail = rc;
            s_cmd_feedback_source = BLE_CMD_FB_SOURCE_LOCAL_SEND;
            s_cmd_feedback_log_pending = true;
        }
        xSemaphoreGive(s_lock);
        if (still_awaiting) {
            ble_worker_wake();
        }
    } else {
        ESP_LOGI(TAG, "cmd %d write-no-rsp sent (0x%02x), waiting notify",
                 cmd_id, (unsigned)value);
    }
}

esp_err_t app_ble_ctrl_send_cmd(int cmd_id)
{
    if (cmd_id < 1 || cmd_id > 3) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    bool connected = false;
    bool gatt_ready = false;
    gatt_state_t gatt_state = GATT_ST_IDLE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    connected = s_connected;
    gatt_ready = (s_gatt_state == GATT_ST_READY && s_cmd_val_handle != 0);
    gatt_state = s_gatt_state;
    xSemaphoreGive(s_lock);

    if (!connected) {
        ESP_LOGW(TAG, "cmd %d not sent: no connected device", cmd_id);
        return ESP_ERR_INVALID_STATE;
    }
    if (!gatt_ready) {
        ESP_LOGW(TAG, "cmd %d not sent: GATT not ready (%s)",
                 cmd_id, gatt_state_name(gatt_state));
        return ESP_ERR_INVALID_STATE;
    }

    ble_cmd_t cmd = { .type = BLE_CMD_SEND_CMD, .arg = cmd_id };
    if (s_cmd_q == NULL || xQueueSend(s_cmd_q, &cmd, pdMS_TO_TICKS(20)) != pdTRUE) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
