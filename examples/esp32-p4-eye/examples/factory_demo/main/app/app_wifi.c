/*
 * app_wifi.c - WiFi over esp-hosted (on-board ESP32-C6 co-processor)
 *
 * Transport: SDIO 4-bit (CMD=27 CLK=28 D0=29 D1=30 D2=31 D3=32, RST=9),
 * configured via the official ESP32-P4-EYE board profile in esp_hosted Kconfig.
 *
 * Stage 0 (2026-12-15): connect + NVS credential storage + auto-connect.
 * 'wifi connect' stores credentials in NVS ("wifi_cfg"); the next time WiFi
 * is brought up (first use of the WiFi page / console command) the board
 * reconnects automatically. After an unexpected disconnect it retries every
 * 5 s; 'wifi forget' erases the credentials and stops the retry.
 */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "app_hosted.h"
#include "app_wifi.h"

static const char *TAG = "app_wifi";

#define APP_WIFI_NVS_NS           "wifi_cfg"
#define APP_WIFI_NVS_SSID         "ssid"
#define APP_WIFI_NVS_PASS         "pass"
#define APP_WIFI_CONN_TIMEOUT_MS  15000
#define APP_WIFI_RETRY_MS         5000
/* Boot auto-connect delay: the SDIO link shares the SDMMC controller with
 * the SD card slot — start WiFi only after boot-time SD enumeration has
 * settled (the SD check task mounts right after boot). */
#define APP_WIFI_BOOT_DELAY_MS    10000

#define WIFI_EVT_GOT_IP            BIT0
#define WIFI_EVT_DISCONNECT        BIT1

static bool s_wifi_started = false;
static bool s_connected = false;
static char s_ip[16];
static char s_ssid[33];   /* last connected SSID, for the UI status chip */
static portMUX_TYPE s_ssid_lock = portMUX_INITIALIZER_UNLOCKED;
static EventGroupHandle_t s_wifi_evt = NULL;
static esp_timer_handle_t s_retry_timer = NULL;

/*--------------- NVS credential helpers ---------------*/

static esp_err_t wifi_nvs_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(APP_WIFI_NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_set_str(h, APP_WIFI_NVS_SSID, ssid);
    if (ret == ESP_OK) {
        ret = nvs_set_str(h, APP_WIFI_NVS_PASS, pass);
    }
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

static esp_err_t wifi_nvs_load(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(APP_WIFI_NVS_NS, NVS_READONLY, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_get_str(h, APP_WIFI_NVS_SSID, ssid, &ssid_len);
    if (ret == ESP_OK) {
        ret = nvs_get_str(h, APP_WIFI_NVS_PASS, pass, &pass_len);
    }
    nvs_close(h);
    return ret;
}

static esp_err_t wifi_nvs_erase(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(APP_WIFI_NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_erase_all(h);
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

/*--------------- connect / reconnect ---------------*/

static void wifi_set_config_and_connect(const char *ssid, const char *pass)
{
    wifi_config_t cfg = {0};
    strlcpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, pass, sizeof(cfg.sta.password));
    if (esp_wifi_set_config(WIFI_IF_STA, &cfg) == ESP_OK) {
        /* The SSID the chip will show once the connection lands */
        portENTER_CRITICAL(&s_ssid_lock);
        strlcpy(s_ssid, ssid, sizeof(s_ssid));
        portEXIT_CRITICAL(&s_ssid_lock);
        esp_wifi_connect();
    }
}

static void wifi_retry_timer_cb(void *arg)
{
    char ssid[33] = {0};
    char pass[65] = {0};
    if (s_connected ||
        wifi_nvs_load(ssid, sizeof(ssid), pass, sizeof(pass)) != ESP_OK || ssid[0] == '\0') {
        return;
    }
    ESP_LOGI(TAG, "Reconnecting to \"%s\"...", ssid);
    wifi_set_config_and_connect(ssid, pass);
}

/*--------------- WiFi / IP event handler ---------------*/

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            /* Auto-connect with stored credentials. STA_START fires whenever
             * the lazy esp-hosted link is brought up for the first time. */
            char ssid[33] = {0};
            char pass[65] = {0};
            if (wifi_nvs_load(ssid, sizeof(ssid), pass, sizeof(pass)) == ESP_OK && ssid[0] != '\0') {
                ESP_LOGI(TAG, "Stored credentials found, auto-connecting to \"%s\"", ssid);
                wifi_set_config_and_connect(ssid, pass);
            } else {
                ESP_LOGI(TAG, "No stored credentials (use 'wifi connect <ssid> <password>')");
            }
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)data;
            s_connected = false;
            s_ip[0] = '\0';
            portENTER_CRITICAL(&s_ssid_lock);
            s_ssid[0] = '\0';
            portEXIT_CRITICAL(&s_ssid_lock);
            xEventGroupSetBits(s_wifi_evt, WIFI_EVT_DISCONNECT);
            ESP_LOGW(TAG, "Disconnected, reason=%d", d->reason);
            /* Retry every 5 s while credentials exist; 'wifi forget' stops it */
            char ssid[33] = {0};
            char pass[65] = {0};
            if (wifi_nvs_load(ssid, sizeof(ssid), pass, sizeof(pass)) == ESP_OK && ssid[0] != '\0') {
                esp_timer_start_once(s_retry_timer, APP_WIFI_RETRY_MS * 1000);
            }
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        esp_ip4addr_ntoa(&e->ip_info.ip, s_ip, sizeof(s_ip));
        s_connected = true;
        xEventGroupSetBits(s_wifi_evt, WIFI_EVT_GOT_IP);
        ESP_LOGI(TAG, "Connected! IP: %s", s_ip);
    }
}

esp_err_t app_wifi_init(void)
{
    if (s_wifi_started) {
        return ESP_OK;   // one-shot: already up (or already attempted)
    }
    s_wifi_started = true;

    /* Lazy WiFi bring-up: the esp-hosted SDIO link to the on-board C6 is
     * NOT started at boot (CONFIG_ESP_HOSTED_AUTO_CALL_INIT_BEFORE_APP_MAIN=n).
     * It comes up on first use (WiFi page entry, 'wifi' console command, or
     * the BLE page) via app_hosted_ensure_link(), so boot-time SD card
     * enumeration runs without SDIO traffic on the shared SDMMC controller. */
    if (app_hosted_ensure_link() != ESP_OK) {
        ESP_LOGE(TAG, "esp-hosted SDIO link bring-up failed");
        return ESP_FAIL;
    }

    /* Standard esp_wifi/netif bring-up (WiFi stack runs remotely on the C6) */
    ESP_LOGI(TAG, "Initializing netif and WiFi STA...");
    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "event loop create failed: %s", esp_err_to_name(ret));
        return ret;
    }
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s (0x%x)",
                 esp_err_to_name(ret), ret);
        return ret;
    }

    /* Event group for connect verdicts ('wifi connect' blocks on it) */
    s_wifi_evt = xEventGroupCreate();

    esp_timer_create_args_t targs = {
        .callback = wifi_retry_timer_cb,
        .name = "wifi_retry",
    };
    ret = esp_timer_create(&targs, &s_retry_timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_create failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Registered before esp_wifi_start so STA_START auto-connect works */
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    ret = esp_wifi_set_mode(WIFI_MODE_STA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_mode failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_wifi_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "WiFi STA started");

    return ESP_OK;
}

/*--------------- boot auto-connect ---------------*/

/* One-shot worker: delay past boot SD enumeration, then connect if NVS
 * holds credentials. PSRAM stack (on-chip SRAM is tight after boot);
 * the task deletes itself afterwards, the static stack stays allocated. */
static StackType_t *s_boot_stack = NULL;
static StaticTask_t s_boot_tcb;

static void wifi_boot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(APP_WIFI_BOOT_DELAY_MS));

    char ssid[33] = {0};
    char pass[65] = {0};
    if (wifi_nvs_load(ssid, sizeof(ssid), pass, sizeof(pass)) != ESP_OK || ssid[0] == '\0') {
        ESP_LOGI(TAG, "No stored credentials — WiFi stays lazy");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Stored credentials found — connecting at boot");
    esp_err_t ret = app_wifi_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Boot WiFi bring-up failed: %s", esp_err_to_name(ret));
    }
    /* STA_START auto-connects with the stored credentials */

    vTaskDelete(NULL);
}

void app_wifi_boot_autoconnect(void)
{
    s_boot_stack = heap_caps_malloc(4 * 1024,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_boot_stack == NULL) {
        ESP_LOGE(TAG, "No PSRAM for boot autoconnect task");
        return;
    }
    TaskHandle_t t = xTaskCreateStatic(wifi_boot_task, "wifi_boot",
                                       4 * 1024 / sizeof(StackType_t),
                                       NULL, 5, s_boot_stack, &s_boot_tcb);
    if (t == NULL) {
        ESP_LOGE(TAG, "Boot autoconnect task create failed");
    }
}

esp_err_t app_wifi_connect(const char *ssid, const char *pass)
{
    esp_err_t ret = app_wifi_init();
    if (ret != ESP_OK) {
        return ret;
    }

    /* Abort any in-flight connection, drain its stale events, then connect */
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(200));
    xEventGroupClearBits(s_wifi_evt, WIFI_EVT_GOT_IP | WIFI_EVT_DISCONNECT);

    wifi_set_config_and_connect(ssid, pass);
    ESP_LOGI(TAG, "Connecting to \"%s\"...", ssid);

    /* Save credentials so the board auto-connects on next WiFi bring-up */
    ret = wifi_nvs_save(ssid, pass);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "NVS save failed: %s", esp_err_to_name(ret));
    }

    EventBits_t bits = xEventGroupWaitBits(s_wifi_evt, WIFI_EVT_GOT_IP | WIFI_EVT_DISCONNECT,
                                           pdTRUE, pdFALSE,
                                           pdMS_TO_TICKS(APP_WIFI_CONN_TIMEOUT_MS));
    if (bits & WIFI_EVT_GOT_IP) {
        return ESP_OK;
    }
    if (bits & WIFI_EVT_DISCONNECT) {
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_ERR_TIMEOUT;
}

esp_err_t app_wifi_forget(void)
{
    /* Erase first: the disconnect event then finds no credentials and
     * does not arm the retry timer */
    esp_err_t ret = wifi_nvs_erase();
    if (ret != ESP_OK) {
        return ret;
    }
    if (s_wifi_started) {
        esp_timer_stop(s_retry_timer);
        esp_wifi_disconnect();
    }
    s_connected = false;
    s_ip[0] = '\0';
    ESP_LOGI(TAG, "WiFi credentials erased");
    return ESP_OK;
}

bool app_wifi_is_connected(void)
{
    return s_connected;
}

void app_wifi_get_ip(char *buf, size_t len)
{
    snprintf(buf, len, "%s", (s_ip[0] != '\0') ? s_ip : "-");
}

void app_wifi_get_ssid(char *buf, size_t len)
{
    portENTER_CRITICAL(&s_ssid_lock);
    strlcpy(buf, s_ssid, len);
    portEXIT_CRITICAL(&s_ssid_lock);
}

#define APP_WIFI_MAX_AP  10

static int s_rssi_cmp(const void *a, const void *b)
{
    const wifi_ap_record_t *ra = a;
    const wifi_ap_record_t *rb = b;
    return rb->rssi - ra->rssi;   // strongest first
}

int app_wifi_scan_sorted(wifi_ap_record_t **records, uint16_t *num)
{
    *records = NULL;
    *num = 0;

    /* Scan twice and merge by BSSID: a single scan often misses APs */
    wifi_ap_record_t all[APP_WIFI_MAX_AP * 2];
    int total = 0;

    for (int pass = 0; pass < 2; pass++) {
        esp_err_t ret = esp_wifi_scan_start(NULL, true);
        if (ret != ESP_OK) {
            printf("Scan start failed: %s\n", esp_err_to_name(ret));
            break;
        }

        uint16_t n = 0;
        esp_wifi_scan_get_ap_num(&n);
        if (n > APP_WIFI_MAX_AP) {
            n = APP_WIFI_MAX_AP;
        }
        if (n == 0) {
            continue;
        }

        wifi_ap_record_t *recs = calloc(n, sizeof(wifi_ap_record_t));
        if (recs == NULL) {
            printf("No memory for scan results\n");
            break;
        }
        esp_wifi_scan_get_ap_records(&n, recs);

        for (int i = 0; i < n && total < (int)(sizeof(all) / sizeof(all[0])); i++) {
            bool dup = false;
            for (int j = 0; j < total; j++) {
                if (memcmp(all[j].bssid, recs[i].bssid, 6) == 0) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                all[total++] = recs[i];
            }
        }
        free(recs);
    }

    if (total == 0) {
        return 0;
    }

    qsort(all, total, sizeof(wifi_ap_record_t), s_rssi_cmp);
    if (total > APP_WIFI_MAX_AP) {
        total = APP_WIFI_MAX_AP;
    }

    wifi_ap_record_t *out = calloc(total, sizeof(wifi_ap_record_t));
    if (out == NULL) {
        printf("No memory for scan results\n");
        return 1;
    }
    memcpy(out, all, total * sizeof(wifi_ap_record_t));

    *records = out;
    *num = total;
    return 0;
}

int app_wifi_scan(void)
{
    wifi_ap_record_t *recs = NULL;
    uint16_t num = 0;
    if (app_wifi_scan_sorted(&recs, &num) != 0) {
        return 1;
    }

    printf("Found %d APs\n", num);
    for (int i = 0; i < num; i++) {
        printf("%2d. %-32s RSSI:%4d CH:%2d %s\n",
               i + 1,
               (char *)recs[i].ssid,
               recs[i].rssi,
               recs[i].primary,
               recs[i].authmode == WIFI_AUTH_OPEN ? "OPEN" : "ENC");
    }
    free(recs);
    return 0;
}
