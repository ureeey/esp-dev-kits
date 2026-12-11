/*
 * app_wifi.c - WiFi over esp-hosted (on-board ESP32-C6 co-processor)
 *
 * Transport: SDIO 4-bit (CMD=27 CLK=28 D0=29 D1=30 D2=31 D3=32, RST=9),
 * configured via the official ESP32-P4-EYE board profile in esp_hosted Kconfig.
 */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_hosted.h"

#include "app_wifi.h"

static const char *TAG = "app_wifi";

static bool s_wifi_started = false;

esp_err_t app_wifi_init(void)
{
    if (s_wifi_started) {
        return ESP_OK;   // one-shot: already up (or already attempted)
    }
    s_wifi_started = true;

    /* Lazy WiFi bring-up: the esp-hosted SDIO link to the on-board C6 is
     * NOT started at boot (CONFIG_ESP_HOSTED_AUTO_CALL_INIT_BEFORE_APP_MAIN=n).
     * It comes up here, on first use (WiFi page entry or 'wifi' console
     * command), so boot-time SD card enumeration runs without SDIO traffic
     * on the shared SDMMC controller. */

    ESP_LOGI(TAG, "Bringing up esp-hosted SDIO link...");
    if (esp_hosted_init() != 0) {
        ESP_LOGE(TAG, "esp_hosted_init failed — is the C6 running hosted CP firmware?");
        return ESP_FAIL;
    }
    if (esp_hosted_connect_to_slave() != 0) {
        ESP_LOGE(TAG, "esp_hosted_connect_to_slave failed (SDIO handshake timed out)");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "esp-hosted SDIO link up");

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
