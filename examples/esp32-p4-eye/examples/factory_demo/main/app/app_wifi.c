/*
 * app_wifi.c - WiFi over esp-hosted (on-board ESP32-C6 co-processor)
 *
 * Transport: UART (P4 UART1: TX GPIO31 / RX GPIO32, 2-wire),
 * configured via the official ESP32-P4-EYE board profile in esp_hosted Kconfig.
 */

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"

#include "app_wifi.h"

static const char *TAG = "app_wifi";

esp_err_t app_wifi_init(void)
{
    /* The esp-hosted link and the hosted WiFi feature are auto-initialized
     * before app_main (CONFIG_ESP_HOSTED_AUTO_CALL_INIT_BEFORE_APP_MAIN=y,
     * CONFIG_ESP_HOSTED_HOST_AUTO_FEAT_INIT=y). Here we only need the
     * standard esp_wifi/netif bring-up. */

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
        ESP_LOGE(TAG, "esp_wifi_init failed: %s (0x%x) — is the C6 running hosted CP firmware?",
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

int app_wifi_scan(void)
{
    esp_err_t ret = esp_wifi_scan_start(NULL, true);
    if (ret != ESP_OK) {
        printf("Scan start failed: %s\n", esp_err_to_name(ret));
        return 1;
    }

    uint16_t num = 0;
    esp_wifi_scan_get_ap_num(&num);
    printf("Found %d APs\n", num);
    if (num == 0) {
        return 0;
    }

    wifi_ap_record_t *recs = calloc(num, sizeof(wifi_ap_record_t));
    if (recs == NULL) {
        printf("No memory for scan results\n");
        return 1;
    }

    esp_wifi_scan_get_ap_records(&num, recs);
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
