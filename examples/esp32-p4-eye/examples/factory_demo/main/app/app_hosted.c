/*
 * app_hosted.c - shared esp-hosted SDIO link bring-up (WiFi and BLE)
 *
 * The SDIO link to the on-board C6 carries both the WiFi data path and the
 * Bluetooth HCI path. It is brought up lazily on first use of either
 * feature (WiFi page / 'wifi' command / BLE page / 'ble' command).
 */

#include <stdbool.h>

#include "esp_log.h"
#include "esp_hosted.h"

#include "app_hosted.h"

static const char *TAG = "app_hosted";

static bool s_link_up = false;

esp_err_t app_hosted_ensure_link(void)
{
    if (s_link_up) {
        return ESP_OK;
    }
    /* One-shot: a failed attempt is not retried within this boot.
     * (Matches the WiFi bring-up behaviour; a retry needs a reboot.) */
    s_link_up = true;

    ESP_LOGI(TAG, "Bringing up esp-hosted SDIO link...");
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
