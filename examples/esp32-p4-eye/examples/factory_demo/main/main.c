/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "bsp/esp-bsp.h"

#include "ui_extra.h"

#include "app_control.h"
#include "app_video_stream.h"
#include "app_storage.h"
#include "app_qma6100.h"
#include "app_console.h"
#include "app_wifi.h"

static const char *TAG = "main";

void app_main(void)
{
    // Initialize NVS
    ESP_LOGI(TAG, "Initialize NVS");
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize the flashlight
    ESP_LOGI(TAG, "Initialize the flashlight");
    ESP_ERROR_CHECK(bsp_flashlight_init());

    // Initialize the I2C first (needed for QMA6100)
    ESP_LOGI(TAG, "Initialize the I2C");
    i2c_master_bus_handle_t i2c_handle;
    ESP_ERROR_CHECK(bsp_i2c_init());
    bsp_get_i2c_bus_handle(&i2c_handle);

    // Initialize the display
    ESP_LOGI(TAG, "Initialize the display");
    bsp_display_start();

    bsp_display_lock(0);
    ui_extra_init();
    bsp_display_unlock();

    // Initialize the QMA6100 IMU sensor with integrated display auto-rotation
    ESP_LOGI(TAG, "Initialize the QMA6100 IMU sensor with display auto-rotation");
    ret = app_qma6100_init(i2c_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize QMA6100: %s", esp_err_to_name(ret));
        return;
    }

    // Initialize the storage
    ESP_LOGI(TAG, "Initialize the storage");
    ESP_ERROR_CHECK(app_storage_init());

    // Turn on the display backlight
    bsp_display_backlight_on();

    // Initialize the application control module
    ESP_LOGI(TAG, "Initialize the application control module");
    ESP_ERROR_CHECK(app_control_init());

    // Initialize the video streaming application
    ESP_LOGI(TAG, "Initialize the video streaming application");
    ESP_ERROR_CHECK(app_video_stream_init(i2c_handle));

    // Initialize the serial console
    ESP_LOGI(TAG, "Initialize the serial console");
    ESP_ERROR_CHECK(app_console_init());

    // WiFi is NOT started at boot: the esp-hosted SDIO link to the C6 is
    // brought up lazily on the first entry to the WiFi page (or the first
    // 'wifi' console command) — see app_wifi_init(). This keeps SDIO off
    // the shared SDMMC controller during boot-time SD card enumeration.

    /* Log policy: max level is VERBOSE (so V logs exist for on-demand
     * debugging), but EVERY tag defaults to INFO at runtime. Components that
     * raised their own tags during boot (e.g. esp_video's ISP) are swept
     * back down here. */
    esp_log_level_set("*", ESP_LOG_INFO);

    ESP_LOGI(TAG, "Application initialization completed");
}