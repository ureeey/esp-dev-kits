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
#include "app_video_record.h"
#include "app_qr.h"
#include "app_storage.h"
#include "app_qma6100.h"
#include "app_console.h"
#include "esp_heap_caps.h"
#include "app_wifi.h"
#include "app_temp.h"
#include "app_batt.h"

static const char *TAG = "main";

/* Boot-time log filter: while s_boot_log_quiet is set, D/V-level log lines
 * reaching the log vprintf hook are dropped. This silences components that
 * raise their own tag during boot (esp_video's ISP forces DEBUG at pipeline
 * init; its init-time prints happen synchronously inside esp_video_init, so
 * an app-side level reset cannot catch them). CONFIG_LOG_MAXIMUM_LEVEL stays
 * VERBOSE, so on-demand runtime debugging (log_level <tag> D/V) still works
 * once the filter is removed at the end of app_main. */
static vprintf_like_t s_orig_vprintf = NULL;
static bool s_boot_log_quiet = true;

static int boot_log_filter(const char *fmt, va_list args)
{
    /* D/V formats carry no ANSI color prefix: they start with "D (" / "V (" */
    if (s_boot_log_quiet && fmt != NULL &&
        (fmt[0] == 'D' || fmt[0] == 'V') && fmt[1] == ' ') {
        return 0;
    }
    return s_orig_vprintf(fmt, args);
}

/* Boot reservation verdicts (set in app_main, logged at its end) */
static esp_err_t s_reserve_ret = ESP_FAIL;
static esp_err_t s_pcm_reserve_ret = ESP_FAIL;
static esp_err_t s_qr_reserve_ret = ESP_FAIL;

void app_main(void)
{
    /* Suppress D/V-level boot logs until the sweep at the end of app_main */
    s_orig_vprintf = esp_log_set_vprintf(boot_log_filter);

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

    /* Boot-time SRAM reservation (pre-allocation strategy): pin the H264
     * encoder (138KB internal reference band), the PCM encoder and the QR
     * pipeline into the heap NOW, before the WiFi boot bring-up task
     * allocates its stacks (it waits for the boot SD enumeration to
     * settle). The budget log at the end of app_main then tells at boot
     * whether the full feature set fits — recording start/stop never
     * moves big blocks. */
    s_reserve_ret = app_video_record_boot_reserve();
    s_pcm_reserve_ret = app_video_record_boot_reserve_audio();
    s_qr_reserve_ret = app_qr_boot_init();

    // Boot WiFi bring-up: a worker waits for the boot SD enumeration to
    // settle (shared SDMMC controller), then ALWAYS brings up the WiFi
    // stack (+ the web file server started with it): NVS credentials if
    // present, else a built-in default AP — see app_wifi.c.
    app_wifi_boot_autoconnect();

    // Turn on the display backlight
    bsp_display_backlight_on();

    // Initialize the application control module
    ESP_LOGI(TAG, "Initialize the application control module");
    ESP_ERROR_CHECK(app_control_init());

    // Initialize the video streaming application
    ESP_LOGI(TAG, "Initialize the video streaming application");
    ESP_ERROR_CHECK(app_video_stream_init(i2c_handle));

    // Initialize the MAX6675 temperature sensor module (SPI3 + power GPIO)
    ESP_LOGI(TAG, "Initialize the temperature sensor (MAX6675)");
    ESP_ERROR_CHECK(app_temp_init());

    // Initialize the battery voltage monitor (ADC2 channel 0 = GPIO49)
    ESP_LOGI(TAG, "Initialize the battery voltage monitor (GPIO49 / ADC2_CH0)");
    ESP_ERROR_CHECK(app_batt_init());

    // Initialize the serial console
    ESP_LOGI(TAG, "Initialize the serial console");
    ESP_ERROR_CHECK(app_console_init());

    /* Log policy: max level is VERBOSE (so V logs exist for on-demand
     * debugging), but EVERY tag defaults to INFO at runtime. Components that
     * raised their own tags during boot (e.g. esp_video's ISP) are swept
     * back down here. */
    esp_log_level_set("*", ESP_LOG_INFO);

    /* Boot is over: restore the default log output (D/V reachable again
     * on demand via 'log_level <tag> D/V') */
    s_boot_log_quiet = false;
    esp_log_set_vprintf(s_orig_vprintf);

    /* Boot-time SRAM settlement: printed after every subsystem initialized
     * (WiFi + web server come up right after, logged by app_wifi). */
    ESP_LOGI(TAG, "SRAM budget: internal free=%d largest=%d | H264=%s PCM=%s QR=%s",
             (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (s_reserve_ret == ESP_OK) ? "OK" : "FAIL",
             (s_pcm_reserve_ret == ESP_OK) ? "OK" : "FAIL",
             (s_qr_reserve_ret == ESP_OK) ? "OK" : "FAIL");

    ESP_LOGI(TAG, "Application initialization completed");
}