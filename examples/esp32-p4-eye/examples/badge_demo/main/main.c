/*
 * Electronic badge demo (ESP32-P4X-EYE)
 *
 * Uses only the LCD, buttons/rotary encoder, BLE (C6 over esp-hosted) and NVS.
 * No camera, SD card, WiFi, audio or temperature sensor is initialized.
 */

#include <stdio.h>

#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "bsp/esp-bsp.h"

#include "app_batt.h"
#include "app_ble_ctrl.h"
#include "app_console.h"
#include "app_control.h"
#include "app_ui.h"

static const char *TAG = "main";

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "poweron";
    case ESP_RST_EXT:      return "ext";
    case ESP_RST_SW:       return "sw";
    case ESP_RST_PANIC:    return "panic";
    case ESP_RST_INT_WDT:  return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT:      return "wdt";
    case ESP_RST_DEEPSLEEP:return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO:     return "sdio";
    case ESP_RST_USB:      return "usb";
    case ESP_RST_JTAG:     return "jtag";
    case ESP_RST_EFUSE:    return "efuse";
    case ESP_RST_PWR_GLITCH:return "power_glitch";
    case ESP_RST_CPU_LOCKUP:return "cpu_lockup";
    default:               return "unknown";
    }
}

void app_main(void)
{
    esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "Reset reason: %s (%d)", reset_reason_str(rr), (int)rr);

    ESP_LOGI(TAG, "Initialize NVS");
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Initialize battery voltage monitor (GPIO49 / ADC2_CH0)");
    ESP_ERROR_CHECK(app_batt_init());

    ESP_LOGI(TAG, "Initialize display");
    bsp_display_cfg_t disp_cfg = {
        .lvgl_port_cfg = {
            .task_priority = CONFIG_BSP_DISPLAY_LVGL_TASK_PRIORITY,
            .task_stack = 8192,
            .task_affinity = 0,
            .task_max_sleep_ms = CONFIG_BSP_DISPLAY_LVGL_MAX_SLEEP,
            .timer_period_ms = CONFIG_BSP_DISPLAY_LVGL_TICK,
        },
        .buffer_size = BSP_LCD_DRAW_BUFF_SIZE,
        .double_buffer = BSP_LCD_DRAW_BUFF_DOUBLE,
        .flags = {
            .buff_dma = false,
            .buff_spiram = true,
        },
    };
    lv_disp_t *disp = bsp_display_start_with_config(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "bsp_display_start_with_config failed");
        return;
    }

    bsp_display_lock(0);
    app_ui_init();
    bsp_display_unlock();

    ESP_LOGI(TAG, "Initialize BLE control");
    ESP_ERROR_CHECK(app_ble_ctrl_init());

    ESP_LOGI(TAG, "Initialize buttons and encoder");
    ESP_ERROR_CHECK(app_control_init());

    ESP_LOGI(TAG, "Initialize serial console");
    ESP_ERROR_CHECK(app_console_init());

    bsp_display_backlight_on();
    ESP_LOGI(TAG, "Electronic badge demo ready");
}
