/*
 * app_control.c - buttons + rotary encoder input for the badge demo.
 *
 * Mapping (same as the P4X-EYE factory demo):
 *   BSP_BUTTON_1  (GPIO3) : MENU
 *   BSP_BUTTON_2  (GPIO4) : UP
 *   BSP_BUTTON_3  (GPIO5) : DOWN
 *   BSP_BUTTON_ED (GPIO2) : wheel press
 *   knob A/B (GPIO48/47)  : wheel rotate
 */

#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "bsp/esp-bsp.h"

#include "app_control.h"
#include "app_ui.h"

static const char *TAG = "app_control";

static button_handle_t s_btns[BSP_BUTTON_NUM];

/* Rotary encoder debounce / step accumulation, same tuning as factory_demo. */
static int     s_knob_step_counter = 0;
static int     s_knob_last_direction = 0;
static int64_t s_knob_last_time_ms = 0;
static const int s_knob_timeout_ms = 500;
static const int s_knob_step_threshold = 3;

static void btn_handler(void *arg, void *data)
{
    (void)arg;
    int button_id = (int)data;
    app_ui_key_t key;

    switch (button_id) {
    case BSP_BUTTON_1:
        key = APP_UI_KEY_MENU;
        break;
    case BSP_BUTTON_2:
        key = APP_UI_KEY_UP;
        break;
    case BSP_BUTTON_3:
        key = APP_UI_KEY_DOWN;
        break;
    case BSP_BUTTON_ED:
        key = APP_UI_KEY_PRESS;
        break;
    default:
        ESP_LOGW(TAG, "Unknown button ID: %d", button_id);
        return;
    }
    /* Runs in the iot_button esp_timer task: only enqueue, no LVGL/BLE work. */
    app_ui_post_key(key);
}

static void handle_knob_rotation(int direction)
{
    int64_t now_ms = esp_timer_get_time() / 1000;

    if (now_ms - s_knob_last_time_ms > s_knob_timeout_ms ||
        s_knob_last_direction == -direction) {
        s_knob_step_counter = 0;
        s_knob_last_direction = direction;
    }

    s_knob_step_counter++;
    s_knob_last_time_ms = now_ms;

    if (s_knob_step_counter >= s_knob_step_threshold) {
        s_knob_step_counter = 0;
        /* Runs in the iot_button esp_timer task: only enqueue. */
        app_ui_post_key(direction > 0 ? APP_UI_KEY_KNOB_DOWN : APP_UI_KEY_KNOB_UP);
    }
}

static void knob_right_cb(void *arg, void *data)
{
    (void)arg;
    (void)data;
    /* Matches factory_demo: rotate right -> previous/up, left -> next/down. */
    handle_knob_rotation(-1);
}

static void knob_left_cb(void *arg, void *data)
{
    (void)arg;
    (void)data;
    handle_knob_rotation(1);
}

esp_err_t app_control_init(void)
{
    ESP_ERROR_CHECK(bsp_iot_button_create(s_btns, NULL, BSP_BUTTON_NUM));

    ESP_ERROR_CHECK(iot_button_register_cb(s_btns[BSP_BUTTON_1], BUTTON_PRESS_DOWN,
                                           btn_handler, (void *)BSP_BUTTON_1));
    ESP_ERROR_CHECK(iot_button_register_cb(s_btns[BSP_BUTTON_2], BUTTON_PRESS_DOWN,
                                           btn_handler, (void *)BSP_BUTTON_2));
    ESP_ERROR_CHECK(iot_button_register_cb(s_btns[BSP_BUTTON_3], BUTTON_PRESS_DOWN,
                                           btn_handler, (void *)BSP_BUTTON_3));
    ESP_ERROR_CHECK(iot_button_register_cb(s_btns[BSP_BUTTON_ED], BUTTON_PRESS_UP,
                                           btn_handler, (void *)BSP_BUTTON_ED));

    ESP_ERROR_CHECK(bsp_knob_init());
    ESP_ERROR_CHECK(bsp_knob_register_cb(KNOB_LEFT, knob_left_cb, NULL));
    ESP_ERROR_CHECK(bsp_knob_register_cb(KNOB_RIGHT, knob_right_cb, NULL));

    ESP_LOGI(TAG, "buttons and encoder initialized");
    return ESP_OK;
}
