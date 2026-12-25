/*
 * app_ui.h - LVGL UI for the electronic badge demo.
 *
 * Key callbacks must be invoked while the display lock is held; the internal
 * 100 ms poll timer runs inside the LVGL task.
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_UI_KEY_MENU = 0,
    APP_UI_KEY_UP,
    APP_UI_KEY_DOWN,
    APP_UI_KEY_PRESS,
    APP_UI_KEY_KNOB_UP,     /* direction -1: previous / up */
    APP_UI_KEY_KNOB_DOWN,   /* direction +1: next / down */
} app_ui_key_t;

void app_ui_init(void);

void app_ui_on_menu(void);
void app_ui_on_up(void);
void app_ui_on_down(void);
void app_ui_on_wheel_press(void);

/** @param direction +1 = wheel right/clockwise, -1 = wheel left/counter-clockwise */
void app_ui_on_knob(int direction);

/**
 * @brief Queue a key/knob event for execution in the LVGL task.
 * Safe to call from timer/button callbacks (performs no LVGL calls).
 */
bool app_ui_post_key(app_ui_key_t key);

#ifdef __cplusplus
}
#endif
