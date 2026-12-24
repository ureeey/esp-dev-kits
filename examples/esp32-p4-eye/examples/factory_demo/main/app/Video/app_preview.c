/*
 * app_preview.c - LCD preview branch task (latest-frame-wins)
 *
 * Owns the LCD display path: PPA SRM (YUV420 O_UYY_E_VYY -> RGB565),
 * RGB565 byte swap, lv_canvas + lv_refr_now under bsp_display_lock.
 * Runs on core0 at priority 4, below image_capture (6).
 *
 * Double (ping-pong) PSRAM canvases: PPA + byte swap run OUTSIDE the
 * display lock into the back canvas while LVGL keeps reading the stable
 * front canvas (e.g. the 1 Hz partial redraws of the recording timer /
 * fps chip over the preview). Only the pointer swap + full-screen
 * lv_refr_now happen under bsp_display_lock. Without this, a partial
 * LVGL redraw could sample the canvas while PPA was rewriting it,
 * producing a ~1 Hz local glitch in the top-right / bottom overlay areas.
 */

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_cache_private.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/esp-bsp.h"

#include "ui_extra.h"
#include "app_frame.h"
#include "app_preview.h"
#include "app_video_utils.h"

static const char *TAG = "app_preview";

#define PREVIEW_TASK_STACK_SIZE   (6 * 1024)
#define PREVIEW_TASK_PRIORITY     4
#define PREVIEW_TASK_CORE         0

#define ALIGN_UP(num, align)      (((num) + ((align) - 1)) & ~((align) - 1))

/* Latest-frame-wins slot, guarded against image_capture's push */
static app_frame_t *s_slot = NULL;
static portMUX_TYPE s_slot_lock = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t s_task = NULL;
static StackType_t *s_stack = NULL;      /* PSRAM static stack */
static StaticTask_t s_tcb;
static uint8_t *s_canvas[2] = {NULL, NULL}; /* ping-pong PSRAM canvases (240x240 RGB565) */
static int s_visible = 0;                   /* index of the canvas attached to ui_PanelCanvas */
static size_t s_cache_line = 64;
static ppa_srm_rotation_angle_t s_rotation = PPA_SRM_ROTATION_ANGLE_0;

/*--------------- slot protocol ---------------*/

static app_frame_t *take_slot(void)
{
    app_frame_t *f = NULL;
    portENTER_CRITICAL(&s_slot_lock);
    f = s_slot;
    s_slot = NULL;
    portEXIT_CRITICAL(&s_slot_lock);
    return f;
}

void app_preview_push(app_frame_t *f)
{
    if (s_task == NULL || f == NULL) {
        return;
    }

    app_frame_t *old = NULL;
    portENTER_CRITICAL(&s_slot_lock);
    old = s_slot;
    s_slot = f;
    portEXIT_CRITICAL(&s_slot_lock);

    /* The displaced frame was never shown; its preview reference is dropped */
    if (old != NULL) {
        app_frame_release(old);
    }
    xTaskNotifyGive(s_task);
}

/*--------------- frame processing ---------------*/

static void process_frame(app_frame_t *f)
{
    int64_t t0 = esp_timer_get_time();

    /* Write the new frame into the back canvas; LVGL keeps reading the
     * front canvas (never written while it is visible). */
    int write_idx = (s_visible == 0) ? 1 : 0;
    uint8_t *back = s_canvas[write_idx];

    esp_err_t ret = app_image_process_video_frame(
        f->buf, f->w, f->h,
        s_rotation,
        back,
        ALIGN_UP(BSP_LCD_H_RES * BSP_LCD_V_RES * 2, s_cache_line));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PPA preview failed: 0x%x", ret);
        app_frame_release(f);
        return;
    }
    int64_t t1 = esp_timer_get_time();

    swap_rgb565_bytes((uint16_t *)back, BSP_LCD_H_RES * BSP_LCD_V_RES);
    int64_t t2 = esp_timer_get_time();

    bsp_display_lock(0);
    s_visible = write_idx;
    lv_canvas_set_buffer(ui_PanelCanvas, back, BSP_LCD_H_RES, BSP_LCD_V_RES, LV_IMG_CF_TRUE_COLOR);
    lv_refr_now(NULL);
    bsp_display_unlock();
    int64_t t3 = esp_timer_get_time();

    app_frame_release(f);

    static uint32_t s_timing_cnt = 0;
    if (++s_timing_cnt % 30 == 0) {
        ESP_LOGV(TAG, "frame timing: ppa=%lld swap=%lld disp=%lld ms",
                 (t1 - t0) / 1000, (t2 - t1) / 1000, (t3 - t2) / 1000);
    }
}

/*--------------- task ---------------*/

static void preview_task(void *arg)
{
    for (;;) {
        /* Block until image_capture pushes a frame (notify counter = pushes;
         * pushes during processing are remembered and re-checked below) */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        app_frame_t *f;
        while ((f = take_slot()) != NULL) {
            process_frame(f);
        }
    }
}

/*--------------- public API ---------------*/

void app_preview_set_rotation(ppa_srm_rotation_angle_t rotation)
{
    s_rotation = rotation;
}

esp_err_t app_preview_init(void)
{
    if (s_task != NULL) {
        return ESP_OK;
    }

    esp_err_t ret = esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &s_cache_line);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "cache alignment query failed: 0x%x", ret);
        return ret;
    }

    for (int i = 0; i < 2; i++) {
        s_canvas[i] = heap_caps_aligned_calloc(s_cache_line, 1,
                                               BSP_LCD_H_RES * BSP_LCD_V_RES * 2,
                                               MALLOC_CAP_SPIRAM);
        if (s_canvas[i] == NULL) {
            ESP_LOGE(TAG, "no PSRAM for preview canvas %d", i);
            if (s_canvas[0] != NULL) {
                heap_caps_free(s_canvas[0]);
                s_canvas[0] = NULL;
            }
            return ESP_ERR_NO_MEM;
        }
    }

    /* New task stacks must live in PSRAM (internal RAM is tight) */
    s_stack = heap_caps_malloc(PREVIEW_TASK_STACK_SIZE, MALLOC_CAP_SPIRAM);
    if (s_stack == NULL) {
        ESP_LOGE(TAG, "no PSRAM for preview task stack");
        for (int i = 0; i < 2; i++) {
            heap_caps_free(s_canvas[i]);
            s_canvas[i] = NULL;
        }
        return ESP_ERR_NO_MEM;
    }

    s_task = xTaskCreateStaticPinnedToCore(preview_task, "preview",
                                           PREVIEW_TASK_STACK_SIZE / sizeof(StackType_t),
                                           NULL, PREVIEW_TASK_PRIORITY, s_stack, &s_tcb,
                                           PREVIEW_TASK_CORE);
    if (s_task == NULL) {
        ESP_LOGE(TAG, "preview task create failed");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "preview task started (core%d prio%d, PSRAM stack)",
             PREVIEW_TASK_CORE, PREVIEW_TASK_PRIORITY);
    return ESP_OK;
}
