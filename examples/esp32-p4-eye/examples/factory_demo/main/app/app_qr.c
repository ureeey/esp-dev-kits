/*
 * app_qr.c - QR code decode branch task (WiFi config)
 *
 * Branch of the image_capture router, active only while armed and not
 * recording. Flow per frame:
 *   1. PPA SRM converts the full-frame YUV420 (O_UYY_E_VYY) to a 768x432
 *      RGB565 PSRAM buffer (~30ms) — the camera frame is released right
 *      after this, so quirc's slow decode never blocks the buffer pool.
 *   2. quirc decodes on the QR module's own buffer (60-100ms, offline).
 *   3. Payload is printed to the serial console.
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "driver/ppa.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "quirc.h"

#include "app_qr.h"

static const char *TAG = "app_qr";

#define QR_OUT_W 768
#define QR_OUT_H 432
#define QR_TASK_STACK_SIZE (8 * 1024)
#define QR_TASK_PRIORITY    4
#define QR_TASK_CORE        1   /* recording is disabled while QR runs, so
                                 * core1 (encode's core) is idle */

static bool s_armed = false;

/* Latest-frame-wins slot, guarded against image_capture's push */
static app_frame_t *s_slot = NULL;
static portMUX_TYPE s_slot_lock = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t s_task = NULL;
static StackType_t *s_stack = NULL;      /* PSRAM static stack */
static StaticTask_t s_tcb;

static ppa_client_handle_t s_ppa_client = NULL;
static uint8_t *s_qr_rgb565 = NULL;      /* PSRAM, QR module's own buffer */
static struct quirc *s_quirc = NULL;
static ppa_srm_oper_config_t s_qr_srm;   /* static: keeps the task stack small */

/*--------------- lazy init ---------------*/

static void qr_task(void *arg);

static esp_err_t qr_lazy_init(void)
{
    if (s_quirc != NULL) {
        return ESP_OK;
    }

    ppa_client_config_t ppa_cfg = {
        .oper_type = PPA_OPERATION_SRM,
    };
    esp_err_t ret = ppa_register_client(&ppa_cfg, &s_ppa_client);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PPA client register failed: 0x%x", ret);
        return ret;
    }

    s_qr_rgb565 = heap_caps_aligned_alloc(64, QR_OUT_W * QR_OUT_H * 2, MALLOC_CAP_SPIRAM);
    if (s_qr_rgb565 == NULL) {
        ESP_LOGE(TAG, "No PSRAM for QR output buffer");
        return ESP_ERR_NO_MEM;
    }

    s_quirc = quirc_new();
    if (s_quirc == NULL || quirc_resize(s_quirc, QR_OUT_W, QR_OUT_H) < 0) {
        ESP_LOGE(TAG, "quirc init failed");
        return ESP_FAIL;
    }

    s_stack = heap_caps_malloc(QR_TASK_STACK_SIZE, MALLOC_CAP_SPIRAM);
    if (s_stack == NULL) {
        ESP_LOGE(TAG, "No PSRAM for QR task stack");
        return ESP_ERR_NO_MEM;
    }

    s_task = xTaskCreateStaticPinnedToCore(qr_task, "qr_decode",
                                           QR_TASK_STACK_SIZE / sizeof(StackType_t),
                                           NULL, QR_TASK_PRIORITY, s_stack, &s_tcb,
                                           QR_TASK_CORE);
    if (s_task == NULL) {
        ESP_LOGE(TAG, "QR task create failed");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "qr_decode task started (core%d prio%d)", QR_TASK_CORE, QR_TASK_PRIORITY);
    return ESP_OK;
}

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

void app_qr_push(app_frame_t *f)
{
    if (s_task == NULL || f == NULL) {
        return;
    }

    app_frame_t *old = NULL;
    portENTER_CRITICAL(&s_slot_lock);
    old = s_slot;
    s_slot = f;
    portEXIT_CRITICAL(&s_slot_lock);

    /* Superseded frame was never decoded; drop its QR reference */
    if (old != NULL) {
        app_frame_release(old);
    }
    xTaskNotifyGive(s_task);
}

/*--------------- decode ---------------*/

static void decode_frame(app_frame_t *f)
{
    int64_t t0 = esp_timer_get_time();

    /* PPA: full-frame YUV420 -> 768x432 RGB565 into the QR module's buffer */
    memset(&s_qr_srm, 0, sizeof(s_qr_srm));
    s_qr_srm.in.buffer = f->buf;
    s_qr_srm.in.pic_w = f->w;
    s_qr_srm.in.pic_h = f->h;
    s_qr_srm.in.block_w = f->w;
    s_qr_srm.in.block_h = f->h;
    s_qr_srm.in.srm_cm = PPA_SRM_COLOR_MODE_YUV420;
    s_qr_srm.in.yuv_range = PPA_COLOR_RANGE_FULL;
    s_qr_srm.in.yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601;
    s_qr_srm.out.buffer = s_qr_rgb565;
    s_qr_srm.out.buffer_size = QR_OUT_W * QR_OUT_H * 2;
    s_qr_srm.out.pic_w = QR_OUT_W;
    s_qr_srm.out.pic_h = QR_OUT_H;
    s_qr_srm.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    s_qr_srm.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    s_qr_srm.scale_x = (float)QR_OUT_W / f->w;
    s_qr_srm.scale_y = (float)QR_OUT_H / f->h;
    s_qr_srm.mode = PPA_TRANS_MODE_BLOCKING;

    esp_err_t ret = ppa_do_scale_rotate_mirror(s_ppa_client, &s_qr_srm);
    int64_t t1 = esp_timer_get_time();

    /* Release the camera frame immediately: the slow part (quirc) works on
     * the QR module's own PSRAM buffer and must not hold up the pool. */
    app_frame_release(f);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PPA SRM failed: 0x%x", ret);
        return;
    }

    /* RGB565 -> grayscale (green channel) directly into the quirc buffer */
    uint8_t *gray = quirc_begin(s_quirc, NULL, NULL);
    const uint16_t *rgb = (const uint16_t *)s_qr_rgb565;
    for (int i = 0; i < QR_OUT_W * QR_OUT_H; i++) {
        gray[i] = ((rgb[i] >> 5) & 0x3F) << 2;
    }
    quirc_end(s_quirc);
    int64_t t2 = esp_timer_get_time();

    int count = quirc_count(s_quirc);
    printf("QR: found %d code(s) [ppa %lld ms, gray %lld ms, quirc %lld ms]\n",
           count, (t1 - t0) / 1000, (t2 - t1) / 1000, (esp_timer_get_time() - t2) / 1000);

    for (int i = 0; i < count; i++) {
        struct quirc_code code;
        struct quirc_data data;
        quirc_extract(s_quirc, i, &code);
        quirc_decode_error_t err = quirc_decode(&code, &data);
        if (err == QUIRC_SUCCESS) {
            printf("QR[%d] version=%d payload=\"%s\"\n", i, data.version, data.payload);
        } else {
            printf("QR[%d] decode failed: %s\n", i, quirc_strerror(err));
        }
    }
    if (count == 0) {
        printf("QR: nothing detected — make the code fill a large part of the frame\n");
    }
}

/*--------------- task ---------------*/

static void qr_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        app_frame_t *f;
        while ((f = take_slot()) != NULL) {
            decode_frame(f);
        }
    }
}

/*--------------- public API ---------------*/

void app_qr_trigger_once(void)
{
    if (qr_lazy_init() != ESP_OK) {
        ESP_LOGE(TAG, "QR init failed, not armed");
        return;
    }
    s_armed = true;
}

bool app_qr_is_armed(void)
{
    return s_armed;
}
