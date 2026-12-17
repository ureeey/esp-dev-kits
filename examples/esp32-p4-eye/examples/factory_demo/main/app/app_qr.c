/*
 * app_qr.c - QR code decode branch task (WiFi config)
 *
 * Branch of the image_capture router, active only while armed and not
 * recording. Flow per frame:
 *   1. PPA SRM converts the full-frame YUV420 (O_UYY_E_VYY) to a 768x432
 *      RGB565 PSRAM buffer (~30ms) — the camera frame is released right
 *      after this, so quirc's slow decode never blocks the buffer pool.
 *   2. quirc decodes on the QR module's own buffer (60-100ms, offline).
 *   3. Results are reported through the result callback (registered by
 *      the Set WIFI page or by the console 'qr' command).
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_private/esp_cache_private.h"
#include "driver/ppa.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "quirc.h"

#include "ui_extra.h"
#include "app_video_record.h"
#include "app_wifi.h"
#include "app_qr.h"

static const char *TAG = "app_qr";

#define QR_OUT_W 768
#define QR_OUT_H 432
/* 24KB: quirc_decode() has a local uint8_t data[QUIRC_MAX_PAYLOAD] (8.9KB)
 * plus the ECC call chain — an 8KB stack overflows only when a code is
 * actually found (the deep path never ran with 0 grids, which is why the
 * crash appeared at the first successful detection). */
#define QR_TASK_STACK_SIZE (24 * 1024)
#define QR_TASK_PRIORITY    4
#define QR_TASK_CORE        1   /* recording is disabled while QR runs, so
                                 * core1 (encode's core) is idle */

static bool s_armed = false;
static int64_t s_last_print_us = 0;
static bool s_dump_pending = false;
static bool s_dump_gray_pending = false;

/* Result callback (registered by the Set WIFI page or the console 'qr'
 * command; last registration wins). Called from the qr task only. */
static app_qr_result_cb_t s_result_cb = NULL;
static void *s_result_cb_ctx = NULL;

/* gray image stats (min/max/mean) of the last decode, for diagnostics */
static uint32_t s_gray_min = 0, s_gray_max = 0;
static uint64_t s_gray_sum = 0;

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
static void qr_report(app_qr_event_t evt, const char *detail);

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

    /* PPA requires the out buffer aligned to the PSRAM cache line size
     * (128 bytes on P4 — a 64-byte alignment is NOT enough) */
    size_t cache_align = 64;
    esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &cache_align);
    s_qr_rgb565 = heap_caps_aligned_alloc(cache_align, QR_OUT_W * QR_OUT_H * 2, MALLOC_CAP_SPIRAM);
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

/* Parse the standard WiFi config QR payload: WIFI:T:<auth>;S:<ssid>;P:<pass>;;
 * Fields may appear in any order; values support \-escapes (\; \: \, \\) */
static bool wifi_payload_parse(const char *payload,
                               char *ssid, size_t ssid_len,
                               char *pass, size_t pass_len)
{
    if (strncmp(payload, "WIFI:", 5) != 0) {
        return false;
    }
    ssid[0] = '\0';
    pass[0] = '\0';

    const char *p = payload + 5;
    while (*p != '\0') {
        if (p[1] == ':' && strchr("TSPH", p[0]) != NULL) {
            char kind = p[0];
            p += 2;
            char *dst = (kind == 'S') ? ssid : (kind == 'P') ? pass : NULL;
            size_t cap = (kind == 'S') ? ssid_len - 1 : pass_len - 1;
            size_t n = 0;
            while (*p != '\0' && *p != ';') {
                if (*p == '\\' && p[1] != '\0') {
                    p++;          /* unescape the next char */
                }
                if (dst != NULL && n < cap) {
                    dst[n++] = *p;
                }
                p++;
            }
            if (dst != NULL) {
                dst[n] = '\0';
            }
        }
        if (*p == ';') {
            if (p[1] == ';') {
                break;            /* ";;" terminates the payload */
            }
            p++;
        } else if (*p != '\0') {
            p++;
        }
    }
    return ssid[0] != '\0';
}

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

    /* Diagnostic dump, stage 1 — must run BEFORE app_frame_release(): the
     * camera buffer is recycled after the release and the sensor rewrites
     * it, so the pre-PPA data would be gone. */
    if (s_dump_pending) {
        s_dump_pending = false;
        s_dump_gray_pending = true;

        FILE *fp = fopen("/sdcard/qr_pre.yuv420", "wb");
        if (fp) {
            fwrite(f->buf, 1, f->w * f->h * 3 / 2, fp);
            fclose(fp);
            printf("QR: dumped camera frame (pre-PPA) to /sdcard/qr_pre.yuv420\n");
        } else {
            printf("QR: pre dump failed — SD card mounted?\n");
        }

        fp = fopen("/sdcard/qr_post.rgb565", "wb");
        if (fp) {
            fwrite(s_qr_rgb565, 1, QR_OUT_W * QR_OUT_H * 2, fp);
            fclose(fp);
            printf("QR: dumped PPA output to /sdcard/qr_post.rgb565\n");
        }
    }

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
    uint32_t gmin = 255, gmax = 0;
    uint64_t gsum = 0;
    for (int i = 0; i < QR_OUT_W * QR_OUT_H; i++) {
        uint8_t g = ((rgb[i] >> 5) & 0x3F) << 2;
        gray[i] = g;
        if (g < gmin) gmin = g;
        if (g > gmax) gmax = g;
        gsum += g;
    }
    /* Diagnostic dump, stage 2 — MUST run BEFORE quirc_end(): this quirc
     * port aliases q->pixels to q->image (QUIRC_PIXEL_ALIAS_IMAGE=1) and
     * quirc_end() overwrites the image in place with the binarized region
     * map — dumping after would capture that map, not the input image. */
    if (s_dump_gray_pending) {
        s_dump_gray_pending = false;
        FILE *fp = fopen("/sdcard/qr_gray.pgm", "wb");
        if (fp) {
            fprintf(fp, "P5\n%d %d\n255\n", QR_OUT_W, QR_OUT_H);
            fwrite(gray, 1, QR_OUT_W * QR_OUT_H, fp);
            fclose(fp);
            printf("QR: dumped gray image (quirc input) to /sdcard/qr_gray.pgm\n");
        }
    }

    quirc_end(s_quirc);
    s_gray_min = gmin;
    s_gray_max = gmax;
    s_gray_sum = gsum;
    int64_t t2 = esp_timer_get_time();

    int count = quirc_count(s_quirc);

    /* Inverted (white-on-black) QR codes are common (dark-mode generator
     * apps). quirc only finds black-on-white, so retry with the image
     * inverted. quirc_end() destroyed q->image in place (pixels alias the
     * image buffer in this port), so the image must be RE-FILLED first. */
    if (count == 0) {
        gray = quirc_begin(s_quirc, NULL, NULL);
        for (int i = 0; i < QR_OUT_W * QR_OUT_H; i++) {
            gray[i] = (uint8_t)(255 - (((rgb[i] >> 5) & 0x3F) << 2));
        }
        quirc_end(s_quirc);
        count = quirc_count(s_quirc);
    }

    /* While aiming, throttle the not-found / decode-failed chatter to ~1Hz
     * (the UI shows a static "Scanning..." state meanwhile) */
    static char s_report_buf[192];
    bool may_report = (esp_timer_get_time() - s_last_print_us) > 1000000;

    /* quirc_code (~3.9KB bitmap) + quirc_data (~8.9KB payload buffer) as
     * stack locals would blow even a 16KB task stack — the compiler frames
     * the whole function at entry. Static is safe: single-threaded task,
     * one decode at a time. */
    static struct quirc_code s_code;
    static struct quirc_data s_data;

    if (count == 0) {
        if (may_report) {
            s_last_print_us = esp_timer_get_time();
            snprintf(s_report_buf, sizeof(s_report_buf),
                     "nothing detected — make the code fill a large part of "
                     "the frame [ppa %lld ms, gray %lld ms, quirc %lld ms] "
                     "gray min=%lu max=%lu mean=%llu",
                     (t1 - t0) / 1000, (t2 - t1) / 1000,
                     (esp_timer_get_time() - t2) / 1000,
                     (unsigned long)s_gray_min, (unsigned long)s_gray_max,
                     s_gray_sum / (QR_OUT_W * QR_OUT_H));
            qr_report(APP_QR_EVT_SCANNING, s_report_buf);
        }
        return;
    }

    for (int i = 0; i < count; i++) {
        quirc_extract(s_quirc, i, &s_code);
        quirc_decode_error_t err = quirc_decode(&s_code, &s_data);
        if (err != QUIRC_SUCCESS) {
            if (may_report) {
                s_last_print_us = esp_timer_get_time();
                snprintf(s_report_buf, sizeof(s_report_buf),
                         "decode failed: %s", quirc_strerror(err));
                qr_report(APP_QR_EVT_SCANNING, s_report_buf);
            }
            continue;
        }

        /* Decoded a payload (any code — not necessarily WiFi config) */
        qr_report(APP_QR_EVT_FOUND, (const char *)s_data.payload);

        /* WiFi config QR: parse and connect (same path as the 'wifi
         * connect' console command — NVS + auto-connect) */
        char ssid[33] = {0};
        char pass[65] = {0};
        if (!wifi_payload_parse((const char *)s_data.payload,
                                ssid, sizeof(ssid), pass, sizeof(pass))) {
            continue;   /* not a WiFi code: keep scanning */
        }

        qr_report(APP_QR_EVT_CONNECTING, ssid);
        esp_err_t ret = app_wifi_connect(ssid, pass);
        s_armed = false;   /* auto-disarm: done, one way or the other */
        if (ret == ESP_OK) {
            char ip[16];
            app_wifi_get_ip(ip, sizeof(ip));
            qr_report(APP_QR_EVT_CONNECTED, ip);
        } else {
            qr_report(APP_QR_EVT_FAILED, esp_err_to_name(ret));
        }
        break;   /* one code is enough */
    }
}

/*--------------- task ---------------*/

static void qr_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        app_frame_t *f;
        while ((f = take_slot()) != NULL) {
            if (!s_armed) {
                /* Disarmed mid-stream (auto-disarm on success): skip the
                 * frames still sitting in the slot without decoding */
                app_frame_release(f);
                continue;
            }
            decode_frame(f);
        }
    }
}

/*--------------- public API ---------------*/

static void qr_report(app_qr_event_t evt, const char *detail)
{
    if (s_result_cb != NULL) {
        s_result_cb(evt, detail, s_result_cb_ctx);
    }
}

esp_err_t app_qr_boot_init(void)
{
    /* Pre-allocation strategy: pin the QR pipeline (PPA client + buffers +
     * task) into the boot budget. Idempotent. */
    return qr_lazy_init();
}

void app_qr_set_result_cb(app_qr_result_cb_t cb, void *ctx)
{
    s_result_cb = cb;
    s_result_cb_ctx = ctx;
}

bool app_qr_trigger_once(void)
{
    /* Strict availability rule: QR listens only while the preview main
     * path is alive — the camera must be visible (VIDEO MODE or Set WIFI
     * page) and no recording may be running (the router disables QR by
     * policy). */
    if (!ui_extra_page_shows_camera()) {
        ESP_LOGW(TAG, "arm failed: camera not visible on this page "
                      "(open VIDEO MODE or Set WIFI)");
        return false;
    }
    if (app_video_record_is_recording()) {
        ESP_LOGW(TAG, "arm failed: recording in progress");
        return false;
    }
    if (qr_lazy_init() != ESP_OK) {
        ESP_LOGE(TAG, "QR init failed, not armed");
        return false;
    }
    s_armed = true;
    return true;
}

void app_qr_disarm(void)
{
    s_armed = false;
}

bool app_qr_trigger_dump(void)
{
    if (!app_qr_trigger_once()) {
        return false;
    }
    s_dump_pending = true;
    return true;
}

bool app_qr_is_armed(void)
{
    return s_armed;
}
