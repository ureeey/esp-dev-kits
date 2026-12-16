/*
 * app_qr.c - QR code capture & decode (WiFi config, stage 1 spike)
 *
 * Flow: 'qr' console command arms a one-shot capture. On the next camera
 * frame the stream task calls app_qr_process_frame():
 *   1. PPA SRM converts the full-frame YUV420 (O_UYY_E_VYY, the ISP output
 *      layout) to a 768x432 RGB565 PSRAM buffer — the same proven path the
 *      LCD preview uses, at a larger size for QR resolution headroom.
 *   2. The green channel of the RGB565 buffer is written into quirc's
 *      grayscale image buffer.
 *   3. quirc extracts/decodes and the payload is printed to the console.
 *
 * Requires the camera to be streaming (open the VIDEO MODE page first).
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "driver/ppa.h"

#include "quirc.h"

#include "app_qr.h"

static const char *TAG = "app_qr";

#define QR_OUT_W 768
#define QR_OUT_H 432

static bool s_qr_pending = false;
static ppa_client_handle_t s_ppa_client = NULL;
static uint8_t *s_qr_rgb565 = NULL;
static struct quirc *s_quirc = NULL;
/* SRM config lives outside the frame: the video stream task stack is small
 * (4KB) and this struct on the stack helped blow it (stack protection fault) */
static ppa_srm_oper_config_t s_qr_srm;

void app_qr_trigger_once(void)
{
    s_qr_pending = true;
}

bool app_qr_is_pending(void)
{
    return s_qr_pending;
}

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

    return ESP_OK;
}

void app_qr_process_frame(uint8_t *yuv_buf, uint32_t w, uint32_t h)
{
    s_qr_pending = false;
    if (qr_lazy_init() != ESP_OK) {
        return;
    }

    int64_t t0 = esp_timer_get_time();

    /* PPA: full-frame YUV420 -> 768x432 RGB565 (config in a static struct to
     * keep the small video-stream-task stack intact) */
    memset(&s_qr_srm, 0, sizeof(s_qr_srm));
    s_qr_srm.in.buffer = yuv_buf;
    s_qr_srm.in.pic_w = w;
    s_qr_srm.in.pic_h = h;
    s_qr_srm.in.block_w = w;
    s_qr_srm.in.block_h = h;
    s_qr_srm.in.srm_cm = PPA_SRM_COLOR_MODE_YUV420;
    s_qr_srm.in.yuv_range = PPA_COLOR_RANGE_FULL;
    s_qr_srm.in.yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601;
    s_qr_srm.out.buffer = s_qr_rgb565;
    s_qr_srm.out.buffer_size = QR_OUT_W * QR_OUT_H * 2;
    s_qr_srm.out.pic_w = QR_OUT_W;
    s_qr_srm.out.pic_h = QR_OUT_H;
    s_qr_srm.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    s_qr_srm.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    s_qr_srm.scale_x = (float)QR_OUT_W / w;
    s_qr_srm.scale_y = (float)QR_OUT_H / h;
    s_qr_srm.mode = PPA_TRANS_MODE_BLOCKING;

    esp_err_t ret = ppa_do_scale_rotate_mirror(s_ppa_client, &s_qr_srm);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PPA SRM failed: 0x%x", ret);
        return;
    }
    int64_t t1 = esp_timer_get_time();

    /* RGB565 -> grayscale (green channel) directly into the quirc buffer */
    uint8_t *gray = quirc_begin(s_quirc, NULL, NULL);
    const uint16_t *rgb = (const uint16_t *)s_qr_rgb565;
    for (int i = 0; i < QR_OUT_W * QR_OUT_H; i++) {
        gray[i] = ((rgb[i] >> 5) & 0x3F) << 2;
    }
    quirc_end(s_quirc);
    int64_t t2 = esp_timer_get_time();

    int count = quirc_count(s_quirc);
    printf("QR: found %d code(s) [ppa %lld ms, gray %lld ms]\n",
           count, (t1 - t0) / 1000, (t2 - t1) / 1000);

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
