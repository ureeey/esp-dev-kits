/*
 * app_frame.c - Shared camera frame pool with reference counting
 *
 * See app_frame.h for the ownership protocol.
 */

#include <string.h>

#include "esp_log.h"

#include "app_frame.h"
#include "app_video.h"

static const char *TAG = "app_frame";

#define APP_FRAME_MAX 6   /* matches MAX_BUFFER_COUNT in app_video.c */

static app_frame_t s_pool[APP_FRAME_MAX];
static uint32_t s_pool_size = 0;

esp_err_t app_frame_init(uint32_t num)
{
    if (num == 0 || num > APP_FRAME_MAX) {
        ESP_LOGE(TAG, "bad pool size %lu (max %d)", (unsigned long)num, APP_FRAME_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    memset(s_pool, 0, sizeof(s_pool));
    s_pool_size = num;
    return ESP_OK;
}

app_frame_t *app_frame_acquire(const struct v4l2_buffer *vbuf, uint8_t *buf,
                               uint32_t w, uint32_t h)
{
    if (vbuf == NULL || (uint32_t)vbuf->index >= s_pool_size) {
        ESP_LOGE(TAG, "acquire: bad vbuf index %d", vbuf ? vbuf->index : -1);
        return NULL;
    }

    app_frame_t *f = &s_pool[vbuf->index];
    if (f->in_use) {
        /* A previous route of this buffer never hit refs==0: protocol leak */
        ESP_LOGE(TAG, "acquire: slot %d still in use (refs=%d) — frame leak!",
                 vbuf->index, atomic_load(&f->refs));
    }

    f->buf = buf;
    f->vbuf = *vbuf;
    f->w = w;
    f->h = h;
    f->pts_ms = 0;
    atomic_store(&f->refs, 0);
    f->in_use = true;
    return f;
}

void app_frame_add_ref(app_frame_t *f)
{
    if (f == NULL) {
        return;
    }
    atomic_fetch_add(&f->refs, 1);
}

void app_frame_release(app_frame_t *f)
{
    if (f == NULL) {
        return;
    }

    int prev = atomic_fetch_sub(&f->refs, 1);
    if (prev <= 0) {
        ESP_LOGE(TAG, "release: refs already %d (double release?)", prev);
        return;
    }

    if (prev == 1) {
        /* Last branch out: hand the camera buffer back to the V4L2 driver */
        f->in_use = false;
        app_video_qbuf_frame(&f->vbuf);
    }
}

void app_frame_discard(app_frame_t *f)
{
    if (f == NULL) {
        return;
    }
    if (atomic_load(&f->refs) != 0) {
        ESP_LOGE(TAG, "discard: refs=%d, refusing (branches still hold it)",
                 atomic_load(&f->refs));
        return;
    }
    f->in_use = false;
    app_video_qbuf_frame(&f->vbuf);
}
