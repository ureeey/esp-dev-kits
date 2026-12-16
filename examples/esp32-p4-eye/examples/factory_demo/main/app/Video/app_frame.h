/*
 * app_frame.h - Shared camera frame pool with reference counting
 *
 * The image_capture task is the single producer of frames; each branch task
 * (h264_enc / preview / qr_decode) is a single consumer. A frame's refs
 * counter is set to the number of branches receiving it at route time; the
 * LAST branch to call app_frame_release() executes the QBUF that hands the
 * camera buffer back to the V4L2 driver.
 */

#pragma once

#include <stdint.h>
#include <stdatomic.h>
#include <stdbool.h>

#include "esp_err.h"
#include "linux/videodev2.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t *buf;                 /* camera frame data (PSRAM, ISP DMA written) */
    struct v4l2_buffer vbuf;      /* V4L2 snapshot needed for the final QBUF */
    uint32_t w;                   /* frame width */
    uint32_t h;                   /* frame height */
    uint32_t pts_ms;              /* PTS stamped by the router (capture time) */
    atomic_int refs;              /* branch count; 0 = not handed out */
    bool in_use;                  /* pool-slot debug guard (double-acquire check) */
} app_frame_t;

/**
 * @brief Initialize the frame pool (one slot per camera buffer index)
 *
 * @param num  Number of camera buffers (EXAMPLE_CAM_BUF_NUM)
 */
esp_err_t app_frame_init(uint32_t num);

/**
 * @brief Wrap a freshly DQBUF'd camera frame (refs = 0)
 *
 * @param vbuf  V4L2 buffer snapshot from DQBUF (index selects the pool slot)
 * @param buf   Frame data pointer
 * @return Pool slot, or NULL if vbuf->index is out of range
 */
app_frame_t *app_frame_acquire(const struct v4l2_buffer *vbuf, uint8_t *buf,
                               uint32_t w, uint32_t h);

/**
 * @brief Take one branch reference (called by the router per receiving branch)
 */
void app_frame_add_ref(app_frame_t *f);

/**
 * @brief Release one branch reference; the LAST releaser executes QBUF
 */
void app_frame_release(app_frame_t *f);

/**
 * @brief Router-only path: no branch received the frame, QBUF it directly
 */
void app_frame_discard(app_frame_t *f);

#ifdef __cplusplus
}
#endif
