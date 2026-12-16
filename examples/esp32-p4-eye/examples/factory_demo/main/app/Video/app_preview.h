/*
 * app_preview.h - LCD preview branch task (latest-frame-wins)
 *
 * The image_capture task routes camera frames into a single-slot mailbox;
 * the preview task converts the NEWEST frame only (PPA YUV420->RGB565,
 * byte swap, LCD refresh) and releases it. Frames that were superseded
 * before the preview task got to them are released without being shown —
 * the viewfinder never queues up.
 */

#pragma once

#include "esp_err.h"
#include "driver/ppa.h"

#include "app_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create the preview task and allocate its single PSRAM canvas
 *
 * Call once at video stream init. Idempotent.
 */
esp_err_t app_preview_init(void);

/**
 * @brief Route one frame to the preview branch (called by image_capture)
 *
 * The caller must have taken the preview reference (app_frame_add_ref)
 * before pushing. Displaced slot frames are released here.
 */
void app_preview_push(app_frame_t *f);

/**
 * @brief Update the PPA rotation compensation angle (from the QMA6100
 * display-rotation callback)
 */
void app_preview_set_rotation(ppa_srm_rotation_angle_t rotation);

#ifdef __cplusplus
}
#endif
