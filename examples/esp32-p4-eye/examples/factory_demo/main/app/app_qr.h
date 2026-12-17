/*
 * app_qr.h - QR code decode branch task (WiFi config)
 *
 * The image_capture task routes frames here only while QR is armed AND no
 * recording is running. The qr_decode task converts the newest frame to its
 * own PSRAM RGB565 buffer (~30ms PPA), releases the camera frame immediately
 * and then runs quirc offline on its own buffer — the camera buffer pool is
 * never held for the (slow) decode itself.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "app_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Arm QR decode (console 'qr' command); lazily creates the task
 *
 * Strict rule: QR listens only while the preview main path is alive —
 * i.e. the current page is VIDEO MODE (camera visible) and no recording
 * is running. Returns false (and does not arm) otherwise.
 *
 * @return true if armed, false if QR is unavailable right now
 */
bool app_qr_trigger_once(void);

/**
 * @brief Disarm QR decode ('qr-stop' command; also auto-disarmed on success)
 */
void app_qr_disarm(void);

/**
 * @brief Arm QR decode and dump the next gray image to /sdcard/qr_dump.pgm
 *
 * Diagnostic: writes exactly the grayscale image quirc receives (P5 PGM,
 * 768x432) so it can be inspected on the PC. Same availability rules as
 * app_qr_trigger_once().
 *
 * @return true if armed with dump, false if QR is unavailable right now
 */
bool app_qr_trigger_dump(void);

/**
 * @brief Whether QR decode is armed (router checks this when not recording)
 */
bool app_qr_is_armed(void);

/**
 * @brief Route one frame to the QR branch (latest-frame-wins slot)
 *
 * The caller must have taken the QR reference (app_frame_add_ref) before
 * pushing. Displaced slot frames are released here.
 */
void app_qr_push(app_frame_t *f);

#ifdef __cplusplus
}
#endif
