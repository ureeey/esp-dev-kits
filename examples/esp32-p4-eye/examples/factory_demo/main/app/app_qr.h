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
 * @brief QR decode result events, reported via the result callback
 *
 * Reported from the qr_decode task context:
 *  - SCANNING: throttled to ~1Hz while no code is decoded (detail = a
 *    diagnostics line: timings + gray stats, or a decode failure reason)
 *  - FOUND: a payload was decoded (detail = raw payload; not necessarily
 *    a WiFi config — scanning continues unless the payload is WiFi)
 *  - CONNECTING: WiFi payload parsed, connection starting (detail = SSID;
 *    the qr task blocks up to ~8s on a cold connect — the caller's UI
 *    task is NOT blocked, use this event to show progress)
 *  - CONNECTED: connected, saved to NVS (detail = IP string); QR
 *    auto-disarms
 *  - FAILED: connect failed (detail = esp_err name); QR auto-disarms
 */
typedef enum {
    APP_QR_EVT_SCANNING = 0,
    APP_QR_EVT_FOUND,
    APP_QR_EVT_CONNECTING,
    APP_QR_EVT_CONNECTED,
    APP_QR_EVT_FAILED,
} app_qr_event_t;

typedef void (*app_qr_result_cb_t)(app_qr_event_t evt, const char *detail,
                                   void *ctx);

/**
 * @brief Register the QR result callback (NULL unregisters)
 *
 * Called synchronously from the qr_decode task. The detail strings are
 * only valid during the call — copy them (lv_label_set_text copies).
 * Only one callback can be registered: the last registration wins
 * (the console 'qr' command and the Set WIFI page each register their
 * own).
 */
void app_qr_set_result_cb(app_qr_result_cb_t cb, void *ctx);

/**
 * @brief Boot-time QR pipeline reservation (pre-allocation strategy)
 *
 * Runs the lazy init at boot (PPA client, RGB565 buffer, quirc, the
 * qr_decode task) so the QR SRAM footprint lands in the boot budget
 * instead of appearing mid-session. Idempotent; safe to call before
 * any QR use.
 *
 * @return ESP_OK on success
 */
esp_err_t app_qr_boot_init(void);

/**
 * @brief Arm QR decode; lazily creates the task
 *
 * Strict rule: QR listens only while the preview main path is alive —
 * i.e. the current page shows the camera (VIDEO MODE or Set WIFI) and
 * no recording is running. Returns false (and does not arm) otherwise.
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
