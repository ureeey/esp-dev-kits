#ifndef APP_VIDEO_RECORD_H
#define APP_VIDEO_RECORD_H

#include "app_frame.h"
#include "app_video_stream.h"   /* photo_resolution_t */

/**
 * @brief Initialize video recording module
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_record_init(void);

/**
 * @brief Boot-time SRAM reservation (pre-allocation strategy)
 *
 * Creates the H264 encoder (pinning the 138KB internal reference band,
 * db and NAL buffers) once, and keeps it for the whole runtime.
 * Recording start/stop only opens/closes the H264 core. Call once at
 * boot, BEFORE WiFi brings up its stack, so the boot log shows whether
 * the full feature set fits in SRAM.
 *
 * @return ESP_OK if the H264 encoder is reserved
 */
esp_err_t app_video_record_boot_reserve(void);

/**
 * @brief Boot-time reservation: pin the PCM encoder
 *
 * Registers the default encoder set (self-contained, order-independent)
 * and opens the PCM encoder, which stays alive for the whole runtime.
 *
 * @return ESP_OK if the PCM encoder is reserved
 */
esp_err_t app_video_record_boot_reserve_audio(void);

/**
 * @brief Submit a frame to the encode branch (zero-copy, refcounted)
 *
 * Called from the image_capture router while recording. The router has
 * already taken the encode reference (app_frame_add_ref). On queue-full
 * the frame is NOT enqueued and false is returned — the router then
 * releases the encode reference. Pacing and PTS assignment happen here at
 * capture time (pts is written into the frame).
 *
 * @param f  Shared frame (encode reference already held by the caller)
 * @return true if the frame was enqueued to the encode task, false otherwise
 */
bool app_video_record_submit_frame(app_frame_t *f);

/**
 * @brief Get the actual recording fps (EMA, integer)
 *
 * Updated at capture time while recording; holds the last value between
 * recordings. 0 until the first recording this boot.
 *
 * @return Actual fps, or 0 if never recorded
 */
uint32_t app_video_record_get_actual_fps(void);

/**
 * @brief Whether a recording is currently in progress
 *
 * @return true while recording, false otherwise
 */
bool app_video_record_is_recording(void);

/**
 * @brief Set video resolution
 *
 * @param resolution Resolution enum value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_set_video_resolution(photo_resolution_t resolution);

/**
 * @brief Start video recording
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_start_recording(void);

/**
 * @brief Stop video recording
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_stop_recording(void);

/**
 * @brief Deinitialize video recording module
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_record_deinit(void);

#endif
