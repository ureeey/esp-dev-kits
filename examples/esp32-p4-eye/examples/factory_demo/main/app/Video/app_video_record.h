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
