#ifndef APP_VIDEO_RECORD_H
#define APP_VIDEO_RECORD_H

#include "linux/videodev2.h"

/**
 * @brief Initialize video recording module
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_record_init(void);

/**
 * @brief Submit a camera frame for background H264 encoding (zero-copy)
 *
 * Called from the video stream task. Hands the camera buffer directly to
 * the encode task (no copy) with a snapshot of its v4l2 buffer, so the
 * encode task can return the buffer via app_video_qbuf_frame() after the
 * H264 encode + muxer write. Pacing, FPS statistics and PTS assignment
 * happen here at capture time.
 *
 * @param camera_buf Camera buffer containing the image (YUV420 O_UYY_E_VYY)
 * @param width Image width
 * @param height Image height
 * @param vbuf Snapshot of the frame's v4l2 buffer (for deferred QBUF)
 * @return true if the frame ownership was transferred to the encode task
 *         (the caller must then skip QBUF), false otherwise
 */
bool app_video_record_submit_frame(uint8_t *camera_buf, uint32_t width, uint32_t height,
                                   const struct v4l2_buffer *vbuf);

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
