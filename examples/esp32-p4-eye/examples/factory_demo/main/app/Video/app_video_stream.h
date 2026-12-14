/**
 * @file app_video_stream.h
 * @brief Video streaming application interface
 *
 * This module provides functionality for initializing and managing video
 * streaming from a camera to a display: camera initialization, buffer
 * management, frame processing, and video recording control.
 */

#pragma once

#include <esp_err.h>
#include <stdbool.h>
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Photo resolution enumeration
 */
typedef enum {
    PHOTO_RESOLUTION_480P = 0,  // 640x480
    PHOTO_RESOLUTION_720P = 1,  // 1280x720
    PHOTO_RESOLUTION_1080P = 2, // 1920x1080
    PHOTO_RESOLUTION_MAX
} photo_resolution_t;

/* Resolution constants */
#define PHOTO_WIDTH_480P    640
#define PHOTO_HEIGHT_480P   480
#define PHOTO_WIDTH_720P    1280
#define PHOTO_HEIGHT_720P   720
#define PHOTO_WIDTH_1080P   1920
#define PHOTO_HEIGHT_1080P  1080

/**
 * @brief Initialize the video streaming application
 *
 * Initializes the PPA, camera, buffers, video capture device and the
 * streaming task.
 *
 * @param i2c_handle I2C master bus handle for camera communication
 * @return ESP_OK on success, or an error code on failure
 */
esp_err_t app_video_stream_init(i2c_master_bus_handle_t i2c_handle);

/**
 * @brief Deinitialize the video streaming application
 *
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_deinit(void);

/**
 * @brief Start video recording
 *
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_take_video(void);

/**
 * @brief Stop video recording
 *
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_stop_take_video(void);

/**
 * @brief Set flash light state
 *
 * @param is_on Whether to turn flash on or off
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_set_flash_light(bool is_on);

/**
 * @brief Get flash light state
 *
 * @return true if flash light is on, false otherwise
 */
bool app_video_stream_get_flash_light_state(void);

/**
 * @brief Set photo/video resolution by string
 *
 * @param resolution_str Resolution string ("480P", "720P", "1080P")
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_set_photo_resolution_by_string(const char *resolution_str);

/**
 * @brief Get video file descriptor
 *
 * @return Video camera file descriptor
 */
int app_video_stream_get_video_fd(void);

/**
 * @brief Check whether a new MP4 video can be stored
 *
 * @param estimated_size_mb Estimated video size in MB (0 = default estimate)
 * @return true if enough space is available, false otherwise
 */
bool app_video_stream_can_store_new_mp4(float estimated_size_mb);

#ifdef __cplusplus
}
#endif
