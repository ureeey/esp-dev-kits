/**
 * @file app_video_stream.c
 * @brief Video streaming application implementation
 *
 * This module provides functionality for initializing and managing video streaming
 * from a camera to a display. It handles camera initialization, buffer management,
 * and frame processing with scaling capabilities.
 */

#include <sys/stat.h> 
#include <dirent.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_private/esp_cache_private.h"
#include "driver/ppa.h"
#include "bsp/esp-bsp.h"

#include "ui_extra.h"
#include "app_video.h"
#include "app_storage.h"
#include "app_isp.h"
#include "app_video_stream.h"
#include "app_video_utils.h"
#include "app_video_record.h"
#include "app_qma6100.h"
#include "app_qr.h"

/* Constants */
#define ALIGN_UP(num, align)    (((num) + ((align) - 1)) & ~((align) - 1))
#define CAMERA_INIT_FRAMES      50            // Number of frames needed for camera initialization

static const char *TAG = "app_video_stream";

/* Type definitions */
/**
 * @brief Camera state structure
 */
typedef struct {
    struct {
        unsigned int is_initialized : 1;
        unsigned int is_take_video : 1;
        unsigned int is_flash_light_on : 1;
        unsigned int reserved : 29;  // Reserved for future expansion
    } flags;
    uint32_t init_count;
} camera_state_t;

/**
 * @brief Camera buffer management structure
 */
typedef struct {
    void *canvas_buf[EXAMPLE_CAM_BUF_NUM];
    int video_cam_fd;
} camera_buffer_t;

/* Static variables */
static camera_state_t camera_state = {
    .flags.is_initialized = false,
    .flags.is_take_video = false,
    .flags.is_flash_light_on = false,
    .init_count = 0,
};

static camera_buffer_t camera_buffer = {
    .video_cam_fd = -1
};

static size_t data_cache_line_size = 0;

// Current PPA rotation angle synchronized with display rotation
static ppa_srm_rotation_angle_t current_ppa_rotation = PPA_SRM_ROTATION_ANGLE_0;

/* Forward declarations */
static bool camera_video_frame_operation(uint8_t *camera_buf, uint8_t camera_buf_index,
                                        uint32_t camera_buf_hes, uint32_t camera_buf_ves,
                                        size_t camera_buf_len, const struct v4l2_buffer *vbuf);

// Callback function to handle display rotation changes and sync PPA rotation
static void on_display_rotation_changed(lv_disp_rot_t new_rotation, qma6100_rotation_t qma_rotation, void *user_data)
{
    // Convert LVGL rotation to PPA rotation angle (inverse for image compensation)
    ppa_srm_rotation_angle_t new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_0;
    
    switch (new_rotation) {
        case LV_DISP_ROT_NONE:
            new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_0;
            break;
        case LV_DISP_ROT_90:
            new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_270;  // Inverse of 90° is 270°
            break;
        case LV_DISP_ROT_180:
            new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_180;  // Inverse of 180° is 180°
            break;
        case LV_DISP_ROT_270:
            new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_90;   // Inverse of 270° is 90°
            break;
        default:
            new_ppa_rotation = PPA_SRM_ROTATION_ANGLE_0;
            break;
    }
    
    current_ppa_rotation = new_ppa_rotation;
    
    ESP_LOGI(TAG, "Video stream synchronized with display rotation: LVGL %s -> PPA %s", 
             new_rotation == LV_DISP_ROT_NONE ? "0°" :
             new_rotation == LV_DISP_ROT_90 ? "90°" :
             new_rotation == LV_DISP_ROT_180 ? "180°" : "270°",
             new_ppa_rotation == PPA_SRM_ROTATION_ANGLE_0 ? "0°" :
             new_ppa_rotation == PPA_SRM_ROTATION_ANGLE_90 ? "90°" :
             new_ppa_rotation == PPA_SRM_ROTATION_ANGLE_180 ? "180°" : "270°");
}

/* Public function implementations */

/**
 * @brief Set photo resolution by string
 * 
 * @param resolution_str Resolution string ("480P", "720P", "1080P")
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_set_photo_resolution_by_string(const char *resolution_str)
{
    if (strcmp(resolution_str, "480P") == 0 || strcmp(resolution_str, "480p") == 0) {
        app_video_stream_set_video_resolution(PHOTO_RESOLUTION_480P);
    } else if (strcmp(resolution_str, "720P") == 0 || strcmp(resolution_str, "720p") == 0) {
        app_video_stream_set_video_resolution(PHOTO_RESOLUTION_720P);
    } else if (strcmp(resolution_str, "1080P") == 0 || strcmp(resolution_str, "1080p") == 0) {
        app_video_stream_set_video_resolution(PHOTO_RESOLUTION_1080P);
    } else {
        ESP_LOGW(TAG, "Unknown resolution string: %s, using default 1080P", resolution_str);
        app_video_stream_set_video_resolution(PHOTO_RESOLUTION_1080P);
    }

    return ESP_OK;
}

/**
 * @brief Set flash light state
 * 
 * @param is_on Whether to turn flash on or off
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_set_flash_light(bool is_on)
{
    camera_state.flags.is_flash_light_on = is_on;
    return ESP_OK;
}

/**
 * @brief Start video recording
 * 
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_take_video(void)
{
    camera_state.flags.is_take_video = true;
    app_video_stream_start_recording();
    return ESP_OK;
}

/**
 * @brief Stop video recording
 * 
 * @return ESP_OK on success
 */
esp_err_t app_video_stream_stop_take_video(void)
{
    camera_state.flags.is_take_video = false;
    app_video_stream_stop_recording();
    return ESP_OK;
}

/**
 * @brief Get flash light state
 * 
 * @return true if flash light is on, false otherwise
 */
bool app_video_stream_get_flash_light_state(void)
{
    return camera_state.flags.is_flash_light_on;
}

/**
 * @brief Get video file descriptor
 * 
 * @return Video camera file descriptor
 */
int app_video_stream_get_video_fd(void)
{
    return camera_buffer.video_cam_fd;
}

/**
 * @brief Initialize video streaming
 * 
 * @param i2c_handle I2C master bus handle for camera communication
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_init(i2c_master_bus_handle_t i2c_handle)
{
    esp_err_t ret = ESP_OK;
    bool resources_initialized = false;
    uint32_t loaded_contrast = DEFAULT_CONTRAST_PERCENT;
    uint32_t loaded_saturation = DEFAULT_SATURATION_PERCENT;
    uint32_t loaded_brightness = DEFAULT_BRIGHTNESS_PERCENT;
    uint32_t loaded_hue = DEFAULT_HUE_PERCENT;

    // Initialize video utils first
    ret = app_video_utils_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize video utils: 0x%x", ret);
        return ret;
    }
    
    // Get cache alignment
    ret = esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &data_cache_line_size);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get cache alignment: 0x%x", ret);
        goto cleanup;
    }

    // Initialize video camera
    ret = app_video_main(i2c_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Video main init failed with error 0x%x", ret);
        goto cleanup;
    }

    // Open video device
    camera_buffer.video_cam_fd = app_video_open(EXAMPLE_CAM_DEV_PATH, APP_VIDEO_FMT);
    if (camera_buffer.video_cam_fd < 0) {
        ESP_LOGE(TAG, "Video cam open failed");
        ret = ESP_FAIL;
        goto cleanup;
    }

    // Initialize ISP
    ret = app_isp_init(camera_buffer.video_cam_fd);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ISP: 0x%x", ret);
        goto cleanup;
    }

    // Load camera settings
    ret = app_storage_load_camera_settings(&loaded_contrast, &loaded_saturation, 
                                          &loaded_brightness, &loaded_hue);
    if (ret == ESP_OK) {
        // Apply camera settings
        app_isp_set_contrast(loaded_contrast);
        app_isp_set_saturation(loaded_saturation);
        app_isp_set_brightness(loaded_brightness);
        app_isp_set_hue(loaded_hue);
    }

    // Allocate canvas buffers
    for (int i = 0; i < EXAMPLE_CAM_BUF_NUM; i++) {
        camera_buffer.canvas_buf[i] = heap_caps_aligned_calloc(data_cache_line_size, 1, 
                                                             BSP_LCD_H_RES * BSP_LCD_V_RES * 2, 
                                                             MALLOC_CAP_SPIRAM);
        if (camera_buffer.canvas_buf[i] == NULL) {
            ESP_LOGE(TAG, "Failed to allocate canvas buffer %d", i);
            ret = ESP_FAIL;
            goto cleanup;
        }
    }

    // Initialize video capture device
    ret = app_video_set_bufs(camera_buffer.video_cam_fd, EXAMPLE_CAM_BUF_NUM, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set video buffers: 0x%x", ret);
        goto cleanup;
    }

    // Register video frame operation callback
    ret = app_video_register_frame_operation_cb(camera_video_frame_operation);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register frame operation callback: 0x%x", ret);
        goto cleanup;
    }

    // Initialize video record
    ret = app_video_record_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize video record: 0x%x", ret);
        goto cleanup;
    }

    // Start camera stream task
    ret = app_video_stream_task_start(camera_buffer.video_cam_fd, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start video stream task: 0x%x", ret);
        goto cleanup;
    }

    // Register rotation callback to synchronize with QMA6100 display rotation
    ret = app_qma6100_register_rotation_callback(on_display_rotation_changed, NULL);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to register rotation callback: 0x%x", ret);
        // This is not a critical error, continue initialization
    } else {
        ESP_LOGI(TAG, "Registered rotation callback for video stream synchronization");
        
        // Get current display rotation and initialize PPA rotation accordingly
        lv_disp_rot_t current_rotation;
        if (app_qma6100_get_current_display_rotation(&current_rotation) == ESP_OK) {
            // Call the callback to set initial PPA rotation
            on_display_rotation_changed(current_rotation, QMA6100_ROTATION_UNKNOWN, NULL);
        }
    }

    resources_initialized = true;

cleanup:
    if (!resources_initialized) {
        // Clean up resources in reverse order of initialization
        for (int i = 0; i < EXAMPLE_CAM_BUF_NUM; i++) {
            if (camera_buffer.canvas_buf[i] != NULL) {
                heap_caps_free(camera_buffer.canvas_buf[i]);
                camera_buffer.canvas_buf[i] = NULL;
            }
        }
        
        if (camera_buffer.video_cam_fd >= 0) {
            app_video_close(camera_buffer.video_cam_fd);
        }
        
        app_video_utils_deinit();
    }

    return ret;
}

esp_err_t app_video_stream_deinit(void)
{
    ESP_LOGI(TAG, "Deinitializing video stream");
    
    // Unregister rotation callback
    esp_err_t ret = app_qma6100_unregister_rotation_callback(on_display_rotation_changed);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to unregister rotation callback: 0x%x", ret);
    } else {
        ESP_LOGI(TAG, "Unregistered rotation callback successfully");
    }
    
    // Reset PPA rotation to default
    current_ppa_rotation = PPA_SRM_ROTATION_ANGLE_0;
    
    ESP_LOGI(TAG, "Video stream deinitialized successfully");
    return ESP_OK;
}

/* Private function implementations */

/**
 * @brief Process camera video frame
 * 
 * @param camera_buf Camera buffer containing the frame
 * @param camera_buf_index Buffer index
 * @param camera_buf_hes Horizontal resolution
 * @param camera_buf_ves Vertical resolution
 * @param camera_buf_len Buffer length
 */
static bool camera_video_frame_operation(uint8_t *camera_buf, uint8_t camera_buf_index,
                                        uint32_t camera_buf_hes, uint32_t camera_buf_ves,
                                        size_t camera_buf_len, const struct v4l2_buffer *vbuf)
{
    int64_t t0 = esp_timer_get_time();

    // Camera initialization check
    if(!camera_state.flags.is_initialized) {
        camera_state.init_count++;
        if(camera_state.init_count >= CAMERA_INIT_FRAMES) {
            camera_state.flags.is_initialized = true;
            camera_state.init_count = 0;
            ESP_LOGI(TAG, "Camera initialized after %d frames", CAMERA_INIT_FRAMES);
        }
    }

    // Use synchronized PPA rotation angle (no need for independent QMA6100 detection)
    ppa_srm_rotation_angle_t rotation_angle = current_ppa_rotation;

    /* While recording, refresh the preview only every 2nd frame: the PPA is
     * then offline half the time and stops contending with the H264 encoder
     * DMA for the PSRAM bus (arbitration latency is the fps bottleneck).
     * The LCD shows a 12.5fps preview, fine for a 240x240 viewfinder. */
    bool recording = camera_state.flags.is_initialized && camera_state.flags.is_take_video &&
                     ui_extra_get_current_page() == UI_PAGE_VIDEO_MODE;
    static uint32_t s_preview_toggle = 0;
    bool do_preview = !recording || ((s_preview_toggle++ & 1) == 0);

    int64_t t1 = t0;
    int64_t t2 = t0;
    int64_t t3 = t0;
    if (do_preview) {
        // Process video frame with rotation compensation
        esp_err_t ret = app_image_process_video_frame(
            camera_buf, camera_buf_hes, camera_buf_ves,
            rotation_angle,
            camera_buffer.canvas_buf[camera_buf_index],
            ALIGN_UP(BSP_LCD_H_RES * BSP_LCD_V_RES * 2, data_cache_line_size)
        );
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to process frame: 0x%x", ret);
            return false;
        }
        t1 = esp_timer_get_time();   // PPA done

        // Swap RGB565 bytes
        swap_rgb565_bytes(camera_buffer.canvas_buf[camera_buf_index], BSP_LCD_H_RES * BSP_LCD_V_RES);
        t2 = esp_timer_get_time();   // swap done

        // Update display (no rotation needed as it's handled in image processing)
        bsp_display_lock(0);
        lv_canvas_set_buffer(ui_PanelCanvas, camera_buffer.canvas_buf[camera_buf_index], BSP_LCD_H_RES, BSP_LCD_V_RES, LV_IMG_CF_TRUE_COLOR);
        lv_refr_now(NULL);
        bsp_display_unlock();
        t3 = esp_timer_get_time();   // display done
    }

    // One-shot QR capture (WiFi config spike): decode the next frame after 'qr'
    if (app_qr_is_pending()) {
        app_qr_process_frame(camera_buf, camera_buf_hes, camera_buf_ves);
    }

    // Handle video request
    bool frame_transferred = false;
    if (recording) {
        /* Zero-copy handoff: the encode task reads the camera buffer
         * directly and returns it via app_video_qbuf_frame() after the
         * H264 encode + muxer write. Return true so the stream task
         * skips QBUF. */
        frame_transferred = app_video_record_submit_frame(camera_buf, camera_buf_hes,
                                                          camera_buf_ves, vbuf);
    }
    int64_t t4 = esp_timer_get_time();   // record done

    /* Per-stage cost of the serialized per-frame chain, every 30th frame.
     * VERBOSE level: hidden by default, enable with
     * 'log_level app_video_stream V' */
    static uint32_t s_timing_cnt = 0;
    if (++s_timing_cnt % 30 == 0) {
        ESP_LOGV(TAG, "frame timing: ppa=%lld swap=%lld disp=%lld rec=%lld total=%lld ms",
                 (t1 - t0) / 1000, (t2 - t1) / 1000, (t3 - t2) / 1000,
                 (t4 - t3) / 1000, (t4 - t0) / 1000);
    }

    return frame_transferred;
}