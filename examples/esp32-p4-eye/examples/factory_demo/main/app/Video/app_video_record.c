/**
 * @file app_video_record.c
 * @brief Video recording functionality implementation
 */
#include <sys/stat.h>
#include "ff.h"
#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_private/esp_cache_private.h"
#include "driver/ppa.h"
#include "driver/jpeg_encode.h"
#include "driver/jpeg_decode.h"
#include "bsp/esp-bsp.h"

#include "esp_audio_enc_default.h"
#include "esp_audio_enc_reg.h"
#include "esp_audio_enc.h"
#include "esp_pcm_enc.h"
#include "esp_muxer.h"
#include "mp4_muxer.h"

#include "esp_h264_enc_single.h"      /* encoder iface: open/process/close/del */
#include "esp_h264_enc_single_hw.h"   /* esp_h264_enc_hw_new */
#include "esp_h264_alloc.h"           /* esp_h264_aligned_calloc / esp_h264_free */

#include "ui_extra.h"
#include "app_video.h"
#include "app_storage.h"
#include "app_video_stream.h"
#include "app_video_utils.h"
#include "app_video_record.h"
#include "app_frame.h"
#include "app_temp.h"

/* Constants */
#ifndef ALIGN_UP   /* i2c_master.h (via app_video.h) defines it too */
#define ALIGN_UP(num, align)       (((num) + ((align) - 1)) & ~((align) - 1))
#endif
#define JPEG_VIDEO_QUALITY         80            // JPEG quality setting
#define CROP_PHOTO_WIDTH           1280
#define CROP_PHOTO_HEIGHT          960
#define FILE_SLICE_DURATION        600000
#define VIDEO_BUF_MULTIPLIER       10
#define VIDEO_FRAME_RATE           30
#define REC_AUDIO_SAMPLE_RATE      16000
#define REC_AUDIO_CHANNEL          2
#define REC_AUDIO_BITS_PER_SAMPLE  16
#define AUDIO_VIDEO_SYNC_THRESHOLD 100          // Maximum allowed A/V sync drift in ms
#define VIDEO_FRAME_INTERVAL       (1000/VIDEO_FRAME_RATE) // Time in ms between frames at desired FPS
#define MIN_VIDEO_FRAME_INTERVAL   20           // Minimum interval between frames in ms to prevent timestamp jumps

// Dynamic audio offset calculation instead of fixed offset
#define AUDIO_OFFSET_SMOOTH_FACTOR 0.1f         // Smoothing factor for dynamic offset calculation
#define MAX_AUDIO_OFFSET           500          // Maximum allowed audio offset in ms
#define MIN_AUDIO_OFFSET           -500         // Minimum allowed audio offset in ms
#define AUDIO_QUALITY_CHECK_INTERVAL 50         // Check audio quality every N frames

#define JPEG_COMPRESSION_RATIO 5   // worst-case JPEG compression estimate
#define PHOTO_HEIGHT_1088P    1088 // 16-byte aligned encoder height

static const char *TAG = "app_video_record";

/**
 * @brief Audio quality monitoring structure
 */
typedef struct {
    uint32_t total_frames;
    uint32_t failed_frames;
    uint32_t overflow_count;
    uint32_t timestamp_corrections;
    float success_rate;
} audio_quality_t;

/**
 * @brief Recorder context structure
 */
typedef struct {
    esp_muxer_handle_t muxer;           // MP4 muxer handle
    int video_stream_idx;               // Video stream index
    int audio_stream_idx;               // Audio stream index
    bool recording;                     // Recording status flag
    SemaphoreHandle_t recording_mutex;  // Recording mutex
    esp_audio_enc_handle_t encoder;     // Audio encoder handle
    uint32_t start_time;                // Recording start time
    TaskHandle_t audio_capture_task_handle; // Audio capture task handle
    uint32_t video_frame_count;         // Video frame count
    uint32_t last_video_pts;            // Last video PTS for timing consistency
    uint32_t last_audio_pts;            // Last audio PTS for A/V sync monitoring
    int64_t last_frame_time;            // Timestamp of last frame capture for FPS regulation
    uint32_t actual_fps;                // Actual measured FPS (x100 for precision)
    int32_t dynamic_audio_offset;       // Dynamic audio offset in ms
    audio_quality_t audio_quality;      // Audio quality monitoring
    int session_id;                     // Session number N (recipe_N.*), chosen at start
} recorder_ctx_t;

/* Static variables */
static recorder_ctx_t recorder_ctx = {
    .muxer = NULL,
    .video_stream_idx = -1,
    .audio_stream_idx = -1,
    .recording = false,
    .recording_mutex = NULL,
    .encoder = NULL,
    .start_time = 0,
    .video_frame_count = 0,
    .last_video_pts = 0,
    .last_audio_pts = 0,
    .last_frame_time = 0,
    .actual_fps = 1500,  // Initial estimate: 15 fps (x100)
    .dynamic_audio_offset = 0,
    .audio_quality = {0},
    .session_id = -1
};

static size_t data_cache_line_size = 0;
static photo_resolution_t current_resolution = PHOTO_RESOLUTION_1080P;
static const uint32_t photo_resolution_width[PHOTO_RESOLUTION_MAX] = {640, 1280, 1920};
static const uint32_t photo_resolution_height[PHOTO_RESOLUTION_MAX] = {480, 720, 1080};

static uint8_t *jpg_buf = NULL;
static size_t rx_buffer_size = 0;

/* H264 encoder state (P4 v3.x HW encoder, YUV420 O_UYY_E_VYY input) */
#define H264_RES_WIDTH       1920
#define H264_RES_HEIGHT      1080
#define H264_BITRATE         (8 * 1024 * 1024)   /* 8 Mbps */
#define H264_GOP             30
#define H264_FPS             30
#define H264_IN_FRAME_SIZE   (H264_RES_WIDTH * H264_RES_HEIGHT * 3 / 2)  /* O_UYY_E_VYY: 1.5 B/px */

static esp_h264_enc_handle_t s_h264_enc = NULL;
static uint8_t *s_h264_out_buf = NULL;
static uint32_t s_h264_out_size = 0;
static bool s_h264_open = false;   /* core open state across recordings */
static bool s_boot_reserved = false;
static uint8_t s_spec_buf[512];   /* startcode+SPS+startcode+PPS for the muxer */
static uint32_t jpg_size = 0;
static int64_t s_last_encode_us = 0;   /* encode-side fps EMA timestamp */

/* Branch architecture: the image_capture task hands a refcounted shared
 * frame to the encode branch; this task encodes + muxes and releases its
 * reference (the last releaser executes the QBUF). */
#define ENCODE_QUEUE_DEPTH      3
/* 12KB: the encode path (esp_h264_enc_process + prebuilt muxer lib) is the
 * deepest stack in the app and its peak is scene-dependent — 8KB left no
 * margin (a canary hit at stop exposed a teardown race; see stop_recording).
 * PSRAM stack, so the extra 4KB is free. */
#define ENCODE_TASK_STACK_SIZE  (12 * 1024)

typedef struct {
    app_frame_t *frame;         /* shared frame (refcounted; released after encode) */
} encode_frame_t;

static QueueHandle_t     s_enc_queue = NULL;   /* frames handed to the encode task */
static SemaphoreHandle_t s_encode_done_sem = NULL;
static TaskHandle_t      s_encode_task_handle = NULL;
static StaticTask_t      s_encode_task_tcb;
static StackType_t      *s_encode_task_stack = NULL;

/* Audio task: persistent worker (PSRAM stack) — created once, runs one
 * pass per recording on task notification. Never deleted (static TCB
 * reuse hazard); stop waits on s_audio_done instead of task deletion. */
static StackType_t      *s_audio_stack = NULL;
static StaticTask_t      s_audio_tcb;
static SemaphoreHandle_t s_audio_done = NULL;     /* one run finished */
static volatile bool     s_audio_running = false; /* a run is in progress */

/* Forward declarations */
static esp_err_t init_mp4_muxer(uint32_t width, uint32_t height, uint8_t *spec_info, int spec_info_len);
static esp_err_t deinit_mp4_muxer(void);
static int get_next_file_number(const char *dir_path);
static int alloc_session_id(void);
static int file_pattern_cb(char *file_name, int len, int slice_idx);
static void audio_capture_encode_task(void *pvParameters);
static void encode_task(void *arg);
static esp_err_t take_and_save_video(uint8_t *camera_buf, uint32_t width, uint32_t height, uint32_t pts_ms);
static void app_video_record_teardown_encode(void);

/* Public function implementations */

uint32_t app_video_record_get_actual_fps(void)
{
    return recorder_ctx.actual_fps / 100;
}

bool app_video_record_is_recording(void)
{
    return recorder_ctx.recording;
}

/**
 * @brief Set video resolution
 *
 * @param resolution Resolution enum value
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_set_video_resolution(photo_resolution_t resolution)
{
    if (resolution >= PHOTO_RESOLUTION_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    
    current_resolution = resolution;
    ESP_LOGI(TAG, "Video resolution set to %ldx%ld", 
             photo_resolution_width[current_resolution],
             photo_resolution_height[current_resolution]);
    
    return ESP_OK;
}

/**
 * @brief Boot-time SRAM reservation: create the H264 encoder once and keep
 *        it for the whole runtime
 *
 * Pre-allocation strategy (docs/sram-budget.md §10): every large SRAM
 * consumer is pinned at boot so the boot log shows whether the full
 * feature set fits, and recording start/stop never moves big blocks.
 * Recording start/stop only opens/closes the H264 core — esp_h264_enc_close
 * frees the interrupt/DMA setup but NOT the reference/db/NAL buffers
 * (only esp_h264_enc_del frees those).
 *
 * @return ESP_OK if the H264 encoder (the critical 138KB ref) is reserved
 */
esp_err_t app_video_record_boot_reserve(void)
{
    if (s_boot_reserved) {
        return ESP_OK;
    }

    /* H264 encoder: the reference band (138KB internal DMA) is the reason
     * this exists — allocate it now, while the heap is untouched by WiFi. */
    if (s_h264_enc == NULL) {
        esp_h264_enc_cfg_t h264_cfg = {
            .pic_type = ESP_H264_RAW_FMT_O_UYY_E_VYY,   /* YUV420 semi-planar interleaved, ISP native */
            .gop = H264_GOP,
            .fps = H264_FPS,
            .res = { .width = H264_RES_WIDTH, .height = H264_RES_HEIGHT },
            .rc = { .bitrate = H264_BITRATE, .qp_min = 18, .qp_max = 40 },
        };
        esp_h264_err_t herr = esp_h264_enc_hw_new(&h264_cfg, &s_h264_enc);
        if (herr != ESP_H264_ERR_OK || s_h264_enc == NULL) {
            ESP_LOGE(TAG, "boot reserve: h264 hw_new failed: %d", herr);
            return ESP_FAIL;
        }
        herr = esp_h264_enc_open(s_h264_enc);
        if (herr != ESP_H264_ERR_OK) {
            ESP_LOGE(TAG, "boot reserve: h264 open failed: %d", herr);
            esp_h264_enc_del(s_h264_enc);
            s_h264_enc = NULL;
            return ESP_FAIL;
        }
        s_h264_open = true;

        /* Encoded output buffer: worst case = one input frame, in PSRAM */
        s_h264_out_buf = esp_h264_aligned_calloc(16, 1, H264_IN_FRAME_SIZE,
                                                 &s_h264_out_size,
                                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_h264_out_buf == NULL) {
            ESP_LOGE(TAG, "boot reserve: no PSRAM for h264 output buffer");
            esp_h264_enc_close(s_h264_enc);
            esp_h264_enc_del(s_h264_enc);
            s_h264_enc = NULL;
            s_h264_open = false;
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "boot reserve: H264 encoder pinned (YUV420 %dx%d, %d kbps)",
                 H264_RES_WIDTH, H264_RES_HEIGHT, H264_BITRATE / 1024);
    }

    s_boot_reserved = true;
    return ESP_OK;
}

/**
 * @brief Boot-time reservation: pin the PCM encoder
 *
 * Registers the default encoder set first (self-contained, independent of
 * the audio subsystem bring-up order — the codec device opens later) and
 * then opens the PCM encoder, which stays alive for the whole runtime.
 *
 * @return ESP_OK if the PCM encoder is reserved
 */
esp_err_t app_video_record_boot_reserve_audio(void)
{
    if (recorder_ctx.encoder != NULL) {
        return ESP_OK;   /* already pinned */
    }

    esp_audio_err_t aret = esp_audio_enc_register_default();
    if (aret != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(TAG, "boot reserve: audio encoder register failed: 0x%x", aret);
    }

    esp_pcm_enc_config_t pcm_cfg = {
        .sample_rate = REC_AUDIO_SAMPLE_RATE,
        .channel = REC_AUDIO_CHANNEL,
        .bits_per_sample = REC_AUDIO_BITS_PER_SAMPLE,
        .frame_duration = 10,  // 10ms frame duration
    };
    esp_audio_enc_config_t enc_cfg = {
        .type = ESP_AUDIO_TYPE_PCM,
        .cfg = &pcm_cfg,
        .cfg_sz = sizeof(pcm_cfg)
    };
    esp_err_t ret = esp_audio_enc_open(&enc_cfg, &recorder_ctx.encoder);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "boot reserve: PCM encoder open failed: 0x%x", ret);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "boot reserve: PCM encoder pinned");
    return ESP_OK;
}

/**
 * @brief Start video recording
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_start_recording(void)
{
    esp_err_t ret = ESP_OK;
    ESP_LOGI(TAG, "Starting recording");

    // Create mutex
    recorder_ctx.recording_mutex = xSemaphoreCreateMutex();
    if (!recorder_ctx.recording_mutex) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_FAIL;
    }

    // Initialize PCM encoder (pinned at boot by app_video_record_boot_reserve;
    // the NULL check only guards a failed boot reservation — video continues,
    // the audio worker exits its run with an error log)
    if (recorder_ctx.encoder == NULL) {
        ESP_LOGE(TAG, "PCM encoder unavailable (boot reserve failed) — audio disabled");
    }

    /* H264 encoder is pinned at boot too. Re-open the core per recording:
     * close at stop resets the engine (fresh rate control), while the
     * reference/db/NAL buffers stay allocated. */
    if (s_h264_enc == NULL) {
        ESP_LOGE(TAG, "H264 encoder unavailable (boot reserve failed)");
        if (recorder_ctx.recording_mutex) {
            vSemaphoreDelete(recorder_ctx.recording_mutex);
            recorder_ctx.recording_mutex = NULL;
        }
        return ESP_FAIL;
    }
    if (!s_h264_open) {
        esp_h264_err_t herr = esp_h264_enc_open(s_h264_enc);
        if (herr != ESP_H264_ERR_OK) {
            ESP_LOGE(TAG, "h264 open failed: %d", herr);
            if (recorder_ctx.recording_mutex) {
                vSemaphoreDelete(recorder_ctx.recording_mutex);
                recorder_ctx.recording_mutex = NULL;
            }
            return ESP_FAIL;
        }
        s_h264_open = true;
    }

    // Reset timing variables for new recording
    recorder_ctx.video_frame_count = 0;
    recorder_ctx.last_video_pts = 0;
    recorder_ctx.last_audio_pts = 0;
    recorder_ctx.last_frame_time = 0;
    recorder_ctx.actual_fps = 0;  // Reset: climbs from 0 as frames encode
    s_last_encode_us = 0;
    recorder_ctx.dynamic_audio_offset = 0;  // Reset dynamic audio offset
    memset(&recorder_ctx.audio_quality, 0, sizeof(audio_quality_t));  // Reset audio quality stats

    /* Pick the session number now so the temperature log and meta written
     * alongside share the same recipe_<N> as the MP4. */
    recorder_ctx.session_id = alloc_session_id();

    // Set recording flag
    recorder_ctx.recording = true;
    recorder_ctx.start_time = esp_timer_get_time() / 1000;

    ESP_LOGI(TAG, "Recording started at %lu", recorder_ctx.start_time);

    /* Encode queue + encode task: the capture task hands camera buffers in
     * (zero-copy), the encode task consumes them on core 1 so H264 encoding
     * overlaps the next sensor capture. Created AFTER the recording flag,
     * otherwise the task exits on its first empty-queue check. */
    s_enc_queue = xQueueCreate(ENCODE_QUEUE_DEPTH, sizeof(encode_frame_t));
    s_encode_done_sem = xSemaphoreCreateBinary();
    bool queue_ok = (s_enc_queue && s_encode_done_sem);
    if (queue_ok) {
        s_encode_task_stack = heap_caps_malloc(ENCODE_TASK_STACK_SIZE,
                                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_encode_task_stack == NULL) {
            queue_ok = false;
        }
    }
    if (!queue_ok) {
        ESP_LOGE(TAG, "no PSRAM for encode queue/task");
        recorder_ctx.recording = false;
        app_video_record_teardown_encode();
        return ESP_FAIL;
    }

    s_encode_task_handle = xTaskCreateStaticPinnedToCore(encode_task, "h264_enc",
                                                        ENCODE_TASK_STACK_SIZE / sizeof(StackType_t), NULL,
                                                        5, s_encode_task_stack, &s_encode_task_tcb, 1);
    if (s_encode_task_handle == NULL) {
        ESP_LOGE(TAG, "failed to create encode task");
        recorder_ctx.recording = false;
        app_video_record_teardown_encode();
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "encode task started on core 1");

    // Create audio capture and encode task (persistent worker, PSRAM stack)
    if (recorder_ctx.audio_capture_task_handle == NULL) {
        s_audio_stack = heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_audio_stack == NULL) {
            ESP_LOGE(TAG, "no PSRAM for audio task stack");
            recorder_ctx.recording = false;
            app_video_record_teardown_encode();
            return ESP_FAIL;
        }
        s_audio_done = xSemaphoreCreateBinary();
        recorder_ctx.audio_capture_task_handle = xTaskCreateStaticPinnedToCore(
            audio_capture_encode_task, "audio_cap_enc",
            4096 / sizeof(StackType_t), NULL, 5, s_audio_stack, &s_audio_tcb, 0);
        if (recorder_ctx.audio_capture_task_handle == NULL) {
            ESP_LOGE(TAG, "failed to create audio task");
            recorder_ctx.recording = false;
            app_video_record_teardown_encode();
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "audio task created on core 0 (PSRAM stack)");
    }
    s_audio_running = true;
    xTaskNotifyGive(recorder_ctx.audio_capture_task_handle);

    /* Start the 1 Hz temperature log for this session (same time base as
     * the video PTS: recorder_ctx.start_time). */
    if (recorder_ctx.session_id >= 0) {
        app_temp_session_start(recorder_ctx.session_id, recorder_ctx.start_time);
    }

    return ret;
}

/**
 * @brief Stop video recording
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_stream_stop_recording(void)
{
    esp_err_t ret = ESP_OK;
    ESP_LOGI(TAG, "Stopping recording");

    // Set stop flag
    if (recorder_ctx.recording_mutex != NULL) {
        xSemaphoreTake(recorder_ctx.recording_mutex, portMAX_DELAY);
        recorder_ctx.recording = false;
        xSemaphoreGive(recorder_ctx.recording_mutex);
    } else {
        /* A failed start deleted the mutex already (e.g. h264 hw_new ran
         * out of memory) — just clear the flag. */
        recorder_ctx.recording = false;
    }

    /* Audio task is a persistent worker now (PSRAM stack, never deleted):
     * wait for its current run to finish instead of task deletion. */
    if (s_audio_done != NULL && s_audio_running) {
        if (xSemaphoreTake(s_audio_done, pdMS_TO_TICKS(3000)) != pdTRUE) {
            ESP_LOGW(TAG, "audio task did not finish in time");
        }
    }

    /* Wait for the encode task to drain and exit before tearing down the
     * muxer/encoder it is using. The done sem is given right BEFORE the
     * task self-deletes — wait for the deletion to complete (the idle task
     * finalizes it) before teardown frees the task's PSRAM stack: freeing
     * a stack the task is still executing on clobbers its canary and shows
     * up as a bogus stack-overflow panic. */
    if (s_encode_done_sem != NULL) {
        if (xSemaphoreTake(s_encode_done_sem, pdMS_TO_TICKS(3000)) != pdTRUE) {
            ESP_LOGW(TAG, "encode task did not exit in time, force deleting");
            vTaskDelete(s_encode_task_handle);
            s_encode_task_handle = NULL;
            app_video_record_teardown_encode();
        } else {
            bool deleted = false;
            for (int i = 0; i < 100; i++) {
                if (eTaskGetState(s_encode_task_handle) == eDeleted) {
                    deleted = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            if (deleted) {
                app_video_record_teardown_encode();
            } else {
                ESP_LOGW(TAG, "encode task stuck in exit — leaking encode resources");
                s_encode_task_handle = NULL;
            }
        }
    }

    // PCM encoder stays pinned for the whole runtime (boot reserve)

    recorder_ctx.video_frame_count = 0;

    /* Close the H264 core only: resets the engine for the next recording
     * (fresh rate control) while the reference/db/NAL buffers and the
     * output buffer stay allocated (boot reserve). */
    if (s_h264_open) {
        esp_h264_enc_close(s_h264_enc);
        s_h264_open = false;
    }

    // Deinitialize MP4 muxer
    ret = deinit_mp4_muxer();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to deinitialize MP4 muxer: 0x%x", ret);
    }

    if (recorder_ctx.recording_mutex) {
        vSemaphoreDelete(recorder_ctx.recording_mutex);
        recorder_ctx.recording_mutex = NULL;
    }

    /* Close the session's temperature log + meta.json (no-op if the
     * session never started); the temp task finishes the file work. */
    app_temp_session_stop();
    recorder_ctx.session_id = -1;

    ESP_LOGI(TAG, "Recording stopped");

    return ret;
}

/**
 * @brief Initialize video recording module
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_record_init(void)
{
    esp_err_t ret = esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &data_cache_line_size);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get data cache line size: 0x%x", ret);
        return ret;
    }

    /* Local JPEG output buffer (Phase 3 replaces JPEG with H264 entirely) */
    jpeg_encode_memory_alloc_cfg_t rx_mem_cfg = {
        .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER,
    };
    jpg_buf = (uint8_t *)jpeg_alloc_encoder_mem(
        PHOTO_WIDTH_1080P * PHOTO_HEIGHT_1088P * 2 / JPEG_COMPRESSION_RATIO,
        &rx_mem_cfg,
        &rx_buffer_size
    );
    if (jpg_buf == NULL) {
        ESP_LOGE(TAG, "Failed to allocate JPEG buffer");
        return ESP_FAIL;
    }

    // Initialize PDM codec
    ret = bsp_extra_pdm_codec_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize PDM codec: 0x%x", ret);
    }

    // Register PCM encoder
    ESP_ERROR_CHECK(esp_pcm_enc_register());

    // Configure PCM encoder
    esp_pcm_enc_config_t pcm_cfg = {
        .sample_rate = REC_AUDIO_SAMPLE_RATE,
        .channel = REC_AUDIO_CHANNEL,
        .bits_per_sample = REC_AUDIO_BITS_PER_SAMPLE,
        .frame_duration = 10,  // 10ms frame duration
    };

    esp_audio_enc_config_t enc_cfg = {
        .type = ESP_AUDIO_TYPE_PCM,
        .cfg = &pcm_cfg,
        .cfg_sz = sizeof(pcm_cfg)
    };

    ESP_ERROR_CHECK(esp_audio_enc_open(&enc_cfg, &recorder_ctx.encoder));

    return ret;
}

/**
 * @brief Deinitialize video recording module
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_video_record_deinit(void)
{
    // Make sure recording is stopped
    if (recorder_ctx.recording) {
        app_video_stream_stop_recording();
    }

    // Close and release PCM encoder if it's still open
    if (recorder_ctx.encoder != NULL) {
        esp_audio_enc_close(recorder_ctx.encoder);
        recorder_ctx.encoder = NULL;
    }

    // Free the local JPEG buffer
    if (jpg_buf != NULL) {
        free(jpg_buf);
        jpg_buf = NULL;
    }

    // Unregister PCM encoder
    esp_audio_enc_unregister(ESP_AUDIO_TYPE_PCM);

    ESP_LOGI(TAG, "Video recording module deinitialized");
    return ESP_OK;
}

/* Private function implementations */

/**
 * @brief Get the next available file number by scanning the directory
 * 
 * @param dir_path Directory path to scan
 * @return Next available file number
 */
static int get_next_file_number(const char *dir_path)
{
    DIR *dir = opendir(dir_path);
    if (dir == NULL) {
        ESP_LOGE(TAG, "Failed to open directory: %s", dir_path);
        return 0;
    }
    
    int max_num = -1;
    struct dirent *entry;
    
    // Scan all files in the directory
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_type == DT_REG) {  // Regular file
            int file_num;
            // Try to parse file number from "recipe_X.mp4" format
            if (sscanf(entry->d_name, "recipe_%d.mp4", &file_num) == 1) {
                if (file_num > max_num) {
                    max_num = file_num;
                }
            }
        }
    }
    
    closedir(dir);
    return max_num + 1;  // Return next available number
}

/**
 * @brief Ensure the save directory exists and return the next session number
 *
 * @return Next available session number (recipe_<N>), or -1 on error
 */
static int alloc_session_id(void)
{
    char dir_path[64];
    snprintf(dir_path, sizeof(dir_path), "%s/esp32_p4_mp4_save", BSP_SD_MOUNT_POINT);

    struct stat st;
    if (stat(dir_path, &st) != 0) {
        if (mkdir(dir_path, 0755) != 0) {
            ESP_LOGE(TAG, "Failed to create directory: %s", dir_path);
            return -1;
        }
        ESP_LOGI(TAG, "Created directory: %s", dir_path);
    }

    return get_next_file_number(dir_path);
}

/**
 * @brief File name pattern callback function for MP4 muxer
 *
 * @param file_name Buffer to store the generated file name
 * @param len Buffer length
 * @param slice_idx Slice index
 * @return 0 on success, -1 on failure
 */
static int file_pattern_cb(char *file_name, int len, int slice_idx)
{
    /* Session number is chosen once at recording start (alloc_session_id)
     * so recipe_<N>.mp4 and recipe_<N>.temp.csv share the same N. Later
     * slices (if any) keep incrementing like the old directory scan did. */
    int base = recorder_ctx.session_id;
    if (base < 0) {
        base = alloc_session_id();
        if (base < 0) {
            return -1;
        }
    }
    int file_num = base + (slice_idx > 0 ? slice_idx : 0);

    // Generate filename (session prefix "recipe_")
    snprintf(file_name, len, "%s/esp32_p4_mp4_save/recipe_%d.mp4",
             BSP_SD_MOUNT_POINT, file_num);

    ESP_LOGI(TAG, "Creating file: %s", file_name);
    return 0;
}

/**
 * @brief Extract SPS and PPS NALs from an Annex-B H264 stream
 *
 * Builds the codec spec info the MP4 muxer wants:
 *   startcode + SPS + startcode + PPS
 *
 * @param stream Annex-B stream (encoder output of an IDR frame)
 * @param len    Stream length
 * @param spec   Output buffer
 * @param spec_cap Output buffer capacity
 * @return spec info length, or -1 if SPS/PPS not found
 */
static int extract_sps_pps(const uint8_t *stream, uint32_t len,
                           uint8_t *spec, uint32_t spec_cap)
{
    uint32_t i = 0, out = 0;
    int found_sps = 0, found_pps = 0;

    while (i + 4 <= len && !(found_sps && found_pps)) {
        uint32_t sc_len = 0;
        if (stream[i] == 0 && stream[i+1] == 0 && stream[i+2] == 1) {
            sc_len = 3;
        } else if (i + 4 <= len && stream[i] == 0 && stream[i+1] == 0 &&
                   stream[i+2] == 0 && stream[i+3] == 1) {
            sc_len = 4;
        }
        if (sc_len == 0) {
            i++;
            continue;
        }
        uint32_t nal_start = i + sc_len;
        uint32_t j = nal_start;
        while (j + 3 <= len &&
               !((stream[j] == 0 && stream[j+1] == 0 && stream[j+2] == 1) ||
                 (stream[j] == 0 && stream[j+1] == 0 && stream[j+2] == 0 && stream[j+3] == 1))) {
            j++;
        }
        uint32_t nal_end = j;
        if (nal_end > nal_start) {
            uint8_t ntype = stream[nal_start] & 0x1F;
            if (ntype == 7 || ntype == 8) {   /* SPS / PPS */
                if (out + 4 + (nal_end - nal_start) > spec_cap) {
                    return -1;
                }
                spec[out++] = 0; spec[out++] = 0; spec[out++] = 0; spec[out++] = 1;
                memcpy(spec + out, stream + nal_start, nal_end - nal_start);
                out += nal_end - nal_start;
                if (ntype == 7) {
                    found_sps = 1;
                } else {
                    found_pps = 1;
                }
            }
        }
        i = nal_end;
    }

    return (found_sps && found_pps) ? (int)out : -1;
}

/**
 * @brief Free the encode queue and task stack (call only when the encode
 *        task is no longer running)
 */
static void app_video_record_teardown_encode(void)
{
    if (s_encode_task_stack) {
        heap_caps_free(s_encode_task_stack);
        s_encode_task_stack = NULL;
    }
    if (s_enc_queue) {
        vQueueDelete(s_enc_queue);
        s_enc_queue = NULL;
    }
    if (s_encode_done_sem) {
        vSemaphoreDelete(s_encode_done_sem);
        s_encode_done_sem = NULL;
    }
    s_encode_task_handle = NULL;
}

/**
 * @brief Submit a camera frame for background H264 encoding (zero-copy)
 *
 * Called from the video stream task. Hands the camera buffer directly to
 * the encode task (no copy) together with a snapshot of its v4l2 buffer,
 * so the encode task can return the buffer via app_video_qbuf_frame()
 * after the H264 encode + muxer write.
 *
 * Pacing, FPS statistics and PTS assignment happen here at capture time,
 * so file timestamps reflect capture, not encode, time.
 *
 * @return true if the frame ownership was transferred to the encode task
 *         (the caller must then skip QBUF), false otherwise
 */
bool app_video_record_submit_frame(app_frame_t *f)
{
    if (f == NULL || !recorder_ctx.recording || s_enc_queue == NULL) {
        return false;
    }

    // Maintain consistent frame rate by regulating timing
    int64_t current_time = esp_timer_get_time();
    int64_t time_since_last_frame = (current_time - recorder_ctx.last_frame_time) / 1000;

    if (recorder_ctx.last_frame_time != 0 && time_since_last_frame < MIN_VIDEO_FRAME_INTERVAL) {
        vTaskDelay(pdMS_TO_TICKS(MIN_VIDEO_FRAME_INTERVAL - time_since_last_frame));
        current_time = esp_timer_get_time();
        time_since_last_frame = (current_time - recorder_ctx.last_frame_time) / 1000;
    }

    /* NOTE: the actual-fps EMA is NOT updated here. Capture-side submit
     * intervals bunch up (buffered DQBUFs + preview decimation deliver two
     * frames back-to-back) and would overestimate the fps. It is measured
     * on encoded frames in take_and_save_video() instead. */
    recorder_ctx.last_frame_time = current_time;

    uint32_t frame_time = esp_timer_get_time() / 1000 - recorder_ctx.start_time;
    if (frame_time <= recorder_ctx.last_video_pts && recorder_ctx.last_video_pts > 0) {
        frame_time = recorder_ctx.last_video_pts + 1;
    }
    recorder_ctx.last_video_pts = frame_time;
    f->pts_ms = frame_time;

    if (xQueueSend(s_enc_queue, &f, 0) != pdTRUE) {
        /* Queue full: the encoder is behind. Drop the frame and let the
         * router release the encode reference (frame is recycled once all
         * remaining branches release theirs). */
        static uint32_t s_drop_cnt = 0;
        if ((++s_drop_cnt % 50) == 1) {
            ESP_LOGW(TAG, "encode queue full, dropped frame (%lu total)", s_drop_cnt);
        }
        return false;
    }

    return true;
}

/**
 * @brief Encode task: consumes frames on core 1 so the blocking
 *        esp_h264_enc_process overlaps the next sensor capture, then
 *        releases its frame reference (last releaser executes the QBUF)
 */
static void encode_task(void *arg)
{
    while (1) {
        encode_frame_t item;
        if (xQueueReceive(s_enc_queue, &item, 0) != pdTRUE) {
            if (!recorder_ctx.recording) {
                break;   /* recording stopped and the queue is drained */
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        if (!recorder_ctx.recording) {
            /* Recording just stopped: return the buffer without encoding. */
            app_frame_release(item.frame);
            break;
        }
        esp_err_t ret = take_and_save_video(item.frame->buf, H264_RES_WIDTH, H264_RES_HEIGHT,
                                            item.frame->pts_ms);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "encode frame failed: 0x%x", ret);
        }
        app_frame_release(item.frame);
    }

    if (s_encode_done_sem) {
        xSemaphoreGive(s_encode_done_sem);
    }
    ESP_LOGI(TAG, "encode task exited (stack min free=%d)",
             (int)uxTaskGetStackHighWaterMark(NULL));
    vTaskDelete(NULL);
}

/**
 * @brief Process and save a video frame (H264)
 *
 * @param camera_buf Buffer containing the frame (YUV420 O_UYY_E_VYY)
 * @param width Image width
 * @param height Image height
 * @param pts_ms Frame PTS in ms, assigned at capture time
 * @return ESP_OK on success, error code otherwise
 */
static esp_err_t take_and_save_video(uint8_t *camera_buf, uint32_t width, uint32_t height, uint32_t pts_ms)
{
    esp_err_t ret = ESP_OK;

    if (s_h264_enc == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Actual fps EMA, measured on ENCODED frames (the true recorded rate).
     * Encode-start intervals equal the encode cycle (~46ms => ~21.7fps). */
    int64_t enc_now = esp_timer_get_time();
    if (s_last_encode_us != 0 && recorder_ctx.video_frame_count > 0) {
        int64_t dt_ms = (enc_now - s_last_encode_us) / 1000;
        if (dt_ms > 0) {
            uint32_t instantaneous_fps = 100000 / dt_ms; // FPS x100
            recorder_ctx.actual_fps = (recorder_ctx.actual_fps * 90 + instantaneous_fps * 10) / 100;
            if (recorder_ctx.actual_fps < 500) {
                recorder_ctx.actual_fps = 500;
            } else if (recorder_ctx.actual_fps > 3000) {
                recorder_ctx.actual_fps = 3000;
            }
        }
    }
    s_last_encode_us = enc_now;

    /* PTS is assigned at capture time (see app_video_record_submit_frame) */
    uint32_t frame_time = pts_ms;

    /* Encode: the ISP frame is YUV420 O_UYY_E_VYY - the layout the P4 v3.x
     * encoder is spec'd for (1080p30, TRM Ch.40) */
    esp_h264_enc_in_frame_t in_frame = {
        .raw_data = { .buffer = camera_buf, .len = width * height * 3 / 2 },
        .pts = frame_time,
    };
    esp_h264_enc_out_frame_t out_frame = { 0 };
    out_frame.raw_data.buffer = s_h264_out_buf;
    out_frame.raw_data.len = s_h264_out_size;

    int64_t t_enc0 = esp_timer_get_time();
    esp_h264_err_t h264_ret = esp_h264_enc_process(s_h264_enc, &in_frame, &out_frame);
    int64_t t_enc_us = esp_timer_get_time() - t_enc0;
    if (h264_ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "H264 encode failed: %d", h264_ret);
        return ESP_FAIL;
    }

    int64_t t_mux0 = esp_timer_get_time();
    xSemaphoreTake(recorder_ctx.recording_mutex, portMAX_DELAY);
    if (recorder_ctx.recording) {
        /* First frame: extract SPS/PPS from the IDR, then open the muxer */
        if (recorder_ctx.muxer == NULL) {
            int spec_len = extract_sps_pps(out_frame.raw_data.buffer, out_frame.length,
                                           s_spec_buf, sizeof(s_spec_buf));
            if (spec_len < 0) {
                ESP_LOGE(TAG, "no SPS/PPS in first encoded frame");
                xSemaphoreGive(recorder_ctx.recording_mutex);
                return ESP_FAIL;
            }
            ret = init_mp4_muxer(width, height, s_spec_buf, spec_len);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to initialize MP4 muxer: 0x%x", ret);
                xSemaphoreGive(recorder_ctx.recording_mutex);
                return ret;
            }
        }

        esp_muxer_video_packet_t video_packet = {
            .data = out_frame.raw_data.buffer,
            .len = out_frame.length,
            .pts = frame_time,
            .dts = frame_time,
            .key_frame = (out_frame.frame_type == ESP_H264_FRAME_TYPE_IDR),
        };

        int mux_ret = esp_muxer_add_video_packet(recorder_ctx.muxer, recorder_ctx.video_stream_idx, &video_packet);
        if (mux_ret != ESP_MUXER_ERR_OK) {
            ESP_LOGE(TAG, "Failed to add video packet, error: %x", mux_ret);
        } else {
            recorder_ctx.video_frame_count++;
        }
    }
    xSemaphoreGive(recorder_ctx.recording_mutex);
    int64_t t_mux_us = esp_timer_get_time() - t_mux0;

    /* Per-frame encoder/muxer cost, averaged over every 30 frames */
    static int64_t s_enc_us_sum = 0, s_mux_us_sum = 0;
    static uint32_t s_timing_cnt = 0;
    s_enc_us_sum += t_enc_us;
    s_mux_us_sum += t_mux_us;
    if (++s_timing_cnt % 30 == 0) {
        ESP_LOGW(TAG, "rec timing: h264_enc avg %lld us, muxer avg %lld us",
                 s_enc_us_sum / s_timing_cnt, s_mux_us_sum / s_timing_cnt);
    }

    return ret;
}
/**
 * @brief Initialize MP4 muxer
 * 
 * @return ESP_OK on success, error code otherwise
 */
static esp_err_t init_mp4_muxer(uint32_t width, uint32_t height, uint8_t *spec_info, int spec_info_len)
{
    ESP_LOGI(TAG, "Initializing MP4 muxer (H264 %" PRIu32 "x%" PRIu32 ")", width, height);
    
    // Register MP4 muxer
    mp4_muxer_register();
    
    // Configure MP4 muxer
    mp4_muxer_config_t mp4_cfg = {0};
    esp_muxer_config_t *base_cfg = &mp4_cfg.base_config;
    base_cfg->muxer_type = ESP_MUXER_TYPE_MP4;
    base_cfg->url_pattern = file_pattern_cb;
    base_cfg->slice_duration = FILE_SLICE_DURATION;
    base_cfg->ram_cache_size = 128 * 1024;  // 128KB: flush every ~4-5 frames, amortizes the per-flush SD busy wait (+96KB internal SRAM)
    mp4_cfg.display_in_order = true;
    
    // Open muxer
    recorder_ctx.muxer = esp_muxer_open(base_cfg, sizeof(mp4_muxer_config_t));
    if (recorder_ctx.muxer == NULL) {
        ESP_LOGE(TAG, "Failed to open muxer");
        return ESP_FAIL;
    }
    
    // Add video stream (H264: needs SPS/PPS as codec spec info)
    esp_muxer_video_stream_info_t video_stream = {
        .width = width,
        .height = height,
        .fps = VIDEO_FRAME_RATE,
        .codec = ESP_MUXER_VDEC_H264,
        .codec_spec_info = spec_info,
        .spec_info_len = spec_info_len,
    };
    int ret = esp_muxer_add_video_stream(recorder_ctx.muxer, &video_stream, &recorder_ctx.video_stream_idx);
    if (ret != ESP_MUXER_ERR_OK) {
        ESP_LOGE(TAG, "Failed to add video stream, error: %d", ret);
        return ESP_FAIL;
    }
    
    // Add audio stream
    esp_muxer_audio_stream_info_t audio_stream = {
        .bits_per_sample = REC_AUDIO_BITS_PER_SAMPLE,
        .sample_rate = REC_AUDIO_SAMPLE_RATE,
        .channel = REC_AUDIO_CHANNEL,  
        .codec = ESP_MUXER_ADEC_PCM,  // Use PCM encoding
    };
    ret = esp_muxer_add_audio_stream(recorder_ctx.muxer, &audio_stream, &recorder_ctx.audio_stream_idx);
    if (ret != ESP_MUXER_ERR_OK) {
        ESP_LOGE(TAG, "Failed to add audio stream, error: %d", ret);
        return ESP_FAIL;
    }
    
    ESP_LOGI(TAG, "MP4 muxer initialized successfully");
    return ESP_OK;
}

/**
 * @brief Deinitialize MP4 muxer
 * 
 * @return ESP_OK on success, error code otherwise
 */
static esp_err_t deinit_mp4_muxer(void)
{
    esp_err_t ret = ESP_OK;
    ESP_LOGI(TAG, "Deinitializing MP4 muxer");
    
    // Close muxer
    if (recorder_ctx.muxer) {
        esp_muxer_close(recorder_ctx.muxer);
        recorder_ctx.muxer = NULL;
        ESP_LOGI(TAG, "MP4 muxer closed successfully");
    }
    
    // unregister all muxer
    esp_muxer_unreg_all();  

    ESP_LOGI(TAG, "MP4 muxer deinitialized successfully");
    return ret;
}

/**
 * @brief Combined audio capture and encode task
 * 
 * @param pvParameters Task parameters (unused)
 */
static void audio_capture_encode_task(void *pvParameters)
{
    /* Persistent worker: one pass per recording, triggered by task
     * notification. Never deletes itself (static PSRAM stack/TCB). */
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        ESP_LOGI(TAG, "Audio capture and encode task started");

    // Check if PCM encoder is valid
    if (recorder_ctx.encoder == NULL) {
        ESP_LOGE(TAG, "PCM encoder handle is NULL, cannot proceed with audio capture");
        goto audio_run_done;
    }

    int pcm_frame_size = 0, output_frame_size = 0;
    esp_err_t ret = esp_audio_enc_get_frame_size(recorder_ctx.encoder, &pcm_frame_size, &output_frame_size);
    if (ret != ESP_OK || pcm_frame_size == 0 || output_frame_size == 0) {
        ESP_LOGE(TAG, "Failed to get PCM frame size: %x, pcm_frame_size: %d, output_frame_size: %d",
                 ret, pcm_frame_size, output_frame_size);
        goto audio_run_done;
    }
    ESP_LOGI(TAG, "PCM frame size: input=%d, output=%d", pcm_frame_size, output_frame_size);
    
    // For PCM encoding, allocate input buffer for PCM data
    uint8_t *sample_buffer = heap_caps_aligned_calloc(data_cache_line_size, 1, 
                                                     pcm_frame_size * VIDEO_BUF_MULTIPLIER, 
                                                     MALLOC_CAP_SPIRAM);
    if (sample_buffer == NULL) {
        ESP_LOGE(TAG, "Failed to allocate sample buffer");
        goto audio_run_done;
    }
    
    // Allocate encode buffer
    size_t enc_size = output_frame_size * VIDEO_BUF_MULTIPLIER;
    uint8_t *enc_data = heap_caps_aligned_calloc(data_cache_line_size, 1, 
                                                enc_size, 
                                                MALLOC_CAP_SPIRAM);
    if (enc_data == NULL) {
        ESP_LOGE(TAG, "Failed to allocate encode buffer");
        free(sample_buffer);
        goto audio_run_done;
    }
    
    // Initialize ring buffer for audio data
    size_t ring_buf_size = pcm_frame_size * 4;  // Buffer 4 frames for smoother processing
    uint8_t *ring_buffer = heap_caps_aligned_calloc(data_cache_line_size, 1, 
                                                  ring_buf_size, 
                                                  MALLOC_CAP_SPIRAM);
    if (ring_buffer == NULL) {
        ESP_LOGE(TAG, "Failed to allocate audio ring buffer");
        free(enc_data);
        free(sample_buffer);
        goto audio_run_done;
    }
    
    size_t ring_buf_write_pos = 0;
    size_t data_in_ring = 0;

    while (recorder_ctx.recording) {
        // Verify PCM encoder is still valid
        if (recorder_ctx.encoder == NULL) {
            ESP_LOGE(TAG, "PCM encoder became invalid during recording");
            break;
        }

        // Capture PCM audio data with improved error handling
        size_t bytes_read = 0;
        ret = bsp_extra_pdm_i2s_read(sample_buffer, pcm_frame_size, &bytes_read, 100);  // Use 100ms timeout instead of portMAX_DELAY
        if (ret != ESP_OK || bytes_read == 0) {
            recorder_ctx.audio_quality.failed_frames++;
            ESP_LOGW(TAG, "I2S read failed: %x, bytes_read: %zu, continuing...", ret, bytes_read);
            vTaskDelay(pdMS_TO_TICKS(5));  // Reduced delay to 5ms for better responsiveness
            continue;
        }
        
        recorder_ctx.audio_quality.total_frames++;
        
        // Improved ring buffer management with better overflow handling
        if (bytes_read + data_in_ring <= ring_buf_size) {
            // Normal case: add data to ring buffer
            memcpy(ring_buffer + ring_buf_write_pos, sample_buffer, bytes_read);
            ring_buf_write_pos = (ring_buf_write_pos + bytes_read) % ring_buf_size;
            data_in_ring += bytes_read;
        } else {
            // Overflow handling: keep the newest data instead of discarding it
            recorder_ctx.audio_quality.overflow_count++;
            ESP_LOGW(TAG, "Audio ring buffer overflow, keeping newest data");
            
            // Calculate how much old data to discard to make room for new data
            size_t space_needed = bytes_read;
            size_t data_to_discard = space_needed;
            
            // Ensure we don't discard more than what's in the buffer
            if (data_to_discard > data_in_ring) {
                data_to_discard = data_in_ring;
            }
            
            // Shift existing data to make room (keep newer data)
            if (data_in_ring > data_to_discard) {
                memmove(ring_buffer, ring_buffer + data_to_discard, data_in_ring - data_to_discard);
            }
            data_in_ring -= data_to_discard;
            ring_buf_write_pos = data_in_ring;
            
            // Now add new data
            memcpy(ring_buffer + ring_buf_write_pos, sample_buffer, bytes_read);
            ring_buf_write_pos = (ring_buf_write_pos + bytes_read) % ring_buf_size;
            data_in_ring += bytes_read;
        }
        
        // Process audio data if we have enough in the buffer
        if (data_in_ring >= pcm_frame_size) {
            // Use PCM encoder to process audio data
            esp_audio_enc_in_frame_t in_frame = {
                .buffer = ring_buffer,
                .len = pcm_frame_size,
            };
            esp_audio_enc_out_frame_t out_frame = {
                .buffer = enc_data,
                .len = enc_size,
            };
            ret = esp_audio_enc_process(recorder_ctx.encoder, &in_frame, &out_frame);
            
            // Remove used data from ring buffer
            if (data_in_ring > pcm_frame_size) {
                memmove(ring_buffer, ring_buffer + pcm_frame_size, data_in_ring - pcm_frame_size);
            }
            data_in_ring -= pcm_frame_size;
            ring_buf_write_pos = data_in_ring;
            
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "PCM encoding failed: %x", ret);
                recorder_ctx.audio_quality.failed_frames++;
                continue;
            }
            
            // Only add audio packet when data is successfully encoded
            if (out_frame.encoded_bytes > 0) {
                // Generate audio timestamp with dynamic offset
                uint32_t real_audio_time = esp_timer_get_time() / 1000 - recorder_ctx.start_time;
                int32_t dynamic_audio_offset = recorder_ctx.dynamic_audio_offset;
                
                // Improved timestamp calculation with bounds checking
                int64_t calculated_timestamp = (int64_t)real_audio_time + dynamic_audio_offset;
                uint32_t audio_timestamp;
                
                // Ensure timestamp is within reasonable bounds
                if (calculated_timestamp < 0) {
                    audio_timestamp = 0;
                    recorder_ctx.audio_quality.timestamp_corrections++;
                } else if (calculated_timestamp > UINT32_MAX) {
                    audio_timestamp = real_audio_time; // Fallback to real time
                    recorder_ctx.audio_quality.timestamp_corrections++;
                } else {
                    audio_timestamp = (uint32_t)calculated_timestamp;
                }
                
                // Smooth timestamp progression to avoid jumps
                if (recorder_ctx.last_audio_pts > 0) {
                    uint32_t expected_min_timestamp = recorder_ctx.last_audio_pts + 5;  // Minimum 5ms progression
                    uint32_t expected_max_timestamp = recorder_ctx.last_audio_pts + 50; // Maximum 50ms progression
                    
                    if (audio_timestamp < expected_min_timestamp) {
                        audio_timestamp = expected_min_timestamp;
                        recorder_ctx.audio_quality.timestamp_corrections++;
                    } else if (audio_timestamp > expected_max_timestamp && recorder_ctx.last_audio_pts < UINT32_MAX - 50) {
                        // Only apply max limit if we won't cause overflow
                        audio_timestamp = expected_max_timestamp;
                        recorder_ctx.audio_quality.timestamp_corrections++;
                    }
                }
                
                recorder_ctx.last_audio_pts = audio_timestamp;
                ESP_LOGD(TAG, "audio_timestamp: %ld, real: %ld, offset: %ld, PCM encoded bytes: %ld", 
                         audio_timestamp, real_audio_time, dynamic_audio_offset, out_frame.encoded_bytes);
                
                // Update audio quality metrics and dynamic offset
                if (recorder_ctx.audio_quality.total_frames % AUDIO_QUALITY_CHECK_INTERVAL == 0) {
                    recorder_ctx.audio_quality.success_rate = (float)(recorder_ctx.audio_quality.total_frames - recorder_ctx.audio_quality.failed_frames) / recorder_ctx.audio_quality.total_frames;
                    
                    // Adjust dynamic offset based on audio quality
                    if (recorder_ctx.audio_quality.success_rate < 0.9f) {
                        // Poor audio quality, adjust offset to improve sync
                        int32_t offset_adjustment = (int32_t)((1.0f - recorder_ctx.audio_quality.success_rate) * 100);
                        recorder_ctx.dynamic_audio_offset = (int32_t)(AUDIO_OFFSET_SMOOTH_FACTOR * offset_adjustment + 
                                                                      (1 - AUDIO_OFFSET_SMOOTH_FACTOR) * recorder_ctx.dynamic_audio_offset);
                        
                        // Clamp offset to reasonable bounds
                        if (recorder_ctx.dynamic_audio_offset > MAX_AUDIO_OFFSET) {
                            recorder_ctx.dynamic_audio_offset = MAX_AUDIO_OFFSET;
                        } else if (recorder_ctx.dynamic_audio_offset < MIN_AUDIO_OFFSET) {
                            recorder_ctx.dynamic_audio_offset = MIN_AUDIO_OFFSET;
                        }
                        
                        ESP_LOGI(TAG, "Audio quality: %.2f%%, adjusting offset to %ld ms", 
                                recorder_ctx.audio_quality.success_rate * 100, recorder_ctx.dynamic_audio_offset);
                    }
                }
                
                // Add audio packet to muxer (skip until the muxer opens on
                // the first video frame)
                xSemaphoreTake(recorder_ctx.recording_mutex, portMAX_DELAY);
                if (recorder_ctx.recording && recorder_ctx.muxer != NULL) {
                    esp_muxer_audio_packet_t audio_packet = {
                        .data = enc_data,
                        .len = out_frame.encoded_bytes,
                        .pts = audio_timestamp,
                    };
                    
                    ret = esp_muxer_add_audio_packet(recorder_ctx.muxer, recorder_ctx.audio_stream_idx, &audio_packet);
                    if (ret != ESP_MUXER_ERR_OK) {
                        ESP_LOGE(TAG, "Failed to add audio packet, error: %x", ret);
                        recorder_ctx.audio_quality.failed_frames++;
                    }
                }
                xSemaphoreGive(recorder_ctx.recording_mutex);
            }
        }
    }
    
    // Free resources
    free(ring_buffer);
    free(enc_data);
    free(sample_buffer);
    
    // Log final audio quality statistics
    ESP_LOGI(TAG, "Audio recording completed. Quality stats:");
    ESP_LOGI(TAG, "  Total frames: %ld", recorder_ctx.audio_quality.total_frames);
    ESP_LOGI(TAG, "  Failed frames: %ld", recorder_ctx.audio_quality.failed_frames);
    ESP_LOGI(TAG, "  Buffer overflows: %ld", recorder_ctx.audio_quality.overflow_count);
    ESP_LOGI(TAG, "  Timestamp corrections: %ld", recorder_ctx.audio_quality.timestamp_corrections);
    if (recorder_ctx.audio_quality.total_frames > 0) {
        float final_success_rate = (float)(recorder_ctx.audio_quality.total_frames - recorder_ctx.audio_quality.failed_frames) / recorder_ctx.audio_quality.total_frames * 100.0f;
        ESP_LOGI(TAG, "  Success rate: %.2f%%", final_success_rate);
        ESP_LOGI(TAG, "  Final audio offset: %ld ms", recorder_ctx.dynamic_audio_offset);
    }
    
    ESP_LOGI(TAG, "Audio capture and encode task ended");

audio_run_done:
        s_audio_running = false;
        xSemaphoreGive(s_audio_done);
    }   /* for (;;) */
}
/**
 * @brief Check whether a new MP4 video can be stored
 *
 * Checks both the remaining space percentage and the maximum video file
 * count limit.
 *
 * @param estimated_size_mb Estimated video size in MB, uses default estimate if 0
 * @return true if enough space is available, false otherwise
 */
bool app_video_stream_can_store_new_mp4(float estimated_size_mb)
{
    const float DEFAULT_VIDEO_SIZE_PER_MIN = 15.0f;
    const float DEFAULT_VIDEO_LENGTH = 5.0f;
    const float MP4_LOW_SPACE_PERCENT = 15.0f;
    const int MAX_MP4_FILES = 500;

    char dir_path[64];
    snprintf(dir_path, sizeof(dir_path), "%s/esp32_p4_mp4_save", BSP_SD_MOUNT_POINT);

    DIR *dir = opendir(dir_path);
    if (dir != NULL) {
        int file_count = 0;
        struct dirent *entry;
        while ((entry = readdir(dir)) != NULL) {
            if (entry->d_type == DT_REG && strstr(entry->d_name, ".mp4") != NULL) {
                file_count++;
            }
        }
        closedir(dir);

        if (file_count >= MAX_MP4_FILES) {
            ESP_LOGW(TAG, "Cannot store more videos: reached maximum file count (%d/%d)",
                     file_count, MAX_MP4_FILES);
            return false;
        }
    }

    FATFS *fs;
    DWORD free_clusters;
    if (f_getfree(BSP_SD_MOUNT_POINT, &free_clusters, &fs) != FR_OK) {
        ESP_LOGW(TAG, "f_getfree failed, assuming no space");
        return false;
    }
    uint64_t free_bytes = (uint64_t)free_clusters * fs->csize * fs->ssize;
    uint64_t total_bytes = (uint64_t)(fs->n_fatent - 2) * fs->csize * fs->ssize;
    if (total_bytes == 0) {
        return false;
    }
    float free_mb = (float)free_bytes / (1024.0f * 1024.0f);
    float total_mb = (float)total_bytes / (1024.0f * 1024.0f);
    float free_percent = free_mb / total_mb * 100.0f;
    float estimate = (estimated_size_mb > 0.0f)
                     ? estimated_size_mb
                     : DEFAULT_VIDEO_SIZE_PER_MIN * DEFAULT_VIDEO_LENGTH;

    if (free_percent < MP4_LOW_SPACE_PERCENT || free_mb < estimate) {
        ESP_LOGW(TAG, "Cannot store more videos: %.1f%% free (%.1f MB), need %.1f MB",
                 free_percent, free_mb, estimate);
        return false;
    }
    return true;
}
