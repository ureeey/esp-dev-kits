#include <stdio.h>
#include <dirent.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/jpeg_decode.h"
#include "bsp/esp-bsp.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "tinyusb.h"
#include "diskio.h"
#include "ff.h"

#include "ui_extra.h"
#include "app_video_stream.h"
#include "app_storage.h"

/* Constants and definitions */
#define NVS_NAMESPACE "p4_eye_cfg"
#define NVS_KEY_OD "od"
#define NVS_KEY_RESOLUTION "resolution"
#define NVS_KEY_FLASH "flash"
#define NVS_KEY_CONTRAST "contrast"
#define NVS_KEY_SATURATION "saturation"
#define NVS_KEY_BRIGHTNESS "brightness"
#define NVS_KEY_HUE "hue"
#define NVS_KEY_GYROSCOPE "gyroscope"
#define LOGICAL_DISK_NUM 1

/* Static variables */
static const char *TAG = "app_storage";
static uint8_t s_pdrv = 0;
static int s_disk_block_size = 0;
static bool ejected[LOGICAL_DISK_NUM] = {true};
/* Given once after the SD check task's first pass (boot SD enumeration done) */
static SemaphoreHandle_t s_boot_settled = NULL;

/* Forward declarations for static functions */
static void app_storage_check_sd_card_task(void *pvParameters);
static bool _logical_disk_ejected(void);

/* NVS functions */

/**
 * @brief Save application settings to NVS
 */
esp_err_t app_storage_save_settings(settings_info_t *settings)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // Open NVS namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // Save language settings
    uint8_t od_idx = 0;
    if (strcmp(settings->od, "On") == 0) {
        od_idx = 1;
    }
    err = nvs_set_u8(nvs_handle, NVS_KEY_OD, od_idx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving od: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Save resolution settings
    uint8_t resolution_idx = 0;
    if (strcmp(settings->resolution, "1080P") == 0) {
        resolution_idx = 1;
    } else if (strcmp(settings->resolution, "480P") == 0) {
        resolution_idx = 2;
    }
    err = nvs_set_u8(nvs_handle, NVS_KEY_RESOLUTION, resolution_idx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving resolution: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Save flash settings
    uint8_t flash_idx = 0;
    if (strcmp(settings->flash, "On") == 0) {
        flash_idx = 1;
    }
    err = nvs_set_u8(nvs_handle, NVS_KEY_FLASH, flash_idx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving flash: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Save gyroscope settings
    uint8_t gyroscope_idx = 0;
    if (strcmp(settings->gyroscope, "On") == 0) {
        gyroscope_idx = 1;
    }
    err = nvs_set_u8(nvs_handle, NVS_KEY_GYROSCOPE, gyroscope_idx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving gyroscope: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Commit changes
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error committing NVS: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Close NVS handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Settings saved to NVS successfully");
    
    return ESP_OK;
}

/**
 * @brief Load application settings from NVS
 */
esp_err_t app_storage_load_settings(settings_info_t *settings)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // Open NVS namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // Load gyroscope settings
    uint8_t gyroscope_idx = 0;
    err = nvs_get_u8(nvs_handle, NVS_KEY_GYROSCOPE, &gyroscope_idx);
    if (err == ESP_OK) {
        settings->gyroscope = (gyroscope_idx == 1) ? "On" : "Off";
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading gyroscope: %s", esp_err_to_name(err));
    }
    
    // Load od settings
    uint8_t od_idx = 0;
    err = nvs_get_u8(nvs_handle, NVS_KEY_OD, &od_idx);
    if (err == ESP_OK) {
        settings->od = (od_idx == 1) ? "On" : "Off";
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading od: %s", esp_err_to_name(err));
    }
    
    // Load resolution settings
    uint8_t resolution_idx = 0;
    err = nvs_get_u8(nvs_handle, NVS_KEY_RESOLUTION, &resolution_idx);
    if (err == ESP_OK) {
        if (resolution_idx == 0) {
            settings->resolution = "720P";
        } else if (resolution_idx == 1) {
            settings->resolution = "1080P";
        } else {
            settings->resolution = "480P";
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading resolution: %s", esp_err_to_name(err));
    }
    
    // Load flash settings
    uint8_t flash_idx = 0;
    err = nvs_get_u8(nvs_handle, NVS_KEY_FLASH, &flash_idx);
    if (err == ESP_OK) {
        settings->flash = (flash_idx == 1) ? "On" : "Off";
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading flash: %s", esp_err_to_name(err));
    }
    
    // Close NVS handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Settings loaded from NVS successfully");
    
    return ESP_OK;
}

/**
 * @brief save camera settings to nvs
 */
esp_err_t app_storage_save_camera_settings(uint32_t contrast, uint32_t saturation, 
                                          uint32_t brightness, uint32_t hue)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // open nvs namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // save contrast
    err = nvs_set_u32(nvs_handle, NVS_KEY_CONTRAST, contrast);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving contrast: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // save saturation
    err = nvs_set_u32(nvs_handle, NVS_KEY_SATURATION, saturation);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving saturation: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // save brightness
    err = nvs_set_u32(nvs_handle, NVS_KEY_BRIGHTNESS, brightness);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving brightness: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // save hue
    err = nvs_set_u32(nvs_handle, NVS_KEY_HUE, hue);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving hue: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // commit changes
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error committing NVS: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // close nvs handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Camera settings saved to NVS successfully");
    
    return ESP_OK;
}

/**
 * @brief load camera settings from nvs
 */
esp_err_t app_storage_load_camera_settings(uint32_t *contrast, uint32_t *saturation, 
                                          uint32_t *brightness, uint32_t *hue)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // open nvs namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // load contrast
    err = nvs_get_u32(nvs_handle, NVS_KEY_CONTRAST, contrast);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading contrast: %s", esp_err_to_name(err));
    }
    
    // load saturation
    err = nvs_get_u32(nvs_handle, NVS_KEY_SATURATION, saturation);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading saturation: %s", esp_err_to_name(err));
    }
    
    // load brightness
    err = nvs_get_u32(nvs_handle, NVS_KEY_BRIGHTNESS, brightness);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading brightness: %s", esp_err_to_name(err));
    }
    
    // load hue
    err = nvs_get_u32(nvs_handle, NVS_KEY_HUE, hue);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "Error loading hue: %s", esp_err_to_name(err));
    }
    
    // close nvs handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Camera settings loaded from NVS successfully");
    
    return ESP_OK;
}

/**
 * @brief Save gyroscope setting to NVS
 */
esp_err_t app_storage_save_gyroscope_setting(bool enabled)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // Open NVS namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // Save gyroscope setting
    err = nvs_set_u8(nvs_handle, NVS_KEY_GYROSCOPE, enabled ? 1 : 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error saving gyroscope setting: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Commit changes
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error committing NVS: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Close NVS handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Gyroscope setting saved: %s", enabled ? "On" : "Off");
    
    return ESP_OK;
}

/**
 * @brief Load gyroscope setting from NVS
 */
esp_err_t app_storage_load_gyroscope_setting(bool *enabled)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;
    
    // Open NVS namespace
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }
    
    // Get gyroscope setting
    uint8_t gyroscope_flag = 0;
    err = nvs_get_u8(nvs_handle, NVS_KEY_GYROSCOPE, &gyroscope_flag);
    if (err == ESP_OK) {
        *enabled = (gyroscope_flag == 1);
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        *enabled = false;  // Default to false if not found
        err = ESP_OK;
    } else {
        ESP_LOGE(TAG, "Error getting gyroscope setting: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // Close NVS handle
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "Gyroscope setting loaded: %s", *enabled ? "On" : "Off");
    
    return ESP_OK;
}

/* SD Card and file operations */

static void app_storage_check_sd_card_task(void *pvParameters)
{
    bsp_sdcard_detect_init();
    bool is_sd_card_mounted = false;
    bool usb_msc_initialized = false;
    bool first_pass = true;

    while(1) {
        bool current_is_sd_card_mounted = bsp_sdcard_is_present();
        if(current_is_sd_card_mounted != is_sd_card_mounted) {
            is_sd_card_mounted = current_is_sd_card_mounted;
            if(is_sd_card_mounted) {
                ESP_LOGI(TAG, "SD card mounted");
                bsp_sdcard_mount();

                bsp_display_lock(0);
                ui_extra_set_sd_card_mounted(true);
                bsp_display_unlock();


                if (!usb_msc_initialized) {
                    ESP_LOGI(TAG, "USB MSC initialization");
                    
                    const tinyusb_config_t tusb_cfg = {0};
                    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));
                    
                    usb_msc_initialized = true;
                    ESP_LOGI(TAG, "USB MSC initialization DONE");
                } else {
                    ESP_LOGI(TAG, "USB MSC already initialized");
                }
            } else {
                ESP_LOGI(TAG, "SD card unmounted");
                bsp_sdcard_unmount();

                bsp_display_lock(0);
                ui_extra_set_sd_card_mounted(false);
                bsp_display_unlock();
            }
        }

        if (first_pass) {
            /* Boot enumeration done (mount + USB MSC init): wake the WiFi
             * boot bring-up, which waits for this before touching the
             * shared SDMMC controller via SDIO. */
            first_pass = false;
            if (s_boot_settled != NULL) {
                xSemaphoreGive(s_boot_settled);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    vTaskDelete(NULL);
}

/* SD check task: PSRAM static stack (on-chip SRAM is budgeted) */
static StackType_t *s_sd_check_stack = NULL;
static StaticTask_t s_sd_check_tcb;

/**
 * @brief Initialize storage subsystem
 */
esp_err_t app_storage_init(void) {
    if (s_boot_settled == NULL) {
        s_boot_settled = xSemaphoreCreateBinary();
    }
    s_sd_check_stack = heap_caps_malloc(1024 * 6,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_sd_check_stack == NULL) {
        ESP_LOGE(TAG, "No PSRAM for SD check task stack");
        if (s_boot_settled != NULL) {
            xSemaphoreGive(s_boot_settled);   /* nothing to wait for */
        }
        return ESP_OK;   /* keep the old silent-failure semantics */
    }
    TaskHandle_t t = xTaskCreateStatic(app_storage_check_sd_card_task,
                                       "app_storage_check_sd_card_task",
                                       1024 * 6 / sizeof(StackType_t),
                                       NULL, 5, s_sd_check_stack, &s_sd_check_tcb);
    if (t == NULL) {
        ESP_LOGE(TAG, "Failed to create SD check task");
        if (s_boot_settled != NULL) {
            xSemaphoreGive(s_boot_settled);   /* nothing to wait for */
        }
    }

    return ESP_OK;
}

bool app_storage_wait_boot_settled(uint32_t timeout_ms)
{
    if (s_boot_settled == NULL) {
        return false;
    }
    return xSemaphoreTake(s_boot_settled, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

/* USB MSC helper functions */
static bool _logical_disk_ejected(void)
{
    bool all_ejected = true;

    for (uint8_t i = 0; i < LOGICAL_DISK_NUM; i++) {
        all_ejected &= ejected[i];
    }

    return all_ejected;
}

/* TinyUSB callbacks */

// Invoked when device is mounted
void tud_mount_cb(void)
{
    // Reset the ejection tracking every time we're plugged into USB. This allows for us to battery
    // power the device, eject, unplug and plug it back in to get the drive.
    for (uint8_t i = 0; i < LOGICAL_DISK_NUM; i++) {
        ejected[i] = false;
    }

    ESP_LOGI(TAG, "USB MSC mounted");
    bsp_display_lock(0);
    ui_extra_set_usb_disk_mounted(true);
    bsp_display_unlock();
}

// Invoked when device is unmounted
void tud_umount_cb(void)
{
    ESP_LOGW(TAG, "USB MSC unmounted");
}

// Invoked when usb bus is suspended
// remote_wakeup_en : if host allows us to perform remote wakeup
// USB Specs: Within 7ms, device must draw an average current less than 2.5 mA from bus
void tud_suspend_cb(bool remote_wakeup_en)
{
    ESP_LOGI(TAG, "USB MSC suspended");
    bsp_display_lock(0);
    ui_extra_set_usb_disk_mounted(false);
    bsp_display_unlock();
}

// Invoked when usb bus is resumed
void tud_resume_cb(void)
{
    ESP_LOGW(__func__, "");
}

// Callback invoked when WRITE10 command is completed (status received and accepted by host).
// used to flush any pending cache.
void tud_msc_write10_complete_cb(uint8_t lun)
{
    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return;
    }

    // This write is complete, start the auto reload clock.
    ESP_LOGD(__func__, "");
}

// Invoked when received SCSI_CMD_INQUIRY
// Application fill vendor id, product id and revision with string up to 8, 16, 4 characters respectively
void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4])
{
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return;
    }

    const char vid[] = "ESP";
    const char pid[] = "Mass Storage";
    const char rev[] = "1.0";

    memcpy(vendor_id, vid, strlen(vid));
    memcpy(product_id, pid, strlen(pid));
    memcpy(product_rev, rev, strlen(rev));
}

// Invoked when received Test Unit Ready command.
// return true allowing host to read/write this LUN e.g SD card inserted
bool tud_msc_test_unit_ready_cb(uint8_t lun)
{
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return false;
    }

    if (_logical_disk_ejected()) {
        // Set 0x3a for media not present.
        tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);
        return false;
    }

    return true;
}

// Invoked when received SCSI_CMD_READ_CAPACITY_10 and SCSI_CMD_READ_FORMAT_CAPACITY to determine the disk size
// Application update block count and block size
void tud_msc_capacity_cb(uint8_t lun, uint32_t *block_count, uint16_t *block_size)
{
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return;
    }

    disk_ioctl(s_pdrv, GET_SECTOR_COUNT, block_count);
    disk_ioctl(s_pdrv, GET_SECTOR_SIZE, block_size);
    s_disk_block_size = *block_size;
    ESP_LOGD(__func__, "GET_SECTOR_COUNT = %"PRIu32"，GET_SECTOR_SIZE = %d", *block_count, *block_size);
}

bool tud_msc_is_writable_cb(uint8_t lun)
{
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return false;
    }

    return true;
}

// Invoked when received Start Stop Unit command
// - Start = 0 : stopped power mode, if load_eject = 1 : unload disk storage
// - Start = 1 : active mode, if load_eject = 1 : load disk storage
bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject)
{
    (void) power_condition;

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return false;
    }

    if (load_eject) {
        if (!start) {
            // Eject but first flush.
            if (disk_ioctl(s_pdrv, CTRL_SYNC, NULL) != RES_OK) {
                return false;
            } else {
                ejected[lun] = true;
            }
        } else {
            // We can only load if it hasn't been ejected.
            return !ejected[lun];
        }
    } else {
        if (!start) {
            // Stop the unit but don't eject.
            if (disk_ioctl(s_pdrv, CTRL_SYNC, NULL) != RES_OK) {
                return false;
            }
        }

        // Always start the unit, even if ejected. Whether media is present is a separate check.
    }

    ESP_LOGI(TAG, "USB MSC suspended");
    bsp_display_lock(0);
    ui_extra_set_usb_disk_mounted(false);
    bsp_display_unlock();

    return true;
}

// Callback invoked when received READ10 command.
// Copy disk's data to buffer (up to bufsize) and return number of copied bytes.
int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize)
{
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return 0;
    }

    const uint32_t block_count = bufsize / s_disk_block_size;
    disk_read(s_pdrv, buffer, lba, block_count);
    return block_count * s_disk_block_size;
}

// Callback invoked when received WRITE10 command.
// Process data in buffer to disk's storage and return number of written bytes
int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize)
{
    ESP_LOGD(__func__, "");
    (void) offset;

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return 0;
    }

    const uint32_t block_count = bufsize / s_disk_block_size;
    disk_write(s_pdrv, buffer, lba, block_count);
    return block_count * s_disk_block_size;
}

// Callback invoked when received an SCSI command not in built-in list below
// - READ_CAPACITY10, READ_FORMAT_CAPACITY, INQUIRY, MODE_SENSE6, REQUEST_SENSE
// - READ10 and WRITE10 has their own callbacks
int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void *buffer, uint16_t bufsize)
{
    // read10 & write10 has their own callback and MUST not be handled here
    ESP_LOGD(__func__, "");

    if (lun >= LOGICAL_DISK_NUM) {
        ESP_LOGE(__func__, "invalid lun number %u", lun);
        return 0;
    }

    void const *response = NULL;
    uint16_t resplen = 0;

    // most scsi handled is input
    bool in_xfer = true;

    switch (scsi_cmd[0]) {
    case SCSI_CMD_PREVENT_ALLOW_MEDIUM_REMOVAL:
        // Host is about to read/write etc ... better not to disconnect disk
        resplen = 0;
        break;

    default:
        // Set Sense = Invalid Command Operation
        tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);

        // negative means error -> tinyusb could stall and/or response with failed status
        resplen = -1;
        break;
    }

    // return resplen must not larger than bufsize
    if (resplen > bufsize) {
        resplen = bufsize;
    }

    if (response && (resplen > 0)) {
        if (in_xfer) {
            memcpy(buffer, response, resplen);
        } else {
            // SCSI output
        }
    }

    return resplen;
}