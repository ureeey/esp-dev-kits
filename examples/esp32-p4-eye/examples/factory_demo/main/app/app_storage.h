#ifndef APP_STORAGE_H
#define APP_STORAGE_H

#include "esp_err.h"
#include "ui_extra.h"  // For settings_info_t

/**
 * @brief Initialize storage subsystem
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_storage_init(void);

/**
 * @brief Wait until the boot SD card enumeration has settled
 *
 * The SD check task gives the settle semaphore after its first pass
 * (mount if the card is present + USB MSC init). Used by the WiFi boot
 * bring-up so SDIO traffic starts only after boot SD enumeration on the
 * shared SDMMC controller is done.
 *
 * @param timeout_ms Maximum wait in milliseconds
 * @return true if settled within the timeout, false on timeout / not init
 */
bool app_storage_wait_boot_settled(uint32_t timeout_ms);

/**
 * @brief Save application settings to NVS
 *
 * @param settings Pointer to settings structure
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_storage_save_settings(settings_info_t *settings);

/**
 * @brief Load application settings from NVS
 *
 * @param settings Pointer to settings structure to be filled
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_storage_load_settings(settings_info_t *settings);

/**
 * @brief save camera settings to nvs
 *
 * @param contrast contrast percent
 * @param saturation saturation percent
 * @param brightness brightness percent
 * @param hue hue percent
 * @return ESP_OK success, error code otherwise
 */
esp_err_t app_storage_save_camera_settings(uint32_t contrast, uint32_t saturation,
                                          uint32_t brightness, uint32_t hue);

/**
 * @brief load camera settings from nvs
 *
 * @param contrast pointer to store contrast percent
 * @param saturation pointer to store saturation percent
 * @param brightness pointer to store brightness percent
 * @param hue pointer to store hue percent
 * @return ESP_OK success, error code otherwise
 */
esp_err_t app_storage_load_camera_settings(uint32_t *contrast, uint32_t *saturation,
                                          uint32_t *brightness, uint32_t *hue);

/**
 * @brief Save gyroscope setting to NVS
 *
 * @param enabled Whether gyroscope is enabled
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_storage_save_gyroscope_setting(bool enabled);

/**
 * @brief Load gyroscope setting from NVS
 *
 * @param enabled Pointer to store gyroscope enabled state
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t app_storage_load_gyroscope_setting(bool *enabled);

#endif /* APP_STORAGE_H */
