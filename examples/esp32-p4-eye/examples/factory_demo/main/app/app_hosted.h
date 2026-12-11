/*
 * app_hosted.h - shared esp-hosted SDIO link bring-up (WiFi and BLE)
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Bring up the esp-hosted SDIO link to the on-board ESP32-C6
 *
 * One-shot and idempotent: the first caller (WiFi or BLE path) starts the
 * link; later calls return immediately. Not started at boot
 * (CONFIG_ESP_HOSTED_AUTO_CALL_INIT_BEFORE_APP_MAIN=n) so SD card
 * enumeration runs without SDIO traffic on the shared SDMMC controller.
 *
 * @return ESP_OK if the link is up, ESP_FAIL if the bring-up attempt failed
 */
esp_err_t app_hosted_ensure_link(void);

#ifdef __cplusplus
}
#endif
