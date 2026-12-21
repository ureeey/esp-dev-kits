/*
 * app_web.h - read-only web file server (esp_http_server)
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the web file server (idempotent)
 *
 * Called from app_wifi_init() after the WiFi stack is up (lwIP
 * initialized). Once the board has an IP, a browser on the LAN can list
 * and download the SD-card files:
 *   GET /                     embedded HTML page (list + multi-select)
 *   GET /api/list             JSON list of SD-card files
 *   GET /api/download?name=x  single-file streamed download
 *   GET /api/zip?names=a,b,c  STORE-mode zip stream of several files
 *
 * @return ESP_OK on success (already started also returns ESP_OK)
 */
esp_err_t app_web_start(void);

#ifdef __cplusplus
}
#endif
