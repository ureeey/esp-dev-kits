/*
 * app_wifi.h - WiFi over esp-hosted (on-board ESP32-C6 co-processor)
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the esp-hosted link and WiFi STA
 *
 * Brings up the UART link to the on-board ESP32-C6, initializes the
 * hosted WiFi feature, netif and esp_wifi in STA mode.
 *
 * @return ESP_OK on success
 */
esp_err_t app_wifi_init(void);

/**
 * @brief Scan for nearby WiFi APs and print the list to stdout
 *
 * @return 0 on success, non-zero on failure
 */
int app_wifi_scan(void);

#ifdef __cplusplus
}
#endif
