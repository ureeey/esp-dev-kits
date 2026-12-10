/*
 * app_wifi.h - WiFi over esp-hosted (on-board ESP32-C6 co-processor)
 */

#pragma once

#include "esp_err.h"
#include "esp_wifi.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the esp-hosted link and WiFi STA
 *
 * Brings up the SDIO link to the on-board ESP32-C6, initializes the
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

/**
 * @brief Scan and return up to 10 APs sorted by RSSI (strongest first)
 *
 * @param[out] records  Pointer to allocated array; caller must free()
 * @param[out] num      Number of valid records (max 10)
 * @return 0 on success, non-zero on failure
 */
int app_wifi_scan_sorted(wifi_ap_record_t **records, uint16_t *num);

#ifdef __cplusplus
}
#endif
