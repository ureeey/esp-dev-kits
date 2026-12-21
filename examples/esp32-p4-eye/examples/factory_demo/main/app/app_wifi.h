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
 * @brief Boot-time WiFi bring-up (call once from app_main, after storage)
 *
 * A worker waits for the boot SD enumeration to settle (app_storage),
 * then ALWAYS brings up the WiFi stack (+ the web file server started
 * with it, app_web): NVS credentials are used if present, otherwise a
 * built-in default AP is tried (not saved to NVS). This keeps the full
 * feature set pre-allocated at boot; if no AP is reachable it keeps
 * retrying every 5 s in the background.
 */
void app_wifi_boot_autoconnect(void);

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

/**
 * @brief Connect to an AP and store credentials in NVS for auto-connect
 *
 * Brings up WiFi if needed (lazy esp-hosted link), connects to the given AP
 * and saves ssid/password to NVS ("wifi_cfg"). The next time WiFi is brought
 * up the board reconnects automatically. Blocks up to ~15 s waiting for the
 * connection verdict.
 *
 * @param ssid      AP SSID (max 32 chars)
 * @param password  AP password (max 64 chars)
 * @return ESP_OK on connected (IP obtained),
 *         ESP_ERR_INVALID_STATE if disconnected (bad password / AP out of range),
 *         ESP_ERR_TIMEOUT if no verdict within 15 s,
 *         ESP_FAIL if WiFi bring-up failed
 */
esp_err_t app_wifi_connect(const char *ssid, const char *password);

/**
 * @brief Disconnect and erase stored credentials (stops auto-connect / retry)
 *
 * @return ESP_OK on success
 */
esp_err_t app_wifi_forget(void);

/**
 * @brief Whether WiFi is currently connected with an IP address
 */
bool app_wifi_is_connected(void);

/**
 * @brief Copy the current STA IP address to buf ("-" if not connected)
 */
void app_wifi_get_ip(char *buf, size_t len);

/**
 * @brief Copy the last connected SSID to buf ("" if never connected /
 *        currently disconnected)
 *
 * Filled when a connection is started (console / QR / auto-connect) and
 * cleared on disconnect — used by the main page WiFi status chip.
 */
void app_wifi_get_ssid(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
