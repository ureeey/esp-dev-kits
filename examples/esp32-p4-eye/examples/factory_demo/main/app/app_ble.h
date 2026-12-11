/*
 * app_ble.h - BLE central over esp-hosted (BT controller on the C6,
 * NimBLE host on the P4). Scans for and connects to BLE scales.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_BLE_MAX_DEVICES   10   /* scan result capacity */

/**
 * @brief Lazy BLE bring-up: SDIO link + hosted BT controller + NimBLE host.
 * First call starts everything (takes a few seconds); later calls return
 * immediately. Never started at boot.
 *
 * @return ESP_OK once the stack is up, ESP_FAIL if bring-up failed
 */
esp_err_t app_ble_init(void);

/** @return true if the NimBLE stack is up and synced */
bool app_ble_is_up(void);

/**
 * @brief Scan for nearby BLE devices (blocking, up to duration_ms).
 * Results are stored internally; access with the getters below.
 * Safe to call from a UI helper task or the console REPL.
 *
 * @param duration_ms Scan window (advised >= 2000)
 * @return number of devices found (>= 0), -1 on failure
 */
int app_ble_scan(uint32_t duration_ms);

/** @return number of devices from the last scan */
int app_ble_get_dev_count(void);

/**
 * @brief Get one device from the last scan.
 * @return true if idx is valid
 */
bool app_ble_get_dev(int idx, char *name, size_t name_len,
                     uint8_t addr[6], int8_t *rssi);

/**
 * @brief Connect to a scanned device (by scan index). Non-blocking;
 * connection progress is reported through status/logs.
 *
 * @return ESP_OK if the connect command was accepted
 */
esp_err_t app_ble_connect(int dev_idx);

/** @brief Disconnect a specific connection (idx 0..2) or all (-1). */
esp_err_t app_ble_disconnect(int idx);

/** @return number of currently connected devices */
int app_ble_get_connected_count(void);

/** @return last parsed weight in grams from any scale, or 0 if none yet */
int app_ble_get_last_weight_grams(void);

/**
 * @brief One-line human-readable status for the UI:
 * "3 devices, 1 connected" / "last: 512 g" / scan/connect progress.
 */
void app_ble_status_str(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
