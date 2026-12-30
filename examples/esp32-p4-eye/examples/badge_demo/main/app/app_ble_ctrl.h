/*
 * app_ble_ctrl.h - BLE central control for the electronic badge demo.
 *
 * The BT controller lives on the on-board ESP32-C6 and is reached over
 * esp-hosted SDIO; NimBLE runs on the ESP32-P4.  This module owns:
 *   - scanning and pairing (one active connection, up to 5 saved devices)
 *   - NVS persistence of paired devices + the current device
 *   - automatic reconnect to the current device at boot / after link loss
 *   - three treadmill control commands (1 = pause, 2 = resume, 3 = stop/end)
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_CTRL_MAX_PAIRED    5
#define BLE_CTRL_MAX_SCAN      20
#define BLE_CTRL_NAME_LEN      32

typedef struct {
    uint8_t addr[6];                 /* NimBLE address byte order (LSB first) */
    uint8_t addr_type;               /* ble_addr_t.type */
    char    name[BLE_CTRL_NAME_LEN];
} ble_ctrl_dev_t;

/** @brief Load the paired-device store and start the BLE bring-up worker. */
esp_err_t app_ble_ctrl_init(void);

/** @brief True once the NimBLE host is synced with the C6 controller. */
bool app_ble_ctrl_is_ready(void);

/** @brief True if the one-shot BLE bring-up failed. */
bool app_ble_ctrl_is_failed(void);

/* ---------- scanning ---------- */

/**
 * @brief Enter scan mode (pauses automatic reconnect) and start a scan.
 * Safe to call before the stack is ready: the scan begins once it is ready.
 */
esp_err_t app_ble_ctrl_scan_start(void);

/** @brief Leave scan mode (cancels an in-progress scan). */
void app_ble_ctrl_scan_stop(void);

/** @brief True while a scan is active or queued to start. */
bool app_ble_ctrl_is_scanning(void);

/** @brief Number of scan results from the latest scan. */
int app_ble_ctrl_scan_count(void);

/** @brief Copy a scan result; returns false for an invalid index. */
bool app_ble_ctrl_scan_get(int idx, ble_ctrl_dev_t *out, int8_t *rssi);

/**
 * @brief Connect/pair to a scan result (by index).
 * Non-blocking: progress is reported by is_connecting()/is_connected().
 */
esp_err_t app_ble_ctrl_connect_scan_dev(int idx);

/* ---------- connection state ---------- */

/** @brief True while a manual or automatic connect attempt is in progress. */
bool app_ble_ctrl_is_connecting(void);

/** @brief True when a BLE link is established. */
bool app_ble_ctrl_is_connected(void);

/** @brief True when the established BLE link is to the given device. */
bool app_ble_ctrl_connected_is(const ble_ctrl_dev_t *dev);

/** @brief Human-readable name (or MAC) of the connected device, "" if none. */
void app_ble_ctrl_get_connected_name(char *buf, size_t len);

/* ---------- GATT (treadmill command/notify characteristics) ---------- */

/**
 * @brief True once the treadmill service (0xFE70), command char (0001), notify
 *        char (0002) and CCCD are found and notifications are enabled.
 */
bool app_ble_ctrl_is_gatt_ready(void);

/** @brief True when GATT discovery or enabling notifications failed. */
bool app_ble_ctrl_is_gatt_failed(void);

/** @brief True when GATT is ready and the notify subscription is active. */
bool app_ble_ctrl_is_notify_enabled(void);

/** @brief Dump the last discovered GATT service/characteristic/descriptor table. */
void app_ble_ctrl_dump_gatt(void);

/**
 * @brief True while a command is awaiting its notify feedback or queued behind one.
 * @param cmd_id optional: pending command id (1..3)
 */
bool app_ble_ctrl_get_pending_cmd(int *cmd_id);

typedef enum {
    BLE_CMD_FB_SOURCE_NONE = 0,
    BLE_CMD_FB_SOURCE_NOTIFY,       /* notify value 0x01 success / 0x00 failure */
    BLE_CMD_FB_SOURCE_LOCAL_SEND,   /* local write-no-rsp call failed */
    BLE_CMD_FB_SOURCE_TIMEOUT,      /* no valid notify within timeout */
    BLE_CMD_FB_SOURCE_DISCONNECT,   /* disconnected while awaiting notify */
} ble_cmd_feedback_source_t;

/**
 * @brief Last command result: 1 = success, 0 = failure.
 *
 * @param seq    optional: monotonically increasing feedback sequence number
 * @param cmd_id optional: command id (1..3)
 * @param result optional: 1 success, 0 failure
 * @param source optional: where the result came from
 * @return true if at least one feedback has been produced.
 */
bool app_ble_ctrl_get_cmd_feedback(uint32_t *seq, int *cmd_id, int *result,
                                   ble_cmd_feedback_source_t *source);

/* ---------- paired device store ---------- */

int app_ble_ctrl_paired_count(void);

/**
 * @brief Copy a saved paired device.
 * @param is_current   optional: this is the saved "current" device
 * @param is_connected optional: this device currently has an active link
 */
bool app_ble_ctrl_paired_get(int idx, ble_ctrl_dev_t *out,
                             bool *is_current, bool *is_connected);

/** @brief Delete a paired device (disconnects it if currently connected). */
esp_err_t app_ble_ctrl_delete_paired(int idx);

/** @brief 0-based index of the current saved device, or -1 if none. */
int app_ble_ctrl_current_index(void);

/**
 * @brief Select a saved device as current and connect/switch to it.
 *
 * The selection is persisted to NVS by the BLE worker.  If already connected
 * to the device this is a no-op; an in-flight connect/scan is superseded.
 */
esp_err_t app_ble_ctrl_select_paired(int idx);

/** @brief Format a display name: advertised name, or MAC if the name is empty. */
void app_ble_ctrl_format_name(const ble_ctrl_dev_t *dev, char *buf, size_t len);

/* ---------- control commands ---------- */

/**
 * @brief Send a treadmill command (1..3: pause / resume / stop or end run).
 *
 * Writes one byte 0x01/0x02/0x03 to the treadmill command characteristic
 * (WRITE NO RESPONSE) and waits for the notify feedback on characteristic
 * 0002 (0x01 = success, 0x00 = failure).  Feedback is reported through
 * app_ble_ctrl_get_cmd_feedback().
 */
esp_err_t app_ble_ctrl_send_cmd(int cmd_id);

#ifdef __cplusplus
}
#endif
