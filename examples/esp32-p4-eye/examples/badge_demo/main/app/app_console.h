/*
 * app_console.h - serial console REPL (USB-Serial/JTAG) for the badge demo.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the esp_console REPL on the USB-Serial/JTAG port.
 *
 * The REPL runs on a PSRAM-backed task stack. Commands:
 *   help, restart, version, free, tasks, log_level
 *   ble  [status|scan [secs]|list|paired|connect <n>|delete <n>|cmd <1|2|3>]
 *   key  <menu|up|down|press>
 *   wheel <up|down>
 */
esp_err_t app_console_init(void);

#ifdef __cplusplus
}
#endif
