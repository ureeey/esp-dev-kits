/*
 * app_console.h - Serial console (esp_console REPL on UART0)
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the serial console REPL
 *
 * Starts an esp_console REPL on UART0 (shared with log output).
 * Commands: help, restart, version, free, tasks, log_level, sd, wifi
 *
 * @return ESP_OK on success
 */
esp_err_t app_console_init(void);

#ifdef __cplusplus
}
#endif
