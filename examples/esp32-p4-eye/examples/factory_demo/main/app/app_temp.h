#ifndef APP_TEMP_H
#define APP_TEMP_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Latest MAX6675 reading snapshot (updated by the 4 Hz sampling task)
 */
typedef struct {
    bool     valid;        /*!< SPI response sane (raw != 0x0000 / 0xFFFF) */
    bool     open_fault;   /*!< Thermocouple open (MAX6675 D2 bit) */
    float    temp_c;       /*!< Temperature in deg C (0.25 C steps); meaningful when valid && !open_fault */
    uint16_t raw;          /*!< Raw 16-bit word from the last read */
    int64_t  sample_ms;    /*!< esp_timer_get_time()/1000 of the read (0 = no sample yet) */
} app_temp_reading_t;

/**
 * @brief Initialize the MAX6675 temperature sensor module
 *
 * Drives GPIO10 high as the module's 3.3 V supply (the module has no LDO
 * and the J22 header only carries 4.3-5 V; SO high would otherwise exceed
 * the ESP32-P4 GPIO 3.6 V absolute maximum), sets up SPI3
 * (CS=GPIO8, SCK=GPIO7, SO=GPIO6) and starts the 4 Hz sampling task on a
 * PSRAM stack.
 *
 * @return ESP_OK on success
 */
esp_err_t app_temp_init(void);

/**
 * @brief Copy the latest reading snapshot
 *
 * @param out Destination (must not be NULL)
 * @return true if at least one sample has been taken, false otherwise
 */
bool app_temp_get_reading(app_temp_reading_t *out);

/**
 * @brief Start writing recipe_<session_id>.temp.csv for a recording session
 *
 * The sampling task writes one row per read, 4 rows/s ("t_ms,temp_c", t_ms
 * relative to start_ms — the recording start timestamp, same time base as
 * the video PTS). Fault samples (open thermocouple / no response) are skipped.
 * Call app_temp_session_stop() to close the CSV and write
 * recipe_<session_id>.meta.json.
 *
 * @param session_id Session number (same N as recipe_<N>.mp4)
 * @param start_ms   Recording start timestamp (esp_timer_get_time()/1000)
 */
void app_temp_session_start(int session_id, uint32_t start_ms);

/**
 * @brief End the active session: close the CSV and write meta.json
 */
void app_temp_session_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_TEMP_H */
