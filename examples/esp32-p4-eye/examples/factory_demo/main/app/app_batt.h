#ifndef APP_BATT_H
#define APP_BATT_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Low-battery warning threshold (VBAT millivolts) */
#define APP_BATT_LOW_MV    3500

/**
 * @brief Latest battery voltage reading snapshot
 */
typedef struct {
    bool     valid;        /*!< ADC read OK and VBAT within the plausible range */
    int      vbat_mv;      /*!< Battery voltage in millivolts (divider-scaled) */
    int      adc_mv;       /*!< Calibrated ADC pin voltage in millivolts */
    int      raw;          /*!< Average raw ADC code (12-bit) */
    uint8_t  samples;      /*!< Number of samples averaged */
    int64_t  sample_ms;    /*!< esp_timer_get_time()/1000 of the sample (0 = no sample) */
} app_batt_reading_t;

/**
 * @brief Initialize the battery voltage ADC
 *
 * ESP32-P4X-EYE V2.4: VBAT -> R15 1M -> BAT_ADC -> R16 332K -> GND,
 * BAT_ADC is wired to GPIO49 (ADC_UNIT_2 / ADC_CHANNEL_0, 12 dB atten).
 * Ratio = (1000K + 332K) / 332K ~= 4.012. No new task is created; samples
 * are taken on demand and cached for 1 s.
 *
 * @return ESP_OK on success
 */
esp_err_t app_batt_init(void);

/**
 * @brief Get the latest reading, sampling again if the cache is older than 1 s
 *
 * @param out Destination (must not be NULL)
 * @return true if a sample has been taken (check out->valid), false otherwise
 */
bool app_batt_get_reading(app_batt_reading_t *out);

/**
 * @brief Force an immediate sample (used by the 'batt' console command)
 *
 * @param out Destination (must not be NULL)
 * @return true if a sample has been taken (check out->valid), false otherwise
 */
bool app_batt_sample_now(app_batt_reading_t *out);

#ifdef __cplusplus
}
#endif

#endif /* APP_BATT_H */
