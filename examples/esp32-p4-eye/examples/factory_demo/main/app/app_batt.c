/*
 * app_batt.c - battery voltage monitor (ADC2 channel 0 = GPIO49)
 *
 * ESP32-P4X-EYE V2.4 hardware (schematic pages 2 and 5):
 *   VBAT -> R15 1M -> BAT_MEAS_ADC / BAT_ADC -> R16 332K -> GND
 *   BAT_ADC is routed to P4 pin 92 = GPIO49 = ADC2_CH0 (ADC_UNIT_2,
 *   ADC_CHANNEL_0, see soc/adc_channel.h: ADC2_GPIO49_CHANNEL 0).
 *   4.2 V battery -> ~1.05 V at the pin.
 *
 * NOTE: the esp-bsp helper bsp_voltage_battery_get() uses ADC_UNIT_2
 * channel 2 (GPIO51) and a x2 divider, which does NOT match the V2.4
 * schematic (GPIO51 is CNN_GPIO51 there), so it must not be used.
 *
 * The divider has a high Thevenin impedance (1M || 332K ~= 249 kOhm) and
 * no filter capacitor at the ADC node, so the SAR reading may be slightly
 * low or noisy. Samples are averaged and BATT_TRIM can be used to
 * calibrate against a multimeter reading at the battery connector.
 *
 * Sampling is on demand (cached for 1 s): the main page 1 Hz UI timer and
 * the console 'batt' command call into this module. No task is created and
 * the ADC oneshot driver needs only a small amount of internal heap.
 */
#include <string.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "app_batt.h"

/* ADC pin / channel (V2.4 schematic) */
#define BATT_ADC_UNIT       ADC_UNIT_2
#define BATT_ADC_CHANNEL    ADC_CHANNEL_0   /* GPIO49 = ADC2_CH0 */
#define BATT_ADC_ATTEN      ADC_ATTEN_DB_12
#define BATT_ADC_BITWIDTH   ADC_BITWIDTH_DEFAULT

/* Divider: VBAT -- R15 1M -- BAT_ADC -- R16 332K -- GND */
#define BATT_DIV_NUM        1332
#define BATT_DIV_DEN        332
/* Empirical trim (1.0 = pure resistor ratio); adjust after comparing with
 * a multimeter at the battery connector: trim = V_meter / V_reported. */
#define BATT_TRIM           1.0f

#define BATT_SAMPLE_COUNT   16
#define BATT_CACHE_MS       1000
#define BATT_VALID_MIN_MV   2500
#define BATT_VALID_MAX_MV   4500
#define BATT_LOW_LOG_MS     60000
#define BATT_ERR_LOG_MS     10000

/* Rough full-scale for the uncalibrated fallback at 12 dB attenuation */
#define BATT_FALLBACK_FS_MV 3100

static const char *TAG = "app_batt";

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t s_cali = NULL;
static SemaphoreHandle_t s_lock = NULL;
static StaticSemaphore_t s_lock_buf;

static app_batt_reading_t s_latest;
static int64_t s_last_low_log_ms = 0;
static int64_t s_last_err_log_ms = 0;

/* Take a fresh sample. Caller must hold s_lock. */
static void batt_sample_locked(int64_t now_ms)
{
    app_batt_reading_t r = {0};
    r.sample_ms = now_ms;

    if (s_adc == NULL) {
        s_latest = r;
        return;
    }

    int32_t sum = 0;
    int ok = 0;
    for (int i = 0; i < BATT_SAMPLE_COUNT; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc, BATT_ADC_CHANNEL, &raw) == ESP_OK) {
            sum += raw;
            ok++;
        }
    }
    if (ok == 0) {
        if (s_last_err_log_ms == 0 || (now_ms - s_last_err_log_ms) >= BATT_ERR_LOG_MS) {
            ESP_LOGW(TAG, "ADC read failed");
            s_last_err_log_ms = now_ms;
        }
        s_latest = r;
        return;
    }

    int raw_avg = sum / ok;
    int adc_mv = 0;
    esp_err_t ret = ESP_FAIL;
    if (s_cali != NULL) {
        ret = adc_cali_raw_to_voltage(s_cali, raw_avg, &adc_mv);
    }
    if (ret != ESP_OK) {
        /* Uncalibrated fallback (should not happen on a normal P4) */
        adc_mv = raw_avg * BATT_FALLBACK_FS_MV / 4095;
    }

    int vbat_mv = (int)((float)adc_mv * (float)BATT_DIV_NUM /
                        (float)BATT_DIV_DEN * BATT_TRIM + 0.5f);

    r.adc_mv = adc_mv;
    r.raw = raw_avg;
    r.samples = (uint8_t)ok;
    r.vbat_mv = vbat_mv;
    r.valid = (vbat_mv >= BATT_VALID_MIN_MV && vbat_mv <= BATT_VALID_MAX_MV);
    s_latest = r;

    if (!r.valid) {
        if (s_last_err_log_ms == 0 || (now_ms - s_last_err_log_ms) >= BATT_ERR_LOG_MS) {
            ESP_LOGW(TAG, "battery reading out of range (%d mV, adc %d mV, raw %d)",
                     vbat_mv, adc_mv, raw_avg);
            s_last_err_log_ms = now_ms;
        }
    } else if (vbat_mv < APP_BATT_LOW_MV) {
        if (s_last_low_log_ms == 0 || (now_ms - s_last_low_log_ms) >= BATT_LOW_LOG_MS) {
            ESP_LOGW(TAG, "battery low: %d.%03d V (threshold %d mV) - charge soon",
                     vbat_mv / 1000, vbat_mv % 1000, APP_BATT_LOW_MV);
            s_last_low_log_ms = now_ms;
        }
    }
}

esp_err_t app_batt_init(void)
{
    if (s_adc != NULL) {
        return ESP_OK;   /* idempotent */
    }

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    }

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = BATT_ADC_UNIT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&unit_cfg, &s_adc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC unit init failed: %s", esp_err_to_name(ret));
        s_adc = NULL;
        return ret;
    }

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BATT_ADC_ATTEN,
        .bitwidth = BATT_ADC_BITWIDTH,
    };
    ret = adc_oneshot_config_channel(s_adc, BATT_ADC_CHANNEL, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC channel config failed: %s", esp_err_to_name(ret));
        adc_oneshot_del_unit(s_adc);
        s_adc = NULL;
        return ret;
    }

    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = BATT_ADC_UNIT,
        .chan = BATT_ADC_CHANNEL,
        .atten = BATT_ADC_ATTEN,
        .bitwidth = BATT_ADC_BITWIDTH,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC calibration unavailable (%s), using raw scaling",
                 esp_err_to_name(ret));
        s_cali = NULL;
    }

    ESP_LOGI(TAG, "battery ADC on ADC2_CH0 (GPIO49), divider x%.3f, %d samples",
             (float)BATT_DIV_NUM / (float)BATT_DIV_DEN, BATT_SAMPLE_COUNT);
    return ESP_OK;
}

bool app_batt_get_reading(app_batt_reading_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (s_lock == NULL) {
        return false;   /* not initialized yet */
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (s_latest.sample_ms == 0 || (now_ms - s_latest.sample_ms) >= BATT_CACHE_MS) {
        batt_sample_locked(now_ms);
    }
    *out = s_latest;
    xSemaphoreGive(s_lock);
    return out->sample_ms != 0;
}

bool app_batt_sample_now(app_batt_reading_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (s_lock == NULL) {
        return false;   /* not initialized yet */
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    batt_sample_locked(esp_timer_get_time() / 1000);
    *out = s_latest;
    xSemaphoreGive(s_lock);
    return out->sample_ms != 0;
}
