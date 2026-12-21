/*
 * app_temp.c - MAX6675 K-type thermocouple temperature sensor
 *
 * Wiring (J22 header; the module is a MAX6675 board WITHOUT a 3.3V LDO):
 *   VCC <- GPIO10  (output high = 3.3 V "supply" GPIO)
 *   GND <- J22 GND
 *   CS  -> GPIO8, SCK -> GPIO7, SO -> GPIO6   (SPI3, mode 0, 1 MHz)
 *
 * Why the module is powered from a GPIO instead of the header's VCC_5V
 * (measured 4.3 V): the MAX6675 SO output drives VCC level, and the
 * ESP32-P4 GPIO absolute maximum is 3.6 V (datasheet Table 5-1; GPIO6-10
 * are on the VDD_LP domain, recommended 3.3 V). At 3.3 V supply the SO
 * output is 3.3 V (safe) and the MAX6675 input threshold VIH = 0.7 x VCC
 * = 2.31 V is well met by the P4 output high. MAX6675 supply current is
 * only 0.7 mA typ / 1.5 mA max, far below a GPIO's drive capability.
 *
 * MAX6675 readout: 16 bits, MSB first:
 *   D15      dummy sign bit (0)
 *   D14..D3  12-bit temperature, 0.25 C/LSB (0 .. 1023.75 C)
 *   D2       1 = thermocouple open
 *   D1       device ID (0)
 *   D0       three-state
 * Conversion time is 170-220 ms. CS high starts a conversion; CS low
 * enables the serial readout (and stops the conversion in progress). Each
 * 16-bit SPI transaction drives CS low, clocks the word out and returns
 * CS high, starting the next conversion. The 4 Hz poll (250 ms) sits just
 * above the 220 ms max conversion time — polling any faster would abort
 * conversions in progress and return stale/invalid data.
 */
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp/esp-bsp.h"

#include "app_temp.h"

#define TEMP_PWR_GPIO       GPIO_NUM_10   /* 3.3 V supply for the module (no LDO) */
#define TEMP_CS_GPIO        GPIO_NUM_8
#define TEMP_SCK_GPIO       GPIO_NUM_7
#define TEMP_SO_GPIO        GPIO_NUM_6

#define TEMP_POLL_MS        250           /* 4 Hz sampling (conversion max 220 ms) */
#define TEMP_PWR_SETTLE_MS  300           /* power-on reset + first conversion (220 ms max) */
#define TEMP_MIN_READ_MS    250           /* >= conversion time: keep readbacks valid */
#define TEMP_FAULT_LOG_MS   10000         /* fault log throttle */

#define TEMP_DIR            BSP_SD_MOUNT_POINT "/esp32_p4_mp4_save"
#define TEMP_TASK_STACK_SIZE 4096         /* PSRAM stack */

static const char *TAG = "app_temp";

static spi_device_handle_t s_spi = NULL;
static TaskHandle_t s_task = NULL;
static StackType_t *s_task_stack = NULL;
static StaticTask_t s_task_tcb;
static uint8_t s_rx_buf[2];   /* internal RAM: SPI polling buffer (not the PSRAM stack) */

/* Latest-reading snapshot, shared with UI and console. */
static portMUX_TYPE s_reading_mux = portMUX_INITIALIZER_UNLOCKED;
static app_temp_reading_t s_latest;

/* Session request (set by the recorder, consumed by the temp task). */
static portMUX_TYPE s_req_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_req_active = false;
static int s_req_session = -1;
static uint32_t s_req_t0_ms = 0;

/* Session state owned by the temp task. */
static FILE *s_csv = NULL;
static int s_cur_session = -1;
static uint32_t s_cur_t0_ms = 0;
static uint32_t s_cur_rows = 0;
static bool s_cur_csv_ok = false;
static int64_t s_last_read_ms = 0;
static int64_t s_last_fault_log_ms = 0;
static bool s_fault_logged = false;

static void temp_publish(const app_temp_reading_t *r)
{
    taskENTER_CRITICAL(&s_reading_mux);
    s_latest = *r;
    taskEXIT_CRITICAL(&s_reading_mux);
}

bool app_temp_get_reading(app_temp_reading_t *out)
{
    if (out == NULL) {
        return false;
    }
    taskENTER_CRITICAL(&s_reading_mux);
    *out = s_latest;
    taskEXIT_CRITICAL(&s_reading_mux);
    return out->sample_ms != 0;
}

/* One 16-bit SPI transaction. Fills r; valid=false on a bus error or a
 * stuck-low/stuck-high MISO (0x0000 / 0xFFFF). */
static void temp_read_sensor(app_temp_reading_t *r, int64_t now_ms)
{
    memset(r, 0, sizeof(*r));
    r->sample_ms = now_ms;
    if (s_spi == NULL) {
        return;
    }

    s_rx_buf[0] = 0;
    s_rx_buf[1] = 0;
    spi_transaction_t t = {
        .rx_buffer = s_rx_buf,
        .length = 16,
    };
    if (spi_device_polling_transmit(s_spi, &t) != ESP_OK) {
        return;
    }

    uint16_t raw = ((uint16_t)s_rx_buf[0] << 8) | s_rx_buf[1];
    r->raw = raw;
    if (raw == 0x0000 || raw == 0xFFFF) {
        /* MISO stuck low/high: module unpowered or not wired */
        return;
    }
    r->valid = true;
    r->open_fault = (raw & 0x0004) != 0;
    int quarters = (raw >> 3) & 0x0FFF;
    r->temp_c = quarters * 0.25f;
}

/* Rate-limited fault logging: one warning per fault episode, repeating
 * every TEMP_FAULT_LOG_MS while the fault persists, plus a recovery log. */
static void temp_log_fault(int64_t now_ms, const app_temp_reading_t *r)
{
    bool fault = !r->valid || r->open_fault;
    if (!fault) {
        if (s_fault_logged) {
            ESP_LOGI(TAG, "MAX6675 recovered: %.2f C", (double)r->temp_c);
            s_fault_logged = false;
        }
        return;
    }
    if (s_fault_logged && (now_ms - s_last_fault_log_ms) < TEMP_FAULT_LOG_MS) {
        return;
    }
    s_last_fault_log_ms = now_ms;
    s_fault_logged = true;
    if (!r->valid) {
        ESP_LOGW(TAG, "MAX6675 no response (raw=0x%04x) - check module power/wiring", r->raw);
    } else {
        ESP_LOGW(TAG, "MAX6675 open thermocouple (raw=0x%04x)", r->raw);
    }
}

/* Close the active session: close the CSV and write recipe_<N>.meta.json
 * (same session layout as the 'sample' console command). */
static void temp_session_close(int64_t now_ms)
{
    if (s_csv != NULL) {
        fclose(s_csv);
        s_csv = NULL;
    }
    uint32_t dur = (now_ms > (int64_t)s_cur_t0_ms) ? (uint32_t)(now_ms - s_cur_t0_ms) : 0;

    if (s_cur_csv_ok) {
        ESP_LOGI(TAG, "session %d: temp log closed (%lu rows, %lu ms)",
                 s_cur_session, (unsigned long)s_cur_rows, (unsigned long)dur);

        char path[96];
        snprintf(path, sizeof(path), TEMP_DIR "/recipe_%d.meta.json", s_cur_session);
        FILE *mf = fopen(path, "w");
        if (mf != NULL) {
            fprintf(mf,
                    "{\n"
                    "  \"session_id\": %d,\n"
                    "  \"source\": \"device\",\n"
                    "  \"duration_ms\": %lu,\n"
                    "  \"sample_rate_hz\": 4,\n"
                    "  \"video\": \"recipe_%d.mp4\",\n"
                    "  \"streams\": {\n"
                    "    \"temp\": {\"file\": \"recipe_%d.temp.csv\", \"unit\": \"C\"}\n"
                    "  }\n"
                    "}\n",
                    s_cur_session, (unsigned long)dur, s_cur_session, s_cur_session);
            fclose(mf);
        } else {
            ESP_LOGW(TAG, "cannot write meta: %s", path);
        }
    }

    s_cur_session = -1;
    s_cur_rows = 0;
    s_cur_csv_ok = false;
}

static void temp_session_open(int session, uint32_t t0_ms)
{
    s_cur_session = session;
    s_cur_t0_ms = t0_ms;
    s_cur_rows = 0;
    s_cur_csv_ok = false;

    struct stat st;
    if (stat(TEMP_DIR, &st) != 0 && mkdir(TEMP_DIR, 0755) != 0) {
        ESP_LOGE(TAG, "session %d: cannot create %s", session, TEMP_DIR);
        return;
    }

    char path[96];
    snprintf(path, sizeof(path), TEMP_DIR "/recipe_%d.temp.csv", session);
    s_csv = fopen(path, "w");
    if (s_csv == NULL) {
        ESP_LOGE(TAG, "session %d: cannot open %s", session, path);
        return;
    }
    fprintf(s_csv, "t_ms,temp_c\n");
    fflush(s_csv);
    s_cur_csv_ok = true;
    ESP_LOGI(TAG, "session %d: logging temp to %s", session, path);
}

/* Reconcile the task-owned session state with the requested one. A new
 * session pulls the next read forward (still >= TEMP_MIN_READ_MS after the
 * previous read, since a read aborts the conversion in progress). */
static void temp_session_sync(int64_t now_ms, int64_t *next_read_ms)
{
    bool want_active;
    int want_session;
    uint32_t want_t0;

    taskENTER_CRITICAL(&s_req_mux);
    want_active = s_req_active;
    want_session = s_req_session;
    want_t0 = s_req_t0_ms;
    taskEXIT_CRITICAL(&s_req_mux);

    if (want_active) {
        if (s_cur_session != want_session) {
            if (s_cur_session >= 0) {
                temp_session_close(now_ms);
            }
            temp_session_open(want_session, want_t0);
            int64_t soon = s_last_read_ms + TEMP_MIN_READ_MS;
            if (soon < now_ms) {
                soon = now_ms;
            }
            if (soon < *next_read_ms) {
                *next_read_ms = soon;
            }
        }
    } else if (s_cur_session >= 0) {
        temp_session_close(now_ms);
    }
}

static void temp_task(void *arg)
{
    /* GPIO10 was just driven high: wait for the MAX6675 power-on reset and
     * its first conversion (220 ms max) before the first read. */
    vTaskDelay(pdMS_TO_TICKS(TEMP_PWR_SETTLE_MS));

    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t next_read_ms = now_ms;
    s_last_read_ms = now_ms - TEMP_POLL_MS;

    for (;;) {
        now_ms = esp_timer_get_time() / 1000;

        temp_session_sync(now_ms, &next_read_ms);

        if (now_ms >= next_read_ms) {
            app_temp_reading_t r;
            temp_read_sensor(&r, now_ms);
            temp_publish(&r);
            s_last_read_ms = now_ms;
            temp_log_fault(now_ms, &r);

            if (s_csv != NULL && r.valid && !r.open_fault) {
                uint32_t t_ms = (now_ms > (int64_t)s_cur_t0_ms)
                                    ? (uint32_t)(now_ms - s_cur_t0_ms) : 0;
                fprintf(s_csv, "%lu,%.2f\n", (unsigned long)t_ms, (double)r.temp_c);
                fflush(s_csv);
                s_cur_rows++;
            }
            next_read_ms = now_ms + TEMP_POLL_MS;
        }

        int64_t wait_ms = next_read_ms - esp_timer_get_time() / 1000;
        if (wait_ms < 1) {
            wait_ms = 1;
        }
        /* Wakes early on session start/stop requests from the recorder */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
    }
}

esp_err_t app_temp_init(void)
{
    if (s_task != NULL) {
        return ESP_OK;   /* idempotent */
    }

    /* 3.3 V supply for the module via GPIO10 (see file header) */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << TEMP_PWR_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&io);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "power GPIO config failed: %s", esp_err_to_name(ret));
        return ret;
    }
    gpio_set_level(TEMP_PWR_GPIO, 1);

    /* SPI3 (SPI2 is the LCD); read-only sensor: no MOSI */
    spi_bus_config_t buscfg = {
        .mosi_io_num = -1,
        .miso_io_num = TEMP_SO_GPIO,
        .sclk_io_num = TEMP_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4,
    };
    ret = spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI3 bus init failed: %s", esp_err_to_name(ret));
        gpio_set_level(TEMP_PWR_GPIO, 0);
        return ret;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1 * 1000 * 1000,   /* MAX6675 max 4.3 MHz; long wires: keep it slow */
        .mode = 0,                           /* CPOL=0, CPHA=0 */
        .spics_io_num = TEMP_CS_GPIO,
        .queue_size = 1,
    };
    ret = spi_bus_add_device(SPI3_HOST, &devcfg, &s_spi);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI3 add device failed: %s", esp_err_to_name(ret));
        spi_bus_free(SPI3_HOST);
        gpio_set_level(TEMP_PWR_GPIO, 0);
        return ret;
    }

    s_task_stack = heap_caps_malloc(TEMP_TASK_STACK_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_task_stack == NULL) {
        ESP_LOGE(TAG, "no PSRAM for temp task stack");
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
        spi_bus_free(SPI3_HOST);
        gpio_set_level(TEMP_PWR_GPIO, 0);
        return ESP_ERR_NO_MEM;
    }
    s_task = xTaskCreateStaticPinnedToCore(temp_task, "temp",
                                           TEMP_TASK_STACK_SIZE / sizeof(StackType_t),
                                           NULL, 3, s_task_stack, &s_task_tcb, 0);
    if (s_task == NULL) {
        ESP_LOGE(TAG, "temp task create failed");
        heap_caps_free(s_task_stack);
        s_task_stack = NULL;
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
        spi_bus_free(SPI3_HOST);
        gpio_set_level(TEMP_PWR_GPIO, 0);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "MAX6675 on SPI3: pwr=GPIO%d cs=GPIO%d sck=GPIO%d so=GPIO%d",
             TEMP_PWR_GPIO, TEMP_CS_GPIO, TEMP_SCK_GPIO, TEMP_SO_GPIO);
    return ESP_OK;
}

void app_temp_session_start(int session_id, uint32_t start_ms)
{
    taskENTER_CRITICAL(&s_req_mux);
    s_req_active = true;
    s_req_session = session_id;
    s_req_t0_ms = start_ms;
    taskEXIT_CRITICAL(&s_req_mux);
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}

void app_temp_session_stop(void)
{
    taskENTER_CRITICAL(&s_req_mux);
    s_req_active = false;
    taskEXIT_CRITICAL(&s_req_mux);
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
}
