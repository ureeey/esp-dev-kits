/*
 * app_console.c - Serial console (esp_console REPL on UART0)
 *
 * Commands:
 *   help       List all commands (auto-registered by esp_console)
 *   restart    Software reset of the chip
 *   version    Firmware / IDF version / build info
 *   free       Heap statistics (internal RAM + PSRAM)
 *   tasks      FreeRTOS task list
 *   log_level  Set log level: log_level <tag|*> <N|E|W|I|D|V>
 *   sd         SD card mount status
 *   temp       Print the latest MAX6675 temperature reading
 *   batt       Print the battery voltage (ADC2 CH0 / GPIO49)
 *   sample     Write sample temp/weight/meta session files (zip packaging test)
 *   wifi       WiFi scan (placeholder, filled in with esp-hosted work)
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <dirent.h>

#include "esp_console.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "argtable3/argtable3.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/esp-bsp.h"

#include "app_console.h"
#include "app_wifi.h"
#include "app_ble.h"
#include "app_qr.h"
#include "app_temp.h"
#include "app_batt.h"

static const char *TAG = "app_console";

/*--------------- command: restart ---------------*/
static int cmd_restart(int argc, char **argv)
{
    ESP_LOGI(TAG, "Restarting...");
    esp_restart();
    return 0;
}

/*--------------- command: version ---------------*/
static int cmd_version(int argc, char **argv)
{
    const esp_app_desc_t *desc = esp_app_get_description();
    printf("Project : %s\n", desc->project_name);
    printf("Firmware: %s\n", desc->version);
    printf("IDF     : %s\n", desc->idf_ver);
    printf("Built   : %s %s\n", desc->date, desc->time);
    char sha_hex[65];
    for (int i = 0; i < 32; i++) {
        snprintf(&sha_hex[i * 2], 3, "%02x", desc->app_elf_sha256[i]);
    }
    sha_hex[64] = '\0';
    printf("SHA256  : %s\n", sha_hex);
    return 0;
}

/*--------------- command: free ---------------*/
static int cmd_free(int argc, char **argv)
{
    printf("Internal RAM free: %d bytes (largest block: %d)\n",
           (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    printf("PSRAM free       : %d bytes (largest block: %d)\n",
           (int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (int)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    return 0;
}

/*--------------- command: tasks ---------------*/
static int cmd_tasks(int argc, char **argv)
{
    /* Static buffer: the REPL task stack is only 4KB and vTaskList output
     * plus the printf call chain overflows it (stack protection fault). */
    static char buf[2048];
    vTaskList(buf);
    printf("%s", buf);
    return 0;
}

/*--------------- command: log_level ---------------*/
static int cmd_log_level(int argc, char **argv)
{
    struct arg_str *tag = arg_str1(NULL, NULL, "<tag>", "Log tag to set the level for, or '*' to reset all");
    struct arg_str *level = arg_str1(NULL, NULL, "<level>", "Log level (N/E/W/I/D/V)");
    struct arg_end *end = arg_end(2);
    void *argtable[] = { tag, level, end };

    int nerrors = arg_parse(argc, argv, (void **)argtable);
    if (nerrors != 0) {
        arg_print_errors(stderr, end, argv[0]);
        arg_freetable(argtable, sizeof(argtable) / sizeof(argtable[0]));
        return 1;
    }

    esp_log_level_t lvl;
    switch (level->sval[0][0]) {
        case 'N': lvl = ESP_LOG_NONE; break;
        case 'E': lvl = ESP_LOG_ERROR; break;
        case 'W': lvl = ESP_LOG_WARN; break;
        case 'I': lvl = ESP_LOG_INFO; break;
        case 'D': lvl = ESP_LOG_DEBUG; break;
        case 'V': lvl = ESP_LOG_VERBOSE; break;
        default:
            printf("Invalid level: %s (use N/E/W/I/D/V)\n", level->sval[0]);
            arg_freetable(argtable, sizeof(argtable) / sizeof(argtable[0]));
            return 1;
    }

    if (strcmp(tag->sval[0], "*") == 0) {
        esp_log_level_set("*", lvl);
    } else {
        esp_log_level_set(tag->sval[0], lvl);
    }
    printf("Log level of \"%s\" set to %c\n", tag->sval[0], level->sval[0][0]);

    arg_freetable(argtable, sizeof(argtable) / sizeof(argtable[0]));
    return 0;
}

/*--------------- command: sd ---------------*/
static int cmd_sd(int argc, char **argv)
{
    DIR *dir = opendir("/sdcard");
    if (dir == NULL) {
        printf("SD card: not mounted\n");
        return 1;
    }
    closedir(dir);
    printf("SD card: mounted at /sdcard\n");
    return 0;
}

/*--------------- command: temp ---------------*/
static int cmd_temp(int argc, char **argv)
{
    app_temp_reading_t r;
    if (!app_temp_get_reading(&r)) {
        printf("Temp: no sample yet (still powering up?)\n");
        return 0;
    }
    int age_ms = (int)(esp_timer_get_time() / 1000 - r.sample_ms);
    if (!r.valid) {
        printf("Temp: no response (raw=0x%04x), sampled %d ms ago\n", r.raw, age_ms);
    } else if (r.open_fault) {
        printf("Temp: OPEN thermocouple (raw=0x%04x), sampled %d ms ago\n", r.raw, age_ms);
    } else {
        printf("Temp: %.2f C (raw=0x%04x), sampled %d ms ago\n", (double)r.temp_c, r.raw, age_ms);
    }
    return 0;
}

/*--------------- command: batt ---------------*/
static int cmd_batt(int argc, char **argv)
{
    app_batt_reading_t r;
    if (!app_batt_sample_now(&r)) {
        printf("Batt: no sample (ADC not initialized?)\n");
        return 1;
    }
    int age_ms = (int)(esp_timer_get_time() / 1000 - r.sample_ms);
    if (!r.valid) {
        printf("Batt: invalid (vbat=%d mV, ADC=%d mV, raw=%d, %u samples), sampled %d ms ago\n",
               r.vbat_mv, r.adc_mv, r.raw, (unsigned)r.samples, age_ms);
        return 1;
    }
    printf("Batt: %d.%03d V (ADC %d mV, raw %d, %u samples), sampled %d ms ago\n",
           r.vbat_mv / 1000, r.vbat_mv % 1000, r.adc_mv, r.raw,
           (unsigned)r.samples, age_ms);
    return 0;
}

/*--------------- command: sample ---------------*/
/* Highest recording number N in the SD save dir (0 if none) */
static int console_max_record_num(const char *dir_path)
{
    DIR *dir = opendir(dir_path);
    if (dir == NULL) {
        return 0;
    }
    int max_num = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        int n = 0;
        if (sscanf(ent->d_name, "recipe_%d.mp4", &n) == 1) {
            if (n > max_num) {
                max_num = n;
            }
        }
    }
    closedir(dir);
    return max_num;
}

/* Write sample session files (temp/weight/meta) for zip packaging tests:
 *   recipe_N.temp.csv   1 Hz, 300 rows (25 C -> 95 C ramp, then hold)
 *   recipe_N.weight.csv 1 Hz, 300 rows (500.0 g -> 120.0 g)
 *   recipe_N.meta.json  session metadata sample
 */
static int cmd_sample(int argc, char **argv)
{
    char dir[80];
    snprintf(dir, sizeof(dir), "%s/esp32_p4_mp4_save", BSP_SD_MOUNT_POINT);
    struct stat st;
    if (stat(dir, &st) != 0 && mkdir(dir, 0755) != 0) {
        printf("Cannot create %s (SD card mounted?)\n", dir);
        return 1;
    }

    int session = console_max_record_num(dir);
    if (argc >= 2) {
        session = atoi(argv[1]);
    }
    if (session < 0) {
        session = 0;
    }

    const int rows = 300;
    char path[128];
    FILE *fp;

    snprintf(path, sizeof(path), "%s/recipe_%d.temp.csv", dir, session);
    fp = fopen(path, "w");
    if (fp == NULL) {
        printf("open failed: %s\n", path);
        return 1;
    }
    fprintf(fp, "t_ms,temp_c\n");
    for (int i = 0; i < rows; i++) {
        int tenths = 250 + ((i < 70) ? i * 10 : 700);   /* 25.0 -> 95.0 C */
        fprintf(fp, "%d,%d.%d\n", i * 1000, tenths / 10, tenths % 10);
    }
    fclose(fp);

    snprintf(path, sizeof(path), "%s/recipe_%d.weight.csv", dir, session);
    fp = fopen(path, "w");
    if (fp == NULL) {
        printf("open failed: %s\n", path);
        return 1;
    }
    fprintf(fp, "t_ms,weight_g\n");
    for (int i = 0; i < rows; i++) {
        int gram10 = 5000 - (i * 3800) / (rows - 1);    /* 500.0 -> 120.0 g */
        fprintf(fp, "%d,%d.%d\n", i * 1000, gram10 / 10, gram10 % 10);
    }
    fclose(fp);

    snprintf(path, sizeof(path), "%s/recipe_%d.meta.json", dir, session);
    fp = fopen(path, "w");
    if (fp == NULL) {
        printf("open failed: %s\n", path);
        return 1;
    }
    fprintf(fp,
            "{\n"
            "  \"session_id\": %d,\n"
            "  \"source\": \"sample\",\n"
            "  \"duration_ms\": %d,\n"
            "  \"sample_rate_hz\": 1,\n"
            "  \"video\": \"recipe_%d.mp4\",\n"
            "  \"streams\": {\n"
            "    \"temp\":   {\"file\": \"recipe_%d.temp.csv\",   \"unit\": \"C\"},\n"
            "    \"weight\": {\"file\": \"recipe_%d.weight.csv\", \"unit\": \"g\"}\n"
            "  },\n"
            "  \"note\": \"sample data generated by the 'sample' console command\"\n"
            "}\n",
            session, rows * 1000, session, session, session);
    fclose(fp);

    printf("Sample files written (session %d, %d rows):\n", session, rows);
    printf("  %s/recipe_%d.temp.csv\n", dir, session);
    printf("  %s/recipe_%d.weight.csv\n", dir, session);
    printf("  %s/recipe_%d.meta.json\n", dir, session);
    return 0;
}

/*--------------- command: wifi ---------------*/
static int cmd_wifi(int argc, char **argv)
{
    /* Lazy WiFi: bring up the SDIO link on first use (not at boot) */
    const char *sub = (argc >= 2) ? argv[1] : "scan";

    if (strcmp(sub, "scan") == 0) {
        if (app_wifi_init() != ESP_OK) {
            printf("WiFi bring-up failed\n");
            return 1;
        }
        return app_wifi_scan();
    }

    if (strcmp(sub, "connect") == 0) {
        if (argc < 4) {
            printf("usage: wifi connect <ssid> <password>\n");
            return 1;
        }
        esp_err_t ret = app_wifi_connect(argv[2], argv[3]);
        if (ret != ESP_OK) {
            printf("Connect failed: %s\n", esp_err_to_name(ret));
            return 1;
        }
        char ip[16];
        app_wifi_get_ip(ip, sizeof(ip));
        printf("Connected! IP: %s (credentials saved, auto-connects next time)\n", ip);
        return 0;
    }

    if (strcmp(sub, "forget") == 0) {
        esp_err_t ret = app_wifi_forget();
        if (ret != ESP_OK) {
            printf("Forget failed: %s\n", esp_err_to_name(ret));
            return 1;
        }
        printf("WiFi credentials erased, disconnected\n");
        return 0;
    }

    if (strcmp(sub, "status") == 0) {
        if (app_wifi_init() != ESP_OK) {
            printf("WiFi bring-up failed\n");
            return 1;
        }
        if (app_wifi_is_connected()) {
            char ip[16];
            app_wifi_get_ip(ip, sizeof(ip));
            printf("WiFi: connected, IP: %s\n", ip);
        } else {
            printf("WiFi: not connected\n");
        }
        return 0;
    }

    printf("usage: wifi [scan] | connect <ssid> <password> | forget | status\n");
    return 1;
}

/*--------------- command: ble ---------------*/
static int cmd_ble(int argc, char **argv)
{
    /* Lazy BLE: bring up SDIO link + BT controller + NimBLE on first use */
    if (app_ble_init() != ESP_OK) {
        printf("BLE bring-up failed\n");
        return 1;
    }

    const char *sub = (argc >= 2) ? argv[1] : "scan";

    if (strcmp(sub, "scan") == 0) {
        uint32_t secs = (argc >= 3) ? (uint32_t)atoi(argv[2]) : 5;
        int n = app_ble_scan(secs * 1000);
        if (n < 0) {
            printf("scan failed\n");
            return 1;
        }
        printf("Found %d devices\n", n);
        for (int i = 0; i < n; i++) {
            char name[32];
            uint8_t addr[6];
            int8_t rssi = 0;
            if (app_ble_get_dev(i, name, sizeof(name), addr, &rssi)) {
                printf("%2d. %-18s %02x:%02x:%02x:%02x:%02x:%02x RSSI:%4d\n",
                       i + 1, name,
                       addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
                       rssi);
            }
        }
        return 0;
    }

    if (strcmp(sub, "connect") == 0) {
        int idx = (argc >= 3) ? atoi(argv[2]) - 1 : -1;
        if (idx < 0 || idx >= app_ble_get_dev_count()) {
            printf("connect: invalid index (1-based, from the last scan)\n");
            return 1;
        }
        return (app_ble_connect(idx) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "disconnect") == 0) {
        int idx = (argc >= 3) ? atoi(argv[2]) - 1 : -1;
        return (app_ble_disconnect(idx) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "status") == 0) {
        char buf[64];
        app_ble_status_str(buf, sizeof(buf));
        printf("%s\n", buf);
        return 0;
    }

    printf("usage: ble [scan [secs]] | connect <n> | disconnect [n] | status\n");
    return 1;
}

/*--------------- command: qr ---------------*/
/* Console-side QR result callback: prints the same diagnostics the old
 * printf-in-app_qr path produced. Registered per arming — a later
 * registration (e.g. the Set WIFI page) takes over the single slot. */
static void qr_console_result_cb(app_qr_event_t evt, const char *detail, void *ctx)
{
    switch (evt) {
        case APP_QR_EVT_SCANNING:
            printf("QR: %s\n", detail);
            break;
        case APP_QR_EVT_FOUND:
            printf("QR: decoded payload=\"%s\"\n", detail);
            break;
        case APP_QR_EVT_CONNECTING:
            printf("QR: WiFi config detected — connecting to \"%s\"...\n", detail);
            break;
        case APP_QR_EVT_CONNECTED:
            printf("QR: connected! IP: %s (saved to NVS, auto-connects next time)\n", detail);
            printf("QR: auto-disarmed (re-arm with 'qr')\n");
            break;
        case APP_QR_EVT_FAILED:
            printf("QR: connect failed: %s\n", detail);
            printf("QR: auto-disarmed (re-arm with 'qr')\n");
            break;
    }
}

static int cmd_qr(int argc, char **argv)
{
    app_qr_set_result_cb(qr_console_result_cb, NULL);
    if (!app_qr_trigger_once()) {
        printf("QR: arm failed — open the VIDEO MODE or Set WIFI page first "
               "(and stop recording)\n");
        return 1;
    }
    printf("QR: capture armed — the next camera frame will be decoded\n");
    printf("    (point the code at the lens; 'qr-stop' to disarm)\n");
    return 0;
}

/*--------------- command: qr-stop ---------------*/
static int cmd_qr_stop(int argc, char **argv)
{
    app_qr_disarm();
    printf("QR: disarmed\n");
    return 0;
}

/*--------------- command: qr-dump ---------------*/
static int cmd_qr_dump(int argc, char **argv)
{
    app_qr_set_result_cb(qr_console_result_cb, NULL);
    if (!app_qr_trigger_dump()) {
        printf("QR: arm failed — open the VIDEO MODE or Set WIFI page first "
               "(and stop recording)\n");
        return 1;
    }
    printf("QR: armed with dump — aim the code; three files will be written\n");
    printf("    to /sdcard: qr_pre.yuv420 (pre-PPA), qr_post.rgb565 (PPA out),\n");
    printf("    qr_gray.pgm (quirc input)\n");
    return 0;
}

/*--------------- command table ---------------*/
static const esp_console_cmd_t s_console_cmds[] = {
    {
        .command = "restart",
        .help = "Software reset of the chip",
        .hint = NULL,
        .func = &cmd_restart,
    },
    {
        .command = "version",
        .help = "Print firmware / IDF version and build info",
        .hint = NULL,
        .func = &cmd_version,
    },
    {
        .command = "free",
        .help = "Print heap memory statistics",
        .hint = NULL,
        .func = &cmd_free,
    },
    {
        .command = "tasks",
        .help = "Print FreeRTOS task list",
        .hint = NULL,
        .func = &cmd_tasks,
    },
    {
        .command = "log_level",
        .help = "Set log level for a tag, or '*' to reset all",
        .hint = "<tag|*> <N|E|W|I|D|V>",
        .func = &cmd_log_level,
    },
    {
        .command = "sd",
        .help = "Print SD card mount status",
        .hint = NULL,
        .func = &cmd_sd,
    },
    {
        .command = "temp",
        .help = "Print the latest MAX6675 temperature reading",
        .hint = NULL,
        .func = &cmd_temp,
    },
    {
        .command = "batt",
        .help = "Print the battery voltage (ADC2 CH0 / GPIO49)",
        .hint = NULL,
        .func = &cmd_batt,
    },
    {
        .command = "sample",
        .help = "Write sample temp/weight/meta session files (zip packaging test)",
        .hint = "[N]  session number (default: latest recording)",
        .func = &cmd_sample,
    },
    {
        .command = "wifi",
        .help = "WiFi scan / connect / credentials",
        .hint = "scan | connect <ssid> <pass> | forget | status",
        .func = &cmd_wifi,
    },
    {
        .command = "ble",
        .help = "BLE central: scan scales and connect (lazy bring-up)",
        .hint = "[scan [secs]] | connect <n> | disconnect [n] | status",
        .func = &cmd_ble,
    },
    {
        .command = "qr",
        .help = "Decode the QR code in the next camera frame (needs VIDEO MODE page)",
        .hint = NULL,
        .func = &cmd_qr,
    },
    {
        .command = "qr-stop",
        .help = "Disarm QR decode",
        .hint = NULL,
        .func = &cmd_qr_stop,
    },
    {
        .command = "qr-dump",
        .help = "Arm QR and dump the gray image quirc sees to /sdcard/qr_dump.pgm",
        .hint = NULL,
        .func = &cmd_qr_dump,
    },
};

esp_err_t app_console_init(void)
{
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "esp32p4>";
    repl_config.max_cmdline_length = 256;
    /* Room for deep command call chains (wifi/ble scans have multi-KB
     * stack frames). Internal RAM is plentiful after the feature strip. */
    repl_config.task_stack_size = 8192;

    esp_console_repl_t *repl = NULL;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    esp_console_dev_usb_serial_jtag_config_t dev_config = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&dev_config, &repl_config, &repl));
#else
    esp_console_dev_uart_config_t dev_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&dev_config, &repl_config, &repl));
#endif

    for (size_t i = 0; i < sizeof(s_console_cmds) / sizeof(s_console_cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&s_console_cmds[i]));
    }

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
    ESP_LOGI(TAG, "Serial console ready (type 'help')");
    return ESP_OK;
}
