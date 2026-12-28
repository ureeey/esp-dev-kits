/*
 * app_console.c - serial console REPL on USB-Serial/JTAG.
 *
 * Uses the public esp_console + linenoise API directly so the REPL task can
 * run on a PSRAM-backed stack (on-chip SRAM stays free for other users).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_console.h"
#include "linenoise/linenoise.h"

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/esp-bsp.h"

#include "app_batt.h"
#include "app_ble_ctrl.h"
#include "app_console.h"
#include "app_ui.h"

static const char *TAG = "app_console";

#define CONSOLE_STACK_BYTES 8192
#define CONSOLE_PROMPT      "badge> "

static StackType_t *s_console_stack = NULL;
static StaticTask_t s_console_tcb;

/* ---------- helpers ---------- */

static bool wait_ble_ready(int timeout_ms)
{
    int waited = 0;
    while (!app_ble_ctrl_is_ready() && !app_ble_ctrl_is_failed() &&
           waited < timeout_ms) {
        vTaskDelay(pdMS_TO_TICKS(100));
        waited += 100;
    }
    return app_ble_ctrl_is_ready();
}

static void print_scan_results(void)
{
    int n = app_ble_ctrl_scan_count();
    printf("Scan results: %d\n", n);
    for (int i = 0; i < n; i++) {
        ble_ctrl_dev_t dev;
        int8_t rssi = 0;
        if (!app_ble_ctrl_scan_get(i, &dev, &rssi)) {
            continue;
        }
        char name[BLE_CTRL_NAME_LEN];
        app_ble_ctrl_format_name(&dev, name, sizeof(name));
        printf("%2d. %s  (%02X:%02X:%02X:%02X:%02X:%02X) RSSI %d\n",
               i + 1, name,
               dev.addr[5], dev.addr[4], dev.addr[3],
               dev.addr[2], dev.addr[1], dev.addr[0], (int)rssi);
    }
}

static void print_paired_list(void)
{
    int n = app_ble_ctrl_paired_count();
    printf("Paired devices: %d/%d\n", n, BLE_CTRL_MAX_PAIRED);
    for (int i = 0; i < n; i++) {
        ble_ctrl_dev_t dev;
        bool is_current = false;
        bool is_connected = false;
        if (!app_ble_ctrl_paired_get(i, &dev, &is_current, &is_connected)) {
            continue;
        }
        char name[BLE_CTRL_NAME_LEN];
        app_ble_ctrl_format_name(&dev, name, sizeof(name));
        printf("%2d. %s%s%s  (%02X:%02X:%02X:%02X:%02X:%02X)\n",
               i + 1, name,
               is_current ? " [current]" : "",
               is_connected ? " [connected]" : "",
               dev.addr[5], dev.addr[4], dev.addr[3],
               dev.addr[2], dev.addr[1], dev.addr[0]);
    }
}

/* ---------- command: restart ---------- */

static int cmd_restart(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    ESP_LOGI(TAG, "Restarting...");
    esp_restart();
    return 0;
}

/* ---------- command: version ---------- */

static int cmd_version(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    const esp_app_desc_t *desc = esp_app_get_description();
    printf("Project : %s\n", desc->project_name);
    printf("Firmware: %s\n", desc->version);
    printf("IDF     : %s\n", desc->idf_ver);
    printf("Built   : %s %s\n", desc->date, desc->time);
    return 0;
}

/* ---------- command: free ---------- */

static int cmd_free(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("Internal RAM free: %d bytes (largest block: %d)\n",
           (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    printf("PSRAM free       : %d bytes (largest block: %d)\n",
           (int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (int)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    return 0;
}

/* ---------- command: tasks ---------- */

static int cmd_tasks(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    static char buf[2048];
    vTaskList(buf);
    printf("%s", buf);
    return 0;
}

/* ---------- command: log_level ---------- */

static int cmd_log_level(int argc, char **argv)
{
    if (argc < 3) {
        printf("usage: log_level <tag|*> <N|E|W|I|D|V>\n");
        return 1;
    }
    esp_log_level_t lvl;
    switch (argv[2][0]) {
    case 'N': lvl = ESP_LOG_NONE; break;
    case 'E': lvl = ESP_LOG_ERROR; break;
    case 'W': lvl = ESP_LOG_WARN; break;
    case 'I': lvl = ESP_LOG_INFO; break;
    case 'D': lvl = ESP_LOG_DEBUG; break;
    case 'V': lvl = ESP_LOG_VERBOSE; break;
    default:
        printf("Invalid level: %s (use N/E/W/I/D/V)\n", argv[2]);
        return 1;
    }
    esp_log_level_set(argv[1], lvl);
    printf("Log level of \"%s\" set to %c\n", argv[1], argv[2][0]);
    return 0;
}

/* ---------- command: ble ---------- */

static int cmd_ble(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "status";

    if (strcmp(sub, "status") == 0) {
        printf("BLE: ready=%d failed=%d connected=%d connecting=%d scanning=%d\n",
               app_ble_ctrl_is_ready(), app_ble_ctrl_is_failed(),
               app_ble_ctrl_is_connected(), app_ble_ctrl_is_connecting(),
               app_ble_ctrl_is_scanning());
        char name[BLE_CTRL_NAME_LEN] = "";
        app_ble_ctrl_get_connected_name(name, sizeof(name));
        printf("Connected: %s\n", name[0] ? name : "(none)");
        printf("GATT: ready=%d failed=%d notify_enabled=%d\n",
               app_ble_ctrl_is_gatt_ready(), app_ble_ctrl_is_gatt_failed(),
               app_ble_ctrl_is_notify_enabled());
        int pending_cmd = 0;
        if (app_ble_ctrl_get_pending_cmd(&pending_cmd)) {
            printf("Pending cmd: %d\n", pending_cmd);
        }
        uint32_t fb_seq = 0;
        int fb_cmd = 0;
        int fb_result = 0;
        ble_cmd_feedback_source_t fb_src = BLE_CMD_FB_SOURCE_NONE;
        if (app_ble_ctrl_get_cmd_feedback(&fb_seq, &fb_cmd, &fb_result,
                                          &fb_src)) {
            const char *src;
            switch (fb_src) {
            case BLE_CMD_FB_SOURCE_NOTIFY:     src = "notify"; break;
            case BLE_CMD_FB_SOURCE_LOCAL_SEND: src = "local-send"; break;
            case BLE_CMD_FB_SOURCE_TIMEOUT:    src = "timeout"; break;
            case BLE_CMD_FB_SOURCE_DISCONNECT: src = "disconnect"; break;
            default:                           src = "none"; break;
            }
            const char *res = (fb_result == 1) ? "success" : "fail";
            printf("Last cmd feedback: cmd=%d result=%d (%s, source=%s, seq=%u)\n",
                   fb_cmd, fb_result, res, src, (unsigned)fb_seq);
        }
        print_paired_list();
        print_scan_results();
        return 0;
    }

    if (strcmp(sub, "scan") == 0) {
        int secs = (argc >= 3) ? atoi(argv[2]) : 5;
        if (secs < 1) {
            secs = 1;
        }
        if (secs > 60) {
            secs = 60;
        }
        if (!wait_ble_ready(10000)) {
            printf("BLE not ready%s\n", app_ble_ctrl_is_failed() ? " (bring-up failed)" : "");
            return 1;
        }
        app_ble_ctrl_scan_start();
        vTaskDelay(pdMS_TO_TICKS(secs * 1000));
        print_scan_results();
        app_ble_ctrl_scan_stop();
        return 0;
    }

    if (strcmp(sub, "list") == 0) {
        print_scan_results();
        return 0;
    }

    if (strcmp(sub, "paired") == 0) {
        print_paired_list();
        return 0;
    }

    if (strcmp(sub, "connect") == 0) {
        if (argc < 3) {
            printf("usage: ble connect <n>  (1-based scan result index)\n");
            return 1;
        }
        int idx = atoi(argv[2]) - 1;
        int n = app_ble_ctrl_scan_count();
        ble_ctrl_dev_t dev;
        if (idx < 0 || idx >= n || !app_ble_ctrl_scan_get(idx, &dev, NULL)) {
            printf("invalid scan index %s (have %d result(s); run 'ble scan' first)\n",
                   argv[2], n);
            return 1;
        }
        if (!wait_ble_ready(10000)) {
            printf("BLE not ready\n");
            return 1;
        }
        if (app_ble_ctrl_connected_is(&dev)) {
            char name[BLE_CTRL_NAME_LEN];
            app_ble_ctrl_format_name(&dev, name, sizeof(name));
            printf("already connected: %s\n", name);
            return 0;
        }
        esp_err_t err = app_ble_ctrl_connect_scan_dev(idx);
        if (err != ESP_OK) {
            printf("connect request failed: %s\n", esp_err_to_name(err));
            return 1;
        }
        printf("connecting...\n");
        int64_t start = esp_timer_get_time();
        bool saw_connecting = false;
        while (esp_timer_get_time() - start < 12000000LL) {
            if (app_ble_ctrl_connected_is(&dev)) {
                char name[BLE_CTRL_NAME_LEN];
                app_ble_ctrl_format_name(&dev, name, sizeof(name));
                printf("connected: %s\n", name);
                return 0;
            }
            if (app_ble_ctrl_is_connecting()) {
                saw_connecting = true;
            } else if (saw_connecting) {
                printf("connect failed\n");
                return 1;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        printf("connect timeout\n");
        return 1;
    }

    if (strcmp(sub, "delete") == 0) {
        if (argc < 3) {
            printf("usage: ble delete <n>  (1-based paired index)\n");
            return 1;
        }
        int idx = atoi(argv[2]) - 1;
        ble_ctrl_dev_t dev;
        if (idx < 0 || !app_ble_ctrl_paired_get(idx, &dev, NULL, NULL)) {
            printf("invalid paired index %s (have %d)\n",
                   argv[2], app_ble_ctrl_paired_count());
            return 1;
        }
        char name[BLE_CTRL_NAME_LEN];
        app_ble_ctrl_format_name(&dev, name, sizeof(name));
        esp_err_t err = app_ble_ctrl_delete_paired(idx);
        if (err != ESP_OK) {
            printf("delete failed: %s\n", esp_err_to_name(err));
            return 1;
        }
        printf("deleted: %s\n", name);
        return 0;
    }

    if (strcmp(sub, "gatt") == 0) {
        app_ble_ctrl_dump_gatt();
        printf("GATT table dumped to log\n");
        return 0;
    }

    if (strcmp(sub, "cmd") == 0) {
        if (argc < 3) {
            printf("usage: ble cmd <1|2|3>\n");
            return 1;
        }
        int id = atoi(argv[2]);
        esp_err_t err = app_ble_ctrl_send_cmd(id);
        if (err != ESP_OK) {
            printf("cmd %d failed: %s\n", id, esp_err_to_name(err));
            return 1;
        }
        printf("cmd %d requested (write-no-rsp, waiting notify feedback)\n", id);
        return 0;
    }

    printf("usage: ble [status|scan [secs]|list|paired|connect <n>|delete <n>|gatt|cmd <1|2|3>]\n");
    return 1;
}

/* ---------- command: batt ---------- */

static int cmd_batt(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    app_batt_reading_t r;
    if (!app_batt_sample_now(&r)) {
        printf("Batt: unavailable\n");
        return 1;
    }
    if (r.valid) {
        printf("Batt: %d.%03d V (ADC %d mV, raw %d, %u samples)\n",
               r.vbat_mv / 1000, r.vbat_mv % 1000, r.adc_mv, r.raw,
               (unsigned)r.samples);
        return 0;
    }
    printf("Batt: invalid %d mV (ADC %d mV, raw %d, %u samples)\n",
           r.vbat_mv, r.adc_mv, r.raw, (unsigned)r.samples);
    return 1;
}

/* ---------- command: key / wheel ---------- */

static int cmd_key(int argc, char **argv)
{
    if (argc < 2) {
        printf("usage: key <menu|up|down|press>\n");
        return 1;
    }
    const char *k = argv[1];
    bsp_display_lock(0);
    if (strcmp(k, "menu") == 0) {
        app_ui_on_menu();
    } else if (strcmp(k, "up") == 0) {
        app_ui_on_up();
    } else if (strcmp(k, "down") == 0) {
        app_ui_on_down();
    } else if (strcmp(k, "press") == 0) {
        app_ui_on_wheel_press();
    } else {
        bsp_display_unlock();
        printf("usage: key <menu|up|down|press>\n");
        return 1;
    }
    bsp_display_unlock();
    printf("key %s\n", k);
    return 0;
}

static int cmd_wheel(int argc, char **argv)
{
    if (argc < 2) {
        printf("usage: wheel <up|down>\n");
        return 1;
    }
    const char *d = argv[1];
    int dir;
    if (strcmp(d, "up") == 0) {
        dir = -1;
    } else if (strcmp(d, "down") == 0) {
        dir = 1;
    } else {
        printf("usage: wheel <up|down>\n");
        return 1;
    }
    bsp_display_lock(0);
    app_ui_on_knob(dir);
    bsp_display_unlock();
    printf("wheel %s\n", d);
    return 0;
}

/* ---------- command table ---------- */

static const esp_console_cmd_t s_console_cmds[] = {
    {
        .command = "restart",
        .help = "Software reset of the chip",
        .func = &cmd_restart,
    },
    {
        .command = "version",
        .help = "Print firmware / IDF version and build info",
        .func = &cmd_version,
    },
    {
        .command = "free",
        .help = "Print heap memory statistics",
        .func = &cmd_free,
    },
    {
        .command = "tasks",
        .help = "Print FreeRTOS task list",
        .func = &cmd_tasks,
    },
    {
        .command = "log_level",
        .help = "Set log level for a tag, or '*' to reset all",
        .hint = "<tag|*> <N|E|W|I|D|V>",
        .func = &cmd_log_level,
    },
    {
        .command = "ble",
        .help = "BLE debug/control: status, scan, list, paired, connect, delete, gatt, cmd",
        .hint = "[status|scan [secs]|list|paired|connect <n>|delete <n>|gatt|cmd <1|2|3>]",
        .func = &cmd_ble,
    },
    {
        .command = "batt",
        .help = "Print the battery voltage (ADC2 CH0 / GPIO49)",
        .func = &cmd_batt,
    },
    {
        .command = "key",
        .help = "Simulate a physical key press",
        .hint = "<menu|up|down|press>",
        .func = &cmd_key,
    },
    {
        .command = "wheel",
        .help = "Simulate wheel rotation (up = previous/up, down = next/down)",
        .hint = "<up|down>",
        .func = &cmd_wheel,
    },
};

/* ---------- REPL task ---------- */

static void console_task(void *arg)
{
    (void)arg;

    if (linenoiseProbe()) {
        linenoiseSetDumbMode(1);
    }
    printf("\r\nbadge_demo console ready. Type 'help' for commands.\r\n");

    for (;;) {
        char *line = linenoise(CONSOLE_PROMPT);
        if (line == NULL) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (line[0] != '\0') {
            linenoiseHistoryAdd(line);
            int ret;
            esp_err_t err = esp_console_run(line, &ret);
            if (err == ESP_ERR_NOT_FOUND) {
                printf("Unrecognized command\n");
            } else if (err == ESP_ERR_INVALID_ARG) {
                /* empty command */
            } else if (err == ESP_OK && ret != ESP_OK) {
                printf("Command returned non-zero error code: 0x%x (%s)\n",
                       ret, esp_err_to_name(ret));
            } else if (err != ESP_OK) {
                printf("Internal error: %s\n", esp_err_to_name(err));
            }
        }
        linenoiseFree(line);
    }
}

esp_err_t app_console_init(void)
{
    usb_serial_jtag_vfs_set_rx_line_endings(ESP_LINE_ENDINGS_CR);
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_CRLF);
    fcntl(fileno(stdout), F_SETFL, 0);
    fcntl(fileno(stdin), F_SETFL, 0);

    usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));
    usb_serial_jtag_vfs_use_driver();

    esp_console_config_t console_cfg = ESP_CONSOLE_CONFIG_DEFAULT();
    console_cfg.max_cmdline_length = 256;
    ESP_ERROR_CHECK(esp_console_init(&console_cfg));
    ESP_ERROR_CHECK(esp_console_register_help_command());

    setvbuf(stdin, NULL, _IONBF, 0);
    linenoiseSetMaxLineLen(256);
    linenoiseSetMultiLine(1);
    linenoiseSetCompletionCallback(&esp_console_get_completion);
    linenoiseSetHintsCallback((linenoiseHintsCallback *)&esp_console_get_hint);
    linenoiseHistorySetMaxLen(32);

    for (size_t i = 0; i < sizeof(s_console_cmds) / sizeof(s_console_cmds[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&s_console_cmds[i]));
    }

    s_console_stack = heap_caps_malloc(CONSOLE_STACK_BYTES,
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_console_stack == NULL) {
        ESP_LOGE(TAG, "no PSRAM for console stack");
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreateStaticPinnedToCore(console_task, "console",
                                      CONSOLE_STACK_BYTES / sizeof(StackType_t),
                                      NULL, 2, s_console_stack, &s_console_tcb,
                                      0) == NULL) {
        ESP_LOGE(TAG, "console task create failed");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Serial console initialized");
    return ESP_OK;
}
