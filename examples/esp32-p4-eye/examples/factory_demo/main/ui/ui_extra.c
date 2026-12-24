/*
 * UI Extra Module
 * 
 * This file implements additional UI functionality for the Eye Factory Demo.
 * It handles the UI interactions, page navigation, settings management,
 * and provides interfaces for controlling the camera features.
 * 
 * The main components include:
 * - Page management (camera, interval camera, video, album, settings)
 * - UI element creation and events handling
 * - Settings storage and retrieval
 * - Button event handlers
 * - Camera control interfaces
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"

#include "ui_extra.h"
#include "bsp/esp-bsp.h"

#include "app_storage.h"
#include "app_video_stream.h"
#include "app_video_record.h"
#include "app_isp.h"
#include "app_wifi.h"
#include "app_ble.h"
#include "app_qr.h"
#include "app_temp.h"
#include "app_batt.h"

#include "esp_app_desc.h"

/* Constants */
#define IMG_BASE_ZOOM       60
#define BTN_ZOOM_FACTOR     2.3
#define IMG_ZOOM_FACTOR     2.4
#define IMG_ZOOM_OFFSET     -80


static const char * TAG = "ui_extra";

/* Global variables */
// UI state variables
static ui_page_t current_page = UI_PAGE_MAIN;
static bool is_scrolling = false;
static bool is_sd_card_mounted = false;
static bool is_usb_disk_mounted = false;
static bool is_video_recording = false;

static bool is_camera_settings_panel_active = false;

static bool is_ui_init = false;

static uint32_t video_recording_seconds = 0;

static uint32_t contrast_percent = DEFAULT_CONTRAST_PERCENT;
static uint32_t saturation_percent = DEFAULT_SATURATION_PERCENT;
static uint32_t brightness_percent = DEFAULT_BRIGHTNESS_PERCENT;
static uint32_t hue_percent = DEFAULT_HUE_PERCENT;

// UI elements
static lv_obj_t *scroll_cont = NULL;
static lv_obj_t *version_page_label = NULL;
static lv_obj_t *main_bg = NULL;   // light-gray backdrop of the main menu

#define WIFI_AP_PER_PAGE   5
#define WIFI_SSID_MAX      12
static lv_obj_t *wifi_page_label = NULL;
static lv_obj_t *wifi_level_label = NULL;   // right-aligned signal strength column
static char wifi_ap_lines[10][24];
static int wifi_ap_rssi[10];
static int wifi_ap_count = 0;
static int wifi_page_index = 0;
static TaskHandle_t wifi_scan_task_handle = NULL;
static StackType_t *wifi_scan_stack = NULL;   // PSRAM, allocated once
static StaticTask_t wifi_scan_tcb;

#define BLE_DEV_PER_PAGE   5
#define BLE_NAME_MAX       14
static lv_obj_t *ble_page_label = NULL;
static char ble_dev_lines[APP_BLE_MAX_DEVICES][32];
static int ble_dev_count = 0;
static int ble_sel_index = 0;
static TaskHandle_t ble_scan_task_handle = NULL;
static StackType_t *ble_scan_stack = NULL;    // PSRAM, allocated once
static StaticTask_t ble_scan_tcb;

static lv_obj_t *placeholder_label = NULL;    // RECIPE / WEIGHT

/* TEMP page: title + big fixed-cell temperature value + status line.
 * 10 cells fit the longest value ("-1023.75 C" is 9). */
#define TEMP_PAGE_CELLS   10
static lv_obj_t *temp_title_label = NULL;
static lv_obj_t *temp_value_cont = NULL;
static lv_obj_t *temp_value_cells[TEMP_PAGE_CELLS];
static lv_obj_t *temp_status_label = NULL;

/* Main page WiFi status chip (bottom center): symbol icon + SSID text.
 * Same black icon in both states; not-connected adds a diagonal slash.
 * One row below it sits the IP line (LAN file browser address). */
static lv_obj_t *wifi_status_cont = NULL;
static lv_obj_t *wifi_status_icon = NULL;
static lv_obj_t *wifi_status_slash = NULL;
static lv_obj_t *wifi_status_name = NULL;
static lv_obj_t *wifi_status_ip = NULL;

/* Defined in the Page Management section; the 1 Hz timer above uses them */
static void ui_extra_create_wifi_status(void);
static void ui_extra_update_wifi_status(void);

/* Set WIFI page (QR): status chip over the live preview. The text is set
 * from the app_qr result callback (qr task context, under bsp_display_lock). */
static lv_obj_t *qr_status_label = NULL;
static char qr_status_buf[96];

/* Main page uptime clock (HH:MM:SS since boot, top center).
 * One fixed-width cell per character: montserrat is proportional ("1" is
 * narrower than "7"), so a plain label wiggles as digits change. With one
 * label per char, every character position stays pinned. */
#define CLOCK_CELLS       8
static lv_obj_t *clock_cont = NULL;
static lv_obj_t *clock_cells[CLOCK_CELLS];

/* Main page battery voltage chip (top right): "4.0V" in 4 fixed cells
 * (montserrat_14: 4 x 11px + 8px pad = 52px, sits clear of the uptime
 * clock). Text turns red below APP_BATT_LOW_MV. */
#define BATT_VOLT_CELLS   4
static lv_obj_t *batt_cont = NULL;
static lv_obj_t *batt_cells[BATT_VOLT_CELLS];

/* Video page info text: "1080P 21fps H264", same fixed-cell treatment.
 * 16 cells = the max text length ("1080P 21fps H264"; fps is capped at 30
 * so 2 digits). 20 cells x ~13px + padding exceeded the 240px screen. */
#define VIDEO_INFO_CELLS  16
static lv_obj_t *video_info_cont = NULL;
static lv_obj_t *video_info_cells[VIDEO_INFO_CELLS];

/**
 * @brief Build a text chip made of one fixed-width label per character
 *
 * @param parent   Parent object
 * @param font     Font for the characters
 * @param charset  All characters the text can contain (cell width = the
 *                 widest of them, so every cell has the same width)
 * @param pad      Chip inner padding on each side
 * @param cells    Out: the per-character labels
 * @param max_cells Number of cells
 * @return The container object (styled as a translucent chip)
 */
static lv_obj_t *ui_extra_create_fixed_text(lv_obj_t *parent, const lv_font_t *font,
                                            const char *charset, lv_coord_t pad,
                                            lv_obj_t **cells, int max_cells)
{
    uint32_t cell_w = 0;
    for (const char *c = charset; *c; c++) {
        char s[2] = { *c, 0 };
        uint32_t w = lv_txt_get_width(s, 1, font, 0, LV_TEXT_FLAG_NONE);
        if (w > cell_w) {
            cell_w = w;
        }
    }
    cell_w += 1;
    lv_coord_t line_h = lv_font_get_line_height(font);

    lv_obj_t *cont = lv_obj_create(parent);
    /* lv_obj_create defaults to LV_DPI_DEF x LV_DPI_DEF (130x130): size it
     * explicitly to the content, otherwise the chip is a huge box and the
     * row gets clipped at 130px width. */
    lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_width(cont, (lv_coord_t)max_cells * (lv_coord_t)cell_w + 2 * pad);
    lv_obj_set_height(cont, line_h + 2 * pad);
    lv_obj_set_style_bg_color(cont, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(cont, LV_OPA_60, 0);
    lv_obj_set_style_border_width(cont, 0, 0);
    lv_obj_set_style_radius(cont, 6, 0);
    lv_obj_set_style_pad_all(cont, pad, 0);
    lv_obj_set_style_pad_column(cont, 0, 0);
    lv_obj_set_style_pad_row(cont, 0, 0);
    lv_obj_set_flex_flow(cont, LV_FLEX_FLOW_ROW);

    for (int i = 0; i < max_cells; i++) {
        cells[i] = lv_label_create(cont);
        lv_obj_set_width(cells[i], cell_w);
        lv_obj_set_style_text_align(cells[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(cells[i], font, 0);
        lv_obj_set_style_text_color(cells[i], lv_color_hex(0x000000), 0);
        lv_label_set_long_mode(cells[i], LV_LABEL_LONG_CLIP);
        lv_label_set_text(cells[i], "");
    }
    return cont;
}

/**
 * @brief Write text into fixed cells (one char per cell, remainder blank)
 */
static void ui_extra_set_fixed_text(lv_obj_t **cells, int max_cells, const char *txt)
{
    bool changed = false;
    int i = 0;
    /* Only touch cells whose character actually changed: avoids the
     * once-per-second heap churn + 16 tiny partial redraws when the text
     * is unchanged (e.g. fps while idle or between fps changes). */
    for (; i < max_cells && txt[i] != '\0'; i++) {
        const char *cur = lv_label_get_text(cells[i]);
        if (cur == NULL || cur[0] != txt[i] || cur[1] != '\0') {
            char ch[2] = { txt[i], '\0' };
            lv_label_set_text(cells[i], ch);
            changed = true;
        }
    }
    for (; i < max_cells; i++) {
        const char *cur = lv_label_get_text(cells[i]);
        if (cur != NULL && cur[0] != '\0') {
            lv_label_set_text(cells[i], "");
            changed = true;
        }
    }
    /* Invalidate the chip container once: LVGL joins it with the changed
     * cell rects into a single dirty area (one render + one SPI flush)
     * instead of one tiny flush per cell. */
    if (changed && max_cells > 0) {
        lv_obj_t *cont = lv_obj_get_parent(cells[0]);
        if (cont != NULL) {
            lv_obj_invalidate(cont);
        }
    }
}

/**
 * @brief Update the video page info text with the actual fps
 *        (0fps when not recording)
 */
static void ui_extra_update_video_info_label(void)
{
    if (video_info_cont == NULL) {
        return;
    }
    uint32_t fps = app_video_record_is_recording() ? app_video_record_get_actual_fps() : 0;
    char buf[32];
    /* %2lu right-aligns the fps in a fixed 2-char field: "0" occupies two
     * cells (" 0fps" -> "22fps"), so the H264 text never shifts when
     * recording starts. Exactly 16 cells. */
    snprintf(buf, sizeof(buf), "1080P %2lufps H264", (unsigned long)fps);
    ui_extra_set_fixed_text(video_info_cells, VIDEO_INFO_CELLS, buf);
}

/**
 * @brief Update the TEMP page from the latest MAX6675 reading snapshot
 */
static void ui_extra_update_temp_page(void)
{
    if (temp_value_cont == NULL) {
        return;
    }
    app_temp_reading_t r;
    bool have = app_temp_get_reading(&r);
    char val[24];
    const char *status;

    if (!have) {
        snprintf(val, sizeof(val), "---");
        status = "MAX6675";
    } else if (!r.valid) {
        snprintf(val, sizeof(val), "---");
        status = "no response";
    } else if (r.open_fault) {
        snprintf(val, sizeof(val), "--.-- C");
        status = "OPEN thermocouple";
    } else {
        snprintf(val, sizeof(val), "%.2f C", (double)r.temp_c);
        status = "MAX6675";
    }
    ui_extra_set_fixed_text(temp_value_cells, TEMP_PAGE_CELLS, val);
    lv_label_set_text(temp_status_label, status);
}

/**
 * @brief Update the main page battery voltage chip from the latest reading
 */
static void ui_extra_update_batt(void)
{
    if (batt_cont == NULL) {
        return;
    }
    app_batt_reading_t r;
    char val[16];
    bool low = false;
    if (app_batt_get_reading(&r) && r.valid) {
        snprintf(val, sizeof(val), "%.1fV", (double)r.vbat_mv / 1000.0);
        low = r.vbat_mv < APP_BATT_LOW_MV;
    } else {
        snprintf(val, sizeof(val), "---V");
    }
    ui_extra_set_fixed_text(batt_cells, BATT_VOLT_CELLS, val);
    lv_color_t color = low ? lv_color_hex(0xCC0000) : lv_color_hex(0x000000);
    for (int i = 0; i < BATT_VOLT_CELLS; i++) {
        lv_obj_set_style_text_color(batt_cells[i], color, 0);
    }
}

/**
 * @brief 1 Hz UI timer: refreshes the main page uptime clock on every
 *        second change and the video page actual-fps text
 */
static void ui_extra_clock_timer_cb(lv_timer_t *timer)
{
    if (clock_cont != NULL) {
        uint64_t up_s = esp_timer_get_time() / 1000000ULL;
        char buf[64];
        snprintf(buf, sizeof(buf), "%02llu:%02llu:%02llu",
                 (unsigned long long)(up_s / 3600),
                 (unsigned long long)((up_s / 60) % 60),
                 (unsigned long long)(up_s % 60));
        ui_extra_set_fixed_text(clock_cells, CLOCK_CELLS, buf);
    }

    ui_extra_update_video_info_label();
    ui_extra_update_wifi_status();
    ui_extra_update_batt();
}

/**
 * @brief 4 Hz UI timer for the TEMP page (only refreshes while shown)
 */
static void ui_extra_temp_timer_cb(lv_timer_t *timer)
{
    if (current_page == UI_PAGE_TEMP) {
        ui_extra_update_temp_page();
    }
}

static const char *wifi_level_str(int rssi)
{
    if (rssi >= -60) {
        return "High";
    }
    if (rssi >= -75) {
        return "Mid";
    }
    return "Low";
}
static lv_obj_t *selected_btn = NULL;
static lv_coord_t btn_width = 0;
static lv_coord_t btn_height = 0;

// Timers
static lv_timer_t *lv_video_timer = NULL;
static lv_timer_t *lv_usb_disk_timer = NULL;

// Settings options
static const char* const gyroscope_options[] = {"Off", "On"};
static const char* const od_options[] = {"Off", "On"};
static const char* const resolution_options[] = {"720P", "1080P", "480P"};
static const char* const flash_options[] = {"Off", "On"};

// Settings state
static int current_settings_item = 0;
static lv_obj_t* settings_items[5];
static settings_info_t current_settings;

static lv_obj_t *camera_settings_items[5]; 
static int current_camera_settings_item = 0;

typedef struct {
    const char* const* options;
    int option_count;
    int current_option;
    lv_obj_t* label;
} setting_options_t;

static setting_options_t settings_options[5];

// Page mapping
typedef struct {
    const char *name;
    int page;
} PageMapping;

static const PageMapping page_map[] = {
    {"Set WIFI", UI_PAGE_WIFI_QR},
    {"RECIPE", UI_PAGE_ALL_IN_ONE},
    {"VIDEO MODE", UI_PAGE_VIDEO_MODE},
    {"TEMP", UI_PAGE_TEMP},
    {"WEIGHT", UI_PAGE_WEIGHT},
    {"USB DISK", UI_PAGE_USB_DISK},
    {"SETTINGS", UI_PAGE_SETTINGS},
    {"VERSION", UI_PAGE_VERSION},
    {"WIFI", UI_PAGE_WIFI},
    {"BLE", UI_PAGE_BLE},
    {NULL, -1}
};

/* Forward declarations */
static void ui_extra_redirect_to_main_page(void);
static void ui_extra_redirect_to_all_in_one_page(void);
static void ui_extra_redirect_to_video_mode_page(void);
static void ui_extra_redirect_to_temp_page(void);
static void ui_extra_redirect_to_weight_page(void);
static void ui_extra_redirect_to_usb_disk_page(void);
static void ui_extra_redirect_to_settings_page(void);
static void ui_extra_redirect_to_version_page(void);
static void ui_extra_redirect_to_wifi_page(void);
static void ui_extra_redirect_to_wifi_qr_page(void);
static void ui_extra_redirect_to_ble_page(void);
static void ui_extra_clear_popup_window(void);

/*-------------------------------------------------*/
/* Settings Management Functions                    */
/*-------------------------------------------------*/

/**
 * @brief Save current settings to storage
 */
static void save_current_settings(void)
{
    settings_info_t *settings = &current_settings;

    app_storage_save_settings(settings);
}

/**
 * @brief Initialize camera settings display
 */
static void init_camera_settings_display(void) {
    // Set initial value of the slider
    lv_slider_set_value(ui_SliderPanelPanelSettingsContrast, contrast_percent, LV_ANIM_OFF);
    lv_slider_set_value(ui_SliderPanelPanelSettingsSaturation, saturation_percent, LV_ANIM_OFF);
    lv_slider_set_value(ui_SliderPanelPanelSettingsBrightness, brightness_percent, LV_ANIM_OFF);
    lv_slider_set_value(ui_SliderPanelPanelSettingsHue, hue_percent, LV_ANIM_OFF);
}

/**
 * @brief Save camera settings
 */
static void save_camera_settings(void)
{
    app_storage_save_camera_settings(contrast_percent, saturation_percent, 
                                    brightness_percent, hue_percent);
    
    app_isp_set_contrast(contrast_percent);
    app_isp_set_saturation(saturation_percent);
    app_isp_set_brightness(brightness_percent);
    app_isp_set_hue(hue_percent);
}

/**
 * @brief Update camera settings focus
 * @param item_index Index of the item to focus
 */
static void update_camera_settings_focus(int item_index) {
    // Clear focus of all items
    for (int i = 0; i < 5; i++) {
        lv_obj_clear_state(camera_settings_items[i], LV_STATE_FOCUSED);
    }
    
    // Set focus of the current item
    lv_obj_add_state(camera_settings_items[item_index], LV_STATE_FOCUSED);
    current_camera_settings_item = item_index;
}

/**
 * @brief Switch to camera settings panel
 */
static void switch_to_camera_settings_panel(void) {
    // Hide main settings panel
    lv_obj_add_flag(ui_PanelSettings, LV_OBJ_FLAG_HIDDEN);
    // Show camera settings panel
    lv_obj_clear_flag(ui_PanelCameraSettings, LV_OBJ_FLAG_HIDDEN);
    
    // Initialize camera settings items
    camera_settings_items[0] = ui_PanelPanelSettingsContrast;
    camera_settings_items[1] = ui_PanelPanelSettingsSaturation;
    camera_settings_items[2] = ui_PanelPanelSettingsBrightness;
    camera_settings_items[3] = ui_PanelPanelSettingsHue;
    camera_settings_items[4] = ui_PanelSettingsMenu; // "back to menu" item
    
    // Initialize camera settings display
    init_camera_settings_display();
    
    // Reset current selected item and focus on the first item
    current_camera_settings_item = 0;
    update_camera_settings_focus(current_camera_settings_item);
    
    // Update flag
    is_camera_settings_panel_active = true;
}

/**
 * @brief Switch to main settings panel
 */
static void switch_to_main_settings_panel(void) {
    // Hide camera settings panel
    lv_obj_add_flag(ui_PanelCameraSettings, LV_OBJ_FLAG_HIDDEN);
    // Show main settings panel
    lv_obj_clear_flag(ui_PanelSettings, LV_OBJ_FLAG_HIDDEN);
    
    // Update flag
    is_camera_settings_panel_active = false;
}

/**
 * @brief Update display for a specific setting
 * @param setting_index Index of the setting to update
 */
static void update_setting_display(int setting_index) {
    if (setting_index < 0 || setting_index >= 5) {
        ESP_LOGW(TAG, "Invalid setting index: %d", setting_index);
        return;
    }
    
    setting_options_t* opt = &settings_options[setting_index];
    const char* current_text = opt->options[opt->current_option];
    
    // Update the label text
    if (opt->label) {
        lv_label_set_text(opt->label, current_text);
    }
    
    // Update the current settings info
    switch (setting_index) {
        case 0:
            current_settings.gyroscope = current_text;
            break;
        case 1:
            current_settings.od = current_text;
            break;
        case 2:
            current_settings.resolution = current_text;
            break;
        case 3:
            current_settings.flash = current_text;
            break;
    }
    
    save_current_settings();

    ESP_LOGD(TAG, "Setting %d updated to: %s", setting_index, current_text);
}

/**
 * @brief Initialize settings options
 */
static void init_settings_options(void) {
    // Gyroscope options
    settings_options[0].options = gyroscope_options;
    settings_options[0].option_count = sizeof(gyroscope_options) / sizeof(gyroscope_options[0]);
    settings_options[0].current_option = 0;    // Set to 0, corresponds to "Off"
    settings_options[0].label = ui_LabelPanelPanelSettingsGyroscopeBody;
    
    // OD options
    settings_options[1].options = od_options;
    settings_options[1].option_count = sizeof(od_options) / sizeof(od_options[0]);
    settings_options[1].current_option = 1;    // Set to 1, corresponds to "On"
    settings_options[1].label = ui_LabelPanelPanelSettingsODBody;
    
    // Resolution options
    settings_options[2].options = resolution_options;
    settings_options[2].option_count = sizeof(resolution_options) / sizeof(resolution_options[0]);
    settings_options[2].current_option = 1;    // Set to 1, corresponds to "1080P"
    settings_options[2].label = ui_LabelPanelPanelSettingsResBody;
    
    // Flash options
    settings_options[3].options = flash_options;
    settings_options[3].option_count = sizeof(flash_options) / sizeof(flash_options[0]);
    settings_options[3].current_option = 1;    // Set to 1, corresponds to "On"
    settings_options[3].label = ui_LabelPanelPanelSettingsFlashBody;
    
    // Menu options
    settings_options[4].options = NULL;
    settings_options[4].option_count = 0;
    settings_options[4].current_option = 0;
    settings_options[4].label = ui_LabelPanelSettingsMenu;
    
    // Initialize the current settings info
    current_settings.gyroscope = gyroscope_options[0]; // Set to "Off"
    current_settings.od = od_options[1];           // Set to "On"
    current_settings.resolution = resolution_options[1];  // Set to "1080P"
    current_settings.flash = flash_options[1];    // Set to "On"
}

/**
 * @brief Initialize settings display
 */
static void init_settings_display(void) {
    for (int i = 0; i < 4; i++) {  // Only update the first four settings items
        update_setting_display(i);
    }
}

/*-------------------------------------------------*/
/* UI Utility Functions                            */
/*-------------------------------------------------*/

/**
 * @brief Set zoom level for an image object
 * @param obj Image object
 * @param zoom Zoom level
 */
static void app_extra_img_set_zoom(lv_obj_t * obj, uint16_t zoom)
{
    if (!obj) return;
    
    lv_img_t * img = (lv_img_t *)obj;
    if(zoom == img->zoom) return;

    if(zoom == 0) zoom = 1;

    lv_coord_t w = lv_obj_get_width(obj);
    lv_coord_t h = lv_obj_get_height(obj);
    lv_area_t a;
    _lv_img_buf_get_transformed_area(&a, w, h, img->angle, img->zoom >> 8, &img->pivot);
    a.x1 += obj->coords.x1 - 1;
    a.y1 += obj->coords.y1 - 1;
    a.x2 += obj->coords.x1 + 1;
    a.y2 += obj->coords.y1 + 1;
    lv_obj_invalidate_area(obj, &a);

    img->zoom = zoom;

    /* Disable invalidations because lv_obj_refresh_ext_draw_size would invalidate
     * the whole ext draw area */
    lv_disp_t * disp = lv_obj_get_disp(obj);
    lv_disp_enable_invalidation(disp, false);
    lv_obj_refresh_ext_draw_size(obj);
    lv_disp_enable_invalidation(disp, true);

    _lv_img_buf_get_transformed_area(&a, w, h, img->angle, img->zoom, &img->pivot);
    a.x1 += obj->coords.x1 - 1;
    a.y1 += obj->coords.y1 - 1;
    a.x2 += obj->coords.x1 + 1;
    a.y2 += obj->coords.y1 + 1;
    lv_obj_invalidate_area(obj, &a);
}

/**
 * @brief Create an image button
 * @param parent Parent object
 * @param img_src Image source
 * @param btn_text Button text
 * @return Created button object
 */
static lv_obj_t * create_img_button(lv_obj_t *parent, const void *img_src, const char *btn_text) {
    if (!parent || !img_src || !btn_text) {
        ESP_LOGW(TAG, "Invalid parameters for create_img_button");
        return NULL;
    }
    
    lv_obj_t * btn = lv_btn_create(parent);
    
    lv_obj_set_user_data(btn, (void *)btn_text);
    
    // Set the button style
    lv_obj_set_style_bg_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_shadow_spread(btn, 0, 0);
    lv_obj_set_style_shadow_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_ofs_x(btn, 0, 0);
    lv_obj_set_style_shadow_ofs_y(btn, 0, 0);
    
    lv_obj_set_width(btn, lv_pct(100));
    lv_obj_set_height(btn, 30);

    // Create and configure the icon
    lv_obj_t * img = lv_img_create(btn);
    lv_img_set_src(img, img_src);
    lv_obj_set_size(img, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_align(img, LV_ALIGN_CENTER, 0, 0);
    lv_img_set_zoom(img, IMG_BASE_ZOOM);
    lv_obj_refr_size(img);
    lv_img_set_size_mode(img, LV_IMG_SIZE_MODE_REAL);
    lv_obj_add_flag(img, LV_OBJ_FLAG_FLOATING);
    
    return btn;
}

/**
 * @brief Create a symbol-icon menu button (LVGL built-in symbol font)
 * @param parent Parent object
 * @param btn_text Button text (used as user data)
 * @param symbol LVGL symbol string (e.g. LV_SYMBOL_WIFI)
 * @return Created button object
 */
static lv_obj_t * create_text_button(lv_obj_t *parent, const char *btn_text, const char *symbol) {
    if (!parent || !btn_text || !symbol) {
        ESP_LOGW(TAG, "Invalid parameters for create_text_button");
        return NULL;
    }

    lv_obj_t * btn = lv_btn_create(parent);

    lv_obj_set_user_data(btn, (void *)btn_text);

    lv_obj_set_style_bg_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_shadow_spread(btn, 0, 0);
    lv_obj_set_style_shadow_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_ofs_x(btn, 0, 0);
    lv_obj_set_style_shadow_ofs_y(btn, 0, 0);

    lv_obj_set_width(btn, lv_pct(100));
    lv_obj_set_height(btn, 30);

    // Symbol label (built-in icon font, no image asset needed)
    lv_obj_t * label = lv_label_create(btn);
    lv_label_set_text(label, symbol);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(0x000000), 0);
    lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(label, LV_OBJ_FLAG_FLOATING);

    return btn;
}

/**
 * @brief Create a word-only menu button (no icon, larger text)
 * @param parent Parent object
 * @param btn_text Button text (used as user data and label)
 * @return Created button object
 */
static lv_obj_t * create_word_button(lv_obj_t *parent, const char *btn_text) {
    if (!parent || !btn_text) {
        ESP_LOGW(TAG, "Invalid parameters for create_word_button");
        return NULL;
    }

    lv_obj_t * btn = lv_btn_create(parent);

    lv_obj_set_user_data(btn, (void *)btn_text);

    lv_obj_set_style_bg_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_shadow_spread(btn, 0, 0);
    lv_obj_set_style_shadow_opa(btn, LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_ofs_x(btn, 0, 0);
    lv_obj_set_style_shadow_ofs_y(btn, 0, 0);

    lv_obj_set_width(btn, lv_pct(100));
    lv_obj_set_height(btn, 30);

    lv_obj_t * label = lv_label_create(btn);
    lv_label_set_text(label, btn_text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(0x000000), 0);
    lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(label, LV_OBJ_FLAG_FLOATING);

    return btn;
}

/**
 * @brief Update settings focus
 * @param new_item New selected item index
 */
static void update_settings_focus(int new_item)
{
    // Clear the focus of all settings items
    for (int i = 0; i < 5; i++) {
        lv_event_send(settings_items[i], LV_EVENT_DEFOCUSED, NULL);
    }
    
    // Set the focus of the new selected item
    current_settings_item = new_item;
    lv_event_send(settings_items[current_settings_item], LV_EVENT_FOCUSED, NULL);
    ESP_LOGD(TAG, "Settings: selected item %d", current_settings_item);
}

/*-------------------------------------------------*/
/* Event Callbacks                                 */
/*-------------------------------------------------*/

/**
 * @brief Scroll event callback
 * @param e Event data
 */
static void scroll_event_cb(lv_event_t * e)
{
    is_scrolling = true; 
    lv_obj_t * cont = lv_event_get_target(e);
    lv_area_t cont_a;
    lv_obj_get_coords(cont, &cont_a);
    lv_coord_t cont_y_center = cont_a.y1 + lv_area_get_height(&cont_a) / 2;

    // Calculate radius for circular motion effect
    lv_coord_t r = lv_obj_get_height(cont) * 7 / 10;
    uint32_t child_cnt = lv_obj_get_child_cnt(cont);
    
    // Find the closest child to center
    lv_obj_t * closest_child = NULL;
    lv_coord_t min_diff = LV_COORD_MAX;
    
    // Process each child button
    for(uint32_t i = 0; i < child_cnt; i++) {
        lv_obj_t * child = lv_obj_get_child(cont, i);
        lv_area_t child_a;
        lv_obj_get_coords(child, &child_a);

        // Calculate vertical distance from center
        lv_coord_t child_y_center = child_a.y1 + lv_area_get_height(&child_a) / 2;
        lv_coord_t diff_y = LV_ABS(child_y_center - cont_y_center);
        
        if(diff_y < min_diff) {
            min_diff = diff_y;
            closest_child = child;
        }

        // Calculate horizontal offset using circular motion
        lv_sqrt_res_t sqrt_res;
        lv_sqrt(r * r - diff_y * diff_y, &sqrt_res, 0x8000);
        lv_coord_t x = (diff_y >= r) ? r : sqrt_res.i - r;

        // Apply transformations
        lv_obj_set_style_translate_x(child, x, 0);
        lv_obj_set_style_opa(child, LV_OPA_COVER - lv_map(x, 0, r, LV_OPA_TRANSP, LV_OPA_COVER), 0);
        lv_obj_set_size(child, btn_width, btn_height);

        // Reset icon position
        lv_obj_t * img = lv_obj_get_child(child, 0);
        if(img) {
            app_extra_img_set_zoom(img, IMG_BASE_ZOOM);
            lv_obj_refr_size(img);
            lv_obj_align(img, LV_ALIGN_CENTER, 0, 0);
        }
    }
    
    // Apply special effects to closest child
    if(closest_child) {
        lv_obj_set_size(closest_child, btn_width * BTN_ZOOM_FACTOR, btn_height * BTN_ZOOM_FACTOR);
        lv_obj_t * img = lv_obj_get_child(closest_child, 0);
        if(img) {
            app_extra_img_set_zoom(img, IMG_BASE_ZOOM * IMG_ZOOM_FACTOR);
            lv_obj_refr_size(img);
            lv_obj_set_pos(img, IMG_ZOOM_OFFSET, 0);
        }
    }
}

/**
 * @brief Scroll end event callback
 * @param e Event data
 */
static void scroll_end_event_cb(lv_event_t * e)
{
    lv_obj_t * cont = lv_event_get_target(e);
    
    // Get the center coordinates of the container
    lv_area_t cont_a;
    lv_obj_get_coords(cont, &cont_a);
    lv_coord_t cont_y_center = cont_a.y1 + lv_area_get_height(&cont_a) / 2;
    
    // Find the closest child to the center
    uint32_t child_cnt = lv_obj_get_child_cnt(cont);
    lv_obj_t * closest_child = NULL;
    lv_coord_t min_diff = LV_COORD_MAX;
    
    for(uint32_t i = 0; i < child_cnt; i++) {
        lv_obj_t * child = lv_obj_get_child(cont, i);
        lv_area_t child_a;
        lv_obj_get_coords(child, &child_a);
        
        lv_coord_t child_y_center = child_a.y1 + lv_area_get_height(&child_a) / 2;
        lv_coord_t diff_y = LV_ABS(child_y_center - cont_y_center);
        
        if(diff_y < min_diff) {
            min_diff = diff_y;
            closest_child = child;
        }
    }
    
    // After scroll end, apply the styles again
    if(closest_child) {
        selected_btn = closest_child;
        const char* btn_text = lv_obj_get_user_data(selected_btn);
        if (btn_text) {
            ESP_LOGD(TAG, "selected: %s", btn_text);
        }

        // Reset the styles of all children
        for(uint32_t i = 0; i < child_cnt; i++) {
            lv_obj_t * child = lv_obj_get_child(cont, i);
            lv_obj_set_size(child, btn_width, btn_height);

            // Reset the icon position to the default position
            lv_obj_t * img = lv_obj_get_child(child, 0);
            if(img && lv_obj_check_type(img, &lv_img_class)) {
                lv_img_set_zoom(img, IMG_BASE_ZOOM);
                lv_obj_refr_size(img);
                lv_obj_align(img, LV_ALIGN_CENTER, 0, 0);
            }
        }
        
        // Zoom the selected child
        lv_obj_set_size(closest_child, btn_width * BTN_ZOOM_FACTOR, btn_height * BTN_ZOOM_FACTOR);

        // Set the special position for the center button
        lv_obj_t * img = lv_obj_get_child(closest_child, 0);
        if(img && lv_obj_check_type(img, &lv_img_class)) {
            lv_img_set_zoom(img, IMG_BASE_ZOOM * IMG_ZOOM_FACTOR);
            lv_obj_refr_size(img);
            lv_obj_set_pos(img, IMG_ZOOM_OFFSET, 0);
        }
        
        // Scroll to the view
        lv_obj_scroll_to_view(closest_child, LV_ANIM_ON);
    }

    is_scrolling = false; 
}

/*-------------------------------------------------*/
/* Timer Callbacks                                 */
/*-------------------------------------------------*/

/**
 * @brief USB disk timer callback
 * @param timer Timer object
 */
static void usb_disk_timer_callback(lv_timer_t * timer)
{
    lv_obj_add_flag(ui_ImageScreenUSBWarning, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_ImageScreenUSB, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageScreenUSBSuccess, LV_OBJ_FLAG_HIDDEN);

    if (lv_usb_disk_timer) {
        lv_timer_del(lv_usb_disk_timer);
        lv_usb_disk_timer = NULL;
    }
}

/**
 * @brief Video timer callback
 * @param timer Timer object
 */
static void video_timer_callback(lv_timer_t * timer)
{
    video_recording_seconds++;
    uint32_t hours = video_recording_seconds / 3600;
    uint32_t minutes = (video_recording_seconds % 3600) / 60;
    uint32_t seconds = video_recording_seconds % 60;
    
    if (hours > 0) {
        lv_label_set_text_fmt(ui_LabelRedDotTime, "%02lu:%02lu:%02lu", hours, minutes, seconds);
    } else {
        lv_label_set_text_fmt(ui_LabelRedDotTime, "%02lu:%02lu", minutes, seconds);
    }
}

/*-------------------------------------------------*/
/* UI Creation Functions                           */
/*-------------------------------------------------*/

/**
 * @brief Create scroll container
 */
static void lv_scroll_create(void)
{
    // Light-gray backdrop behind the main menu (covers the live preview)
    main_bg = lv_obj_create(ui_PanelCanvas);
    lv_obj_set_size(main_bg, 240, 240);
    lv_obj_set_style_bg_color(main_bg, lv_color_hex(0xE0E0E0), 0);
    lv_obj_set_style_bg_opa(main_bg, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(main_bg, 0, 0);
    lv_obj_set_style_radius(main_bg, 0, 0);

    // Create main container
    scroll_cont = lv_obj_create(ui_PanelCanvas);
    lv_obj_set_size(scroll_cont, 240, 240);
    lv_obj_align(scroll_cont, LV_ALIGN_CENTER, -65, 0);
    
    // Set container properties
    lv_obj_set_style_pad_row(scroll_cont, 10, 0);
    lv_obj_set_flex_flow(scroll_cont, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_radius(scroll_cont, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_clip_corner(scroll_cont, true, 0);
    
    // Configure scrolling behavior
    lv_obj_set_scroll_dir(scroll_cont, LV_DIR_VER);
    lv_obj_set_scroll_snap_y(scroll_cont, LV_SCROLL_SNAP_CENTER);
    lv_obj_set_scrollbar_mode(scroll_cont, LV_SCROLLBAR_MODE_OFF);
    
    // Add scroll event handlers
    lv_obj_add_event_cb(scroll_cont, scroll_event_cb, LV_EVENT_SCROLL, NULL);
    lv_obj_add_event_cb(scroll_cont, scroll_end_event_cb, LV_EVENT_SCROLL_END, NULL);

    // Set container visual style
    lv_obj_set_style_bg_opa(scroll_cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(scroll_cont, LV_OPA_TRANSP, 0);

    const char* btn_texts[] = {
        "Set WIFI", "RECIPE", "VIDEO MODE", "TEMP", "WEIGHT",
        "USB DISK", "SETTINGS", "VERSION", "WIFI", "BLE"
    };

    // Define the image source for each button (NULL = symbol button)
    const void* img_srcs[] = {
        NULL, NULL, &ui_img_video_big_png, NULL, NULL,
        &ui_img_usb_big_png, &ui_img_settings_big_png, NULL, NULL, NULL
    };

    // LVGL built-in symbols for symbol buttons (index matches img_srcs);
    // NULL for both img and symbol = word-only button (larger text)
    const char* btn_symbols[] = {
        NULL,                 // Set WIFI (word button)
        NULL,                 // RECIPE (word button)
        NULL,                 // VIDEO MODE
        NULL,                 // TEMP (word button)
        NULL,                 // WEIGHT (word button)
        NULL,                 // USB DISK
        NULL,                 // SETTINGS
        LV_SYMBOL_LIST,       // VERSION
        LV_SYMBOL_WIFI,       // WIFI
        LV_SYMBOL_BLUETOOTH,  // BLE
    };

    // Use a loop to create all buttons
    lv_obj_t *btn = NULL;
    for (int i = 0; i < sizeof(btn_texts)/sizeof(btn_texts[0]); i++) {
        if (img_srcs[i] == NULL && btn_symbols[i] == NULL) {
            btn = create_word_button(
                scroll_cont,
                btn_texts[i]
            );
        } else if (img_srcs[i] == NULL) {
            btn = create_text_button(
                scroll_cont,
                btn_texts[i],
                btn_symbols[i]
            );
        } else {
            btn = create_img_button(
                scroll_cont,
                img_srcs[i],
                btn_texts[i]
            );
        }
    }
        
    lv_obj_update_layout(btn);
    btn_width = lv_obj_get_width(btn);
    btn_height = lv_obj_get_height(btn);

    // Initialize scroll position
    lv_event_send(scroll_cont, LV_EVENT_SCROLL, NULL);
    lv_obj_scroll_to_view(lv_obj_get_child(scroll_cont, 0), LV_ANIM_OFF);

    /* Keep the gray backdrop under every overlay (popups, masks, arrows) */
    lv_obj_move_background(main_bg);
}

/*-------------------------------------------------*/
/* Page Management Functions                       */
/*-------------------------------------------------*/

/**
 * @brief Make an SSID displayable in the status chip
 *
 * Max 10 characters. Bytes that are not printable ASCII (e.g. UTF-8
 * multibyte sequences) become '*'. SSIDs longer than 10 chars are
 * truncated to the first 8 and the last two slots become "..".
 */
static void ui_extra_sanitize_ssid(const char *ssid, char *out, size_t out_len)
{
    size_t raw = strlen(ssid);
    size_t keep = (raw > 10) ? 8 : raw;
    size_t n = 0;

    for (size_t i = 0; i < keep && n + 1 < out_len; i++) {
        unsigned char c = (unsigned char)ssid[i];
        out[n++] = (c >= 0x20 && c <= 0x7E) ? (char)c : '*';
    }
    if (raw > 10 && n + 2 < out_len) {
        out[n++] = '.';
        out[n++] = '.';
    }
    out[n] = '\0';
}

/**
 * @brief Create the main page WiFi status chip (bottom center, lazy)
 */
static void ui_extra_create_wifi_status(void)
{
    if (wifi_status_cont != NULL) {
        return;
    }

    wifi_status_cont = lv_obj_create(ui_PanelCanvas);
    lv_obj_set_style_bg_color(wifi_status_cont, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(wifi_status_cont, LV_OPA_80, 0);
    lv_obj_set_style_radius(wifi_status_cont, 8, 0);
    lv_obj_set_style_border_width(wifi_status_cont, 0, 0);
    lv_obj_set_style_pad_all(wifi_status_cont, 6, 0);
    lv_obj_set_style_pad_column(wifi_status_cont, 4, 0);
    lv_obj_set_flex_flow(wifi_status_cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(wifi_status_cont, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_size(wifi_status_cont, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    /* One row up: the row below (y=-6) now holds the IP line */
    lv_obj_align(wifi_status_cont, LV_ALIGN_BOTTOM_MID, 0, -36);

    wifi_status_icon = lv_label_create(wifi_status_cont);
    lv_obj_set_style_text_font(wifi_status_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(wifi_status_icon, lv_color_hex(0x000000), 0);
    lv_label_set_text(wifi_status_icon, LV_SYMBOL_WIFI);
    lv_obj_update_layout(wifi_status_icon);

    /* Diagonal slash over the icon = not connected. Floating keeps it out
     * of the flex row; aligned over the icon's glyph box. */
    wifi_status_slash = lv_line_create(wifi_status_cont);
    lv_obj_add_flag(wifi_status_slash, LV_OBJ_FLAG_FLOATING);
    lv_obj_set_style_line_color(wifi_status_slash, lv_color_hex(0x000000), 0);
    lv_obj_set_style_line_width(wifi_status_slash, 2, 0);
    static lv_point_t slash_pts[2];
    slash_pts[0].x = 0;
    slash_pts[0].y = lv_obj_get_height(wifi_status_icon) - 1;
    slash_pts[1].x = lv_obj_get_width(wifi_status_icon) - 1;
    slash_pts[1].y = 0;
    lv_line_set_points(wifi_status_slash, slash_pts, 2);
    lv_obj_set_size(wifi_status_slash, lv_obj_get_width(wifi_status_icon),
                    lv_obj_get_height(wifi_status_icon));
    lv_obj_align_to(wifi_status_slash, wifi_status_icon, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(wifi_status_slash, LV_OBJ_FLAG_HIDDEN);

    wifi_status_name = lv_label_create(wifi_status_cont);
    lv_obj_set_style_text_font(wifi_status_name, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(wifi_status_name, lv_color_hex(0x000000), 0);
    lv_label_set_text(wifi_status_name, "");

    /* IP line below the chip (same translucent chip look): shows the LAN
     * file browser address once WiFi is up, "IP: -" otherwise. */
    wifi_status_ip = lv_label_create(ui_PanelCanvas);
    lv_obj_set_style_text_font(wifi_status_ip, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(wifi_status_ip, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_color(wifi_status_ip, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(wifi_status_ip, LV_OPA_80, 0);
    lv_obj_set_style_pad_all(wifi_status_ip, 4, 0);
    lv_obj_set_style_radius(wifi_status_ip, 6, 0);
    lv_obj_align(wifi_status_ip, LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_label_set_text(wifi_status_ip, "IP: -");
}

/**
 * @brief Refresh the main page WiFi status chip (icon color + SSID)
 *
 * Runs on the 1 Hz UI timer; on non-main pages the chip is hidden so the
 * updates are free no-ops.
 */
static void ui_extra_update_wifi_status(void)
{
    if (wifi_status_cont == NULL) {
        return;
    }

    if (app_wifi_is_connected()) {
        char ssid[33] = {0};
        char shown[11] = {0};
        app_wifi_get_ssid(ssid, sizeof(ssid));
        ui_extra_sanitize_ssid(ssid, shown, sizeof(shown));
        lv_obj_add_flag(wifi_status_slash, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(wifi_status_name, shown);
    } else {
        /* Icon stays black in both states — the slash is the signal */
        lv_obj_clear_flag(wifi_status_slash, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(wifi_status_name, "");
    }

    /* IP line: "-" while disconnected, browser address once connected */
    char ip[32];
    char ip_line[40];
    app_wifi_get_ip(ip, sizeof(ip));
    snprintf(ip_line, sizeof(ip_line), "IP: %s", ip);
    lv_label_set_text(wifi_status_ip, ip_line);
}

/**
 * @brief Clear all UI elements from the current page
 */
void ui_extra_clear_page(void)
{
    lv_obj_add_flag(ui_ImageCanvasSelect, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_ImageCanvasUp, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_ImageCanvasDown, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_PanelCanvasMaskLarge, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupCamera, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_ImageCanvasNOSDcard, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_ImageCanvasSDcard, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_ImageCanvasMenu, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_LabelCanvas2X, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_LabelCanvas3X, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_LabelCanvasFactor, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasMaskCamera, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasMaskAICamera, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupCameraInterval, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasMaskCameraInterval, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_LabelCanvas5mplus, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_LabelCanvas5mSub, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_LabelCanvasInvervalTime, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasMaskVideoMode, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupIntervalTimerWarning, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupIntervalTimerWarningEnd, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN | LV_OBJ_FLAG_ADV_HITTEST);
    lv_obj_add_flag(ui_LabelRedDotTime, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelSettings, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelSettingsMenu, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(ui_PanelCanvasPopupAICamera, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(scroll_cont, LV_OBJ_FLAG_HIDDEN);

    // Hide the main menu backdrop (shown again by redirect_to_main_page)
    if (main_bg != NULL) {
        lv_obj_add_flag(main_bg, LV_OBJ_FLAG_HIDDEN);
    }
    
    // Hide placeholder page label if it exists
    if (placeholder_label != NULL) {
        lv_obj_add_flag(placeholder_label, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide video info text if it exists
    if (video_info_cont != NULL) {
        lv_obj_add_flag(video_info_cont, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide main page uptime clock if it exists
    if (clock_cont != NULL) {
        lv_obj_add_flag(clock_cont, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide main page battery voltage chip if it exists
    if (batt_cont != NULL) {
        lv_obj_add_flag(batt_cont, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide version page label if it exists
    if (version_page_label != NULL) {
        lv_obj_add_flag(version_page_label, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide WiFi page labels if they exist
    if (wifi_page_label != NULL) {
        lv_obj_add_flag(wifi_page_label, LV_OBJ_FLAG_HIDDEN);
    }
    if (wifi_level_label != NULL) {
        lv_obj_add_flag(wifi_level_label, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide Set WIFI page status chip if it exists
    if (qr_status_label != NULL) {
        lv_obj_add_flag(qr_status_label, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide the main page WiFi status chip if it exists
    if (wifi_status_cont != NULL) {
        lv_obj_add_flag(wifi_status_cont, LV_OBJ_FLAG_HIDDEN);
    }
    if (wifi_status_ip != NULL) {
        lv_obj_add_flag(wifi_status_ip, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide BLE page label if it exists
    if (ble_page_label != NULL) {
        lv_obj_add_flag(ble_page_label, LV_OBJ_FLAG_HIDDEN);
    }

    // Hide TEMP page elements if they exist
    if (temp_title_label != NULL) {
        lv_obj_add_flag(temp_title_label, LV_OBJ_FLAG_HIDDEN);
    }
    if (temp_value_cont != NULL) {
        lv_obj_add_flag(temp_value_cont, LV_OBJ_FLAG_HIDDEN);
    }
    if (temp_status_label != NULL) {
        lv_obj_add_flag(temp_status_label, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief Clear popup windows
 */
static void ui_extra_clear_popup_window(void)
{
    if(!lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {

            lv_obj_add_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief Redirect to main page
 */
static void ui_extra_redirect_to_main_page(void)
{
    current_page = UI_PAGE_MAIN;

    ui_extra_clear_page();

    lv_obj_clear_flag(scroll_cont, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasSelect, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasUp, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasDown, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_PanelCanvasMaskLarge, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);
    }
    if (clock_cont != NULL) {
        lv_obj_clear_flag(clock_cont, LV_OBJ_FLAG_HIDDEN);
    }
    if (batt_cont != NULL) {
        lv_obj_clear_flag(batt_cont, LV_OBJ_FLAG_HIDDEN);
        ui_extra_update_batt();
    }

    /* WiFi status chip (bottom center): icon + connected SSID, IP line below */
    ui_extra_create_wifi_status();
    lv_obj_clear_flag(wifi_status_cont, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(wifi_status_ip, LV_OBJ_FLAG_HIDDEN);
    ui_extra_update_wifi_status();

    _ui_screen_change(&ui_ScreenCamera, LV_SCR_LOAD_ANIM_NONE, 0, 0, ui_ScreenCamera_screen_init);
}

/**
 * @brief Show the shared "coming soon" placeholder page
 *        (RECIPE / TEMP / WEIGHT are reserved features)
 * @param title Page title
 */
static void ui_extra_show_placeholder_page(const char *title)
{
    ui_extra_clear_page();

    if (placeholder_label == NULL) {
        placeholder_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(placeholder_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(placeholder_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(placeholder_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(placeholder_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(placeholder_label, 15, 0);
        lv_obj_set_style_radius(placeholder_label, 8, 0);
        lv_obj_align(placeholder_label, LV_ALIGN_CENTER, 0, 0);
    }

    char buf[64];
    snprintf(buf, sizeof(buf), "%s\nComing soon", title);
    lv_label_set_text(placeholder_label, buf);

    lv_obj_clear_flag(placeholder_label, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // info page: gray backdrop
    }
}

/**
 * @brief Redirect to RECIPE page (reserved)
 */
static void ui_extra_redirect_to_all_in_one_page(void)
{
    current_page = UI_PAGE_ALL_IN_ONE;
    ui_extra_show_placeholder_page("RECIPE");
}

/**
 * @brief Redirect to TEMP page: live MAX6675 temperature readout
 */
static void ui_extra_redirect_to_temp_page(void)
{
    current_page = UI_PAGE_TEMP;

    ui_extra_clear_page();

    if (temp_value_cont == NULL) {
        temp_title_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(temp_title_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(temp_title_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(temp_title_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(temp_title_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_left(temp_title_label, 10, 0);
        lv_obj_set_style_pad_right(temp_title_label, 10, 0);
        lv_obj_set_style_pad_top(temp_title_label, 4, 0);
        lv_obj_set_style_pad_bottom(temp_title_label, 4, 0);
        lv_obj_set_style_radius(temp_title_label, 6, 0);
        lv_label_set_text(temp_title_label, "TEMP");
        lv_obj_align(temp_title_label, LV_ALIGN_CENTER, 0, -52);

        /* Big value in fixed-width cells: montserrat is proportional, so a
         * plain label wiggles as digits change. ASCII only ("C"): the cell
         * blitter works one byte per cell (degree sign is 2 bytes UTF-8). */
        temp_value_cont = ui_extra_create_fixed_text(ui_ScreenCamera, &lv_font_montserrat_24,
                                                     "0123456789.- C", 6,
                                                     temp_value_cells, TEMP_PAGE_CELLS);
        lv_obj_align(temp_value_cont, LV_ALIGN_CENTER, 0, 0);

        temp_status_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(temp_status_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(temp_status_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(temp_status_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(temp_status_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_left(temp_status_label, 10, 0);
        lv_obj_set_style_pad_right(temp_status_label, 10, 0);
        lv_obj_set_style_pad_top(temp_status_label, 4, 0);
        lv_obj_set_style_pad_bottom(temp_status_label, 4, 0);
        lv_obj_set_style_radius(temp_status_label, 6, 0);
        lv_label_set_text(temp_status_label, "MAX6675");
        lv_obj_align(temp_status_label, LV_ALIGN_CENTER, 0, 52);
    }

    lv_obj_clear_flag(temp_title_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(temp_value_cont, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(temp_status_label, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // info page: gray backdrop
    }
    ui_extra_update_temp_page();
}

/**
 * @brief Redirect to WEIGHT page (reserved)
 */
static void ui_extra_redirect_to_weight_page(void)
{
    current_page = UI_PAGE_WEIGHT;
    ui_extra_show_placeholder_page("WEIGHT");
}

/**
 * @brief Redirect to video mode page
 */
static void ui_extra_redirect_to_video_mode_page(void)
{
    current_page = UI_PAGE_VIDEO_MODE;

    ui_extra_clear_page();

    /* No zoom-hint popup anymore (photo zoom feature deleted). Keep the
     * rest of the page chrome: the small semicircle mask with the video
     * icon, the menu icon and the SD card indicator. The x2/x3/factor
     * zoom labels stay hidden. */
    lv_obj_clear_flag(ui_PanelCanvasMaskVideoMode, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasMenu, LV_OBJ_FLAG_HIDDEN);
    if (is_sd_card_mounted) {
        lv_obj_clear_flag(ui_ImageCanvasSDcard, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(ui_ImageCanvasNOSDcard, LV_OBJ_FLAG_HIDDEN);
    }

    /* Video info text: actual resolution / fps / codec */
    if (video_info_cont == NULL) {
        video_info_cont = ui_extra_create_fixed_text(ui_ScreenCamera, &lv_font_montserrat_16,
                                                     "0123456789 fpsH264P", 4,
                                                     video_info_cells, VIDEO_INFO_CELLS);
        lv_obj_set_style_radius(video_info_cont, 4, 0);
        lv_obj_align(video_info_cont, LV_ALIGN_BOTTOM_MID, 0, -6);
    }
    ui_extra_update_video_info_label();
    lv_obj_clear_flag(video_info_cont, LV_OBJ_FLAG_HIDDEN);
}

/**
 * @brief Redirect to USB disk page
 */
static void ui_extra_redirect_to_usb_disk_page(void)
{
    current_page = UI_PAGE_USB_DISK;

    ui_extra_clear_page();
    
    _ui_screen_change(&ui_ScreenUSB, LV_SCR_LOAD_ANIM_NONE, 0, 0, ui_ScreenUSB_screen_init);

    if(is_usb_disk_mounted) {
        lv_obj_add_flag(ui_ImageScreenUSB, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_ImageScreenUSBWarning, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui_ImageScreenUSBSuccess, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(ui_ImageScreenUSB, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_ImageScreenUSBSuccess, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(ui_ImageScreenUSBWarning, LV_OBJ_FLAG_HIDDEN);
    }

    if(is_sd_card_mounted) {
        lv_obj_add_flag(ui_ImageUSBNOSDcard, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(ui_ImageUSBNOSDcard, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief Redirect to settings page
 */
static void ui_extra_redirect_to_settings_page(void)
{
    current_page = UI_PAGE_SETTINGS;

    ui_extra_clear_page();

    lv_obj_clear_flag(ui_PanelSettings, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_PanelSettingsMenu, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasSelect, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasUp, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(ui_ImageCanvasDown, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // menu page: gray backdrop
    }

    // Initialize settings items
    settings_items[0] = ui_PanelPanelSettingsGyroscope;
    settings_items[1] = ui_PanelPanelSettingsLanguage;
    settings_items[2] = ui_PanelPanelSettingsRes;
    settings_items[3] = ui_PanelPanelSettingsFlash;
    settings_items[4] = ui_PanelSettingsMenu;
    
    // Initialize the settings display
    init_settings_display();
    
    // Reset the current selected item and focus the first item
    current_settings_item = 0;
    update_settings_focus(current_settings_item);

    is_camera_settings_panel_active = false;
}

/**
 * @brief Redirect to version page
 */
static void ui_extra_redirect_to_version_page(void)
{
    current_page = UI_PAGE_VERSION;

    ui_extra_clear_page();

    const esp_app_desc_t *desc = esp_app_get_description();

    if (version_page_label == NULL) {
        version_page_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(version_page_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(version_page_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(version_page_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(version_page_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(version_page_label, 15, 0);
        lv_obj_set_style_radius(version_page_label, 8, 0);
        lv_obj_align(version_page_label, LV_ALIGN_CENTER, 0, 0);
    }

    char buf[160];
    snprintf(buf, sizeof(buf),
             "VERSION\nFirmware: %s\nIDF: %s\nBuilt: %s %s",
             desc->version, desc->idf_ver, desc->date, desc->time);
    lv_label_set_text(version_page_label, buf);

    lv_obj_clear_flag(version_page_label, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // info page: gray backdrop
    }
}

/**
 * @brief Render the WiFi scan page content (current page slice)
 */
static void ui_extra_render_wifi_page(void)
{
    int pages = (wifi_ap_count + WIFI_AP_PER_PAGE - 1) / WIFI_AP_PER_PAGE;
    if (pages == 0) {
        pages = 1;
    }
    if (wifi_page_index >= pages) {
        wifi_page_index = pages - 1;
    }
    int start = wifi_page_index * WIFI_AP_PER_PAGE;
    int end = start + WIFI_AP_PER_PAGE;
    if (end > wifi_ap_count) {
        end = wifi_ap_count;
    }

    char buf[256];
    int off = 0;
    off += snprintf(buf + off, sizeof(buf) - off, "WiFi Scan (%d APs)\n", wifi_ap_count);
    for (int i = start; i < end; i++) {
        off += snprintf(buf + off, sizeof(buf) - off, "%s\n", wifi_ap_lines[i]);
    }
    if (wifi_ap_count == 0) {
        off += snprintf(buf + off, sizeof(buf) - off, "No APs found\n");
    }
    off += snprintf(buf + off, sizeof(buf) - off, "\nPage %d/%d", wifi_page_index + 1, pages);
    lv_label_set_text(wifi_page_label, buf);

    /* Right column: signal levels. Line count must match the page label
     * exactly (same font -> same line height -> rows stay aligned). */
    char lvl[64];
    off = 0;
    off += snprintf(lvl + off, sizeof(lvl) - off, "\n");               // header line
    for (int i = start; i < end; i++) {
        off += snprintf(lvl + off, sizeof(lvl) - off, "%s\n",
                        wifi_level_str(wifi_ap_rssi[i]));
    }
    if (wifi_ap_count == 0) {
        off += snprintf(lvl + off, sizeof(lvl) - off, "\n");           // "No APs found" line
    }
    off += snprintf(lvl + off, sizeof(lvl) - off, "\n");               // blank line
    off += snprintf(lvl + off, sizeof(lvl) - off, "\n");               // "Page x/y" line
    lv_label_set_text(wifi_level_label, lvl);

    /* The page label's height changes with the text (scan states), so
     * re-anchor the level column to its text area's top-right corner
     * after every render. */
    lv_obj_update_layout(wifi_page_label);
    lv_obj_align_to(wifi_level_label, wifi_page_label, LV_ALIGN_TOP_RIGHT, 0, 0);
}

/**
 * @brief Create a persistent worker task with a PSRAM stack
 *
 * v5.5 allocates task stacks from internal RAM only, and after BLE bring-up
 * the largest free internal block can drop below 4KB - plain xTaskCreate
 * then fails silently and the page stays stuck on "Scanning...". The stack
 * lives in PSRAM instead (allocated once, kept forever); the task itself is
 * a worker loop triggered per page entry via task notification, so it is
 * created exactly once and never deleted (static TCB reuse hazard).
 *
 * @return task handle, or NULL on failure
 */
static TaskHandle_t ui_extra_create_psram_task(TaskFunction_t fn,
                                               const char *name,
                                               StackType_t **stack,
                                               StaticTask_t *tcb,
                                               UBaseType_t prio,
                                               uint32_t stack_bytes)
{
    if (*stack == NULL) {
        *stack = heap_caps_malloc(stack_bytes,
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (*stack == NULL) {
            ESP_LOGE(TAG, "%s: no PSRAM for task stack", name);
            return NULL;
        }
    }
    TaskHandle_t handle = xTaskCreateStatic(fn, name,
                                            stack_bytes / sizeof(StackType_t),
                                            NULL, prio, *stack, tcb);
    if (handle == NULL) {
        ESP_LOGE(TAG, "%s: task create failed", name);
    }
    return handle;
}

/**
 * @brief Background WiFi scan worker (PSRAM stack, notification-triggered)
 */
static void wifi_scan_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* First entry to this page brings up the esp-hosted SDIO link
         * (lazy WiFi: not started at boot). Takes a few seconds. */
        if (app_wifi_init() != ESP_OK) {
            bsp_display_lock(0);
            lv_label_set_text(wifi_page_label, "WiFi Scan\nWiFi start failed");
            bsp_display_unlock();
            continue;
        }

        wifi_ap_record_t *recs = NULL;
        uint16_t num = 0;
        int ret = app_wifi_scan_sorted(&recs, &num);

        bsp_display_lock(0);
        wifi_ap_count = 0;
        wifi_page_index = 0;
        if (ret == 0 && num > 0) {
            for (int i = 0; i < num; i++) {
                snprintf(wifi_ap_lines[i], sizeof(wifi_ap_lines[0]),
                         "%2d.%.*s", i + 1, WIFI_SSID_MAX, (char *)recs[i].ssid);
                wifi_ap_rssi[i] = recs[i].rssi;
            }
            wifi_ap_count = num;
            free(recs);
        }
        ui_extra_render_wifi_page();
        bsp_display_unlock();
    }
}

/**
 * @brief Redirect to WiFi scan page
 */
static void ui_extra_redirect_to_wifi_page(void)
{
    current_page = UI_PAGE_WIFI;

    ui_extra_clear_page();

    if (wifi_page_label == NULL) {
        wifi_page_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(wifi_page_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(wifi_page_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(wifi_page_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(wifi_page_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(wifi_page_label, 10, 0);
        lv_obj_set_style_radius(wifi_page_label, 8, 0);
        lv_obj_set_width(wifi_page_label, 230);
        lv_label_set_long_mode(wifi_page_label, LV_LABEL_LONG_CLIP);
        lv_obj_align(wifi_page_label, LV_ALIGN_CENTER, 0, 0);

        /* Right-aligned signal strength column, overlaid on the page label */
        wifi_level_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(wifi_level_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(wifi_level_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_text_align(wifi_level_label, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_bg_opa(wifi_level_label, LV_OPA_TRANSP, 0);
        lv_obj_set_width(wifi_level_label, 45);
        lv_label_set_long_mode(wifi_level_label, LV_LABEL_LONG_CLIP);
        /* align_to offsets are relative to the base's CONTENT area
         * (pad already included) -> (0,0) = text area's top-right corner */
        lv_obj_align_to(wifi_level_label, wifi_page_label, LV_ALIGN_TOP_RIGHT, 0, 0);
    }

    wifi_ap_count = 0;
    wifi_page_index = 0;
    lv_label_set_text(wifi_page_label, "WiFi Scan\nScanning...");
    lv_label_set_text(wifi_level_label, "");
    lv_obj_clear_flag(wifi_page_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(wifi_level_label, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // info page: gray backdrop
    }

    /* Run the scan in a background task so the UI task never blocks */
    if (wifi_scan_task_handle == NULL) {
        wifi_scan_task_handle = ui_extra_create_psram_task(
            wifi_scan_task, "wifi_scan", &wifi_scan_stack, &wifi_scan_tcb,
            5, 4096);
    }
    if (wifi_scan_task_handle != NULL) {
        xTaskNotifyGive(wifi_scan_task_handle);
    } else {
        bsp_display_lock(0);
        lv_label_set_text(wifi_page_label, "WiFi Scan\nNo memory for task");
        bsp_display_unlock();
    }
}

/**
 * @brief app_qr result callback for the Set WIFI page (qr task context)
 *
 * Updates the status chip under bsp_display_lock — LVGL calls from a
 * non-LVGL task must hold the port lock (same pattern as wifi_scan_task).
 */
static void ui_extra_qr_result_cb(app_qr_event_t evt, const char *detail, void *ctx)
{
    /* Defensive: events can only be in flight while armed on a camera
     * page, and leaving the page unregisters the callback first — but a
     * connect may still be running inside app_wifi_connect() when the
     * user presses MENU, and that completion event dies with the
     * unregister. Re-check anyway. */
    if (current_page != UI_PAGE_WIFI_QR) {
        return;
    }

    const char *text = NULL;
    switch (evt) {
        case APP_QR_EVT_CONNECTING:
            snprintf(qr_status_buf, sizeof(qr_status_buf),
                     "Connecting to\n\"%s\"...", detail);
            text = qr_status_buf;
            break;
        case APP_QR_EVT_CONNECTED:
            snprintf(qr_status_buf, sizeof(qr_status_buf),
                     "Connected!\nIP: %s\nSaved to NVS\nMENU: back", detail);
            text = qr_status_buf;
            break;
        case APP_QR_EVT_FAILED:
            snprintf(qr_status_buf, sizeof(qr_status_buf),
                     "Connect failed: %s\nENCODER: retry\nMENU: back", detail);
            text = qr_status_buf;
            break;
        default:
            break;   /* SCANNING / FOUND: the static "Scanning..." chip stays */
    }
    if (text == NULL) {
        return;
    }

    bsp_display_lock(0);
    lv_label_set_text(qr_status_label, text);
    bsp_display_unlock();
}

/**
 * @brief Redirect to Set WIFI page (QR WiFi config via camera)
 *
 * The preview branch routes frames here automatically (camera page), so
 * the viewfinder runs at full rate; arming QR adds the decode branch.
 */
static void ui_extra_redirect_to_wifi_qr_page(void)
{
    current_page = UI_PAGE_WIFI_QR;

    ui_extra_clear_page();

    if (qr_status_label == NULL) {
        qr_status_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(qr_status_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(qr_status_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(qr_status_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(qr_status_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(qr_status_label, 10, 0);
        lv_obj_set_style_radius(qr_status_label, 8, 0);
        lv_obj_set_width(qr_status_label, 230);
        lv_label_set_long_mode(qr_status_label, LV_LABEL_LONG_WRAP);
        lv_obj_align(qr_status_label, LV_ALIGN_BOTTOM_MID, 0, -6);
    }

    lv_label_set_text(qr_status_label,
                      "Scanning...\nShow the WiFi QR code\nMENU: back");
    lv_obj_clear_flag(qr_status_label, LV_OBJ_FLAG_HIDDEN);

    /* Own the QR callback, then arm. The router only routes frames to
     * the QR branch while armed AND on a camera page — both hold here. */
    app_qr_set_result_cb(ui_extra_qr_result_cb, NULL);
    if (!app_qr_trigger_once()) {
        lv_label_set_text(qr_status_label,
                          "Scan start failed\n(see serial log)\nMENU: back");
    }
}

/**
 * @brief Render the BLE scan page content (current selection page)
 */
static void ui_extra_render_ble_page(void)
{
    int pages = (ble_dev_count + BLE_DEV_PER_PAGE - 1) / BLE_DEV_PER_PAGE;
    if (pages == 0) {
        pages = 1;
    }
    int page = ble_sel_index / BLE_DEV_PER_PAGE;
    if (page >= pages) {
        page = pages - 1;
        ble_sel_index = page * BLE_DEV_PER_PAGE;
    }
    int start = page * BLE_DEV_PER_PAGE;
    int end = start + BLE_DEV_PER_PAGE;
    if (end > ble_dev_count) {
        end = ble_dev_count;
    }

    char buf[512];
    int off = 0;
    off += snprintf(buf + off, sizeof(buf) - off, "BLE Scan (%d)\n", ble_dev_count);
    for (int i = start; i < end; i++) {
        off += snprintf(buf + off, sizeof(buf) - off, "%c%s\n",
                        (i == ble_sel_index) ? '>' : ' ', ble_dev_lines[i]);
    }
    if (ble_dev_count == 0) {
        off += snprintf(buf + off, sizeof(buf) - off, "No devices\n");
    }

    char status[64];
    app_ble_status_str(status, sizeof(status));
    off += snprintf(buf + off, sizeof(buf) - off, "\n%s\nPage %d/%d",
                    status, page + 1, pages);
    lv_label_set_text(ble_page_label, buf);
}

/**
 * @brief Background BLE scan worker (PSRAM stack, notification-triggered)
 */
static void ble_scan_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        /* First entry to this page brings up the SDIO link + NimBLE stack
         * (lazy BLE: not started at boot). Takes a few seconds. */
        int n = app_ble_scan(5000);
        if (n < 0) {
            bsp_display_lock(0);
            lv_label_set_text(ble_page_label, "BLE Scan\nBLE start failed");
            bsp_display_unlock();
            continue;
        }

        bsp_display_lock(0);
        ble_dev_count = 0;
        ble_sel_index = 0;
        for (int i = 0; i < n && i < APP_BLE_MAX_DEVICES; i++) {
            char name[32];
            uint8_t addr[6];
            int8_t rssi = 0;
            if (app_ble_get_dev(i, name, sizeof(name), addr, &rssi)) {
                snprintf(ble_dev_lines[i], sizeof(ble_dev_lines[0]),
                         "%2d.%-*.*s %4d", i + 1, BLE_NAME_MAX, BLE_NAME_MAX,
                         name, rssi);
            }
        }
        ble_dev_count = (n > APP_BLE_MAX_DEVICES) ? APP_BLE_MAX_DEVICES : n;
        ui_extra_render_ble_page();
        bsp_display_unlock();
    }
}

/**
 * @brief Redirect to BLE scan page
 */
static void ui_extra_redirect_to_ble_page(void)
{
    current_page = UI_PAGE_BLE;

    ui_extra_clear_page();

    if (ble_page_label == NULL) {
        ble_page_label = lv_label_create(ui_ScreenCamera);
        lv_obj_set_style_text_font(ble_page_label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(ble_page_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_color(ble_page_label, lv_color_hex(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(ble_page_label, LV_OPA_80, 0);
        lv_obj_set_style_pad_all(ble_page_label, 10, 0);
        lv_obj_set_style_radius(ble_page_label, 8, 0);
        lv_obj_set_width(ble_page_label, 230);
        lv_label_set_long_mode(ble_page_label, LV_LABEL_LONG_CLIP);
        lv_obj_align(ble_page_label, LV_ALIGN_CENTER, 0, 0);
    }

    ble_dev_count = 0;
    ble_sel_index = 0;
    lv_label_set_text(ble_page_label, "BLE Scan\nScanning...");
    lv_obj_clear_flag(ble_page_label, LV_OBJ_FLAG_HIDDEN);
    if (main_bg != NULL) {
        lv_obj_clear_flag(main_bg, LV_OBJ_FLAG_HIDDEN);   // info page: gray backdrop
    }

    /* Run the scan in a background task so the UI task never blocks */
    if (ble_scan_task_handle == NULL) {
        ble_scan_task_handle = ui_extra_create_psram_task(
            ble_scan_task, "ble_scan", &ble_scan_stack, &ble_scan_tcb,
            5, 4096);
    }
    if (ble_scan_task_handle != NULL) {
        xTaskNotifyGive(ble_scan_task_handle);
    } else {
        bsp_display_lock(0);
        lv_label_set_text(ble_page_label, "BLE Scan\nNo memory for task");
        bsp_display_unlock();
    }
}

/*-------------------------------------------------*/
/* Public API Functions                            */
/*-------------------------------------------------*/

/**
 * @brief Navigate to specified page
 * @param page Target page enum value
 */
void ui_extra_goto_page(ui_page_t page)
{
    /* Leaving the Set WIFI page: stop QR and drop the UI callback first,
     * so no late event (e.g. a connect finishing inside the qr task after
     * the user pressed MENU) touches the UI. */
    if (current_page == UI_PAGE_WIFI_QR && page != UI_PAGE_WIFI_QR) {
        app_qr_disarm();
        app_qr_set_result_cb(NULL, NULL);
    }

    // Save the current page
    current_page = page;

    // Redirect to the page
    switch(page) {
        case UI_PAGE_MAIN:
            ui_extra_redirect_to_main_page();
            break;
        case UI_PAGE_ALL_IN_ONE:
            ui_extra_redirect_to_all_in_one_page();
            break;
        case UI_PAGE_VIDEO_MODE:
            ui_extra_redirect_to_video_mode_page();
            break;
        case UI_PAGE_TEMP:
            ui_extra_redirect_to_temp_page();
            break;
        case UI_PAGE_WEIGHT:
            ui_extra_redirect_to_weight_page();
            break;
        case UI_PAGE_USB_DISK:
            ui_extra_redirect_to_usb_disk_page();
            break;
        case UI_PAGE_SETTINGS:
            ui_extra_redirect_to_settings_page();
            break;
        case UI_PAGE_VERSION:
            ui_extra_redirect_to_version_page();
            break;
        case UI_PAGE_WIFI:
            ui_extra_redirect_to_wifi_page();
            break;
        case UI_PAGE_WIFI_QR:
            ui_extra_redirect_to_wifi_qr_page();
            break;
        case UI_PAGE_BLE:
            ui_extra_redirect_to_ble_page();
            break;
        default:
            ui_extra_redirect_to_main_page();
            break;
    }
}

/**
 * @brief Get current page
 * @return Current page enum value
 */
ui_page_t ui_extra_get_current_page(void)
{
    return current_page;
}

bool ui_extra_page_shows_camera(void)
{
    return (current_page == UI_PAGE_VIDEO_MODE ||
            current_page == UI_PAGE_WIFI_QR);
}

/**
 * @brief Get chosen page from selected button
 * @return Chosen page enum value
 */
ui_page_t ui_extra_get_choosed_page(void)
{
    const char * user_data = lv_obj_get_user_data(selected_btn);

    for (int i = 0; page_map[i].name != NULL; i++) {
        if (strcmp(user_data, page_map[i].name) == 0) {
            return page_map[i].page;
        }
    }

    return UI_PAGE_MAIN;
}

bool ui_extra_is_ui_init(void)
{
    return is_ui_init;
}

/**
 * @brief Get current settings information
 * @return Pointer to settings information structure
 */
settings_info_t* ui_extra_get_settings(void)
{
    return &current_settings;
}

/**
 * @brief Set SD card mount status
 * @param mounted Whether SD card is mounted
 */
void ui_extra_set_sd_card_mounted(bool mounted)
{
    is_sd_card_mounted = mounted;
    
    if(current_page != UI_PAGE_VIDEO_MODE) {
        return;
    }

    if(is_sd_card_mounted) {
        lv_obj_add_flag(ui_ImageCanvasNOSDcard, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui_ImageCanvasSDcard, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(ui_ImageCanvasSDcard, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui_ImageCanvasNOSDcard, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief Get SD card mount status
 * @return Whether SD card is mounted
 */
bool ui_extra_get_sd_card_mounted(void)
{
    return is_sd_card_mounted;
}

/**
 * @brief Set USB disk mount status
 * @param mounted Whether USB disk is mounted
 */
void ui_extra_set_usb_disk_mounted(bool mounted)
{
    is_usb_disk_mounted = mounted;
    
    ui_extra_goto_page(UI_PAGE_USB_DISK);
}

/**
 * @brief Get USB disk mount status
 * @return Whether USB disk is mounted
 */
bool ui_extra_get_usb_disk_mounted(void)
{
    return is_usb_disk_mounted;
}

/**
 * @brief Get gyroscope enabled status
 * @return True if gyroscope is enabled, false otherwise
 */
bool ui_extra_get_gyroscope_enabled(void)
{
    return (strcmp(current_settings.gyroscope, "On") == 0);
}

/**
 * @brief Get popup window visible status
 * @return Whether popup window is visible
 */
bool ui_extra_get_popup_window_visible(void)
{
    if(!lv_obj_has_flag(ui_PanelCanvasPopupCamera, LV_OBJ_FLAG_HIDDEN) || 
       !lv_obj_has_flag(ui_PanelCanvasPopupCameraInterval, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupIntervalTimerWarning, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupIntervalTimerWarningEnd, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupAICamera, LV_OBJ_FLAG_HIDDEN)) {
        
        return true;
    }

    return false;
}

/**
 * @brief Show SD space warning popup
 */
void ui_extra_popup_camera_sd_space_warning(void)
{
    ui_extra_clear_page();
    lv_obj_clear_flag(ui_PanelCanvasPopupSDSpaceWarning, LV_OBJ_FLAG_HIDDEN);
}

/**
 * @brief Hide SD space warning popup
 */
void ui_extra_popup_camera_sd_space_warning_end(void)
{
    if(!lv_obj_has_flag(ui_PanelCanvasPopupSDSpaceWarning, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(ui_PanelCanvasPopupSDSpaceWarning, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief Handle USB disk page
 * @return Whether USB disk page is handled
 */
bool ui_extra_handle_usb_disk_page(void)
{
    if(ui_extra_get_current_page() == UI_PAGE_USB_DISK) {
        if(!lv_obj_has_flag(ui_ImageScreenUSB, LV_OBJ_FLAG_HIDDEN)) {
            ui_extra_goto_page(UI_PAGE_MAIN);
        } else if (!lv_obj_has_flag(ui_ImageScreenUSBSuccess, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_clear_flag(ui_ImageScreenUSBWarning, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(ui_ImageScreenUSB, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(ui_ImageScreenUSBSuccess, LV_OBJ_FLAG_HIDDEN);

            if (!lv_usb_disk_timer) {
                lv_usb_disk_timer = lv_timer_create(usb_disk_timer_callback, 5000, NULL);
            }
        }
        return true;  
    }
    return false;
}

/*-------------------------------------------------*/
/* Button Event Handlers                           */
/*-------------------------------------------------*/

/**
 * @brief Up button handler
 */
void ui_extra_btn_up(void)
{
    // Check if there are any popup windows that need to be cleared
    if(!lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {
        
        return;
    }

    switch(current_page) {
        case UI_PAGE_MAIN:
            lv_obj_scroll_by(scroll_cont, 0, 40, LV_ANIM_ON);
            lv_event_send(scroll_cont, LV_EVENT_SCROLL, NULL);
            break;

        case UI_PAGE_WIFI:
            if (wifi_page_index > 0) {
                wifi_page_index--;
                ui_extra_render_wifi_page();
            }
            break;

        case UI_PAGE_BLE:
            if (ble_dev_count > 0) {
                ble_sel_index = (ble_sel_index - 1 + ble_dev_count) % ble_dev_count;
                ui_extra_render_ble_page();
            }
            break;

        case UI_PAGE_SETTINGS:
            if (is_camera_settings_panel_active) {
                // camera settings panel is active
                if(current_camera_settings_item == 0) {
                    // if current is the first camera settings item, switch back to main settings panel when up button is pressed
                    switch_to_main_settings_panel();
                    // focus on flash setting item
                    update_settings_focus(3); // index of flash setting item
                } else if(current_camera_settings_item > 0) {
                    update_camera_settings_focus(current_camera_settings_item - 1);
                }
            } else {
                // main settings panel is active
                if(current_settings_item > 0) {
                    update_settings_focus(current_settings_item - 1);
                }
            }
            break;
            
        default:
            break;
    }
}

/**
 * @brief Down button handler
 */
void ui_extra_btn_down(void)
{
    // Check if there are any popup windows that need to be cleared
    if(!lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {
        
        return;
    }

    switch(current_page) {
        case UI_PAGE_MAIN:
            lv_obj_scroll_by(scroll_cont, 0, -40, LV_ANIM_ON);
            lv_event_send(scroll_cont, LV_EVENT_SCROLL, NULL);
            break;

        case UI_PAGE_WIFI:
            if ((wifi_page_index + 1) * WIFI_AP_PER_PAGE < wifi_ap_count) {
                wifi_page_index++;
                ui_extra_render_wifi_page();
            }
            break;

        case UI_PAGE_BLE:
            if (ble_dev_count > 0) {
                ble_sel_index = (ble_sel_index + 1) % ble_dev_count;
                ui_extra_render_ble_page();
            }
            break;

        case UI_PAGE_SETTINGS:
            if (is_camera_settings_panel_active) {
                // camera settings panel is active
                if(current_camera_settings_item < 4) {
                    update_camera_settings_focus(current_camera_settings_item + 1);
                }
            } else {
                // main settings panel is active
                if(current_settings_item == 3 && settings_items[current_settings_item] == ui_PanelPanelSettingsFlash) {
                    // if current selected item is flash setting item, switch to camera settings panel when down button is pressed
                    switch_to_camera_settings_panel();
                } else if(current_settings_item < 4) {
                    update_settings_focus(current_settings_item + 1);
                }
            }
            break;
            
        default:
            break;
    }
}

/**
 * @brief Right button handler
 */
void ui_extra_btn_right(void)
{
    switch(current_page) {
        case UI_PAGE_SETTINGS:
            if (is_camera_settings_panel_active && current_camera_settings_item < 4) {
                // camera settings panel is active and current selected item is slider item
                lv_obj_t *slider = NULL;
                uint32_t *value_ptr = NULL;
                
                // get current slider and value pointer
                switch(current_camera_settings_item) {
                    case 0: // contrast
                        slider = ui_SliderPanelPanelSettingsContrast;
                        value_ptr = &contrast_percent;
                        break;
                    case 1: // saturation
                        slider = ui_SliderPanelPanelSettingsSaturation;
                        value_ptr = &saturation_percent;
                        break;
                    case 2: // brightness
                        slider = ui_SliderPanelPanelSettingsBrightness;
                        value_ptr = &brightness_percent;
                        break;
                    case 3: // hue
                        slider = ui_SliderPanelPanelSettingsHue;
                        value_ptr = &hue_percent;
                        break;
                }
                
                if(slider && value_ptr) {
                    // reduce value (minimum is 0)
                    if(*value_ptr >= 5) {
                        *value_ptr -= 5;
                    } else {
                        *value_ptr = 0;
                    }
                    
                    // update slider display
                    lv_slider_set_value(slider, *value_ptr, LV_ANIM_ON);
                    
                    // apply settings
                    switch(current_camera_settings_item) {
                        case 0: app_isp_set_contrast(*value_ptr); break;
                        case 1: app_isp_set_saturation(*value_ptr); break;
                        case 2: app_isp_set_brightness(*value_ptr); break;
                        case 3: app_isp_set_hue(*value_ptr); break;
                    }
                    
                    // save settings
                    save_camera_settings();
                }
            }
            break;
        default:
            break;
    }
}

/**
 * @brief Left button handler
 */
void ui_extra_btn_left(void)
{
    switch(current_page) {
        case UI_PAGE_SETTINGS:
            if (is_camera_settings_panel_active && current_camera_settings_item < 4) {
                // camera settings panel is active and current selected item is slider item
                lv_obj_t *slider = NULL;
                uint32_t *value_ptr = NULL;
                
                // get current slider and value pointer
                switch(current_camera_settings_item) {
                    case 0: // contrast
                        slider = ui_SliderPanelPanelSettingsContrast;
                        value_ptr = &contrast_percent;
                        break;
                    case 1: // saturation
                        slider = ui_SliderPanelPanelSettingsSaturation;
                        value_ptr = &saturation_percent;
                        break;
                    case 2: // brightness
                        slider = ui_SliderPanelPanelSettingsBrightness;
                        value_ptr = &brightness_percent;
                        break;
                    case 3: // hue
                        slider = ui_SliderPanelPanelSettingsHue;
                        value_ptr = &hue_percent;
                        break;
                }
                
                if(slider && value_ptr) {
                    // increase value (maximum is 100)
                    if(*value_ptr <= 95) {
                        *value_ptr += 5;
                    } else {
                        *value_ptr = 100;
                    }
                    
                    // update slider display
                    lv_slider_set_value(slider, *value_ptr, LV_ANIM_ON);
                    
                    // apply settings
                    switch(current_camera_settings_item) {
                        case 0: app_isp_set_contrast(*value_ptr); break;
                        case 1: app_isp_set_saturation(*value_ptr); break;
                        case 2: app_isp_set_brightness(*value_ptr); break;
                        case 3: app_isp_set_hue(*value_ptr); break;
                    }
                    
                    // save settings
                    save_camera_settings();
                }
            }
            break;
        default:
            break;
    }
}

/**
 * @brief Menu button handler
 */
void ui_extra_btn_menu(void)
{
    if(!lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }

    // Check if there are any popup windows that need to be cleared
    if(!lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN) ||
       !lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {
        
        ui_extra_clear_popup_window();
        return;
    }

    // Ignore selection during scroll
    if (is_scrolling && current_page == UI_PAGE_MAIN) {
        ESP_LOGI(TAG, "Ignoring selection during scroll");
        return;
    }

    // Perform different actions based on current page
    switch(current_page) {
        case UI_PAGE_MAIN:
            ui_extra_goto_page(ui_extra_get_choosed_page());
            break;
            
        case UI_PAGE_SETTINGS:
            if(is_camera_settings_panel_active && current_camera_settings_item == 4 && camera_settings_items[current_camera_settings_item] == ui_PanelSettingsMenu) {
                // If current setting item is menu item, return to main page
                ui_extra_goto_page(UI_PAGE_MAIN);

                // Apply gyroscope setting
                app_storage_save_gyroscope_setting(strcmp(current_settings.gyroscope, "On") == 0);

                if(strcmp(current_settings.flash, "On") == 0) {
                    app_video_stream_set_flash_light(true);
                } else {
                    app_video_stream_set_flash_light(false);
                }

                lv_obj_add_flag(ui_PanelCameraSettings, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(ui_PanelSettings, LV_OBJ_FLAG_HIDDEN);

                app_video_stream_set_photo_resolution_by_string(current_settings.resolution);
            } else {
                // Otherwise, cycle through options
                setting_options_t* opt = &settings_options[current_settings_item];
                opt->current_option = (opt->current_option + 1) % opt->option_count;
                update_setting_display(current_settings_item);
            }
            break;
            
        case UI_PAGE_VIDEO_MODE:
            if(lv_obj_has_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN)) {
                ui_extra_goto_page(UI_PAGE_MAIN); 
            } else {
                app_video_stream_stop_take_video();

                lv_obj_add_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(ui_LabelRedDotTime, LV_OBJ_FLAG_HIDDEN);

                // Stop the video recording and pause the timer
                is_video_recording = false;
                if (lv_video_timer) {
                    lv_timer_pause(lv_video_timer);
                }
            }
            break;    
        
        default:
            // For other pages, return to main page
            ui_extra_goto_page(UI_PAGE_MAIN);
            ui_extra_popup_camera_sd_space_warning_end();
            break;
    }
}

/**
 * @brief Encoder button handler
 */
void ui_extra_btn_encoder(void)
{
    if(!lv_obj_has_flag(ui_PanelCanvasPopupVideoMode, LV_OBJ_FLAG_HIDDEN)) {

        ui_extra_clear_popup_window();
        return;
    }

    if(!lv_obj_has_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN)) {
        switch(current_page) {
            case UI_PAGE_VIDEO_MODE:
                ui_extra_goto_page(UI_PAGE_VIDEO_MODE);
                break;
            default:
                break;
        }

        ui_extra_clear_popup_window();
        return;
    }

    if(!is_sd_card_mounted) {
        /* WiFi / BLE pages must stay usable without an SD card */
        if (current_page == UI_PAGE_WIFI) {
            ui_extra_redirect_to_wifi_page();   // encoder press = re-scan
            return;
        }
        if (current_page == UI_PAGE_WIFI_QR) {
            ui_extra_redirect_to_wifi_qr_page();   // encoder press = re-scan
            return;
        }
        if (current_page == UI_PAGE_BLE) {
            if (ble_dev_count > 0) {
                app_ble_connect(ble_sel_index);   // press = connect selected
                ui_extra_render_ble_page();
            } else {
                ui_extra_redirect_to_ble_page();  // empty list: press = re-scan
            }
            return;
        }
        switch(current_page) {
            case UI_PAGE_VIDEO_MODE:
                ui_extra_clear_page();
                lv_obj_clear_flag(ui_PanelCanvasPopupSDWarning, LV_OBJ_FLAG_HIDDEN);
                break;
            case UI_PAGE_MAIN:
                ui_extra_btn_menu();
                break;
            default:
                break;
        }
        return;
    }

    // Ignore selection during scroll
    if (is_scrolling && current_page == UI_PAGE_MAIN) {
        ESP_LOGI(TAG, "Ignoring selection during scroll");
        return;
    }

    switch(current_page) {
        case UI_PAGE_MAIN:
            ui_extra_btn_menu();
            break;
        case UI_PAGE_WIFI:
            ui_extra_redirect_to_wifi_page();   // encoder press = re-scan
            break;
        case UI_PAGE_WIFI_QR:
            ui_extra_redirect_to_wifi_qr_page();   // encoder press = re-scan
            break;
        case UI_PAGE_BLE:
            if (ble_dev_count > 0) {
                app_ble_connect(ble_sel_index);   // press = connect selected
                ui_extra_render_ble_page();       // refresh status line
            } else {
                ui_extra_redirect_to_ble_page();  // empty list: press = re-scan
            }
            break;
        case UI_PAGE_VIDEO_MODE:
            if(lv_obj_has_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN)) {

                // Check if we can store a new image
                if (!app_video_stream_can_store_new_mp4(100)) {
                    // Show warning to user that storage is full or low
                    ui_extra_popup_camera_sd_space_warning();
                    ESP_LOGE(TAG, "Cannot store more mp4 videos");
                    return;
                } else {
                    ui_extra_popup_camera_sd_space_warning_end();
                }

                esp_err_t rec_ret = app_video_stream_take_video();
                if (rec_ret != ESP_OK) {
                    /* e.g. H264 encoder init out of memory: stay in live
                     * view, no red dot / timer. The user can retry. */
                    ESP_LOGE(TAG, "Recording start failed: %s", esp_err_to_name(rec_ret));
                    return;
                }

                lv_obj_clear_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(ui_LabelRedDotTime, LV_OBJ_FLAG_HIDDEN);
                
                // Reset the video recording seconds and start the timer
                video_recording_seconds = 0;
                lv_label_set_text(ui_LabelRedDotTime, "00:00");
                is_video_recording = true;
                
                if (!lv_video_timer) {
                    lv_video_timer = lv_timer_create(video_timer_callback, 1000, NULL);
                } else {
                    lv_timer_resume(lv_video_timer);
                }
            } else {
                app_video_stream_stop_take_video();

                lv_obj_add_flag(ui_ImageRedDot, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(ui_LabelRedDotTime, LV_OBJ_FLAG_HIDDEN);
                
                // Stop the video recording and pause the timer
                is_video_recording = false;
                if (lv_video_timer) {
                    lv_timer_pause(lv_video_timer);
                }
            }
            break;

        default:
            break;
    }
}

/**
 * @brief Initialize the UI extra module
 */
void ui_extra_init(void)
{
    ui_init();

    init_settings_options();

    lv_scroll_create();

    // reset flag
    is_camera_settings_panel_active = false;

    // load settings
    settings_info_t settings;
    uint32_t loaded_contrast;
    uint32_t loaded_saturation;
    uint32_t loaded_brightness;
    uint32_t loaded_hue;
    
    // Set default values
    settings.gyroscope = gyroscope_options[0];     // Set to "Off"
    settings.od = od_options[1];           // Set to "On"
    settings.resolution = resolution_options[1];  // Set to "1080P"
    settings.flash = flash_options[1];     // Set to "On"

    loaded_contrast = DEFAULT_CONTRAST_PERCENT;
    loaded_saturation = DEFAULT_SATURATION_PERCENT;
    loaded_brightness = DEFAULT_BRIGHTNESS_PERCENT;
    loaded_hue = DEFAULT_HUE_PERCENT;
    
    // Load settings from NVS
    esp_err_t err = app_storage_load_settings(&settings);
    if (err == ESP_OK) {
        // Apply loaded settings
        // Update gyroscope settings
        for (int i = 0; i < settings_options[0].option_count; i++) {
            if (strcmp(settings.gyroscope, settings_options[0].options[i]) == 0) {
                settings_options[0].current_option = i;
                break;
            }
        }
        
        // Update od settings
        for (int i = 0; i < settings_options[1].option_count; i++) {
            if (strcmp(settings.od, settings_options[1].options[i]) == 0) {
                settings_options[1].current_option = i;
                break;
            }
        }
        
        // Update resolution settings
        for (int i = 0; i < settings_options[2].option_count; i++) {
            if (strcmp(settings.resolution, settings_options[2].options[i]) == 0) {
                settings_options[2].current_option = i;
                break;
            }
        }
        
        // Update flash settings
        for (int i = 0; i < settings_options[3].option_count; i++) {
            if (strcmp(settings.flash, settings_options[3].options[i]) == 0) {
                settings_options[3].current_option = i;
                break;
            }
        }
        
        // Update current settings
        current_settings.gyroscope = settings.gyroscope;
        current_settings.od = settings.od;
        current_settings.resolution = settings.resolution;
        current_settings.flash = settings.flash;

        if(strcmp(current_settings.flash, "On") == 0) {
            app_video_stream_set_flash_light(true);
        } else {
            app_video_stream_set_flash_light(false);
        }

        app_video_stream_set_photo_resolution_by_string(current_settings.resolution);

        is_video_recording = false;
        video_recording_seconds = 0;

        // Update display
        init_settings_display();
    } else {
        // First time boot or NVS error, use default values
        ESP_LOGW(TAG, "Failed to load settings from NVS (%s), using default values", esp_err_to_name(err));
        
        // Update current settings with default values
        current_settings.gyroscope = gyroscope_options[0];     // Set to "Off"
        current_settings.od = od_options[1];           // Set to "On"
        current_settings.resolution = resolution_options[1];  // Set to "1080P"
        current_settings.flash = flash_options[1];     // Set to "On"

        if(strcmp(current_settings.flash, "On") == 0) {
            app_video_stream_set_flash_light(true);
        } else {
            app_video_stream_set_flash_light(false);
        }

        app_video_stream_set_photo_resolution_by_string(current_settings.resolution);

        
        is_video_recording = false;
        video_recording_seconds = 0;


        // Update display
        init_settings_display();
        
        // Save default settings to NVS for next boot
        save_current_settings();
    }

    // Load camera settings
    err = app_storage_load_camera_settings(&loaded_contrast, &loaded_saturation, 
                                          &loaded_brightness, &loaded_hue);
    if (err == ESP_OK) {
        // Update camera settings
        contrast_percent = loaded_contrast;
        saturation_percent = loaded_saturation;
        brightness_percent = loaded_brightness;
        hue_percent = loaded_hue;
    }
    init_camera_settings_display();

    /* Main page uptime clock chip (top center, hidden until the main page).
     * One fixed-width cell per character so digit changes never shift the
     * layout (montserrat is proportional: "1" is narrower than "7"). */
    clock_cont = ui_extra_create_fixed_text(ui_ScreenCamera, &lv_font_montserrat_20,
                                            "0123456789:", 6, clock_cells, CLOCK_CELLS);
    lv_obj_align(clock_cont, LV_ALIGN_TOP_MID, 0, 4);
    ui_extra_set_fixed_text(clock_cells, CLOCK_CELLS, "00:00:00");
    lv_obj_add_flag(clock_cont, LV_OBJ_FLAG_HIDDEN);

    /* Main page battery voltage chip (top right): 4 fixed cells, "4.0V" */
    batt_cont = ui_extra_create_fixed_text(ui_ScreenCamera, &lv_font_montserrat_14,
                                           "0123456789.V-", 4,
                                           batt_cells, BATT_VOLT_CELLS);
    lv_obj_align(batt_cont, LV_ALIGN_TOP_RIGHT, -4, 4);
    ui_extra_set_fixed_text(batt_cells, BATT_VOLT_CELLS, "---V");
    lv_obj_add_flag(batt_cont, LV_OBJ_FLAG_HIDDEN);

    /* 1 Hz UI timer: uptime clock + video info label */
    lv_timer_create(ui_extra_clock_timer_cb, 1000, NULL);

    /* 4 Hz UI timer: TEMP page temperature readout */
    lv_timer_create(ui_extra_temp_timer_cb, 250, NULL);

    // Redirect to the main page
    ui_extra_goto_page(UI_PAGE_MAIN);

    is_ui_init = true;
}