/*
 * app_ui.c - LVGL UI for the electronic badge demo.
 *
 * Pages:
 *   BADGE   : full-screen static image; wheel cycles through 5 images
 *   CONTROL : connected-device control + reserved commands 1/2/3
 *   SCAN    : BLE scan results / pairing (auto scan, wheel select, wheel press pair)
 *   DELETE  : saved paired devices (wheel select, wheel press delete)
 *
 * A fixed bottom status strip on CONTROL/SCAN/DELETE provides all feedback
 * (no popups).  The BADGE page is pure full-screen.
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "lvgl.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "app_batt.h"
#include "app_ble_ctrl.h"
#include "app_ui.h"

#include "badge_imgs.h"

LV_FONT_DECLARE(lv_font_zh_16);
LV_FONT_DECLARE(lv_font_zh_20);
LV_FONT_DECLARE(lv_font_zh_24);
LV_FONT_DECLARE(lv_font_ble_icon);

static const char *TAG = "app_ui";

#define UI_W 240
#define UI_H 240
#define BOTTOM_BAR_Y 196
#define BOTTOM_BAR_H 44

#define LIST_ROW_Y0 40
#define LIST_ROW_H  24
#define SCAN_ROWS   6
#define DEL_ROWS    5

#define COL_BG      0x0E1116
#define COL_PANEL   0x1B232C
#define COL_BORDER  0x2C3A47
#define COL_TEXT    0xF5F7FA
#define COL_MUTED   0x9FB0C0
#define COL_HINT    0xCFD8E3
#define COL_GREEN   0x3DDC84
#define COL_RED     0xFF5A5A
#define COL_AMBER   0xFFC857
#define COL_BLUE    0x2D6CDF

typedef enum {
    PAGE_BADGE = 0,
    PAGE_CONTROL,
    PAGE_SCAN,
    PAGE_DELETE,
    PAGE_COUNT,
} page_t;

typedef struct {
    lv_obj_t   *label;
    lv_obj_t   *dots;          /* optional fixed-width suffix for connecting dots */
    char        text[160];
    char        dots_text[4];
    lv_color_t  color;
    bool        has_color;
    bool        connecting;
    int         dot_count;
} text_cache_t;

typedef struct {
    lv_obj_t *label;
    char      text[128];
    bool      selected;
    bool      hidden;
    bool      initialized;
} list_row_t;

static page_t     s_page = PAGE_BADGE;
static lv_obj_t  *s_pages[PAGE_COUNT];
static lv_timer_t *s_poll_timer = NULL;
static lv_timer_t *s_input_timer = NULL;
static QueueHandle_t s_key_q = NULL;

#define UI_KEY_QUEUE_LEN 16

/* badge page */
static lv_obj_t *s_badge_img = NULL;
static int       s_badge_idx = 0;
static lv_obj_t *s_badge_bar = NULL;
static lv_obj_t *s_badge_ble_icon = NULL;
static lv_obj_t *s_badge_ble_slash = NULL;
static bool      s_badge_ble_color_inited = false;
static bool      s_badge_ble_connected = false;
static lv_obj_t *s_badge_uptime_cells[5] = {0};
static char      s_badge_uptime_chars[5] = {0};
static lv_obj_t *s_badge_batt_cells[4] = {0};
static char      s_badge_batt_chars[4] = {0};
static bool      s_badge_batt_color_inited = false;
static bool      s_badge_batt_red = false;

/* control page */
static text_cache_t s_ctrl_dev;
static text_cache_t s_ctrl_idx;
static text_cache_t s_ctrl_status;
static bool       s_ctrl_prev_conn = false;
static uint32_t   s_ctrl_fb_seq_last = 0;
static int        s_ctrl_send_hint_cmd = 0;
static bool       s_ctrl_msg_valid = false;
static int64_t    s_ctrl_msg_until_ms = 0;
static char       s_ctrl_msg[160];
static lv_color_t s_ctrl_msg_color;

/* scan page */
static list_row_t s_scan_rows[SCAN_ROWS];
static text_cache_t s_scan_status;
static int        s_scan_sel = 0;
static int        s_scan_off = 0;
static bool       s_scan_pair_req = false;
static bool       s_scan_seen_connecting = false;
static int64_t    s_scan_back_deadline_ms = 0;
static ble_ctrl_dev_t s_scan_pair_target;
static bool       s_scan_toast_valid = false;
static int64_t    s_scan_toast_until_ms = 0;
static char       s_scan_toast[160];
static lv_color_t s_scan_toast_color;

/* delete page */
static list_row_t s_del_rows[DEL_ROWS];
static text_cache_t s_del_status;
static int        s_del_sel = 0;
static int        s_del_off = 0;
static bool       s_del_msg_valid = false;
static int64_t    s_del_msg_until_ms = 0;
static char       s_del_msg[160];
static lv_color_t s_del_msg_color;

/* ---------- small helpers ---------- */

static inline lv_color_t col(uint32_t hex)
{
    return lv_color_hex(hex);
}

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static int text_width_px_font(const char *txt, const lv_font_t *font)
{
    lv_point_t sz;
    lv_txt_get_size(&sz, txt, font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    return sz.x;
}

static int text_width_px(const char *txt)
{
    return text_width_px_font(txt, &lv_font_zh_16);
}

static size_t utf8_char_len(const char *s)
{
    unsigned char c = (unsigned char)s[0];
    if (c < 0x80) {
        return 1;
    }
    if ((c & 0xE0) == 0xC0) {
        return 2;
    }
    if ((c & 0xF0) == 0xE0) {
        return 3;
    }
    if ((c & 0xF8) == 0xF0) {
        return 4;
    }
    return 1;
}

/* Fit a UTF-8 string into max_px using the given font, appending "..."
 * when truncated.  Never splits a multi-byte character. */
static void ui_ellipsize_font(const char *in, char *out, size_t out_sz,
                              int max_px, const lv_font_t *font)
{
    if (out_sz == 0) {
        return;
    }
    out[0] = '\0';
    if (in == NULL || max_px <= 0) {
        return;
    }
    if (text_width_px_font(in, font) <= max_px) {
        snprintf(out, out_sz, "%s", in);
        return;
    }

    const char *dots = "...";
    int budget = max_px - text_width_px_font(dots, font);
    if (budget < 0) {
        budget = 0;
    }

    char tmp[256];
    size_t in_len = strlen(in);
    size_t pos = 0;
    size_t best = 0;
    while (pos < in_len && pos + 1 < sizeof(tmp)) {
        size_t clen = utf8_char_len(in + pos);
        if (pos + clen > in_len) {
            break;
        }
        size_t next = pos + clen;
        if (next + 1 > sizeof(tmp)) {
            break;
        }
        memcpy(tmp, in, next);
        tmp[next] = '\0';
        if (text_width_px_font(tmp, font) > budget) {
            break;
        }
        pos = next;
        best = next;
    }

    if (best > out_sz - 1) {
        best = out_sz - 1;
        while (best > 0 && (((unsigned char)in[best]) & 0xC0) == 0x80) {
            best--;
        }
    }
    memcpy(out, in, best);
    out[best] = '\0';
    if (strlen(out) + strlen(dots) + 1 <= out_sz) {
        strncat(out, dots, out_sz - strlen(out) - 1);
    }
}

static void ui_ellipsize(const char *in, char *out, size_t out_sz, int max_px)
{
    ui_ellipsize_font(in, out, out_sz, max_px, &lv_font_zh_16);
}

static void text_cache_bind(text_cache_t *t, lv_obj_t *label)
{
    memset(t, 0, sizeof(*t));
    t->label = label;
    t->has_color = false;
}

static void text_cache_bind_status(text_cache_t *t, lv_obj_t *label,
                                   lv_obj_t *dots)
{
    memset(t, 0, sizeof(*t));
    t->label = label;
    t->dots = dots;
    t->has_color = false;
}

static void text_cache_set(text_cache_t *t, const char *text, lv_color_t color)
{
    if (t->connecting && t->dots != NULL) {
        lv_obj_add_flag(t->dots, LV_OBJ_FLAG_HIDDEN);
        t->connecting = false;
        t->dot_count = 0;
        t->dots_text[0] = '\0';
    }
    if (strcmp(t->text, text) != 0) {
        snprintf(t->text, sizeof(t->text), "%s", text);
        lv_label_set_text(t->label, t->text);
    }
    if (!t->has_color || t->color.full != color.full) {
        lv_obj_set_style_text_color(t->label, color, 0);
        if (t->dots != NULL) {
            lv_obj_set_style_text_color(t->dots, color, 0);
        }
        t->color = color;
        t->has_color = true;
    }
}

/* Show "连接中" followed by 1..3 dots in a fixed-width suffix area so the
 * text does not shift horizontally while the dots animate. */
static void text_cache_set_connecting(text_cache_t *t, int dot_count,
                                      lv_color_t color)
{
    if (t->dots == NULL) {
        return;
    }
    if (dot_count < 1) {
        dot_count = 1;
    } else if (dot_count > 3) {
        dot_count = 3;
    }

    if (strcmp(t->text, "连接中") != 0) {
        snprintf(t->text, sizeof(t->text), "%s", "连接中");
        lv_label_set_text(t->label, t->text);
    }
    if (!t->connecting) {
        t->connecting = true;
        lv_obj_clear_flag(t->dots, LV_OBJ_FLAG_HIDDEN);
    }
    if (t->dot_count != dot_count) {
        t->dot_count = dot_count;
        t->dots_text[0] = '.';
        t->dots_text[1] = (dot_count >= 2) ? '.' : '\0';
        t->dots_text[2] = (dot_count >= 3) ? '.' : '\0';
        t->dots_text[3] = '\0';
        lv_label_set_text(t->dots, t->dots_text);
    }
    if (!t->has_color || t->color.full != color.full) {
        lv_obj_set_style_text_color(t->label, color, 0);
        lv_obj_set_style_text_color(t->dots, color, 0);
        t->color = color;
        t->has_color = true;
    }
}

static lv_obj_t *create_page(lv_obj_t *parent)
{
    lv_obj_t *page = lv_obj_create(parent);
    lv_obj_set_pos(page, 0, 0);
    lv_obj_set_size(page, UI_W, UI_H);
    lv_obj_set_style_bg_color(page, col(COL_BG), 0);
    lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_radius(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    lv_obj_set_style_shadow_width(page, 0, 0);
    lv_obj_clear_flag(page, LV_OBJ_FLAG_SCROLLABLE);
    return page;
}

static lv_obj_t *create_title(lv_obj_t *parent, const char *text)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, &lv_font_zh_24, 0);
    lv_obj_set_style_text_color(label, col(COL_TEXT), 0);
    lv_obj_set_width(label, UI_W);
    lv_obj_set_pos(label, 0, 4);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(label, text);
    return label;
}

static text_cache_t create_bottom_bar(lv_obj_t *parent)
{
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_set_pos(bar, 0, BOTTOM_BAR_Y);
    lv_obj_set_size(bar, UI_W, BOTTOM_BAR_H);
    lv_obj_set_style_bg_color(bar, col(COL_PANEL), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_border_color(bar, col(COL_BORDER), 0);
    lv_obj_set_style_radius(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);

    /* Fixed-width row centered in the bar: normal status text uses the main
     * label alone; the connecting animation adds a fixed-width dot suffix so
     * "连接中" never moves as the dot count changes. */
    lv_obj_t *row = lv_obj_create(bar);
    lv_obj_set_size(row, UI_W - 12, 20);
    lv_obj_align(row, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_radius(row, 0, 0);
    lv_obj_set_style_shadow_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_style_pad_column(row, 0, 0);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER,
                          LV_FLEX_ALIGN_CENTER);

    lv_obj_t *label = lv_label_create(row);
    lv_obj_set_size(label, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_text_font(label, &lv_font_zh_16, 0);
    lv_obj_set_style_text_color(label, col(COL_TEXT), 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_pad_all(label, 0, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
    lv_label_set_text(label, "");

    lv_obj_t *dots = lv_label_create(row);
    lv_obj_set_height(dots, LV_SIZE_CONTENT);
    lv_obj_set_width(dots, text_width_px("..."));
    lv_obj_set_style_text_font(dots, &lv_font_zh_16, 0);
    lv_obj_set_style_text_color(dots, col(COL_TEXT), 0);
    lv_obj_set_style_text_align(dots, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_pad_all(dots, 0, 0);
    lv_label_set_long_mode(dots, LV_LABEL_LONG_CLIP);
    lv_label_set_text(dots, "");
    lv_obj_add_flag(dots, LV_OBJ_FLAG_HIDDEN);

    text_cache_t cache;
    text_cache_bind_status(&cache, label, dots);
    return cache;
}

static void create_list_rows(lv_obj_t *parent, list_row_t *rows, int count)
{
    for (int i = 0; i < count; i++) {
        lv_obj_t *label = lv_label_create(parent);
        lv_obj_set_pos(label, 8, LIST_ROW_Y0 + i * LIST_ROW_H);
        lv_obj_set_size(label, UI_W - 16, LIST_ROW_H);
        lv_obj_set_style_text_font(label, &lv_font_zh_16, 0);
        lv_obj_set_style_text_color(label, col(COL_TEXT), 0);
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_LEFT, 0);
        lv_obj_set_style_pad_left(label, 8, 0);
        lv_obj_set_style_pad_right(label, 8, 0);
        lv_obj_set_style_pad_top(label, 2, 0);
        lv_obj_set_style_pad_bottom(label, 0, 0);
        lv_obj_set_style_radius(label, 4, 0);
        lv_obj_set_style_bg_opa(label, LV_OPA_TRANSP, 0);
        lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
        lv_label_set_text(label, "");

        memset(&rows[i], 0, sizeof(rows[i]));
        rows[i].label = label;
        rows[i].hidden = true;
        rows[i].selected = false;
        rows[i].initialized = false;
        lv_obj_add_flag(label, LV_OBJ_FLAG_HIDDEN);
    }
}

static void list_row_set(list_row_t *row, const char *text, bool selected, bool hidden)
{
    if (row->hidden != hidden) {
        if (hidden) {
            lv_obj_add_flag(row->label, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_clear_flag(row->label, LV_OBJ_FLAG_HIDDEN);
        }
        row->hidden = hidden;
    }
    if (hidden) {
        return;
    }

    if (strcmp(row->text, text) != 0) {
        snprintf(row->text, sizeof(row->text), "%s", text);
        lv_label_set_text(row->label, row->text);
    }

    if (!row->initialized || row->selected != selected) {
        row->selected = selected;
        row->initialized = true;
        if (selected) {
            lv_obj_set_style_bg_opa(row->label, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(row->label, col(COL_BLUE), 0);
            lv_obj_set_style_text_color(row->label, col(COL_TEXT), 0);
        } else {
            lv_obj_set_style_bg_opa(row->label, LV_OPA_TRANSP, 0);
            lv_obj_set_style_text_color(row->label, col(COL_TEXT), 0);
        }
    }
}

/* ---------- page switching ---------- */

static void control_refresh(bool force);
static void scan_refresh(void);
static void scan_rescan(void);
static void delete_refresh(void);
static void ui_input_timer_cb(lv_timer_t *t);

static void ui_show_page(page_t page)
{
    if (page == s_page) {
        return;
    }

    if (s_page == PAGE_SCAN && page != PAGE_SCAN) {
        app_ble_ctrl_scan_stop();
    }

    s_page = page;
    ESP_LOGI(TAG, "page -> %d", (int)page);
    for (int i = 0; i < PAGE_COUNT; i++) {
        if (i == (int)page) {
            lv_obj_clear_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (page == PAGE_CONTROL) {
        s_ctrl_msg_valid = false;
        s_ctrl_msg_until_ms = 0;
        s_ctrl_send_hint_cmd = 0;
        uint32_t fb_seq = 0;
        int fb_cmd = 0;
        int fb_result = 0;
        ble_cmd_feedback_source_t fb_src = BLE_CMD_FB_SOURCE_NONE;
        if (app_ble_ctrl_get_cmd_feedback(&fb_seq, &fb_cmd, &fb_result,
                                          &fb_src)) {
            s_ctrl_fb_seq_last = fb_seq;
        }
        s_ctrl_prev_conn = app_ble_ctrl_is_connected();
        control_refresh(true);
    } else if (page == PAGE_SCAN) {
        s_scan_sel = 0;
        s_scan_off = 0;
        s_scan_pair_req = false;
        s_scan_seen_connecting = false;
        s_scan_back_deadline_ms = 0;
        s_scan_toast_valid = false;
        s_scan_toast_until_ms = 0;
        app_ble_ctrl_scan_start();
        scan_refresh();
    } else if (page == PAGE_DELETE) {
        s_del_sel = 0;
        s_del_off = 0;
        s_del_msg_valid = false;
        s_del_msg_until_ms = 0;
        delete_refresh();
    }

    lv_obj_invalidate(s_pages[page]);
}

/* ---------- BADGE page ---------- */

static void badge_switch_image(int dir)
{
    int count = badge_images_count;
    if (count <= 0) {
        return;
    }
    s_badge_idx = (s_badge_idx + dir) % count;
    if (s_badge_idx < 0) {
        s_badge_idx += count;
    }
    lv_img_set_src(s_badge_img, badge_images[s_badge_idx]);
    ESP_LOGD(TAG, "badge image -> %d", s_badge_idx);
}

/* ---------- badge bottom status bar ---------- */

static lv_obj_t *create_fixed_cell(lv_obj_t *parent, int x, int y, int w, int h,
                                   const lv_font_t *font, lv_color_t color)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_pos(label, x, y);
    lv_obj_set_size(label, w, h);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, color, 0);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_pad_all(label, 0, 0);
    lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
    lv_label_set_text(label, "");
    return label;
}

static void badge_update_ble(void)
{
    bool connected = app_ble_ctrl_is_connected();
    if (s_badge_ble_color_inited && connected == s_badge_ble_connected) {
        return;
    }
    s_badge_ble_color_inited = true;
    s_badge_ble_connected = connected;

    lv_obj_set_style_text_color(s_badge_ble_icon,
                                connected ? col(COL_TEXT) : col(COL_MUTED), 0);
    if (connected) {
        lv_obj_add_flag(s_badge_ble_slash, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_clear_flag(s_badge_ble_slash, LV_OBJ_FLAG_HIDDEN);
    }
}

static void badge_update_uptime(void)
{
    uint64_t up_s = (uint64_t)(esp_timer_get_time() / 1000000LL);
    uint64_t min = up_s / 60;
    uint64_t sec = up_s % 60;
    if (min > 99) {
        min = 99;
        sec = 59;
    }
    char c[5] = {
        (char)('0' + (int)(min / 10)),
        (char)('0' + (int)(min % 10)),
        ':',
        (char)('0' + (int)(sec / 10)),
        (char)('0' + (int)(sec % 10)),
    };
    for (int i = 0; i < 5; i++) {
        if (c[i] != s_badge_uptime_chars[i]) {
            s_badge_uptime_chars[i] = c[i];
            char b[2] = { c[i], '\0' };
            lv_label_set_text(s_badge_uptime_cells[i], b);
        }
    }
}

static void badge_update_batt(void)
{
    char c[4] = { '-', '.', '-', 'V' };
    bool red = false;

    app_batt_reading_t r;
    if (app_batt_get_reading(&r) && r.valid) {
        int tenths = (r.vbat_mv + 50) / 100;
        c[0] = (char)('0' + (tenths / 10));
        c[1] = '.';
        c[2] = (char)('0' + (tenths % 10));
        c[3] = 'V';
        red = (r.vbat_mv < APP_BATT_LOW_MV);
    }

    for (int i = 0; i < 4; i++) {
        if (c[i] != s_badge_batt_chars[i]) {
            s_badge_batt_chars[i] = c[i];
            char b[2] = { c[i], '\0' };
            lv_label_set_text(s_badge_batt_cells[i], b);
        }
    }

    if (!s_badge_batt_color_inited || red != s_badge_batt_red) {
        s_badge_batt_color_inited = true;
        s_badge_batt_red = red;
        lv_color_t color = red ? col(COL_RED) : col(COL_TEXT);
        for (int i = 0; i < 4; i++) {
            lv_obj_set_style_text_color(s_badge_batt_cells[i], color, 0);
        }
    }
}

static void badge_status_refresh(void)
{
    badge_update_ble();
    badge_update_uptime();
    badge_update_batt();
}

/* ---------- CONTROL page ---------- */

static void ctrl_set_status_msg(const char *text, lv_color_t color, uint32_t duration_ms)
{
    snprintf(s_ctrl_msg, sizeof(s_ctrl_msg), "%s", text);
    s_ctrl_msg_color = color;
    s_ctrl_msg_valid = true;
    s_ctrl_msg_until_ms = duration_ms ? (now_ms() + (int64_t)duration_ms) : 0;
    text_cache_set(&s_ctrl_status, s_ctrl_msg, s_ctrl_msg_color);
}

static void ctrl_poll_feedback(void)
{
    uint32_t seq = 0;
    int cmd_id = 0;
    int result = 0;
    ble_cmd_feedback_source_t source = BLE_CMD_FB_SOURCE_NONE;
    if (!app_ble_ctrl_get_cmd_feedback(&seq, &cmd_id, &result, &source)) {
        return;
    }
    if (seq == s_ctrl_fb_seq_last) {
        return;
    }
    s_ctrl_fb_seq_last = seq;
    s_ctrl_send_hint_cmd = 0;

    const char *text;
    if (source == BLE_CMD_FB_SOURCE_LOCAL_SEND) {
        text = "发送失败";
    } else {
        text = (result == 1) ? "成功" : "失败";
    }

    char msg[48];
    snprintf(msg, sizeof(msg), "指令%d %s", cmd_id, text);
    ctrl_set_status_msg(msg, (result == 1) ? col(COL_GREEN) : col(COL_RED),
                        3000);
}

static void ctrl_send_cmd(int cmd_id)
{
    if (!app_ble_ctrl_is_connected()) {
        s_ctrl_send_hint_cmd = 0;
        if (app_ble_ctrl_is_failed()) {
            ctrl_set_status_msg("蓝牙不可用", col(COL_RED), 2000);
        } else if (app_ble_ctrl_is_connecting()) {
            /* Keep the animated "连接中..." status visible. */
            s_ctrl_msg_valid = false;
            control_refresh(false);
        } else {
            ctrl_set_status_msg("未连接设备", col(COL_RED), 2000);
        }
        return;
    }
    if (app_ble_ctrl_is_gatt_failed()) {
        s_ctrl_send_hint_cmd = 0;
        ctrl_set_status_msg("设备服务不可用", col(COL_RED), 2000);
        return;
    }
    if (!app_ble_ctrl_is_gatt_ready()) {
        s_ctrl_send_hint_cmd = 0;
        ctrl_set_status_msg("正在发现服务...", col(COL_AMBER), 2000);
        return;
    }

    if (app_ble_ctrl_send_cmd(cmd_id) == ESP_OK) {
        /* Status follows the real pending-write state polled every 100 ms. */
        s_ctrl_send_hint_cmd = cmd_id;
        s_ctrl_msg_valid = false;
        s_ctrl_msg_until_ms = 0;
        control_refresh(false);
    } else {
        s_ctrl_send_hint_cmd = 0;
        ctrl_set_status_msg("发送失败", col(COL_RED), 2000);
    }
}

static void control_refresh(bool force)
{
    bool ready = app_ble_ctrl_is_ready();
    bool failed = app_ble_ctrl_is_failed();
    bool conn = app_ble_ctrl_is_connected();
    bool connecting = app_ble_ctrl_is_connecting();
    bool gatt_ready = conn && app_ble_ctrl_is_gatt_ready();
    bool gatt_failed = conn && app_ble_ctrl_is_gatt_failed();

    if (!conn || connecting || gatt_failed || (conn && !gatt_ready)) {
        s_ctrl_send_hint_cmd = 0;
    }

    char name[BLE_CTRL_NAME_LEN] = "";
    if (conn) {
        app_ble_ctrl_get_connected_name(name, sizeof(name));
    }

    char dev_raw[160];
    char dev_text[160];
    if (conn) {
        snprintf(dev_raw, sizeof(dev_raw), "设备：%s", name);
    } else {
        snprintf(dev_raw, sizeof(dev_raw), "未连接设备");
    }
    ui_ellipsize_font(dev_raw, dev_text, sizeof(dev_text), UI_W - 16,
                      &lv_font_zh_20);
    text_cache_set(&s_ctrl_dev, dev_text, conn ? col(COL_TEXT) : col(COL_MUTED));

    int paired_count = app_ble_ctrl_paired_count();
    int cur_idx = app_ble_ctrl_current_index();
    char idx_text[32];
    if (paired_count <= 0) {
        snprintf(idx_text, sizeof(idx_text), "0/0");
    } else if (cur_idx < 0 || cur_idx >= paired_count) {
        snprintf(idx_text, sizeof(idx_text), "0/%d", paired_count);
    } else {
        snprintf(idx_text, sizeof(idx_text), "%d/%d", cur_idx + 1, paired_count);
    }
    text_cache_set(&s_ctrl_idx, idx_text, col(COL_HINT));

    int64_t now = now_ms();
    if (!force) {
        if (conn && !s_ctrl_prev_conn) {
            char raw[160];
            char msg[160];
            if (name[0] != '\0') {
                snprintf(raw, sizeof(raw), "已连接：%s", name);
            } else {
                snprintf(raw, sizeof(raw), "已连接");
            }
            ui_ellipsize(raw, msg, sizeof(msg), UI_W - 12);
            ctrl_set_status_msg(msg, col(COL_GREEN), 3000);
        } else if (!conn && s_ctrl_prev_conn) {
            /* Do not overwrite a fresh command-result message (e.g. a
             * write timeout/disconnect failure) with the generic notice. */
            if (!s_ctrl_msg_valid ||
                (s_ctrl_msg_until_ms != 0 && now >= s_ctrl_msg_until_ms)) {
                ctrl_set_status_msg("连接已断开", col(COL_AMBER), 3000);
            }
        }
    }
    s_ctrl_prev_conn = conn;

    if (failed) {
        s_ctrl_msg_valid = false;
        text_cache_set(&s_ctrl_status, "蓝牙不可用", col(COL_RED));
        return;
    }
    if (!ready) {
        s_ctrl_msg_valid = false;
        text_cache_set(&s_ctrl_status, "蓝牙启动中...", col(COL_MUTED));
        return;
    }
    if (connecting) {
        int dot_count = (int)((now / 400) % 3) + 1;
        text_cache_set_connecting(&s_ctrl_status, dot_count, col(COL_AMBER));
        return;
    }
    if (gatt_failed) {
        s_ctrl_msg_valid = false;
        text_cache_set(&s_ctrl_status, "设备服务不可用", col(COL_RED));
        return;
    }
    if (conn && !gatt_ready) {
        s_ctrl_msg_valid = false;
        text_cache_set(&s_ctrl_status, "正在发现服务...", col(COL_AMBER));
        return;
    }
    ctrl_poll_feedback();
    if (s_ctrl_msg_valid && (s_ctrl_msg_until_ms == 0 || now < s_ctrl_msg_until_ms)) {
        text_cache_set(&s_ctrl_status, s_ctrl_msg, s_ctrl_msg_color);
        return;
    }
    s_ctrl_msg_valid = false;

    int pending_cmd = 0;
    if (conn && gatt_ready && app_ble_ctrl_get_pending_cmd(&pending_cmd)) {
        s_ctrl_send_hint_cmd = 0;
        char msg[48];
        snprintf(msg, sizeof(msg), "指令%d 发送中...", pending_cmd);
        text_cache_set(&s_ctrl_status, msg, col(COL_AMBER));
        return;
    }
    if (conn && gatt_ready && s_ctrl_send_hint_cmd != 0) {
        char msg[48];
        snprintf(msg, sizeof(msg), "指令%d 发送中...", s_ctrl_send_hint_cmd);
        text_cache_set(&s_ctrl_status, msg, col(COL_AMBER));
        return;
    }

    if (conn) {
        text_cache_set(&s_ctrl_status, "已连接，等待指令", col(COL_GREEN));
    } else {
        text_cache_set(&s_ctrl_status, "未连接设备", col(COL_RED));
    }
}

static void control_switch_device(int dir)
{
    int count = app_ble_ctrl_paired_count();
    if (count <= 1) {
        return;
    }
    int cur = app_ble_ctrl_current_index();
    int next;
    if (cur < 0 || cur >= count) {
        next = (dir >= 0) ? 0 : (count - 1);
    } else {
        next = (cur + dir) % count;
        if (next < 0) {
            next += count;
        }
    }
    if (next == cur) {
        return;
    }
    if (app_ble_ctrl_select_paired(next) == ESP_OK) {
        s_ctrl_msg_valid = false;
        control_refresh(false);
    } else {
        ctrl_set_status_msg("切换设备失败", col(COL_RED), 2000);
    }
}

/* ---------- SCAN page ---------- */

static void scan_status_set(const char *text, lv_color_t color)
{
    text_cache_set(&s_scan_status, text, color);
}

static void scan_status_set_connecting(int dot_count)
{
    text_cache_set_connecting(&s_scan_status, dot_count, col(COL_AMBER));
}

static void scan_toast_set(const char *text, lv_color_t color, uint32_t duration_ms)
{
    snprintf(s_scan_toast, sizeof(s_scan_toast), "%s", text);
    s_scan_toast_color = color;
    s_scan_toast_valid = true;
    s_scan_toast_until_ms = now_ms() + (int64_t)duration_ms;
    text_cache_set(&s_scan_status, s_scan_toast, s_scan_toast_color);
}

static void scan_refresh(void)
{
    bool ready = app_ble_ctrl_is_ready();
    bool failed = app_ble_ctrl_is_failed();
    bool scanning = app_ble_ctrl_is_scanning();
    bool connecting = app_ble_ctrl_is_connecting();
    int count = app_ble_ctrl_scan_count();
    int64_t now = now_ms();
    int dot_count = (int)((now / 400) % 3) + 1;

    if (s_scan_back_deadline_ms != 0) {
        if (now >= s_scan_back_deadline_ms) {
            s_scan_back_deadline_ms = 0;
            ui_show_page(PAGE_BADGE);
            return;
        }
        /* Keep the success message visible until the auto return. */
        return;
    }

    if (s_scan_pair_req) {
        if (app_ble_ctrl_connected_is(&s_scan_pair_target)) {
            char name[BLE_CTRL_NAME_LEN] = "";
            char raw[160];
            char msg[160];
            app_ble_ctrl_format_name(&s_scan_pair_target, name, sizeof(name));
            if (name[0] != '\0') {
                snprintf(raw, sizeof(raw), "已配对：%s", name);
            } else {
                snprintf(raw, sizeof(raw), "已配对");
            }
            ui_ellipsize(raw, msg, sizeof(msg), UI_W - 12);
            s_scan_pair_req = false;
            s_scan_seen_connecting = false;
            scan_status_set(msg, col(COL_GREEN));
            s_scan_back_deadline_ms = now + 1500;
            return;
        } else if (connecting) {
            s_scan_seen_connecting = true;
            scan_status_set_connecting(dot_count);
        } else if (s_scan_seen_connecting) {
            s_scan_pair_req = false;
            s_scan_seen_connecting = false;
            scan_toast_set("连接失败，请重试", col(COL_RED), 2500);
        } else {
            scan_status_set_connecting(dot_count);
        }
    } else {
        if (s_scan_toast_valid && now < s_scan_toast_until_ms) {
            scan_status_set(s_scan_toast, s_scan_toast_color);
        } else if (failed) {
            s_scan_toast_valid = false;
            scan_status_set("蓝牙不可用", col(COL_RED));
        } else if (!ready) {
            s_scan_toast_valid = false;
            scan_status_set("正在启动蓝牙...", col(COL_MUTED));
        } else if (count == 0) {
            s_scan_toast_valid = false;
            scan_status_set(scanning ? "扫描中..." : "未找到设备，按压重扫",
                            scanning ? col(COL_AMBER) : col(COL_MUTED));
        } else {
            s_scan_toast_valid = false;
            scan_status_set("上下键选择，按压配对", col(COL_TEXT));
        }
    }

    /* list rendering */
    if (count == 0) {
        const char *placeholder;
        if (failed) {
            placeholder = "蓝牙不可用";
        } else if (!ready) {
            placeholder = "正在启动蓝牙...";
        } else if (scanning) {
            placeholder = "扫描中...";
        } else {
            placeholder = "未找到设备，按压重扫";
        }
        list_row_set(&s_scan_rows[0], placeholder, false, false);
        for (int i = 1; i < SCAN_ROWS; i++) {
            list_row_set(&s_scan_rows[i], "", false, true);
        }
        return;
    }

    if (s_scan_sel >= count) {
        s_scan_sel = count - 1;
    }
    if (s_scan_sel < 0) {
        s_scan_sel = 0;
    }
    if (s_scan_sel < s_scan_off) {
        s_scan_off = s_scan_sel;
    }
    if (s_scan_sel >= s_scan_off + SCAN_ROWS) {
        s_scan_off = s_scan_sel - (SCAN_ROWS - 1);
    }
    if (s_scan_off > count - SCAN_ROWS) {
        s_scan_off = count > SCAN_ROWS ? count - SCAN_ROWS : 0;
    }
    if (s_scan_off < 0) {
        s_scan_off = 0;
    }

    for (int i = 0; i < SCAN_ROWS; i++) {
        int idx = s_scan_off + i;
        if (idx >= count) {
            list_row_set(&s_scan_rows[i], "", false, true);
            continue;
        }
        ble_ctrl_dev_t dev;
        int8_t rssi = 0;
        if (!app_ble_ctrl_scan_get(idx, &dev, &rssi)) {
            list_row_set(&s_scan_rows[i], "", false, true);
            continue;
        }
        char name[BLE_CTRL_NAME_LEN];
        char disp[128];
        app_ble_ctrl_format_name(&dev, name, sizeof(name));
        ui_ellipsize(name, disp, sizeof(disp), UI_W - 16 - 16);
        list_row_set(&s_scan_rows[i], disp, idx == s_scan_sel, false);
    }
}

static void scan_move_selection(int dir)
{
    if (s_scan_pair_req || s_scan_back_deadline_ms != 0) {
        return;
    }
    int count = app_ble_ctrl_scan_count();
    if (count <= 0) {
        return;
    }
    s_scan_sel = (s_scan_sel + dir) % count;
    if (s_scan_sel < 0) {
        s_scan_sel += count;
    }
    scan_refresh();
}

static void scan_pair_selected(void)
{
    if (s_scan_pair_req || s_scan_back_deadline_ms != 0 ||
        app_ble_ctrl_is_connecting()) {
        return;
    }
    int count = app_ble_ctrl_scan_count();
    if (count <= 0) {
        /* Nothing listed yet: pressing the wheel restarts/continues scanning. */
        if (!app_ble_ctrl_is_ready() || app_ble_ctrl_is_failed()) {
            return;
        }
        scan_rescan();
        return;
    }
    if (s_scan_sel < 0 || s_scan_sel >= count) {
        return;
    }
    ble_ctrl_dev_t target;
    if (!app_ble_ctrl_scan_get(s_scan_sel, &target, NULL)) {
        return;
    }

    esp_err_t err = app_ble_ctrl_connect_scan_dev(s_scan_sel);
    if (err == ESP_OK) {
        s_scan_pair_target = target;
        s_scan_pair_req = true;
        s_scan_seen_connecting = false;
        s_scan_toast_valid = false;
        scan_status_set_connecting(1);
    } else {
        scan_toast_set("连接失败，请重试", col(COL_RED), 2500);
    }
}

static void scan_rescan(void)
{
    if (s_scan_pair_req || s_scan_back_deadline_ms != 0 ||
        app_ble_ctrl_is_connecting()) {
        return;
    }
    s_scan_sel = 0;
    s_scan_off = 0;
    s_scan_pair_req = false;
    s_scan_seen_connecting = false;
    s_scan_back_deadline_ms = 0;
    s_scan_toast_valid = false;
    s_scan_toast_until_ms = 0;
    app_ble_ctrl_scan_start();
    scan_refresh();
}

/* ---------- DELETE page ---------- */

static void delete_refresh(void)
{
    int count = app_ble_ctrl_paired_count();
    int64_t now = now_ms();

    if (s_del_sel >= count) {
        s_del_sel = count > 0 ? count - 1 : 0;
    }
    if (s_del_sel < 0) {
        s_del_sel = 0;
    }

    if (count == 0) {
        list_row_set(&s_del_rows[0], "暂无已配对设备", false, false);
        for (int i = 1; i < DEL_ROWS; i++) {
            list_row_set(&s_del_rows[i], "", false, true);
        }
    } else {
        if (s_del_sel < s_del_off) {
            s_del_off = s_del_sel;
        }
        if (s_del_sel >= s_del_off + DEL_ROWS) {
            s_del_off = s_del_sel - (DEL_ROWS - 1);
        }
        if (s_del_off > count - DEL_ROWS) {
            s_del_off = count > DEL_ROWS ? count - DEL_ROWS : 0;
        }
        if (s_del_off < 0) {
            s_del_off = 0;
        }

        for (int i = 0; i < DEL_ROWS; i++) {
            int idx = s_del_off + i;
            if (idx >= count) {
                list_row_set(&s_del_rows[i], "", false, true);
                continue;
            }
            ble_ctrl_dev_t dev;
            bool is_current = false;
            bool is_connected = false;
            if (!app_ble_ctrl_paired_get(idx, &dev, &is_current, &is_connected)) {
                list_row_set(&s_del_rows[i], "", false, true);
                continue;
            }
            char name[BLE_CTRL_NAME_LEN];
            char raw[128];
            char text[128];
            app_ble_ctrl_format_name(&dev, name, sizeof(name));
            if (is_current) {
                snprintf(raw, sizeof(raw), "当前 %s", name);
            } else {
                snprintf(raw, sizeof(raw), "%s", name);
            }
            ui_ellipsize(raw, text, sizeof(text), UI_W - 16 - 16);
            list_row_set(&s_del_rows[i], text, idx == s_del_sel, false);
        }
    }

    if (s_del_msg_valid && (s_del_msg_until_ms == 0 || now < s_del_msg_until_ms)) {
        text_cache_set(&s_del_status, s_del_msg, s_del_msg_color);
        return;
    }
    s_del_msg_valid = false;

    text_cache_set(&s_del_status, "上下键选择，按压删除", col(COL_MUTED));
}

static void delete_move_selection(int dir)
{
    int count = app_ble_ctrl_paired_count();
    if (count <= 0) {
        return;
    }
    s_del_sel = (s_del_sel + dir) % count;
    if (s_del_sel < 0) {
        s_del_sel += count;
    }
    delete_refresh();
}

static void delete_selected(void)
{
    int count = app_ble_ctrl_paired_count();
    if (count <= 0 || s_del_sel < 0 || s_del_sel >= count) {
        return;
    }

    ble_ctrl_dev_t dev;
    if (!app_ble_ctrl_paired_get(s_del_sel, &dev, NULL, NULL)) {
        return;
    }
    char name[BLE_CTRL_NAME_LEN];
    app_ble_ctrl_format_name(&dev, name, sizeof(name));

    if (app_ble_ctrl_delete_paired(s_del_sel) == ESP_OK) {
        char raw[160];
        snprintf(raw, sizeof(raw), "已删除：%s", name);
        ui_ellipsize(raw, s_del_msg, sizeof(s_del_msg), UI_W - 12);
        s_del_msg_color = col(COL_GREEN);
        s_del_msg_valid = true;
        s_del_msg_until_ms = now_ms() + 2500;
        text_cache_set(&s_del_status, s_del_msg, s_del_msg_color);
    } else {
        snprintf(s_del_msg, sizeof(s_del_msg), "删除失败");
        s_del_msg_color = col(COL_RED);
        s_del_msg_valid = true;
        s_del_msg_until_ms = now_ms() + 2500;
        text_cache_set(&s_del_status, s_del_msg, s_del_msg_color);
    }
    delete_refresh();
}

/* ---------- poll timer ---------- */

static void ui_poll_timer_cb(lv_timer_t *t)
{
    (void)t;
    switch (s_page) {
    case PAGE_BADGE:
        badge_status_refresh();
        break;
    case PAGE_CONTROL:
        control_refresh(false);
        break;
    case PAGE_SCAN:
        scan_refresh();
        break;
    case PAGE_DELETE:
        delete_refresh();
        break;
    default:
        break;
    }
}

/* ---------- public API ---------- */

void app_ui_init(void)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, col(COL_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < PAGE_COUNT; i++) {
        s_pages[i] = create_page(scr);
    }

    /* --- BADGE --- */
    s_badge_img = lv_img_create(s_pages[PAGE_BADGE]);
    lv_img_set_src(s_badge_img, badge_images[0]);
    lv_obj_set_pos(s_badge_img, 0, 0);
    s_badge_idx = 0;

    /* Bottom overlay: BLE icon | uptime mm:ss | battery voltage */
    s_badge_bar = lv_obj_create(s_pages[PAGE_BADGE]);
    lv_obj_set_pos(s_badge_bar, 0, 210);
    lv_obj_set_size(s_badge_bar, UI_W, 30);
    lv_obj_set_style_bg_color(s_badge_bar, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_badge_bar, LV_OPA_60, 0);
    lv_obj_set_style_border_width(s_badge_bar, 0, 0);
    lv_obj_set_style_radius(s_badge_bar, 0, 0);
    lv_obj_set_style_pad_all(s_badge_bar, 0, 0);
    lv_obj_clear_flag(s_badge_bar, LV_OBJ_FLAG_SCROLLABLE);

    /* BLE icon container (fixed 24x24) */
    lv_obj_t *ble_box = lv_obj_create(s_badge_bar);
    lv_obj_set_pos(ble_box, 8, 3);
    lv_obj_set_size(ble_box, 24, 24);
    lv_obj_set_style_bg_opa(ble_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(ble_box, 0, 0);
    lv_obj_set_style_radius(ble_box, 0, 0);
    lv_obj_set_style_pad_all(ble_box, 0, 0);
    lv_obj_clear_flag(ble_box, LV_OBJ_FLAG_SCROLLABLE);

    s_badge_ble_icon = lv_label_create(ble_box);
    lv_obj_set_style_text_font(s_badge_ble_icon, &lv_font_ble_icon, 0);
    lv_obj_set_style_text_color(s_badge_ble_icon, col(COL_TEXT), 0);
    lv_label_set_text(s_badge_ble_icon, "\xEF\x8A\x94");
    lv_obj_center(s_badge_ble_icon);

    static lv_point_t s_ble_slash_pts[2] = { {3, 5}, {20, 19} };
    s_badge_ble_slash = lv_line_create(ble_box);
    lv_obj_set_pos(s_badge_ble_slash, 0, 0);
    lv_obj_set_size(s_badge_ble_slash, 24, 24);
    lv_line_set_points(s_badge_ble_slash, s_ble_slash_pts, 2);
    lv_obj_set_style_line_width(s_badge_ble_slash, 2, 0);
    lv_obj_set_style_line_color(s_badge_ble_slash, col(COL_RED), 0);
    lv_obj_set_style_line_rounded(s_badge_ble_slash, true, 0);
    lv_obj_set_style_bg_opa(s_badge_ble_slash, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_badge_ble_slash, 0, 0);
    lv_obj_add_flag(s_badge_ble_slash, LV_OBJ_FLAG_HIDDEN);

    /* Uptime mm:ss: fixed-width per-character cells (no horizontal jitter) */
    const int up_x[5] = { 93, 105, 117, 123, 135 };
    const int up_w[5] = { 12, 12, 6, 12, 12 };
    for (int i = 0; i < 5; i++) {
        s_badge_uptime_cells[i] = create_fixed_cell(s_badge_bar, up_x[i], 6,
                                                    up_w[i], 18,
                                                    &lv_font_zh_16, col(COL_TEXT));
    }

    /* Battery voltage x.yV: fixed-width per-character cells */
    const int bt_x[4] = { 190, 202, 207, 219 };
    const int bt_w[4] = { 12, 5, 12, 13 };
    for (int i = 0; i < 4; i++) {
        s_badge_batt_cells[i] = create_fixed_cell(s_badge_bar, bt_x[i], 6,
                                                  bt_w[i], 18,
                                                  &lv_font_zh_16, col(COL_TEXT));
    }

    /* --- CONTROL --- */
    lv_obj_t *ctrl_title = create_title(s_pages[PAGE_CONTROL], "设备控制");

    /* Saved-device index: current/total in the top-right corner. */
    lv_obj_t *idx_label = lv_label_create(s_pages[PAGE_CONTROL]);
    lv_obj_set_pos(idx_label, 172, 10);
    lv_obj_set_size(idx_label, 60, 18);
    lv_obj_set_style_text_font(idx_label, &lv_font_zh_16, 0);
    lv_obj_set_style_text_color(idx_label, col(COL_HINT), 0);
    lv_obj_set_style_text_align(idx_label, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_pad_all(idx_label, 0, 0);
    lv_label_set_long_mode(idx_label, LV_LABEL_LONG_CLIP);
    lv_label_set_text(idx_label, "0/0");
    text_cache_bind(&s_ctrl_idx, idx_label);

    lv_obj_t *dev_label = lv_label_create(s_pages[PAGE_CONTROL]);
    lv_obj_set_pos(dev_label, 8, 40);
    lv_obj_set_size(dev_label, UI_W - 16, 24);
    lv_obj_set_style_text_font(dev_label, &lv_font_zh_20, 0);
    lv_obj_set_style_text_color(dev_label, col(COL_TEXT), 0);
    lv_obj_set_style_text_align(dev_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_pad_all(dev_label, 0, 0);
    lv_label_set_long_mode(dev_label, LV_LABEL_LONG_CLIP);
    lv_label_set_text(dev_label, "未连接设备");
    text_cache_bind(&s_ctrl_dev, dev_label);

    lv_obj_t *hint_label = lv_label_create(s_pages[PAGE_CONTROL]);
    lv_obj_set_pos(hint_label, 14, 88);
    lv_obj_set_width(hint_label, UI_W - 28);
    lv_obj_set_style_text_font(hint_label, &lv_font_zh_16, 0);
    lv_obj_set_style_text_color(hint_label, col(COL_HINT), 0);
    lv_obj_set_style_text_line_space(hint_label, 4, 0);
    lv_label_set_text(hint_label,
                      "上键：指令1\n"
                      "下键：指令2\n"
                      "拨动滚轮：切换设备\n"
                      "菜单键：返回");
    (void)ctrl_title;

    s_ctrl_status = create_bottom_bar(s_pages[PAGE_CONTROL]);

    /* --- SCAN --- */
    create_title(s_pages[PAGE_SCAN], "蓝牙扫描配对");
    create_list_rows(s_pages[PAGE_SCAN], s_scan_rows, SCAN_ROWS);
    s_scan_status = create_bottom_bar(s_pages[PAGE_SCAN]);

    /* --- DELETE --- */
    create_title(s_pages[PAGE_DELETE], "删除配对设备");
    create_list_rows(s_pages[PAGE_DELETE], s_del_rows, DEL_ROWS);
    s_del_status = create_bottom_bar(s_pages[PAGE_DELETE]);

    /* Show only the badge page initially. */
    for (int i = 0; i < PAGE_COUNT; i++) {
        if (i == (int)PAGE_BADGE) {
            lv_obj_clear_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    s_page = PAGE_BADGE;
    badge_status_refresh();

    s_key_q = xQueueCreate(UI_KEY_QUEUE_LEN, sizeof(uint8_t));
    if (s_key_q == NULL) {
        ESP_LOGE(TAG, "key queue create failed");
    }

    s_poll_timer = lv_timer_create(ui_poll_timer_cb, 100, NULL);
    if (s_poll_timer != NULL) {
        lv_timer_ready(s_poll_timer);
    }
    s_input_timer = lv_timer_create(ui_input_timer_cb, 20, NULL);
    if (s_input_timer != NULL) {
        lv_timer_ready(s_input_timer);
    }

    ESP_LOGI(TAG, "UI initialized (badge images=%d)", badge_images_count);
}

static void ui_handle_key(app_ui_key_t key)
{
    switch (key) {
    case APP_UI_KEY_MENU:
        if (s_page != PAGE_BADGE) {
            ui_show_page(PAGE_BADGE);
        } else {
            ui_show_page(PAGE_CONTROL);
        }
        break;

    case APP_UI_KEY_UP:
        switch (s_page) {
        case PAGE_BADGE:
            ui_show_page(PAGE_SCAN);
            break;
        case PAGE_CONTROL:
            ctrl_send_cmd(1);
            break;
        case PAGE_SCAN:
            scan_move_selection(-1);
            break;
        case PAGE_DELETE:
            delete_move_selection(-1);
            break;
        default:
            break;
        }
        break;

    case APP_UI_KEY_DOWN:
        switch (s_page) {
        case PAGE_BADGE:
            ui_show_page(PAGE_DELETE);
            break;
        case PAGE_CONTROL:
            ctrl_send_cmd(2);
            break;
        case PAGE_SCAN:
            scan_move_selection(1);
            break;
        case PAGE_DELETE:
            delete_move_selection(1);
            break;
        default:
            break;
        }
        break;

    case APP_UI_KEY_PRESS:
        switch (s_page) {
        case PAGE_BADGE:
            break;
        case PAGE_CONTROL:
            ctrl_send_cmd(3);
            break;
        case PAGE_SCAN:
            scan_pair_selected();
            break;
        case PAGE_DELETE:
            delete_selected();
            break;
        default:
            break;
        }
        break;

    case APP_UI_KEY_KNOB_UP:
    case APP_UI_KEY_KNOB_DOWN: {
        int dir = (key == APP_UI_KEY_KNOB_DOWN) ? 1 : -1;
        switch (s_page) {
        case PAGE_CONTROL:
            control_switch_device(dir);
            break;
        case PAGE_BADGE:
            badge_switch_image(dir);
            break;
        case PAGE_SCAN:
            scan_move_selection(dir);
            break;
        case PAGE_DELETE:
            delete_move_selection(dir);
            break;
        default:
            break;
        }
        break;
    }

    default:
        break;
    }
}

bool app_ui_post_key(app_ui_key_t key)
{
    if (s_key_q == NULL) {
        return false;
    }
    uint8_t k = (uint8_t)key;
    return xQueueSend(s_key_q, &k, 0) == pdTRUE;
}

static void ui_input_timer_cb(lv_timer_t *t)
{
    (void)t;
    uint8_t k;
    while (s_key_q != NULL && xQueueReceive(s_key_q, &k, 0) == pdTRUE) {
        ui_handle_key((app_ui_key_t)k);
    }
}

/* Direct entry points (used by the console key/wheel commands, which hold
 * the display lock). Physical buttons go through app_ui_post_key() +
 * ui_input_timer_cb so no LVGL/BLE work runs in the esp_timer task. */
void app_ui_on_menu(void)
{
    ui_handle_key(APP_UI_KEY_MENU);
}

void app_ui_on_up(void)
{
    ui_handle_key(APP_UI_KEY_UP);
}

void app_ui_on_down(void)
{
    ui_handle_key(APP_UI_KEY_DOWN);
}

void app_ui_on_wheel_press(void)
{
    ui_handle_key(APP_UI_KEY_PRESS);
}

void app_ui_on_knob(int direction)
{
    if (direction == 0) {
        return;
    }
    ui_handle_key(direction > 0 ? APP_UI_KEY_KNOB_DOWN : APP_UI_KEY_KNOB_UP);
}
