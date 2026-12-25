/*******************************************************************************
 * Size: 20 px
 * Bpp: 4
 * Opts: --size 20 --bpp 4 --no-compress --no-prefilter --font /home/jcy/workspace/esp-dev-kits/examples/esp32-p4-eye/examples/badge_demo/managed_components/lvgl__lvgl/scripts/built_in_font/FontAwesome5-Solid+Brands+Regular.woff -r 0xF294 --format lvgl -o main/fonts/lv_font_ble_icon.c --lv-font-name lv_font_ble_icon --force-fast-kern-format
 ******************************************************************************/

#include "lvgl.h"

#ifndef LV_FONT_BLE_ICON
#define LV_FONT_BLE_ICON 1
#endif

#if LV_FONT_BLE_ICON

/*-----------------
 *    BITMAPS
 *----------------*/

/*Store the image of the glyphs*/
static LV_ATTRIBUTE_LARGE_CONST const uint8_t glyph_bitmap[] = {
    /* U+F294 "" */
    0x0, 0x0, 0x1, 0x0, 0x0, 0x0, 0x0, 0x0,
    0x9, 0x50, 0x0, 0x0, 0x0, 0x0, 0xa, 0xf4,
    0x0, 0x0, 0x0, 0x0, 0xa, 0xff, 0x30, 0x0,
    0x0, 0x0, 0xa, 0xff, 0xe2, 0x0, 0x4, 0x50,
    0xa, 0xf4, 0xee, 0x20, 0xe, 0xf5, 0xa, 0xf1,
    0x3f, 0xd0, 0x3, 0xef, 0x5a, 0xf2, 0xcf, 0x40,
    0x0, 0x3e, 0xfd, 0xfd, 0xf6, 0x0, 0x0, 0x3,
    0xef, 0xff, 0x70, 0x0, 0x0, 0x0, 0x4f, 0xfb,
    0x0, 0x0, 0x0, 0x0, 0xcf, 0xff, 0x40, 0x0,
    0x0, 0xc, 0xff, 0xff, 0xf3, 0x0, 0x0, 0xcf,
    0xaa, 0xf4, 0xef, 0x30, 0xc, 0xfa, 0x9, 0xf1,
    0x3f, 0xe1, 0x9, 0xa0, 0x9, 0xf2, 0xbf, 0x70,
    0x0, 0x0, 0x9, 0xfc, 0xf7, 0x0, 0x0, 0x0,
    0x8, 0xff, 0x70, 0x0, 0x0, 0x0, 0x8, 0xf7,
    0x0, 0x0, 0x0, 0x0, 0x8, 0x70, 0x0, 0x0,
    0x0, 0x0, 0x2, 0x0, 0x0, 0x0
};


/*---------------------
 *  GLYPH DESCRIPTION
 *--------------------*/

static const lv_font_fmt_txt_glyph_dsc_t glyph_dsc[] = {
    {.bitmap_index = 0, .adv_w = 0, .box_w = 0, .box_h = 0, .ofs_x = 0, .ofs_y = 0} /* id = 0 reserved */,
    {.bitmap_index = 0, .adv_w = 200, .box_w = 12, .box_h = 21, .ofs_x = 0, .ofs_y = -3}
};

/*---------------------
 *  CHARACTER MAPPING
 *--------------------*/



/*Collect the unicode lists and glyph_id offsets*/
static const lv_font_fmt_txt_cmap_t cmaps[] =
{
    {
        .range_start = 62100, .range_length = 1, .glyph_id_start = 1,
        .unicode_list = NULL, .glyph_id_ofs_list = NULL, .list_length = 0, .type = LV_FONT_FMT_TXT_CMAP_FORMAT0_TINY
    }
};



/*--------------------
 *  ALL CUSTOM DATA
 *--------------------*/

#if LVGL_VERSION_MAJOR == 8
/*Store all the custom data of the font*/
static  lv_font_fmt_txt_glyph_cache_t cache;
#endif

#if LVGL_VERSION_MAJOR >= 8
static const lv_font_fmt_txt_dsc_t font_dsc = {
#else
static lv_font_fmt_txt_dsc_t font_dsc = {
#endif
    .glyph_bitmap = glyph_bitmap,
    .glyph_dsc = glyph_dsc,
    .cmaps = cmaps,
    .kern_dsc = NULL,
    .kern_scale = 0,
    .cmap_num = 1,
    .bpp = 4,
    .kern_classes = 0,
    .bitmap_format = 0,
#if LVGL_VERSION_MAJOR == 8
    .cache = &cache
#endif
};



/*-----------------
 *  PUBLIC FONT
 *----------------*/

/*Initialize a public general font descriptor*/
#if LVGL_VERSION_MAJOR >= 8
const lv_font_t lv_font_ble_icon = {
#else
lv_font_t lv_font_ble_icon = {
#endif
    .get_glyph_dsc = lv_font_get_glyph_dsc_fmt_txt,    /*Function pointer to get glyph's data*/
    .get_glyph_bitmap = lv_font_get_bitmap_fmt_txt,    /*Function pointer to get glyph's bitmap*/
    .line_height = 21,          /*The maximum line height required by the font*/
    .base_line = 3,             /*Baseline measured from the bottom of the line*/
#if !(LVGL_VERSION_MAJOR == 6 && LVGL_VERSION_MINOR == 0)
    .subpx = LV_FONT_SUBPX_NONE,
#endif
#if LV_VERSION_CHECK(7, 4, 0) || LVGL_VERSION_MAJOR >= 8
    .underline_position = -7,
    .underline_thickness = 1,
#endif
    .dsc = &font_dsc,          /*The custom font data. Will be accessed by `get_glyph_bitmap/dsc` */
#if LV_VERSION_CHECK(8, 2, 0) || LVGL_VERSION_MAJOR >= 9
    .fallback = NULL,
#endif
    .user_data = NULL,
};



#endif /*#if LV_FONT_BLE_ICON*/

