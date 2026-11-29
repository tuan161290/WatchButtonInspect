/*
 * Display test for the Waveshare ESP32-P4-Module-DEV-KIT with the 4-DSI-TOUCH-A (or 4.3").
 *
 * Uses the machine firmware's board component (ST7701S over MIPI-DSI, panel controller at I2C 0x45
 * for the power-up and the backlight, GT911 touch) and LVGL through esp_lvgl_port, turned to
 * 800 x 480 landscape exactly as the HMI does (hmi.c).
 *
 * On screen: corner marks (upright, in the right corners = the turn is right), colour bars and a
 * grey ramp, the touch point (a red dot must sit under the finger), a tap counter, a backlight
 * slider and a full-screen colour test (tap to step through red, green, blue, white, black).
 */

#include <stdio.h>
#include "board_display.h"
#include "esp_cache.h"
#include "esp_chip_info.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

static const char *TAG = "disptest";

#define DRAW_BUF_LINES 40 /* x 800 px x 2 B = 64 KB in internal RAM, as in the HMI */
#define DOT_SIZE       28
#define TEXT_DIM       0x9AA4AE
#define TEXT_MAIN      0xFFFFFF

static lv_obj_t *s_touch_label;
static lv_obj_t *s_dot;
static lv_obj_t *s_taps_label;
static lv_obj_t *s_light_label;
static lv_obj_t *s_status_label;
static lv_obj_t *s_fill; /* full-screen colour test, on the top layer */
static int s_fill_step;
static int s_taps;
static bool s_touch_ok;

static const uint32_t FILL_COLORS[] = {0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF, 0x000000};
#define FILL_COUNT ((int)(sizeof(FILL_COLORS) / sizeof(FILL_COLORS[0])))

/* ---- Events ---- */

static void screen_touch_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        lv_obj_set_hidden(s_dot, true);
        return;
    }
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING) {
        return;
    }
    lv_indev_t *indev = lv_indev_active();
    if (indev == NULL) {
        return;
    }
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    lv_label_set_text_fmt(s_touch_label, "x %d   y %d", (int)p.x, (int)p.y);
    lv_obj_set_pos(s_dot, p.x - DOT_SIZE / 2, p.y - DOT_SIZE / 2);
    lv_obj_set_hidden(s_dot, false);
    if (code == LV_EVENT_PRESSED) {
        ESP_LOGI(TAG, "touch at %d, %d", (int)p.x, (int)p.y);
    }
}

static void tap_cb(lv_event_t *e)
{
    (void)e;
    s_taps++;
    lv_label_set_text_fmt(s_taps_label, "%d taps", s_taps);
}

static void light_cb(lv_event_t *e)
{
    const int pct = (int)lv_slider_get_value(lv_event_get_target_obj(e));
    lv_label_set_text_fmt(s_light_label, "Backlight %d %%", pct);
    const esp_err_t err = board_lcd_backlight_set(pct);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "backlight: %s", esp_err_to_name(err));
    }
}

static void fill_start_cb(lv_event_t *e)
{
    (void)e;
    s_fill_step = 0;
    lv_obj_set_style_bg_color(s_fill, lv_color_hex(FILL_COLORS[0]), 0);
    lv_obj_set_hidden(s_fill, false);
}

static void fill_next_cb(lv_event_t *e)
{
    (void)e;
    if (++s_fill_step >= FILL_COUNT) {
        lv_obj_set_hidden(s_fill, true);
        return;
    }
    lv_obj_set_style_bg_color(s_fill, lv_color_hex(FILL_COLORS[s_fill_step]), 0);
}

static void status_timer_cb(lv_timer_t *t)
{
    (void)t;
    lv_label_set_text_fmt(s_status_label, "Up %lu s   \xE2\x80\xA2   internal RAM %u KB free   \xE2\x80\xA2   PSRAM %u KB free",
                          (unsigned long)(esp_timer_get_time() / 1000000),
                          (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                          (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

/* ---- Screen ---- */

static lv_obj_t *add_label(lv_obj_t *parent, const lv_font_t *font, uint32_t color, const char *text)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_label_set_text(l, text);
    return l;
}

/* A plain filled box that lets presses through to the screen. */
static lv_obj_t *add_box(lv_obj_t *parent, uint32_t color)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_style_bg_color(o, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_clickable(o, false);
    lv_obj_set_scrollable(o, false);
    return o;
}

static lv_obj_t *add_button(lv_obj_t *parent, const char *text, int x, int y, int w, int h, lv_event_cb_t cb)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = add_label(b, &lv_font_montserrat_28, TEXT_MAIN, text);
    lv_obj_center(l);
    return b;
}

static void build_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);
    lv_obj_add_event_cb(scr, screen_touch_cb, LV_EVENT_ALL, NULL);

    /* Corner marks: each must read upright in its own corner. */
    static const struct {
        lv_align_t align;
        int dx, dy;
        const char *text;
    } corners[] = {
        {LV_ALIGN_TOP_LEFT, 6, 4, "TL"},
        {LV_ALIGN_TOP_RIGHT, -6, 4, "TR"},
        {LV_ALIGN_BOTTOM_LEFT, 6, -4, "BL"},
        {LV_ALIGN_BOTTOM_RIGHT, -6, -4, "BR"},
    };
    for (size_t i = 0; i < sizeof(corners) / sizeof(corners[0]); i++) {
        lv_obj_t *l = add_label(scr, &lv_font_montserrat_20, 0xFFD200, corners[i].text);
        lv_obj_align(l, corners[i].align, corners[i].dx, corners[i].dy);
    }

    lv_obj_t *title = add_label(scr, &lv_font_montserrat_28, TEXT_MAIN, "Watch Button Inspect - display test");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 6);

    esp_chip_info_t chip;
    esp_chip_info(&chip);
    lv_obj_t *info = add_label(scr, &lv_font_montserrat_14, TEXT_DIM, "");
    lv_label_set_text_fmt(info,
                          "%d x %d, panel turned %d\xC2\xB0   \xE2\x80\xA2   MIPI-DSI %d Mbps   \xE2\x80\xA2   "
                          "ESP32-P4 v%d.%d   \xE2\x80\xA2   touch %s",
                          BOARD_LCD_H_RES, BOARD_LCD_V_RES, BOARD_LCD_ROTATION_DEG, CONFIG_BOARD_LCD_DSI_LANE_MBPS,
                          chip.revision / 100, chip.revision % 100, s_touch_ok ? "GT911 found" : "NOT FOUND");
    lv_obj_align(info, LV_ALIGN_TOP_MID, 0, 44);

    /* Colour bars: a wrong colour here means swapped colour channels or a wrong pixel format. */
    static const struct {
        uint32_t color;
        uint32_t text;
        const char *name;
    } bars[] = {
        {0xFF0000, 0xFFFFFF, "Red"},  {0x00FF00, 0x000000, "Green"},   {0x0000FF, 0xFFFFFF, "Blue"},
        {0x00FFFF, 0x000000, "Cyan"}, {0xFF00FF, 0xFFFFFF, "Magenta"}, {0xFFFF00, 0x000000, "Yellow"},
        {0xFFFFFF, 0x000000, "White"},
    };
    lv_obj_t *row = add_box(scr, 0x000000);
    lv_obj_set_size(row, 760, 80);
    lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 70);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    for (size_t i = 0; i < sizeof(bars) / sizeof(bars[0]); i++) {
        lv_obj_t *bar = add_box(row, bars[i].color);
        lv_obj_set_height(bar, LV_PCT(100));
        lv_obj_set_flex_grow(bar, 1);
        lv_obj_t *l = add_label(bar, &lv_font_montserrat_14, bars[i].text, bars[i].name);
        lv_obj_center(l);
    }

    /* Grey ramp: steps or colour tints show up here. */
    lv_obj_t *ramp = add_box(scr, 0x000000);
    lv_obj_set_size(ramp, 760, 28);
    lv_obj_align(ramp, LV_ALIGN_TOP_MID, 0, 154);
    lv_obj_set_style_bg_grad_color(ramp, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_grad_dir(ramp, LV_GRAD_DIR_HOR, 0);

    lv_obj_t *hint = add_label(scr, &lv_font_montserrat_20, TEXT_DIM,
                               "Touch anywhere, also the corners: the red dot must sit under the finger.");
    lv_obj_set_width(hint, 760);
    lv_obj_set_pos(hint, 20, 196);
    s_touch_label = add_label(scr, &lv_font_montserrat_48, TEXT_MAIN, s_touch_ok ? "x -   y -" : "No touch");
    lv_obj_set_pos(s_touch_label, 20, 226);

    add_button(scr, "Tap me", 20, 306, 190, 64, tap_cb);
    s_taps_label = add_label(scr, &lv_font_montserrat_28, TEXT_MAIN, "0 taps");
    lv_obj_set_pos(s_taps_label, 230, 322);
    add_button(scr, "Colour test", 20, 382, 250, 64, fill_start_cb);

    s_light_label = add_label(scr, &lv_font_montserrat_20, TEXT_MAIN, "Backlight 100 %");
    lv_obj_set_pos(s_light_label, 440, 312);
    lv_obj_t *slider = lv_slider_create(scr);
    lv_obj_set_size(slider, 320, 18);
    lv_obj_set_pos(slider, 450, 360);
    lv_slider_set_range(slider, 5, 100);
    lv_slider_set_value(slider, 100, LV_ANIM_OFF);
    lv_obj_add_event_cb(slider, light_cb, LV_EVENT_VALUE_CHANGED, NULL);

    s_status_label = add_label(scr, &lv_font_montserrat_14, TEXT_DIM, "");
    lv_obj_align(s_status_label, LV_ALIGN_BOTTOM_MID, 0, -8);
    status_timer_cb(NULL);
    lv_timer_create(status_timer_cb, 500, NULL);

    /* Top layer: the colour test covers everything; the touch dot is drawn above it all. */
    s_fill = add_box(lv_layer_top(), 0x000000);
    lv_obj_set_size(s_fill, LV_PCT(100), LV_PCT(100));
    lv_obj_set_clickable(s_fill, true);
    lv_obj_set_hidden(s_fill, true);
    lv_obj_add_event_cb(s_fill, fill_next_cb, LV_EVENT_CLICKED, NULL);

    s_dot = add_box(lv_layer_top(), 0xFF2020);
    lv_obj_set_size(s_dot, DOT_SIZE, DOT_SIZE);
    lv_obj_set_style_radius(s_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(s_dot, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(s_dot, 2, 0);
    lv_obj_set_hidden(s_dot, true);
}

/* ---- Diagnosis before LVGL ---- */

/*
 * Step 1: colour bars made by the DSI host itself (no memory involved). Stripes here = DSI link,
 *         panel init or timing.
 * Step 2: a pattern written by the CPU straight into the frame buffer in PSRAM. Clean in step 1
 *         but striped here = frame buffer / PSRAM read-out.
 * Clean in both but striped in the LVGL screen = the LVGL path (PPA rotation, strip copy).
 */
static void diagnose(esp_lcd_panel_handle_t panel)
{
    ESP_LOGI(TAG, "step 1/3: DSI host colour bars (vertical)");
    esp_lcd_dpi_panel_set_pattern(panel, MIPI_DSI_PATTERN_BAR_VERTICAL);
    board_lcd_backlight_set(100);
    vTaskDelay(pdMS_TO_TICKS(4000));
    ESP_LOGI(TAG, "step 1/3: DSI host colour bars (horizontal)");
    esp_lcd_dpi_panel_set_pattern(panel, MIPI_DSI_PATTERN_BAR_HORIZONTAL);
    vTaskDelay(pdMS_TO_TICKS(4000));
    esp_lcd_dpi_panel_set_pattern(panel, MIPI_DSI_PATTERN_NONE);

    uint16_t *fb = NULL;
    if (esp_lcd_dpi_panel_get_frame_buffer(panel, 1, (void **)&fb) != ESP_OK || fb == NULL) {
        ESP_LOGE(TAG, "no frame buffer");
        return;
    }
    ESP_LOGI(TAG, "step 2/3: CPU pattern in the frame buffer at %p", fb);
    static const uint16_t bars[8] = {0xF800, 0x07E0, 0x001F, 0xFFFF, 0x07FF, 0xF81F, 0xFFE0, 0x0000};
    const int w = BOARD_LCD_NATIVE_H_RES, h = BOARD_LCD_NATIVE_V_RES;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            uint16_t c;
            if (x < 4 || y < 4 || x >= w - 4 || y >= h - 4) {
                c = 0xFFFF; /* white frame: every edge must show */
            } else if (y < h / 2) {
                c = bars[x * 8 / w]; /* 8 bars */
            } else {
                const int g = (y - h / 2) * 32 / (h / 2); /* grey steps */
                c = (uint16_t)((g << 11) | ((g * 2) << 5) | g);
            }
            fb[y * w + x] = c;
        }
    }
    esp_cache_msync(fb, (size_t)w * h * 2, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    vTaskDelay(pdMS_TO_TICKS(5000));
    ESP_LOGI(TAG, "step 3/3: LVGL screen");
}

/* ---- Start ---- */

void app_main(void)
{
    board_lcd_t lcd;
    esp_err_t err = board_lcd_init(BOARD_LCD_PANEL_NEW, &lcd);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "display init failed: %s", esp_err_to_name(err));
        return;
    }
    diagnose(lcd.panel);

    lvgl_port_cfg_t port = ESP_LVGL_PORT_INIT_CONFIG();
    port.task_affinity = 0;
    port.task_stack = 8192;
    ESP_ERROR_CHECK(lvgl_port_init(&port));

    /* Created with the panel's own size, then turned: LVGL lays out 800 x 480 and esp_lvgl_port
     * rotates each flushed strip with the PPA (as in hmi.c). */
    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = lcd.io,
        .panel_handle = lcd.panel,
        .buffer_size = BOARD_LCD_H_RES * DRAW_BUF_LINES,
        .double_buffer = false,
        .hres = BOARD_LCD_NATIVE_H_RES,
        .vres = BOARD_LCD_NATIVE_V_RES,
        .monochrome = false,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .buff_dma = true,
            .buff_spiram = false,
            .sw_rotate = BOARD_LCD_ROTATION_DEG != 0,
            .swap_bytes = false,
        },
    };
    const lvgl_port_display_dsi_cfg_t dsi_cfg = {.flags = {.avoid_tearing = false}};
    lv_display_t *disp = lvgl_port_add_disp_dsi(&disp_cfg, &dsi_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "LVGL display failed");
        return;
    }
    lvgl_port_lock(0);
    lv_display_set_rotation(disp, BOARD_LCD_ROTATION_DEG == 90    ? LV_DISPLAY_ROTATION_90
                                  : BOARD_LCD_ROTATION_DEG == 270 ? LV_DISPLAY_ROTATION_270
                                                                  : LV_DISPLAY_ROTATION_0);
    lvgl_port_unlock();

    esp_lcd_touch_handle_t touch = NULL;
    err = board_touch_init(&touch);
    s_touch_ok = err == ESP_OK;
    if (s_touch_ok) {
        const lvgl_port_touch_cfg_t touch_cfg = {.disp = disp, .handle = touch};
        if (lvgl_port_add_touch(&touch_cfg) == NULL) {
            ESP_LOGE(TAG, "LVGL touch input failed");
            s_touch_ok = false;
        }
    } else {
        ESP_LOGE(TAG, "touch controller not found: %s", esp_err_to_name(err));
    }

    lvgl_port_lock(0);
    build_ui();
    lvgl_port_unlock();

    /* Let the first frame reach the frame buffer before the light comes on. */
    vTaskDelay(pdMS_TO_TICKS(150));
    err = board_lcd_backlight_set(100);
    ESP_LOGI(TAG, "ready: %d x %d, touch %s, backlight %s", BOARD_LCD_H_RES, BOARD_LCD_V_RES,
             s_touch_ok ? "on" : "missing", err == ESP_OK ? "on" : esp_err_to_name(err));
}
