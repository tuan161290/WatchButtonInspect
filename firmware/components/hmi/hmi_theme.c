/*
 * Fonts, shared styles and widget helpers of the Fluent light theme (docs/HMI_THEME.md).
 *
 * The LVGL default theme is disabled (CONFIG_LV_USE_THEME_DEFAULT=n): every object here starts
 * from an empty style, so nothing of the Material look leaks in.
 */

#include "esp_log.h"
#include "hmi_internal.h"

static const char *TAG = "hmi_theme";

/* Embedded by CMake EMBED_FILES (fonts/):
 *   Selawik 1.01 Regular and Semibold (Microsoft, OFL with the reserved name Selawik, so used as
 *     shipped: Selawik-LICENSE.txt). Microsoft's open stand-in for Segoe UI, which may not be
 *     embedded; same metrics, digits of one width.
 *   OpenSansExtra: the characters Selawik lacks (the minus sign, Vietnamese letters), cut from Open Sans
 *     3.003 (OFL, OFL.txt) by tools/hmi_icons/make_fonts.py; the fallback of the Selawik fonts.
 *   FluentIcons Regular and Filled: the icons (hmi_icon.c). */
#define FONT_FILE(sym, file)                                                                                   \
    extern const uint8_t sym##_start[] asm("_binary_" file "_start");                                         \
    extern const uint8_t sym##_end[] asm("_binary_" file "_end");
FONT_FILE(selawik_regular, "Selawik_Regular_ttf")
FONT_FILE(selawik_semibold, "Selawik_Semibold_ttf")
FONT_FILE(extra_regular, "OpenSansExtra_Regular_ttf")
FONT_FILE(extra_semibold, "OpenSansExtra_SemiBold_ttf")
FONT_FILE(fluent_regular, "FluentIcons_Regular_ttf")
FONT_FILE(fluent_filled, "FluentIcons_Filled_ttf")

typedef enum {
    F_TEXT,       /* Selawik Regular */
    F_TEXT_SEMI,  /* Selawik Semibold */
    F_EXTRA,      /* fallbacks */
    F_EXTRA_SEMI,
    F_ICON,       /* Fluent Regular */
    F_ICON_FILLED,
    F_KINDS,
} font_kind_t;

static const struct {
    const uint8_t *start, *end;
    uint32_t cache; /* glyphs kept rendered per size */
    const char *name;
} s_files[F_KINDS] = {
    [F_TEXT] = {selawik_regular_start, selawik_regular_end, 128, "Selawik"},
    [F_TEXT_SEMI] = {selawik_semibold_start, selawik_semibold_end, 128, "Selawik Semibold"},
    [F_EXTRA] = {extra_regular_start, extra_regular_end, 64, "Open Sans extra"},
    [F_EXTRA_SEMI] = {extra_semibold_start, extra_semibold_end, 64, "Open Sans extra Semibold"},
    [F_ICON] = {fluent_regular_start, fluent_regular_end, 16, "Fluent icons"},
    [F_ICON_FILLED] = {fluent_filled_start, fluent_filled_end, 16, "Fluent icons filled"},
};

#define FONT_SLOTS 64

static struct {
    int px;
    font_kind_t kind;
    lv_font_t *font;
} s_fonts[FONT_SLOTS];

lv_style_t hmi_st_card;
lv_style_t hmi_st_control;
lv_style_t hmi_st_pressed;
lv_style_t hmi_st_pressed_dim;

static const lv_font_t *font_get(int px, font_kind_t kind)
{
    int free_slot = -1;
    for (int i = 0; i < FONT_SLOTS; i++) {
        if (s_fonts[i].font && s_fonts[i].px == px && s_fonts[i].kind == kind) {
            return s_fonts[i].font;
        }
        if (!s_fonts[i].font && free_slot < 0) {
            free_slot = i;
        }
    }
    lv_font_t *font = free_slot < 0 ? NULL
                      : lv_tiny_ttf_create_data_ex(s_files[kind].start,
                                                   (size_t)(s_files[kind].end - s_files[kind].start), px,
                                                   LV_FONT_KERNING_NORMAL, s_files[kind].cache);
    if (font == NULL) {
        ESP_LOGE(TAG, "no font %s %d px", s_files[kind].name, px);
        return LV_FONT_DEFAULT;
    }
    if (kind == F_TEXT || kind == F_TEXT_SEMI) {
        font->fallback = font_get(px, kind == F_TEXT ? F_EXTRA : F_EXTRA_SEMI);
    }
    s_fonts[free_slot].px = px;
    s_fonts[free_slot].kind = kind;
    s_fonts[free_slot].font = font;
    return font;
}

const lv_font_t *hmi_font(int px, hmi_weight_t weight)
{
    return font_get(px, weight == HMI_SEMIBOLD ? F_TEXT_SEMI : F_TEXT);
}

const lv_font_t *hmi_icon_font(int px, bool filled)
{
    return font_get(px, filled ? F_ICON_FILLED : F_ICON);
}

void hmi_theme_init(void)
{
    lv_style_init(&hmi_st_card);
    lv_style_set_bg_color(&hmi_st_card, HMI_C(HMI_WHITE));
    lv_style_set_bg_opa(&hmi_st_card, LV_OPA_COVER);
    lv_style_set_radius(&hmi_st_card, HMI_S(8));
    lv_style_set_border_width(&hmi_st_card, 1);
    lv_style_set_border_color(&hmi_st_card, HMI_C(HMI_STROKE)); /* solid: a blended black goes pink */
    lv_style_set_border_opa(&hmi_st_card, LV_OPA_COVER);

    /* Control: white with a stroke a step darker than the card's (radius 6 as the v3 buttons); the
     * darker bottom edge is hmi_elevation(). */
    lv_style_init(&hmi_st_control);
    lv_style_set_bg_color(&hmi_st_control, HMI_C(HMI_CONTROL));
    lv_style_set_bg_opa(&hmi_st_control, LV_OPA_COVER);
    lv_style_set_radius(&hmi_st_control, HMI_S(6));
    lv_style_set_border_width(&hmi_st_control, 1);
    lv_style_set_border_color(&hmi_st_control, HMI_C(HMI_STROKE_CTRL));
    lv_style_set_border_opa(&hmi_st_control, LV_OPA_COVER);
    lv_style_set_text_color(&hmi_st_control, HMI_C(HMI_TEXT));

    lv_style_init(&hmi_st_pressed);
    lv_style_set_bg_color(&hmi_st_pressed, HMI_C(HMI_PRESSED));

    lv_style_init(&hmi_st_pressed_dim);
    lv_style_set_color_filter_dsc(&hmi_st_pressed_dim, &lv_color_filter_shade);
    lv_style_set_color_filter_opa(&hmi_st_pressed_dim, LV_OPA_20);
}

lv_obj_t *hmi_box(lv_obj_t *parent, int flow, int32_t gap)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_clickable(o, false);
    lv_obj_set_scrollable(o, false);
    lv_obj_set_size(o, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    if (flow >= 0) {
        lv_obj_set_flex_flow(o, (lv_flex_flow_t)flow);
        lv_obj_set_style_pad_row(o, gap, 0);
        lv_obj_set_style_pad_column(o, gap, 0);
    }
    return o;
}

void hmi_scroll_area(lv_obj_t *obj)
{
    lv_obj_set_scrollable(obj, true);
    lv_obj_set_clickable(obj, true);
    lv_obj_set_click_focusable(obj, false); /* a tap on it must not change any state */
    lv_obj_set_scroll_dir(obj, LV_DIR_VER);
}

lv_obj_t *hmi_label(lv_obj_t *parent, const char *text, int px, hmi_weight_t weight, uint32_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, hmi_font(px, weight), 0);
    lv_obj_set_style_text_color(l, HMI_C(color), 0);
    return l;
}

lv_obj_t *hmi_card(lv_obj_t *parent, int32_t pad_ver, int32_t pad_hor, int32_t gap)
{
    lv_obj_t *c = hmi_box(parent, LV_FLEX_FLOW_COLUMN, gap);
    lv_obj_add_style(c, &hmi_st_card, 0);
    lv_obj_set_style_pad_ver(c, pad_ver, 0);
    lv_obj_set_style_pad_hor(c, pad_hor, 0);
    return c;
}

/* ---- Elevation (Windows 11 ControlElevationBorder) ---- */

static void elevation_cb(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_current_target_obj(e);
    if (lv_obj_has_state(obj, LV_STATE_PRESSED) || lv_obj_get_style_bg_opa(obj, 0) < LV_OPA_COVER) {
        return; /* pressed controls look flat; an empty segment has no edge */
    }
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const int32_t r = lv_obj_get_style_radius(obj, 0);
    const int32_t inset = r < lv_area_get_height(&a) / 2 ? r : lv_area_get_height(&a) / 2;
    const lv_area_t edge = {a.x1 + inset, a.y2, a.x2 - inset, a.y2}; /* the straight part of the bottom */
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_black();
    d.bg_opa = (lv_opa_t)(uintptr_t)lv_event_get_user_data(e);
    lv_draw_rect(lv_event_get_layer(e), &d, &edge);
}

void hmi_elevation(lv_obj_t *obj, lv_opa_t opa)
{
    lv_obj_remove_event_cb(obj, elevation_cb);
    if (opa > LV_OPA_MIN) {
        lv_obj_add_event_cb(obj, elevation_cb, LV_EVENT_DRAW_MAIN_END, (void *)(uintptr_t)opa);
    }
    lv_obj_invalidate(obj);
}

void hmi_field_style(lv_obj_t *box, lv_obj_t *value, hmi_field_t state)
{
    const bool ch = state == HMI_FIELD_CHANGED;
    const bool edit = state != HMI_FIELD_READONLY;
    lv_obj_set_style_radius(box, HMI_S(4), 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_bg_color(box, HMI_C(ch ? HMI_CAUTION_BG : HMI_CONTROL), 0);
    lv_obj_set_style_bg_opa(box, edit ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(box, HMI_C(ch ? HMI_CAUTION : edit ? HMI_STROKE_CTRL : HMI_STROKE), 0);
    lv_obj_set_style_border_opa(box, ch ? LV_OPA_40 : LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(value, HMI_C(ch ? HMI_CAUTION : edit ? HMI_TEXT : HMI_TEXT_2), 0);
    hmi_elevation(box, edit ? HMI_FIELD_OPA : 0);
}

lv_obj_t *hmi_control(lv_obj_t *parent, int32_t w, int32_t h)
{
    lv_obj_t *b = hmi_box(parent, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_clickable(b, true);
    lv_obj_add_style(b, &hmi_st_control, 0);
    lv_obj_add_style(b, &hmi_st_pressed, LV_STATE_PRESSED);
    lv_obj_set_size(b, w, h);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_elevation(b, HMI_ELEV_OPA);
    return b;
}

lv_obj_t *hmi_filled_button(lv_obj_t *parent, int32_t h, uint32_t bg, int32_t radius)
{
    lv_obj_t *b = hmi_box(parent, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_clickable(b, true);
    lv_obj_set_size(b, LV_PCT(100), h);
    lv_obj_set_style_bg_color(b, HMI_C(bg), 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(b, radius, 0);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_set_style_border_color(b, lv_color_black(), 0);
    lv_obj_set_style_border_opa(b, LV_OPA_20, 0);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_style(b, &hmi_st_pressed_dim, LV_STATE_PRESSED);
    hmi_elevation(b, LV_OPA_40); /* accent buttons: black at 40 % (ControlStrokeColorOnAccentSecondary) */
    return b;
}

void hmi_spacer(lv_obj_t *parent)
{
    lv_obj_t *s = hmi_box(parent, -1, 0);
    lv_obj_set_size(s, 0, 0);
    lv_obj_set_flex_grow(s, 1);
}
