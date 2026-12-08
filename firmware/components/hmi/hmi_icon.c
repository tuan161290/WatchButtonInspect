/*
 * Icons: Fluent UI System Icons (Microsoft, MIT licence, fonts/FluentIcons-LICENSE.txt), the icon
 * set of Windows 11 apps, drawn from a font so they take any size and colour (v3, user 2026-12-07:
 * "dùng bộ Font, Symbol của Windows"). fonts/FluentIcons-Regular.ttf and -Filled.ttf hold only the
 * icons the HMI uses; tools/hmi_icons/make_fonts.py makes them and hmi_icon_glyphs.h.
 *
 * Fluent draws each icon at a few sizes (16, 20, 24, 48 px); the nearest drawing is scaled to the
 * size asked. Every glyph fills a square em from the baseline up, so at `size` px it is exactly
 * size x size.
 *
 * An icon is a size x size box holding the glyph label, which takes the box's text colour. The
 * status icons (error, caution, OK) are two-tone as in Windows: a white disc under the glyph keeps
 * their cross, "!" or check white on any background.
 */

#include "hmi_internal.h"
#include "hmi_icon_glyphs.h"

typedef struct {
    uint32_t r[4]; /* regular, per size of HMI_FI_SIZES (0: none); some are above U+FFFF */
    uint32_t f[4]; /* filled */
} glyphs_t;

#define G(name) {HMI_FI_##name##_R, HMI_FI_##name##_F}

static const glyphs_t s_glyphs[HMI_ICON_COUNT] = {
    [HMI_ICON_APP] = G(SMARTWATCH),
    [HMI_ICON_HOME] = G(HOME),
    [HMI_ICON_MOVE] = G(ARROW_MOVE),
    [HMI_ICON_CHIP] = G(DEVELOPER_BOARD),
    [HMI_ICON_BELL] = G(ALERT),
    [HMI_ICON_GEAR] = G(SETTINGS),
    [HMI_ICON_SYNC] = G(ARROW_SYNC),
    [HMI_ICON_CHEVRON_DOWN] = G(CHEVRON_DOWN),
    [HMI_ICON_CHEVRON_RIGHT] = G(CHEVRON_RIGHT),
    [HMI_ICON_PLAY] = G(PLAY),
    [HMI_ICON_STOP] = G(STOP),
    [HMI_ICON_RESET] = G(ARROW_COUNTERCLOCKWISE),
    [HMI_ICON_ERROR] = G(DISMISS_CIRCLE),
    [HMI_ICON_INFO] = G(INFO),
    [HMI_ICON_CLOCK] = G(CLOCK),
    [HMI_ICON_GAUGE] = G(TOP_SPEED),
    [HMI_ICON_DOCUMENT] = G(DOCUMENT_BULLET_LIST),
    [HMI_ICON_USER] = G(PERSON),
    [HMI_ICON_WRENCH] = G(WRENCH),
    [HMI_ICON_NETWORK] = G(PLUG_CONNECTED),
    [HMI_ICON_MONITOR] = G(DESKTOP),
    [HMI_ICON_DOWNLOAD] = G(ARROW_DOWNLOAD),
    [HMI_ICON_UPLOAD] = G(ARROW_UPLOAD),
    [HMI_ICON_SAVE] = G(SAVE),
    [HMI_ICON_PLUS] = G(ADD),
    [HMI_ICON_WARNING] = G(WARNING),
    [HMI_ICON_WIFI] = G(WIFI_1),
    [HMI_ICON_CHECK] = G(CHECKMARK),
    [HMI_ICON_PLAY_CIRCLE] = G(PLAY_CIRCLE),
    [HMI_ICON_HISTORY] = G(HISTORY),
    [HMI_ICON_TARGET] = G(TARGET),
    [HMI_ICON_EYE_OFF] = G(EYE_OFF),
    [HMI_ICON_QR] = G(QR_CODE),
    [HMI_ICON_LOCK] = G(LOCK_CLOSED),
    [HMI_ICON_SCALES] = G(SCALES),
    [HMI_ICON_USB] = G(USB_STICK),
    [HMI_ICON_CALENDAR] = G(CALENDAR_CLOCK),
    [HMI_ICON_BRIGHTNESS] = G(BRIGHTNESS_HIGH),
    [HMI_ICON_PULSE] = G(PULSE),
    [HMI_ICON_ARROW_RIGHT] = G(ARROW_RIGHT),
    [HMI_ICON_CHEVRON_LEFT] = G(CHEVRON_LEFT),
    [HMI_ICON_CHEVRON_UP] = G(CHEVRON_UP),
    [HMI_ICON_EDIT] = G(EDIT),
    [HMI_ICON_MORE] = G(MORE_HORIZONTAL),
    [HMI_ICON_MINUS] = G(SUBTRACT),
    [HMI_ICON_DISMISS] = G(DISMISS),
    [HMI_ICON_DELETE] = G(DELETE),
    [HMI_ICON_OK_CIRCLE] = G(CHECKMARK_CIRCLE),
};

static const uint32_t s_circle[2][4] = G(CIRCLE);

/* Drawn filled whatever the caller asks */
static bool always_filled(int base)
{
    return base == HMI_ICON_PLAY || base == HMI_ICON_STOP || base == HMI_ICON_ERROR ||
           base == HMI_ICON_WARNING || base == HMI_ICON_OK_CIRCLE;
}

/* The drawing nearest to `px` that Fluent has: 16 up to 18 px, 20 up to 22, 24 up to 36, else 48. */
static uint32_t pick(const uint32_t cps[4], int32_t px)
{
    static const uint8_t order[4][4] = {{0, 1, 2, 3}, {1, 2, 0, 3}, {2, 1, 3, 0}, {3, 2, 1, 0}};
    const int want = px <= 18 ? 0 : px <= 22 ? 1 : px <= 36 ? 2 : 3;
    for (int k = 0; k < 4; k++) {
        if (cps[order[want][k]]) {
            return cps[order[want][k]];
        }
    }
    return 0;
}

static lv_obj_t *glyph(lv_obj_t *box, uint32_t cp, int32_t size, bool filled)
{
    char t[5] = "";
    if (cp > 0xFFFF) {
        t[0] = (char)(0xF0 | (cp >> 18));
        t[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
        t[2] = (char)(0x80 | ((cp >> 6) & 0x3F));
        t[3] = (char)(0x80 | (cp & 0x3F));
    } else if (cp) {
        t[0] = (char)(0xE0 | (cp >> 12));
        t[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        t[2] = (char)(0x80 | (cp & 0x3F));
    }
    lv_obj_t *l = lv_label_create(box);
    lv_label_set_text(l, t);
    lv_obj_set_style_text_font(l, hmi_icon_font(size, filled), 0);
    lv_obj_center(l);
    return l;
}

static void build(lv_obj_t *box, hmi_icon_t icon, int32_t size)
{
    const int base = (int)icon & 0xFF;
    if (base >= HMI_ICON_COUNT) {
        return;
    }
    const bool filled = (icon & HMI_ICON_FILLED) || always_filled(base);
    if (base == HMI_ICON_ERROR || base == HMI_ICON_OK_CIRCLE) { /* white disc under the cut-out mark */
        lv_obj_t *u = glyph(box, pick(s_circle[1], size), size * 9 / 10, true);
        lv_obj_set_style_text_color(u, HMI_C(HMI_WHITE), 0);
        lv_obj_set_style_text_color(box, HMI_C(base == HMI_ICON_ERROR ? HMI_CRITICAL : HMI_SUCCESS), 0);
    } else if (base == HMI_ICON_WARNING) { /* white disc behind the "!" of the triangle */
        lv_obj_t *u = lv_obj_create(box);
        lv_obj_remove_style_all(u);
        lv_obj_set_size(u, size * 10 / 24, size * 10 / 24);
        lv_obj_align(u, LV_ALIGN_TOP_MID, 0, size * 8 / 24);
        lv_obj_set_style_radius(u, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(u, HMI_C(HMI_WHITE), 0);
        lv_obj_set_style_bg_opa(u, LV_OPA_COVER, 0);
        lv_obj_set_style_text_color(box, HMI_C(HMI_CAUTION), 0);
    }
    glyph(box, pick(filled ? s_glyphs[base].f : s_glyphs[base].r, size), size, filled);
}

lv_obj_t *hmi_icon(lv_obj_t *parent, hmi_icon_t icon, int32_t size, uint32_t color)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_clickable(o, false);
    lv_obj_set_scrollable(o, false);
    lv_obj_set_size(o, size, size);
    lv_obj_set_user_data(o, (void *)(intptr_t)size);
    lv_obj_set_style_text_color(o, HMI_C(color), 0);
    build(o, icon, size);
    return o;
}

void hmi_icon_set_color(lv_obj_t *icon, uint32_t color)
{
    lv_obj_set_style_text_color(icon, HMI_C(color), 0); /* the glyph takes it; also invalidates */
}

void hmi_icon_set(lv_obj_t *icon, hmi_icon_t glyph_id)
{
    lv_obj_clean(icon);
    build(icon, glyph_id, (int32_t)(intptr_t)lv_obj_get_user_data(icon));
}
