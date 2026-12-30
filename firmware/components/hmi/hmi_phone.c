/*
 * The phone picture with its 12 arrows (hmi_internal.h: hmi_phone_t), on Home and on the Teaching page: the
 * upper left of the phone frame (hmi_phone_img), the names of the four keys beside them, and for each point a
 * numbered disc with an arrow to the place where the key is pressed (hmi_phone_keys: measured on the picture).
 *   - Home (user, 2026-12-27): grey not yet, green OK, red NG; the arrow of the point being pressed blinks in
 *     the accent colour;
 *   - Teaching: green taught, grey not yet, the point being taught in the accent colour; a tap selects one.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hmi_internal.h"

#define N_KEYS    INSPECT_KEYS
#define KEY_PTS   INSPECT_KEY_POINTS
#define N_POINTS  INSPECT_PHONE_POINTS
#define DISC      HMI_S(17) /* the number of a point at the tail of its arrow */
#define STEP      HMI_S(18) /* from one number to the next, at least ... */
#define STEP_MAX  HMI_S(22) /* ... and where the picture has the room */
#define KEY_GAP   HMI_S(4)  /* more between two keys */
#define PILL_H    HMI_S(17)

static uint32_t color_of(hmi_pt_t s)
{
    switch (s) {
    case HMI_PT_OFF: return HMI_STROKE;
    case HMI_PT_NOW:
    case HMI_PT_SEL: return HMI_ACCENT;
    case HMI_PT_OK: return HMI_SUCCESS;
    case HMI_PT_NG:
    case HMI_PT_FAILED: return HMI_CRITICAL;
    case HMI_PT_MEASURED: return HMI_TEXT_2;
    default: return HMI_RING;
    }
}

static bool lit(hmi_pt_t s)
{
    return s == HMI_PT_NOW || s == HMI_PT_SEL;
}

/* The arrows, one object: the number in a disc, a line that leaves it level, goes over to the height of its
 * place on the key and reaches it level, a head. The one being measured or taught: all of it in the accent
 * colour and thicker; blinked off, only its number in a ring. */
static void draw_cb(lv_event_t *e)
{
    static const char *const no[N_POINTS] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12"};
    const hmi_phone_t *ph = lv_event_get_user_data(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    lv_area_t o;
    lv_obj_get_coords(lv_event_get_current_target_obj(e), &o);
    const lv_font_t *font = hmi_font(HMI_S(11), HMI_SEMIBOLD);
    const int32_t r = DISC / 2, cx = o.x1 + ph->cx, tx = o.x1 + ph->tx;
    for (int pass = 0; pass < 2; pass++) { /* the lit one last, over the others */
        for (int i = 0; i < N_POINTS; i++) {
            const hmi_pt_t s = (hmi_pt_t)ph->state[i];
            const bool now = lit(s);
            if (now != (pass == 1)) {
                continue;
            }
            const uint32_t c = color_of(s);
            const bool off = s == HMI_PT_NOW && !ph->blink_on;
            const int32_t cy = o.y1 + ph->cy[i], ty = o.y1 + ph->ty[i];
            if (!off) {
                const int32_t head = now ? HMI_S(8) : HMI_S(6), half = now ? HMI_S(4) : HMI_S(3);
                const int32_t x1 = cx + r + HMI_S(4), x2 = tx - head - HMI_S(5);
                const int32_t p[4][2] = {{cx + r, cy}, {x1, cy}, {x2, ty}, {tx - head + 1, ty}};
                lv_draw_line_dsc_t l;
                lv_draw_line_dsc_init(&l);
                l.color = HMI_C(c);
                l.width = now ? HMI_S(3) : HMI_S(1);
                l.round_start = l.round_end = 1;
                for (int k = 0; k < 3; k++) {
                    l.p1 = (lv_point_precise_t){(lv_value_precise_t)p[k][0], (lv_value_precise_t)p[k][1]};
                    l.p2 = (lv_point_precise_t){(lv_value_precise_t)p[k + 1][0], (lv_value_precise_t)p[k + 1][1]};
                    l.round_end = k < 2; /* the head ends the last one */
                    lv_draw_line(layer, &l);
                }
                lv_draw_triangle_dsc_t t;
                lv_draw_triangle_dsc_init(&t);
                t.color = HMI_C(c);
                t.opa = LV_OPA_COVER;
                t.p[0] = (lv_point_precise_t){(lv_value_precise_t)tx, (lv_value_precise_t)ty};
                t.p[1] = (lv_point_precise_t){(lv_value_precise_t)(tx - head), (lv_value_precise_t)(ty - half)};
                t.p[2] = (lv_point_precise_t){(lv_value_precise_t)(tx - head), (lv_value_precise_t)(ty + half)};
                lv_draw_triangle(layer, &t);
            }
            const lv_area_t disc = {cx - r, cy - r, cx - r + DISC - 1, cy - r + DISC - 1};
            lv_draw_rect_dsc_t d;
            lv_draw_rect_dsc_init(&d);
            d.radius = LV_RADIUS_CIRCLE;
            d.bg_opa = LV_OPA_COVER;
            d.bg_color = HMI_C(off || s == HMI_PT_OFF ? HMI_WHITE : c);
            d.border_color = HMI_C(c);
            d.border_width = off || s == HMI_PT_OFF ? HMI_S(1) : 0;
            lv_draw_rect(layer, &d, &disc);
            lv_draw_label_dsc_t n;
            lv_draw_label_dsc_init(&n);
            n.font = font;
            n.text = no[i];
            n.text_static = 1;
            n.align = LV_TEXT_ALIGN_CENTER;
            n.color = HMI_C(off ? HMI_ACCENT : s == HMI_PT_OFF ? HMI_TEXT_OFF : HMI_WHITE);
            const int32_t lh = lv_font_get_line_height(font);
            const lv_area_t ta = {disc.x1, cy - lh / 2, disc.x2, cy - lh / 2 + lh};
            lv_draw_label(layer, &n, &ta);
        }
    }
}

/* Where the 12 arrows start and end, for a picture `h` px high whose keys lie at x `edge` */
static void place(hmi_phone_t *ph, int32_t h, int32_t edge)
{
    /* The numbers of a key in a row of three; the rows as near their keys as they go without touching */
    int32_t step = ph->tap ? (h - (N_KEYS - 1) * KEY_GAP) / N_POINTS : STEP;
    step = step < STEP ? STEP : step > STEP_MAX ? STEP_MAX : step;
    const float row = (float)(KEY_PTS * step), pitch = row + (float)KEY_GAP;
    float y[N_KEYS];
    for (int k = 0; k < N_KEYS; k++) {
        y[k] = (hmi_phone_keys[k].top + hmi_phone_keys[k].bottom) / 2.0f * (float)h;
    }
    y[N_KEYS - 1] = fminf(y[N_KEYS - 1], (float)h - row / 2.0f);
    for (int k = N_KEYS - 2; k >= 0; k--) {
        y[k] = fminf(y[k], y[k + 1] - pitch);
    }
    y[0] = fmaxf(y[0], row / 2.0f);
    for (int k = 1; k < N_KEYS; k++) {
        y[k] = fmaxf(y[k], y[k - 1] + pitch);
    }
    for (int i = 0; i < N_POINTS; i++) {
        const int k = i / KEY_PTS, p = i % KEY_PTS;
        const hmi_phone_key_t *key = &hmi_phone_keys[k];
        ph->cy[i] = (int16_t)lroundf(y[k] + (float)((p - 1) * step));
        /* three places along the key: 1/6, 1/2 and 5/6 of its length */
        ph->ty[i] = (int16_t)lroundf((key->top + (key->bottom - key->top) * ((float)p + 0.5f) / KEY_PTS) * (float)h);
    }
    ph->cx = (int16_t)(DISC / 2 + 1);
    ph->tx = (int16_t)(edge - HMI_S(3));
}

/* A tap left of the keys: the nearest number; on the phone: the middle point of the nearest key */
static void tap_cb(lv_event_t *e)
{
    hmi_phone_t *ph = lv_event_get_user_data(e);
    lv_indev_t *indev = lv_indev_active();
    if (indev == NULL || ph->tap == NULL) {
        return;
    }
    lv_point_t p;
    lv_area_t o;
    lv_indev_get_point(indev, &p);
    lv_obj_get_coords(ph->arrows, &o);
    const bool numbers = p.x <= o.x2;
    int best = -1, best_d = INT32_MAX;
    for (int i = numbers ? 0 : 1; i < N_POINTS; i += numbers ? 1 : KEY_PTS) {
        const int d = LV_ABS(p.y - o.y1 - (numbers ? ph->cy[i] : ph->ty[i]));
        if (d < best_d) {
            best = i;
            best_d = d;
        }
    }
    ph->tap(best, ph->user);
}

const char *hmi_point_title(int point, char *buf, size_t n)
{
    if (point < N_POINTS) {
        snprintf(buf, n, "Point %d · %s", point + 1, inspect_key_name(point / KEY_PTS));
    } else {
        snprintf(buf, n, "Point %d", point + 1);
    }
    return buf;
}

void hmi_phone_create(hmi_phone_t *ph, lv_obj_t *area, hmi_phone_tap_t tap, void *user)
{
    memset(ph, 0, sizeof(*ph));
    ph->tap = tap;
    ph->user = user;
    /* The picture at the right, as high as the room; made for the 720 px high display */
    const int32_t aw = lv_obj_get_width(area), ah = lv_obj_get_height(area);
    const int32_t w = hmi_phone_img.header.w, h = hmi_phone_img.header.h;
    const bool fits = h <= ah && h * 10 >= ah * 9;
    const int32_t sh = fits ? h : ah, sw = fits ? w : w * ah / h;
    const int32_t x0 = aw - sw, y0 = (ah - sh) / 2;
    lv_obj_t *img = lv_image_create(area);
    lv_image_set_src(img, &hmi_phone_img);
    if (!fits) {
        lv_obj_set_size(img, sw, sh);
        lv_image_set_inner_align(img, LV_IMAGE_ALIGN_STRETCH);
    }
    lv_obj_set_pos(img, x0, y0);
    lv_obj_set_clickable(img, false);

    const int32_t edge = x0 + (int32_t)lroundf(hmi_phone_edge * (float)sw);
    for (int k = 0; k < N_KEYS; k++) {
        const int32_t top = y0 + (int32_t)lroundf(hmi_phone_keys[k].top * (float)sh);
        const int32_t bottom = y0 + (int32_t)lroundf(hmi_phone_keys[k].bottom * (float)sh);
        lv_obj_t *b = hmi_box(area, -1, 0); /* the key: a few pixels on the picture, drawn clearly over it */
        lv_obj_set_pos(b, edge - HMI_S(2), top);
        lv_obj_set_size(b, HMI_S(4), bottom - top);
        lv_obj_set_style_radius(b, HMI_S(1), 0);
        lv_obj_set_style_bg_color(b, HMI_C(HMI_TEXT), 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
        /* its name on the phone beside it, as on the user's sketch */
        lv_obj_t *n = hmi_box(area, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_height(n, PILL_H);
        lv_obj_set_style_pad_hor(n, HMI_S(5), 0);
        lv_obj_set_flex_align(n, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_radius(n, HMI_S(4), 0);
        lv_obj_set_style_bg_opa(n, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(n, 1, 0);
        lv_obj_set_pos(n, edge + HMI_S(7), (top + bottom) / 2 - PILL_H / 2);
        ph->pill[k] = n;
        ph->pill_look[k] = -1; /* not drawn yet */
        ph->pill_text[k] = hmi_label(n, inspect_key_name(k), HMI_S(11), HMI_SEMIBOLD, HMI_TEXT);
    }
    ph->show_result = false;

    ph->arrows = hmi_box(area, -1, 0);
    lv_obj_set_pos(ph->arrows, 0, y0);
    lv_obj_set_size(ph->arrows, edge + 1, sh);
    place(ph, sh, edge);
    memset(ph->state, HMI_PT_OFF, sizeof(ph->state));
    lv_obj_add_event_cb(ph->arrows, draw_cb, LV_EVENT_DRAW_MAIN, ph);
    if (tap) {
        lv_obj_set_clickable(area, true);
        lv_obj_add_event_cb(area, tap_cb, LV_EVENT_CLICKED, ph);
    }
}

hmi_pt_t hmi_key_result(const uint8_t state[N_POINTS], int key)
{
    int ok = 0, on = 0;
    for (int i = key * KEY_PTS; i < (key + 1) * KEY_PTS; i++) {
        if (state[i] == HMI_PT_NG || state[i] == HMI_PT_FAILED) {
            return HMI_PT_NG;
        }
        ok += state[i] == HMI_PT_OK;
        on += state[i] != HMI_PT_OFF;
    }
    return ok > 0 && ok == on ? HMI_PT_OK : HMI_PT_NONE;
}

void hmi_phone_set(hmi_phone_t *ph, const uint8_t state[N_POINTS])
{
    const bool on = (lv_tick_get() / HMI_BLINK_MS) % 2 == 0;
    bool redraw = false;
    int now = -1;
    for (int i = 0; i < N_POINTS; i++) {
        redraw = redraw || state[i] != ph->state[i] || (state[i] == HMI_PT_NOW && on != ph->blink_on);
        ph->state[i] = state[i];
        now = lit((hmi_pt_t)state[i]) ? i : now;
    }
    ph->blink_on = on;
    if (redraw) {
        lv_obj_invalidate(ph->arrows);
    }
    const int key = now < 0 ? -1 : now / KEY_PTS;
    for (int k = 0; k < N_KEYS; k++) { /* the name of the key at work in the accent colour, else green or red */
        const hmi_pt_t res = ph->show_result ? hmi_key_result(state, k) : HMI_PT_NONE;
        const int look = k == key ? 1 : res == HMI_PT_OK ? 2 : res == HMI_PT_NG ? 3 : 0;
        if (look != ph->pill_look[k]) {
            ph->pill_look[k] = (int8_t)look;
            const uint32_t c = look == 1 ? HMI_ACCENT : look == 2 ? HMI_SUCCESS : HMI_CRITICAL;
            lv_obj_set_style_bg_color(ph->pill[k], HMI_C(look ? c : HMI_WHITE), 0);
            lv_obj_set_style_border_color(ph->pill[k], HMI_C(look ? c : HMI_STROKE), 0);
            lv_obj_set_style_text_color(ph->pill_text[k], HMI_C(look ? HMI_WHITE : HMI_TEXT), 0);
        }
    }
}
