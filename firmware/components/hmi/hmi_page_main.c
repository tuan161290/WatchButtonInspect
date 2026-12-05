/*
 * Main page of the watch button machine (replaces the demo Main page of EthercatHMI): state of the
 * inspection sequence, the force curve of three points, the live force, and the operator buttons
 * ORG (home), Reset, Start and Stop. The recipe (watch model) is picked from the header.
 *
 * Everything goes through components/inspect (inspect.h) and components/loadcell (loadcell.h);
 * the page only reads their state and starts runs. The title-bar state chip follows the sequence
 * on every page (hmi_inspect_tick(), called by the shell timer).
 *
 * 4" layout (user, 2026-11-26): a header line with the state, the live force and the recipe; three
 * charts side by side, force (gf) against the Impact position from the standby to End, drawn while
 * the cycle presses (inspect_curve(): pressing in the accent colour, releasing in grey), each with
 * its point, OK or NG and the force at the three check positions (2026-12-04: an upright bar on the
 * chart spans the allowed range at each position; a force out of range is red); a line for the last
 * message, the scanned QR code or the missing USB disk, and the counter; the four operator buttons along the bottom. The result of the last
 * cycle stands in the header until the next start. The charts show three enabled points at a time:
 * they follow the cycle, and a tap on one shows the next three. Dry run and Unload are left out for
 * now (console 'insp dry', 'insp goto load').
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "loadcell.h"
#include "result.h"

#define POLL_MS     200
#define N_CHARTS    3
#define BTN_H       68 /* bottom row */
#define DISC        36
#define MESSAGE_MS  6000 /* then the line shows the QR code or the missing disk again */
#define NONE        "\xE2\x80\x94"

typedef struct {
    lv_obj_t *name, *tag, *chart, *empty, *ymax, *x0, *x1;
    lv_obj_t *gate[INSPECT_CHECKS], *gf[INSPECT_CHECKS];
    lv_chart_series_t *press, *release;
    int point;      /* recipe index shown, -1: none */
    uint32_t seq;   /* curve drawn, 0: redraw */
    uint8_t verdict; /* drawn with this result: it colours the bars */
} chart_t;

static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR result_status_t s_res;
static EXT_RAM_BSS_ATTR inspect_curve_t s_curve;
static EXT_RAM_BSS_ATTR int32_t s_ys[INSPECT_CURVE_BINS];

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *recipe_label;
    lv_obj_t *state_disc, *state_play, *state_stop, *state_err;
    lv_obj_t *state_label, *step_label;
    lv_obj_t *force_name, *force_value;
    lv_obj_t *message, *info;
    lv_obj_t *start_btn;
    chart_t ch[N_CHARTS];
    uint32_t msg_at; /* when the last action wrote the message line, 0: long ago */
    int group;    /* which three enabled points the charts show */
    int followed; /* point the charts last jumped to */
    lv_timer_t *poll;
} s_m;

/* ---- State text ---- */

typedef struct {
    const char *title;
    hmi_status_t kind;
} state_t;

static bool all_homed(void)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (!s_v.ax[i].present || !s_v.ax[i].homed) {
            return false;
        }
    }
    return true;
}

static state_t state_of(void)
{
    const inspect_status_t *st = &s_v.seq;
    if (s_v.emergency) {
        return (state_t){"E-stop", HMI_STATUS_CRITICAL};
    }
    if (st->state == INSPECT_ST_ERROR) {
        return (state_t){"Error", HMI_STATUS_CRITICAL};
    }
    if (st->busy) {
        return (state_t){st->run == INSPECT_RUN_HOME ? "Homing" : "Running", HMI_STATUS_SUCCESS};
    }
    if (!s_v.bus_ok) {
        return (state_t){"No EtherCAT", HMI_STATUS_CAUTION};
    }
    if (!all_homed()) {
        return (state_t){"Not homed", HMI_STATUS_CAUTION};
    }
    if (st->verdict == INSPECT_V_OK) {
        return (state_t){"OK", HMI_STATUS_SUCCESS};
    }
    if (st->verdict == INSPECT_V_NG) {
        return (state_t){"NG", HMI_STATUS_CRITICAL};
    }
    return (state_t){"Ready", HMI_STATUS_NEUTRAL};
}

void hmi_inspect_tick(void)
{
    inspect_view(&s_v);
    const state_t s = state_of();
    hmi_shell_set_status(s.title, s.kind);
}

/* ---- Actions ---- */

static void show_result(inspect_err_t err, const char *why, const char *started)
{
    char t[128];
    if (err == INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "%s", started);
    } else {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), why && *why ? ": " : "", why ? why : "");
    }
    hmi_set_text(s_m.message, t);
    s_m.msg_at = lv_tick_get() | 1;
    lv_obj_set_style_text_color(s_m.message, HMI_C(err == INSPECT_ERR_NONE ? HMI_TEXT_2 : HMI_CRITICAL), 0);
}

static void run(uint8_t kind, int8_t point, const char *started)
{
    const inspect_request_t rq = {.run = kind, .point = point};
    const char *why = "";
    show_result(inspect_run(&rq, &why), why, started);
}

static void start_cb(lv_event_t *e)
{
    (void)e;
    run(INSPECT_RUN_CYCLE, -1, "Cycle started.");
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    inspect_stop();
    show_result(INSPECT_ERR_NONE, NULL, "Stopping: the axes halt, then Impact goes back to safe.");
}

static void home_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        run(INSPECT_RUN_HOME, -1, "Homing: Impact first, then X and A.");
    }
}

static void home_cb(lv_event_t *e)
{
    (void)e;
    hmi_confirm("Home all axes?",
                "The servos switch on. Impact homes first and goes to its safe position, then X and A home and "
                "go to the load position. Keep hands out of the machine.",
                "Home", false, home_confirm_cb, NULL);
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    inspect_reset();
    show_result(INSPECT_ERR_NONE, NULL, "Reset. Home again if an axis lost its home.");
}

static void recipe_pick_cb(int index, void *user)
{
    (void)user;
    const esp_err_t err = inspect_recipe_select((uint8_t)index);
    show_result(err == ESP_OK ? INSPECT_ERR_NONE : INSPECT_ERR_BUSY, NULL, "Recipe changed.");
    for (int k = 0; k < N_CHARTS; k++) {
        s_m.ch[k].seq = 0; /* redraw */
    }
}

static void recipe_cb(lv_event_t *e)
{
    (void)e;
    /* Slot names: the active one by its name, the others as "Model n" until opened. */
    static char opts[INSPECT_RECIPE_SLOTS * (INSPECT_NAME_LEN + 12)];
    size_t n = 0;
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    for (int i = 0; i < INSPECT_RECIPE_SLOTS; i++) {
        n += (size_t)snprintf(opts + n, sizeof(opts) - n, "%s%d  %s", i ? "\n" : "", i + 1,
                              i == s_v.slot ? s_r.name : "");
    }
    hmi_choice("Recipe (watch model)", opts, s_v.slot, recipe_pick_cb, NULL);
}

/* ---- Layout ---- */

static void build_header(lv_obj_t *row)
{
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_m.state_disc = hmi_box(row, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(s_m.state_disc, DISC, DISC);
    lv_obj_set_style_radius(s_m.state_disc, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(s_m.state_disc, LV_OPA_COVER, 0);
    lv_obj_set_flex_align(s_m.state_disc, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_m.state_play = hmi_icon(s_m.state_disc, HMI_ICON_PLAY, 18, HMI_SUCCESS);
    s_m.state_stop = hmi_icon(s_m.state_disc, HMI_ICON_STOP, 16, HMI_TEXT_2);
    s_m.state_err = hmi_icon(s_m.state_disc, HMI_ICON_ERROR, 24, HMI_CRITICAL);
    s_m.state_label = hmi_label(row, "", HMI_FS_LARGE, HMI_SEMIBOLD, HMI_TEXT);
    s_m.step_label = hmi_label(row, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_m.step_label, 0);
    lv_obj_set_flex_grow(s_m.step_label, 1);
    lv_label_set_long_mode(s_m.step_label, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.step_label, lv_font_get_line_height(hmi_font(HMI_FS_SMALL, HMI_REGULAR)));

    /* Live force; the reason stands in front of it when there is no reading */
    lv_obj_t *f = hmi_box(row, LV_FLEX_FLOW_ROW, 4);
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    s_m.force_name = hmi_label(f, "", HMI_FS_SMALL, HMI_REGULAR, HMI_CAUTION);
    lv_obj_set_style_pad_bottom(s_m.force_name, 4, 0);
    s_m.force_value = hmi_label(f, "", HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *unit = hmi_label(f, "gf", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_bottom(unit, 4, 0);

    lv_obj_t *recipe = hmi_control(row, LV_SIZE_CONTENT, HMI_HEADER_H);
    lv_obj_set_style_pad_left(recipe, 14, 0);
    lv_obj_set_style_pad_right(recipe, 12, 0);
    lv_obj_set_style_pad_column(recipe, 8, 0);
    s_m.recipe_label = hmi_label(recipe, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    hmi_icon(recipe, HMI_ICON_CHEVRON_DOWN, 20, HMI_TEXT);
    lv_obj_add_event_cb(recipe, recipe_cb, LV_EVENT_CLICKED, NULL);
}

static void next_group_cb(lv_event_t *e)
{
    (void)e;
    s_m.group++; /* update() wraps it */
}

static lv_obj_t *corner_label(lv_obj_t *parent, lv_align_t align)
{
    lv_obj_t *l = hmi_label(parent, "", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(l, align, 0, 0);
    return l;
}

static void build_chart(lv_obj_t *row, chart_t *c)
{
    lv_obj_t *card = hmi_card(row, 8, 10, 4);
    lv_obj_set_width(card, 0);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_clickable(card, true);
    lv_obj_add_event_cb(card, next_group_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->name = hmi_label(t, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_BODY, HMI_SEMIBOLD)));
    c->tag = hmi_tag(t, false);

    /* The chart, its scale in the corners: top-left the force range, along the bottom the positions */
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    c->chart = lv_chart_create(area);
    lv_obj_set_size(c->chart, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_pad_all(c->chart, 0, 0);
    lv_obj_set_style_pad_bottom(c->chart, 18, 0); /* room for the position labels */
    lv_obj_set_style_radius(c->chart, 0, 0);
    lv_obj_set_style_bg_opa(c->chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(c->chart, 0, 0);
    lv_obj_set_style_line_color(c->chart, lv_color_black(), 0);
    lv_obj_set_style_line_opa(c->chart, HMI_STROKE_OPA, 0);
    lv_obj_set_style_line_width(c->chart, 2, LV_PART_ITEMS);
    lv_obj_set_style_width(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_clickable(c->chart, false);
    lv_chart_set_type(c->chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(c->chart, INSPECT_CURVE_BINS);
    lv_chart_set_div_line_count(c->chart, 5, 5);
    c->release = lv_chart_add_series(c->chart, HMI_C(HMI_RING), LV_CHART_AXIS_PRIMARY_Y);
    c->press = lv_chart_add_series(c->chart, HMI_C(HMI_ACCENT), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_values(c->chart, c->release, LV_CHART_POINT_NONE);
    lv_chart_set_all_values(c->chart, c->press, LV_CHART_POINT_NONE);
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        c->gate[i] = hmi_box(area, -1, 0);
        lv_obj_set_style_bg_opa(c->gate[i], LV_OPA_60, 0);
        lv_obj_set_style_radius(c->gate[i], 2, 0);
        lv_obj_set_hidden(c->gate[i], true);
    }
    c->ymax = corner_label(area, LV_ALIGN_TOP_LEFT);
    c->x0 = corner_label(area, LV_ALIGN_BOTTOM_LEFT);
    c->x1 = corner_label(area, LV_ALIGN_BOTTOM_RIGHT);
    c->empty = hmi_label(area, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(c->empty, LV_ALIGN_CENTER, 0, -9);

    lv_obj_t *b = hmi_box(card, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(b, LV_PCT(100));
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    static const lv_text_align_t align[INSPECT_CHECKS] = {LV_TEXT_ALIGN_LEFT, LV_TEXT_ALIGN_CENTER, LV_TEXT_ALIGN_RIGHT};
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        c->gf[i] = hmi_label(b, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_width(c->gf[i], 0);
        lv_obj_set_flex_grow(c->gf[i], 1);
        lv_obj_set_style_text_align(c->gf[i], align[i], 0);
    }
    c->point = -2; /* set on the first update */
}

/* Bottom row: ORG and Reset as plain buttons, Start and Stop in fixed semantic colours. */
static lv_obj_t *bottom_button(lv_obj_t *row, const char *text, int icon, uint32_t bg, int grow, lv_event_cb_t cb)
{
    lv_obj_t *b;
    uint32_t fg = HMI_TEXT;
    if (bg) {
        b = hmi_filled_button(row, BTN_H, bg, 8);
        fg = HMI_WHITE;
    } else {
        b = hmi_control(row, 0, BTN_H);
    }
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, grow);
    lv_obj_set_style_pad_column(b, 10, 0);
    if (icon >= 0) {
        hmi_icon(b, (hmi_icon_t)icon, 24, fg);
    }
    hmi_label(b, text, HMI_FS_HEAD, HMI_SEMIBOLD, fg);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return b;
}

static void build_bottom(lv_obj_t *row)
{
    bottom_button(row, "ORG", HMI_ICON_HOME, 0, 2, home_cb);
    bottom_button(row, "Reset", -1, 0, 2, reset_cb);
    s_m.start_btn = bottom_button(row, "Start", HMI_ICON_PLAY, HMI_SUCCESS, 3, start_cb);
    bottom_button(row, "Stop", HMI_ICON_STOP, HMI_CRITICAL, 3, stop_cb);
}

/* ---- Update ---- */

/* Top of the force scale: the first step at or above v. */
static float nice_max(float v)
{
    static const float steps[] = {50, 100, 150, 200, 300, 400, 500, 750, 1000, 1500, 2000, 3000, 4000, 5000};
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        if (steps[i] >= v) {
            return steps[i];
        }
    }
    return 10000.0f;
}

/* The allowed range at each check position, on the chart of a pressed point. */
static void gates_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r, bool any, float ymax)
{
    lv_obj_update_layout(c->chart);
    const int32_t w = lv_obj_get_width(c->chart), h = lv_obj_get_height(c->chart) - 18 /* position labels */;
    const float span = s_curve.x1_mm - s_curve.x0_mm;
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        const inspect_check_t *k = &q->chk[i];
        const bool show = any && span > 0.0f && inspect_check_set(k);
        lv_obj_set_hidden(c->gate[i], !show);
        if (!show) {
            continue;
        }
        /* the axis runs from -0.05 ymax to ymax (chart_draw) */
        const float lo = fminf(k->min_gf, ymax), hi = fminf(k->max_gf, ymax);
        const int32_t y1 = (int32_t)lroundf((ymax - hi) / (1.05f * ymax) * (float)h);
        const int32_t y0 = (int32_t)lroundf((ymax - lo) / (1.05f * ymax) * (float)h);
        int32_t x = (int32_t)lroundf((k->at_mm - s_curve.x0_mm) / span * (float)w) - 3;
        x = x < 0 ? 0 : x > w - 6 ? w - 6 : x;
        lv_obj_set_pos(c->gate[i], x, y1);
        lv_obj_set_size(c->gate[i], 6, y0 - y1 < 4 ? 4 : y0 - y1);
        const uint32_t color = r->verdict == INSPECT_V_NONE ? HMI_TEXT_2 : r->chk_bad & (1u << i) ? HMI_CRITICAL : HMI_SUCCESS;
        lv_obj_set_style_bg_color(c->gate[i], HMI_C(color), 0);
    }
}

static void chart_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r)
{
    float top = 0.0f;
    bool any = false;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        if (!isnan(s_curve.press[b])) {
            top = fmaxf(top, s_curve.press[b]);
            any = true;
        }
        if (!isnan(s_curve.release[b])) {
            top = fmaxf(top, s_curve.release[b]);
        }
    }
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        top = fmaxf(top, q->chk[i].max_gf);
    }
    /* gf x 10 on the chart; a little room under 0 for the noise of the load cell */
    const float ymax = nice_max(top * 1.08f);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, (int32_t)lroundf(-ymax * 0.5f),
                            (int32_t)lroundf(ymax * 10.0f));
    for (int k = 0; k < 2; k++) {
        const float *src = k ? s_curve.release : s_curve.press;
        for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
            s_ys[b] = isnan(src[b]) ? LV_CHART_POINT_NONE : (int32_t)lroundf(src[b] * 10.0f);
        }
        lv_chart_set_series_values(c->chart, k ? c->release : c->press, s_ys, INSPECT_CURVE_BINS);
    }
    char t[24];
    snprintf(t, sizeof(t), "%.0f gf", (double)ymax);
    hmi_set_text(c->ymax, t);
    snprintf(t, sizeof(t), "%.2f", (double)s_curve.x0_mm);
    hmi_set_text(c->x0, any ? t : "");
    snprintf(t, sizeof(t), "%.2f mm", (double)s_curve.x1_mm);
    hmi_set_text(c->x1, any ? t : "");
    hmi_set_text(c->empty, any ? "" : "Waiting for the press");
    gates_draw(c, q, r, any, ymax);
}

static void chart_update(chart_t *c, int point)
{
    const inspect_status_t *st = &s_v.seq;
    char t[48];
    if (point != c->point) {
        c->point = point;
        c->seq = 0;
    }
    if (point < 0) {
        hmi_set_text(c->name, NONE);
        hmi_tag_set(c->tag, NONE, 0xEFEFEF, HMI_TEXT_2);
        lv_chart_set_all_values(c->chart, c->release, LV_CHART_POINT_NONE);
        lv_chart_set_all_values(c->chart, c->press, LV_CHART_POINT_NONE);
        hmi_set_text(c->empty, "No point");
        hmi_set_text(c->ymax, "");
        hmi_set_text(c->x0, "");
        hmi_set_text(c->x1, "");
        for (int i = 0; i < INSPECT_CHECKS; i++) {
            hmi_set_text(c->gf[i], "");
            lv_obj_set_hidden(c->gate[i], true);
        }
        return;
    }
    snprintf(t, sizeof(t), "%d  %s", point + 1, s_r.pt[point].name);
    hmi_set_text(c->name, t);
    const inspect_result_t *r = &st->res[point];
    const bool cur = st->busy && st->point == point;
    if (cur) {
        hmi_tag_set(c->tag, "Now", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG) {
        hmi_tag_set(c->tag, "NG", HMI_CRITICAL, HMI_WHITE);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_MEASURED) {
        hmi_tag_set(c->tag, "No limits", HMI_CAUTION_BG, HMI_CAUTION);
    } else if (r->status == INSPECT_RES_DONE) {
        hmi_tag_set(c->tag, "OK", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (r->status == INSPECT_RES_FAILED) {
        hmi_tag_set(c->tag, "Failed", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else {
        hmi_tag_set(c->tag, NONE, 0xEFEFEF, HMI_TEXT_2);
    }
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        const bool judged = r->verdict != INSPECT_V_NONE;
        const bool have = judged && (r->chk_have & (1u << i));
        snprintf(t, sizeof(t), fabsf(r->chk_gf[i]) < 99.95f ? "%.1f" : "%.0f", (double)r->chk_gf[i]);
        hmi_set_text(c->gf[i], have ? t : judged ? NONE : "");
        lv_obj_set_style_text_color(c->gf[i], HMI_C(judged && (r->chk_bad & (1u << i)) ? HMI_CRITICAL : HMI_TEXT), 0);
    }

    if (inspect_curve(point, &s_curve) && (s_curve.seq != c->seq || r->verdict != c->verdict)) {
        c->seq = s_curve.seq;
        c->verdict = r->verdict;
        chart_draw(c, &s_r.pt[point].press, r);
    }
}

static void update(void)
{
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    const inspect_status_t *st = &s_v.seq;
    const state_t s = state_of();
    hmi_shell_set_status(s.title, s.kind);
    hmi_set_text(s_m.recipe_label, s_r.name);

    const bool ng = strcmp(s.title, "NG") == 0, ok = strcmp(s.title, "OK") == 0;
    const bool err = st->state == INSPECT_ST_ERROR || ng;
    lv_obj_set_style_text_color(s_m.state_label, HMI_C(ng ? HMI_CRITICAL : ok ? HMI_SUCCESS : HMI_TEXT), 0);
    lv_obj_set_style_bg_color(s_m.state_disc, HMI_C(err ? HMI_CRITICAL_BG : st->busy ? HMI_SUCCESS_BG : 0xEFEFEF), 0);
    lv_obj_set_hidden(s_m.state_play, !st->busy);
    lv_obj_set_hidden(s_m.state_stop, st->busy || err);
    lv_obj_set_hidden(s_m.state_err, !err);

    char t[192];
    result_cfg_t cfg;
    result_status(&s_res);
    result_cfg_get(&cfg);
    const bool need_code = cfg.need_qr && s_res.qr[0] == '\0';
    hmi_set_text(s_m.state_label, s.title);
    if (s_v.emergency) {
        snprintf(t, sizeof(t), "Release the emergency stop, then press Reset");
    } else if (ng) {
        size_t n = 0;
        t[0] = '\0';
        for (int i = 0; i < s_r.n_points && n < sizeof(t) - 1; i++) {
            const inspect_result_t *r = &st->res[i];
            if (r->verdict == INSPECT_V_NG) {
                n += (size_t)snprintf(t + n, sizeof(t) - n, "%sP%d %s%s", n ? ", " : "", i + 1, s_r.pt[i].name,
                                      r->no_contact ? " (not touched)" : "");
            }
        }
    } else if (err) {
        if (st->point >= 0 && st->point < s_r.n_points) {
            snprintf(t, sizeof(t), "%s \xC2\xB7 P%d %s", inspect_err_text(st->error), st->point + 1,
                     s_r.pt[st->point].name);
        } else {
            snprintf(t, sizeof(t), "%s \xC2\xB7 press Reset", inspect_err_text(st->error));
        }
    } else if (st->busy && st->point >= 0 && st->point < s_r.n_points) {
        snprintf(t, sizeof(t), "P%d %s \xC2\xB7 %s%s", st->point + 1, s_r.pt[st->point].name,
                 inspect_state_text(st->state), st->press > 1 ? " (again)" : "");
    } else if (st->busy) {
        snprintf(t, sizeof(t), "%s \xC2\xB7 %s", inspect_run_text(st->run), inspect_state_text(st->state));
    } else if (!s_v.bus_ok) {
        snprintf(t, sizeof(t), "EtherCAT is not running");
    } else if (!all_homed()) {
        snprintf(t, sizeof(t), "Press ORG before the first cycle");
    } else if (st->verdict == INSPECT_V_MEASURED) {
        snprintf(t, sizeof(t), "Measured, not judged: set Limits in Teaching");
    } else {
        snprintf(t, sizeof(t), need_code ? "Scan the QR code" : s_v.no_watch ? "Load a watch" : "Press Start");
    }
    hmi_set_text(s_m.step_label, t);
    lv_obj_set_style_text_color(s_m.step_label, HMI_C(err ? HMI_CRITICAL : HMI_TEXT_2), 0);

    /* The charts: three enabled points in recipe order, those around the point being worked on */
    int n_on = 0, cur = -1;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i == st->point) {
            cur = n_on;
        }
        n_on += s_r.pt[i].enabled;
    }
    if (st->busy && st->point != s_m.followed && cur >= 0) {
        s_m.group = cur / N_CHARTS;
    }
    s_m.followed = st->busy ? st->point : -1;
    const int groups = n_on > N_CHARTS ? (n_on + N_CHARTS - 1) / N_CHARTS : 1;
    s_m.group %= groups;
    int k = 0, on = 0;
    for (int i = 0; i < s_r.n_points && k < N_CHARTS; i++) {
        if (s_r.pt[i].enabled && on++ >= s_m.group * N_CHARTS) {
            chart_update(&s_m.ch[k++], i);
        }
    }

    size_t len = 0;
    if (groups > 1) {
        len = (size_t)snprintf(t, sizeof(t), "Page %d of %d \xC2\xB7 ", s_m.group + 1, groups);
    }
    len += (size_t)snprintf(t + len, sizeof(t) - len, "OK %lu \xC2\xB7 NG %lu \xC2\xB7 Counter %lu",
                            (unsigned long)s_res.ok, (unsigned long)s_res.ng, (unsigned long)s_res.total);
    hmi_set_text(s_m.info, t);

    /* Message line: what a button said, for a moment; else the missing disk, else the QR code */
    if (s_m.msg_at && lv_tick_elaps(s_m.msg_at) > MESSAGE_MS) {
        s_m.msg_at = 0;
    }
    if (!s_m.msg_at) {
        const bool missing = result_disk_missing(&cfg, &s_res);
        if (missing) {
            snprintf(t, sizeof(t), "No USB disk (%lu not saved) \xC2\xB7 %s%s", (unsigned long)s_res.waiting,
                     s_res.qr[0] ? "QR " : "", s_res.qr[0] ? s_res.qr : need_code ? "Scan the QR code" : "No QR code");
        } else if (s_res.qr[0]) {
            snprintf(t, sizeof(t), "QR %s", s_res.qr);
        } else {
            snprintf(t, sizeof(t), "%s", need_code ? "Scan the QR code" : "");
        }
        hmi_set_text(s_m.message, t);
        lv_obj_set_style_text_color(s_m.message, HMI_C(missing ? HMI_CRITICAL : s_res.qr[0] ? HMI_TEXT : HMI_CAUTION), 0);
    }

    while (k < N_CHARTS) {
        chart_update(&s_m.ch[k++], -1);
    }

    loadcell_status_t lc;
    loadcell_status(&lc);
    if (s_v.force_ok) {
        snprintf(t, sizeof(t), "%.1f", (double)s_v.force_gf);
        hmi_set_text(s_m.force_value, t);
        hmi_set_text(s_m.force_name, lc.taring ? "Taring" : "");
    } else {
        hmi_set_text(s_m.force_value, NONE);
        hmi_set_text(s_m.force_name, !lc.found        ? "No ADS1220"
                                     : !lc.running    ? "No samples"
                                     : lc.saturated   ? "No signal"
                                     : !lc.calibrated ? "Not calibrated"
                                                      : "No reading");
    }
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    update();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_m.poll) {
        lv_timer_delete(s_m.poll);
    }
    memset(&s_m, 0, sizeof(s_m));
}

void hmi_page_main_create(lv_obj_t *page)
{
    memset(&s_m, 0, sizeof(s_m));
    s_m.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_m.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_m.root, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *header = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(header, LV_PCT(100), HMI_HEADER_H);
    build_header(header);

    lv_obj_t *charts = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(charts, LV_PCT(100));
    lv_obj_set_flex_grow(charts, 1);
    for (int k = 0; k < N_CHARTS; k++) {
        build_chart(charts, &s_m.ch[k]);
    }

    /* What the last button did (or why it was refused), and the cycle count */
    lv_obj_t *line = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(line, LV_PCT(100));
    lv_obj_set_style_pad_hor(line, 4, 0);
    s_m.message = hmi_label(line, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_m.message, 0);
    lv_obj_set_flex_grow(s_m.message, 1);
    lv_label_set_long_mode(s_m.message, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.message, lv_font_get_line_height(hmi_font(HMI_FS_SMALL, HMI_REGULAR)));
    s_m.info = hmi_label(line, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);

    lv_obj_t *bottom = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(bottom, LV_PCT(100), BTN_H);
    build_bottom(bottom);

    update();
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
