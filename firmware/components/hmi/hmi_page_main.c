/*
 * Main page of the watch button machine (replaces the demo Main page of EthercatHMI): state of the
 * inspection sequence, the force curve of three points, the live force, and the operator buttons
 * ORG (home), Reset, Start and Stop. The recipe (watch model) is picked from the header.
 *
 * Everything goes through components/inspect (inspect.h) and components/loadcell (loadcell.h);
 * the page only reads their state and starts runs. The title-bar state chip follows the sequence
 * on every page (hmi_inspect_tick(), called by the shell timer).
 *
 * Layout (user, 2026-12-14: canvas "Màn Home tối giản", the B + C mockup, the same as on the horizontal
 * machine; until then v3 of 2026-12-07/08 with a header row of the recipe and the counters), top to bottom:
 *   - top row: the InfoBar, then the counters OK (with the yield) and NG (with the total), large;
 *   - InfoBar: the state as Windows shows status. After a cycle the verdict, large (OK green, NG red,
 *     with the NG points and why); while running a progress ring with the point and the step; a
 *     caution (not homed, STOP on, ...) amber; ready white. Its second line the tact time (user,
 *     2026-12-06: counts while a cycle runs, then stays at the last cycle over all points that ended,
 *     inspect_status_t.tact_ms) or the step; the third what the last button did, the scanned QR
 *     code or the missing USB disk. On the right the live force;
 *   - left of the cards the watch seen from the top (hmi_watch_img), small, under the recipe (watch
 *     model) combo: a numbered dot on the key of each point (WATCH_MARKS: P1 the right side key,
 *     P2 the left one), green OK, red NG, grey not yet; the point being pressed blinks in blue;
 *   - a card per enabled point (user, 2026-12-09: as many cards as points), with its chart, force (gf)
 *     against the Impact position in mm past the taught Start (user, 2026-12-09; from 2026-12-07 until
 *     then against time): from shortly before the force reaches the point's Contact force in to the
 *     deepest the press goes, then the way back on to the right (view_of), drawn while the cycle
 *     presses (inspect_curve():
 *     pressing and standing at End in the accent colour, releasing in grey), each with its point and
 *     OK, NG or Now; the card of an NG point has a red stroke, the point being pressed an accent one;
 *   - the operator buttons ORG, Reset, Bypass sensor, Start and Stop, large (user, 2026-12-14, as on
 *     the horizontal machine; 2026-12-08: Start and Bypass sensor stay on the screen).
 * The result of the last cycle stands until the next start. The cards share the width equally, at most
 * three on the screen: more points are shown in pages of the same size (4 points: 2 and 2; 5: 3 and 2,
 * the cards keep their width), which follow the cycle, and a short tap on a card shows the next page.
 * Dry run and Unload are left out for now (console 'insp dry', 'insp goto load').
 *
 * Click and Linear (user, 2026-12-08, the customer's method; inspect_recipe.h; until then the force
 * was judged in zones): a Click point shows a dot at A (the top) and B (the bottom of the click) with
 * their force, and under the chart (A - B) / A, green below the point's limit, red otherwise; a long
 * press opens the details: the curve large with A and B, and Max A, Min B and the percent. A Linear
 * point is measured, not judged: "Measured" and its peak; its details give the peak, the travel past
 * the contact and the contact.
 *
 * Bypass sensor (user, 2026-12-06: the watches do not always reach the sensor yet): a button next to
 * Start that skips the watch sensor check. One tap lights it (amber) and it stays lit, also after a
 * restart, until tapped again; it is the setting "watch sensor needed" of the IO board (panel_cfg_t
 * use_watch, also 'mio watch' and the IO monitor), lit = not needed.
 *
 * Ready and homed (user, 2026-12-06): "Ready" is shown in green when a start would be taken - idle,
 * homed, no error, the IO board answering and STOP not pressed (as panel.c two_hand checks);
 * otherwise the state says what is missing ("STOP on", "No IO board", ...). A lamp on ORG is green
 * while all three axes are homed.
 *
 * Test (user, 2026-12-06, for teaching the points exactly): every chart, and its details, has a Test
 * button. It first says what is missing (e-stop, error, homing, servo, IO board, load cell, watch,
 * the point's settings); otherwise it asks, then runs a Test of that point (inspect_request_t.test):
 * the press as in a cycle, drawn live, then X and A stay on the point and the watch is released (fix
 * off; user, 2026-12-07, until then it stayed held); a
 * press that reaches the limit stops there. The chart then gives the contact against Start (or where
 * the limit was reached), and Set Start moves the point's Start to the contact (asks first); End moves
 * with it. A test is not counted and lights neither OK nor NG.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "loadcell.h"
#include "panel.h"
#include "result.h"

#define POLL_MS     200
#define N_CHARTS    3 /* cards on the screen at most; more points are shown in pages */
#define TOP_H       HMI_S(100) /* InfoBar, OK and NG (as on the horizontal machine) */
#define TILE_W      HMI_S(124) /* OK, NG */
#define BOTTOM_H    HMI_S(90)  /* the operator buttons */
#define SIDE_BTN_W  HMI_S(108) /* ORG, Reset, Bypass sensor; Start and Stop share the rest */
#define RECIPE_H    HMI_S(36)
#define BAR_ICON    HMI_S(48)
#define MESSAGE_MS  6000 /* then the line shows the QR code or the missing disk again */
#define NONE        "\xE2\x80\x94"
#define CHART_PAD_B HMI_S(15) /* under the plot: the position labels */
#define SMALL_BTN_H HMI_S(30) /* Test, Set Start on a card */
#define PIC_W       HMI_S(186) /* card of the watch picture */
#define MARK_D      HMI_S(22)  /* a point's dot on the picture */
#define BLINK_MS    400        /* the point being pressed: on, off */

/* Where the keys are on hmi_watch_img, as fractions of its width and height (user, 2026-12-14, marked on
 * the watch picture): P1 the side key on the right, P2 the side key on the left. Points after these
 * have no dot. */
static const struct {
    float x, y;
} WATCH_MARKS[] = {{0.893f, 0.499f}, {0.115f, 0.512f}};
#define N_MARKS (int)(sizeof(WATCH_MARKS) / sizeof(WATCH_MARKS[0]))

typedef struct {
    lv_obj_t *card, *num; /* small charts only: the card (its stroke) and "P1" */
    int8_t look;          /* card_look() drawn: 0 plain, 1 pressed now, 2 NG; -1 none yet */
    int8_t shown;         /* small charts: card shown 1, hidden 0, -1 not yet */
    lv_obj_t *name, *tag, *chart, *empty, *ymax;
    lv_obj_t *x0, *x1, *x2;            /* under the plot: the position at the left, the middle, the right */
    lv_obj_t *mark[2], *mark_label[2]; /* Click: a dot at A (the top) and B (the bottom of the click) */
    lv_obj_t *sum;                     /* small chart: the click ratio, the peak, or why NG */
    lv_obj_t *test_btn, *set_btn;      /* Test this point; Set Start to the contact of a test */
    lv_obj_t *set_label;               /* "Set Start -0.246": the shift it makes */
    bool big;
    lv_chart_series_t *press, *release;
    int point;      /* recipe index shown, -1: none */
    uint32_t seq;   /* curve drawn, 0: redraw */
    uint8_t verdict; /* drawn with this result: it colours the bars */
} chart_t;

static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR result_status_t s_res;
static EXT_RAM_BSS_ATTR inspect_curve_t s_curve;
/* The two series of a chart being drawn (the way in, the way back): position um, force gf x 10 */
static EXT_RAM_BSS_ATTR int32_t s_xs[2][INSPECT_CURVE_BINS + 1], s_ys[2][INSPECT_CURVE_BINS + 1];

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *recipe_btn, *recipe_label, *recipe_icon;
    lv_obj_t *ok_value, *ng_value, *yield_value, *total_value, *pages; /* counters; "Points 1-3 of 5" */
    lv_obj_t *mark[N_MARKS];      /* the dots on the watch picture */
    uint32_t mark_color[N_MARKS]; /* drawn, 0: not yet */
    lv_obj_t *bar, *bar_icon, *bar_ring;    /* InfoBar: status icon or progress ring */
    lv_obj_t *big, *big_div;                /* the verdict, large, and the line after it */
    lv_obj_t *line1, *step_label, *message; /* its three lines */
    lv_obj_t *force_name, *force_value;
    int8_t bar_shown; /* bar_kind_t drawn, -1: none yet */
    int16_t bar_glyph; /* status icon drawn, -1: none yet */
    uint32_t bar_color;
    lv_obj_t *start_btn, *start_icon, *start_label;
    lv_obj_t *bypass_btn, *bypass_icon, *bypass_label;
    int8_t bypass_shown; /* what bypass_btn shows: 1 lit, 0 not, -1 not drawn yet */
    lv_obj_t *org_btn, *org_label, *org_icon, *homed_dot;
    int8_t homed_shown;  /* the same for the homed dot on ORG */
    int8_t busy_shown;   /* Start, ORG and the recipe shown as unavailable while a run is busy */
    lv_obj_t *charts; /* the row of the cards: a grid of one column per card */
    int8_t cols;      /* columns of that grid, 0: not set yet */
    chart_t ch[N_CHARTS];
    uint32_t msg_at; /* when the last action wrote the message line, 0: long ago */
    int group;    /* which page of enabled points the cards show */
    int followed; /* point the charts last jumped to */
    lv_timer_t *poll;
} s_m;

/* Details of one point (long press on its chart): the curve large, and three values under it (Click:
 * Max A, Min B, (A - B) / A; Linear: peak, travel, contact). */
#define DT_CELLS 3

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *ov; /* NULL: closed */
    int point;
    chart_t ch;
    lv_obj_t *cell[DT_CELLS], *head[DT_CELLS], *val[DT_CELLS], *lim[DT_CELLS];
    lv_obj_t *note;
} s_dt;

static void details_open(int point);
static void details_update(void);
static void details_close(void);

/* ---- State text ---- */

typedef struct {
    const char *title;
    hmi_status_t kind;
} state_t;

static panel_status_t s_pst; /* buttons of the panel, read by state_of() */
static inspect_machine_t s_mc; /* machine setup, read by update() */
static int s_test_point = -1;  /* point of the last Test started here (kept when the page is rebuilt) */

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
    /* What also stops the START buttons (panel.c two_hand) */
    panel_status(&s_pst);
    if (!s_pst.link_ok) {
        return (state_t){"No IO board", HMI_STATUS_CAUTION};
    }
    if (s_pst.active[PANEL_IN_STOP]) {
        return (state_t){"STOP on", HMI_STATUS_CAUTION};
    }
    if (st->verdict == INSPECT_V_OK && !st->test) {
        return (state_t){"OK", HMI_STATUS_SUCCESS};
    }
    if (st->verdict == INSPECT_V_NG && !st->test) {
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

static void show_text(const char *t, bool error)
{
    hmi_set_text(s_m.message, t);
    s_m.msg_at = lv_tick_get() | 1;
    lv_obj_set_style_text_color(s_m.message, HMI_C(error ? HMI_CRITICAL : HMI_TEXT_2), 0);
}

static void show_result(inspect_err_t err, const char *why, const char *started)
{
    char t[128];
    if (err == INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "%s", started);
    } else {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), why && *why ? ": " : "", why ? why : "");
    }
    show_text(t, err != INSPECT_ERR_NONE);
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
    show_result(INSPECT_ERR_NONE, NULL, "Stopping: the axes halt, then Impact backs off to Ready.");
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
                "The servos switch on. Impact homes first and backs off to Ready, then X and A home and go to "
                "Ready. Keep hands out of the machine.",
                "Home", false, home_confirm_cb, NULL);
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    /* inspect_reset() does nothing then: say so (review, 2026-12-13) */
    inspect_view(&s_v);
    if (s_v.emergency) {
        show_text("Reset refused: release the emergency stop first.", true);
    } else if (s_v.seq.busy) {
        show_text("Reset refused: a run is in progress. Press Stop first.", true);
    } else {
        inspect_reset();
        show_result(INSPECT_ERR_NONE, NULL, "Reset. Home again if an axis lost its home.");
    }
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

/* OK or NG, large, in a card of its own; under it the yield or the total (as on the horizontal machine) */
static void tile(lv_obj_t *row, const char *caption, uint32_t color, lv_obj_t **value, lv_obj_t **under)
{
    lv_obj_t *t = hmi_card(row, HMI_S(6), HMI_S(14), 0);
    lv_obj_set_size(t, TILE_W, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    hmi_label(t, caption, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    *value = hmi_label(t, "", HMI_S(40), HMI_SEMIBOLD, color);
    *under = hmi_label(t, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
}

/* The watch picture under the recipe combo, left of the cards; a numbered dot on the key of each point */
static void build_picture(lv_obj_t *row)
{
    lv_obj_t *card = hmi_card(row, HMI_S(8), HMI_S(8), HMI_S(6));
    lv_obj_set_size(card, PIC_W, LV_PCT(100));

    s_m.recipe_btn = hmi_control(card, LV_PCT(100), RECIPE_H);
    lv_obj_set_style_pad_left(s_m.recipe_btn, HMI_S(10), 0);
    lv_obj_set_style_pad_right(s_m.recipe_btn, HMI_S(8), 0);
    lv_obj_set_style_pad_column(s_m.recipe_btn, HMI_S(6), 0);
    s_m.recipe_label = hmi_label(s_m.recipe_btn, "", HMI_FS_CAPTION + HMI_S(1), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_m.recipe_label, 0);
    lv_obj_set_flex_grow(s_m.recipe_label, 1);
    lv_label_set_long_mode(s_m.recipe_label, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.recipe_label, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION + HMI_S(1), HMI_SEMIBOLD)));
    s_m.recipe_icon = hmi_icon(s_m.recipe_btn, HMI_ICON_CHEVRON_DOWN, HMI_S(14), HMI_TEXT_2);
    lv_obj_add_event_cb(s_m.recipe_btn, recipe_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    lv_obj_t *pic = hmi_box(area, -1, 0);
    const int32_t w = hmi_watch_img.header.w, h = hmi_watch_img.header.h;
    lv_obj_set_size(pic, w, h);
    lv_obj_align(pic, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_overflow_visible(pic, true);
    lv_obj_set_overflow_visible(area, true);
    lv_image_set_src(lv_image_create(pic), &hmi_watch_img);
    for (int i = 0; i < N_MARKS; i++) {
        lv_obj_t *m = hmi_box(pic, -1, 0);
        lv_obj_set_size(m, MARK_D, MARK_D);
        lv_obj_set_pos(m, (int32_t)lroundf(WATCH_MARKS[i].x * (float)w) - MARK_D / 2,
                       (int32_t)lroundf(WATCH_MARKS[i].y * (float)h) - MARK_D / 2);
        lv_obj_set_style_radius(m, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(m, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(m, HMI_C(HMI_WHITE), 0);
        lv_obj_set_style_border_width(m, HMI_S(2), 0);
        char t[4];
        snprintf(t, sizeof(t), "%d", i + 1);
        lv_obj_center(hmi_label(m, t, HMI_S(13), HMI_SEMIBOLD, HMI_WHITE));
        s_m.mark[i] = m;
        lv_obj_set_hidden(m, true);
    }
    s_m.pages = hmi_label(area, "", HMI_S(13), HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(s_m.pages, LV_ALIGN_BOTTOM_RIGHT, 0, 0);
}

/* The dot of each point on the picture: its result (as the tag of its card); the point being pressed
 * blinks */
static void marks_update(void)
{
    const inspect_status_t *st = &s_v.seq;
    const bool on = (lv_tick_get() / BLINK_MS) % 2 == 0;
    for (int i = 0; i < N_MARKS; i++) {
        if (!s_m.mark[i]) {
            continue;
        }
        const bool shown = i < s_r.n_points && s_r.pt[i].enabled;
        lv_obj_set_hidden(s_m.mark[i], !shown);
        if (!shown) {
            continue;
        }
        const inspect_result_t *r = &st->res[i];
        const bool cur = st->busy && st->point == i;
        uint32_t c = HMI_RING; /* not pressed yet */
        if (cur) {
            c = HMI_ACCENT;
        } else if (r->status == INSPECT_RES_FAILED ||
                   (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG)) {
            c = HMI_CRITICAL;
        } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_MEASURED) {
            c = HMI_TEXT_2; /* Linear: measured, not judged */
        } else if (r->status == INSPECT_RES_DONE) {
            c = HMI_SUCCESS;
        }
        if (s_m.mark_color[i] != c + 1) {
            s_m.mark_color[i] = c + 1;
            lv_obj_set_style_bg_color(s_m.mark[i], HMI_C(c), 0);
        }
        lv_obj_set_style_opa(s_m.mark[i], cur && !on ? LV_OPA_20 : LV_OPA_COVER, 0);
    }
}

/* InfoBar: status icon (or progress ring), the verdict large, three lines, the live force */
static void build_bar(lv_obj_t *row)
{
    s_m.bar = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(14));
    lv_obj_set_size(s_m.bar, 0, LV_PCT(100));
    lv_obj_set_flex_grow(s_m.bar, 1);
    lv_obj_set_style_radius(s_m.bar, HMI_S(8), 0);
    lv_obj_set_style_border_width(s_m.bar, 1, 0);
    lv_obj_set_style_bg_opa(s_m.bar, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_left(s_m.bar, HMI_S(16), 0);
    lv_obj_set_style_pad_right(s_m.bar, HMI_S(16), 0);
    lv_obj_set_flex_align(s_m.bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *ib = hmi_box(s_m.bar, -1, 0);
    lv_obj_set_size(ib, BAR_ICON, BAR_ICON);
    s_m.bar_icon = hmi_icon(ib, HMI_ICON_INFO, BAR_ICON, HMI_TEXT_2);
    s_m.bar_ring = lv_arc_create(ib);
    lv_obj_set_size(s_m.bar_ring, BAR_ICON - HMI_S(4), BAR_ICON - HMI_S(4));
    lv_obj_center(s_m.bar_ring);
    lv_obj_set_clickable(s_m.bar_ring, false);
    lv_arc_set_bg_angles(s_m.bar_ring, 0, 360);
    lv_arc_set_rotation(s_m.bar_ring, 270);
    lv_arc_set_range(s_m.bar_ring, 0, 100);
    lv_obj_set_style_arc_width(s_m.bar_ring, HMI_S(4), LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_m.bar_ring, HMI_C(0xC7DDF4), LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_m.bar_ring, HMI_S(4), LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_m.bar_ring, HMI_C(HMI_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(s_m.bar_ring, true, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s_m.bar_ring, LV_OPA_TRANSP, LV_PART_KNOB); /* a display, not a slider */
    lv_obj_set_style_pad_all(s_m.bar_ring, 0, LV_PART_KNOB);
    lv_obj_set_hidden(s_m.bar_ring, true);

    s_m.big = hmi_label(s_m.bar, "", HMI_S(44), HMI_SEMIBOLD, HMI_CRITICAL);
    s_m.big_div = hmi_box(s_m.bar, -1, 0);
    lv_obj_set_size(s_m.big_div, 1, HMI_S(56));
    lv_obj_set_style_bg_opa(s_m.big_div, LV_OPA_COVER, 0);

    lv_obj_t *lines = hmi_box(s_m.bar, LV_FLEX_FLOW_COLUMN, 1);
    lv_obj_set_width(lines, 0);
    lv_obj_set_flex_grow(lines, 1);
    lv_obj_t **l[] = {&s_m.line1, &s_m.step_label, &s_m.message};
    const int px[] = {HMI_FS_STRONG + 1, HMI_FS_TEXT, HMI_FS_TEXT};
    for (int i = 0; i < 3; i++) {
        *l[i] = hmi_label(lines, "", px[i], i == 0 ? HMI_SEMIBOLD : HMI_REGULAR, i == 1 ? HMI_TEXT_2 : HMI_TEXT);
        lv_obj_set_width(*l[i], LV_PCT(100));
        lv_label_set_long_mode(*l[i], LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(*l[i], lv_font_get_line_height(hmi_font(px[i], i == 0 ? HMI_SEMIBOLD : HMI_REGULAR)));
    }

    /* Live force; the reason in its place when there is no reading */
    lv_obj_t *f = hmi_box(s_m.bar, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    s_m.force_name = hmi_label(f, "Live force", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *v = hmi_box(f, LV_FLEX_FLOW_ROW, HMI_S(4));
    lv_obj_set_flex_align(v, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    s_m.force_value = hmi_label(v, "", HMI_S(30), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *unit = hmi_label(v, "gf", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_bottom(unit, HMI_S(6), 0);
}

static void next_group_cb(lv_event_t *e)
{
    (void)e;
    s_m.group++; /* update() wraps it */
}

/* Long press on a chart: the details of its point (a short tap shows the next page of points) */
static void chart_hold_cb(lv_event_t *e)
{
    const chart_t *c = lv_event_get_user_data(e);
    if (c->point >= 0) {
        details_open(c->point);
    }
}

/* ---- Test of one point, Set Start ---- */

/* Impact units per mm (0 if the axis has no mm scale) */
static double impact_upmm(void)
{
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    return upp;
}

/* The contact of a point's last press against its Start as taught now, mm, + = deeper */
static float contact_now_mm(int p, const inspect_result_t *r)
{
    const double upp = impact_upmm();
    if (!(upp > 0.0)) {
        return r->contact_mm;
    }
    return (float)((double)((int64_t)r->contact_pos - s_r.pt[p].pos[INSPECT_AX_IMPACT]) * (s_mc.impact_dir < 0 ? -1 : 1) /
                   upp);
}

/* What keeps a Test of point p from starting, or NULL */
static const char *test_blocked(int p)
{
    const inspect_status_t *st = &s_v.seq;
    panel_status(&s_pst);
    if (s_v.emergency) {
        return "The emergency stop is pressed: release it, then press Reset.";
    }
    if (st->busy) {
        return "A run is in progress: wait for it to end, or press Stop.";
    }
    if (st->state == INSPECT_ST_ERROR) {
        return "An error waits: press Reset first.";
    }
    if (!s_v.bus_ok) {
        return "EtherCAT is not running.";
    }
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (!s_v.ax[i].present || !s_v.ax[i].homed) {
            return "Not every axis is homed: press ORG first.";
        }
        if (s_v.ax[i].fault) {
            return "A drive is in fault: press Reset, then ORG.";
        }
        if (!s_v.ax[i].enabled) {
            return "A servo is off: press ORG, or All on on the Jog page.";
        }
    }
    if (!s_pst.link_ok) {
        return "The IO board does not answer: the watch cannot be held.";
    }
    if (s_pst.active[PANEL_IN_STOP]) {
        return "STOP is on (IN10): release it, or check its wire. While it is on it could not stop the test.";
    }
    if (!s_v.force_ok) {
        return "No load cell reading.";
    }
    if (s_v.no_watch) {
        return "No watch in the fixture: load one, or tap Bypass sensor.";
    }
    inspect_machine_get(&s_mc);
    return inspect_recipe_check(&s_r, &s_mc, p, NULL);
}

static void test_go_cb(bool ok, void *user)
{
    if (!ok) {
        return;
    }
    const int p = (int)(intptr_t)user;
    const inspect_request_t rq = {.run = INSPECT_RUN_CYCLE, .point = (int8_t)p, .test = true};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    char t[128];
    if (err != INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), why && *why ? ": " : "", why ? why : "");
        hmi_confirm("Test not started", t, "OK", false, NULL, NULL);
        return;
    }
    s_test_point = p;
    snprintf(t, sizeof(t), "Test P%d %s: X and A to the point, then the press.", p + 1, s_r.pt[p].name);
    show_result(INSPECT_ERR_NONE, NULL, t);
}

static void test_cb(lv_event_t *e)
{
    const chart_t *c = lv_event_get_user_data(e);
    const int p = c->point;
    if (p < 0 || p >= s_r.n_points) {
        return;
    }
    char title[48], t[256];
    snprintf(title, sizeof(title), "Test P%d %s?", p + 1, s_r.pt[p].name);
    const char *why = test_blocked(p);
    if (why) {
        snprintf(title, sizeof(title), "Cannot test P%d", p + 1);
        hmi_confirm(title, why, "OK", false, NULL, NULL);
        return;
    }
    const inspect_press_t *q = &s_r.pt[p].press;
    snprintf(t, sizeof(t),
             "X and A go to the point and the watch is held. Impact presses %s %.3f mm past the contact at "
             "%.2f mm/s, and stops at %.0f gf at most; then the watch is released. Keep hands out of the machine.",
             q->mode == INSPECT_MODE_CLICK ? "through the click, at most" : "on", (double)q->stroke_mm,
             (double)q->press_mm_s, (double)q->limit_gf);
    hmi_confirm(title, t, "Test", false, test_go_cb, (void *)(intptr_t)p);
}

/* Set Start is offered after a Test whose press found the contact somewhere else than Start */
static bool can_set_start(int p)
{
    const inspect_status_t *st = &s_v.seq;
    if (p < 0 || p >= s_r.n_points || st->busy || !st->test) {
        return false;
    }
    const inspect_result_t *r = &st->res[p];
    return r->status == INSPECT_RES_DONE && !r->no_contact && r->contact_pos != s_r.pt[p].pos[INSPECT_AX_IMPACT];
}

static void set_go_cb(bool ok, void *user)
{
    if (!ok) {
        return;
    }
    const int p = (int)(intptr_t)user;
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    if (!can_set_start(p)) {
        show_result(INSPECT_ERR_NONE, NULL, "Start not changed: test the point again.");
        return;
    }
    s_r.pt[p].pos[INSPECT_AX_IMPACT] = s_v.seq.res[p].contact_pos;
    inspect_machine_get(&s_mc);
    const char *why = inspect_recipe_check(&s_r, &s_mc, p, NULL);
    if (why) {
        hmi_confirm("Start not changed", why, "OK", false, NULL, NULL);
    } else if (inspect_recipe_put(&s_r) != ESP_OK) {
        hmi_confirm("Start not changed", "Not saved: the settings store is full.", "OK", false, NULL, NULL);
    } else {
        char t[96];
        snprintf(t, sizeof(t), "P%d Start moved to the contact. Test again to check.", p + 1);
        show_result(INSPECT_ERR_NONE, NULL, t);
    }
    inspect_recipe_get(&s_r);
}

static void set_cb(lv_event_t *e)
{
    const chart_t *c = lv_event_get_user_data(e);
    const int p = c->point;
    if (!can_set_start(p)) {
        return;
    }
    const inspect_result_t *r = &s_v.seq.res[p];
    const double upp = impact_upmm();
    char title[48], t[192];
    snprintf(title, sizeof(title), "Start of P%d to the contact?", p + 1);
    snprintf(t, sizeof(t),
             "Start of P%d %s: %.3f to %.3f mm (%+.3f mm). End moves with it, the press stays %.3f mm. Test again "
             "afterwards.",
             p + 1, s_r.pt[p].name, upp > 0.0 ? s_r.pt[p].pos[INSPECT_AX_IMPACT] / upp : 0.0,
             upp > 0.0 ? r->contact_pos / upp : 0.0, (double)contact_now_mm(p, r), (double)s_r.pt[p].press.stroke_mm);
    hmi_confirm(title, t, "Set Start", false, set_go_cb, (void *)(intptr_t)p);
}

static lv_obj_t *small_button(lv_obj_t *parent, const char *text, int32_t h, lv_event_cb_t cb, chart_t *c)
{
    lv_obj_t *b = hmi_control(parent, LV_SIZE_CONTENT, h);
    lv_obj_set_style_pad_hor(b, HMI_S(10), 0); /* the name of the point keeps its room */
    hmi_label(b, text, h < HMI_BTN_H ? HMI_FS_TEXT - 1 : HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, c);
    return b;
}

static lv_obj_t *corner_label(lv_obj_t *parent, lv_align_t align)
{
    lv_obj_t *l = hmi_label(parent, "", HMI_S(13), HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(l, align, 0, 0);
    return l;
}

/* The chart of a point, growing to fill its card: force against the Impact position, the way in on the
 * left half, the way back on the right (view_of; a scatter chart); the scale in the corners: top-left
 * the force range, along the bottom the position in mm past the taught Start (left, the turn, right). A
 * Click point gets a dot at A and B. */
static void chart_body(lv_obj_t *card, chart_t *c, bool big)
{
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    c->big = big;
    c->chart = lv_chart_create(area);
    lv_obj_set_size(c->chart, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_pad_all(c->chart, 0, 0);
    lv_obj_set_style_pad_bottom(c->chart, CHART_PAD_B, 0); /* room for the position labels */
    lv_obj_set_style_radius(c->chart, 0, 0);
    lv_obj_set_style_bg_opa(c->chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(c->chart, 0, 0);
    lv_obj_set_style_line_color(c->chart, HMI_C(HMI_SUBTLE), 0); /* solid: a blended black goes pink */
    lv_obj_set_style_line_opa(c->chart, LV_OPA_COVER, 0);
    lv_obj_set_style_line_width(c->chart, big ? HMI_S(3) : HMI_S(2), LV_PART_ITEMS);
    lv_obj_set_style_width(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_clickable(c->chart, false);
    lv_chart_set_type(c->chart, LV_CHART_TYPE_SCATTER);
    lv_chart_set_point_count(c->chart, INSPECT_CURVE_BINS);
    lv_chart_set_div_line_count(c->chart, 5, 3); /* force lines, and the turn in the middle (the labels give the position) */
    c->release = lv_chart_add_series(c->chart, HMI_C(HMI_RING), LV_CHART_AXIS_PRIMARY_Y);
    c->press = lv_chart_add_series(c->chart, HMI_C(HMI_ACCENT), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_values(c->chart, c->release, LV_CHART_POINT_NONE);
    lv_chart_set_all_values(c->chart, c->press, LV_CHART_POINT_NONE);
    for (int i = 0; i < 2; i++) {
        const int32_t d = big ? HMI_S(11) : HMI_S(9);
        c->mark[i] = hmi_box(area, -1, 0);
        lv_obj_set_size(c->mark[i], d, d);
        lv_obj_set_style_radius(c->mark[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(c->mark[i], LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(c->mark[i], lv_color_white(), 0);
        lv_obj_set_style_border_width(c->mark[i], HMI_S(2), 0);
        lv_obj_set_hidden(c->mark[i], true);
        c->mark_label[i] = hmi_label(area, "", big ? HMI_FS_CAPTION : HMI_S(13), HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_hidden(c->mark_label[i], true);
    }
    c->ymax = corner_label(area, LV_ALIGN_TOP_LEFT);
    c->x0 = corner_label(area, LV_ALIGN_BOTTOM_LEFT);
    c->x1 = corner_label(area, LV_ALIGN_BOTTOM_MID);
    c->x2 = corner_label(area, LV_ALIGN_BOTTOM_RIGHT);
    c->empty = hmi_label(area, "", big ? HMI_FS_TEXT : HMI_FS_TEXT - 1, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(c->empty, LV_ALIGN_CENTER, 0, -CHART_PAD_B / 2);
    c->point = -2; /* set on the first update */
}

/* The card of a point in column `col` of the cards' grid */
static void build_chart(lv_obj_t *row, chart_t *c, int col)
{
    lv_obj_t *card = hmi_card(row, HMI_S(10), HMI_S(12), HMI_S(6));
    c->card = card;
    c->look = -1;
    c->shown = -1;
    lv_obj_set_grid_cell(card, LV_GRID_ALIGN_STRETCH, col, 1, LV_GRID_ALIGN_STRETCH, 0, 1);
    lv_obj_set_clickable(card, true);
    lv_obj_add_event_cb(card, next_group_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(card, chart_hold_cb, LV_EVENT_LONG_PRESSED, c);

    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->num = hmi_label(t, "", HMI_FS_TEXT - 1, HMI_SEMIBOLD, HMI_TEXT_2);
    c->name = hmi_label(t, "", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_STRONG, HMI_SEMIBOLD)));
    c->tag = hmi_badge(t);

    chart_body(card, c, false);

    lv_obj_t *srow = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(srow, LV_PCT(100));
    lv_obj_set_flex_align(srow, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    /* two lines: the cards are narrow beside the watch picture (as on the horizontal machine) */
    c->sum = hmi_label(srow, "", HMI_FS_CAPTION + HMI_S(1), HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_set_width(c->sum, 0);
    lv_obj_set_flex_grow(c->sum, 1);
    lv_label_set_long_mode(c->sum, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->sum, 2 * lv_font_get_line_height(hmi_font(HMI_FS_CAPTION + HMI_S(1), HMI_SEMIBOLD)));
    c->set_btn = small_button(srow, "Set Start", SMALL_BTN_H, set_cb, c);
    c->set_label = lv_obj_get_child(c->set_btn, 0);
    lv_obj_set_flex_grow(c->set_btn, 1); /* in place of the summary */
    hmi_show(c->set_btn, false);
    c->test_btn = small_button(srow, "Test", SMALL_BTN_H, test_cb, c);
    lv_obj_set_style_pad_hor(c->test_btn, HMI_S(14), 0);
}

/* Bottom row: a white button, its icon over its label (two lines if need be) */
static lv_obj_t *plain_button(lv_obj_t *row, const char *text, hmi_icon_t icon, lv_event_cb_t cb, lv_obj_t **icon_out,
                              lv_obj_t **label_out)
{
    lv_obj_t *b = hmi_control(row, SIDE_BTN_W, BOTTOM_H);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(b, HMI_S(6), 0);
    lv_obj_set_style_pad_row(b, HMI_S(4), 0);
    lv_obj_t *i = hmi_icon(b, icon, HMI_S(24), HMI_TEXT);
    lv_obj_t *l = hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(l, LV_PCT(100));
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    if (icon_out) {
        *icon_out = i;
    }
    if (label_out) {
        *label_out = l;
    }
    return b;
}

/* Start and Stop: filled in their fixed colours, sharing what the others leave */
static lv_obj_t *filled_button(lv_obj_t *row, const char *text, hmi_icon_t icon, uint32_t bg, lv_event_cb_t cb,
                               lv_obj_t **icon_out, lv_obj_t **label_out)
{
    lv_obj_t *b = hmi_filled_button(row, BOTTOM_H, bg, HMI_S(8));
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_style_pad_column(b, HMI_S(12), 0);
    lv_obj_t *i = hmi_icon(b, icon, HMI_S(26), HMI_WHITE);
    lv_obj_t *l = hmi_label(b, text, HMI_S(28), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    if (icon_out) {
        *icon_out = i;
    }
    if (label_out) {
        *label_out = l;
    }
    return b;
}

/* Bypass sensor: lit (caution colours) while the watch sensor is not checked. */
static void bypass_show(bool on)
{
    if (s_m.bypass_shown == (int8_t)on) {
        return;
    }
    s_m.bypass_shown = (int8_t)on;
    if (on) {
        lv_obj_set_style_bg_color(s_m.bypass_btn, HMI_C(HMI_CAUTION_BG), 0);
        lv_obj_set_style_border_color(s_m.bypass_btn, HMI_C(0xE9C46A), 0);
    } else { /* back to the control look */
        lv_obj_remove_local_style_prop(s_m.bypass_btn, LV_STYLE_BG_COLOR, 0);
        lv_obj_remove_local_style_prop(s_m.bypass_btn, LV_STYLE_BORDER_COLOR, 0);
    }
    hmi_icon_set_color(s_m.bypass_icon, on ? HMI_CAUTION : HMI_TEXT);
    lv_obj_set_style_text_color(s_m.bypass_label, HMI_C(on ? HMI_CAUTION : HMI_TEXT), 0);
    lv_obj_set_style_text_font(s_m.bypass_label, hmi_font(HMI_FS_TEXT, on ? HMI_SEMIBOLD : HMI_REGULAR), 0);
}

/* ORG: a green dot on its icon while all three axes are homed. */
static void homed_show(bool on)
{
    if (s_m.homed_shown == (int8_t)on) {
        return;
    }
    s_m.homed_shown = (int8_t)on;
    hmi_show(s_m.homed_dot, on);
}

/* While a run is busy Start, ORG and the recipe are not taken: shown so. */
static void busy_show(bool busy)
{
    if (s_m.busy_shown == (int8_t)busy) {
        return;
    }
    s_m.busy_shown = (int8_t)busy;
    lv_obj_set_style_bg_color(s_m.start_btn, HMI_C(busy ? HMI_SUBTLE : HMI_SUCCESS), 0);
    lv_obj_set_style_border_opa(s_m.start_btn, busy ? LV_OPA_TRANSP : LV_OPA_20, 0);
    hmi_elevation(s_m.start_btn, busy ? 0 : LV_OPA_40);
    hmi_icon_set_color(s_m.start_icon, busy ? HMI_TEXT_OFF : HMI_WHITE);
    lv_obj_set_style_text_color(s_m.start_label, HMI_C(busy ? HMI_TEXT_OFF : HMI_WHITE), 0);
    hmi_icon_set_color(s_m.org_icon, busy ? HMI_TEXT_OFF : HMI_TEXT);
    lv_obj_set_style_text_color(s_m.org_label, HMI_C(busy ? HMI_TEXT_OFF : HMI_TEXT), 0);
    lv_obj_set_style_text_color(s_m.recipe_label, HMI_C(busy ? HMI_TEXT_OFF : HMI_TEXT), 0);
    hmi_icon_set(s_m.recipe_icon, busy ? HMI_ICON_LOCK : HMI_ICON_CHEVRON_DOWN);
    hmi_icon_set_color(s_m.recipe_icon, busy ? HMI_TEXT_OFF : HMI_TEXT_2);
}

static void bypass_cb(lv_event_t *e)
{
    (void)e;
    panel_cfg_t c;
    panel_cfg_get(&c);
    c.use_watch = !c.use_watch;
    if (panel_cfg_set(&c) != ESP_OK) {
        show_result(INSPECT_ERR_NONE, NULL, "Not saved: the setting stays as it was.");
        return;
    }
    show_result(INSPECT_ERR_NONE, NULL,
                c.use_watch ? "Watch sensor checked again." : "Watch sensor bypassed: no watch check.");
    bypass_show(!c.use_watch);
}

static void build_bottom(lv_obj_t *row)
{
    s_m.org_btn = plain_button(row, "ORG", HMI_ICON_HOME, home_cb, &s_m.org_icon, &s_m.org_label);
    s_m.homed_dot = hmi_box(s_m.org_icon, -1, 0); /* InfoBadge dot on the icon */
    lv_obj_set_size(s_m.homed_dot, HMI_S(10), HMI_S(10));
    lv_obj_align(s_m.homed_dot, LV_ALIGN_TOP_RIGHT, HMI_S(3), -HMI_S(3));
    lv_obj_set_style_radius(s_m.homed_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_m.homed_dot, HMI_C(HMI_SUCCESS), 0);
    lv_obj_set_style_bg_opa(s_m.homed_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_m.homed_dot, HMI_S(2), 0);
    lv_obj_set_style_border_color(s_m.homed_dot, HMI_C(HMI_WHITE), 0);
    lv_obj_set_overflow_visible(s_m.homed_dot, true);
    lv_obj_set_overflow_visible(s_m.org_icon, true);
    s_m.homed_shown = -1;
    plain_button(row, "Reset", HMI_ICON_RESET, reset_cb, NULL, NULL);
    s_m.bypass_btn = plain_button(row, "Bypass sensor", HMI_ICON_EYE_OFF, bypass_cb, &s_m.bypass_icon, &s_m.bypass_label);
    s_m.bypass_shown = -1;
    s_m.start_btn = filled_button(row, "Start", HMI_ICON_PLAY, HMI_SUCCESS, start_cb, &s_m.start_icon, &s_m.start_label);
    filled_button(row, "Stop", HMI_ICON_STOP, HMI_CRITICAL, stop_cb, NULL, NULL);
    s_m.busy_shown = -1;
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

/* Where a position on the way in (mm past the taught Start) and a force fall on the plot of a chart */
typedef struct {
    int32_t w, h;  /* plot area, px */
    float x0_mm;   /* the position at the left edge */
    float span_mm; /* from the left edge to the right one (the way in and back, unfolded) */
    float ymax;    /* top of the force scale; the axis starts at -0.05 ymax (chart_draw) */
} plot_t;

static int32_t plot_x(const plot_t *p, float mm)
{
    const int32_t x = (int32_t)lroundf((mm - p->x0_mm) / p->span_mm * (float)p->w);
    return x < 0 ? 0 : x > p->w ? p->w : x;
}

/* What a chart shows of the curve (user, 2026-12-09: force against the position, the way back drawn on
 * to the right, not back over the way in): the axis is the travel unfolded. The left half goes in from
 * a little before where the force first reached the point's Contact force to the turn, the deepest the
 * press went (while it still goes in: where it will end, stroke_mm past that contact, End); the dwell
 * there is upright at the middle; the right half comes back from the turn to the same place. Before the
 * force reaches Contact force nothing is shown; a press that never reached it is shown whole. */
#define VIEW_PAD_MM  0.02f /* at least, before the contact; else 5 % of the press past it */
#define VIEW_SPAN_MM 0.025f /* the narrowest way in */

typedef struct {
    float from, turn; /* mm past the taught Start: the left (and right) edge, the middle */
} view_t;

/* Where a position falls on the unfolded axis: as it is on the way in, mirrored at the turn on the way back */
static float view_x(const view_t *v, float mm, bool back)
{
    return back ? 2.0f * v->turn - mm : mm;
}

static bool view_of(const inspect_press_t *q, view_t *v)
{
    const inspect_curve_t *c = &s_curve;
    float lo = INFINITY, hi = -INFINITY, contact = NAN;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const float x = c->pos[b], in = c->press[b], back = c->release[b];
        if (isnan(x) || (isnan(in) && isnan(back))) {
            continue;
        }
        lo = fminf(lo, x);
        hi = fmaxf(hi, x);
        if (isnan(contact) && !isnan(in) && in >= q->contact_gf) {
            contact = x;
        }
    }
    if (!(hi >= lo)) {
        return false;
    }
    const bool backing = !isnan(c->back_ms);
    if (isnan(contact)) { /* not reached yet; or never: the whole press */
        v->from = lo;
        v->turn = fmaxf(hi, lo + VIEW_SPAN_MM);
        return backing;
    }
    const float end = backing ? hi : fmaxf(hi, contact + q->stroke_mm);
    const float pad = fmaxf(VIEW_PAD_MM, 0.05f * (end - contact));
    v->from = fmaxf(contact - pad, lo);
    v->turn = fmaxf(end, v->from + VIEW_SPAN_MM);
    return true;
}

/* A position on the axis, mm, with no "-0.00" */
static void mm_text(char *t, size_t n, float mm, bool unit)
{
    mm = fabsf(mm) < 0.005f ? 0.0f : mm;
    snprintf(t, n, unit ? "%.2f mm" : "%.2f", (double)mm);
}

static int32_t plot_y(const plot_t *p, float gf)
{
    gf = fminf(fmaxf(gf, -0.05f * p->ymax), p->ymax);
    return (int32_t)lroundf((p->ymax - gf) / (1.05f * p->ymax) * (float)p->h);
}

/* The result of the point, judged with the method it has now (a result from before the method changed
 * is left out) */
static bool judged_now(const inspect_press_t *q, const inspect_result_t *r)
{
    return r->verdict != INSPECT_V_NONE && r->mode == q->mode;
}

static void marks_hide(chart_t *c)
{
    for (int i = 0; i < 2; i++) {
        lv_obj_set_hidden(c->mark[i], true);
        lv_obj_set_hidden(c->mark_label[i], true);
    }
}

/* Click (user, 2026-12-08): a dot at A, the top of the click, and at B, its bottom, with the force;
 * green for OK, red for NG, grey before the result. Without a click only the top is shown. */
static void marks_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r, const plot_t *p, bool on)
{
    const bool judged = judged_now(q, r);
    const bool click = on && q->mode == INSPECT_MODE_CLICK;
    const uint32_t color = !judged ? HMI_TEXT_2 : r->verdict == INSPECT_V_OK ? HMI_SUCCESS : HMI_CRITICAL;
    for (int i = 0; i < 2; i++) {
        const float mm = i ? r->click_b_mm : r->click_a_mm;
        const float gf = i ? r->click_b_gf : r->click_a_gf;
        const bool show = click && judged && !isnan(mm) && !isnan(gf) && mm >= p->x0_mm && mm <= p->x0_mm + p->span_mm;
        lv_obj_set_hidden(c->mark[i], !show);
        lv_obj_set_hidden(c->mark_label[i], !show);
        if (!show) {
            continue;
        }
        const int32_t x = plot_x(p, mm), y = plot_y(p, gf), d = lv_obj_get_width(c->mark[i]);
        lv_obj_set_pos(c->mark[i], x - d / 2, y - d / 2);
        lv_obj_set_style_bg_color(c->mark[i], HMI_C(color), 0);
        char t[24];
        if (!r->click) {
            snprintf(t, sizeof(t), c->big ? "Top %.1f gf" : "Top %.0f", (double)gf);
        } else {
            snprintf(t, sizeof(t), c->big ? "%c %.1f gf" : "%c %.0f", i ? 'B' : 'A', (double)gf);
        }
        hmi_set_text(c->mark_label[i], t);
        lv_obj_set_style_text_color(c->mark_label[i], HMI_C(color), 0);
        lv_obj_update_layout(c->mark_label[i]);
        const int32_t lw = lv_obj_get_width(c->mark_label[i]), lh = lv_obj_get_height(c->mark_label[i]);
        /* A above its dot, B under it; to the left of the dot near the right edge */
        int32_t lx = x + d / 2 + HMI_S(3), ly = i ? y + d / 2 : y - d / 2 - lh;
        lx = lx + lw > p->w ? x - d / 2 - HMI_S(3) - lw : lx;
        ly = ly < 0 ? 0 : ly + lh > p->h ? p->h - lh : ly;
        lv_obj_set_pos(c->mark_label[i], lx < 0 ? 0 : lx, ly);
    }
}

static void chart_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r)
{
    float top = 0.0f;
    view_t v = {0.0f, 0.0f};
    const bool any = view_of(q, &v);
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        if (!isnan(s_curve.press[b])) {
            top = fmaxf(top, s_curve.press[b]);
        }
        if (!isnan(s_curve.release[b])) {
            top = fmaxf(top, s_curve.release[b]);
        }
    }
    /* gf x 10 on the chart; a little room under 0 for the noise of the load cell */
    const float ymax = nice_max(top * 1.08f);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, (int32_t)lroundf(-ymax * 0.5f),
                            (int32_t)lroundf(ymax * 10.0f));
    /* The unfolded position axis over the view (view_of), in um. Each series in time order: the way in
     * (and the dwell at End, where the force falls at one place), then the way back on to the right; the
     * bins inside the view. */
    const float right = view_x(&v, v.from, true);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_X, (int32_t)lroundf(v.from * 1000.0f),
                            (int32_t)lroundf(right * 1000.0f));
    int n[2] = {0, 0};
    for (int b = 0; any && b < INSPECT_CURVE_BINS; b++) {
        const float mm = s_curve.pos[b];
        if (isnan(mm) || mm < v.from - 0.001f || mm > v.turn + 0.001f) {
            continue;
        }
        for (int k = 0; k < 2; k++) {
            const float y = k ? s_curve.release[b] : s_curve.press[b];
            if (isnan(y)) {
                continue;
            }
            if (k && n[1] == 0 && n[0] > 0) { /* the way back starts on the last point of the way in */
                s_xs[1][0] = s_xs[0][n[0] - 1];
                s_ys[1][0] = s_ys[0][n[0] - 1];
                n[1] = 1;
            }
            s_xs[k][n[k]] = (int32_t)lroundf(view_x(&v, mm, k) * 1000.0f);
            s_ys[k][n[k]] = (int32_t)lroundf(y * 10.0f);
            n[k]++;
        }
    }
    const int cnt = n[0] > n[1] ? (n[0] > 1 ? n[0] : 2) : (n[1] > 1 ? n[1] : 2);
    if ((int)lv_chart_get_point_count(c->chart) != cnt) {
        lv_chart_set_point_count(c->chart, (uint32_t)cnt);
    }
    for (int k = 0; k < 2; k++) {
        lv_chart_series_t *ser = k ? c->release : c->press;
        int32_t *xa = lv_chart_get_series_x_array(c->chart, ser), *ya = lv_chart_get_series_y_array(c->chart, ser);
        for (int j = 0; j < cnt; j++) { /* straight into the series, one refresh for all */
            xa[j] = j < n[k] ? s_xs[k][j] : 0;
            ya[j] = j < n[k] ? s_ys[k][j] : LV_CHART_POINT_NONE;
        }
        lv_chart_set_x_start_point(c->chart, ser, 0);
    }
    lv_chart_refresh(c->chart);
    char t[24];
    const float span = right - v.from;
    mm_text(t, sizeof(t), v.from, false); /* in from here, */
    hmi_set_text(c->x0, any ? t : "");
    mm_text(t, sizeof(t), v.turn, false); /* down to the turn, */
    hmi_set_text(c->x1, any ? t : "");
    mm_text(t, sizeof(t), v.from, true); /* back up to where it came in */
    hmi_set_text(c->x2, any ? t : "");
    snprintf(t, sizeof(t), "%.0f gf", (double)ymax);
    hmi_set_text(c->ymax, t);
    const bool pressing = !any && s_curve.bin_ms > 0.0f && s_v.seq.busy && s_v.seq.point == c->point; /* not yet touched */
    hmi_set_text(c->empty, any ? "" : pressing ? "Pressing" : c->big ? "Waiting for the press" : "Waiting");
    lv_obj_update_layout(c->chart);
    const plot_t p = {lv_obj_get_width(c->chart), lv_obj_get_height(c->chart) - CHART_PAD_B, v.from, span, ymax};
    marks_draw(c, q, r, &p, any && span > 0.0f && p.w > 0 && p.h > 0);
}

/* Under a small chart: the click ratio (Click), the peak (Linear), or why NG */
static void sum_show(chart_t *c, const inspect_press_t *q, const inspect_result_t *r)
{
    char t[64];
    uint32_t color = HMI_TEXT_2;
    const bool tested = s_v.seq.test && r->status == INSPECT_RES_DONE;
    if (r->status == INSPECT_RES_DONE && r->limit_hit) { /* a Test or a cycle */
        snprintf(t, sizeof(t), "Limit at %+.3f mm", (double)r->limit_mm);
        color = HMI_CRITICAL;
    } else if (tested && !r->no_contact) {
        const float mm = contact_now_mm(c->point, r);
        /* beside Set Start the number alone */
        snprintf(t, sizeof(t), "Contact %+.3f mm", (double)mm);
        color = fabsf(mm) <= 0.02f ? HMI_SUCCESS : HMI_CAUTION;
    } else if (!judged_now(q, r)) {
        if (q->mode == INSPECT_MODE_CLICK) {
            snprintf(t, sizeof(t), "Click < %.0f %%", (double)q->click_max_pct);
        } else {
            snprintf(t, sizeof(t), "Linear %.3g mm", (double)q->stroke_mm);
        }
    } else if (r->no_contact) {
        snprintf(t, sizeof(t), "Not touched");
        color = HMI_CRITICAL;
    } else if (r->mode == INSPECT_MODE_CLICK && !r->click) { /* A and B are on the chart */
        snprintf(t, sizeof(t), "No click");
        color = HMI_CRITICAL;
    } else if (r->mode == INSPECT_MODE_CLICK) {
        snprintf(t, sizeof(t), "Click %.1f %%", (double)r->click_pct);
        color = r->verdict == INSPECT_V_OK ? HMI_SUCCESS : HMI_CRITICAL;
    } else {
        snprintf(t, sizeof(t), "Peak %.0f gf", (double)r->peak_gf);
    }
    hmi_set_text(c->sum, t);
    lv_obj_set_style_text_color(c->sum, HMI_C(color), 0);
}

/* The stroke of a small card: accent 2 px while its point is pressed (the padding 1 px less, so
 * nothing moves), red for NG, else the card's. Set only when it changes. */
static void card_look(chart_t *c, int look)
{
    if (!c->card || c->look == look) {
        return;
    }
    c->look = (int8_t)look;
    lv_obj_set_style_border_color(c->card, HMI_C(look == 1 ? HMI_ACCENT : look == 2 ? HMI_CRITICAL : HMI_STROKE), 0);
    lv_obj_set_style_border_width(c->card, look == 1 ? HMI_S(2) : 1, 0);
    lv_obj_set_style_pad_ver(c->card, look == 1 ? HMI_S(9) : HMI_S(10), 0);
    lv_obj_set_style_pad_hor(c->card, look == 1 ? HMI_S(11) : HMI_S(12), 0);
}

/* The cards in `cols` equal columns (one per point on the page); card k sits in column k. */
static void cards_columns(int cols)
{
    _Static_assert(N_CHARTS == 3, "cols_dsc lists 1 to N_CHARTS columns");
    static const int32_t cols_dsc[N_CHARTS][N_CHARTS + 1] = {
        {LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST},
        {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST},
        {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST},
    };
    static const int32_t rows_dsc[] = {LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
    if (cols != s_m.cols) {
        s_m.cols = (int8_t)cols;
        lv_obj_set_grid_dsc_array(s_m.charts, cols_dsc[cols - 1], rows_dsc);
    }
}

/* Show or hide a card; a hidden card leaves its column empty */
static void card_show(chart_t *c, bool show)
{
    if (c->shown != (int8_t)show) {
        c->shown = (int8_t)show;
        hmi_show(c->card, show);
    }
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
        card_look(c, 0);
        if (c->num) {
            hmi_set_text(c->num, "");
        }
        hmi_set_text(c->name, NONE);
        hmi_tag_set(c->tag, NONE, HMI_SUBTLE, HMI_TEXT_2);
        lv_chart_set_all_values(c->chart, c->release, LV_CHART_POINT_NONE);
        lv_chart_set_all_values(c->chart, c->press, LV_CHART_POINT_NONE);
        hmi_set_text(c->empty, "No point");
        hmi_set_text(c->ymax, "");
        hmi_set_text(c->x0, "");
        hmi_set_text(c->x1, "");
        hmi_set_text(c->x2, "");
        if (c->sum) {
            hmi_set_text(c->sum, "");
        }
        marks_hide(c);
        return;
    }
    if (c->num) {
        snprintf(t, sizeof(t), "P%d", point + 1);
        hmi_set_text(c->num, t);
        hmi_set_text(c->name, s_r.pt[point].name);
    } else {
        snprintf(t, sizeof(t), "P%d \xC2\xB7 %s", point + 1, s_r.pt[point].name);
        hmi_set_text(c->name, t);
    }
    const inspect_press_t *q = &s_r.pt[point].press;
    const inspect_result_t *r = &st->res[point];
    const bool cur = st->busy && st->point == point;
    if (cur) {
        hmi_tag_set(c->tag, "Now", HMI_ACCENT_BG, HMI_ACCENT);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG) {
        hmi_tag_set(c->tag, "NG", HMI_CRITICAL, HMI_WHITE);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_MEASURED) {
        hmi_tag_set(c->tag, "Measured", HMI_SUBTLE, HMI_TEXT); /* Linear: the customer judges */
    } else if (r->status == INSPECT_RES_DONE) {
        hmi_tag_set(c->tag, "OK", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (r->status == INSPECT_RES_FAILED) {
        hmi_tag_set(c->tag, "Failed", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else {
        hmi_tag_set(c->tag, NONE, HMI_SUBTLE, HMI_TEXT_2);
    }
    card_look(c, cur ? 1 : r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG ? 2 : 0);
    if (c->sum) {
        sum_show(c, q, r);
    }
    if (c->set_btn) { /* after a Test: Set Start with the shift, in place of the summary */
        const bool set = can_set_start(point);
        hmi_show(c->set_btn, set);
        if (c->sum) {
            hmi_show(c->sum, !set);
        }
        if (set) {
            snprintf(t, sizeof(t), c->big ? "Set Start %+.3f mm" : "Set Start %+.3f", (double)contact_now_mm(point, r));
            hmi_set_text(c->set_label, t);
        }
    }

    if (inspect_curve(point, &s_curve) && (s_curve.seq != c->seq || r->verdict != c->verdict)) {
        c->seq = s_curve.seq;
        c->verdict = r->verdict;
        chart_draw(c, q, r);
    }
}

/* ---- Details of one point ---- */

static void details_close(void)
{
    if (s_dt.ov) {
        lv_obj_delete(s_dt.ov);
    }
    memset(&s_dt, 0, sizeof(s_dt));
}

static void details_close_cb(lv_event_t *e)
{
    (void)e;
    details_close();
}

/* A force as the charts write it */
static void gf_text(char *t, size_t n, float v)
{
    snprintf(t, n, fabsf(v) < 99.95f ? "%.1f" : "%.0f", (double)v);
}

/* A cell of the details: what, the value (NONE: not measured), under it the unit or
 * the limit */
static void details_cell(int i, const char *head, const char *val, const char *under, uint32_t color, uint32_t bg)
{
    lv_obj_set_hidden(s_dt.cell[i], false);
    hmi_set_text(s_dt.head[i], head);
    hmi_set_text(s_dt.val[i], val);
    hmi_set_text(s_dt.lim[i], under);
    lv_obj_set_style_text_color(s_dt.val[i], HMI_C(color), 0);
    lv_obj_set_style_bg_color(s_dt.cell[i], HMI_C(bg), 0);
}

/* Click: Max A, Min B and (A - B) / A against the limit (user, 2026-12-08). Linear: the peak, the travel
 * past the contact and the contact, not judged (the customer judges). */
static void details_modes(int p, const inspect_press_t *q, const inspect_result_t *r, bool judged)
{
    char v[24], u[32], t[128];
    const bool touched = judged && !r->no_contact;
    size_t n;
    if (q->mode == INSPECT_MODE_CLICK) {
        const bool ck = touched && r->click;
        const bool ok = judged && r->verdict == INSPECT_V_OK;
        const bool top = touched && !isnan(r->click_a_gf);
        gf_text(v, sizeof(v), r->click_a_gf);
        snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_a_mm);
        details_cell(0, ck || !top ? "Max A" : "Top (no click)", top ? v : NONE, top ? u : "gf", top ? HMI_TEXT : HMI_TEXT_2,
                     HMI_BG);
        gf_text(v, sizeof(v), r->click_b_gf);
        snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_b_mm);
        details_cell(1, "Min B", ck ? v : NONE, ck ? u : touched ? "No click" : "gf", ck ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%.1f %%", (double)r->click_pct);
        snprintf(u, sizeof(u), "OK below %.0f %%", (double)q->click_max_pct);
        details_cell(2, "(A \xE2\x88\x92 B) / A", ck ? v : NONE, u, !judged ? HMI_TEXT_2 : ok ? HMI_SUCCESS : HMI_CRITICAL,
                     !judged ? HMI_BG : ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG);
        n = (size_t)snprintf(t, sizeof(t), "Click: at most %.3f mm past the contact, then back fast",
                             (double)q->stroke_mm);
    } else {
        gf_text(v, sizeof(v), r->peak_gf);
        details_cell(0, "Peak", touched ? v : NONE, "gf", touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%.3f", (double)r->travel_mm);
        snprintf(u, sizeof(u), "mm past the contact (%.3f)", (double)q->stroke_mm);
        details_cell(1, "Travel", touched ? v : NONE, u, touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%+.3f", (double)contact_now_mm(p, r));
        details_cell(2, "Contact", touched ? v : NONE, "mm from Start", touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        n = (size_t)snprintf(t, sizeof(t), "Linear: in and back at the measuring speed, judged by the customer");
    }
    if (judged && r->no_contact && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Not touched");
    } else if (judged && r->limit_hit && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Limit at %+.3f mm", (double)r->limit_mm);
    } else if (q->mode == INSPECT_MODE_CLICK && touched && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Contact %+.3f mm", (double)contact_now_mm(p, r));
    }
    hmi_set_text(s_dt.note, t);
}

static void details_update(void)
{
    const int p = s_dt.point;
    if (p < 0 || p >= s_r.n_points) {
        details_close();
        return;
    }
    chart_update(&s_dt.ch, p);
    const inspect_press_t *q = &s_r.pt[p].press;
    const inspect_result_t *r = &s_v.seq.res[p];
    details_modes(p, q, r, judged_now(q, r));
}

static void details_open(int point)
{
    if (s_dt.ov || point < 0 || point >= s_r.n_points) {
        return;
    }
    memset(&s_dt, 0, sizeof(s_dt));
    s_dt.point = point;
    /* A large dialog: the point on white, the buttons on the grey footer */
    lv_obj_t *top, *row;
    s_dt.ov = hmi_dialog(HMI_S(780), HMI_S(466), &top, &row);
    lv_obj_set_style_pad_row(top, HMI_S(8), 0);
    lv_obj_set_style_pad_hor(top, HMI_S(20), 0);
    lv_obj_set_style_pad_ver(top, HMI_S(14), 0);
    lv_obj_set_style_pad_hor(row, HMI_S(20), 0);
    lv_obj_set_style_pad_ver(row, HMI_S(12), 0);
    chart_t *c = &s_dt.ch;
    lv_obj_t *t = hmi_box(top, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->num = hmi_label(t, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT_2);
    c->name = hmi_label(t, "", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_VALUE, HMI_SEMIBOLD)));
    c->tag = hmi_badge(t);

    chart_body(top, c, true);

    /* Three values under the chart (details_modes) */
    lv_obj_t *cells = hmi_box(top, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(cells, LV_PCT(100));
    for (int i = 0; i < DT_CELLS; i++) {
        lv_obj_t *cell = hmi_box(cells, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(cell, 0);
        lv_obj_set_flex_grow(cell, 1);
        lv_obj_set_flex_align(cell, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(cell, HMI_S(6), 0);
        lv_obj_set_style_pad_ver(cell, HMI_S(4), 0);
        s_dt.head[i] = hmi_label(cell, "", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2);
        s_dt.val[i] = hmi_label(cell, "", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
        s_dt.lim[i] = hmi_label(cell, "", HMI_S(13), HMI_REGULAR, HMI_TEXT_2);
        s_dt.cell[i] = cell;
    }
    s_dt.note = hmi_label(top, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_dt.note, LV_PCT(100));

    c->set_btn = small_button(row, "Set Start", HMI_BTN_H, set_cb, c);
    c->set_label = lv_obj_get_child(c->set_btn, 0);
    lv_obj_set_style_pad_hor(c->set_btn, HMI_S(18), 0);
    hmi_show(c->set_btn, false);
    c->test_btn = small_button(row, "Test", HMI_BTN_H, test_cb, c);
    lv_obj_set_width(c->test_btn, HMI_S(150));
    lv_obj_t *b = hmi_filled_button(row, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, details_close_cb, LV_EVENT_CLICKED, NULL);
    details_update();
}

/* ---- InfoBar ---- */

typedef enum {
    BAR_NEUTRAL,
    BAR_SUCCESS,
    BAR_CAUTION,
    BAR_CRITICAL,
    BAR_ACCENT,
} bar_kind_t;

static void bar_look(bar_kind_t k)
{
    if (s_m.bar_shown == (int8_t)k) {
        return;
    }
    s_m.bar_shown = (int8_t)k;
    static const struct {
        uint32_t bg, stroke, div;
    } c[] = {
        [BAR_NEUTRAL] = {HMI_WHITE, HMI_STROKE, HMI_STROKE},
        [BAR_SUCCESS] = {HMI_SUCCESS_BG, 0xB4DFB0, 0xA3D49E},
        [BAR_CAUTION] = {HMI_CAUTION_BG, 0xF0D48A, 0xE9C46A},
        [BAR_CRITICAL] = {HMI_CRITICAL_BG, 0xF3C6C1, 0xEDB3AC},
        [BAR_ACCENT] = {0xEBF3FC, 0xC7DDF4, 0xC7DDF4},
    };
    lv_obj_set_style_bg_color(s_m.bar, HMI_C(c[k].bg), 0);
    lv_obj_set_style_border_color(s_m.bar, HMI_C(c[k].stroke), 0);
    lv_obj_set_style_bg_color(s_m.big_div, HMI_C(c[k].div), 0);
}

/* The status icon of the InfoBar, rebuilt only when it changes */
static void bar_icon(hmi_icon_t icon, uint32_t color)
{
    if (s_m.bar_glyph != (int16_t)icon) {
        hmi_icon_set(s_m.bar_icon, icon);
        s_m.bar_glyph = (int16_t)icon;
        s_m.bar_color = ~color;
    }
    if (s_m.bar_color != color) {
        hmi_icon_set_color(s_m.bar_icon, color);
        s_m.bar_color = color;
    }
}

/* "P1 HOME click 42.0 %, P3 TOP not touched": the NG points of the last cycle and why */
static void ng_points_text(char *t, size_t len)
{
    const inspect_status_t *st = &s_v.seq;
    size_t n = 0;
    t[0] = '\0';
    for (int i = 0; i < s_r.n_points && n + 1 < len; i++) {
        const inspect_result_t *r = &st->res[i];
        if (r->verdict != INSPECT_V_NG) {
            continue;
        }
        n += (size_t)snprintf(t + n, len - n, "%sP%d %s", n ? ", " : "", i + 1, s_r.pt[i].name);
        if (n + 1 >= len) {
            break;
        }
        if (r->no_contact) {
            n += (size_t)snprintf(t + n, len - n, " not touched");
        } else if (r->limit_hit) {
            n += (size_t)snprintf(t + n, len - n, " limit reached");
        } else if (r->mode == INSPECT_MODE_CLICK && !r->click) {
            n += (size_t)snprintf(t + n, len - n, " no click");
        } else if (r->mode == INSPECT_MODE_CLICK) {
            n += (size_t)snprintf(t + n, len - n, " click %.1f %%", (double)r->click_pct);
        }
    }
}

/* A Linear point measured in the last cycle (not judged: the customer judges it) */
static bool linear_measured(void)
{
    for (int i = 0; i < s_r.n_points; i++) {
        const inspect_result_t *r = &s_v.seq.res[i];
        if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_MEASURED) {
            return true;
        }
    }
    return false;
}

static void update(void)
{
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    panel_cfg_t pc;
    panel_cfg_get(&pc);
    bypass_show(!pc.use_watch);
    inspect_machine_get(&s_mc);
    const inspect_status_t *st = &s_v.seq;
    const state_t s = state_of();
    hmi_shell_set_status(s.title, s.kind);
    hmi_set_text(s_m.recipe_label, s_r.name);
    homed_show(all_homed());
    busy_show(st->busy);

    const bool ng = strcmp(s.title, "NG") == 0, ok = strcmp(s.title, "OK") == 0;
    const bool ready = strcmp(s.title, "Ready") == 0; /* a start would be taken: green */
    const bool verdict = ok || ng;
    const bool critical = s.kind == HMI_STATUS_CRITICAL; /* E-stop, Error, NG */
    const bool pt_ok = st->point >= 0 && st->point < s_r.n_points;

    /* Enabled points in recipe order; the one being worked on */
    int n_on = 0, cur = -1;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i == st->point) {
            cur = n_on;
        }
        n_on += s_r.pt[i].enabled;
    }

    /* InfoBar: colours, the status icon or the progress ring, the verdict large */
    if (st->busy) {
        bar_look(BAR_ACCENT);
        const int v = st->run == INSPECT_RUN_HOME || cur < 0 || n_on == 0 ? 25 : (cur * 100 + 50) / n_on;
        if (lv_arc_get_value(s_m.bar_ring) != v) {
            lv_arc_set_value(s_m.bar_ring, v);
        }
    } else if (critical) {
        bar_look(BAR_CRITICAL);
        bar_icon(HMI_ICON_ERROR, HMI_CRITICAL);
    } else if (ok) {
        bar_look(BAR_SUCCESS);
        bar_icon(HMI_ICON_OK_CIRCLE, HMI_SUCCESS);
    } else if (s.kind == HMI_STATUS_CAUTION) {
        bar_look(BAR_CAUTION);
        bar_icon(HMI_ICON_WARNING, HMI_CAUTION);
    } else {
        bar_look(BAR_NEUTRAL);
        bar_icon(ready ? HMI_ICON_PLAY_CIRCLE : HMI_ICON_INFO, ready ? HMI_SUCCESS : HMI_TEXT_2);
    }
    hmi_show(s_m.bar_ring, st->busy);
    hmi_show(s_m.bar_icon, !st->busy);
    hmi_show(s_m.big, verdict);
    hmi_show(s_m.big_div, verdict);
    if (verdict) {
        hmi_set_text(s_m.big, s.title);
        lv_obj_set_style_text_color(s_m.big, HMI_C(ok ? HMI_SUCCESS : HMI_CRITICAL), 0);
    }

    char t[192];
    result_cfg_t cfg;
    result_status(&s_res);
    result_cfg_get(&cfg);
    const bool need_code = cfg.need_qr && s_res.qr[0] == '\0';
    /* Tact time: counts while a cycle runs, then the last cycle over all points that ended */
    const uint32_t tact = st->busy && st->run == INSPECT_RUN_CYCLE && !st->test ? st->run_ms : st->tact_ms;

    /* Line 1: what the state is about */
    uint32_t color = HMI_TEXT;
    if (ng) {
        ng_points_text(t, sizeof(t));
    } else if (ok) {
        snprintf(t, sizeof(t), linear_measured() ? "Click points OK, Linear measured" : "All points OK");
    } else if (st->busy && pt_ok) {
        snprintf(t, sizeof(t), "%s \xC2\xB7 P%d %s", s.title, st->point + 1, s_r.pt[st->point].name);
    } else {
        snprintf(t, sizeof(t), "%s", s.title);
        color = critical ? HMI_CRITICAL : s.kind == HMI_STATUS_CAUTION ? HMI_CAUTION : ready ? HMI_SUCCESS : HMI_TEXT;
    }
    hmi_set_text(s_m.line1, t);
    lv_obj_set_style_text_color(s_m.line1, HMI_C(color), 0);

    /* Line 2: the tact after a verdict, else the step or what to do */
    color = HMI_TEXT_2;
    if (verdict) {
        snprintf(t, sizeof(t), "Tact %.1f s \xC2\xB7 Counter %lu", tact / 1000.0, (unsigned long)s_res.total);
    } else if (s_v.emergency) {
        snprintf(t, sizeof(t), "Release the emergency stop, then press Reset");
        color = HMI_CRITICAL;
    } else if (st->state == INSPECT_ST_ERROR) {
        if (pt_ok) {
            snprintf(t, sizeof(t), "%s \xC2\xB7 P%d %s", inspect_err_text(st->error), st->point + 1,
                     s_r.pt[st->point].name);
        } else {
            snprintf(t, sizeof(t), "%s \xC2\xB7 press Reset", inspect_err_text(st->error));
        }
        color = HMI_CRITICAL;
    } else if (st->busy && pt_ok) {
        const int n = snprintf(t, sizeof(t), "%s%s", inspect_state_text(st->state), st->press > 1 ? " (again)" : "");
        if (tact && n > 0 && (size_t)n < sizeof(t)) {
            snprintf(t + n, sizeof(t) - (size_t)n, " \xC2\xB7 %.1f s", tact / 1000.0);
        }
    } else if (st->busy) {
        snprintf(t, sizeof(t), "%s \xC2\xB7 %s", inspect_run_text(st->run), inspect_state_text(st->state));
    } else if (!s_v.bus_ok) {
        snprintf(t, sizeof(t), "EtherCAT is not running");
    } else if (!all_homed()) {
        snprintf(t, sizeof(t), "Press ORG before the first cycle");
    } else if (st->test && st->done && s_test_point >= 0 && s_test_point < s_r.n_points) {
        const int p = s_test_point;
        const inspect_result_t *r = &st->res[p];
        const int n = snprintf(t, sizeof(t), "Test P%d %s: ", p + 1, s_r.pt[p].name);
        if (r->limit_hit) {
            snprintf(t + n, sizeof(t) - n, "limit at %+.3f mm", (double)r->limit_mm);
        } else if (r->no_contact) {
            snprintf(t + n, sizeof(t) - n, "not touched");
        } else {
            snprintf(t + n, sizeof(t) - n, "contact %+.3f mm", (double)contact_now_mm(p, r));
        }
    } else if (!s_pst.link_ok) {
        snprintf(t, sizeof(t), "IO board not answering");
    } else if (s_pst.active[PANEL_IN_STOP]) {
        snprintf(t, sizeof(t), "Release STOP (IN10)");
    } else if (st->verdict == INSPECT_V_MEASURED) {
        snprintf(t, sizeof(t), "Measured: the Linear points are judged by the customer");
    } else {
        snprintf(t, sizeof(t), need_code ? "Scan the QR code" : s_v.no_watch ? "Load a watch" : "Press Start");
    }
    hmi_set_text(s_m.step_label, t);
    lv_obj_set_style_text_color(s_m.step_label, HMI_C(color), 0);

    /* The cards: one per enabled point, in recipe order, at most N_CHARTS on the screen. More points
     * go in pages of `per` cards (balanced: 4 points 2 + 2, 5 points 3 + 2), the page of the point being
     * worked on. No enabled point: one card that says so. */
    const int groups = n_on > N_CHARTS ? (n_on + N_CHARTS - 1) / N_CHARTS : 1;
    const int per = n_on > 1 ? (n_on + groups - 1) / groups : 1;
    cards_columns(per);
    if (st->busy && st->point != s_m.followed && cur >= 0) {
        s_m.group = cur / per;
    }
    s_m.followed = st->busy ? st->point : -1;
    s_m.group %= groups;
    int k = 0, on = 0;
    for (int i = 0; i < s_r.n_points && k < per; i++) {
        if (s_r.pt[i].enabled && on++ >= s_m.group * per) {
            card_show(&s_m.ch[k], true);
            chart_update(&s_m.ch[k++], i);
        }
    }
    if (groups > 1) {
        const int first = s_m.group * per + 1;
        const int last = first + per - 1 < n_on ? first + per - 1 : n_on;
        snprintf(t, sizeof(t), "Points %d\xE2\x80\x93%d of %d", first, last, n_on);
        hmi_set_text(s_m.pages, t);
    } else {
        hmi_set_text(s_m.pages, "");
    }

    marks_update();

    /* Counters OK and NG; the yield and the total under them */
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ok);
    hmi_set_text(s_m.ok_value, t);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ng);
    hmi_set_text(s_m.ng_value, t);
    if (s_res.ok + s_res.ng) {
        snprintf(t, sizeof(t), "Yield %.1f %%", 100.0 * s_res.ok / (double)(s_res.ok + s_res.ng));
    } else {
        snprintf(t, sizeof(t), "Yield " NONE);
    }
    hmi_set_text(s_m.yield_value, t);
    snprintf(t, sizeof(t), "Total %lu", (unsigned long)(s_res.ok + s_res.ng));
    hmi_set_text(s_m.total_value, t);

    /* Line 3: what a button said, for a moment; else the missing disk, else the QR code */
    if (s_m.msg_at && (int32_t)(lv_tick_get() - s_m.msg_at) > MESSAGE_MS) {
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

    for (; k < N_CHARTS; k++) { /* past the points of this page: hidden, but "No point" alone */
        card_show(&s_m.ch[k], n_on == 0 && k == 0);
        chart_update(&s_m.ch[k], -1);
    }
    if (s_dt.ov) {
        details_update();
    }

    loadcell_status_t lc;
    loadcell_status(&lc);
    if (s_v.force_ok) {
        snprintf(t, sizeof(t), "%.1f", (double)s_v.force_gf);
        hmi_set_text(s_m.force_value, t);
        hmi_set_text(s_m.force_name, lc.taring ? "Taring" : "Live force");
        lv_obj_set_style_text_color(s_m.force_name, HMI_C(HMI_TEXT_2), 0);
    } else {
        hmi_set_text(s_m.force_value, NONE);
        hmi_set_text(s_m.force_name, !lc.found        ? "No ADS1220"
                                     : !lc.running    ? "No samples"
                                     : lc.saturated   ? "No signal"
                                     : !lc.calibrated ? "Not calibrated"
                                                      : "No reading");
        lv_obj_set_style_text_color(s_m.force_name, HMI_C(HMI_CAUTION), 0);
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
    details_close(); /* it lies on the top layer, not on the page */
    memset(&s_m, 0, sizeof(s_m));
}

void hmi_page_main_create(lv_obj_t *page)
{
    memset(&s_m, 0, sizeof(s_m));
    s_m.bar_shown = -1;
    s_m.bar_glyph = -1;
    s_m.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_m.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_m.root, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *top = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(top, LV_PCT(100), TOP_H);
    build_bar(top);
    tile(top, "OK", HMI_SUCCESS, &s_m.ok_value, &s_m.yield_value);
    tile(top, "NG", HMI_CRITICAL, &s_m.ng_value, &s_m.total_value);

    lv_obj_t *mid = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP); /* the watch picture, then the cards */
    lv_obj_set_width(mid, LV_PCT(100));
    lv_obj_set_flex_grow(mid, 1);
    build_picture(mid);
    s_m.charts = hmi_box(mid, -1, 0); /* a grid: update() gives it one column per card */
    lv_obj_set_style_pad_column(s_m.charts, HMI_GAP, 0);
    lv_obj_set_size(s_m.charts, 0, LV_PCT(100));
    lv_obj_set_flex_grow(s_m.charts, 1);
    for (int k = 0; k < N_CHARTS; k++) {
        build_chart(s_m.charts, &s_m.ch[k], k);
    }

    lv_obj_t *bottom = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(bottom, LV_PCT(100), BOTTOM_H);
    build_bottom(bottom);

    update();
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
