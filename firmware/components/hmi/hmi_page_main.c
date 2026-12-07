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
 * charts side by side, force (gf) against time (user, 2026-12-07; until then against the Impact
 * position) from shortly before the force reaches the point's Contact force to shortly after it falls
 * below it again (view_of), drawn while the cycle presses (inspect_curve(): pressing and
 * standing at End in the accent colour, releasing in grey), each with
 * its point and OK or NG; a line for the last message, the scanned QR code or the missing USB disk,
 * and the tact time and the counter; the four operator buttons along the bottom. The tact time (user,
 * 2026-12-06) counts while a cycle runs, then stays at the last cycle over all points that ended
 * (inspect_status_t.tact_ms). The result of the last cycle stands in
 * the header until the next start. The charts show three enabled points at a time: they follow the
 * cycle, and a short tap on one shows the next three. Dry run and Unload are left out for now (console
 * 'insp dry', 'insp goto load').
 *
 * Zones (user, 2026-12-05; a hill since 12-06): the press is judged at N positions from the taught
 * Start, on the way in and back (inspect_recipe.h). Each chart draws the press over time, so the curve
 * rises to End and falls again as Impact backs off; a box per zone, at the time Impact passes it,
 * shows its allowed range (grey before the result, then green or red) and the zones out of range are
 * named under it; a long press opens the details: the curve large, a line at each zone (no numbers on
 * the curve since 2026-12-07), and the force of every zone with its range.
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
#define N_CHARTS    3
#define BTN_H       68 /* bottom row */
#define DISC        36
#define MESSAGE_MS  6000 /* then the line shows the QR code or the missing disk again */
#define NONE        "\xE2\x80\x94"
#define CHART_PAD_B 18 /* under the plot: the time labels */

typedef struct {
    lv_obj_t *name, *tag, *chart, *empty, *ymax;
    lv_obj_t *x0, *x1, *x2;            /* under the plot: the time at the left, the middle, the right */
    lv_obj_t *gate[INSPECT_ZONES_MAX]; /* allowed range of each zone, at its position */
    lv_obj_t *sum;                     /* small chart: the zones out of range, or OK */
    lv_obj_t *test_btn, *set_btn;      /* Test this point; Set Start to the contact of a test */
    lv_obj_t *set_label;               /* "Set Start -0.246": the shift it makes */
    /* Large chart (details) only: a line at each zone */
    lv_obj_t *zline[INSPECT_ZONES_MAX];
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
static EXT_RAM_BSS_ATTR int32_t s_ys[INSPECT_CURVE_BINS];

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *recipe_label;
    lv_obj_t *state_disc, *state_play, *state_stop, *state_err;
    lv_obj_t *state_label, *step_label;
    lv_obj_t *force_name, *force_value;
    lv_obj_t *message, *info;
    lv_obj_t *start_btn;
    lv_obj_t *bypass_btn, *bypass_label;
    int8_t bypass_shown; /* what bypass_btn shows: 1 lit, 0 not, -1 not drawn yet */
    lv_obj_t *org_btn, *homed_lamp;
    int8_t homed_shown;  /* the same for the homed lamp on ORG */
    chart_t ch[N_CHARTS];
    uint32_t msg_at; /* when the last action wrote the message line, 0: long ago */
    int group;    /* which three enabled points the charts show */
    int followed; /* point the charts last jumped to */
    lv_timer_t *poll;
} s_m;

/* Details of one point (long press on its chart): the curve large, with a line at each zone, and the
 * force of every zone. */
static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *ov; /* NULL: closed */
    int point;
    chart_t ch;
    lv_obj_t *cell[INSPECT_ZONES_MAX], *val[INSPECT_ZONES_MAX], *lim[INSPECT_ZONES_MAX];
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

/* Long press on a chart: the details of its point (a short tap shows the next three points) */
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
    char stop[40] = "";
    if (q->stop_gf > 0.0f) {
        snprintf(stop, sizeof(stop), " or until %.0f gf", (double)q->stop_gf);
    }
    snprintf(t, sizeof(t),
             "X and A go to the point and the watch is held. Impact presses %.3f mm past %s%s at %.2f mm/s, and "
             "stops at %.0f gf at most; then the watch is released. Keep hands out of the machine.",
             (double)q->stroke_mm, q->from_contact ? "the contact" : "Start", stop, (double)q->press_mm_s,
             (double)q->limit_gf);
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
    lv_obj_set_style_pad_hor(b, 8, 0); /* the name of the point keeps its room */
    hmi_label(b, text, HMI_FS_SMALL, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, c);
    return b;
}

static lv_obj_t *corner_label(lv_obj_t *parent, lv_align_t align)
{
    lv_obj_t *l = hmi_label(parent, "", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(l, align, 0, 0);
    return l;
}

/* The chart of a point, growing to fill its card: force against time from the start of the press,
 * through End to the end of the release (a hill); the scale in the corners: top-left the force range,
 * along the bottom the time. A box per zone shows its allowed range. The large chart also gets a line
 * at each zone. */
static void chart_body(lv_obj_t *card, chart_t *c, bool big)
{
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    c->big = big;
    c->chart = lv_chart_create(area);
    lv_obj_set_size(c->chart, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_pad_all(c->chart, 0, 0);
    lv_obj_set_style_pad_bottom(c->chart, CHART_PAD_B, 0); /* room for the time labels */
    lv_obj_set_style_radius(c->chart, 0, 0);
    lv_obj_set_style_bg_opa(c->chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(c->chart, 0, 0);
    lv_obj_set_style_line_color(c->chart, lv_color_black(), 0);
    lv_obj_set_style_line_opa(c->chart, HMI_STROKE_OPA, 0);
    lv_obj_set_style_line_width(c->chart, big ? 3 : 2, LV_PART_ITEMS);
    lv_obj_set_style_width(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_clickable(c->chart, false);
    lv_chart_set_type(c->chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(c->chart, INSPECT_CURVE_BINS);
    lv_chart_set_div_line_count(c->chart, 5, big ? 0 : 5); /* large: the zone lines instead */
    c->release = lv_chart_add_series(c->chart, HMI_C(HMI_RING), LV_CHART_AXIS_PRIMARY_Y);
    c->press = lv_chart_add_series(c->chart, HMI_C(HMI_ACCENT), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_values(c->chart, c->release, LV_CHART_POINT_NONE);
    lv_chart_set_all_values(c->chart, c->press, LV_CHART_POINT_NONE);
    if (big) {
        for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
            c->zline[i] = hmi_box(area, -1, 0);
            lv_obj_set_style_bg_color(c->zline[i], lv_color_black(), 0);
            lv_obj_set_style_bg_opa(c->zline[i], LV_OPA_20, 0);
            lv_obj_set_hidden(c->zline[i], true);
        }
    }
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        c->gate[i] = hmi_box(area, -1, 0);
        lv_obj_set_style_bg_opa(c->gate[i], LV_OPA_20, 0);
        lv_obj_set_style_border_side(c->gate[i], LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_BOTTOM, 0);
        lv_obj_set_style_border_width(c->gate[i], 2, 0);
        lv_obj_set_hidden(c->gate[i], true);
    }
    c->ymax = corner_label(area, LV_ALIGN_TOP_LEFT);
    c->x0 = corner_label(area, LV_ALIGN_BOTTOM_LEFT);
    c->x1 = corner_label(area, LV_ALIGN_BOTTOM_MID);
    c->x2 = corner_label(area, LV_ALIGN_BOTTOM_RIGHT);
    c->empty = hmi_label(area, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(c->empty, LV_ALIGN_CENTER, 0, -CHART_PAD_B / 2);
    c->point = -2; /* set on the first update */
}

static void build_chart(lv_obj_t *row, chart_t *c)
{
    lv_obj_t *card = hmi_card(row, 8, 10, 4);
    lv_obj_set_width(card, 0);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_clickable(card, true);
    lv_obj_add_event_cb(card, next_group_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(card, chart_hold_cb, LV_EVENT_LONG_PRESSED, c);

    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->name = hmi_label(t, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_BODY, HMI_SEMIBOLD)));
    c->tag = hmi_tag(t, false);

    chart_body(card, c, false);

    lv_obj_t *srow = hmi_box(card, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(srow, LV_PCT(100));
    lv_obj_set_flex_align(srow, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->sum = hmi_label(srow, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_set_width(c->sum, 0);
    lv_obj_set_flex_grow(c->sum, 1);
    lv_label_set_long_mode(c->sum, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->sum, lv_font_get_line_height(hmi_font(HMI_FS_BODY, HMI_SEMIBOLD)));
    c->set_btn = small_button(srow, "Set Start", 34, set_cb, c);
    c->set_label = lv_obj_get_child(c->set_btn, 0);
    lv_obj_set_flex_grow(c->set_btn, 1); /* in place of the summary */
    hmi_show(c->set_btn, false);
    c->test_btn = small_button(srow, "Test", 34, test_cb, c);
    lv_obj_set_style_pad_hor(c->test_btn, 14, 0);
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

/* Bypass sensor: lit (amber) while the watch sensor is not checked. */
static void bypass_show(bool on)
{
    if (s_m.bypass_shown == (int8_t)on) {
        return;
    }
    s_m.bypass_shown = (int8_t)on;
    if (on) {
        lv_obj_set_style_bg_color(s_m.bypass_btn, HMI_C(HMI_CAUTION), 0);
        lv_obj_set_style_bg_opa(s_m.bypass_btn, LV_OPA_COVER, 0);
    } else { /* back to the control look */
        lv_obj_remove_local_style_prop(s_m.bypass_btn, LV_STYLE_BG_COLOR, 0);
        lv_obj_remove_local_style_prop(s_m.bypass_btn, LV_STYLE_BG_OPA, 0);
    }
    lv_obj_set_style_text_color(s_m.bypass_label, HMI_C(on ? HMI_WHITE : HMI_TEXT), 0);
}

/* ORG: lamp green and the button tinted while all three axes are homed. */
static void homed_show(bool on)
{
    if (s_m.homed_shown == (int8_t)on) {
        return;
    }
    s_m.homed_shown = (int8_t)on;
    hmi_lamp_set(s_m.homed_lamp, on, HMI_SUCCESS);
    if (on) {
        lv_obj_set_style_bg_color(s_m.org_btn, HMI_C(HMI_SUCCESS_BG), 0);
        lv_obj_set_style_bg_opa(s_m.org_btn, LV_OPA_COVER, 0);
    } else {
        lv_obj_remove_local_style_prop(s_m.org_btn, LV_STYLE_BG_COLOR, 0);
        lv_obj_remove_local_style_prop(s_m.org_btn, LV_STYLE_BG_OPA, 0);
    }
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
    s_m.org_btn = bottom_button(row, "ORG", -1, 0, 2, home_cb);
    s_m.homed_lamp = hmi_lamp(s_m.org_btn);
    lv_obj_move_to_index(s_m.homed_lamp, 0); /* before the label */
    s_m.homed_shown = -1;
    bottom_button(row, "Reset", -1, 0, 2, reset_cb);
    s_m.bypass_btn = hmi_control(row, 0, BTN_H);
    lv_obj_set_width(s_m.bypass_btn, 0);
    lv_obj_set_flex_grow(s_m.bypass_btn, 2);
    s_m.bypass_label = hmi_label(s_m.bypass_btn, "Bypass\nsensor", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_style_text_align(s_m.bypass_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(s_m.bypass_btn, bypass_cb, LV_EVENT_CLICKED, NULL);
    s_m.bypass_shown = -1;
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

/* Where a time (ms from the start of the press) and a force fall on the plot of a chart. The time
 * axis runs from t0_ms to t0_ms + span_ms: point j of the series is bin j after t0_ms (chart_draw). */
typedef struct {
    int32_t w, h;   /* plot area, px */
    float t0_ms;    /* the time at the left edge */
    float span_ms;  /* from the left edge to the right one */
    float ymax;     /* top of the force scale; the axis starts at -0.05 ymax (chart_draw) */
} plot_t;

static int32_t plot_x(const plot_t *p, float ms)
{
    const int32_t x = (int32_t)lroundf((ms - p->t0_ms) / p->span_ms * (float)p->w);
    return x < 0 ? 0 : x > p->w ? p->w : x;
}

/* What a chart shows of the curve (user, 2026-12-07): from VIEW_PAD_MS before the force first reached
 * the point's Contact force on the way in to VIEW_PAD_MS after it last fell below it on the way back,
 * and every zone; time 0 at that first reach. Before the force reaches it nothing is shown; a press that
 * never reached it is shown whole, from its start. While the press runs the end is expected (as long
 * back from End as in, after the dwell); it is set once the force has fallen below Contact force. */
#define VIEW_PAD_MS 100.0f

typedef struct {
    float from, to; /* ms from the start of the press */
    float zero;     /* time 0 of the axis labels */
} view_t;

static bool view_of(const inspect_press_t *q, view_t *v)
{
    const inspect_curve_t *c = &s_curve;
    const float bin = c->bin_ms, thr = q->contact_gf;
    if (!(bin > 0.0f)) {
        return false;
    }
    int first = -1, last = -1, data = -1;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const float in = c->press[b], back = c->release[b];
        data = isnan(in) && isnan(back) ? data : b;
        if (first < 0 && !isnan(in) && in >= thr) {
            first = b;
        }
        if ((!isnan(in) && in >= thr) || (!isnan(back) && back >= thr)) {
            last = b;
        }
    }
    const bool backing = !isnan(c->back_ms);
    if (first < 0) { /* not reached yet; or never: the whole press */
        v->from = 0.0f;
        v->to = c->end_ms;
        v->zero = 0.0f;
        return backing && data >= 0;
    }
    const float contact = (float)first * bin;
    v->zero = contact;
    v->from = contact - VIEW_PAD_MS;
    if (backing && data > last) {
        v->to = (float)(last + 1) * bin + VIEW_PAD_MS; /* fallen below it: samples after the last above */
    } else {
        const int mid = inspect_zones_in(q) - 1; /* the zone at End */
        float at_end = !isnan(c->at_end_ms) ? c->at_end_ms : mid >= 0 ? c->zone_ms[mid] : NAN;
        at_end = isnan(at_end) ? c->end_ms : at_end;
        const float back = backing ? c->back_ms : at_end + (float)q->dwell_ms;
        v->to = back + fmaxf(at_end - contact, 0.0f) + VIEW_PAD_MS;
    }
    /* every zone with its box */
    const float half = q->press_mm_s > 0.0f ? 0.5f * inspect_zone_step_mm(q) / q->press_mm_s * 1000.0f : 0.0f;
    for (int i = 0; i < q->n_zones && i < INSPECT_ZONES_MAX; i++) {
        if (!isnan(c->zone_ms[i])) {
            v->from = fminf(v->from, c->zone_ms[i] - half);
            v->to = fmaxf(v->to, c->zone_ms[i] + half);
        }
    }
    v->from = fmaxf(v->from, 0.0f);
    v->to = fminf(v->to, fmaxf(c->end_ms, v->from + 2.0f * bin));
    return true;
}

/* A time on the axis, s, with no "-0.00" */
static void time_text(char *t, size_t n, float ms, bool unit)
{
    const float s = fabsf(ms) < 5.0f ? 0.0f : ms / 1000.0f;
    snprintf(t, n, fabsf(s) < 9.995f ? (unit ? "%.2f s" : "%.2f") : (unit ? "%.1f s" : "%.1f"), (double)s);
}

static int32_t plot_y(const plot_t *p, float gf)
{
    gf = fminf(fmaxf(gf, -0.05f * p->ymax), p->ymax);
    return (int32_t)lroundf((p->ymax - gf) / (1.05f * p->ymax) * (float)p->h);
}

/* The result of the point, judged with the zones it has now (a result from before the number of
 * zones changed is left out) */
static bool judged_now(const inspect_press_t *q, const inspect_result_t *r)
{
    return r->verdict != INSPECT_V_NONE && r->n_zones == q->n_zones;
}

/* The allowed range of each zone: a box at the time Impact passes it, from Min to Max (from 0 without a
 * Min), grey before a result, then green in range and red out of it. The large chart also gets a line
 * at each zone. */
static void zones_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r, bool any, float ymax,
                       float t0_ms, float span_ms)
{
    lv_obj_update_layout(c->chart);
    const plot_t p = {lv_obj_get_width(c->chart), lv_obj_get_height(c->chart) - CHART_PAD_B, t0_ms, span_ms, ymax};
    const bool on = any && span_ms > 0.0f && p.w > 0 && p.h > 0;
    const bool judged = judged_now(q, r);
    /* boxes half as wide as the time between two zones */
    const float step_ms = q->press_mm_s > 0.0f ? inspect_zone_step_mm(q) / q->press_mm_s * 1000.0f : 0.0f;
    int32_t bw = on ? (int32_t)lroundf(0.5f * step_ms / span_ms * (float)p.w) : 0;
    bw = bw < 5 ? 5 : bw;
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        const bool zone = on && i < q->n_zones && !isnan(s_curve.zone_ms[i]) && s_curve.zone_ms[i] >= t0_ms &&
                          s_curve.zone_ms[i] <= t0_ms + span_ms;
        const bool bad = judged && (r->zone_bad & (1u << i));
        const inspect_zone_t *z = zone ? &q->zone[i] : NULL; /* i < n_zones <= INSPECT_ZONES_N_MAX */
        const int32_t x = zone ? plot_x(&p, s_curve.zone_ms[i]) : 0;
        const bool gate = zone && inspect_zone_set(z);
        lv_obj_set_hidden(c->gate[i], !gate);
        if (gate) {
            const int32_t y1 = plot_y(&p, z->max_gf), y0 = plot_y(&p, z->min_gf);
            const uint32_t color = !judged ? HMI_TEXT_2 : bad ? HMI_CRITICAL : HMI_SUCCESS;
            lv_obj_set_pos(c->gate[i], x - bw / 2, y1);
            lv_obj_set_size(c->gate[i], bw, y0 - y1 < 4 ? 4 : y0 - y1);
            lv_obj_set_style_bg_color(c->gate[i], HMI_C(color), 0);
            lv_obj_set_style_border_color(c->gate[i], HMI_C(color), 0);
        }
        if (!c->big) {
            continue;
        }
        lv_obj_set_hidden(c->zline[i], !zone);
        if (zone) {
            lv_obj_set_pos(c->zline[i], x, 0);
            lv_obj_set_size(c->zline[i], 1, p.h);
        }
    }
}

static void zones_hide(chart_t *c)
{
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        lv_obj_set_hidden(c->gate[i], true);
        if (c->big) {
            lv_obj_set_hidden(c->zline[i], true);
        }
    }
}

static void chart_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r)
{
    float top = 0.0f;
    view_t v = {0.0f, 0.0f, 0.0f};
    const bool any = view_of(q, &v);
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        if (!isnan(s_curve.press[b])) {
            top = fmaxf(top, s_curve.press[b]);
        }
        if (!isnan(s_curve.release[b])) {
            top = fmaxf(top, s_curve.release[b]);
        }
    }
    for (int i = 0; i < q->n_zones; i++) {
        top = fmaxf(top, q->zone[i].max_gf);
    }
    /* gf x 10 on the chart; a little room under 0 for the noise of the load cell */
    const float ymax = nice_max(top * 1.08f);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, (int32_t)lroundf(-ymax * 0.5f),
                            (int32_t)lroundf(ymax * 10.0f));
    /* The time axis over the view (view_of): point j at bin s0 + j, as many as that takes */
    const float bin = s_curve.bin_ms;
    int s0 = any ? (int)floorf(v.from / bin) : 0;
    s0 = s0 < 0 ? 0 : s0 > INSPECT_CURVE_BINS - 2 ? INSPECT_CURVE_BINS - 2 : s0;
    int n = any ? (int)ceilf((v.to - (float)s0 * bin) / bin) + 1 : 2;
    n = n < 2 ? 2 : n > INSPECT_CURVE_BINS - s0 ? INSPECT_CURVE_BINS - s0 : n;
    const float t0_ms = (float)s0 * bin, span_ms = (float)(n - 1) * bin;
    if ((int)lv_chart_get_point_count(c->chart) != n) {
        lv_chart_set_point_count(c->chart, (uint32_t)n);
    }
    for (int k = 0; k < 2; k++) {
        const float *src = k ? s_curve.release : s_curve.press;
        for (int j = 0; j < n; j++) {
            const int b = s0 + j;
            float y = any ? src[b] : NAN;
            /* the way back starts on the last point of the way in: one line through the turn */
            if (any && k && isnan(y) && j + 1 < n && !isnan(src[b + 1])) {
                y = s_curve.press[b];
            }
            s_ys[j] = isnan(y) ? LV_CHART_POINT_NONE : (int32_t)lroundf(y * 10.0f);
        }
        lv_chart_set_series_values(c->chart, k ? c->release : c->press, s_ys, (size_t)n);
    }
    char t[24];
    time_text(t, sizeof(t), t0_ms - v.zero, false);
    hmi_set_text(c->x0, any ? t : "");
    time_text(t, sizeof(t), t0_ms + span_ms / 2.0f - v.zero, false);
    hmi_set_text(c->x1, any ? t : "");
    time_text(t, sizeof(t), t0_ms + span_ms - v.zero, true);
    hmi_set_text(c->x2, any ? t : "");
    snprintf(t, sizeof(t), "%.0f gf", (double)ymax);
    hmi_set_text(c->ymax, t);
    const bool pressing = !any && bin > 0.0f && s_v.seq.busy && s_v.seq.point == c->point; /* not yet touched */
    hmi_set_text(c->empty, any ? "" : pressing ? "Pressing" : "Waiting for the press");
    zones_draw(c, q, r, any, ymax, t0_ms, span_ms);
}

/* Under a small chart: the zones out of range, else that all are in, or only measured */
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
        snprintf(t, sizeof(t), "%d zones", q->n_zones);
    } else if (r->no_contact) {
        snprintf(t, sizeof(t), "Not touched");
        color = HMI_CRITICAL;
    } else if (r->zone_bad) {
        int bad = 0;
        for (int i = 0; i < r->n_zones; i++) {
            bad += (r->zone_bad >> i) & 1u;
        }
        size_t n = (size_t)snprintf(t, sizeof(t), "NG zone%s", bad > 1 ? "s" : "");
        for (int i = 0, k = 0; i < r->n_zones && n < sizeof(t) - 1; i++) {
            if (r->zone_bad & (1u << i)) {
                n += (size_t)snprintf(t + n, sizeof(t) - n, "%s %d", k++ ? "," : "", i + 1);
            }
        }
        color = HMI_CRITICAL;
    } else if (r->verdict == INSPECT_V_OK) {
        snprintf(t, sizeof(t), "%d zones OK", r->n_zones);
        color = HMI_SUCCESS;
    } else {
        snprintf(t, sizeof(t), "%d zones measured", r->n_zones);
    }
    hmi_set_text(c->sum, t);
    lv_obj_set_style_text_color(c->sum, HMI_C(color), 0);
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
        hmi_set_text(c->x2, "");
        if (c->sum) {
            hmi_set_text(c->sum, "");
        }
        zones_hide(c);
        return;
    }
    snprintf(t, sizeof(t), "%d  %s", point + 1, s_r.pt[point].name);
    hmi_set_text(c->name, t);
    const inspect_press_t *q = &s_r.pt[point].press;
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

/* A force as the charts write it; a limit without decimals when it has none */
static void gf_text(char *t, size_t n, float v)
{
    snprintf(t, n, fabsf(v) < 99.95f ? "%.1f" : "%.0f", (double)v);
}

static void limit_text(char *t, size_t n, float v)
{
    snprintf(t, n, v == roundf(v) ? "%.0f" : "%.1f", (double)v);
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
    const bool judged = judged_now(q, r);
    char t[96];
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        lv_obj_set_hidden(s_dt.cell[i], i >= q->n_zones);
        if (i >= q->n_zones) {
            continue;
        }
        const inspect_zone_t *z = &q->zone[i];
        const bool set = inspect_zone_set(z);
        const bool have = judged && (r->zone_have & (1u << i)), bad = judged && (r->zone_bad & (1u << i));
        gf_text(t, sizeof(t), r->zone_gf[i]);
        hmi_set_text(s_dt.val[i], have ? t : NONE);
        lv_obj_set_style_text_color(s_dt.val[i], HMI_C(bad ? HMI_CRITICAL : have ? HMI_TEXT : HMI_TEXT_2), 0);
        if (set) {
            char lo[12], hi[12];
            limit_text(lo, sizeof(lo), z->min_gf);
            limit_text(hi, sizeof(hi), z->max_gf);
            snprintf(t, sizeof(t), "%s\xE2\x80\x93%s", lo, hi);
        } else {
            snprintf(t, sizeof(t), "No limit");
        }
        hmi_set_text(s_dt.lim[i], t);
        lv_obj_set_style_bg_color(s_dt.cell[i], HMI_C(bad ? HMI_CRITICAL_BG : have && set ? HMI_SUCCESS_BG : 0xF0F0F0), 0);
    }
    const int in = inspect_zones_in(q);
    size_t n = in == q->n_zones ? (size_t)snprintf(t, sizeof(t), "Zone 1 at End")
                                : (size_t)snprintf(t, sizeof(t), "Zones every %.3f mm: 1-%d in, %d-%d back",
                                                   (double)inspect_zone_step_mm(q), in, in + 1, q->n_zones);
    if (judged && r->no_contact) {
        snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Not touched");
    } else if (judged) {
        n += (size_t)snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Peak %.1f gf \xC2\xB7 Contact %+.3f mm",
                              (double)r->peak_gf, (double)contact_now_mm(p, r));
        if (r->limit_hit && n < sizeof(t)) {
            snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Limit at %+.3f mm", (double)r->limit_mm);
        }
    }
    hmi_set_text(s_dt.note, t);
}

static void details_open(int point)
{
    if (s_dt.ov || point < 0 || point >= s_r.n_points) {
        return;
    }
    memset(&s_dt, 0, sizeof(s_dt));
    s_dt.point = point;
    s_dt.ov = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_dt.ov);
    lv_obj_set_size(s_dt.ov, LV_PCT(100), LV_PCT(100));
    lv_obj_set_scrollable(s_dt.ov, false);
    lv_obj_set_clickable(s_dt.ov, true);
    lv_obj_set_style_bg_color(s_dt.ov, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_dt.ov, LV_OPA_30, 0);

    lv_obj_t *card = hmi_card(s_dt.ov, 10, 16, 6);
    lv_obj_set_size(card, 780, 466);
    lv_obj_center(card);
    chart_t *c = &s_dt.ch;
    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->name = hmi_label(t, "", HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_HEAD, HMI_SEMIBOLD)));
    c->tag = hmi_tag(t, false);

    chart_body(card, c, true);

    /* The force of every zone: number, average, allowed range */
    lv_obj_t *cells = hmi_box(card, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(cells, LV_PCT(100));
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        lv_obj_t *cell = hmi_box(cells, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(cell, 0);
        lv_obj_set_flex_grow(cell, 1);
        lv_obj_set_flex_align(cell, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(cell, 4, 0);
        lv_obj_set_style_pad_ver(cell, 3, 0);
        char no[12];
        snprintf(no, sizeof(no), "%d", i + 1);
        hmi_label(cell, no, HMI_FS_SMALL, HMI_SEMIBOLD, HMI_TEXT_2);
        s_dt.val[i] = hmi_label(cell, "", HMI_FS_LARGE, HMI_SEMIBOLD, HMI_TEXT);
        s_dt.lim[i] = hmi_label(cell, "", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
        s_dt.cell[i] = cell;
    }

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_dt.note = hmi_label(row, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_dt.note, 0);
    lv_obj_set_flex_grow(s_dt.note, 1);
    c->set_btn = small_button(row, "Set Start", HMI_TOUCH_H, set_cb, c);
    c->set_label = lv_obj_get_child(c->set_btn, 0);
    lv_obj_set_style_pad_hor(c->set_btn, 18, 0);
    hmi_show(c->set_btn, false);
    c->test_btn = small_button(row, "Test", HMI_TOUCH_H, test_cb, c);
    lv_obj_set_style_pad_hor(c->test_btn, 28, 0);
    lv_obj_t *b = hmi_filled_button(row, HMI_TOUCH_H, HMI_ACCENT, 4);
    lv_obj_set_width(b, 140);
    hmi_label(b, "Close", HMI_FS_BODY, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, details_close_cb, LV_EVENT_CLICKED, NULL);
    details_update();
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

    const bool ng = strcmp(s.title, "NG") == 0, ok = strcmp(s.title, "OK") == 0;
    const bool ready = strcmp(s.title, "Ready") == 0; /* a start would be taken: green */
    const bool err = st->state == INSPECT_ST_ERROR || ng;
    lv_obj_set_style_text_color(s_m.state_label, HMI_C(ng ? HMI_CRITICAL : ok || ready ? HMI_SUCCESS : HMI_TEXT), 0);
    lv_obj_set_style_bg_color(s_m.state_disc,
                              HMI_C(err ? HMI_CRITICAL_BG : st->busy || ready ? HMI_SUCCESS_BG : 0xEFEFEF), 0);
    lv_obj_set_hidden(s_m.state_play, !st->busy && !ready);
    lv_obj_set_hidden(s_m.state_stop, st->busy || err || ready);
    homed_show(all_homed());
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
    /* Tact time: counts while a cycle runs, then the last cycle over all points that ended */
    const uint32_t tact = st->busy && st->run == INSPECT_RUN_CYCLE && !st->test ? st->run_ms : st->tact_ms;
    if (tact) {
        len += (size_t)snprintf(t + len, sizeof(t) - len, "Tact %.1f s \xC2\xB7 ", tact / 1000.0);
    } else {
        len += (size_t)snprintf(t + len, sizeof(t) - len, "Tact " NONE " \xC2\xB7 ");
    }
    len += (size_t)snprintf(t + len, sizeof(t) - len, "OK %lu \xC2\xB7 NG %lu \xC2\xB7 Counter %lu",
                            (unsigned long)s_res.ok, (unsigned long)s_res.ng, (unsigned long)s_res.total);
    hmi_set_text(s_m.info, t);

    /* Message line: what a button said, for a moment; else the missing disk, else the QR code */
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

    while (k < N_CHARTS) {
        chart_update(&s_m.ch[k++], -1);
    }
    if (s_dt.ov) {
        details_update();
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
    details_close(); /* it lies on the top layer, not on the page */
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
