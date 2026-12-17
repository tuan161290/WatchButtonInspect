/*
 * Main page of the watch button machine (replaces the demo Main page of EthercatHMI): state of the
 * inspection sequence, the force curve of three points, the live force, and the operator buttons
 * ORG (home), Reset, Start and Stop. The recipe (watch model) is picked from the header.
 *
 * Everything goes through components/inspect (inspect.h) and components/loadcell (loadcell.h);
 * the page only reads their state and starts runs. The title-bar state chip follows the sequence
 * on every page (hmi_inspect_tick(), called by the shell timer).
 *
 * Layout (the user's boss, 2026-12-14: the top row kept to a few values, the watch picture larger and the
 * point cards narrower, the buttons lower, the text a size smaller; before that the B + C mockup of the
 * canvas "Màn Home tối giản", 2026-12-14, and v3 of 2026-12-07/08), top to bottom:
 *   - top row, two frames (user, 2026-12-14): the verdict, Live force and Tact time; Total, OK and NG;
 *     the values of a frame parted by thin lines;
 *   - the verdict (user, 2026-12-14: OK and NG only, no log of the points or steps, no "Running"):
 *     after a cycle OK or NG, large, on green or red; else a dash. While a run goes a bar fills along its
 *     bottom from 0 at Start to 100 % at the end (run_progress: against the last tact time; homing:
 *     back and forth). What keeps a start from running is said in a dialog (below);
 *   - each point card has its tact time top right of its chart (user, 2026-12-14; inspect_result_t.ms),
 *     counting while the point is worked on;
 *   - Tact time (user, 2026-12-06, inspect_status_t.tact_ms): counts while a cycle runs, then the last
 *     cycle over all points that ended; under it "Prev", the cycle before the one shown (the boss: before
 *     and after);
 *   - Total, OK and NG (the share of the total under OK and NG);
 *   - the watch seen from the top (hmi_watch_img) under the recipe (watch model) combo: a
 *     numbered dot on the button of each point (WATCH_MARKS: P1 the crown, P2 and P3 the side keys,
 *     user 2026-12-14), green OK, red NG, grey not yet; the point being pressed blinks (and so does
 *     the "Now" tag of its card);
 *   - three point cards with their chart (a green band: the Max Force range when it is set), force (gf) in the order it was measured (user, 2026-12-07;
 *     until then against the Impact position, which folded the release back over the press), its
 *     horizontal axis read in mm (user, 2026-12-09, as "mm" on the chart web page): labels where Impact
 *     passes each step of the position scale, from the contact, deeper on the way in, back on the way
 *     out, the turn with its value; the line runs on and does not turn back with Impact. It goes
 *     from shortly before the force reaches the point's Contact force to
 *     shortly after it falls below it again (view_of), drawn while the cycle presses (inspect_curve():
 *     pressing and standing at End in the accent colour, releasing in grey), each with its point and
 *     OK, NG or Now; the card of an NG point has a red stroke, the point being pressed an accent one;
 *   - the operator buttons ORG, Reset, Bypass sensor, Start and Stop along the bottom (user, 2026-12-13;
 *     2026-12-08: Start and Bypass sensor stay on the screen).
 * The result of the last cycle stands until the next start. The charts show three enabled points at a time: they follow the
 * cycle, and a short tap on one shows the next three. Dry run and Unload are left out for now (console
 * 'insp dry', 'insp goto load').
 *
 * Click and Linear (user, 2026-12-08, the customer's method; inspect_recipe.h; until then the force
 * was judged in zones): a Click point shows a dot at A (the top) and B (the bottom of the click) with
 * their force, and under the chart the Click Rate (A - B) / A, green below the limit, red otherwise; a long
 * press opens the details: the curve large with A and B, and Max A, Min B and the percent. A Linear
 * point is measured, not judged: "Measured" and its peak; its details give the peak, the travel past
 * the contact and the contact.
 *
 * Start refused (user, 2026-12-14): when Start, or the two START buttons of the machine (panel.c,
 * panel_last_refusal(), seen on every page by the shell timer), start nothing, a dialog says what is
 * missing and what to do: no watch on the sensor, not homed, E-stop, a drive fault, the QR code, ...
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
#define TOP_H       HMI_S(70)  /* the state and the values */
#define STATE_GROW  3          /* share of a frame's width: the verdict */
#define TILE_GROW   2          /* each value */
#define RUN_BAR_HOLD_MS 1500 /* the run bar stands full that long after a run reached its end */
#define RUN_BAR_H   HMI_S(5)   /* the bar along the bottom of the verdict while a run goes */
#define TILE_CAP_PX HMI_S(13)  /* what a value is, its unit */
#define TILE_VAL_PX HMI_S(23)
#define TILE_SUB_PX HMI_S(12)  /* the second value under it */
#define BOTTOM_H    HMI_S(56)  /* the operator buttons */
#define SIDE_BTN_W  HMI_S(108) /* ORG, Reset, Bypass sensor; Start and Stop share the rest */
#define BTN_TEXT_PX HMI_S(14)  /* their labels */
#define RECIPE_H    HMI_S(30)
#define PIC_PAD     HMI_S(6)   /* around the watch picture in its card */
#define PIC_W       HMI_S(347) /* card of the watch picture, 1.5 times the 231 of before (user, 2026-12-14) */
#define MARK_D      HMI_S(24)  /* a point's dot on the picture */
#define BLINK_MS    400        /* the point being pressed: on, off */
#define CARD_PAD_V  HMI_S(8)   /* a point card */
#define CARD_PAD_H  HMI_S(10)
#define NONE        "\xE2\x80\x94"
#define CHART_PAD_B HMI_S(14) /* under the plot: the position labels */
#define N_TICKS     14 /* position labels under a chart, at most */
#define SMALL_BTN_H HMI_S(28) /* Test, Set Start on a card */
#define SMALL_PX    HMI_S(12) /* the small labels of a card's chart */

/* Where the buttons are on hmi_watch_img, as fractions of its width and height (found from the teal of
 * the buttons in watch_top.png): P1 the crown, top right; P2 the side key top left; P3 the side key
 * bottom left (user, 2026-12-14). Points after these have no dot. Since 2026-12-15 (user) the dot sits
 * beside its button, to the side sx by MARK_OFF_X (sy x MARK_OFF_Y up or down), so the button stays in sight, and the
 * OK or NG of the point is shown further out on the side sx. */
static const struct {
    float x, y;
    int8_t sx, sy;
} WATCH_MARKS[] = {{0.753f, 0.061f, 1, 0}, {0.283f, 0.060f, -1, 0}, {0.282f, 0.946f, -1, 0}};
#define MARK_OFF_X HMI_S(34) /* sideways: there is no room above and under the picture */
#define MARK_OFF_Y HMI_S(12)
#define N_MARKS (int)(sizeof(WATCH_MARKS) / sizeof(WATCH_MARKS[0]))

typedef struct {
    lv_obj_t *card, *num; /* small charts only: the card (its stroke) and "P1" */
    int8_t look;          /* card_look() drawn: 0 plain, 1 pressed now, 2 NG; -1 none yet */
    lv_obj_t *name, *tag, *chart, *empty, *ymax;
    lv_obj_t *tick[N_TICKS], *grid[N_TICKS]; /* position labels under the plot, their vertical lines */
    lv_obj_t *mark[2], *mark_label[2]; /* Click: a dot at A (the top) and B (the bottom of the click) */
    lv_obj_t *band;                    /* Click: the Max Force range, green behind the curve */
    lv_obj_t *sum;                     /* small chart: the click ratio, the peak, or why NG */
    lv_obj_t *time;                    /* small chart: the time on the point, "3.2 s", top right (its tact time) */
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
static EXT_RAM_BSS_ATTR int32_t s_ys[INSPECT_CURVE_BINS];

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *recipe_btn, *recipe_label, *recipe_icon;
    lv_obj_t *ok_value, *ng_value, *ok_share, *ng_share, *total_value, *total_under, *pages; /* "Points 1-3 of 5" */
    lv_obj_t *tact_value, *tact_under;
    lv_obj_t *mark[N_MARKS], *mark_num[N_MARKS]; /* the dots on the watch picture */
    lv_obj_t *mark_tag[N_MARKS];                 /* OK or NG beside a dot */
    int8_t mark_res[N_MARKS];                    /* what mark_tag shows: 0 none, 1 OK, 2 NG; -1 not yet */
    uint32_t mark_color[N_MARKS];                /* drawn, 0: not yet */
    lv_obj_t *bar; /* the state */
    lv_obj_t *big;     /* OK or NG, large; else a dash */
    lv_obj_t *run_bar; /* along its bottom while a run goes */
    lv_obj_t *force_name, *force_value, *force_under;
    int8_t bar_shown; /* bar_kind_t drawn, -1: none yet */
    bool run_was_busy;   /* run_bar: a run went at the last update */
    bool run_had_point;  /* run_bar: the run has reached a point (point -1 again: on its way out) */
    uint32_t run_end_at; /* run_bar: the run ended, the bar stands full until RUN_BAR_HOLD_MS after; 0: not */
    lv_obj_t *start_btn, *start_icon, *start_label;
    lv_obj_t *bypass_btn, *bypass_icon, *bypass_label;
    int8_t bypass_shown; /* what bypass_btn shows: 1 lit, 0 not, -1 not drawn yet */
    lv_obj_t *org_btn, *org_label, *org_icon, *homed_dot;
    int8_t homed_shown;  /* the same for the homed dot on ORG */
    int8_t busy_shown;   /* Start, ORG and the recipe shown as unavailable while a run is busy */
    chart_t ch[N_CHARTS];
    int group;    /* which three enabled points the charts show */
    int followed; /* point the charts last jumped to */
    lv_timer_t *poll;
} s_m;

/* Details of one point (long press on its chart): the curve large, and three values under it (Click:
 * Max A, Min B, Click Rate = (A - B) / A; Linear: peak, travel, contact). */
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

/* Tact time of the last cycle and of the one before (the user's boss, 2026-12-14: before and after),
 * followed on every page by the shell timer */
static struct {
    uint32_t last, prev; /* ms, 0: none */
} s_tact;

static void tact_follow(void)
{
    if (s_v.seq.tact_ms != s_tact.last) {
        s_tact.prev = s_tact.last;
        s_tact.last = s_v.seq.tact_ms;
    }
}

/* ---- Start refused: what is missing (user, 2026-12-14) ---- */

/* What keeps a run from starting, and what to do, for the dialog */
static void refusal_text(int kind, int err, const char *why, char *t, size_t n)
{
    switch (kind) {
    case PANEL_REFUSED_TWO_HAND:
        snprintf(t, n, "The two START buttons were not pressed together.\nPress both at the same time.");
        return;
    case PANEL_REFUSED_STOP:
        snprintf(t, n, "STOP or the emergency stop is active.\nRelease it, then start again.");
        return;
    case PANEL_REFUSED_FORCED:
        snprintf(t, n, "The outputs are forced from the IO monitor.\nEnd the force mode there first.");
        return;
    default:
        break;
    }
    switch (err) {
    case INSPECT_ERR_NO_WATCH:
        snprintf(t, n, "No watch: the sensor does not see one.\nPut the watch in the fixture, seated flat against "
                       "its stops (a watch set askew can miss the sensor), then press Start.");
        break;
    case INSPECT_ERR_NOT_HOMED:
        snprintf(t, n, "Not every axis is homed.\nPress ORG, then Start.");
        break;
    case INSPECT_ERR_EMERGENCY:
        snprintf(t, n, "The emergency stop is pressed.\nRelease it, press Reset, then ORG.");
        break;
    case INSPECT_ERR_AXIS_FAULT:
        snprintf(t, n, "A servo drive is in fault.\nPress Reset, then ORG.");
        break;
    case INSPECT_ERR_AXIS_OFF:
        snprintf(t, n, "A servo is off.\nPress ORG.");
        break;
    case INSPECT_ERR_BUS:
    case INSPECT_ERR_AXIS_MISSING:
        snprintf(t, n, "EtherCAT is not running, or an axis is missing.\nCheck the power and cables of the drives "
                       "(Settings > EtherCAT).");
        break;
    case INSPECT_ERR_BUSY:
        snprintf(t, n, "A run is in progress, or an error waits.\nWait for the run to end, or press Reset.");
        break;
    case INSPECT_ERR_NO_CODE:
        snprintf(t, n, "No QR code scanned.\nScan the QR code of the watch, then press Start.");
        break;
    case INSPECT_ERR_NO_FORCE:
        snprintf(t, n, "No load cell reading.\nCheck the load cell (Settings > Load cell).");
        break;
    case INSPECT_ERR_RECIPE:
        snprintf(t, n, "The recipe is not complete%s%s.\nCheck the points in Teaching.", why && *why ? ": " : "",
                 why ? why : "");
        break;
    default:
        snprintf(t, n, "%s%s%s.", inspect_err_text((uint8_t)err), why && *why ? ": " : "", why ? why : "");
        break;
    }
}

/* The dialog, unless one is open already (a START held again does not stack them) */
static void refusal_show(const char *title, int kind, int err, const char *why)
{
    if (lv_obj_get_child_count(lv_layer_top()) > 0) {
        return;
    }
    char t[256];
    refusal_text(kind, err, why, t, sizeof(t));
    hmi_confirm(title, t, "OK", false, NULL, NULL);
}

void hmi_inspect_tick(void)
{
    inspect_view(&s_v);
    tact_follow();
    const state_t s = state_of();
    hmi_shell_set_status(s.title, s.kind);
    /* A start refused by the START buttons of the machine, on whatever page is shown */
    static bool seen_init;
    static uint32_t seen;
    panel_refusal_t rf;
    panel_last_refusal(&rf);
    if (seen_init && rf.seq != seen) {
        refusal_show("Cannot start", rf.kind, rf.err, rf.why);
    }
    seen = rf.seq;
    seen_init = true;
}

/* ---- Actions ---- */

static void run(uint8_t kind, int8_t point, const char *title)
{
    const inspect_request_t rq = {.run = kind, .point = point};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    if (err != INSPECT_ERR_NONE) {
        refusal_show(title, PANEL_REFUSED_RUN, err, why);
    }
}

static void start_cb(lv_event_t *e)
{
    (void)e;
    run(INSPECT_RUN_CYCLE, -1, "Cannot start");
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    inspect_stop();
}

static void home_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        run(INSPECT_RUN_HOME, -1, "Cannot home");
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
}

static void recipe_pick_cb(int index, void *user)
{
    (void)user;
    if (inspect_recipe_select((uint8_t)index) != ESP_OK) {
        hmi_confirm("Recipe not changed", "A run is in progress: wait for it to end.", "OK", false, NULL, NULL);
    }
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

/* A value in its frame: what it is, the value (and its unit), a second value under it.
 * @return the caption */
static lv_obj_t *tile(lv_obj_t *row, const char *caption, const char *unit, uint32_t color, lv_obj_t **value,
                      lv_obj_t **under)
{
    lv_obj_t *t = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0); /* a part of its frame */
    lv_obj_set_style_pad_ver(t, HMI_S(5), 0);
    lv_obj_set_style_pad_hor(t, HMI_S(12), 0);
    lv_obj_set_size(t, 0, LV_PCT(100));
    lv_obj_set_flex_grow(t, TILE_GROW);
    /* caption, value and the line under it centred in the tile (user, 2026-12-14) */
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *cap = hmi_label(t, caption, TILE_CAP_PX, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *v = hmi_box(t, LV_FLEX_FLOW_ROW, HMI_S(3));
    lv_obj_set_flex_align(v, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    *value = hmi_label(v, "", TILE_VAL_PX, HMI_SEMIBOLD, color);
    if (unit) {
        lv_obj_t *u = hmi_label(v, unit, TILE_CAP_PX, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_style_pad_bottom(u, HMI_S(3), 0); /* on the baseline of the value */
    }
    *under = hmi_label(t, "", TILE_SUB_PX, HMI_REGULAR, HMI_TEXT_2);
    return cap;
}

/* The watch picture under the recipe combo; a numbered dot on the button of each point */
static void build_picture(lv_obj_t *row)
{
    lv_obj_t *card = hmi_card(row, PIC_PAD, PIC_PAD, HMI_S(5));
    lv_obj_set_size(card, PIC_W, LV_PCT(100));

    s_m.recipe_btn = hmi_control(card, LV_PCT(100), RECIPE_H);
    lv_obj_set_style_pad_left(s_m.recipe_btn, HMI_S(10), 0);
    lv_obj_set_style_pad_right(s_m.recipe_btn, HMI_S(8), 0);
    lv_obj_set_style_pad_column(s_m.recipe_btn, HMI_S(6), 0);
    s_m.recipe_label = hmi_label(s_m.recipe_btn, "", HMI_S(14), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_m.recipe_label, 0);
    lv_obj_set_flex_grow(s_m.recipe_label, 1);
    lv_label_set_long_mode(s_m.recipe_label, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.recipe_label, lv_font_get_line_height(hmi_font(HMI_S(14), HMI_SEMIBOLD)));
    s_m.recipe_icon = hmi_icon(s_m.recipe_btn, HMI_ICON_CHEVRON_DOWN, HMI_S(13), HMI_TEXT_2);
    lv_obj_add_event_cb(s_m.recipe_btn, recipe_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    /* the picture in the middle of a box as wide as the card: the dots and their OK or NG beside it
     * stay inside the box (overflow drawing was cut at the picture's edges) */
    lv_obj_t *pic = hmi_box(area, -1, 0);
    const int32_t w = hmi_watch_img.header.w, h = hmi_watch_img.header.h;
    const int32_t x0 = (PIC_W - 2 * PIC_PAD - w) / 2; /* the picture's left edge in the box */
    lv_obj_set_size(pic, LV_PCT(100), h);
    lv_obj_align(pic, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_overflow_visible(pic, true);
    lv_obj_set_overflow_visible(area, true);
    lv_obj_t *img = lv_image_create(pic);
    lv_image_set_src(img, &hmi_watch_img);
    lv_obj_set_pos(img, x0, 0);
    for (int i = 0; i < N_MARKS; i++) {
        lv_obj_t *m = hmi_box(pic, -1, 0);
        lv_obj_set_size(m, MARK_D, MARK_D);
        lv_obj_set_pos(m, x0 + (int32_t)lroundf(WATCH_MARKS[i].x * (float)w) - MARK_D / 2 + WATCH_MARKS[i].sx * MARK_OFF_X,
                       (int32_t)lroundf(WATCH_MARKS[i].y * (float)h) - MARK_D / 2 + WATCH_MARKS[i].sy * MARK_OFF_Y);
        lv_obj_set_style_radius(m, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(m, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(m, HMI_C(HMI_WHITE), 0);
        lv_obj_set_style_border_width(m, HMI_S(2), 0);
        char t[4];
        snprintf(t, sizeof(t), "%d", i + 1);
        s_m.mark_num[i] = hmi_label(m, t, HMI_S(14), HMI_SEMIBOLD, HMI_WHITE);
        lv_obj_center(s_m.mark_num[i]);
        s_m.mark[i] = m;
        lv_obj_set_hidden(m, true);
        s_m.mark_tag[i] = hmi_badge(pic);
        lv_obj_set_hidden(s_m.mark_tag[i], true);
        s_m.mark_res[i] = -1;
    }
    s_m.pages = hmi_label(area, "", SMALL_PX, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(s_m.pages, LV_ALIGN_BOTTOM_RIGHT, 0, 0);
}

/* The dot of each point on the picture: its result; the point being pressed blinks */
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
        const inspect_result_t *r = &st->res[i];
        const bool cur = st->busy && st->point == i;
        /* OK or NG beside the dot once the point is judged */
        const int8_t res = !shown || cur || r->status != INSPECT_RES_DONE ? 0
                           : r->verdict == INSPECT_V_OK                  ? 1
                           : r->verdict == INSPECT_V_NG                  ? 2
                                                                         : 0;
        if (res != s_m.mark_res[i]) {
            s_m.mark_res[i] = res;
            lv_obj_t *tag = s_m.mark_tag[i];
            lv_obj_set_hidden(tag, res == 0);
            if (res) {
                hmi_tag_set(tag, res == 1 ? "OK" : "NG", res == 1 ? HMI_SUCCESS : HMI_CRITICAL, HMI_WHITE);
                lv_obj_update_layout(tag);
                lv_obj_align_to(tag, s_m.mark[i], WATCH_MARKS[i].sx > 0 ? LV_ALIGN_OUT_RIGHT_MID : LV_ALIGN_OUT_LEFT_MID,
                                WATCH_MARKS[i].sx * HMI_S(4), 0);
            }
        }
        if (!shown) {
            continue;
        }
        uint32_t c = HMI_RING; /* not pressed yet */
        if (cur) {
            c = HMI_ACCENT;
        } else if (r->status == INSPECT_RES_FAILED ||
                   (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG)) {
            c = HMI_CRITICAL;
        } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_OK) {
            c = HMI_SUCCESS;
        } else if (r->status == INSPECT_RES_DONE) {
            c = HMI_TEXT_2; /* Linear: measured, not judged */
        }
        if (s_m.mark_color[i] != c + 1) {
            s_m.mark_color[i] = c + 1;
            lv_obj_set_style_bg_color(s_m.mark[i], HMI_C(c), 0);
        }
        lv_obj_set_style_opa(s_m.mark[i], cur && !on ? LV_OPA_20 : LV_OPA_COVER, 0);
    }
}

/* A frame of the top row: a card whose parts lie side by side, parted by divider() */
static lv_obj_t *frame(lv_obj_t *row, int grow)
{
    lv_obj_t *f = hmi_card(row, 0, 0, 0);
    lv_obj_set_flex_flow(f, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_size(f, 0, LV_PCT(100));
    lv_obj_set_flex_grow(f, grow);
    lv_obj_set_style_clip_corner(f, true, 0); /* the green or red of the verdict keeps the round corner */
    return f;
}

static void counts_reset_go_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        result_counter_reset();
    }
}

/* Total, OK and NG back to 0, after a question (user, 2026-12-15); not while a run goes */
static void counts_reset_cb(lv_event_t *e)
{
    (void)e;
    if (s_v.seq.busy) {
        hmi_confirm("Counter not reset", "A run is in progress: let it end or stop it first.", "OK", false, NULL,
                    NULL);
        return;
    }
    hmi_confirm("Reset the counter?", "Total, OK and NG go back to 0. The files on the flash disk stay as they are.",
                "Reset", true, counts_reset_go_cb, NULL);
}

/* At the right end of the counters' frame: a reset icon over "Reset count" */
static void counts_reset_button(lv_obj_t *f)
{
    lv_obj_t *b = hmi_control(f, HMI_S(64), LV_PCT(100));
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(b, HMI_S(3), 0);
    lv_obj_set_style_radius(b, 0, 0); /* the frame rounds the corners */
    lv_obj_set_style_border_side(b, LV_BORDER_SIDE_LEFT, 0);
    lv_obj_set_style_border_color(b, HMI_C(HMI_STROKE), 0);
    hmi_elevation(b, 0);
    hmi_icon(b, HMI_ICON_RESET, HMI_S(18), HMI_TEXT);
    lv_obj_t *l = hmi_label(b, "Reset\ncount", HMI_S(13), HMI_REGULAR, HMI_TEXT); /* not the machine's Reset */
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(b, counts_reset_cb, LV_EVENT_CLICKED, NULL);
}

static void divider(lv_obj_t *f)
{
    lv_obj_t *d = hmi_box(f, -1, 0);
    lv_obj_set_size(d, 1, LV_PCT(64));
    lv_obj_set_style_bg_color(d, HMI_C(HMI_STROKE), 0);
    lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
}

/* The verdict: OK or NG large, else a dash; the run bar along its bottom */
static void build_state(lv_obj_t *f)
{
    s_m.bar = hmi_box(f, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(s_m.bar, 0, LV_PCT(100));
    lv_obj_set_flex_grow(s_m.bar, STATE_GROW);
    lv_obj_set_style_bg_opa(s_m.bar, LV_OPA_COVER, 0);
    lv_obj_set_flex_align(s_m.bar, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_m.big = hmi_label(s_m.bar, "", HMI_S(38), HMI_SEMIBOLD, HMI_TEXT);

    s_m.run_bar = lv_bar_create(s_m.bar);
    lv_obj_set_ignore_layout(s_m.run_bar, true);
    lv_obj_set_size(s_m.run_bar, LV_PCT(100), RUN_BAR_H);
    lv_obj_align(s_m.run_bar, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_bar_set_range(s_m.run_bar, 0, 100);
    lv_obj_set_style_radius(s_m.run_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(s_m.run_bar, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_m.run_bar, HMI_C(HMI_ACCENT_BG), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_m.run_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_m.run_bar, HMI_C(HMI_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_anim_duration(s_m.run_bar, 300, 0);
    lv_obj_set_hidden(s_m.run_bar, true);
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
}

static void test_cb(lv_event_t *e)
{
    const chart_t *c = lv_event_get_user_data(e);
    const int p = c->point;
    if (!hmi_shell_rail_shown() || p < 0 || p >= s_r.n_points) { /* Test only with the menu unlocked */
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
    if (!hmi_shell_rail_shown() || p < 0 || p >= s_r.n_points || st->busy || !st->test) { /* locked: no change */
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
        hmi_confirm("Start not changed", "Test the point again first.", "OK", false, NULL, NULL);
        return;
    }
    s_r.pt[p].pos[INSPECT_AX_IMPACT] = s_v.seq.res[p].contact_pos;
    inspect_machine_get(&s_mc);
    const char *why = inspect_recipe_check(&s_r, &s_mc, p, NULL);
    if (why) {
        hmi_confirm("Start not changed", why, "OK", false, NULL, NULL);
    } else if (inspect_recipe_put(&s_r) != ESP_OK) {
        hmi_confirm("Start not changed", "Not saved: the settings store is full.", "OK", false, NULL, NULL);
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
    hmi_label(b, text, h < HMI_BTN_H ? HMI_S(14) : HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, c);
    return b;
}

static lv_obj_t *corner_label(lv_obj_t *parent, lv_align_t align)
{
    lv_obj_t *l = hmi_label(parent, "", SMALL_PX, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(l, align, 0, 0);
    return l;
}

/* The chart of a point, growing to fill its card: the force from the start of the press, through End
 * to the end of the release (a hill), in the order it was measured; top-left the force range, along
 * the bottom the Impact position, mm from the contact (ticks_draw). A Click point gets a dot at A and B. */
static void chart_body(lv_obj_t *card, chart_t *c, bool big)
{
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    c->big = big;
    c->band = hmi_box(area, -1, 0); /* first: behind the grid and the curve */
    lv_obj_set_style_bg_color(c->band, HMI_C(HMI_SUCCESS_BG), 0);
    lv_obj_set_style_bg_opa(c->band, LV_OPA_COVER, 0);
    lv_obj_set_hidden(c->band, true);
    for (int i = 0; i < N_TICKS; i++) { /* behind the curve */
        c->grid[i] = hmi_box(area, -1, 0);
        lv_obj_set_style_bg_color(c->grid[i], HMI_C(HMI_SUBTLE), 0);
        lv_obj_set_style_bg_opa(c->grid[i], LV_OPA_COVER, 0);
        lv_obj_set_hidden(c->grid[i], true);
    }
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
    lv_chart_set_type(c->chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(c->chart, INSPECT_CURVE_BINS);
    lv_chart_set_div_line_count(c->chart, 5, 0); /* force lines only: the position has its own (grid) */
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
        c->mark_label[i] = hmi_label(area, "", big ? HMI_FS_CAPTION : SMALL_PX, HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_hidden(c->mark_label[i], true);
    }
    c->ymax = corner_label(area, LV_ALIGN_TOP_LEFT);
    for (int i = 0; i < N_TICKS; i++) {
        c->tick[i] = hmi_label(area, "", big ? HMI_S(13) : SMALL_PX, HMI_REGULAR, HMI_TEXT_3);
        lv_obj_set_hidden(c->tick[i], true);
    }
    c->empty = hmi_label(area, "", big ? HMI_FS_TEXT : HMI_S(14), HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(c->empty, LV_ALIGN_CENTER, 0, -CHART_PAD_B / 2);
    c->point = -2; /* set on the first update */
}

static void build_chart(lv_obj_t *row, chart_t *c)
{
    lv_obj_t *card = hmi_card(row, CARD_PAD_V, CARD_PAD_H, HMI_S(5));
    c->card = card;
    c->look = -1;
    lv_obj_set_width(card, 0);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_clickable(card, true);
    lv_obj_add_event_cb(card, next_group_cb, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(card, chart_hold_cb, LV_EVENT_LONG_PRESSED, c);

    /* The cards are narrow beside the wider picture (2026-12-14): the number and the verdict on a
     * line, the name under them */
    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->num = hmi_label(t, "", HMI_S(14), HMI_SEMIBOLD, HMI_TEXT_2);
    c->tag = hmi_badge(t); /* a size smaller on the narrow cards */
    lv_obj_set_height(c->tag, HMI_S(20));
    lv_obj_set_style_text_font(lv_obj_get_child(c->tag, 0), hmi_font(HMI_S(13), HMI_SEMIBOLD), 0);
    c->name = hmi_label(card, "", HMI_S(15), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, LV_PCT(100));
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_S(15), HMI_SEMIBOLD)));

    chart_body(card, c, false);
    /* the point's tact time, top right across from the force range: the scale leaves the top free */
    c->time = hmi_label(lv_obj_get_parent(c->ymax), "", SMALL_PX, HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_align(c->time, LV_ALIGN_TOP_RIGHT, 0, 0);

    /* Under the chart: the summary on two lines, or Set Start in its place after a Test; then Test
     * across the card */
    c->sum = hmi_label(card, "", HMI_S(12), HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_set_width(c->sum, LV_PCT(100));
    lv_label_set_long_mode(c->sum, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->sum, 2 * lv_font_get_line_height(hmi_font(HMI_S(12), HMI_SEMIBOLD)));
    c->set_btn = small_button(card, "Set Start", SMALL_BTN_H, set_cb, c);
    c->set_label = lv_obj_get_child(c->set_btn, 0);
    lv_obj_set_size(c->set_btn, LV_PCT(100), LV_SIZE_CONTENT); /* "Set Start" over the shift */
    lv_obj_set_style_pad_ver(c->set_btn, HMI_S(2), 0);
    lv_obj_set_style_text_align(c->set_label, LV_TEXT_ALIGN_CENTER, 0);
    hmi_show(c->set_btn, false);
    c->test_btn = small_button(card, "Test", SMALL_BTN_H, test_cb, c);
    lv_obj_set_width(c->test_btn, LV_PCT(100));
    hmi_show(c->test_btn, hmi_shell_rail_shown()); /* hidden while the menu is locked (user, 2026-12-15) */
}

/* Bottom row: a white button, its icon over its label (two lines if need be) */
static lv_obj_t *plain_button(lv_obj_t *row, const char *text, hmi_icon_t icon, lv_event_cb_t cb, lv_obj_t **icon_out,
                              lv_obj_t **label_out)
{
    lv_obj_t *b = hmi_control(row, SIDE_BTN_W, BOTTOM_H);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(b, HMI_S(6), 0);
    lv_obj_set_style_pad_row(b, HMI_S(3), 0);
    lv_obj_t *i = hmi_icon(b, icon, HMI_S(20), HMI_TEXT);
    lv_obj_t *l = hmi_label(b, text, BTN_TEXT_PX, HMI_REGULAR, HMI_TEXT);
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
    lv_obj_set_style_pad_column(b, HMI_S(10), 0);
    lv_obj_t *i = hmi_icon(b, icon, HMI_S(20), HMI_WHITE);
    lv_obj_t *l = hmi_label(b, text, HMI_S(22), HMI_SEMIBOLD, HMI_WHITE);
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
    lv_obj_set_style_text_font(s_m.bypass_label, hmi_font(BTN_TEXT_PX, on ? HMI_SEMIBOLD : HMI_REGULAR), 0);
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
        hmi_confirm("Not saved", "A run is in progress: the setting stays as it was.", "OK", false, NULL, NULL);
        return;
    }
    bypass_show(!c.use_watch);
}

static void build_bottom(lv_obj_t *row)
{
    s_m.org_btn = plain_button(row, "ORG", HMI_ICON_HOME, home_cb, &s_m.org_icon, &s_m.org_label);
    s_m.homed_dot = hmi_box(s_m.org_icon, -1, 0); /* InfoBadge dot on the icon */
    lv_obj_set_size(s_m.homed_dot, HMI_S(9), HMI_S(9));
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

static float nice_step(float raw);

/* Top of the force scale: the first whole step of about a quarter of v at or above v, so the curve fills
 * the chart (user, 2026-12-09: 487 gf on a 750 scale left a third of it empty; as on the chart web page) */
static float nice_max(float v)
{
    if (v <= 50.0f) {
        return 50.0f; /* the noise of a free probe */
    }
    const float s = nice_step(v / 4.0f);
    return ceilf(v / s - 1e-4f) * s;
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
 * the point's Contact force on the way in to VIEW_PAD_MS after it last fell below it on the way back;
 * time 0 at that first reach. Before the force reaches it nothing is shown; a press that
 * never reached it is shown whole, from its start. While the press runs the end is expected (as long
 * back from End as in, after the dwell); it is set once the force has fallen below Contact force. */
#define VIEW_PAD_MS 100.0f

typedef struct {
    float from, to; /* ms from the start of the press */
    float zero;     /* time 0 of the axis labels */
    int first;      /* bin of the contact, -1: none */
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
    v->first = first;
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
        const float at_end = isnan(c->at_end_ms) ? c->end_ms : c->at_end_ms;
        const float back = backing ? c->back_ms : at_end + (float)q->dwell_ms;
        v->to = back + fmaxf(at_end - contact, 0.0f) + VIEW_PAD_MS;
    }
    v->from = fmaxf(v->from, 0.0f);
    v->to = fminf(v->to, fmaxf(c->end_ms, v->from + 2.0f * bin));
    return true;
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
/* A box x, y, w, h in the chart area falls on a corner label: the force range (top left) or the point's
 * time (top right) */
static bool corner_hit(chart_t *c, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_t *l[2] = {c->ymax, c->time};
    for (int i = 0; i < 2; i++) {
        if (!l[i] || !lv_label_get_text(l[i])[0]) {
            continue;
        }
        lv_obj_update_layout(l[i]);
        const int32_t lx = lv_obj_get_x(l[i]), ly = lv_obj_get_y(l[i]);
        if (x < lx + lv_obj_get_width(l[i]) && lx < x + w && y < ly + lv_obj_get_height(l[i]) && ly < y + h) {
            return true;
        }
    }
    return false;
}

static void marks_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r, const plot_t *p, bool on)
{
    const bool judged = judged_now(q, r);
    const bool click = on && q->mode == INSPECT_MODE_CLICK;
    const uint32_t color = !judged ? HMI_TEXT_2 : r->verdict == INSPECT_V_OK ? HMI_SUCCESS : HMI_CRITICAL;
    for (int i = 0; i < 2; i++) {
        /* on the vertex of its bin: the chart puts bin b at b x bin_ms */
        const float bin = s_curve.bin_ms;
        const float ms = bin > 0.0f ? floorf(s_curve.click_ms[i] / bin) * bin : s_curve.click_ms[i];
        const float gf = i ? r->click_b_gf : r->click_a_gf;
        const bool show = click && judged && !isnan(ms) && !isnan(gf) && ms >= p->t0_ms && ms <= p->t0_ms + p->span_ms;
        lv_obj_set_hidden(c->mark[i], !show);
        lv_obj_set_hidden(c->mark_label[i], !show);
        if (!show) {
            continue;
        }
        const int32_t x = plot_x(p, ms), y = plot_y(p, gf), d = lv_obj_get_width(c->mark[i]);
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
        lx = lx < 0 ? 0 : lx;
        if (corner_hit(c, lx, ly, lw, lh)) {
            /* the force range or the point's time is there: beside the dot, right then left, else
             * on the other side of it (narrow cards, 2026-12-14) */
            const int32_t side = y - lh / 2, other = i ? y - d / 2 - lh : y + d / 2;
            const int32_t below = lv_obj_get_y(c->ymax) + lv_obj_get_height(c->ymax) + 1; /* the corner row */
            const int32_t cand[][2] = {{x + d / 2 + HMI_S(3), side},  {x - d / 2 - HMI_S(3) - lw, side},
                                       {x + d / 2 + HMI_S(3), other}, {x - d / 2 - HMI_S(3) - lw, other},
                                       {x + d / 2 + HMI_S(3), below}, {x - d / 2 - HMI_S(3) - lw, below}};
            for (size_t k = 0; k < sizeof(cand) / sizeof(cand[0]); k++) {
                int32_t cx = cand[k][0], cy = cand[k][1];
                cx = cx + lw > p->w ? p->w - lw : cx < 0 ? 0 : cx;
                cy = cy + lh > p->h ? p->h - lh : cy < 0 ? 0 : cy;
                if (!corner_hit(c, cx, cy, lw, lh)) {
                    lx = cx;
                    ly = cy;
                    break;
                }
            }
        }
        lv_obj_set_pos(c->mark_label[i], lx, ly);
    }
}

static void ticks_hide(chart_t *c)
{
    for (int i = 0; i < N_TICKS; i++) {
        lv_obj_set_hidden(c->tick[i], true);
        lv_obj_set_hidden(c->grid[i], true);
    }
}

/* A step of the position scale for about raw mm: 1, 2, 2.5 or 5 x 10^k */
static float nice_step(float raw)
{
    const float k = powf(10.0f, floorf(log10f(raw)));
    static const float m[] = {1.0f, 2.0f, 2.5f, 5.0f};
    for (size_t i = 0; i < sizeof(m) / sizeof(m[0]); i++) {
        if (m[i] * k >= raw * 0.9999f) {
            return m[i] * k;
        }
    }
    return 10.0f * k;
}

/* Decimals a step needs: 0.25 -> 2 */
static int step_decimals(float step)
{
    int d = 0;
    for (float f = step; d < 3 && fabsf(f - roundf(f)) > 1e-3f * f; f *= 10.0f) {
        d++;
    }
    return d;
}

typedef struct {
    chart_t *c;
    const plot_t *p;
    int used;
    int32_t taken[N_TICKS][2]; /* labels placed: left, right, px */
    int n_taken;
} ticks_t;

/* A label under the plot at x (px), centred, with its vertical line; left out when it would run into
 * one placed before */
static bool tick_put(ticks_t *k, int32_t x, const char *text, uint32_t color)
{
    if (k->used >= N_TICKS || x < 0 || x > k->p->w) {
        return false;
    }
    lv_obj_t *l = k->c->tick[k->used];
    hmi_set_text(l, text);
    lv_obj_update_layout(l);
    const int32_t w = lv_obj_get_width(l), gap = HMI_S(5);
    int32_t a = x - w / 2;
    a = a < 0 ? 0 : a + w > k->p->w ? k->p->w - w : a;
    for (int i = 0; i < k->n_taken; i++) {
        if (a + w + gap > k->taken[i][0] && a < k->taken[i][1] + gap) {
            return false;
        }
    }
    lv_obj_set_style_text_color(l, HMI_C(color), 0);
    lv_obj_set_pos(l, a, k->p->h + CHART_PAD_B - lv_obj_get_height(l));
    lv_obj_set_hidden(l, false);
    lv_obj_t *g = k->c->grid[k->used];
    lv_obj_set_pos(g, x, 0);
    lv_obj_set_size(g, 1, k->p->h);
    lv_obj_set_hidden(g, false);
    k->taken[k->n_taken][0] = a;
    k->taken[k->n_taken][1] = a + w;
    k->n_taken++;
    k->used++;
    return true;
}

/* The horizontal axis read in mm (user, 2026-12-09; "mm" on the chart web page): the curve stays in the
 * order it was measured, so it runs on and does not fold back with Impact; under it a label where Impact
 * passes each step of the position scale, mm from the contact: deeper on the way in (in the colour of
 * the press), back on the way out (the colour of the release); the turn, the deepest point, with its
 * value and the unit first. Nothing below 0 (before the contact). The step follows the way in: the way
 * back of a Click is fast and gets what room is left. Point j of the series is bin s0 + j (chart_draw). */
static void ticks_draw(chart_t *c, const view_t *v, const plot_t *p, int s0, int n)
{
    const float *pos = s_curve.pos;
    ticks_t k = {.c = c, .p = p};
    /* the contact: the position of the nearest bin that has one */
    float c0 = 0.0f;
    bool c0_ok = v->first < 0;
    for (int d = 0; d < 6 && !c0_ok; d++) {
        const int b1 = v->first + d, b2 = v->first - d;
        if (b1 < INSPECT_CURVE_BINS && !isnan(pos[b1])) {
            c0 = pos[b1];
            c0_ok = true;
        } else if (b2 >= 0 && !isnan(pos[b2])) {
            c0 = pos[b2];
            c0_ok = true;
        }
    }
    int deep = -1, in0 = -1; /* the deepest point; where the way in passes the contact */
    for (int j = 0; j < n; j++) {
        const float x = pos[s0 + j];
        if (isnan(x)) {
            continue;
        }
        deep = deep < 0 || x > pos[s0 + deep] ? j : deep;
        in0 = in0 < 0 && x >= c0 ? j : in0;
    }
    const float px_per_j = (float)p->w / (float)(n - 1);
    const float depth = deep >= 0 ? pos[s0 + deep] - c0 : 0.0f;
    /* about one label per 50 px (70 on the details) of the way in */
    const float in_px = deep >= 0 && in0 >= 0 ? (float)(deep - in0) * px_per_j : 0.0f;
    const float slots = fmaxf(in_px / (c->big ? 70.0f : 50.0f), 2.0f);
    const float step = nice_step(fmaxf(depth, 0.001f) / slots);
    const int dec = step_decimals(step);
    char t[20];
    if (c0_ok && depth > 0.0f) {
        snprintf(t, sizeof(t), "%.*f mm", dec > 3 ? dec : 3, (double)depth);
        tick_put(&k, (int32_t)lroundf((float)deep * px_per_j), t, HMI_TEXT);
    }
    int pj = -1;
    for (int j = 0; j < n && c0_ok; j++) {
        if (isnan(pos[s0 + j])) {
            continue;
        }
        if (pj >= 0) {
            const float a = pos[s0 + pj] - c0, e = pos[s0 + j] - c0;
            const bool in = a < e;
            const int k0 = in ? (int)ceilf(a / step - 1e-4f) : (int)floorf(a / step + 1e-4f);
            const int k1 = in ? (int)floorf(e / step + 1e-4f) : (int)ceilf(e / step - 1e-4f);
            for (int m = k0; in ? m <= k1 : m >= k1; m += in ? 1 : -1) {
                const float val = (float)m * step;
                if (m < 0 || !(in ? a < val && e >= val : a > val && e <= val)) { /* passed, not only touched */
                    continue;
                }
                const float fj = (float)pj + (val - a) / (e - a) * (float)(j - pj);
                snprintf(t, sizeof(t), m == 0 ? "0" : "%.*f", dec, (double)val);
                tick_put(&k, (int32_t)lroundf(fj * px_per_j), t, in ? HMI_ACCENT : HMI_TEXT_3);
            }
        }
        pj = j;
    }
    for (int i = k.used; i < N_TICKS; i++) {
        lv_obj_set_hidden(c->tick[i], true);
        lv_obj_set_hidden(c->grid[i], true);
    }
}

static void chart_draw(chart_t *c, const inspect_press_t *q, const inspect_result_t *r)
{
    float top = 0.0f;
    view_t v = {0.0f, 0.0f, 0.0f, -1};
    const bool any = view_of(q, &v);
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        if (!isnan(s_curve.press[b])) {
            top = fmaxf(top, s_curve.press[b]);
        }
        if (!isnan(s_curve.release[b])) {
            top = fmaxf(top, s_curve.release[b]);
        }
    }
    /* The Max Force range is drawn whole, a curve under it too */
    const bool band = q->mode == INSPECT_MODE_CLICK && q->force_max_gf > 0.0f;
    if (band) {
        top = fmaxf(top, q->force_max_gf);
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
    snprintf(t, sizeof(t), "%.0f gf", (double)ymax);
    hmi_set_text(c->ymax, t);
    const bool pressing = !any && bin > 0.0f && s_v.seq.busy && s_v.seq.point == c->point; /* not yet touched */
    hmi_set_text(c->empty, any ? "" : pressing ? "Pressing" : c->big ? "Waiting for the press" : "Waiting");
    lv_obj_update_layout(c->chart);
    const plot_t p = {lv_obj_get_width(c->chart), lv_obj_get_height(c->chart) - CHART_PAD_B, t0_ms, span_ms, ymax};
    marks_draw(c, q, r, &p, any && span_ms > 0.0f && p.w > 0 && p.h > 0);
    lv_obj_set_hidden(c->band, !(band && p.w > 0 && p.h > 0));
    if (band && p.w > 0 && p.h > 0) {
        const int32_t y0 = plot_y(&p, q->force_max_gf), y1 = plot_y(&p, q->force_min_gf);
        lv_obj_set_pos(c->band, 0, y0);
        lv_obj_set_size(c->band, p.w, y1 - y0 > 1 ? y1 - y0 : 2);
    }
    if (any && span_ms > 0.0f && p.w > 0 && p.h > 0) {
        ticks_draw(c, &v, &p, s0, n);
    } else {
        ticks_hide(c);
    }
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
            snprintf(t, sizeof(t), "Click >= %.0f%%", (double)q->click_min_pct); /* no space: no break before % */
        } else {
            snprintf(t, sizeof(t), "Linear %.3g mm", (double)q->stroke_mm);
        }
    } else if (r->no_contact) {
        snprintf(t, sizeof(t), "Not touched");
        color = HMI_CRITICAL;
    } else if (r->mode == INSPECT_MODE_CLICK && !r->click) { /* A and B are on the chart */
        snprintf(t, sizeof(t), "No click");
        color = HMI_CRITICAL;
    } else if (r->mode == INSPECT_MODE_CLICK && r->verdict == INSPECT_V_NG) { /* what was out: A, the rate */
        inspect_result_why(q, r, t, sizeof(t));
        color = HMI_CRITICAL;
    } else if (r->mode == INSPECT_MODE_CLICK) {
        snprintf(t, sizeof(t), "A %.1f gf\nClick %.1f%%", (double)r->click_a_gf, (double)r->click_pct);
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
    lv_obj_set_style_pad_ver(c->card, look == 1 ? CARD_PAD_V - HMI_S(1) : CARD_PAD_V, 0);
    lv_obj_set_style_pad_hor(c->card, look == 1 ? CARD_PAD_H - HMI_S(1) : CARD_PAD_H, 0);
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
        lv_obj_set_hidden(c->band, true);
        hmi_set_text(c->ymax, "");
        ticks_hide(c);
        if (c->sum) {
            hmi_set_text(c->sum, "");
        }
        if (c->time) {
            hmi_set_text(c->time, "");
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
    lv_obj_set_style_opa(c->tag, cur && (lv_tick_get() / BLINK_MS) % 2 ? LV_OPA_20 : LV_OPA_COVER, 0);
    if (cur) {
        hmi_tag_set(c->tag, "Now", HMI_ACCENT, HMI_WHITE);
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
    if (c->time) { /* the point's tact time: counting (accent) while it is worked on, then what it took */
        if (r->ms && (cur || r->status != INSPECT_RES_NONE)) {
            snprintf(t, sizeof(t), "%.1f s", r->ms / 1000.0);
        } else {
            t[0] = 0;
        }
        hmi_set_text(c->time, t);
        lv_obj_set_style_text_color(c->time, HMI_C(cur ? HMI_ACCENT : HMI_TEXT_2), 0);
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
            snprintf(t, sizeof(t), c->big ? "Set Start %+.3f mm" : "Set Start\n%+.3f mm", (double)contact_now_mm(point, r));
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

/* Click: Max A, Min B and the Click Rate, (A - B) / A, against the limit (user, 2026-12-08). Linear: the peak, the travel
 * past the contact and the contact, not judged (the customer judges). */
static void details_modes(int p, const inspect_press_t *q, const inspect_result_t *r, bool judged)
{
    char v[24], u[32], t[128];
    const bool touched = judged && !r->no_contact;
    size_t n;
    if (q->mode == INSPECT_MODE_CLICK) {
        const bool ck = touched && r->click;
        const bool top = touched && !isnan(r->click_a_gf);
        /* Max A against the point's range (Side / Crown key), when it has one (user, 2026-12-13) */
        const bool rng = q->force_min_gf > 0.0f || q->force_max_gf > 0.0f;
        const bool a_ok = !(q->force_min_gf > 0.0f && !(r->click_a_gf >= q->force_min_gf)) &&
                          !(q->force_max_gf > 0.0f && !(r->click_a_gf <= q->force_max_gf));
        gf_text(v, sizeof(v), r->click_a_gf);
        if (rng) {
            snprintf(u, sizeof(u), "OK %.0f-%.0f gf", (double)q->force_min_gf, (double)q->force_max_gf);
        } else {
            snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_a_mm);
        }
        const bool a_judged = ck && rng;
        details_cell(0, ck || !top ? "Max A" : "Top (no click)", top ? v : NONE, top || rng ? u : "gf",
                     a_judged ? (a_ok ? HMI_SUCCESS : HMI_CRITICAL) : top ? HMI_TEXT : HMI_TEXT_2,
                     a_judged ? (a_ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG) : HMI_BG);
        gf_text(v, sizeof(v), r->click_b_gf);
        snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_b_mm);
        details_cell(1, "Min B", ck ? v : NONE, ck ? u : touched ? "No click" : "gf", ck ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%.1f %%", (double)r->click_pct);
        snprintf(u, sizeof(u), "OK %.0f %% or above", (double)q->click_min_pct);
        const bool rate_ok = ck && r->click_pct >= q->click_min_pct;
        details_cell(2, "Click Rate", ck ? v : NONE, u, !judged ? HMI_TEXT_2 : rate_ok ? HMI_SUCCESS : HMI_CRITICAL,
                     !judged ? HMI_BG : rate_ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG);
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
    hmi_show(c->test_btn, hmi_shell_rail_shown());
    lv_obj_t *b = hmi_filled_button(row, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, details_close_cb, LV_EVENT_CLICKED, NULL);
    details_update();
}

/* ---- State ---- */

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
        uint32_t bg, stroke;
    } c[] = {
        [BAR_NEUTRAL] = {HMI_WHITE, HMI_STROKE},
        [BAR_SUCCESS] = {HMI_SUCCESS_BG, 0xB4DFB0},
        [BAR_CAUTION] = {HMI_CAUTION_BG, 0xF0D48A},
        [BAR_CRITICAL] = {HMI_CRITICAL_BG, 0xF3C6C1},
        [BAR_ACCENT] = {0xEBF3FC, 0xC7DDF4},
    };
    lv_obj_set_style_bg_color(s_m.bar, HMI_C(c[k].bg), 0);
}

/* The run bar along the bottom of the verdict (user, 2026-12-14: 0 to 100 % from Start to the end).
 * A cycle over all points: the time it runs against the tact time of the last one, at most 99 % until it
 * ends. With none yet (the first cycle since start-up), or a Test: by the points, each filling its share
 * as its time goes, against the average of the points done (5 s for the first). Homing: back and forth.
 * At the end it stands full for RUN_BAR_HOLD_MS; it goes at once if the run stopped short. */
static int run_progress(const inspect_status_t *st, int cur, int n_on)
{
    if (st->run == INSPECT_RUN_CYCLE && !st->test && s_tact.last) {
        const uint32_t v = (uint32_t)((uint64_t)st->run_ms * 100 / s_tact.last);
        return v > 99 ? 99 : (int)v;
    }
    if (st->run != INSPECT_RUN_CYCLE || n_on == 0) { /* homing, go-to: no end known */
        const uint32_t ph = lv_tick_get() % 4000;
        return (int)(ph < 2000 ? ph / 20 : (4000 - ph) / 20);
    }
    uint32_t done_ms = 0;
    int done = 0;
    for (int i = 0; i < s_r.n_points && i < INSPECT_MAX_POINTS; i++) {
        if (i != st->point && s_r.pt[i].enabled && st->res[i].status == INSPECT_RES_DONE) {
            done_ms += st->res[i].ms;
            done++;
        }
    }
    if (st->test) {
        cur = 0;
        n_on = 1;
    }
    if (cur < 0) { /* before the first point: 0; past the last, on the way out: almost full */
        return s_m.run_had_point ? 99 : 0;
    }
    const float each = done && done_ms ? (float)done_ms / done : 5000.0f;
    const float in = st->point >= 0 ? (float)st->res[st->point].ms : 0.0f;
    const float f = in / (in + each); /* half its share at the average time, never all of it */
    const int v = (int)((cur + f) * 100.0f / n_on);
    return v > 99 ? 99 : v;
}

static void run_bar_update(const inspect_status_t *st, int cur, int n_on)
{
    if (st->busy) {
        if (!s_m.run_was_busy) {
            lv_bar_set_value(s_m.run_bar, 0, LV_ANIM_OFF); /* from 0, not back from the last end */
            s_m.run_had_point = false;
        }
        s_m.run_had_point = s_m.run_had_point || st->point >= 0;
        s_m.run_end_at = 0;
        hmi_show(s_m.run_bar, true);
        lv_bar_set_value(s_m.run_bar, run_progress(st, cur, n_on), LV_ANIM_ON);
    } else if (s_m.run_was_busy) {
        if (st->done && st->run != INSPECT_RUN_HOME) {
            lv_bar_set_value(s_m.run_bar, 100, LV_ANIM_ON);
            s_m.run_end_at = lv_tick_get() | 1;
        } else {
            hmi_show(s_m.run_bar, false);
        }
    } else if (s_m.run_end_at && lv_tick_elaps(s_m.run_end_at) >= RUN_BAR_HOLD_MS) {
        s_m.run_end_at = 0;
        hmi_show(s_m.run_bar, false);
    }
    s_m.run_was_busy = st->busy;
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

    /* Enabled points in recipe order; the one being worked on */
    int n_on = 0, cur = -1;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i == st->point) {
            cur = n_on;
        }
        n_on += s_r.pt[i].enabled;
    }

    /* The verdict: OK or NG large, else a dash; while a run goes the bar along the bottom */
    bar_look(ok ? BAR_SUCCESS : ng ? BAR_CRITICAL : BAR_NEUTRAL);
    hmi_set_text(s_m.big, ok || ng ? s.title : NONE);
    lv_obj_set_style_text_color(s_m.big, HMI_C(ok ? HMI_SUCCESS : ng ? HMI_CRITICAL : HMI_RING), 0);
    run_bar_update(st, cur, n_on);

    char t[64];
    result_status(&s_res);

    /* The charts: three enabled points in recipe order, those around the point being worked on */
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
    if (groups > 1) {
        const int first = s_m.group * N_CHARTS + 1;
        const int last = first + N_CHARTS - 1 < n_on ? first + N_CHARTS - 1 : n_on;
        snprintf(t, sizeof(t), "Points %d\xE2\x80\x93%d of %d", first, last, n_on);
        hmi_set_text(s_m.pages, t);
    } else {
        hmi_set_text(s_m.pages, "");
    }

    marks_update();

    /* Total, OK and NG; the share of the total under OK and NG */
    const unsigned long total = (unsigned long)(s_res.ok + s_res.ng);
    snprintf(t, sizeof(t), "%lu", total);
    hmi_set_text(s_m.total_value, t);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ok);
    hmi_set_text(s_m.ok_value, t);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ng);
    hmi_set_text(s_m.ng_value, t);
    if (total) {
        snprintf(t, sizeof(t), "%.1f %%", 100.0 * s_res.ok / (double)total);
        hmi_set_text(s_m.ok_share, t);
        snprintf(t, sizeof(t), "%.1f %%", 100.0 * s_res.ng / (double)total);
        hmi_set_text(s_m.ng_share, t);
    } else {
        hmi_set_text(s_m.ok_share, NONE);
        hmi_set_text(s_m.ng_share, NONE);
    }

    /* Tact time: counting while a cycle runs, then the last cycle; under it the cycle before ("Prev") */
    tact_follow();
    const bool cycling = st->busy && st->run == INSPECT_RUN_CYCLE && !st->test;
    const uint32_t under_ms = cycling ? s_tact.last : s_tact.prev; /* the cycle before the one shown */
    if (cycling) {
        snprintf(t, sizeof(t), "%.1f", st->run_ms / 1000.0);
    } else if (s_tact.last) {
        snprintf(t, sizeof(t), "%.1f", s_tact.last / 1000.0);
    } else {
        snprintf(t, sizeof(t), NONE);
    }
    hmi_set_text(s_m.tact_value, t);
    lv_obj_set_style_text_color(s_m.tact_value, HMI_C(cycling ? HMI_ACCENT : HMI_TEXT), 0);
    if (under_ms) {
        snprintf(t, sizeof(t), "Prev %.1f s", under_ms / 1000.0);
    } else {
        snprintf(t, sizeof(t), "Prev " NONE);
    }
    hmi_set_text(s_m.tact_under, t);

    while (k < N_CHARTS) {
        chart_update(&s_m.ch[k++], -1);
    }
    if (s_dt.ov) {
        details_update();
    }

    loadcell_status_t lc;
    loadcell_status(&lc);
    if (s_v.force_ok) {
        snprintf(t, sizeof(t), fabsf(s_v.force_gf) < 999.95f ? "%.1f" : "%.0f", (double)s_v.force_gf); /* fits the tile */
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
    s_m.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_m.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_m.root, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *top = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(top, LV_PCT(100), TOP_H);
    lv_obj_t *f = frame(top, STATE_GROW + 2 * TILE_GROW); /* the verdict, Live force, Tact time */
    build_state(f);
    divider(f);
    s_m.force_name = tile(f, "Live force", "gf", HMI_TEXT, &s_m.force_value, &s_m.force_under);
    divider(f);
    tile(f, "Tact time", "s", HMI_TEXT, &s_m.tact_value, &s_m.tact_under);
    f = frame(top, 3 * TILE_GROW); /* the counters */
    tile(f, "Total", NULL, HMI_TEXT, &s_m.total_value, &s_m.total_under);
    divider(f);
    tile(f, "OK", NULL, HMI_SUCCESS, &s_m.ok_value, &s_m.ok_share);
    divider(f);
    tile(f, "NG", NULL, HMI_CRITICAL, &s_m.ng_value, &s_m.ng_share);
    counts_reset_button(f);

    lv_obj_t *charts = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(charts, LV_PCT(100));
    lv_obj_set_flex_grow(charts, 1);
    build_picture(charts);
    for (int k = 0; k < N_CHARTS; k++) {
        build_chart(charts, &s_m.ch[k]);
    }

    lv_obj_t *bottom = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(bottom, LV_PCT(100), BOTTOM_H);
    build_bottom(bottom);

    update();
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
