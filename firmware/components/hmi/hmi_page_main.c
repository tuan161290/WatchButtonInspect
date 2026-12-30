/*
 * Home page of the phone button machine (user, 2026-12-27), on the 5" 5-DSI-TOUCH-B (1280 x 720) for now, on
 * a 7" later: every size goes through HMI_S(). From the Home page of the watch button machine.
 *
 * Everything goes through components/inspect (inspect.h) and components/loadcell (loadcell.h);
 * the page only reads their state and starts runs.
 *
 * Four keys on the left side of the phone frame, VOL-UP, VOL-DOWN, POWER and FUNCTION, each pressed at three
 * places: points 1 to 12 in that order (inspect_recipe.h). Point i belongs to key i / INSPECT_KEY_POINTS; a
 * point has the same number, 1 to 12, on the picture, the charts and the table.
 *
 * Layout (the user's mockup "Phone Button Inspect", 2026-12-27), top to bottom:
 *   - top row: the verdict of the last cycle, OK or NG on green or red; while one runs the point it is at,
 *     "5/12", with the run bar along the bottom (run_progress); then the live force, the tact time, the total,
 *     OK and NG with their share;
 *   - the model (a combo: the recipe) and the phone picture with its 12 arrows (hmi_phone.c);
 *   - a chart per key: the force of its three points over one another, each from shortly before its contact
 *     (view_of), so the three contacts stand in one line; in the order it was measured, as on the watch
 *     machine. A line has the colour of its point, red once the point is NG; the green band is the Max Force
 *     range. Under it each point with its result, its Max Force (A) and Click Rate. A tap opens the details;
 *   - the table "3-Point Results": the 12 points with OK or NG. A tap on a row opens its details;
 *   - the bottom row (user, 2026-12-27, "thân thiện với người dùng nhất"): one line that always says what to do
 *     (message()): ready, what is missing, or the error; ORG beside it while the machine is not homed; then
 *     RESET, always there (user, 2026-12-27) and blue while there is something to reset; START (kept on the screen
 *     at the user's wish; grey while it could not start, a tap then says why) and STOP. RESET, START and STOP
 *     never move: no other button comes up under the finger.
 * The result of the last cycle stands until the next start. Dry run and Unload are left out (console
 * 'insp dry', 'insp goto load').
 *
 * Details of a point (details_open; the Teaching page opens them too, hmi_point_details()): the curve large with
 * A and B on it, its axis read in mm from the contact, Max A, Min B and the Click Rate against their limits;
 * tabs for the three points of the key.
 *
 * Click and Linear (inspect_recipe.h): a Click point is judged by Max Force (A) and the Click Rate
 * (A - B) / A; a Linear point is measured, not judged.
 *
 * Start refused (user, 2026-12-14): when START, or the two START buttons of the machine (panel.c,
 * panel_last_refusal(), seen on every page by the shell timer), start nothing, a dialog says what is
 * missing and what to do: no phone on the sensor, not homed, E-stop, a drive fault, a point not taught, ...
 *
 * The check of the sensor in the fixture is switched off in MANUAL (Jog); while it is off the line carries
 * an amber tag, "Sensor: OFF".
 *
 * Test (user, 2026-12-06, for teaching the points exactly): the details have "Test" while the menu of MANUAL is
 * open. It first says what is missing (e-stop, error, homing, servo, IO board, load cell, phone,
 * the point's settings); a phone not clamped it offers to clamp, and the Test is tapped again after it (user,
 * 2026-12-28). Otherwise it asks, then runs a Test of that point (inspect_request_t.test):
 * the press as in a cycle, drawn live, then Y stays on the point and the phone stays clamped; a press that reaches the limit stops there. "Correct contact" then moves the point's Start to the contact
 * (asks first); End moves with it. A test is not counted and lights neither OK nor NG.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ecat_axis.h"
#include "esp_attr.h"
#include "hmi_internal.h"
#include "machine_clock.h"
#include "inspect.h"
#include "loadcell.h"
#include "panel.h"
#include "result.h"

#define POLL_MS     200
#define N_KEYS      INSPECT_KEYS
#define KEY_PTS     INSPECT_KEY_POINTS
#define N_POINTS    INSPECT_PHONE_POINTS
#define TOP_H       HMI_S(60)  /* the verdict and the values */
#define STATE_W     HMI_S(121) /* the verdict */
#define RUN_BAR_HOLD_MS 1500 /* the run bar stands full that long after a run reached its end */
#define RUN_BAR_H   HMI_S(5)   /* the bar along the bottom of the verdict while a run goes */
#define TILE_CAP_PX HMI_S(13)  /* what a value is, in the dark band over it */
#define TILE_CAP_H  HMI_S(20)
#define TILE_VAL_PX HMI_S(27)
#define LIVE_W      HMI_S(236) /* the block of Force and Tact time */
#define TILE_SUB_PX HMI_S(13)  /* the share beside OK and NG */
#define BOTTOM_H    HMI_S(50)  /* the operator buttons */
#define ACT_W       HMI_S(100) /* RESET, always there (user, 2026-12-27); INIT, or ORG when the line asks for it */
#define RUN_W       HMI_S(128) /* START, STOP */
#define CARD_PAD    HMI_S(6)   /* the cards of the middle row */
#define PHONE_W     HMI_S(228) /* card of the phone picture */
#define RECIPE_H    HMI_S(28)
#define MODEL_PX    (HMI_S(10) + 1) /* "Model: Phone Frame" beside "4 Keys × 3 Pts" */
#define TABLE_W     HMI_S(154)
#define SMALL_PX    HMI_S(10)  /* the small labels of a key's chart */
#define NONE        "\xE2\x80\x94"
#define CHART_PAD_B HMI_S(14) /* under the plot of the details: the position labels */
#define N_TICKS     14 /* position labels under a chart, at most */
#define KEY_BINS    96  /* points of a line on a key's chart: one per 2 to 3 px, closer ones give it steps */
#define KEY_GRID    5   /* lines and numbers of its force scale, at most */
#define KEY_AXIS_W  HMI_S(23) /* the numbers left of the plot */
#define KEY_PAD_T   HMI_S(5)  /* over the plot: half a number, and air */
#define KEY_PAD_B   HMI_S(5)  /* under it */
#define KEY_PAD_R   HMI_S(4)

/* The three points of a key on its chart, told apart with normal and colour-blind sight, and from the red of
 * NG (checked pair by pair) */
static const uint32_t s_line_color[KEY_PTS] = {0x2563EB, 0x0D9488, 0x6B21A8};
#define RUN_PEACH   0xFFB672 /* START: light orange, the user's sample of 2026-12-29 */
#define STOP_BLUE   0x005DB5 /* STOP: the user's sample of 2026-12-29; neither is a colour of OK or NG */
#define RUN_INK     HMI_TEXT /* on RUN_PEACH: white would hardly be read */
#define TABLE_HEAD  0x0F172A
#define BAND_CAUTION 0xFFD24A /* a warning on a TABLE_HEAD band */

/* The chart of the details */
typedef struct {
    lv_obj_t *name, *tag, *chart, *empty, *ymax;
    lv_obj_t *tick[N_TICKS], *grid[N_TICKS]; /* position labels under the plot, their vertical lines */
    lv_obj_t *mark[2], *mark_label[2]; /* Click: a dot at A (the top) and B (the bottom of the click) */
    lv_obj_t *band;                    /* Click: the Max Force range, green behind the curve */
    lv_obj_t *test_btn, *set_btn;      /* Test this point; Set Start to the contact of a test */
    lv_obj_t *set_label;               /* "Correct contact -0.246 mm": the shift it makes */
    lv_chart_series_t *press, *release;
    int point;      /* recipe index shown, -1: none */
    uint32_t seq;   /* curve drawn, 0: redraw */
    uint8_t verdict; /* drawn with this result: it colours the marks */
} chart_t;

/* The chart of a key */
typedef struct {
    lv_obj_t *card, *state; /* state: "OK", "NG (Point 4)", top right */
    lv_obj_t *band, *band_label, *chart, *empty;
    lv_obj_t *grid[KEY_GRID], *grid_no[KEY_GRID]; /* the force scale: a line and its number */
    lv_chart_series_t *line[KEY_PTS];
    lv_obj_t *swatch[KEY_PTS], *res[KEY_PTS], *val[KEY_PTS]; /* under it: the line's colour, "4: OK", "352 gf 41%" */
    uint32_t seq[KEY_PTS]; /* curves drawn */
    int8_t shown[KEY_PTS]; /* hmi_pt_t drawn, -1: none yet */
    float fmin, fmax;      /* Max Force range drawn */
    int8_t look;           /* the stroke of the card: 0 plain, 1 a point is pressed, 2 NG; -1 none yet */
} keycard_t;

static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR result_status_t s_res;
static EXT_RAM_BSS_ATTR inspect_curve_t s_curve;
static EXT_RAM_BSS_ATTR int32_t s_ys[INSPECT_CURVE_BINS];
static EXT_RAM_BSS_ATTR float s_merged[KEY_PTS][INSPECT_CURVE_BINS]; /* key_draw() */

typedef enum {
    BAR_NEUTRAL,
    BAR_SUCCESS,
    BAR_CAUTION,
    BAR_CRITICAL,
    BAR_ACCENT,
} bar_kind_t;

static const struct {
    uint32_t bg, stroke, text;
} s_bar_look[] = {
    [BAR_NEUTRAL] = {HMI_WHITE, HMI_STROKE, HMI_TEXT},
    [BAR_SUCCESS] = {HMI_SUCCESS_BG, 0xB4DFB0, HMI_SUCCESS},
    [BAR_CAUTION] = {HMI_CAUTION_BG, 0xF0D48A, HMI_CAUTION},
    [BAR_CRITICAL] = {HMI_CRITICAL_BG, 0xF3C6C1, HMI_CRITICAL},
    [BAR_ACCENT] = {0xEBF3FC, 0xC7DDF4, HMI_ACCENT},
};

/* The one button beside the line that helps */
typedef enum {
    ACT_NONE,
    ACT_HOME,
    ACT_RESET,
    ACT_INIT,
    ACT_CLOCK, /* no button: a tap on the line itself */
} act_t;

/* The line that says what to do; compared byte by byte, so set to 0 before it is filled */
typedef struct {
    int32_t kind;  /* bar_kind_t */
    int32_t icon;  /* hmi_icon_t */
    int32_t act;   /* act_t */
    int32_t ready; /* START would be taken */
    char title[96];
    char text[160];
} msg_t;

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *recipe_btn, *recipe_label, *recipe_icon;
    lv_obj_t *ok_value, *ng_value, *ok_share, *ng_share, *total_value;
    lv_obj_t *tact_value;
    hmi_phone_t phone;
    lv_obj_t *row[N_POINTS], *row_no[N_POINTS], *row_res[N_POINTS]; /* the table */
    int8_t row_state[N_POINTS];
    lv_obj_t *key_cell[N_KEYS], *key_name[N_KEYS]; /* the table: green or red, hmi_key_result() */
    int8_t key_res[N_KEYS]; /* hmi_pt_t drawn */
    lv_obj_t *bar;     /* the verdict */
    lv_obj_t *big;     /* OK or NG, large, or "5/12"; else a dash */
    lv_obj_t *run_bar; /* along its bottom while a run goes */
    lv_obj_t *force_name, *force_value;
    int8_t bar_shown; /* bar_kind_t drawn, -1: none yet */
    bool run_was_busy;   /* run_bar: a run went at the last update */
    bool run_had_point;  /* run_bar: the run has reached a point (point -1 again: on its way out) */
    uint32_t run_end_at; /* run_bar: the run ended, the bar stands full until RUN_BAR_HOLD_MS after; 0: not */
    lv_obj_t *start_btn, *start_icon, *start_label;
    lv_obj_t *msg_box, *msg_icon, *msg_title, *msg_text;
    lv_obj_t *org_btn, *reset_btn, *reset_icon, *reset_label;
    lv_obj_t *init_btn, *init_icon, *init_label;
    uint32_t reset_at;   /* RESET was tapped, 0: not */
    msg_t msg;           /* drawn */
    bool msg_drawn;
    int8_t busy_shown;   /* the recipe shown as unavailable while a run is busy */
    keycard_t key[N_KEYS];
    lv_timer_t *poll;
} s_m;

/* Details of one point: the curve large, and three values under it (Click: Max A, Min B, Click Rate =
 * (A - B) / A; Linear: peak, travel, contact). */
#define DT_CELLS 3

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *ov; /* NULL: closed */
    int point;
    chart_t ch;
    lv_obj_t *tabs; /* the three points of the key */
    lv_obj_t *cell[DT_CELLS], *head[DT_CELLS], *val[DT_CELLS], *lim[DT_CELLS];
    lv_obj_t *note;
    lv_timer_t *poll; /* opened from Teaching: Home, which polls, is not there */
} s_dt;

static void details_open(int point);
static void details_update(void);
static void details_close(void);

/* ---- What the machine needs ---- */

static panel_status_t s_pst;   /* buttons of the panel */
static inspect_machine_t s_mc; /* machine setup */

static bool all_homed(void)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (s_v.ax[i].fitted && (!s_v.ax[i].present || !s_v.ax[i].homed)) {
            return false;
        }
    }
    return true;
}

static bool verdict_is(uint8_t v)
{
    const inspect_status_t *st = &s_v.seq;
    return st->verdict == v && !st->test && !st->busy && st->state != INSPECT_ST_ERROR && !s_v.emergency;
}

static void set(msg_t *m, bar_kind_t kind, hmi_icon_t icon, act_t act, const char *title, const char *text)
{
    m->kind = kind;
    m->icon = icon;
    m->act = act;
    snprintf(m->title, sizeof(m->title), "%s", title);
    snprintf(m->text, sizeof(m->text), "%s", text);
}

#define CALL " If it stays, call a technician"
#define RESET_SHOWN_MS 2000 /* "RESET" stands on the line that long after a tap */

static void message_error(msg_t *m)
{
    const inspect_status_t *st = &s_v.seq;
    /* Short for the common ones, so the axis and the point still fit beside it; Alarms has the full text */
    const char *what = st->error == INSPECT_ERR_AXIS_ERROR ? ecat_axis_error_text(st->axis_error)
                                                           : inspect_err_text(st->error);
    const char *todo = "Press RESET." CALL;
    char clamp[40], fix[96];
    switch (st->error) {
    case INSPECT_ERR_CLAMP: { /* B1 clamp 1 closed, B2 open, B3 clamp 2 closed, B4 open */
        static const char *const b[2][4] = {{"", "B2", "B4", "B2 and B4"}, {"", "B1", "B3", "B1 and B3"}};
        const uint8_t k = st->grip_bad & 3u;
        snprintf(clamp, sizeof(clamp), "%s NOT %s", k == 3 ? "CLAMPS 1 AND 2" : k == 2 ? "CLAMP 2" : "CLAMP 1",
                 st->grip_on ? "CLOSED" : "OPEN");
        snprintf(fix, sizeof(fix), "Check air and sensor %s, then RESET", b[st->grip_on][k]);
        what = clamp;
        todo = fix;
        break;
    }
    case INSPECT_ERR_EMERGENCY:
        set(m, BAR_CRITICAL, HMI_ICON_ERROR, ACT_RESET, "EMERGENCY STOP WAS PRESSED", "Press RESET, then ORG");
        return;
    case INSPECT_ERR_COLLISION:
        what = "PROBE HIT SOMETHING";
        todo = "Clear what the probe hit, then press RESET";
        break;
    case INSPECT_ERR_OVERLOAD:
        what = "FORCE TOO HIGH";
        todo = "Check the phone is seated, then press RESET";
        break;
    case INSPECT_ERR_NO_FORCE:
        what = "NO FORCE READING";
        todo = "Check the load cell cable, then press RESET";
        break;
    case INSPECT_ERR_BUS:
        what = "SERVO CONNECTION LOST";
        todo = "Check servo power and cable, then press RESET";
        break;
    default:
        break;
    }
    char t[96];
    size_t n = (size_t)snprintf(t, sizeof(t), "%s", what);
    if (st->err_axis >= 0 && n < sizeof(t)) {
        n += (size_t)snprintf(t + n, sizeof(t) - n, " · axis %s", inspect_axis_role_text(st->err_axis));
    }
    if (st->point >= 0 && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " · point %d", st->point + 1);
    }
    set(m, BAR_CRITICAL, HMI_ICON_ERROR, ACT_RESET, t, todo);
}

static void message_busy(msg_t *m)
{
    const inspect_status_t *st = &s_v.seq;
    char t[96], u[160];
    if (st->run == INSPECT_RUN_HOME) {
        snprintf(t, sizeof(t), "HOMING");
    } else if (st->run == INSPECT_RUN_INIT) {
        snprintf(t, sizeof(t), "INIT");
    } else if (st->run == INSPECT_RUN_CYCLE && st->point >= 0) {
        snprintf(t, sizeof(t), "%s %d/%u", st->test ? "TESTING POINT" : "MEASURING POINT", st->point + 1, s_r.n_points);
    } else {
        snprintf(t, sizeof(t), "MACHINE RUNNING");
    }
    snprintf(u, sizeof(u), "%s. Keep hands out", inspect_state_text(st->state));
    set(m, BAR_ACCENT, HMI_ICON_SYNC, ACT_NONE, t, u);
}

static bool s_taken; /* the phone measured last was taken out (tact_follow()) */

/* The cycle is over and its phone still in the fixture: what to do with it. @return false: no verdict to show */
static bool message_verdict(msg_t *m)
{
    if (s_taken || !(verdict_is(INSPECT_V_OK) || verdict_is(INSPECT_V_NG))) {
        return false;
    }
    if (verdict_is(INSPECT_V_OK)) {
        set(m, BAR_SUCCESS, HMI_ICON_CHECK, ACT_NONE, "OK: DONE",
            "Load the next phone, press START");
        return true;
    }
    char t[96];
    size_t n = (size_t)snprintf(t, sizeof(t), "NG: POINT");
    const char *sep = " ";
    for (int i = 0; i < s_r.n_points && n < sizeof(t); i++) {
        if (s_v.seq.res[i].verdict == INSPECT_V_NG) {
            n += (size_t)snprintf(t + n, sizeof(t) - n, "%s%d", sep, i + 1);
            sep = ", ";
        }
    }
    set(m, BAR_CRITICAL, HMI_ICON_ERROR, ACT_NONE, t, "Set it aside, load the next one, press START");
    return true;
}

/* The first thing that stands in the way of a start, else "READY" */
static void message(msg_t *m)
{
    memset(m, 0, sizeof(*m));
    const inspect_status_t *st = &s_v.seq;
    panel_status(&s_pst);
    char t[96], u[160];
    if (s_v.emergency) {
        set(m, BAR_CRITICAL, HMI_ICON_ERROR, ACT_NONE, "EMERGENCY STOP",
            "Release it, press RESET, then ORG");
        return;
    }
    if (st->state == INSPECT_ST_ERROR) {
        message_error(m);
        return;
    }
    if (st->busy) {
        message_busy(m);
        return;
    }
    if (!s_v.bus_ok) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "SERVO NOT CONNECTED",
            "Check servo power and EtherCAT cable");
        return;
    }
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (s_v.ax[i].fitted && (!s_v.ax[i].present || s_v.ax[i].fault)) {
            const bool fault = s_v.ax[i].present;
            snprintf(t, sizeof(t), "%s: AXIS %s", fault ? "SERVO FAULT" : "SERVO NOT FOUND", inspect_axis_role_text(i));
            set(m, fault ? BAR_CRITICAL : BAR_CAUTION, fault ? HMI_ICON_ERROR : HMI_ICON_WARNING,
                fault ? ACT_RESET : ACT_NONE, t,
                fault ? "Press RESET." CALL : "Check servo power and EtherCAT cable");
            return;
        }
    }
    if (!s_pst.link_ok) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "IO BOARD NOT CONNECTED",
            "Check its power and cable, or call a technician");
        return;
    }
    if (s_pst.active[PANEL_IN_STOP]) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "STOP IS PRESSED", "Release STOP on the machine, or check "
                                        "its wire");
        return;
    }
    if (!all_homed()) {
        set(m, BAR_CAUTION, HMI_ICON_HOME, ACT_HOME, "NOT HOMED", "Press ORG and keep hands out");
        return;
    }
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (s_v.ax[i].fitted && !s_v.ax[i].enabled) {
            set(m, BAR_CAUTION, HMI_ICON_HOME, ACT_HOME, "SERVO IS OFF", "Press ORG to switch the servo on again");
            return;
        }
    }
    int bad = -1, taught = 0;
    size_t n;
    const char *why = inspect_check(&s_r, &s_mc, -1, &bad);
    if (why) {
        for (int i = 0; i < s_r.n_points; i++) {
            taught += inspect_point_taught(&s_r.pt[i]);
        }
        if (taught < s_r.n_points) {
            snprintf(u, sizeof(u), "%d of %u taught. Teach the rest in MANUAL", taught, s_r.n_points);
            set(m, BAR_CAUTION, HMI_ICON_TARGET, ACT_NONE, "POINTS NOT TAUGHT", u);
        } else {
            n = bad >= 0 ? (size_t)snprintf(u, sizeof(u), "Point %d: ", bad + 1) : 0;
            snprintf(u + n, sizeof(u) - n, "%s", why);
            set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "SETTING NOT VALID", u);
        }
        return;
    }
    if (s_pst.force) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "OUTPUTS ARE FORCED", "Switch them off in Settings › IO board");
        return;
    }
    if (s_v.manual) {
        set(m, BAR_CAUTION, HMI_ICON_LOCK, ACT_NONE, "MACHINE IS IN MANUAL", "Tap AUTO at the top left to measure");
        return;
    }
    if (!s_v.force_ok) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_NONE, "NO FORCE READING", "Check the load cell cable, or call a technician");
        return;
    }
    result_cfg_t rc;
    result_cfg_get(&rc);
    result_status(&s_res);
    if (rc.need_qr && s_res.qr[0] == '\0') {
        set(m, BAR_CAUTION, HMI_ICON_QR, ACT_NONE, "SCAN THE QR CODE", "Scan the QR code of the phone");
        return;
    }
    panel_cfg_t pc;
    panel_cfg_get(&pc);
    m->ready = !s_v.no_watch;
    /* Stopped short: Y stands at a point and the phone is clamped (user, 2026-12-28) */
    if ((st->run == INSPECT_RUN_CYCLE && !st->test && !st->done) || (st->run == INSPECT_RUN_INIT && !st->done)) {
        set(m, BAR_CAUTION, HMI_ICON_WARNING, ACT_INIT, "STOPPED", "Press INIT to go back to the start");
        return;
    }
    if (message_verdict(m)) {
        return;
    }
    if (s_v.no_watch) {
        set(m, BAR_ACCENT, HMI_ICON_INFO, ACT_NONE, "LOAD A PHONE", "Seat it, then press both START buttons");
        return;
    }
    /* START works without a clock too (user, 2026-12-29), so this comes last; "Set clock" is red in the title bar all
     * the time */
    if (!machine_clock_valid()) {
        set(m, BAR_CRITICAL, HMI_ICON_CLOCK, ACT_CLOCK, "DATE AND TIME NOT SET", "Results get no date. Tap here to set it");
        return;
    }
    set(m, BAR_SUCCESS, HMI_ICON_CHECK, ACT_NONE, "READY",
        pc.use_watch ? "Phone loaded, press both START buttons together" : "Load a phone, press both START buttons "
                                        "together");
}

/* Tact time of the last cycle, ms (0: none), followed on every page by the shell timer */
static uint32_t s_tact_last;

static void tact_follow(void)
{
    s_tact_last = s_v.seq.tact_ms;
    if (s_v.seq.busy) {
        s_taken = false;
    } else if (s_v.no_watch) {
        s_taken = true;
    }
}

/* ---- Start refused: what is missing (user, 2026-12-14) ---- */

/* What keeps a run from starting, and what to do, for the dialog */
static void refusal_text(int kind, int err, const char *why, char *t, size_t n)
{
    char w[160];
    switch (kind) {
    case PANEL_REFUSED_TWO_HAND:
        snprintf(t, n, "The two START buttons were not pressed together.\nPress both at the same time.");
        return;
    case PANEL_REFUSED_STOP:
        snprintf(t, n, "STOP or the emergency stop is pressed.\nRelease it, then press START again.");
        return;
    case PANEL_REFUSED_FORCED:
        snprintf(t, n, "The outputs are forced in Settings › IO board.\nSwitch Force outputs off first.");
        return;
    default:
        break;
    }
    switch (err) {
    case INSPECT_ERR_MANUAL:
        snprintf(t, n, "The machine is in MANUAL, so START is locked.\nTap AUTO at the top left, then press START.");
        break;
    case INSPECT_ERR_NO_WATCH:
        snprintf(t, n, "The sensor does not see a phone.\nPut the phone in the fixture, flat against its stops (the "
                       "sensor can miss a phone set askew).");
        break;
    case INSPECT_ERR_NOT_HOMED:
        snprintf(t, n, "The machine is not homed.\nPress ORG and wait until it is done.");
        break;
    case INSPECT_ERR_EMERGENCY:
        snprintf(t, n, "The emergency stop is pressed.\nRelease it, press RESET, then ORG.");
        break;
    case INSPECT_ERR_AXIS_FAULT:
        snprintf(t, n, "A servo drive is in fault.\nPress RESET, then ORG.");
        break;
    case INSPECT_ERR_AXIS_OFF:
        snprintf(t, n, "A servo is off.\nPress ORG.");
        break;
    case INSPECT_ERR_BUS:
    case INSPECT_ERR_AXIS_MISSING:
        snprintf(t, n, "EtherCAT is not running, or an axis is missing.\nCheck the servo power and the EtherCAT "
                       "cable (Settings › EtherCAT).");
        break;
    case INSPECT_ERR_BUSY:
        snprintf(t, n, "The machine is running, or an error waits for RESET.\nWait until it is done, or press RESET.");
        break;
    case INSPECT_ERR_NO_CODE:
        snprintf(t, n, "No QR code scanned.\nScan the QR code of the phone, then press START.");
        break;
    case INSPECT_ERR_NO_FORCE:
        snprintf(t, n, "No load cell reading.\nCheck its cable (Settings › Load cell).");
        break;
    case INSPECT_ERR_STOP_ON:
        snprintf(t, n, "STOP is pressed (IN10).\nRelease it, or check its wire.");
        break;
    case INSPECT_ERR_RECIPE:
        strlcpy(w, why ? why : "", sizeof(w));
        snprintf(t, n, "The settings are not complete%s%s.\nCheck them in MANUAL › Teach.", w[0] ? ":\n" : "", w);
        break;
    default:
        strlcpy(w, why ? why : "", sizeof(w));
        snprintf(t, n, "%s%s%s.", inspect_err_text((uint8_t)err), w[0] ? ": " : "", w);
        break;
    }
}

/* The dialog, unless one is open already (a START held again does not stack them) */
static void refusal_show(const char *title, int kind, int err, const char *why)
{
    if (lv_obj_get_child_count(lv_layer_top()) > 0) {
        return;
    }
    char t[400];
    refusal_text(kind, err, why, t, sizeof(t));
    hmi_confirm(title, t, "OK", false, NULL, NULL);
}

void hmi_refusal_show(const char *title, int err, const char *why)
{
    refusal_show(title, PANEL_REFUSED_RUN, err, why);
}

void hmi_inspect_tick(void)
{
    inspect_view(&s_v);
    tact_follow();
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

void hmi_home_ask(void)
{
    hmi_confirm("Home the machine?",
                "The servos switch on. X homes first and backs off, then Y homes. Keep hands out of the machine.",
                "ORG", false, home_confirm_cb, NULL);
}

static void msg_cb(lv_event_t *e)
{
    (void)e;
    if (s_m.msg.act == ACT_CLOCK) {
        hmi_clock_ask();
    }
}

static void org_cb(lv_event_t *e)
{
    (void)e;
    hmi_home_ask();
}

/* RESET: the error of the last run and the faults of the drives, as the button of the panel */
static void reset_cb(lv_event_t *e)
{
    (void)e;
    inspect_view(&s_v);
    if (s_v.emergency) {
        hmi_confirm("Cannot reset", "The emergency stop is pressed.\nRelease it, press RESET, then ORG.", "OK", false, NULL,
                    NULL);
    } else if (s_v.seq.busy) {
        hmi_confirm("Cannot reset", "The machine is running.\nPress STOP first.", "OK", false, NULL, NULL);
    } else {
        inspect_reset();
        s_m.reset_at = lv_tick_get() | 1;
    }
}

static void init_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        run(INSPECT_RUN_INIT, -1, "Cannot init");
    }
}

/* INIT: back to where a cycle starts (INSPECT_RUN_INIT; user, 2026-12-28) */
static void init_cb(lv_event_t *e)
{
    (void)e;
    inspect_view(&s_v);
    if (s_v.emergency) {
        hmi_confirm("Cannot init", "The emergency stop is pressed.\nRelease it, then press INIT.", "OK", false, NULL, NULL);
        return;
    }
    if (s_v.seq.busy) {
        hmi_confirm("Cannot init", "The machine is running.\nPress STOP first.", "OK", false, NULL, NULL);
        return;
    }
    hmi_confirm("Go back to the start?",
                all_homed() ? "X backs off, Y goes to Ready, then the clamps open. Errors and the results on the screen "
                              "are cleared. Keep hands out of the machine."
                            : "The servos switch on and X, then Y home. Then the clamps open. Errors and the results on "
                              "the screen are cleared. Keep hands out of the machine.",
                "INIT", false, init_confirm_cb, NULL);
}

static void recipe_pick_cb(int index, void *user)
{
    (void)user;
    if (inspect_recipe_select((uint8_t)index) != ESP_OK) {
        hmi_confirm("Model not changed", "The machine is running: wait until it is done.", "OK", false, NULL, NULL);
    }
    for (int k = 0; k < N_KEYS; k++) {
        memset(s_m.key[k].shown, -1, sizeof(s_m.key[k].shown)); /* redraw */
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
    hmi_choice("Phone model", opts, s_v.slot, recipe_pick_cb, NULL);
}

/* ---- Layout ---- */

/* A value in the top row: what it is, white on a dark band as in the head of the table; under it the value,
 * its unit and, beside it, `*side` (OK and NG: their share; NULL: none). `grow`: its share of the width.
 * @return the caption */
static lv_obj_t *tile(lv_obj_t *row, int grow, const char *caption, const char *unit, uint32_t color,
                      lv_obj_t **value, lv_obj_t **side)
{
    lv_obj_t *t = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_size(t, 0, LV_PCT(100));
    lv_obj_set_flex_grow(t, grow);
    lv_obj_t *band = hmi_box(t, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(band, LV_PCT(100), TILE_CAP_H);
    lv_obj_set_flex_align(band, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_color(band, HMI_C(TABLE_HEAD), 0);
    lv_obj_set_style_bg_opa(band, LV_OPA_COVER, 0);
    lv_obj_t *cap = hmi_label(band, caption, TILE_CAP_PX, HMI_SEMIBOLD, HMI_WHITE);

    lv_obj_t *area = hmi_box(t, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    lv_obj_set_flex_align(area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    if (lv_obj_get_index(t) > 0) { /* a line to the value on its left */
        lv_obj_set_style_border_width(area, 1, 0);
        lv_obj_set_style_border_side(area, LV_BORDER_SIDE_LEFT, 0);
        lv_obj_set_style_border_color(area, HMI_C(HMI_STROKE), 0);
    }
    lv_obj_t *v = hmi_box(area, LV_FLEX_FLOW_ROW, HMI_S(4));
    lv_obj_set_flex_align(v, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    *value = hmi_label(v, "", TILE_VAL_PX, HMI_SEMIBOLD, color);
    if (unit) {
        lv_obj_t *u = hmi_label(v, unit, TILE_SUB_PX, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_style_pad_bottom(u, HMI_S(3), 0); /* on the baseline of the value */
    }
    if (side) {
        *side = hmi_label(v, "", TILE_SUB_PX, HMI_REGULAR, color);
        lv_obj_set_style_pad_bottom(*side, HMI_S(3), 0);
    }
    return cap;
}

/* ---- The phone picture and its arrows ---- */

static hmi_pt_t pt_state(int i)
{
    if (i < 0 || i >= s_r.n_points || !s_r.pt[i].enabled) {
        return HMI_PT_OFF;
    }
    const inspect_status_t *st = &s_v.seq;
    const inspect_result_t *r = &st->res[i];
    if (st->busy && st->point == i) {
        return HMI_PT_NOW;
    }
    switch (r->status) {
    case INSPECT_RES_DONE:
        return r->verdict == INSPECT_V_OK ? HMI_PT_OK : r->verdict == INSPECT_V_NG ? HMI_PT_NG : HMI_PT_MEASURED;
    case INSPECT_RES_FAILED:
        return HMI_PT_FAILED;
    default:
        return HMI_PT_NONE;
    }
}

/* The model, and the phone picture with an arrow for each point */
static void build_phone(lv_obj_t *row)
{
    lv_obj_t *card = hmi_card(row, CARD_PAD, CARD_PAD, HMI_S(4));
    lv_obj_set_size(card, PHONE_W, LV_PCT(100));

    lv_obj_t *head = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(head, LV_PCT(100));
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_m.recipe_btn = hmi_control(head, 0, RECIPE_H);
    lv_obj_set_flex_grow(s_m.recipe_btn, 1);
    lv_obj_set_style_pad_hor(s_m.recipe_btn, HMI_S(6), 0);
    lv_obj_set_style_pad_column(s_m.recipe_btn, HMI_S(2), 0);
    s_m.recipe_label = hmi_label(s_m.recipe_btn, "", MODEL_PX, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_m.recipe_label, 0);
    lv_obj_set_flex_grow(s_m.recipe_label, 1);
    lv_label_set_long_mode(s_m.recipe_label, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.recipe_label, lv_font_get_line_height(hmi_font(MODEL_PX, HMI_SEMIBOLD)));
    s_m.recipe_icon = hmi_icon(s_m.recipe_btn, HMI_ICON_CHEVRON_DOWN, HMI_S(11), HMI_TEXT_2);
    lv_obj_add_event_cb(s_m.recipe_btn, recipe_cb, LV_EVENT_CLICKED, NULL);
    char t[32];
    snprintf(t, sizeof(t), "%d Keys × %d Pts", N_KEYS, KEY_PTS);
    hmi_label(head, t, MODEL_PX, HMI_SEMIBOLD, HMI_ACCENT);

    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    lv_obj_update_layout(card);
    hmi_phone_create(&s_m.phone, area, NULL, NULL);
    s_m.phone.show_result = true; /* user, 2026-12-29 */
}

static void phone_update(void)
{
    uint8_t s[N_POINTS];
    for (int i = 0; i < N_POINTS; i++) {
        s[i] = (uint8_t)pt_state(i);
    }
    hmi_phone_set(&s_m.phone, s);
}

/* ---- The table ---- */

static void row_cb(lv_event_t *e)
{
    details_open((int)(intptr_t)lv_event_get_user_data(e));
}

static lv_obj_t *table_cell(lv_obj_t *row, const char *text, int grow, hmi_weight_t weight, uint32_t color)
{
    lv_obj_t *l = hmi_label(row, text, HMI_S(12), weight, color);
    lv_obj_set_width(l, 0);
    lv_obj_set_flex_grow(l, grow);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_CLIP);
    return l;
}

static void line_top(lv_obj_t *o)
{
    lv_obj_set_style_border_side(o, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_border_width(o, 1, 0);
    lv_obj_set_style_border_color(o, HMI_C(HMI_STROKE_CTRL), 0);
}

/* The 12 points with their result: the key beside its three */
static void build_table(lv_obj_t *row)
{
    lv_obj_t *card = hmi_card(row, CARD_PAD, CARD_PAD, HMI_S(5));
    lv_obj_set_size(card, TABLE_W, LV_PCT(100));
    lv_obj_t *title = hmi_label(card, "3-Point Results", HMI_S(12), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(title, LV_PCT(100));
    lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);

    const int32_t key_w = HMI_S(70);
    lv_obj_t *tab = hmi_box(card, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(tab, LV_PCT(100));
    lv_obj_set_flex_grow(tab, 1);
    lv_obj_set_style_border_width(tab, 1, 0);
    lv_obj_set_style_border_color(tab, HMI_C(HMI_STROKE), 0);
    lv_obj_t *head = hmi_box(tab, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(head, LV_PCT(100), HMI_S(20));
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_bg_color(head, HMI_C(TABLE_HEAD), 0);
    lv_obj_set_style_bg_opa(head, LV_OPA_COVER, 0);
    lv_obj_t *h = table_cell(head, "Key", 0, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_set_width(h, key_w);
    table_cell(head, "No.", 2, HMI_SEMIBOLD, HMI_WHITE);
    table_cell(head, "Result", 3, HMI_SEMIBOLD, HMI_WHITE);

    for (int k = 0; k < N_KEYS; k++) {
        lv_obj_t *g = hmi_box(tab, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_width(g, LV_PCT(100));
        lv_obj_set_flex_grow(g, 1);
        lv_obj_set_flex_align(g, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        line_top(g);
        lv_obj_t *cell = hmi_box(g, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_size(cell, key_w, LV_PCT(100));
        lv_obj_set_flex_align(cell, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *name = table_cell(cell, inspect_key_name(k), 1, HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_style_text_font(name, hmi_font(HMI_S(11), HMI_SEMIBOLD), 0); /* "VOL-DOWN" with some room */
        s_m.key_cell[k] = cell;
        s_m.key_name[k] = name;
        s_m.key_res[k] = HMI_PT_NONE;
        lv_obj_t *col = hmi_box(g, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_size(col, 0, LV_PCT(100));
        lv_obj_set_flex_grow(col, 1);
        lv_obj_set_style_border_side(col, LV_BORDER_SIDE_LEFT, 0);
        lv_obj_set_style_border_width(col, 1, 0);
        lv_obj_set_style_border_color(col, HMI_C(HMI_STROKE_CTRL), 0);
        for (int p = 0; p < KEY_PTS; p++) {
            const int i = k * KEY_PTS + p;
            lv_obj_t *r = hmi_box(col, LV_FLEX_FLOW_ROW, 0);
            lv_obj_set_width(r, LV_PCT(100));
            lv_obj_set_flex_grow(r, 1);
            lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_clickable(r, true);
            lv_obj_add_event_cb(r, row_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
            if (p) {
                line_top(r);
            }
            char t[8];
            snprintf(t, sizeof(t), "%d", i + 1);
            s_m.row[i] = r;
            s_m.row_no[i] = table_cell(r, t, 2, HMI_REGULAR, HMI_TEXT);
            s_m.row_res[i] = table_cell(r, "", 3, HMI_SEMIBOLD, HMI_TEXT);
            s_m.row_state[i] = -1;
        }
    }
}

/* "OK", "NG", ... as the table and the charts write a point */
static const char *pt_text(hmi_pt_t s)
{
    switch (s) {
    case HMI_PT_NOW: return "Run";
    case HMI_PT_OK: return "OK";
    case HMI_PT_NG: return "NG";
    case HMI_PT_MEASURED: return "Done";
    case HMI_PT_FAILED: return "Error";
    default: return NONE;
    }
}

static uint32_t pt_color(hmi_pt_t s)
{
    return s == HMI_PT_NOW                      ? HMI_ACCENT
           : s == HMI_PT_OK                     ? HMI_SUCCESS
           : s == HMI_PT_NG || s == HMI_PT_FAILED   ? HMI_CRITICAL
           : s == HMI_PT_MEASURED               ? HMI_TEXT_2
                                            : HMI_TEXT_3;
}

static void table_update(void)
{
    uint8_t all[N_POINTS];
    for (int i = 0; i < N_POINTS; i++) {
        all[i] = (uint8_t)pt_state(i);
    }
    for (int k = 0; k < N_KEYS; k++) { /* user, 2026-12-29: here and on the picture */
        const hmi_pt_t res = hmi_key_result(all, k);
        if ((int8_t)res != s_m.key_res[k]) {
            s_m.key_res[k] = (int8_t)res;
            const bool plain = res == HMI_PT_NONE;
            lv_obj_set_style_bg_color(s_m.key_cell[k], HMI_C(res == HMI_PT_OK ? HMI_SUCCESS : HMI_CRITICAL), 0);
            lv_obj_set_style_bg_opa(s_m.key_cell[k], plain ? LV_OPA_TRANSP : LV_OPA_COVER, 0);
            lv_obj_set_style_text_color(s_m.key_name[k], HMI_C(plain ? HMI_TEXT : HMI_WHITE), 0);
        }
    }
    for (int i = 0; i < N_POINTS; i++) {
        const hmi_pt_t s = (hmi_pt_t)all[i];
        if (s_m.row_state[i] == (int8_t)s) {
            continue;
        }
        s_m.row_state[i] = (int8_t)s;
        const bool bad = s == HMI_PT_NG || s == HMI_PT_FAILED;
        lv_obj_set_style_bg_color(s_m.row[i], HMI_C(bad ? HMI_CRITICAL_BG : HMI_ACCENT_BG), 0);
        lv_obj_set_style_bg_opa(s_m.row[i], bad || s == HMI_PT_NOW ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_style_text_color(s_m.row_no[i], HMI_C(bad ? HMI_CRITICAL : s == HMI_PT_OFF ? HMI_TEXT_OFF : HMI_TEXT), 0);
        hmi_set_text(s_m.row_res[i], pt_text(s));
        lv_obj_set_style_text_color(s_m.row_res[i], HMI_C(pt_color(s)), 0);
    }
}

/* ---- The top row ---- */

/* A block of values: a card with a strong edge whose parts lie side by side. Two of them since 2026-12-29
 * (user: Force and Tact time in one, Total, OK, NG and their reset in the other, both to stand out).
 * `w` 0: the width left over */
static lv_obj_t *frame(lv_obj_t *row, int32_t w)
{
    lv_obj_t *f = hmi_card(row, 0, 0, 0);
    lv_obj_set_flex_flow(f, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_size(f, w, LV_PCT(100));
    lv_obj_set_flex_grow(f, w ? 0 : 1);
    lv_obj_set_style_border_width(f, 2, 0);
    lv_obj_set_style_border_color(f, HMI_C(TABLE_HEAD), 0);
    lv_obj_set_style_border_post(f, true, 0); /* over the square corners of the reset button */
    lv_obj_set_style_clip_corner(f, true, 0); /* the bands and the reset button keep the round corners */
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
        hmi_confirm("Counter not reset", "The machine is running: wait until it is done.", "OK", false, NULL, NULL);
        return;
    }
    hmi_confirm("Reset the counter?", "Total, OK and NG go back to 0. Saved results and the files on the USB disk stay.", "Reset", true,
                counts_reset_go_cb, NULL);
}

/* At the right end of the counters' frame: a reset icon over "Reset count" */
static void counts_reset_button(lv_obj_t *f)
{
    lv_obj_t *b = hmi_control(f, HMI_S(54), LV_PCT(100));
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(b, HMI_S(1), 0);
    lv_obj_set_style_radius(b, 0, 0); /* the frame rounds the corners */
    lv_obj_set_style_border_side(b, LV_BORDER_SIDE_LEFT, 0);
    lv_obj_set_style_border_color(b, HMI_C(HMI_STROKE), 0);
    hmi_elevation(b, 0);
    hmi_icon(b, HMI_ICON_RESET, HMI_S(14), HMI_TEXT);
    lv_obj_t *l = hmi_label(b, "Reset\ncount", HMI_S(11), HMI_REGULAR, HMI_TEXT); /* not the machine's Reset */
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(b, counts_reset_cb, LV_EVENT_CLICKED, NULL);
}

/* The verdict: OK or NG large, the point a cycle is at, else a dash; the run bar along its bottom */
static void build_state(lv_obj_t *row)
{
    s_m.bar = hmi_card(row, 0, 0, 0);
    lv_obj_set_flex_flow(s_m.bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_size(s_m.bar, STATE_W, LV_PCT(100));
    lv_obj_set_style_clip_corner(s_m.bar, true, 0); /* the run bar keeps the round corners */
    lv_obj_set_flex_align(s_m.bar, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_m.big = hmi_label(s_m.bar, "", HMI_S(34), HMI_SEMIBOLD, HMI_TEXT);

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
        return "The emergency stop is pressed: release it, then press RESET.";
    }
    if (st->busy) {
        return "The machine is running: wait until it is done, or press STOP.";
    }
    if (st->state == INSPECT_ST_ERROR) {
        return "An error waits: press RESET first.";
    }
    if (!s_v.bus_ok) {
        return "EtherCAT is not running.";
    }
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (!s_v.ax[i].fitted) {
            continue;
        }
        if (!s_v.ax[i].present || !s_v.ax[i].homed) {
            return "The machine is not homed: press All ORG on the Jog page.";
        }
        if (s_v.ax[i].fault) {
            return "A servo drive is in fault: press RESET, then ORG.";
        }
        if (!s_v.ax[i].enabled) {
            return "A servo is off: press All Servo On on the Jog page.";
        }
    }
    if (!s_pst.link_ok) {
        return "The IO board does not answer, so the phone cannot be held.";
    }
    if (s_pst.active[PANEL_IN_STOP]) {
        return "STOP is pressed (IN10): release it, or check its wire.";
    }
    if (!s_v.force_ok) {
        return "No load cell reading.";
    }
    if (s_v.no_watch) {
        return "No phone in the fixture: load one, or switch the sensor off on the Jog page.";
    }
    inspect_machine_get(&s_mc);
    static char t[192];
    const char *why = inspect_recipe_check(&s_r, &s_mc, p, NULL);
    if (why == NULL) {
        return NULL;
    }
    snprintf(t, sizeof(t), "Point %d: %s.", p + 1, why);
    return t;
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
    if (err != INSPECT_ERR_NONE) {
        hmi_refusal_show("Test not started", err, why);
    }
}

static void clamp_go_cb(bool ok, void *user)
{
    (void)user;
    if (ok && inspect_hold(true) != ESP_OK) {
        hmi_confirm("Phone not clamped", "The machine is running: press STOP first.", "OK", false, NULL, NULL);
    }
}

static void test_ask(int p)
{
    if (!hmi_shell_rail_shown() || p < 0 || p >= s_r.n_points) { /* only in MANUAL */
        return;
    }
    char title[48], t[320];
    const char *why = test_blocked(p);
    if (why) {
        snprintf(title, sizeof(title), "Cannot test point %d", p + 1);
        hmi_confirm(title, why, "OK", false, NULL, NULL);
        return;
    }
    if (!s_v.held) {
        const bool on = s_v.seq.fix || s_v.seq.clamp;
        if (s_v.seq.fix && (s_v.seq.clamp || s_mc.use_clamp == INSPECT_HOLD_FIX)) { /* on, but not seen closed */
            hmi_confirm("Phone not clamped",
                        "The clamps are on, but the sensors do not see both closed (B1 and B3). Check the air pressure and "
                        "the phone, then tap Test again.",
                        "OK", false, NULL, NULL);
            return;
        }
        snprintf(t, sizeof(t),
                 "%s, so point %d is not tested. Seat the phone, keep hands out and tap Clamp phone. Then tap Test again.",
                 on ? "Only one clamp is on" : "The phone is not clamped", p + 1);
        hmi_confirm("Phone not clamped", t, "Clamp phone", false, clamp_go_cb, NULL);
        return;
    }
    const inspect_press_t *q = &s_r.pt[p].press;
    snprintf(title, sizeof(title), "Test point %d?", p + 1);
    snprintf(t, sizeof(t),
             "Y goes to the point. X presses %s %.3f mm past the contact, with %.0f gf at most, and backs off. The phone "
             "stays clamped. Keep hands out of the machine.",
             q->mode == INSPECT_MODE_CLICK ? "at most" : "exactly", (double)q->stroke_mm, (double)q->limit_gf);
    hmi_confirm(title, t, "Test", false, test_go_cb, (void *)(intptr_t)p);
}

static void test_cb(lv_event_t *e)
{
    test_ask(((const chart_t *)lv_event_get_user_data(e))->point);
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
        hmi_confirm("Contact not changed", "Test this point again first.", "OK", false, NULL, NULL);
        return;
    }
    s_r.pt[p].pos[INSPECT_AX_IMPACT] = s_v.seq.res[p].contact_pos;
    inspect_machine_get(&s_mc);
    const char *why = inspect_recipe_check(&s_r, &s_mc, p, NULL);
    if (why) {
        hmi_confirm("Contact not changed", why, "OK", false, NULL, NULL);
    } else if (inspect_recipe_put(&s_r) != ESP_OK) {
        hmi_confirm("Contact not changed", "Not saved: the settings memory is full.", "OK", false, NULL, NULL);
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
    snprintf(title, sizeof(title), "Correct the contact of point %d?", p + 1);
    snprintf(t, sizeof(t),
             "The contact goes from %.3f to %.3f mm (%+.3f mm). The press depth stays %.3f mm. Test the point again "
             "afterwards.",
             upp > 0.0 ? s_r.pt[p].pos[INSPECT_AX_IMPACT] / upp : 0.0,
             upp > 0.0 ? r->contact_pos / upp : 0.0, (double)contact_now_mm(p, r), (double)s_r.pt[p].press.stroke_mm);
    hmi_confirm(title, t, "Correct", false, set_go_cb, (void *)(intptr_t)p);
}

static lv_obj_t *small_button(lv_obj_t *parent, const char *text, int32_t h, lv_event_cb_t cb, chart_t *c)
{
    lv_obj_t *b = hmi_control(parent, LV_SIZE_CONTENT, h);
    lv_obj_set_style_pad_hor(b, HMI_S(10), 0); /* the name of the point keeps its room */
    hmi_label(b, text, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, c);
    return b;
}

static lv_obj_t *corner_label(lv_obj_t *parent, int px, lv_align_t align)
{
    lv_obj_t *l = hmi_label(parent, "", px, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(l, align, 0, 0);
    return l;
}

/* The chart of a point in the details, growing to fill its card: the force from the start of the press, through End
 * to the end of the release (a hill), in the order it was measured; top-left the force range, along
 * the bottom the Impact position, mm from the contact (ticks_draw). A Click point gets a dot at A and B. */
static void chart_body(lv_obj_t *card, chart_t *c)
{
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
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
    lv_obj_set_style_line_width(c->chart, HMI_S(3), LV_PART_ITEMS);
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
        const int32_t d = HMI_S(11);
        c->mark[i] = hmi_box(area, -1, 0);
        lv_obj_set_size(c->mark[i], d, d);
        lv_obj_set_style_radius(c->mark[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(c->mark[i], LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(c->mark[i], lv_color_white(), 0);
        lv_obj_set_style_border_width(c->mark[i], HMI_S(2), 0);
        lv_obj_set_hidden(c->mark[i], true);
        c->mark_label[i] = hmi_label(area, "", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_hidden(c->mark_label[i], true);
    }
    c->ymax = corner_label(area, HMI_S(13), LV_ALIGN_TOP_LEFT);
    for (int i = 0; i < N_TICKS; i++) {
        c->tick[i] = hmi_label(area, "", HMI_S(13), HMI_REGULAR, HMI_TEXT_3);
        lv_obj_set_hidden(c->tick[i], true);
    }
    c->empty = hmi_label(area, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(c->empty, LV_ALIGN_CENTER, 0, -CHART_PAD_B / 2);
    c->point = -2; /* set on the first update */
}

/* START, STOP, ORG, Reset */
static lv_obj_t *filled_button(lv_obj_t *row, int32_t w, const char *text, hmi_icon_t icon, uint32_t bg, lv_event_cb_t cb,
                               lv_obj_t **icon_out, lv_obj_t **label_out)
{
    lv_obj_t *b = hmi_filled_button(row, BOTTOM_H, bg, HMI_S(8));
    lv_obj_set_width(b, w);
    lv_obj_set_style_pad_column(b, HMI_S(8), 0);
    lv_obj_t *i = hmi_icon(b, icon, HMI_S(18), HMI_WHITE);
    lv_obj_t *l = hmi_label(b, text, HMI_S(19), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    if (icon_out) {
        *icon_out = i;
    }
    if (label_out) {
        *label_out = l;
    }
    return b;
}

/* While a run is busy the recipe cannot be changed: shown so. */
static void busy_show(bool busy)
{
    if (s_m.busy_shown == (int8_t)busy) {
        return;
    }
    s_m.busy_shown = (int8_t)busy;
    lv_obj_set_style_text_color(s_m.recipe_label, HMI_C(busy ? HMI_TEXT_OFF : HMI_TEXT), 0);
    hmi_icon_set(s_m.recipe_icon, busy ? HMI_ICON_LOCK : HMI_ICON_CHEVRON_DOWN);
    hmi_icon_set_color(s_m.recipe_icon, busy ? HMI_TEXT_OFF : HMI_TEXT_2);
}

static lv_obj_t *msg_line(lv_obj_t *col, int px, hmi_weight_t weight)
{
    lv_obj_t *l = hmi_label(col, "", px, weight, HMI_TEXT);
    lv_obj_set_width(l, LV_PCT(100));
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(l, lv_font_get_line_height(hmi_font(px, weight)));
    return l;
}

static void build_bottom(lv_obj_t *row)
{
    /* from the right: the buttons stay where they are while the message is hidden (msg_update()) */
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_t *b = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_size(b, 0, LV_PCT(100));
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_style_radius(b, HMI_S(8), 0);
    lv_obj_set_style_border_width(b, HMI_S(1) + 1, 0);
    lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_hor(b, HMI_S(14), 0);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(b, msg_cb, LV_EVENT_CLICKED, NULL);
    s_m.msg_box = b;
    s_m.msg_icon = hmi_icon(b, HMI_ICON_CHECK, HMI_S(26), HMI_SUCCESS);
    lv_obj_t *col = hmi_box(b, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(col, 0);
    lv_obj_set_flex_grow(col, 1);
    s_m.msg_title = msg_line(col, HMI_S(16), HMI_SEMIBOLD);
    s_m.msg_text = msg_line(col, HMI_S(12), HMI_REGULAR);
    s_m.org_btn = filled_button(row, ACT_W, "ORG", HMI_ICON_HOME, HMI_ACCENT, org_cb, NULL, NULL);
    s_m.init_btn = filled_button(row, ACT_W, "INIT", HMI_ICON_SYNC, HMI_WHITE, init_cb, &s_m.init_icon, &s_m.init_label);
    s_m.reset_btn = filled_button(row, ACT_W, "RESET", HMI_ICON_RESET, HMI_WHITE, reset_cb, &s_m.reset_icon,
                                  &s_m.reset_label);
    s_m.start_btn = filled_button(row, RUN_W, "START", HMI_ICON_PLAY, RUN_PEACH, start_cb, &s_m.start_icon,
                                  &s_m.start_label);
    filled_button(row, RUN_W, "STOP", HMI_ICON_STOP, STOP_BLUE, stop_cb, NULL, NULL);
    s_m.busy_shown = -1;
}

static void act_look(lv_obj_t *btn, lv_obj_t *icon, lv_obj_t *label, bool on)
{
    lv_obj_set_style_bg_color(btn, HMI_C(on ? HMI_ACCENT : HMI_WHITE), 0);
    hmi_icon_set_color(icon, on ? HMI_WHITE : HMI_TEXT);
    lv_obj_set_style_text_color(label, HMI_C(on ? HMI_WHITE : HMI_TEXT), 0);
}

static void msg_update(void)
{
    static msg_t m; /* LVGL task only */
    message(&m);
    if (s_m.reset_at && (int32_t)(lv_tick_get() - s_m.reset_at) > RESET_SHOWN_MS) {
        s_m.reset_at = 0;
    }
    if (s_m.reset_at && m.act != ACT_RESET && !s_v.emergency && !s_v.seq.busy) { /* it worked: say so for a moment */
        m.kind = BAR_SUCCESS;
        m.icon = HMI_ICON_CHECK;
        snprintf(m.title, sizeof(m.title), "RESET");
        snprintf(m.text, sizeof(m.text), "No error left");
    }
    /* Not while an AUTO cycle runs (user, 2026-12-29: less on the screen): the tile at the top counts the points and
     * the phone picture shows the one being pressed. An error or the emergency stop ends the cycle and brings it back. */
    const inspect_status_t *st = &s_v.seq;
    hmi_show(s_m.msg_box, !(st->busy && st->run == INSPECT_RUN_CYCLE && !st->test && st->state != INSPECT_ST_ERROR &&
                            !s_v.emergency));
    if (s_m.msg_drawn && memcmp(&m, &s_m.msg, sizeof(m)) == 0) {
        return;
    }
    s_m.msg = m;
    s_m.msg_drawn = true;
    const uint32_t c = s_bar_look[m.kind].text;
    lv_obj_set_style_bg_color(s_m.msg_box, HMI_C(s_bar_look[m.kind].bg), 0);
    lv_obj_set_style_border_color(s_m.msg_box, HMI_C(c), 0);
    hmi_icon_set(s_m.msg_icon, (hmi_icon_t)m.icon);
    hmi_icon_set_color(s_m.msg_icon, c);
    hmi_set_text(s_m.msg_title, m.title);
    lv_obj_set_style_text_color(s_m.msg_title, HMI_C(c), 0);
    hmi_set_text(s_m.msg_text, m.text);
    lv_obj_set_clickable(s_m.msg_box, m.act == ACT_CLOCK);
    hmi_show(s_m.org_btn, m.act == ACT_HOME); /* in the place of INIT */
    hmi_show(s_m.init_btn, m.act != ACT_HOME);
    /* RESET and INIT are white, and blue while they are what helps */
    act_look(s_m.reset_btn, s_m.reset_icon, s_m.reset_label, m.act == ACT_RESET);
    act_look(s_m.init_btn, s_m.init_icon, s_m.init_label, m.act == ACT_INIT);
    /* START grey while it could not start; a tap still says why */
    lv_obj_set_style_bg_color(s_m.start_btn, HMI_C(m.ready ? RUN_PEACH : HMI_SUBTLE), 0);
    lv_obj_set_style_border_opa(s_m.start_btn, m.ready ? LV_OPA_20 : LV_OPA_10, 0);
    hmi_elevation(s_m.start_btn, m.ready ? LV_OPA_40 : 0);
    hmi_icon_set_color(s_m.start_icon, m.ready ? RUN_INK : HMI_TEXT_OFF);
    lv_obj_set_style_text_color(s_m.start_label, HMI_C(m.ready ? RUN_INK : HMI_TEXT_OFF), 0);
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

/* A box x, y, w, h in the chart area falls on the force range, top left */
static bool corner_hit(chart_t *c, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_update_layout(c->ymax);
    const int32_t lx = lv_obj_get_x(c->ymax), ly = lv_obj_get_y(c->ymax);
    return x < lx + lv_obj_get_width(c->ymax) && lx < x + w && y < ly + lv_obj_get_height(c->ymax) && ly < y + h;
}

/* Click (user, 2026-12-08): a dot at A, the top of the click, and at B, its bottom, with the force;
 * green for OK, red for NG, grey before the result. Without a click only the top is shown. */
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
            snprintf(t, sizeof(t), "Peak %.1f gf", (double)gf);
        } else {
            snprintf(t, sizeof(t), "%c %.1f gf", i ? 'B' : 'A', (double)gf);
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
            /* the force range is there: beside the dot, right then left, else on the other side of it */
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
    /* about one label per 70 px of the way in */
    const float in_px = deep >= 0 && in0 >= 0 ? (float)(deep - in0) * px_per_j : 0.0f;
    const float slots = fmaxf(in_px / 70.0f, 2.0f);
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
    hmi_set_text(c->empty, any ? "" : pressing ? "Pressing" : "Not measured");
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

/* ---- The chart of a key: its three points over one another ---- */

/* The point the details open with: the one being measured, else the first NG, else the first */
static void key_cb(lv_event_t *e)
{
    const int key = (int)(intptr_t)lv_event_get_user_data(e);
    int pick = -1;
    for (int p = 0; p < KEY_PTS; p++) {
        const int i = key * KEY_PTS + p;
        const hmi_pt_t s = pt_state(i);
        if (s == HMI_PT_NOW) {
            pick = i;
            break;
        }
        pick = pick < 0 && (s == HMI_PT_NG || s == HMI_PT_FAILED) ? i : pick;
    }
    details_open(pick >= 0 ? pick : key * KEY_PTS);
}

static void build_key(lv_obj_t *row, int key)
{
    keycard_t *c = &s_m.key[key];
    c->card = hmi_card(row, HMI_S(8), HMI_S(7), HMI_S(3));
    lv_obj_set_size(c->card, 0, LV_PCT(100));
    lv_obj_set_flex_grow(c->card, 1);
    lv_obj_set_clickable(c->card, true);
    lv_obj_add_event_cb(c->card, key_cb, LV_EVENT_CLICKED, (void *)(intptr_t)key);
    c->look = -1;

    lv_obj_t *t = hmi_box(c->card, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(t, inspect_key_name(key), HMI_S(13), HMI_SEMIBOLD, HMI_TEXT);
    c->state = hmi_label(t, "", HMI_S(12), HMI_SEMIBOLD, HMI_TEXT_2);

    lv_obj_t *area = hmi_box(c->card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    c->band = hmi_box(area, -1, 0); /* first: behind the grid and the curves */
    lv_obj_set_style_bg_color(c->band, HMI_C(HMI_SUCCESS_BG), 0);
    lv_obj_set_style_bg_opa(c->band, LV_OPA_COVER, 0);
    lv_obj_set_hidden(c->band, true);
    for (int g = 0; g < KEY_GRID; g++) {
        c->grid[g] = hmi_box(area, -1, 0);
        lv_obj_set_style_bg_opa(c->grid[g], LV_OPA_COVER, 0);
        c->grid_no[g] = hmi_label(area, "", SMALL_PX, HMI_REGULAR, HMI_TEXT_3);
        lv_obj_set_width(c->grid_no[g], KEY_AXIS_W - HMI_S(4));
        lv_obj_set_style_text_align(c->grid_no[g], LV_TEXT_ALIGN_RIGHT, 0);
    }
    c->chart = lv_chart_create(area);
    lv_obj_update_layout(c->card);
    lv_obj_set_style_pad_all(c->chart, 0, 0);
    lv_obj_set_style_radius(c->chart, 0, 0);
    lv_obj_set_style_bg_opa(c->chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(c->chart, 0, 0);
    lv_obj_set_style_line_width(c->chart, HMI_S(1) + 1, LV_PART_ITEMS);
    lv_obj_set_style_line_rounded(c->chart, true, LV_PART_ITEMS);
    lv_obj_set_style_width(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(c->chart, 0, LV_PART_INDICATOR);
    lv_obj_set_clickable(c->chart, false);
    lv_chart_set_type(c->chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(c->chart, KEY_BINS);
    lv_chart_set_div_line_count(c->chart, 0, 0); /* key_draw() draws them at round forces */
    for (int p = 0; p < KEY_PTS; p++) {
        c->line[p] = lv_chart_add_series(c->chart, HMI_C(s_line_color[p]), LV_CHART_AXIS_PRIMARY_Y);
        lv_chart_set_all_values(c->chart, c->line[p], LV_CHART_POINT_NONE);
        c->shown[p] = -1;
    }
    c->band_label = hmi_label(area, "", SMALL_PX, HMI_SEMIBOLD, HMI_SUCCESS); /* the range the band stands for */
    c->empty = hmi_label(area, "", HMI_S(12), HMI_REGULAR, HMI_TEXT_3);
    lv_obj_align(c->empty, LV_ALIGN_BOTTOM_MID, KEY_AXIS_W / 2, -HMI_S(20)); /* under the band */

    lv_obj_t *leg = hmi_box(c->card, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_width(leg, LV_PCT(100));
    for (int p = 0; p < KEY_PTS; p++) {
        lv_obj_t *col = hmi_box(leg, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(col, 0);
        lv_obj_set_flex_grow(col, 1);
        lv_obj_set_flex_align(col, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *r = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(3));
        lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        c->swatch[p] = hmi_box(r, -1, 0);
        lv_obj_set_size(c->swatch[p], HMI_S(8), HMI_S(2)); /* "10: OK" three times beside the menu */
        lv_obj_set_style_bg_opa(c->swatch[p], LV_OPA_COVER, 0);
        c->res[p] = hmi_label(r, "", HMI_S(11), HMI_SEMIBOLD, HMI_TEXT_3);
        c->val[p] = hmi_label(col, "", SMALL_PX, HMI_REGULAR, HMI_TEXT_2);
    }
}

/* A force of a curve `f` bins from its start: between two samples a straight line, at a gap the nearest one */
static float at_bin(const float *m, float f)
{
    if (!(f >= 0.0f) || f > (float)(INSPECT_CURVE_BINS - 1)) {
        return NAN;
    }
    const int b = (int)f;
    const float a = m[b], e = b + 1 < INSPECT_CURVE_BINS ? m[b + 1] : NAN, k = f - (float)b;
    return !isnan(a) && !isnan(e) ? a + (e - a) * k : k < 0.5f ? a : e;
}

/* The curves of a key. Each starts VIEW_PAD_MS before its contact (view_of), so the three contacts lie over
 * one another; the axis is as long as the longest press. A press that touched nothing is drawn from its
 * start. All of a key's points press at the same speed, so the way in compares place by place too. */
static void key_draw(keycard_t *c, int key)
{
    float start[KEY_PTS], bin[KEY_PTS] = {0}, span = 0.0f, span_any = 0.0f, top = 0.0f;
    for (int p = 0; p < KEY_PTS; p++) {
        const int i = key * KEY_PTS + p;
        view_t v;
        if (i >= s_r.n_points || !inspect_curve(i, &s_curve) || !view_of(&s_r.pt[i].press, &v)) {
            continue;
        }
        bin[p] = s_curve.bin_ms;
        start[p] = v.first < 0 ? 0.0f : v.zero - VIEW_PAD_MS;
        span_any = fmaxf(span_any, v.to - start[p]);
        span = v.first < 0 ? span : fmaxf(span, v.to - start[p]);
        const int last = (int)ceilf(v.to / bin[p]); /* the rest of the way back holds no force */
        for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
            const float y = !isnan(s_curve.press[b]) ? s_curve.press[b] : s_curve.release[b];
            s_merged[p][b] = b <= last ? y : NAN;
            top = b <= last && !isnan(y) ? fmaxf(top, y) : top;
        }
    }
    span = span > 0.0f ? span : span_any;

    /* The Max Force range of the key: of its first point, the template gives all three the same */
    const inspect_press_t *q = key * KEY_PTS < s_r.n_points ? &s_r.pt[key * KEY_PTS].press : NULL;
    const bool band = q && q->mode == INSPECT_MODE_CLICK && q->force_max_gf > 0.0f;
    top = band ? fmaxf(top, q->force_max_gf) : top;
    /* in steps of 50 gf: with these keys all four charts have the same scale, 450 gf, and are filled by it */
    const float ymax = fmaxf(ceilf(top * 1.08f / 50.0f), 1.0f) * 50.0f;
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, (int32_t)lroundf(-ymax * 0.5f),
                            (int32_t)lroundf(ymax * 10.0f)); /* gf x 10, a little room under 0 for the noise */
    char t[32];
    static EXT_RAM_BSS_ATTR int32_t ys[KEY_BINS];
    for (int p = 0; p < KEY_PTS; p++) {
        for (int j = 0; j < KEY_BINS; j++) {
            const float y = bin[p] > 0.0f && span > 0.0f
                                ? at_bin(s_merged[p], (start[p] + span * (float)j / (KEY_BINS - 1)) / bin[p])
                                : NAN;
            ys[j] = isnan(y) ? LV_CHART_POINT_NONE : (int32_t)lroundf(y * 10.0f);
        }
        lv_chart_set_series_values(c->chart, c->line[p], ys, KEY_BINS);
    }
    lv_obj_t *area = lv_obj_get_parent(c->chart);
    lv_obj_update_layout(area);
    lv_obj_set_pos(c->chart, KEY_AXIS_W, KEY_PAD_T); /* the menu open or not: the width changes */
    lv_obj_set_size(c->chart, lv_obj_get_width(area) - KEY_AXIS_W - KEY_PAD_R, lv_obj_get_height(area) - KEY_PAD_T - KEY_PAD_B);
    lv_obj_update_layout(c->chart);
    const plot_t pl = {lv_obj_get_width(c->chart), lv_obj_get_height(c->chart), 0.0f, 1.0f, ymax};
    static const float steps[] = {50.0f, 100.0f, 200.0f, 250.0f, 500.0f, 1000.0f, 2000.0f};
    int si = 0;
    while (si + 1 < (int)(sizeof(steps) / sizeof(steps[0])) && ymax / steps[si] > 4.0f /* three to five numbers */) {
        si++;
    }
    for (int g = 0; g < KEY_GRID; g++) {
        const float gf = steps[si] * (float)g;
        const bool on = gf <= ymax;
        lv_obj_set_hidden(c->grid[g], !on);
        lv_obj_set_hidden(c->grid_no[g], !on);
        if (on) {
            const int32_t y = KEY_PAD_T + plot_y(&pl, gf);
            lv_obj_set_pos(c->grid[g], KEY_AXIS_W, y);
            lv_obj_set_size(c->grid[g], pl.w, 1);
            lv_obj_set_style_bg_color(c->grid[g], HMI_C(g ? HMI_SUBTLE : HMI_STROKE_CTRL), 0);
            snprintf(t, sizeof(t), "%.0f", (double)gf);
            hmi_set_text(c->grid_no[g], t);
            lv_obj_set_pos(c->grid_no[g], 0, y - lv_font_get_line_height(hmi_font(SMALL_PX, HMI_REGULAR)) / 2);
        }
    }
    lv_obj_set_hidden(c->band, !band);
    if (band) {
        const int32_t y0 = plot_y(&pl, q->force_max_gf), y1 = plot_y(&pl, q->force_min_gf);
        lv_obj_set_pos(c->band, KEY_AXIS_W, KEY_PAD_T + y0);
        lv_obj_set_size(c->band, pl.w, y1 - y0 > 1 ? y1 - y0 : 2);
        snprintf(t, sizeof(t), "%.0f\xE2\x80\x93%.0f gf", (double)q->force_min_gf, (double)q->force_max_gf);
        hmi_set_text(c->band_label, t);
        lv_obj_set_pos(c->band_label, KEY_AXIS_W + HMI_S(4), KEY_PAD_T + (y0 + y1 - SMALL_PX * 4 / 3) / 2); /* left: no curve is there yet */
    }
    lv_obj_set_hidden(c->band_label, !band);
    hmi_set_text(c->empty, span > 0.0f ? "" : "Not measured");
}

/* Max Force (A) without decimals; with one when it is out of the range only by less than that: 299.6 is NG
 * and must not read 300 */
static void a_text(char *t, size_t n, const inspect_press_t *q, const inspect_result_t *r)
{
    const float a = r->click_a_gf, whole = roundf(a);
    const bool hidden = (q->force_min_gf > 0.0f && a < q->force_min_gf && whole >= q->force_min_gf) ||
                        (q->force_max_gf > 0.0f && a > q->force_max_gf && whole <= q->force_max_gf);
    snprintf(t, n, hidden ? "%.1f" : "%.0f", (double)a);
}

/* Under a line: Max Force and Click Rate, or what went wrong; `narrow` without "gf", which the scale has too */
static void key_value(char *t, size_t n, const inspect_press_t *q, const inspect_result_t *r, hmi_pt_t s, bool narrow)
{
    if (s != HMI_PT_OK && s != HMI_PT_NG && s != HMI_PT_MEASURED) {
        t[0] = '\0';
    } else if (r->no_contact) {
        snprintf(t, n, "No contact");
    } else if (r->limit_hit) { /* the press stopped at the limit force, or the key was hit before it */
        snprintf(t, n, narrow ? "Over %.0f" : "Over %.0f gf", (double)r->peak_gf);
    } else if (r->mode == INSPECT_MODE_CLICK && r->click) {
        char a[16];
        a_text(a, sizeof(a), q, r);
        const bool over = r->click_pct >= q->click_min_pct && !inspect_press_rate_ok(q, r->click_pct);
        snprintf(t, n, narrow ? "%s \xC2\xB7 %.0f%%" : "%s gf  %.0f %%", a, /* 34.6 % is NG and must not read 35 % */
                 (double)(r->click_pct < q->click_min_pct ? floorf(r->click_pct)
                          : over                          ? ceilf(r->click_pct)
                                                          : roundf(r->click_pct)));
    } else if (r->mode == INSPECT_MODE_CLICK) {
        snprintf(t, n, "No click");
    } else {
        snprintf(t, n, "%.0f gf", (double)r->peak_gf);
    }
}

static void key_update(int key)
{
    keycard_t *c = &s_m.key[key];
    bool redraw = false;
    int now = -1, n_ng = 0, n_ok = 0, n_on = 0, n_done = 0;
    char ng[24] = "", t[48];
    size_t used = 0;
    const bool narrow = lv_obj_get_width(c->card) < HMI_S(200); /* the menu is open: shorter texts */
    for (int p = 0; p < KEY_PTS; p++) {
        const int i = key * KEY_PTS + p;
        const hmi_pt_t s = pt_state(i);
        now = s == HMI_PT_NOW ? i : now;
        n_on += s != HMI_PT_OFF;
        n_ok += s == HMI_PT_OK;
        n_done += s == HMI_PT_OK || s == HMI_PT_MEASURED;
        if (s == HMI_PT_NG || s == HMI_PT_FAILED) {
            used += (size_t)snprintf(ng + used, sizeof(ng) - used, "%s%d", n_ng ? ", " : "", i + 1);
            n_ng++;
        }
        /* a curve changes while its point is pressed and when a run clears it */
        if (inspect_curve(i, &s_curve) && s_curve.seq != c->seq[p]) {
            c->seq[p] = s_curve.seq;
            redraw = true;
        }
        if (c->shown[p] != (int8_t)s) {
            c->shown[p] = (int8_t)s;
            const uint32_t line = s == HMI_PT_NG ? HMI_CRITICAL : s_line_color[p];
            lv_chart_set_series_color(c->chart, c->line[p], HMI_C(line));
            lv_obj_set_style_bg_color(c->swatch[p], HMI_C(s == HMI_PT_OFF ? HMI_STROKE : line), 0);
            snprintf(t, sizeof(t), "%d: %s", i + 1, pt_text(s));
            hmi_set_text(c->res[p], t);
            lv_obj_set_style_text_color(c->res[p], HMI_C(pt_color(s)), 0);
            redraw = true;
        }
        if (s == HMI_PT_OFF) {
            t[0] = '\0';
        } else {
            key_value(t, sizeof(t), &s_r.pt[i].press, &s_v.seq.res[i], s, narrow);
        }
        hmi_set_text(c->val[p], t);
        lv_obj_set_style_text_color(c->val[p], HMI_C(s == HMI_PT_NG ? HMI_CRITICAL : HMI_TEXT_2), 0);
    }
    if (key * KEY_PTS < s_r.n_points) { /* the range was changed in Teaching, or another recipe picked */
        const inspect_press_t *q = &s_r.pt[key * KEY_PTS].press;
        redraw = redraw || q->force_min_gf != c->fmin || q->force_max_gf != c->fmax;
        c->fmin = q->force_min_gf;
        c->fmax = q->force_max_gf;
    }
    if (redraw) {
        key_draw(c, key);
    }

    uint32_t color = HMI_TEXT_3;
    if (now >= 0) {
        snprintf(t, sizeof(t), narrow ? "Test point %d" : "Measuring point %d", now + 1);
        color = HMI_ACCENT;
    } else if (n_ng) {
        snprintf(t, sizeof(t), narrow || n_ng > 2 ? "NG (%s)" : "NG (Point %s)", ng);
        color = HMI_CRITICAL;
    } else if (n_on && n_done == n_on) {
        snprintf(t, sizeof(t), n_ok ? "OK" : "Done");
        color = n_ok ? HMI_SUCCESS : HMI_TEXT_2;
    } else {
        snprintf(t, sizeof(t), NONE);
    }
    hmi_set_text(c->state, t);
    lv_obj_set_style_text_color(c->state, HMI_C(color), 0);
    const int look = now >= 0 ? 1 : n_ng ? 2 : 0;
    if (look != c->look) {
        c->look = (int8_t)look;
        lv_obj_set_style_border_color(c->card, HMI_C(look == 1 ? HMI_ACCENT : look == 2 ? HMI_CRITICAL : HMI_STROKE), 0);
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
    hmi_point_title(point, t, sizeof(t));
    hmi_set_text(c->name, t);
    const inspect_press_t *q = &s_r.pt[point].press;
    const inspect_result_t *r = &st->res[point];
    const bool cur = st->busy && st->point == point;
    lv_obj_set_style_opa(c->tag, cur && (lv_tick_get() / HMI_BLINK_MS) % 2 ? LV_OPA_20 : LV_OPA_COVER, 0);
    if (cur) {
        hmi_tag_set(c->tag, "Measuring", HMI_ACCENT, HMI_WHITE);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_NG) {
        hmi_tag_set(c->tag, "NG", HMI_CRITICAL, HMI_WHITE);
    } else if (r->status == INSPECT_RES_DONE && r->verdict == INSPECT_V_MEASURED) {
        hmi_tag_set(c->tag, "Measured", HMI_SUBTLE, HMI_TEXT); /* Linear: the customer judges */
    } else if (r->status == INSPECT_RES_DONE) {
        hmi_tag_set(c->tag, "OK", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (r->status == INSPECT_RES_FAILED) {
        hmi_tag_set(c->tag, "Error", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else {
        hmi_tag_set(c->tag, NONE, HMI_SUBTLE, HMI_TEXT_2);
    }
    const bool set = can_set_start(point); /* after a Test: Set Start with the shift */
    hmi_show(c->set_btn, set);
    if (set) {
        snprintf(t, sizeof(t), "Correct contact %+.3f mm", (double)contact_now_mm(point, r));
        hmi_set_text(c->set_label, t);
    }

    if (inspect_curve(point, &s_curve) && (c->seq == 0 || s_curve.seq != c->seq || r->verdict != c->verdict)) {
        c->seq = s_curve.seq;
        c->verdict = r->verdict;
        chart_draw(c, q, r);
    }
}

/* ---- Details of one point ---- */

static void details_close(void)
{
    if (s_dt.poll) {
        lv_timer_delete(s_dt.poll);
    }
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
    char v[24], u[48], t[160];
    const bool touched = judged && !r->no_contact;
    size_t n;
    if (q->mode == INSPECT_MODE_CLICK) {
        const bool ck = touched && r->click;
        const bool top = touched && !isnan(r->click_a_gf);
        /* Max A against the point's range (Volume, Power / Function key), when it has one (user, 2026-12-13) */
        const bool rng = q->force_min_gf > 0.0f || q->force_max_gf > 0.0f;
        const bool a_ok = !(q->force_min_gf > 0.0f && !(r->click_a_gf >= q->force_min_gf)) &&
                          !(q->force_max_gf > 0.0f && !(r->click_a_gf <= q->force_max_gf));
        a_text(v, sizeof(v), q, r);
        if (rng) {
            snprintf(u, sizeof(u), "OK %.0f-%.0f gf", (double)q->force_min_gf, (double)q->force_max_gf);
        } else {
            snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_a_mm);
        }
        const bool a_judged = ck && rng;
        details_cell(0, ck || !top ? "Max Force (A)" : "Peak (no click)", top ? v : NONE, top || rng ? u : "gf",
                     a_judged ? (a_ok ? HMI_SUCCESS : HMI_CRITICAL) : top ? HMI_TEXT : HMI_TEXT_2,
                     a_judged ? (a_ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG) : HMI_BG);
        gf_text(v, sizeof(v), r->click_b_gf);
        snprintf(u, sizeof(u), "gf at %+.3f mm", (double)r->click_b_mm);
        details_cell(1, "Min Force (B)", ck ? v : NONE, ck ? u : touched ? "No click" : "gf", ck ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%.1f %%", (double)r->click_pct);
        inspect_press_rate_text(q, u, sizeof(u));
        const bool rate_ok = ck && inspect_press_rate_ok(q, r->click_pct);
        details_cell(2, "Click Rate", ck ? v : NONE, u, !judged ? HMI_TEXT_2 : rate_ok ? HMI_SUCCESS : HMI_CRITICAL,
                     !judged ? HMI_BG : rate_ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG);
        n = (size_t)snprintf(t, sizeof(t), "Click: at most %.3f mm past the contact, then back fast",
                             (double)q->stroke_mm);
    } else {
        gf_text(v, sizeof(v), r->peak_gf);
        details_cell(0, "Max Force", touched ? v : NONE, "gf", touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%.3f", (double)r->travel_mm);
        snprintf(u, sizeof(u), "mm past the contact (%.3f)", (double)q->stroke_mm);
        details_cell(1, "Travel", touched ? v : NONE, u, touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        snprintf(v, sizeof(v), "%+.3f", (double)contact_now_mm(p, r));
        details_cell(2, "Contact", touched ? v : NONE, "mm from the taught point", touched ? HMI_TEXT : HMI_TEXT_2, HMI_BG);
        n = (size_t)snprintf(t, sizeof(t), "Linear: in and back at the measuring speed, judged by the customer");
    }
    if (judged && r->no_contact && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " · No contact");
    } else if (judged && r->limit_hit && r->presses == 0 && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " \xC2\xB7 Key hit %.2f mm before the taught point, not pressed", -(double)r->limit_mm);
    } else if (judged && r->limit_hit && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " · Force limit at %+.3f mm", (double)r->limit_mm);
    } else if (q->mode == INSPECT_MODE_CLICK && touched && n < sizeof(t)) {
        snprintf(t + n, sizeof(t) - n, " · Contact off by %+.3f mm", (double)contact_now_mm(p, r));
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

/* Another point of the same key */
static void details_tab_cb(int index, void *user)
{
    (void)user;
    const int p = s_dt.point / KEY_PTS * KEY_PTS + index;
    if (p < s_r.n_points) {
        s_dt.point = p;
        details_update();
    }
}

static void details_open(int point)
{
    if (s_dt.ov || point < 0 || point >= s_r.n_points) {
        return;
    }
    memset(&s_dt, 0, sizeof(s_dt));
    s_dt.point = point;
    s_dt.ch.point = -1;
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
    /* The three points of the key: a tap shows another */
    const int first = point / KEY_PTS * KEY_PTS;
    char tab[KEY_PTS][16];
    const char *tabs[KEY_PTS];
    for (int p = 0; p < KEY_PTS; p++) {
        snprintf(tab[p], sizeof(tab[p]), "Point %d", first + p + 1);
        tabs[p] = tab[p];
    }
    lv_obj_t *box = hmi_box(t, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(box, HMI_S(270));
    s_dt.tabs = hmi_segmented(box, tabs, KEY_PTS, 0, HMI_HDR_BTN_H - HMI_S(6), point - first, details_tab_cb, NULL);
    c->name = hmi_label(t, "", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(c->name, 0);
    lv_obj_set_flex_grow(c->name, 1);
    lv_label_set_long_mode(c->name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(c->name, lv_font_get_line_height(hmi_font(HMI_FS_VALUE, HMI_SEMIBOLD)));
    c->tag = hmi_badge(t);

    chart_body(top, c);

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

    c->set_btn = small_button(row, "Correct contact", HMI_BTN_H, set_cb, c);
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

/* ---- Details opened from the Teaching page ---- */

static void details_poll_cb(lv_timer_t *t)
{
    (void)t;
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    inspect_machine_get(&s_mc);
    details_update();
}

void hmi_point_details(int point, bool test)
{
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    inspect_machine_get(&s_mc);
    details_open(point);
    if (s_dt.ov && s_m.poll == NULL && s_dt.poll == NULL) {
        s_dt.poll = lv_timer_create(details_poll_cb, POLL_MS, NULL);
    }
    if (test) {
        test_ask(point);
    }
}

void hmi_point_details_close(void)
{
    details_close();
}

/* ---- State ---- */

static void bar_look(bar_kind_t k)
{
    if (s_m.bar_shown == (int8_t)k) {
        return;
    }
    s_m.bar_shown = (int8_t)k;
    lv_obj_set_style_bg_color(s_m.bar, HMI_C(s_bar_look[k].bg), 0);
    lv_obj_set_style_border_color(s_m.bar, HMI_C(s_bar_look[k].stroke), 0);
}

/* The run bar along the bottom of the verdict (user, 2026-12-14: 0 to 100 % from Start to the end).
 * A cycle over all points: the time it runs against the tact time of the last one, at most 99 % until it
 * ends. With none yet (the first cycle since start-up), or a Test: by the points, each filling its share
 * as its time goes, against the average of the points done (5 s for the first). Homing: back and forth.
 * At the end it stands full for RUN_BAR_HOLD_MS; it goes at once if the run stopped short. */
static int run_progress(const inspect_status_t *st, int cur, int n_on)
{
    if (st->run == INSPECT_RUN_CYCLE && !st->test && s_tact_last) {
        const uint32_t v = (uint32_t)((uint64_t)st->run_ms * 100 / s_tact_last);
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
        if (st->done && st->run != INSPECT_RUN_HOME && st->run != INSPECT_RUN_INIT) {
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
    inspect_machine_get(&s_mc);
    const inspect_status_t *st = &s_v.seq;
    char t[64];
    snprintf(t, sizeof(t), "Model: %s", s_r.name);
    hmi_set_text(s_m.recipe_label, t);
    busy_show(st->busy);
    msg_update();

    const bool ng = verdict_is(INSPECT_V_NG), ok = verdict_is(INSPECT_V_OK);

    /* Enabled points in recipe order; the one being worked on */
    int n_on = 0, cur = -1;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i == st->point) {
            cur = n_on;
        }
        n_on += s_r.pt[i].enabled;
    }

    /* The verdict: OK or NG large; while a cycle runs the point it is at, "5/12" (user, 2026-12-27: the
     * points counted from 1 to 12) and the bar along the bottom; else a dash */
    const bool at = st->busy && st->point >= 0;
    bar_look(ok ? BAR_SUCCESS : ng ? BAR_CRITICAL : BAR_NEUTRAL);
    if (at) {
        snprintf(t, sizeof(t), "%d/%u", st->point + 1, s_r.n_points);
    } else {
        snprintf(t, sizeof(t), "%s", ok ? "OK" : ng ? "NG" : NONE);
    }
    hmi_set_text(s_m.big, t);
    lv_obj_set_style_text_color(s_m.big, HMI_C(ok ? HMI_SUCCESS : ng ? HMI_CRITICAL : at ? HMI_ACCENT : HMI_RING), 0);
    run_bar_update(st, cur, n_on);

    phone_update();
    for (int k = 0; k < N_KEYS; k++) {
        key_update(k);
    }
    table_update();

    /* Total, OK and NG: phones, not points; the share of the total beside OK and NG */
    result_status(&s_res);
    const unsigned long total = (unsigned long)(s_res.ok + s_res.ng);
    snprintf(t, sizeof(t), "%lu", total);
    hmi_set_text(s_m.total_value, t);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ok);
    hmi_set_text(s_m.ok_value, t);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_res.ng);
    hmi_set_text(s_m.ng_value, t);
    if (total) {
        snprintf(t, sizeof(t), "(%.1f%%)", 100.0 * s_res.ok / (double)total);
        hmi_set_text(s_m.ok_share, t);
        snprintf(t, sizeof(t), "(%.1f%%)", 100.0 * s_res.ng / (double)total);
        hmi_set_text(s_m.ng_share, t);
    } else {
        hmi_set_text(s_m.ok_share, "");
        hmi_set_text(s_m.ng_share, "");
    }

    /* Tact time: counting while a cycle runs, then the last cycle */
    tact_follow();
    const bool cycling = st->busy && st->run == INSPECT_RUN_CYCLE && !st->test;
    if (cycling) {
        snprintf(t, sizeof(t), "%.1f", st->run_ms / 1000.0);
    } else if (s_tact_last) {
        snprintf(t, sizeof(t), "%.1f", s_tact_last / 1000.0);
    } else {
        snprintf(t, sizeof(t), NONE);
    }
    hmi_set_text(s_m.tact_value, t);
    lv_obj_set_style_text_color(s_m.tact_value, HMI_C(cycling ? HMI_ACCENT : HMI_TEXT), 0);

    if (s_dt.ov) {
        details_update();
    }

    loadcell_status_t lc;
    loadcell_status(&lc);
    if (s_v.force_ok) {
        snprintf(t, sizeof(t), fabsf(s_v.force_gf) < 999.95f ? "%.1f" : "%.0f", (double)s_v.force_gf); /* fits the tile */
        hmi_set_text(s_m.force_value, t);
        hmi_set_text(s_m.force_name, lc.taring ? "Zeroing" : "Force");
        lv_obj_set_style_text_color(s_m.force_name, HMI_C(HMI_WHITE), 0);
    } else {
        hmi_set_text(s_m.force_value, NONE);
        hmi_set_text(s_m.force_name, !lc.found        ? "No ADS1220"
                                     : !lc.running    ? "No samples"
                                     : lc.saturated   ? "No signal"
                                     : !lc.calibrated ? "Not calibrated"
                                                      : "No reading");
        lv_obj_set_style_text_color(s_m.force_name, HMI_C(BAND_CAUTION), 0);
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
    build_state(top);
    lv_obj_t *f = frame(top, LIVE_W);
    s_m.force_name = tile(f, 1, "Force", "gf", HMI_TEXT, &s_m.force_value, NULL);
    tile(f, 1, "Tact time", "s", HMI_TEXT, &s_m.tact_value, NULL);
    f = frame(top, 0);
    tile(f, 3, "Total", NULL, HMI_TEXT, &s_m.total_value, NULL);
    tile(f, 4, "OK", NULL, HMI_SUCCESS, &s_m.ok_value, &s_m.ok_share);
    tile(f, 4, "NG", NULL, HMI_CRITICAL, &s_m.ng_value, &s_m.ng_share);
    counts_reset_button(f);

    lv_obj_t *mid = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(mid, LV_PCT(100));
    lv_obj_set_flex_grow(mid, 1);
    lv_obj_t *bottom = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_size(bottom, LV_PCT(100), BOTTOM_H);
    build_bottom(bottom);

    build_phone(mid); /* after the bottom row: it needs its height */
    lv_obj_t *keys = hmi_box(mid, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(keys, 0, LV_PCT(100));
    lv_obj_set_flex_grow(keys, 1);
    for (int k = 0; k < N_KEYS; k += 2) {
        lv_obj_t *r = hmi_box(keys, LV_FLEX_FLOW_ROW, HMI_GAP);
        lv_obj_set_width(r, LV_PCT(100));
        lv_obj_set_flex_grow(r, 1);
        for (int i = k; i < k + 2 && i < N_KEYS; i++) {
            build_key(r, i);
        }
    }
    build_table(mid);

    update();
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
    /* Above CONFIG_HMI_TASK_PRIORITY: a lock lent it a waiter's priority (see inspect.c lock_create) */
}
