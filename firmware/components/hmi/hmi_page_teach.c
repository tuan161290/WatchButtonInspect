/*
 * Teaching for the watch button machine: the measuring points of the active recipe
 * (components/inspect, inspect_recipe.h). Replaces the per-axis-group teach points of the
 * EthercatHMI Teaching view.
 *
 * v3 (user, 2026-12-08: the Windows 11 look): the dialogs as ContentDialogs; the table of the selected
 * point has a Difference column (now minus taught, a tick once the axis stands on it). 18 px text and
 * 54 px buttons since the first trial on the machine. Teaching on its own (user, 2026-12-08): the jog
 * row starts with a Step button (step and speed, shared with the Manual page), and the live force
 * stands right of the press distance, green from the point's Contact force on.
 * 4" layout (user, 2026-11-26). Header: recipe and point count, Add (at
 * the current axis positions, after the selected point). Left: Ready, then the points in measuring
 * order (number, name, in the cycle or not). Right: the selected point's X, A, Impact Start and Impact
 * End (Start + press distance) next to the current positions; Teach (asks Start or End), Go to (Impact
 * to Ready, then X and A) and To Start (also Impact, to the standby just before Start), and step-jog
 * buttons for X, A and Impact. Press opens the press
 * settings, Limits the force range of each zone (a position on the way in or back, inspect_recipe.h);
 * Edit holds rename, in the cycle, order and delete.
 *
 * Teaching a point (user, 2026-11-26): Start = X, A and Impact with the probe just touching the
 * button. How far the cycle presses from there is a setting in mm (Press, 2026-12-04); teaching End
 * sets that distance from where Impact stands (X and A must still stand on the point).
 *
 * Ready (user, 2026-12-05): one taught position of X, A and Impact where the watch goes in and out
 * and A may turn. The machine setup keeps it as the Impact safe position and the X/A load position:
 * homing ends there, every change of point starts with Impact back at its Impact value (only then
 * X and A move), and a cycle ends with all three there. It belongs to the machine, not to a recipe.
 * Its view shows X, A and Impact, Teach (asks first), Go to, and which way of Impact presses (I+ or
 * I-); a point whose Start is not in front of Ready is named in red.
 *
 * Speed (user, 2026-12-07): with Ready selected, Speed sets how fast X, A and Impact move between the
 * points, in % of each axis' Max speed (machine setup rapid_pct, until then console only). The press
 * keeps each point's Press speed and the ramps stay those of Settings > Servo, so the measurement
 * does not change; only the tact time does.
 *
 * Timers (user, 2026-12-08: "the waits of the machine on the HMI"): with Ready selected, Timers sets the
 * fixed waits of a cycle in the machine setup (until then console 'insp machine'): Settle, Tare, Fix and
 * Clamp, and shows how much of a cycle they make with the recipe. Dwell at End stays a point's own (Press).
 *
 * Hold watch (user, 2026-12-06): a switch in the header holds the watch as a cycle does (fix; clamp
 * first if the machine setup uses it) so the points are taught on a held watch; it stays held on the other pages until switched off
 * here, by STOP on the panel, or at the end of a cycle. Holding it no longer needs Force on the IO page.
 *
 * Every change is saved at once (inspect_recipe_put, machine store). A run in progress keeps the
 * recipe it started with; while a cycle or homing runs the editing buttons are refused.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ecat_axis.h"
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "loadcell.h"
#include "panel.h"

#define POLL_MS     150
#define LEFT_W      184
#define ROW_H       50
#define COL_NO_W    26
#define COL_NAME_W  92
#define POS_ROW_H   26
#define POS_ROWS    4 /* X, A, Start, End */
#define TITLE_BTN_H HMI_HDR_BTN_H
#define FIELD_H     40   /* value boxes of the dialogs */
#define READY       (-1) /* s_sel of the Ready row */

static int s_sel; /* kept while the firmware runs; READY or a point */

static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax;

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *list;
    lv_obj_t *caption; /* header: recipe and point count */
    lv_obj_t *message;
    lv_obj_t *sel_title;
    lv_obj_t *pos_row[POS_ROWS];
    lv_obj_t *pos_name[POS_ROWS];
    lv_obj_t *pt_val[POS_ROWS];
    lv_obj_t *cur_val[POS_ROWS];
    lv_obj_t *diff_val[POS_ROWS];
    lv_obj_t *diff_icon[POS_ROWS];
    uint8_t diff_state[POS_ROWS]; /* shown: 0 not yet, 1 on it, 2 off it, 3 unknown */
    lv_obj_t *col_head; /* "Point" or "Ready" over the taught values */
    lv_obj_t *point_btn[3]; /* Press, Limits, Edit: a point only */
    lv_obj_t *side_btn;     /* which way Impact presses: Ready only */
    lv_obj_t *side_label;
    lv_obj_t *speed_btn;    /* speed between points: Ready only */
    lv_obj_t *timers_btn;   /* waits of the cycle: Ready only */
    lv_obj_t *to_start;     /* a point only */
    lv_obj_t *stroke;
    lv_obj_t *force_name, *force_val; /* live force, right of `stroke` */
    uint32_t force_color;
    lv_obj_t *step_val;               /* the Step button of the jog row */
    lv_obj_t *detail;
    lv_obj_t *hold_sw; /* header: the watch held (clamp or fix on) */
    bool hold_shown;   /* what hold_sw shows (it is created off) */
    lv_timer_t *poll;
    uint32_t list_sig; /* rebuild the rows when the recipe changes */
} s_t;

/* Press settings dialog */
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[10]; /* N_FIELDS */
} s_d;

/* Force limits dialog: min and max of each zone (and of "All", the last row of val), and what the
 * last press measured */
static struct {
    lv_obj_t *ov;
    int n; /* zone rows built */
    lv_obj_t *val[INSPECT_ZONES_MAX + 1][2];
    lv_obj_t *range[INSPECT_ZONES_MAX];
    lv_obj_t *last[INSPECT_ZONES_MAX];
    lv_obj_t *note;
    char note_text[128];
} s_l;

/* Speed dialog (Ready): X, A and Impact between the points, in % of Max speed */
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[INSPECT_AX_COUNT];
    lv_obj_t *real[INSPECT_AX_COUNT];
} s_sp;

/* Timers dialog (Ready): the waits of the cycle */
enum { TM_SETTLE, TM_TARE, TM_FIX, TM_CLAMP, TM_COUNT };
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[TM_COUNT];
    lv_obj_t *desc_clamp;
    lv_obj_t *sum;
} s_tm;

/* Jog step dialog: step and speed of the jog buttons */
static lv_obj_t *s_js_ov;

static lv_obj_t *s_edit_ov;  /* Edit dialog */
static lv_obj_t *s_teach_ov; /* Teach: Start or End */

static void build_list(void);
static void update(void);

/* ---- Helpers ---- */

static void message(const char *text, bool error)
{
    if (s_t.message) {
        hmi_set_text(s_t.message, text);
        lv_obj_set_style_text_color(s_t.message, HMI_C(error ? HMI_CRITICAL : HMI_TEXT_2), 0);
    }
}

/* A measuring point is selected (not Ready, not an empty recipe). */
static bool have_point(void)
{
    return s_sel >= 0 && s_sel < s_r.n_points;
}

static bool editable(void)
{
    inspect_view(&s_v);
    if (s_v.seq.busy) {
        message("A run is in progress: stop it first.", true);
        return false;
    }
    return true;
}

/* Drive units per mm of Impact, with the sign towards the button; 0: its unit is not mm. */
static double impact_upmm(void)
{
    double upp;
    const char *unit;
    inspect_machine_t m;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    inspect_machine_get(&m);
    return strcmp(unit, "mm") != 0 ? 0.0 : m.impact_dir < 0 ? -upp : upp;
}

static void fmt_pos(int role, int32_t units, char *out, size_t len)
{
    double upp;
    const char *unit;
    inspect_axis_scale(role, &upp, &unit);
    snprintf(out, len, "%.3f", (double)units / upp);
}

static void save(void)
{
    if (inspect_recipe_put(&s_r) != ESP_OK) {
        message("Not saved: the settings store is full while EtherCAT is in OP.", true);
    }
    inspect_recipe_get(&s_r); /* values as clamped */
}

static uint32_t recipe_sig(void)
{
    uint32_t h = 2166136261u; /* FNV-1a over what the rows show */
    const uint8_t *p = (const uint8_t *)&s_r;
    for (size_t i = 0; i < sizeof(s_r); i++) {
        h = (h ^ p[i]) * 16777619u;
    }
    return h;
}

/* Index into s_ax.axis[] of a role's axis, or -1. */
static int axis_index(int role)
{
    for (int i = 0; s_ax.in_op && i < s_ax.n_axes; i++) {
        if (strncmp(s_ax.axis[i].name, s_v.ax[role].name, ECAT_TOPO_NAME_LEN) == 0) {
            return i;
        }
    }
    return -1;
}

static const char *role_name(int role)
{
    return inspect_axis_role_text(role);
}

/* The points whose Start is not in front of Ready ("P1, P3" in `out`); how many. */
static int behind_ready(const inspect_machine_t *m, char *out, size_t len)
{
    int n = 0;
    size_t used = 0;
    out[0] = '\0';
    for (int i = 0; i < s_r.n_points; i++) {
        if (((int64_t)s_r.pt[i].pos[INSPECT_AX_IMPACT] - m->safe_impact) * (m->impact_dir < 0 ? -1 : 1) > 0) {
            continue;
        }
        if (used < len) {
            used += (size_t)snprintf(out + used, len - used, "%sP%d", n ? ", " : "", i + 1);
        }
        n++;
    }
    return n;
}

/* After Ready or the press direction changed: `done` if no point is left behind Ready, else which
 * are, after `prefix` (the message line holds about 47 characters). */
static void ready_message(const char *done, const char *prefix)
{
    inspect_machine_t m;
    inspect_machine_get(&m);
    char names[48], t[160];
    const int n = behind_ready(&m, names, sizeof(names));
    if (n == 0) {
        message(done, false);
        return;
    }
    if (n == s_r.n_points) {
        snprintf(t, sizeof(t), "%sAll points behind Ready: check I+ / I\xE2\x88\x92", prefix);
    } else {
        snprintf(t, sizeof(t), "%sBehind Ready: %s. Teach %s again.", prefix, names, n > 1 ? "them" : "it");
    }
    message(t, true);
}

/* ---- Actions ---- */

static void select_point(int i)
{
    s_sel = i;
    /* say at once what a run would refuse about it */
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = have_point() ? inspect_recipe_check(&s_r, &m, s_sel, NULL) : NULL;
    message(why ? why : "", why != NULL);
    if (s_sel == READY) {
        ready_message("", "");
    }
    build_list();
    update();
}

static void row_clicked_cb(lv_event_t *e)
{
    select_point((int)(intptr_t)lv_event_get_user_data(e));
}

static void add_cb(lv_event_t *e)
{
    (void)e;
    if (!editable()) {
        return;
    }
    int32_t pos[INSPECT_AX_COUNT] = {0};
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        pos[role] = s_v.ax[role].present ? s_v.ax[role].pos : 0;
    }
    const int at = inspect_recipe_add(&s_r, s_r.n_points ? s_sel + 1 : -1, NULL, pos);
    if (at < 0) {
        message("The recipe is full.", true);
        return;
    }
    s_sel = at;
    save();
    message("Added at the current X, A and Start. Set its force limits next.", false);
    build_list();
    update();
}

enum { TEACH_CANCEL, TEACH_START, TEACH_END };

/* Impact positions: `b` further towards the button than `a`. */
static bool past(int32_t a, int32_t b)
{
    inspect_machine_t m;
    inspect_machine_get(&m);
    return ((int64_t)b - a) * (m.impact_dir < 0 ? -1 : 1) > 0;
}

static bool near_pos(int role, int32_t a, int32_t b)
{
    double upp;
    const char *unit;
    inspect_axis_scale(role, &upp, &unit);
    return fabs((double)a - b) <= 0.01 * upp + 0.5; /* 0.01 mm or deg */
}

/* Hold watch: hold or release the watch as a cycle does (fix; clamp before it if used). */
static void hold_cb(lv_event_t *e)
{
    (void)e;
    panel_status_t p;
    panel_status(&p);
    inspect_view(&s_v);
    const bool held = s_v.seq.clamp || s_v.seq.fix;
    inspect_machine_t m;
    inspect_machine_get(&m);
    if (!p.link_ok) {
        message("IO board not answering: check its cable.", true);
    } else if (inspect_hold(!held) != ESP_OK) {
        message("Not while a run is in progress.", true);
    } else {
        message(held       ? (m.use_clamp ? "Watch released: fix off, then clamp." : "Watch released: fix off.")
                : m.use_clamp ? "Watch held: clamp on, then fix."
                              : "Watch held: fix on.",
                false);
    }
    update();
}

/* Every axis homed (from s_v); else says which is not. */
static bool all_homed(void)
{
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (!s_v.ax[role].present || !s_v.ax[role].homed) {
            char t[64];
            snprintf(t, sizeof(t), "%s (%s) is not homed: nothing taught.", role_name(role), s_v.ax[role].name);
            message(t, true);
            return false;
        }
    }
    return true;
}

static void teach_do(int what)
{
    if (!have_point() || !editable() || !all_homed()) {
        return;
    }
    inspect_point_t *p = &s_r.pt[s_sel];
    const int32_t now = s_v.ax[INSPECT_AX_IMPACT].pos;
    if (what == TEACH_START) {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            p->pos[role] = s_v.ax[role].pos;
        }
        save();
        inspect_machine_t m;
        inspect_machine_get(&m);
        const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
        message(why ? why : "Start taught (X, A, Impact).", why != NULL); /* saved anyway */
    } else {
        if (!near_pos(INSPECT_AX_X, s_v.ax[INSPECT_AX_X].pos, p->pos[INSPECT_AX_X]) ||
            !near_pos(INSPECT_AX_A, s_v.ax[INSPECT_AX_A].pos, p->pos[INSPECT_AX_A])) {
            message("X or A is not on this point: tap Go to, or teach Start here first.", true);
            return;
        }
        if (!past(p->pos[INSPECT_AX_IMPACT], now)) {
            message("End must be past Start: press the button further with I.", true);
            return;
        }
        const double k = impact_upmm();
        const double mm = k != 0.0 ? ((double)now - p->pos[INSPECT_AX_IMPACT]) / k : 0.0;
        if (k == 0.0 || mm > (double)INSPECT_STROKE_MM_MAX) {
            message(k == 0.0 ? "Set Unit mm of Impact in Settings > Servo first." : "Too far from Start.", true);
            return;
        }
        p->press.stroke_mm = (float)mm;
        save();
        char t[64];
        snprintf(t, sizeof(t), "Press distance %.3f mm.", mm);
        message(t, false);
    }
    build_list();
    update();
}

static void teach_pick_cb(lv_event_t *e)
{
    const int what = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_teach_ov) {
        lv_obj_delete_async(s_teach_ov);
        s_teach_ov = NULL;
    }
    if (what != TEACH_CANCEL) {
        inspect_view(&s_v);
        teach_do(what);
    }
}

static void teach_option(lv_obj_t *row, const char *title, const char *caption, int what)
{
    lv_obj_t *b = hmi_control(row, 0, 96);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(b, 10, 0);
    lv_obj_set_style_pad_row(b, 4, 0);
    hmi_label(b, title, HMI_FS_STRONG, HMI_SEMIBOLD, HMI_ACCENT);
    lv_obj_t *c = hmi_label(b, caption, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(c, LV_PCT(100));
    lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)what);
}

/* ---- Ready: the machine setup's Impact safe and X/A load position ---- */

static void machine_save(const inspect_machine_t *m, const char *done, const char *prefix)
{
    if (inspect_machine_put(m) != ESP_OK) {
        message("Not saved: the settings store is full while EtherCAT is in OP.", true);
    } else {
        ready_message(done, prefix);
    }
    update();
}

static void ready_teach_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok || s_sel != READY || !editable() || !all_homed()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
    m.load_pos[0] = s_v.ax[INSPECT_AX_X].pos;
    m.load_pos[1] = s_v.ax[INSPECT_AX_A].pos;
    machine_save(&m, "Ready taught (X, A, Impact).", "Taught. ");
}

static void ready_teach(void)
{
    if (!editable() || !all_homed()) {
        return;
    }
    char v[INSPECT_AX_COUNT][16], body[256];
    const char *unit[INSPECT_AX_COUNT];
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        double upp;
        inspect_axis_scale(role, &upp, &unit[role]);
        fmt_pos(role, s_v.ax[role].pos, v[role], sizeof(v[role]));
    }
    snprintf(body, sizeof(body),
             "X %s %s, A %s %s, Impact %s %s. The watch goes in and out here. Homing and every cycle end here, "
             "and Impact backs off to here before X and A move to another point.",
             v[INSPECT_AX_X], unit[INSPECT_AX_X], v[INSPECT_AX_A], unit[INSPECT_AX_A], v[INSPECT_AX_IMPACT],
             unit[INSPECT_AX_IMPACT]);
    hmi_confirm("Teach Ready here?", body, "Teach", false, ready_teach_confirm_cb, NULL);
}

static void side_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok || !editable()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    m.impact_dir = m.impact_dir < 0 ? 1 : -1;
    const bool minus = m.impact_dir < 0;
    machine_save(&m, minus ? "Impact presses with I\xE2\x88\x92." : "Impact presses with I+.",
                 minus ? "I\xE2\x88\x92 set. " : "I+ set. ");
}

static void side_cb(lv_event_t *e)
{
    (void)e;
    if (!editable()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    const bool to_minus = m.impact_dir > 0;
    char title[48], body[200];
    snprintf(title, sizeof(title), "Press with I%s?", to_minus ? "\xE2\x88\x92" : "+");
    snprintf(body, sizeof(body),
             "Change only if I%s moves the probe towards the watch. Standby, press and End then count that way, "
             "and every point must lie that way from Ready.",
             to_minus ? "\xE2\x88\x92" : "+");
    hmi_confirm(title, body, "Change", false, side_confirm_cb, NULL);
}

/* ---- Speed between points (Ready): the machine setup's rapid_pct ---- */

#define SPEED_PCT_MIN 10 /* below this the long turns of A would take minutes */

/* `pct` % of the Max speed of the axis in `role`, in its unit ("17.5 deg/s") */
static void fmt_rapid(const inspect_machine_t *m, int role, char *out, size_t len)
{
    machine_axis_cfg_t cfg;
    machine_axis_get(m->axis[role], &cfg);
    hmi_scale_t sc;
    hmi_scale_of(&cfg, 0, &sc); /* speeds do not depend on Pulse/Rev */
    snprintf(out, len, "%.*f %s", sc.speed_decimals, hmi_rpm_to_speed(&sc, cfg.max_rpm * m->rapid_pct[role] / 100.0),
             sc.speed);
}

static void speed_show(void)
{
    if (s_sp.ov == NULL) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        char t[32];
        snprintf(t, sizeof(t), "%u %%", (unsigned)m.rapid_pct[role]);
        hmi_set_text(s_sp.val[role], t);
        fmt_rapid(&m, role, t, sizeof(t));
        hmi_set_text(s_sp.real[role], t);
    }
}

static void speed_done_cb(double value, void *user)
{
    const int role = (int)(intptr_t)user;
    if (!editable()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    m.rapid_pct[role] = (uint8_t)lround(value);
    if (inspect_machine_put(&m) != ESP_OK) {
        message("Not saved: the settings store is full while EtherCAT is in OP.", true);
    } else {
        char t[64];
        snprintf(t, sizeof(t), "%s %u %% between points, from the next start.", role_name(role),
                 (unsigned)m.rapid_pct[role]);
        message(t, false);
    }
    speed_show();
}

static void speed_cell_cb(lv_event_t *e)
{
    const int role = (int)(intptr_t)lv_event_get_user_data(e);
    inspect_machine_t m;
    inspect_machine_get(&m);
    char title[48];
    snprintf(title, sizeof(title), "%s speed between points", role_name(role));
    hmi_keypad(title, "%", m.rapid_pct[role], SPEED_PCT_MIN, 100, 0, speed_done_cb, (void *)(intptr_t)role);
}

static void speed_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_sp.ov) {
        lv_obj_delete(s_sp.ov);
        s_sp.ov = NULL;
    }
}

/* Close button on the footer of a dialog */
static void close_button(lv_obj_t *foot, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, 6);
    lv_obj_set_width(b, 150);
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
}

/* A value box of a dialog: tap to change it */
static lv_obj_t *field_box(lv_obj_t *parent, int32_t w, lv_obj_t **value, hmi_field_t kind, lv_event_cb_t cb,
                           void *user)
{
    lv_obj_t *box = hmi_control(parent, w, FIELD_H);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(box, 12, 0);
    *value = hmi_label(box, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    hmi_field_style(box, *value, kind);
    lv_obj_add_event_cb(box, cb, LV_EVENT_CLICKED, user);
    return box;
}

static void speed_cb(lv_event_t *e)
{
    (void)e;
    if (s_sp.ov) {
        return;
    }
    lv_obj_t *card, *foot;
    s_sp.ov = hmi_dialog(600, 0, &card, &foot);
    hmi_label(card, "Speed between points", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 12);
    lv_obj_set_width(row, LV_PCT(100));
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        lv_obj_t *cell = hmi_box(row, LV_FLEX_FLOW_COLUMN, 4);
        lv_obj_set_width(cell, 0);
        lv_obj_set_flex_grow(cell, 1);
        hmi_label(cell, role_name(role), HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        field_box(cell, LV_PCT(100), &s_sp.val[role], HMI_FIELD_EDIT, speed_cell_cb, (void *)(intptr_t)role);
        s_sp.real[role] = hmi_label(cell, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    }

    lv_obj_t *note = hmi_label(card,
                               "X and A from point to point, and Impact between Ready and the standby before Start, "
                               "in % of each axis' Max speed (Settings > Servo); the ramps stay the same. The press "
                               "keeps each point's Press speed, so the measurement does not change. Taken at the "
                               "next start.",
                               HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
    close_button(foot, speed_close_cb, NULL);
    speed_show();
}

/* ---- Timers (Ready): the fixed waits of the cycle in the machine setup ---- */

#define TARE_MS_MIN 50 /* the load cell zeroes over 32 samples at 1000 per s */

static const char *const s_tm_name[TM_COUNT] = {"Settle", "Tare", "Fix", "Clamp"};
static const char *const s_tm_desc[TM_COUNT] = {
    "X and A at a point; Impact at the standby",
    "Load cell to zero: at the start, before each press",
    "Fix solenoid on (hold) and off (release)",
    "Clamp solenoid on and off, around Fix",
};

static uint16_t *tm_field(inspect_machine_t *m, int k)
{
    switch (k) {
    case TM_SETTLE: return &m->settle_ms;
    case TM_TARE: return &m->tare_ms;
    case TM_FIX: return &m->fix_ms;
    default: return &m->clamp_ms;
    }
}

/* The fixed waits of one cycle with the recipe, ms: the fixture on and off, the first tare, then per
 * enabled point the settle of X/A and per press the settle at the standby, the tare and the dwell. Not
 * in it: X/A creeping onto a point (up to 0.7 s, only when they stop short). */
static uint32_t cycle_waits_ms(const inspect_machine_t *m, int *points)
{
    uint32_t ms = 2u * m->fix_ms + (m->use_clamp ? 2u * m->clamp_ms : 0u) + m->tare_ms;
    *points = 0;
    for (int i = 0; i < s_r.n_points; i++) {
        const inspect_point_t *p = &s_r.pt[i];
        if (!p->enabled) {
            continue;
        }
        const uint32_t presses = p->press.repeat ? p->press.repeat : 1u;
        ms += m->settle_ms + presses * ((uint32_t)m->settle_ms + m->tare_ms + p->press.dwell_ms);
        (*points)++;
    }
    return ms;
}

static void timers_show(void)
{
    if (s_tm.ov == NULL) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char t[200];
    for (int k = 0; k < TM_COUNT; k++) {
        snprintf(t, sizeof(t), "%u ms", (unsigned)*tm_field(&m, k));
        hmi_set_text(s_tm.val[k], t);
    }
    hmi_set_text(s_tm.desc_clamp, m.use_clamp ? s_tm_desc[TM_CLAMP] : "Not used: the fix solenoid alone holds");
    int points;
    const uint32_t ms = cycle_waits_ms(&m, &points);
    snprintf(t, sizeof(t),
             "With this recipe (%d point%s) a cycle waits about %.1f s in all; the rest is moving and pressing. "
             "Dwell at End is each point's own (Press). Taken at the next start.",
             points, points == 1 ? "" : "s", ms / 1000.0);
    hmi_set_text(s_tm.sum, t);
}

static void timers_done_cb(double value, void *user)
{
    const int k = (int)(intptr_t)user;
    if (!editable()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    *tm_field(&m, k) = (uint16_t)lround(value);
    if (inspect_machine_put(&m) != ESP_OK) {
        message("Not saved: the settings store is full while EtherCAT is in OP.", true);
    } else {
        char t[64];
        snprintf(t, sizeof(t), "%s %u ms, from the next start.", s_tm_name[k], (unsigned)*tm_field(&m, k));
        message(t, false);
    }
    timers_show();
}

static void timers_cell_cb(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    inspect_machine_t m;
    inspect_machine_get(&m);
    char title[32];
    snprintf(title, sizeof(title), "%s time", s_tm_name[k]);
    hmi_keypad(title, "ms", *tm_field(&m, k), k == TM_TARE ? TARE_MS_MIN : 0, INSPECT_SETTLE_MS_MAX, 0,
               timers_done_cb, (void *)(intptr_t)k);
}

static void timers_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_tm.ov) {
        lv_obj_delete(s_tm.ov);
        s_tm.ov = NULL;
    }
}

static void timers_cb(lv_event_t *e)
{
    (void)e;
    if (s_tm.ov) {
        return;
    }
    lv_obj_t *card, *foot;
    s_tm.ov = hmi_dialog(600, 0, &card, &foot);
    hmi_label(card, "Timers of the cycle", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    for (int k = 0; k < TM_COUNT; k++) {
        lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 12);
        lv_obj_set_width(row, LV_PCT(100));
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *text = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(text, 0);
        lv_obj_set_flex_grow(text, 1);
        hmi_label(text, s_tm_name[k], HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_t *d = hmi_label(text, s_tm_desc[k], HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_width(d, LV_PCT(100));
        lv_label_set_long_mode(d, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(d, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
        if (k == TM_CLAMP) {
            s_tm.desc_clamp = d;
        }
        field_box(row, 150, &s_tm.val[k], HMI_FIELD_EDIT, timers_cell_cb, (void *)(intptr_t)k);
    }
    s_tm.sum = hmi_label(card, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_tm.sum, LV_PCT(100));
    close_button(foot, timers_close_cb, NULL);
    timers_show();
}

static void teach_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel == READY) {
        inspect_view(&s_v);
        ready_teach();
        return;
    }
    if (!have_point() || s_teach_ov) {
        return;
    }
    lv_obj_t *card, *foot;
    s_teach_ov = hmi_dialog(600, 0, &card, &foot);
    char t[48];
    snprintf(t, sizeof(t), "Teach P%d \xC2\xB7 %s", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_width(row, LV_PCT(100));
    teach_option(row, "Start", "X, A and Impact.\nProbe just touching the button.", TEACH_START);
    teach_option(row, "End", "Press distance: from Start\nto where Impact is now.", TEACH_END);
    lv_obj_t *b = hmi_control(foot, 150, HMI_BTN_H);
    hmi_label(b, "Cancel", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)TEACH_CANCEL);
}

static void run_goto(bool standby)
{
    const bool ready = s_sel == READY; /* point -1: Impact to safe, X and A to load */
    if (!ready && !have_point()) {
        return;
    }
    const inspect_request_t rq = {.run = INSPECT_RUN_GOTO, .point = (int8_t)s_sel, .standby = standby && !ready};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    char t[128];
    if (err != INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), *why ? ": " : "", why);
        message(t, true);
    } else if (ready) {
        message("Impact back to Ready, then X and A...", false);
    } else {
        snprintf(t, sizeof(t), standby ? "Impact to Ready, X/A to P%d, Impact to just before Start..."
                                       : "Impact to Ready, then X/A to P%d...", s_sel + 1);
        message(t, false);
    }
}

static void goto_cb(lv_event_t *e)
{
    run_goto((bool)(intptr_t)lv_event_get_user_data(e));
}

static void move_point(int dir)
{
    const int to = s_sel + dir;
    if (!editable() || !have_point() || to < 0 || to >= s_r.n_points) {
        return;
    }
    inspect_recipe_move(&s_r, s_sel, to);
    s_sel = to;
    save();
    build_list();
    update();
}

static void on_cb(lv_event_t *e)
{
    (void)e;
    if (!editable() || !have_point()) {
        return;
    }
    s_r.pt[s_sel].enabled = !s_r.pt[s_sel].enabled;
    save();
    build_list();
    update();
}

static void rename_done_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL || !have_point() || !editable()) {
        return;
    }
    memset(s_r.pt[s_sel].name, 0, sizeof(s_r.pt[s_sel].name));
    strncpy(s_r.pt[s_sel].name, text, sizeof(s_r.pt[s_sel].name) - 1);
    save();
    build_list();
    update();
}

static void rename_cb(lv_event_t *e)
{
    (void)e;
    if (have_point()) {
        hmi_text_input("Point name", "Up to 15 characters, e.g. HOME or BACK", s_r.pt[s_sel].name, false, 1,
                       INSPECT_NAME_LEN - 1, rename_done_cb, NULL);
    }
}

static void delete_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok || !have_point() || !editable()) {
        return;
    }
    inspect_recipe_remove(&s_r, s_sel);
    if (s_sel >= s_r.n_points && s_sel > 0) {
        s_sel--;
    }
    save();
    build_list();
    update();
}

static void delete_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point()) {
        return;
    }
    char title[48];
    snprintf(title, sizeof(title), "Delete P%d %s?", s_sel + 1, s_r.pt[s_sel].name);
    hmi_confirm(title, "The points after it move up one number. This is saved at once.", "Delete", true,
                delete_confirm_cb, NULL);
}

static void jog_cb(lv_event_t *e)
{
    const int v = (int)(intptr_t)lv_event_get_user_data(e);
    const int role = v / 2;
    const int dir = (v % 2) ? 1 : -1;
    inspect_view(&s_v);
    if (s_v.seq.busy) {
        message("A run is in progress.", true);
        return;
    }
    const int i = axis_index(role);
    if (i < 0) {
        message("Axis not on the bus.", true);
        return;
    }
    const ecat_axis_status_t *x = &s_ax.axis[i];
    if (!x->enabled) {
        char t[64];
        snprintf(t, sizeof(t), "Switch the servo of %s on first (Manual page, or ORG on Home).", x->name);
        message(t, true);
        return;
    }
    hmi_scale_t sc;
    hmi_axis_scale(x->name, x->units_per_rev, &sc);
    (void)hmi_axis_cmd(i, x->name, x->units_per_rev, ECAT_AXIS_MOVE_REL, 0, hmi_from_pos(&sc, dir * hmi_manual_step()),
                       hmi_manual_speed_rpm(x->name));
}

/* ---- Jog step and speed: a tap picks one and closes the dialog ---- */

static void jog_step_close(void)
{
    if (s_js_ov) {
        lv_obj_delete_async(s_js_ov); /* called from an event of one of its children */
        s_js_ov = NULL;
    }
}

static void jog_step_show(void)
{
    if (s_t.step_val) {
        hmi_set_text(s_t.step_val, hmi_jog_step_labels[hmi_manual_step_index()]);
    }
}

static void jog_step_pick_cb(int index, void *user)
{
    (void)user;
    hmi_manual_set_step(index);
    jog_step_show();
    jog_step_close();
}

static void jog_speed_pick_cb(int index, void *user)
{
    (void)user;
    hmi_manual_set_speed(index);
    jog_step_close();
}

static void jog_step_close_cb(lv_event_t *e)
{
    (void)e;
    jog_step_close();
}

static void jog_step_row(lv_obj_t *card, const char *caption, const char *const *labels, int n, int selected,
                         hmi_seg_cb_t cb)
{
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 12);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_width(hmi_label(row, caption, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2), 70);
    lv_obj_t *seg = hmi_segmented(row, labels, n, 0, HMI_BTN_H, selected, cb, NULL);
    lv_obj_set_width(seg, 0);
    lv_obj_set_flex_grow(seg, 1);
}

static void jog_step_cb(lv_event_t *e)
{
    (void)e;
    if (s_js_ov) {
        return;
    }
    lv_obj_t *card, *foot;
    s_js_ov = hmi_dialog(600, 0, &card, &foot);
    hmi_label(card, "Jog step and speed", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    jog_step_row(card, "Step", hmi_jog_step_labels, HMI_JOG_STEPS, hmi_manual_step_index(), jog_step_pick_cb);
    jog_step_row(card, "Speed", hmi_jog_speed_labels, HMI_JOG_SPEEDS, hmi_manual_speed_index(), jog_speed_pick_cb);
    const char *units[INSPECT_AX_COUNT];
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        double upp;
        inspect_axis_scale(role, &upp, &units[role]);
    }
    char t[200];
    snprintf(t, sizeof(t),
             "One tap of a jog button moves the axis by the step: X in %s, A in %s, Impact in %s. Low 10 rpm, "
             "Mid 60 rpm, High the Jog speed (high) of Settings > Servo. The Manual page uses the same.",
             units[INSPECT_AX_X], units[INSPECT_AX_A], units[INSPECT_AX_IMPACT]);
    lv_obj_t *note = hmi_label(card, t, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
    close_button(foot, jog_step_close_cb, NULL);
}

/* ---- Press settings dialog ---- */

typedef struct {
    const char *name;
    const char *unit;
    int decimals;
    double min, max;
} field_t;

#define N_FIELDS  10
#define F_ZONES   2
#define F_ZONE_MM 3 /* read only: press distance / zones on the way in */
#define F_STOP    8
#define F_FROM    9 /* Start or Contact: a tap switches it */

static const field_t s_fields[N_FIELDS] = {
    {"Press distance", "mm", 3, 0.01, INSPECT_STROKE_MM_MAX},
    {"Press speed", "mm/s", 2, INSPECT_SPEED_MM_S_MIN, INSPECT_SPEED_MM_S_MAX},
    {"Zones", "", 0, 1, INSPECT_ZONES_N_MAX},
    {"Zone spacing", "mm", 3, 0, 0},
    {"Contact force", "gf", 1, 0.5, INSPECT_FORCE_GF_MAX},
    {"Limit force", "gf", 1, 1, INSPECT_FORCE_GF_MAX},
    {"Dwell at End", "ms", 0, 0, INSPECT_DWELL_MS_MAX},
    {"Presses", "", 0, 1, INSPECT_REPEAT_MAX},
    {"Stop force (0 = off)", "gf", 1, 0, INSPECT_FORCE_GF_MAX},
    {"Measured from", "", 0, 0, 1},
};

static double field_get(const inspect_press_t *q, int f)
{
    switch (f) {
    case 0: return q->stroke_mm;
    case 1: return q->press_mm_s;
    case F_ZONES: return q->n_zones;
    case F_ZONE_MM: return inspect_zone_step_mm(q);
    case 4: return q->contact_gf;
    case 5: return q->limit_gf;
    case 6: return q->dwell_ms;
    case F_STOP: return q->stop_gf;
    case F_FROM: return q->from_contact;
    default: return q->repeat;
    }
}

static void field_set(inspect_press_t *q, int f, double v)
{
    switch (f) {
    case 0: q->stroke_mm = (float)v; break;
    case 1: q->press_mm_s = (float)v; break;
    case F_ZONES: inspect_press_set_zones(q, (int)lround(v)); break;
    case F_ZONE_MM: break;
    case 4: q->contact_gf = (float)v; break;
    case 5: q->limit_gf = (float)v; break;
    case 6: q->dwell_ms = (uint16_t)lround(v); break;
    case F_STOP: q->stop_gf = (float)v; break;
    case F_FROM: q->from_contact = v != 0.0; break;
    default: q->repeat = (uint8_t)lround(v); break;
    }
}

static void dialog_show(void)
{
    if (s_d.ov == NULL || !have_point()) {
        return;
    }
    const inspect_press_t *q = &s_r.pt[s_sel].press;
    for (int f = 0; f < N_FIELDS; f++) {
        char t[32];
        if (f == F_FROM) {
            snprintf(t, sizeof(t), "%s", q->from_contact ? "Contact" : "Start");
        } else if (f == F_STOP && !(q->stop_gf > 0.0f)) {
            snprintf(t, sizeof(t), "off");
        } else {
            snprintf(t, sizeof(t), "%.*f %s", s_fields[f].decimals, field_get(q, f), s_fields[f].unit);
        }
        hmi_set_text(s_d.val[f], t);
    }
}

static void field_done_cb(double value, void *user)
{
    const int f = (int)(intptr_t)user;
    if (!have_point() || !editable()) {
        return;
    }
    field_set(&s_r.pt[s_sel].press, f, value);
    save();
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
    message(why ? why : "Saved.", why != NULL); /* saved anyway: a run refuses it until fixed */
    dialog_show();
    update();
}

static void field_cb(lv_event_t *e)
{
    const int f = (int)(intptr_t)lv_event_get_user_data(e);
    if (f == F_ZONE_MM) {
        message("Zone spacing = press distance / zones on the way in. Zones: an odd number; half + 1 on the "
                "way in, the last at End, the rest at the same places on the way back.", false);
    } else if (f == F_FROM && have_point()) {
        field_done_cb(s_r.pt[s_sel].press.from_contact ? 0.0 : 1.0, (void *)(intptr_t)f); /* a tap switches */
    } else if (have_point()) {
        hmi_keypad(s_fields[f].name, s_fields[f].unit, field_get(&s_r.pt[s_sel].press, f), s_fields[f].min,
                   s_fields[f].max, s_fields[f].decimals, field_done_cb, (void *)(intptr_t)f);
    }
}

static void copy_all_confirm_cb(bool ok, void *user)
{
    if (!ok || !have_point() || !editable()) {
        return;
    }
    const bool limits = user != NULL;
    const inspect_press_t *src = &s_r.pt[s_sel].press;
    for (int i = 0; i < s_r.n_points; i++) {
        inspect_press_t *q = &s_r.pt[i].press;
        if (limits) { /* the zones go with their ranges */
            q->n_zones = src->n_zones;
            memcpy(q->zone, src->zone, sizeof(q->zone));
        } else { /* each button keeps its ranges, for the zones it still has */
            inspect_press_t keep = *q;
            *q = *src;
            memcpy(q->zone, keep.zone, sizeof(q->zone));
            inspect_press_set_zones(q, src->n_zones);
        }
    }
    save();
    message(limits ? "Force limits copied to every point." : "Press settings copied to every point.", false);
    update();
}

static void copy_all_cb(lv_event_t *e)
{
    void *limits = lv_event_get_user_data(e);
    hmi_confirm("Copy to every point?",
                limits ? "All points take the zones and force limits of this point. This is saved at once."
                       : "All points take the press settings of this point, but keep their force limits. This is "
                         "saved at once.",
                "Copy", false, copy_all_confirm_cb, limits);
}

static void dialog_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_d.ov) {
        lv_obj_delete(s_d.ov);
        s_d.ov = NULL;
    }
}

/* "Copy to every point" at the left of a dialog footer (limits: user data non-NULL) */
static void copy_button(lv_obj_t *foot, void *limits)
{
    lv_obj_t *b = hmi_control(foot, LV_SIZE_CONTENT, HMI_BTN_H);
    lv_obj_set_style_pad_hor(b, 16, 0);
    hmi_label(b, "Copy to every point", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_all_cb, LV_EVENT_CLICKED, limits);
    hmi_spacer(foot);
}

static void press_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point()) {
        return;
    }
    lv_obj_t *card, *foot;
    s_d.ov = hmi_dialog(770, 0, &card, &foot);
    lv_obj_set_style_pad_ver(card, 18, 0);
    lv_obj_set_style_pad_row(card, 10, 0);
    char t[48];
    snprintf(t, sizeof(t), "P%d %s \xC2\xB7 press", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);

    static const int32_t cols[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
    static const int32_t rows[] = {LV_GRID_CONTENT, LV_GRID_CONTENT, LV_GRID_CONTENT, LV_GRID_TEMPLATE_LAST};
    lv_obj_t *grid = hmi_box(card, -1, 0);
    lv_obj_set_size(grid, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_layout(grid, LV_LAYOUT_GRID);
    lv_obj_set_grid_dsc_array(grid, cols, rows);
    lv_obj_set_style_pad_row(grid, 8, 0);
    lv_obj_set_style_pad_column(grid, 12, 0);
    for (int f = 0; f < N_FIELDS; f++) {
        lv_obj_t *cell = hmi_box(grid, LV_FLEX_FLOW_COLUMN, 4);
        lv_obj_set_grid_cell(cell, LV_GRID_ALIGN_STRETCH, f % 4, 1, LV_GRID_ALIGN_START, f / 4, 1);
        hmi_label(cell, s_fields[f].name, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        field_box(cell, LV_PCT(100), &s_d.val[f], f == F_ZONE_MM ? HMI_FIELD_READONLY : HMI_FIELD_EDIT, field_cb,
                  (void *)(intptr_t)f);
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char note_t[256];
    snprintf(note_t, sizeof(note_t),
             "Impact presses from %.2f mm before Start to the press distance past Start or past the contact "
             "(Measured from), or to the stop force. Zones: judged in and back.",
             (double)m.approach_mm);
    lv_obj_t *note = hmi_label(card, note_t, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));

    copy_button(foot, NULL);
    close_button(foot, dialog_close_cb, NULL);
    dialog_show();
}

/* ---- Force limits dialog: a row per zone, and a row that sets every zone at once ---- */

#define LIM_ALL INSPECT_ZONES_MAX /* row index of "All" */

static const field_t s_lim_fields[2] = {
    {"min force (0 = none)", "gf", 1, 0, INSPECT_FORCE_GF_MAX},
    {"max force (0 = not judged)", "gf", 1, 0, INSPECT_FORCE_GF_MAX},
};

static float *lim_value(int i, int f)
{
    inspect_zone_t *z = &s_r.pt[s_sel].press.zone[i];
    return f == 0 ? &z->min_gf : &z->max_gf;
}

static void lim_text(char *t, size_t len, int f, float v, bool set)
{
    if (!(v > 0.0f) && !(f == 0 && set)) {
        snprintf(t, len, "\xE2\x80\x94"); /* not set */
    } else {
        snprintf(t, len, "%.*f", s_lim_fields[f].decimals, (double)v);
    }
}

static void limits_show(void)
{
    if (s_l.ov == NULL || !have_point()) {
        return;
    }
    const inspect_press_t *q = &s_r.pt[s_sel].press;
    const inspect_result_t *res = &s_v.seq.res[s_sel];
    const int n = q->n_zones < s_l.n ? q->n_zones : s_l.n;
    char t[32];
    for (int i = 0; i < n; i++) {
        const bool set = inspect_zone_set(&q->zone[i]);
        for (int f = 0; f < 2; f++) {
            lim_text(t, sizeof(t), f, *lim_value(i, f), set);
            hmi_set_text(s_l.val[i][f], t);
        }
        bool back;
        const float at = inspect_zone_mm(q, i, &back);
        snprintf(t, sizeof(t), "%.3f %s", (double)at, back ? "back" : "in");
        hmi_set_text(s_l.range[i], t);
        /* The last press counts only if it was measured with these zones */
        const bool have = res->verdict != INSPECT_V_NONE && res->n_zones == q->n_zones && (res->zone_have & (1u << i));
        snprintf(t, sizeof(t), "%.1f", (double)res->zone_gf[i]);
        hmi_set_text(s_l.last[i], have ? t : "\xE2\x80\x94");
        const uint32_t color = !have || !set ? HMI_TEXT_2 : res->zone_bad & (1u << i) ? HMI_CRITICAL : HMI_SUCCESS;
        lv_obj_set_style_text_color(s_l.last[i], HMI_C(color), 0);
    }
    /* "All": the value when every zone has the same, else blank */
    for (int f = 0; f < 2; f++) {
        bool same = true;
        for (int i = 1; i < n; i++) {
            same = same && *lim_value(i, f) == *lim_value(0, f);
        }
        lim_text(t, sizeof(t), f, *lim_value(0, f), inspect_zone_set(&q->zone[0]));
        hmi_set_text(s_l.val[LIM_ALL][f], same ? t : "");
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
    if (!why) {
        snprintf(s_l.note_text, sizeof(s_l.note_text),
                 "%u zones every %.3f mm from Start, %d in and %d back; the force around each. Last: the last "
                 "press.", q->n_zones, (double)inspect_zone_step_mm(q), inspect_zones_in(q),
                 q->n_zones - inspect_zones_in(q));
    }
    hmi_set_text(s_l.note, why ? why : s_l.note_text);
    lv_obj_set_style_text_color(s_l.note, HMI_C(why ? HMI_CRITICAL : HMI_TEXT_2), 0);
}

static void lim_done_cb(double value, void *user)
{
    const int v = (int)(intptr_t)user;
    const int i = v / 2, f = v % 2;
    if (!have_point() || !editable()) {
        return;
    }
    if (i == LIM_ALL) {
        for (int k = 0; k < s_r.pt[s_sel].press.n_zones; k++) {
            *lim_value(k, f) = (float)value;
        }
    } else {
        *lim_value(i, f) = (float)value;
    }
    save();
    limits_show();
    update();
}

static void lim_cb(lv_event_t *e)
{
    const int v = (int)(intptr_t)lv_event_get_user_data(e);
    const int i = v / 2, f = v % 2;
    if (have_point()) {
        const field_t *fd = &s_lim_fields[f];
        char t[64];
        if (i == LIM_ALL) {
            snprintf(t, sizeof(t), "All zones: %s", fd->name);
        } else {
            snprintf(t, sizeof(t), "Zone %d: %s", i + 1, fd->name);
        }
        hmi_keypad(t, fd->unit, i == LIM_ALL ? *lim_value(0, f) : *lim_value(i, f), fd->min, fd->max, fd->decimals,
                   lim_done_cb, (void *)(intptr_t)v);
    }
}

static void limits_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_l.ov) {
        lv_obj_delete(s_l.ov);
        s_l.ov = NULL;
    }
}

/* A text cell of a limits row: fixed width, or the rest of the row with w 0 */
static lv_obj_t *lim_cell(lv_obj_t *row, const char *text, int32_t w, int fs, uint32_t color, lv_text_align_t align)
{
    lv_obj_t *l = hmi_label(row, text, fs, fs == HMI_FS_CAPTION ? HMI_REGULAR : HMI_SEMIBOLD, color);
    lv_obj_set_width(l, w);
    if (w == 0) {
        lv_obj_set_flex_grow(l, 1);
    }
    lv_obj_set_style_text_align(l, align, 0);
    return l;
}

/* Widths of the columns: zone, range, min, max; Last takes the rest */
#define LIM_W_NO    50
#define LIM_W_RANGE 120
#define LIM_W_FIELD 130

static void lim_row(lv_obj_t *parent, int i)
{
    lv_obj_t *r = hmi_box(parent, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_width(r, LV_PCT(100));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    char t[12];
    snprintf(t, sizeof(t), "%d", i + 1);
    lim_cell(r, i == LIM_ALL ? "All" : t, LIM_W_NO, HMI_FS_TEXT, HMI_TEXT, LV_TEXT_ALIGN_LEFT);
    lv_obj_t *range = lim_cell(r, "", LIM_W_RANGE, HMI_FS_TEXT, HMI_TEXT_2, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_style_text_font(range, hmi_font(HMI_FS_TEXT, HMI_REGULAR), 0);
    for (int f = 0; f < 2; f++) {
        field_box(r, LIM_W_FIELD, &s_l.val[i][f], HMI_FIELD_EDIT, lim_cb, (void *)(intptr_t)(i * 2 + f));
    }
    lv_obj_t *last = lim_cell(r, "", 0, HMI_FS_TEXT, HMI_TEXT_2, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_style_pad_right(last, 12, 0);
    if (i != LIM_ALL) {
        s_l.range[i] = range;
        s_l.last[i] = last;
    }
}

static void limits_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point() || s_l.ov) {
        return;
    }
    inspect_view(&s_v);
    lv_obj_t *card, *foot;
    s_l.ov = hmi_dialog(780, 466, &card, &foot);
    lv_obj_set_style_pad_ver(card, 16, 0);
    lv_obj_set_style_pad_hor(card, 20, 0);
    lv_obj_set_style_pad_row(card, 6, 0);
    lv_obj_set_style_pad_ver(foot, 12, 0);
    char t[48];
    snprintf(t, sizeof(t), "P%d %s \xC2\xB7 force limits", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);

    lv_obj_t *h = hmi_box(card, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_width(h, LV_PCT(100));
    lim_cell(h, "Zone", LIM_W_NO, HMI_FS_CAPTION, HMI_TEXT_2, LV_TEXT_ALIGN_LEFT);
    lim_cell(h, "At, mm", LIM_W_RANGE, HMI_FS_CAPTION, HMI_TEXT_2, LV_TEXT_ALIGN_LEFT);
    lim_cell(h, "Min, gf", LIM_W_FIELD, HMI_FS_CAPTION, HMI_TEXT_2, LV_TEXT_ALIGN_RIGHT);
    lim_cell(h, "Max, gf", LIM_W_FIELD, HMI_FS_CAPTION, HMI_TEXT_2, LV_TEXT_ALIGN_RIGHT);
    lv_obj_set_style_pad_right(lim_cell(h, "Last, gf", 0, HMI_FS_CAPTION, HMI_TEXT_2, LV_TEXT_ALIGN_RIGHT), 12, 0);
    lim_row(card, LIM_ALL);

    /* The zones scroll under "All" */
    lv_obj_t *list = hmi_box(card, LV_FLEX_FLOW_COLUMN, 6);
    lv_obj_set_width(list, LV_PCT(100));
    lv_obj_set_flex_grow(list, 1);
    hmi_scroll_area(list);
    lv_obj_set_scrollbar_mode(list, LV_SCROLLBAR_MODE_AUTO); /* thin bar: there is more below */
    lv_obj_set_style_width(list, 4, LV_PART_SCROLLBAR);
    lv_obj_set_style_radius(list, 2, LV_PART_SCROLLBAR);
    lv_obj_set_style_bg_color(list, HMI_C(HMI_TEXT_3), LV_PART_SCROLLBAR);
    lv_obj_set_style_bg_opa(list, LV_OPA_COVER, LV_PART_SCROLLBAR);
    hmi_divider_top(list);
    lv_obj_set_style_pad_top(list, 6, 0);
    s_l.n = s_r.pt[s_sel].press.n_zones;
    for (int i = 0; i < s_l.n; i++) {
        lim_row(list, i);
    }
    s_l.note = hmi_label(card, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_l.note, LV_PCT(100));

    copy_button(foot, (void *)(intptr_t)1);
    close_button(foot, limits_close_cb, NULL);
    limits_show();
}

/* ---- Edit dialog: the actions an operator rarely needs ---- */

enum { EDIT_RENAME, EDIT_ON, EDIT_UP, EDIT_DOWN, EDIT_DELETE, EDIT_CLOSE };

static void edit_cb(lv_event_t *e)
{
    const int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_edit_ov) {
        lv_obj_delete_async(s_edit_ov);
        s_edit_ov = NULL;
    }
    switch (act) {
    case EDIT_RENAME: rename_cb(NULL); break;
    case EDIT_ON: on_cb(NULL); break;
    case EDIT_UP: move_point(-1); break;
    case EDIT_DOWN: move_point(1); break;
    case EDIT_DELETE: delete_cb(NULL); break;
    default: break;
    }
}

static void edit_button(lv_obj_t *row, const char *text, int act, uint32_t color, bool enabled)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, enabled ? color : HMI_TEXT_OFF);
    if (enabled) {
        lv_obj_add_event_cb(b, edit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)act);
    }
}

static void edit_open_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point() || s_edit_ov) {
        return;
    }
    const inspect_point_t *p = &s_r.pt[s_sel];
    lv_obj_t *card, *foot;
    s_edit_ov = hmi_dialog(520, 0, &card, &foot);
    char t[48];
    snprintf(t, sizeof(t), "P%d \xC2\xB7 %s", s_sel + 1, p->name);
    hmi_label(card, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(row, LV_PCT(100));
    edit_button(row, "Rename", EDIT_RENAME, HMI_TEXT, true);
    edit_button(row, p->enabled ? "Leave out of cycle" : "Put in the cycle", EDIT_ON, HMI_TEXT, true);
    row = hmi_box(card, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(row, LV_PCT(100));
    edit_button(row, "Move up", EDIT_UP, HMI_TEXT, s_sel > 0);
    edit_button(row, "Move down", EDIT_DOWN, HMI_TEXT, s_sel + 1 < s_r.n_points);
    edit_button(foot, "Delete", EDIT_DELETE, HMI_CRITICAL, true);
    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, 6);
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, edit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)EDIT_CLOSE);
}

/* ---- Layout ---- */

/* A row of the list: Ready (READY) or point i */
static lv_obj_t *list_row(int i)
{
    const bool sel = i == s_sel;
    lv_obj_t *row = hmi_box(s_t.list, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_size(row, LV_PCT(100), ROW_H);
    lv_obj_set_clickable(row, true);
    lv_obj_set_style_pad_hor(row, 12, 0);
    lv_obj_set_style_radius(row, 6, 0);
    lv_obj_set_style_bg_color(row, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_bg_opa(row, sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    if (sel) { /* the accent line of the selected item, at its left edge */
        lv_obj_t *pill = hmi_box(row, -1, 0);
        lv_obj_set_ignore_layout(pill, true);
        lv_obj_set_size(pill, 3, 16);
        lv_obj_set_style_radius(pill, 2, 0);
        lv_obj_set_style_bg_color(pill, HMI_C(HMI_ACCENT), 0);
        lv_obj_set_style_bg_opa(pill, LV_OPA_COVER, 0);
        lv_obj_align(pill, LV_ALIGN_LEFT_MID, -12, 0);
    }
    lv_obj_add_event_cb(row, row_clicked_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
    return row;
}

static void build_list(void)
{
    if (s_t.list == NULL) {
        return;
    }
    inspect_recipe_get(&s_r);
    if (s_sel >= s_r.n_points) {
        s_sel = s_r.n_points ? s_r.n_points - 1 : READY;
    }
    s_t.list_sig = recipe_sig();
    lv_obj_clean(s_t.list);

    /* Ready first: where every cycle starts and ends; a line below it */
    const bool ready = s_sel == READY;
    lv_obj_t *row = list_row(READY);
    lv_obj_t *icon_box = hmi_box(row, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_width(icon_box, COL_NO_W);
    hmi_icon(icon_box, ready ? (hmi_icon_t)(HMI_ICON_HOME | HMI_ICON_FILLED) : HMI_ICON_HOME, 20,
             ready ? HMI_ACCENT : HMI_TEXT_2);
    hmi_label(row, "Ready", HMI_FS_TEXT, ready ? HMI_SEMIBOLD : HMI_REGULAR, HMI_TEXT);
    lv_obj_t *gap = hmi_box(s_t.list, -1, 0);
    lv_obj_set_size(gap, LV_PCT(100), 5);
    lv_obj_set_style_pad_hor(gap, 8, 0);
    lv_obj_set_style_pad_ver(gap, 2, 0);
    lv_obj_t *line = hmi_box(gap, -1, 0);
    lv_obj_set_size(line, LV_PCT(100), 1);
    lv_obj_set_style_bg_color(line, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_bg_opa(line, LV_OPA_COVER, 0);

    /* The points: number, name, a green dot in the cycle or "Off" */
    for (int i = 0; i < s_r.n_points; i++) {
        const inspect_point_t *p = &s_r.pt[i];
        const bool sel = i == s_sel;
        row = list_row(i);
        const uint32_t fg = p->enabled ? HMI_TEXT : HMI_TEXT_OFF;
        char t[24];
        snprintf(t, sizeof(t), "P%d", i + 1);
        lv_obj_t *no = hmi_label(row, t, HMI_FS_CAPTION + 1, HMI_SEMIBOLD,
                                 sel ? HMI_ACCENT : p->enabled ? HMI_TEXT_2 : HMI_TEXT_OFF);
        lv_obj_set_width(no, COL_NO_W);
        lv_obj_t *name = hmi_label(row, p->name, HMI_FS_TEXT, sel ? HMI_SEMIBOLD : HMI_REGULAR, fg);
        lv_obj_set_width(name, 0);
        lv_obj_set_flex_grow(name, 1);
        lv_label_set_long_mode(name, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(name, lv_font_get_line_height(hmi_font(HMI_FS_TEXT, HMI_REGULAR)));
        if (p->enabled) {
            lv_obj_t *dot = hmi_box(row, -1, 0);
            lv_obj_set_size(dot, 8, 8);
            lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_color(dot, HMI_C(HMI_SUCCESS), 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
        } else {
            lv_obj_t *off = hmi_badge(row);
            lv_obj_set_height(off, 20);
            lv_obj_set_style_pad_hor(off, 7, 0);
            hmi_tag_set(off, "Off", HMI_SUBTLE, HMI_TEXT_2);
        }
    }
    if (s_r.n_points == 0) {
        lv_obj_t *l = hmi_label(s_t.list, "No points yet. Jog X, A and Impact to the first button, then tap Add point.",
                                HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_width(l, LV_PCT(100));
        lv_obj_set_style_pad_all(l, 8, 0);
    }
    char t[64];
    snprintf(t, sizeof(t), "%s \xC2\xB7 %u of %d points", s_r.name, s_r.n_points, INSPECT_MAX_POINTS);
    hmi_set_text(s_t.caption, t);
}

static lv_obj_t *small_button(lv_obj_t *row, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return b;
}

static void build_left(lv_obj_t *col)
{
    lv_obj_t *c = hmi_card(col, 4, 4, 0);
    lv_obj_set_size(c, LV_PCT(100), LV_PCT(100));
    s_t.list = hmi_box(c, LV_FLEX_FLOW_COLUMN, 2);
    hmi_scroll_area(s_t.list);
    lv_obj_set_width(s_t.list, LV_PCT(100));
    lv_obj_set_flex_grow(s_t.list, 1);
}

/* A value column of the table: an equal share of the row, right-aligned */
static lv_obj_t *pos_cell(lv_obj_t *row, const char *text, int px, hmi_weight_t wt, uint32_t color)
{
    lv_obj_t *l = hmi_label(row, text, px, wt, color);
    lv_obj_set_width(l, 0);
    lv_obj_set_flex_grow(l, 1);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
    return l;
}

static lv_obj_t *head_button(lv_obj_t *head, const char *text, lv_event_cb_t cb, lv_obj_t **label)
{
    lv_obj_t *b = hmi_control(head, LV_SIZE_CONTENT, TITLE_BTN_H);
    lv_obj_set_style_pad_hor(b, 12, 0);
    lv_obj_t *l = hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    if (label) {
        *label = l;
    }
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return b;
}

static void build_right(lv_obj_t *col)
{
    lv_obj_t *c = hmi_card(col, 10, 16, 4);
    lv_obj_set_size(c, LV_PCT(100), LV_PCT(100));
    s_t.detail = c;

    /* Selected point (tap the name to rename), Press, Limits and Edit; Ready: press side and Speed */
    lv_obj_t *head = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(head, LV_PCT(100));
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *name = hmi_box(head, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_clickable(name, true);
    lv_obj_set_width(name, 0);
    lv_obj_set_flex_grow(name, 1);
    lv_obj_set_height(name, TITLE_BTN_H);
    lv_obj_set_flex_align(name, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(name, rename_cb, LV_EVENT_CLICKED, NULL);
    s_t.sel_title = hmi_label(name, "", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_t.sel_title, LV_PCT(100));
    lv_label_set_long_mode(s_t.sel_title, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.sel_title, lv_font_get_line_height(hmi_font(HMI_FS_VALUE, HMI_SEMIBOLD)));
    static const char *const point_btn[3] = {"Press", "Limits", "Edit"};
    static const lv_event_cb_t point_cb[3] = {press_cb, limits_cb, edit_open_cb};
    for (int k = 0; k < 3; k++) {
        s_t.point_btn[k] = head_button(head, point_btn[k], point_cb[k], NULL);
    }
    s_t.side_btn = head_button(head, "", side_cb, &s_t.side_label);
    s_t.speed_btn = head_button(head, "Speed", speed_cb, NULL);
    s_t.timers_btn = head_button(head, "Timers", timers_cb, NULL);

    /* Press distance and zones, or what is wrong with the point; the live force on the right */
    lv_obj_t *sr = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(sr, LV_PCT(100));
    lv_obj_set_flex_align(sr, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_t.stroke = hmi_label(sr, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_t.stroke, 0);
    lv_obj_set_flex_grow(s_t.stroke, 1);
    lv_label_set_long_mode(s_t.stroke, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.stroke, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
    s_t.force_name = hmi_label(sr, "Force", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    s_t.force_val = hmi_label(sr, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    s_t.force_color = HMI_TEXT;

    /* Taught against now, and the difference (a tick once the axis stands on it) */
    lv_obj_t *tab = hmi_box(c, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(tab, LV_PCT(100));
    lv_obj_set_style_border_side(tab, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_width(tab, 1, 0);
    lv_obj_set_style_border_color(tab, HMI_C(HMI_SUBTLE), 0);
    lv_obj_t *h = hmi_box(tab, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_size(h, LV_PCT(100), 20);
    lv_obj_set_flex_align(h, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_width(hmi_label(h, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2), COL_NAME_W);
    s_t.col_head = pos_cell(h, "Taught", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    pos_cell(h, "Now", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    pos_cell(h, "Difference", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    for (int k = 0; k < POS_ROWS; k++) {
        const int role = k < INSPECT_AX_IMPACT ? k : INSPECT_AX_IMPACT;
        double upp;
        const char *unit;
        inspect_axis_scale(role, &upp, &unit);
        char t[24];
        snprintf(t, sizeof(t), "%s %s", k < INSPECT_AX_IMPACT ? role_name(role) : k == POS_ROWS - 1 ? "End" : "Start",
                 unit);
        lv_obj_t *r = hmi_box(tab, LV_FLEX_FLOW_ROW, 8);
        lv_obj_set_size(r, LV_PCT(100), POS_ROW_H);
        lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        hmi_divider_top(r);
        s_t.pos_row[k] = r;
        s_t.pos_name[k] = hmi_label(r, t, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_set_width(s_t.pos_name[k], COL_NAME_W);
        s_t.pt_val[k] = pos_cell(r, "", HMI_FS_TEXT + 1, HMI_REGULAR, HMI_TEXT);
        s_t.cur_val[k] = pos_cell(r, "", HMI_FS_TEXT + 1, HMI_REGULAR, HMI_TEXT);
        lv_obj_t *d = hmi_box(r, LV_FLEX_FLOW_ROW, 5);
        lv_obj_set_width(d, 0);
        lv_obj_set_flex_grow(d, 1);
        lv_obj_set_flex_align(d, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        s_t.diff_icon[k] = hmi_icon(d, HMI_ICON_CHECK, 14, HMI_SUCCESS);
        s_t.diff_val[k] = hmi_label(d, "", HMI_FS_TEXT + 1, HMI_REGULAR, HMI_SUCCESS);
    }

    hmi_spacer(c);
    s_t.message = hmi_label(c, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_t.message, LV_PCT(100));
    lv_label_set_long_mode(s_t.message, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.message, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));

    lv_obj_t *row = hmi_box(c, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_t *teach = hmi_filled_button(row, HMI_BTN_H, HMI_ACCENT, 6);
    lv_obj_set_width(teach, 0);
    lv_obj_set_flex_grow(teach, 1);
    hmi_label(teach, "Teach", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(teach, teach_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *go = small_button(row, "Go to", goto_cb, (void *)(intptr_t)false);
    lv_obj_set_style_pad_column(go, 6, 0);
    lv_obj_move_to_index(hmi_icon(go, HMI_ICON_ARROW_RIGHT, 16, HMI_TEXT), 0);
    s_t.to_start = small_button(row, "To Start", goto_cb, (void *)(intptr_t)true);

    /* Step jog of the three axes; Step picks the step and the speed (shared with the Manual page) */
    row = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_t *step = hmi_control(row, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(step, 1);
    lv_obj_set_flex_flow(step, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(step, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(step, 0, 0);
    hmi_label(step, "Step", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    s_t.step_val = hmi_label(step, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_ACCENT);
    lv_obj_add_event_cb(step, jog_step_cb, LV_EVENT_CLICKED, NULL);
    static const char *const keys[INSPECT_AX_COUNT] = {"X", "A", "I"};
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        for (int d = 0; d < 2; d++) {
            lv_obj_t *j = hmi_control(row, 0, HMI_BTN_H);
            lv_obj_set_flex_grow(j, 1);
            char t[16];
            snprintf(t, sizeof(t), d ? "%s+" : "%s\xE2\x88\x92", keys[role]);
            hmi_label(j, t, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
            lv_obj_add_event_cb(j, jog_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(role * 2 + d));
        }
    }
}

/* ---- Update ---- */

static void update(void)
{
    if (s_t.detail == NULL) {
        return;
    }
    inspect_view(&s_v);
    ecat_axes_read(&s_ax);
    const bool ready = s_sel == READY;
    const bool have = have_point();
    const inspect_point_t *p = have ? &s_r.pt[s_sel] : NULL;
    const double upmm = impact_upmm();
    inspect_machine_t m;
    inspect_machine_get(&m);
    char t[64];
    if (ready) {
        snprintf(t, sizeof(t), "Ready");
    } else if (have) {
        snprintf(t, sizeof(t), "P%d \xC2\xB7 %s%s", s_sel + 1, p->name, p->enabled ? "" : " (off)");
    } else {
        snprintf(t, sizeof(t), "No point selected");
    }
    hmi_set_text(s_t.sel_title, t);
    for (int k = 0; k < 3; k++) {
        hmi_show(s_t.point_btn[k], !ready);
    }
    hmi_show(s_t.side_btn, ready);
    hmi_show(s_t.speed_btn, ready);
    hmi_show(s_t.timers_btn, ready);
    hmi_set_text(s_t.side_label, m.impact_dir < 0 ? "Presses with I\xE2\x88\x92" : "Presses with I+");
    hmi_show(s_t.to_start, !ready);
    hmi_show(s_t.pos_row[POS_ROWS - 1], !ready); /* End: a point only */
    hmi_set_text(s_t.col_head, ready ? "Ready" : "Taught");

    /* Ready: X and A of the load position, Impact of the safe one */
    const int32_t ready_pos[INSPECT_AX_COUNT] = {m.load_pos[0], m.load_pos[1], m.safe_impact};
    for (int k = 0; k < POS_ROWS; k++) {
        const int role = k < INSPECT_AX_IMPACT ? k : INSPECT_AX_IMPACT;
        const bool end = k == POS_ROWS - 1;
        if (k == INSPECT_AX_IMPACT) {
            double upp;
            const char *unit;
            inspect_axis_scale(role, &upp, &unit);
            snprintf(t, sizeof(t), "%s %s", ready ? "Impact" : "Start", unit);
            hmi_set_text(s_t.pos_name[k], t);
        }
        const bool known = ready ? !end : have && (!end || upmm != 0.0);
        const int32_t want = ready  ? ready_pos[role]
                             : have ? p->pos[role] + (end ? (int32_t)lround((double)p->press.stroke_mm * upmm) : 0)
                                    : 0;
        if (known) {
            fmt_pos(role, want, t, sizeof(t));
        } else {
            snprintf(t, sizeof(t), "\xE2\x80\x94");
        }
        hmi_set_text(s_t.pt_val[k], t);
        if (s_v.ax[role].present) {
            fmt_pos(role, s_v.ax[role].pos, t, sizeof(t));
        } else {
            snprintf(t, sizeof(t), "\xE2\x80\x94");
        }
        hmi_set_text(s_t.cur_val[k], t);
        /* Now minus taught: green with a tick on it, amber with a warning off it */
        const bool diff = known && s_v.ax[role].present;
        const bool at = diff && near_pos(role, s_v.ax[role].pos, want);
        if (diff) {
            double upp;
            const char *unit;
            inspect_axis_scale(role, &upp, &unit);
            const double dv = ((double)s_v.ax[role].pos - want) / upp;
            snprintf(t, sizeof(t), fabs(dv) < 0.0005 ? "0.000" : "%+.3f", dv);
        } else {
            snprintf(t, sizeof(t), "\xE2\x80\x94");
        }
        hmi_set_text(s_t.diff_val[k], t);
        const uint8_t state = !diff ? 3 : at ? 1 : 2;
        if (state != s_t.diff_state[k]) {
            s_t.diff_state[k] = state;
            const uint32_t color = state == 1 ? HMI_SUCCESS : state == 2 ? HMI_CAUTION : HMI_TEXT_3;
            lv_obj_set_style_text_color(s_t.diff_val[k], HMI_C(color), 0);
            hmi_show(s_t.diff_icon[k], state != 3);
            if (state != 3) {
                hmi_icon_set(s_t.diff_icon[k],
                             state == 1 ? (hmi_icon_t)(HMI_ICON_CHECK | HMI_ICON_FILLED) : HMI_ICON_WARNING);
                hmi_icon_set_color(s_t.diff_icon[k], color);
            }
        }
    }
    if (ready) {
        char names[48];
        const int n = behind_ready(&m, names, sizeof(names));
        if (n == 0) {
            snprintf(t, sizeof(t), "Watch in and out here");
        } else if (n == s_r.n_points) {
            snprintf(t, sizeof(t), "Behind Ready: all");
        } else {
            snprintf(t, sizeof(t), "Behind Ready: %s", names);
        }
        lv_obj_set_style_text_color(s_t.stroke, HMI_C(n ? HMI_CRITICAL : HMI_TEXT_2), 0);
    } else if (!have) {
        t[0] = '\0';
    } else {
        const int n = p->press.n_zones;
        int set = 0;
        for (int i = 0; i < n; i++) {
            set += inspect_zone_set(&p->press.zone[i]);
        }
        if (set == n) {
            snprintf(t, sizeof(t), "Press %.3f mm, %d zones", (double)p->press.stroke_mm, n);
        } else if (set == 0) {
            snprintf(t, sizeof(t), "Limits not set");
        } else {
            snprintf(t, sizeof(t), "Limits: %d of %d zones", set, n);
        }
        lv_obj_set_style_text_color(s_t.stroke, HMI_C(set == n ? HMI_TEXT_2 : HMI_CRITICAL), 0);
    }
    hmi_set_text(s_t.stroke, t);

    /* Live force: green once it reaches the selected point's Contact force */
    loadcell_status_t lc;
    loadcell_status(&lc);
    uint32_t fc = HMI_TEXT;
    if (s_v.force_ok) {
        snprintf(t, sizeof(t), "%.1f gf", (double)s_v.force_gf);
        fc = have && s_v.force_gf >= p->press.contact_gf ? HMI_SUCCESS : HMI_TEXT;
    } else {
        snprintf(t, sizeof(t), "\xE2\x80\x94");
    }
    hmi_set_text(s_t.force_val, t);
    hmi_set_text(s_t.force_name, lc.taring ? "Taring" : "Force");
    if (fc != s_t.force_color) {
        s_t.force_color = fc;
        lv_obj_set_style_text_color(s_t.force_val, HMI_C(fc), 0);
    }
    jog_step_show();

    const bool held = s_v.seq.clamp || s_v.seq.fix;
    if (held != s_t.hold_shown) {
        s_t.hold_shown = held;
        hmi_switch_set(s_t.hold_sw, held);
    }
    limits_show();
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    inspect_recipe_get(&s_r);
    if (recipe_sig() != s_t.list_sig) { /* changed from the console or by a recipe switch */
        build_list();
    }
    update();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_t.poll) {
        lv_timer_delete(s_t.poll);
    }
    if (s_edit_ov) {
        lv_obj_delete(s_edit_ov);
        s_edit_ov = NULL;
    }
    if (s_teach_ov) {
        lv_obj_delete(s_teach_ov);
        s_teach_ov = NULL;
    }
    limits_close_cb(NULL);
    speed_close_cb(NULL);
    memset(&s_t, 0, sizeof(s_t));
}

void hmi_teach_create(lv_obj_t *root)
{
    memset(&s_t, 0, sizeof(s_t));
    lv_obj_t *head = hmi_page_header(root, "Teaching", "", HMI_TEXT_2);
    s_t.caption = lv_obj_get_child(head, 1);
    /* Hold watch: a ToggleSwitch with its label, the whole of it a touch target */
    lv_obj_t *hold = hmi_box(head, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_height(hold, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(hold, 10, 0);
    lv_obj_set_style_radius(hold, 6, 0);
    lv_obj_set_flex_align(hold, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_clickable(hold, true);
    lv_obj_set_style_bg_color(hold, HMI_C(HMI_SUBTLE), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(hold, LV_OPA_COVER, LV_STATE_PRESSED);
    hmi_label(hold, "Hold watch", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    s_t.hold_sw = hmi_switch(hold, false);
    lv_obj_add_event_cb(hold, hold_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *add = hmi_control(head, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(add, 12, 0);
    lv_obj_set_style_pad_column(add, 6, 0);
    hmi_icon(add, HMI_ICON_PLUS, 16, HMI_TEXT);
    hmi_label(add, "Add point", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(add, add_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *body = hmi_box(root, LV_FLEX_FLOW_ROW, 12);
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);
    s_t.root = body;
    lv_obj_add_event_cb(body, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *left = hmi_box(body, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(left, LEFT_W, LV_PCT(100));
    build_left(left);

    lv_obj_t *right = hmi_box(body, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_height(right, LV_PCT(100));
    lv_obj_set_flex_grow(right, 1);
    build_right(right);

    build_list();
    update();
    s_t.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
