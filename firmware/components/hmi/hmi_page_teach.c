/*
 * Teaching for the watch button machine: the measuring points of the active recipe
 * (components/inspect, inspect_recipe.h). Replaces the per-axis-group teach points of the
 * EthercatHMI Teaching view.
 *
 * 4" layout (user, 2026-11-26: bare hands, 64 px buttons). Header: recipe and point count, Add (at
 * the current axis positions, after the selected point). Left: the points in measuring order
 * (number, name, in the cycle or not). Right: the selected point's X, A, Impact Start and Impact
 * End (Start + press distance) next to the current positions; Teach (asks Start or End), Go to (Impact to safe, then X and A) and To Start (also Impact, to the standby just before
 * Start), and step-jog buttons for X, A and Impact with the step and speed of the Jog page. Press
 * opens the press settings, Limits the force range at the three check positions; Edit holds rename,
 * in the cycle, order and delete.
 *
 * Teaching a point (user, 2026-11-26): Start = X, A and Impact with the probe just touching the
 * button. How far the cycle presses from there is a setting in mm (Press, 2026-12-04); teaching End
 * sets that distance from where Impact stands (X and A must still stand on the point).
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

#define POLL_MS       150
#define LEFT_W        230
#define ROW_H         52
#define COL_NO_W      30
#define COL_POS_W     110
#define POS_ROW_H     26
#define POS_ROWS      4 /* X, A, Start, End */
#define TITLE_BTN_H   36
#define ACCENT_10_OPA 26

static int s_sel; /* kept while the firmware runs */

static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax;

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_obj_t *list;
    lv_obj_t *caption; /* header: recipe and point count */
    lv_obj_t *message;
    lv_obj_t *sel_title;
    lv_obj_t *pt_val[POS_ROWS];
    lv_obj_t *cur_val[POS_ROWS];
    lv_obj_t *stroke;
    lv_obj_t *detail;
    lv_timer_t *poll;
    uint32_t list_sig; /* rebuild the rows when the recipe changes */
} s_t;

/* Press settings dialog */
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[8];
} s_d;

/* Force limits dialog: position, min and max of each check, and what the last press measured */
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[INSPECT_CHECKS][3];
    lv_obj_t *last[INSPECT_CHECKS];
    lv_obj_t *note;
} s_l;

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

/* ---- Actions ---- */

static void select_point(int i)
{
    s_sel = i;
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

static void teach_do(int what)
{
    if (s_sel >= s_r.n_points || !editable()) {
        return;
    }
    inspect_point_t *p = &s_r.pt[s_sel];
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (!s_v.ax[role].present || !s_v.ax[role].homed) {
            char t[64];
            snprintf(t, sizeof(t), "%s (%s) is not homed: nothing taught.", role_name(role), s_v.ax[role].name);
            message(t, true);
            return;
        }
    }
    const int32_t now = s_v.ax[INSPECT_AX_IMPACT].pos;
    if (what == TEACH_START) {
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            p->pos[role] = s_v.ax[role].pos;
        }
        save();
        message("Start taught (X, A, Impact).", false);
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
    lv_obj_t *b = hmi_control(row, 0, 112);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(b, 10, 0);
    lv_obj_set_style_pad_row(b, 4, 0);
    hmi_label(b, title, HMI_FS_LARGE, HMI_SEMIBOLD, HMI_ACCENT);
    lv_obj_t *c = hmi_label(b, caption, HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(c, LV_PCT(100));
    lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)what);
}

static void teach_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel >= s_r.n_points || s_teach_ov) {
        return;
    }
    s_teach_ov = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_teach_ov);
    lv_obj_set_size(s_teach_ov, LV_PCT(100), LV_PCT(100));
    lv_obj_set_scrollable(s_teach_ov, false);
    lv_obj_set_clickable(s_teach_ov, true);
    lv_obj_set_style_bg_color(s_teach_ov, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_teach_ov, LV_OPA_30, 0);
    lv_obj_t *card = hmi_card(s_teach_ov, 16, 20, 10);
    lv_obj_set_width(card, 640);
    lv_obj_center(card);
    char t[48];
    snprintf(t, sizeof(t), "Teach P%d \xC2\xB7 %s", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    teach_option(row, "Start", "X, A and Impact.\nProbe just touching the button.", TEACH_START);
    teach_option(row, "End", "Press distance: from Start\nto where Impact is now.", TEACH_END);
    row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_style_pad_top(row, 4, 0);
    hmi_spacer(row);
    lv_obj_t *b = hmi_control(row, 190, HMI_TOUCH_H);
    hmi_label(b, "Cancel", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)TEACH_CANCEL);
}

static void run_goto(bool standby)
{
    if (s_sel >= s_r.n_points) {
        return;
    }
    const inspect_request_t rq = {.run = INSPECT_RUN_GOTO, .point = (int8_t)s_sel, .standby = standby};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    char t[128];
    if (err != INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), *why ? ": " : "", why);
        message(t, true);
    } else {
        snprintf(t, sizeof(t), standby ? "Impact to safe, X/A to P%d, Impact to just before Start..."
                                       : "Impact to safe, then X/A to P%d...", s_sel + 1);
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
    if (!editable() || s_sel >= s_r.n_points || to < 0 || to >= s_r.n_points) {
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
    if (!editable() || s_sel >= s_r.n_points) {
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
    if (text == NULL || s_sel >= s_r.n_points || !editable()) {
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
    if (s_sel < s_r.n_points) {
        hmi_text_input("Point name", "Up to 15 characters, e.g. HOME or BACK", s_r.pt[s_sel].name, false, 1,
                       INSPECT_NAME_LEN - 1, rename_done_cb, NULL);
    }
}

static void delete_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok || s_sel >= s_r.n_points || !editable()) {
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
    if (s_sel >= s_r.n_points) {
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
        snprintf(t, sizeof(t), "Switch the servo of %s on first (Jog view or Home).", x->name);
        message(t, true);
        return;
    }
    hmi_scale_t sc;
    hmi_axis_scale(x->name, x->units_per_rev, &sc);
    (void)hmi_axis_cmd(i, x->name, x->units_per_rev, ECAT_AXIS_MOVE_REL, 0, hmi_from_pos(&sc, dir * hmi_manual_step()),
                       hmi_manual_speed_rpm(x->name));
}

/* ---- Press settings dialog ---- */

typedef struct {
    const char *name;
    const char *unit;
    int decimals;
    double min, max;
} field_t;

#define N_FIELDS 8
#define F_MODE   2 /* tap toggles */
#define F_DELAY  3

static const field_t s_fields[N_FIELDS] = {
    {"Press distance", "mm", 3, 0.01, INSPECT_STROKE_MM_MAX},
    {"Press speed", "mm/s", 2, INSPECT_SPEED_MM_S_MIN, INSPECT_SPEED_MM_S_MAX},
    {"Force read", "", 0, 0, 1},
    {"Delay at a stop", "ms", 0, 0, INSPECT_DWELL_MS_MAX},
    {"Contact force", "gf", 1, 0.5, INSPECT_FORCE_GF_MAX},
    {"Limit force", "gf", 1, 1, INSPECT_FORCE_GF_MAX},
    {"Dwell at End", "ms", 0, 0, INSPECT_DWELL_MS_MAX},
    {"Presses", "", 0, 1, INSPECT_REPEAT_MAX},
};

static double field_get(const inspect_press_t *q, int f)
{
    switch (f) {
    case 0: return q->stroke_mm;
    case 1: return q->press_mm_s;
    case F_MODE: return q->stop;
    case F_DELAY: return q->stop_ms;
    case 4: return q->contact_gf;
    case 5: return q->limit_gf;
    case 6: return q->dwell_ms;
    default: return q->repeat;
    }
}

static void field_set(inspect_press_t *q, int f, double v)
{
    switch (f) {
    case 0: q->stroke_mm = (float)v; break;
    case 1: q->press_mm_s = (float)v; break;
    case F_MODE: q->stop = v != 0; break;
    case F_DELAY: q->stop_ms = (uint16_t)lround(v); break;
    case 4: q->contact_gf = (float)v; break;
    case 5: q->limit_gf = (float)v; break;
    case 6: q->dwell_ms = (uint16_t)lround(v); break;
    default: q->repeat = (uint8_t)lround(v); break;
    }
}

static void dialog_show(void)
{
    if (s_d.ov == NULL || s_sel >= s_r.n_points) {
        return;
    }
    for (int f = 0; f < N_FIELDS; f++) {
        char t[32];
        snprintf(t, sizeof(t), "%.*f %s", s_fields[f].decimals, field_get(&s_r.pt[s_sel].press, f), s_fields[f].unit);
        hmi_set_text(s_d.val[f], f != F_MODE ? t : s_r.pt[s_sel].press.stop ? "With stops" : "Moving");
    }
    /* The delay only counts with stops */
    lv_obj_set_style_text_color(s_d.val[F_DELAY], HMI_C(s_r.pt[s_sel].press.stop ? HMI_TEXT : HMI_TEXT_OFF), 0);
}

static void field_done_cb(double value, void *user)
{
    const int f = (int)(intptr_t)user;
    if (s_sel >= s_r.n_points || !editable()) {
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
    if (f == F_MODE && s_sel < s_r.n_points) {
        field_done_cb(!s_r.pt[s_sel].press.stop, (void *)(intptr_t)f);
    } else if (s_sel < s_r.n_points) {
        hmi_keypad(s_fields[f].name, s_fields[f].unit, field_get(&s_r.pt[s_sel].press, f), s_fields[f].min,
                   s_fields[f].max, s_fields[f].decimals, field_done_cb, (void *)(intptr_t)f);
    }
}

static void copy_all_confirm_cb(bool ok, void *user)
{
    if (!ok || s_sel >= s_r.n_points || !editable()) {
        return;
    }
    const bool limits = user != NULL;
    for (int i = 0; i < s_r.n_points; i++) {
        inspect_press_t q = s_r.pt[limits ? i : s_sel].press; /* each button keeps the other half */
        memcpy(q.chk, s_r.pt[limits ? s_sel : i].press.chk, sizeof(q.chk));
        s_r.pt[i].press = q;
    }
    save();
    message(limits ? "Force limits copied to every point." : "Press settings copied to every point.", false);
    update();
}

static void copy_all_cb(lv_event_t *e)
{
    void *limits = lv_event_get_user_data(e);
    hmi_confirm("Copy to every point?",
                limits ? "All points take the check positions and force limits of this point. This is saved at once."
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

static void press_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel >= s_r.n_points) {
        return;
    }
    s_d.ov = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_d.ov);
    lv_obj_set_size(s_d.ov, LV_PCT(100), LV_PCT(100));
    lv_obj_set_scrollable(s_d.ov, false);
    lv_obj_set_clickable(s_d.ov, true);
    lv_obj_set_style_bg_color(s_d.ov, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_d.ov, LV_OPA_30, 0);

    lv_obj_t *card = hmi_card(s_d.ov, 10, 16, 6);
    lv_obj_set_width(card, 770);
    lv_obj_center(card);
    char t[48];
    snprintf(t, sizeof(t), "P%d %s \xC2\xB7 press", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);

    static const int32_t cols[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
    static const int32_t rows[] = {LV_GRID_CONTENT, LV_GRID_CONTENT, LV_GRID_TEMPLATE_LAST};
    lv_obj_t *grid = hmi_box(card, -1, 0);
    lv_obj_set_size(grid, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_layout(grid, LV_LAYOUT_GRID);
    lv_obj_set_grid_dsc_array(grid, cols, rows);
    lv_obj_set_style_pad_row(grid, 4, 0);
    lv_obj_set_style_pad_column(grid, 12, 0);
    for (int f = 0; f < N_FIELDS; f++) {
        lv_obj_t *cell = hmi_box(grid, LV_FLEX_FLOW_COLUMN, 2);
        lv_obj_set_grid_cell(cell, LV_GRID_ALIGN_STRETCH, f % 4, 1, LV_GRID_ALIGN_START, f / 4, 1);
        hmi_label(cell, s_fields[f].name, HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_t *box = hmi_control(cell, LV_PCT(100), HMI_TOUCH_H);
        lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_hor(box, 12, 0);
        s_d.val[f] = hmi_label(box, "", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
        hmi_field_style(box, s_d.val[f], HMI_FIELD_EDIT);
        lv_obj_add_event_cb(box, field_cb, LV_EVENT_CLICKED, (void *)(intptr_t)f);
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char note_t[160];
    snprintf(note_t, sizeof(note_t),
             "Impact goes from %.2f mm before Start to the press distance past it. Forces are read in "
             "passing (Moving) or after the delay (With stops).", (double)m.approach_mm);
    lv_obj_t *note = hmi_label(card, note_t, HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_style_pad_top(row, 4, 0);
    lv_obj_t *b = hmi_control(row, LV_SIZE_CONTENT, HMI_TOUCH_H);
    lv_obj_set_style_pad_hor(b, 16, 0);
    hmi_label(b, "Copy to every point", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_all_cb, LV_EVENT_CLICKED, NULL);
    hmi_spacer(row);
    b = hmi_filled_button(row, HMI_TOUCH_H, HMI_ACCENT, 4);
    lv_obj_set_width(b, 170);
    hmi_label(b, "Close", HMI_FS_BODY, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, dialog_close_cb, LV_EVENT_CLICKED, NULL);
    dialog_show();
}

/* ---- Force limits dialog ---- */

static const field_t s_lim_fields[3] = {
    {"position from Start", "mm", 3, 0, INSPECT_STROKE_MM_MAX},
    {"min force (0 = none)", "gf", 1, 0, INSPECT_FORCE_GF_MAX},
    {"max force (0 = not judged)", "gf", 1, 0, INSPECT_FORCE_GF_MAX},
};

static float *lim_value(int i, int f)
{
    inspect_check_t *c = &s_r.pt[s_sel].press.chk[i];
    return f == 0 ? &c->at_mm : f == 1 ? &c->min_gf : &c->max_gf;
}

static void limits_show(void)
{
    if (s_l.ov == NULL || s_sel >= s_r.n_points) {
        return;
    }
    const inspect_result_t *res = &s_v.seq.res[s_sel];
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        char t[32];
        const bool set = inspect_check_set(&s_r.pt[s_sel].press.chk[i]);
        for (int f = 0; f < 3; f++) {
            const double v = *lim_value(i, f);
            snprintf(t, sizeof(t), "%.*f", s_lim_fields[f].decimals, v);
            hmi_set_text(s_l.val[i][f], f > 0 && !(v > 0.0) && !(f == 1 && set) ? "\xE2\x80\x94" : t);
        }
        const bool have = res->verdict != INSPECT_V_NONE && (res->chk_have & (1u << i));
        snprintf(t, sizeof(t), "%.1f", (double)res->chk_gf[i]);
        hmi_set_text(s_l.last[i], have ? t : "\xE2\x80\x94");
        const uint32_t color = !have || !set ? HMI_TEXT_2 : res->chk_bad & (1u << i) ? HMI_CRITICAL : HMI_SUCCESS;
        lv_obj_set_style_text_color(s_l.last[i], HMI_C(color), 0);
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
    hmi_set_text(s_l.note, why ? why : "Positions count from Start. Last: the force of the last press.");
    lv_obj_set_style_text_color(s_l.note, HMI_C(why ? HMI_CRITICAL : HMI_TEXT_2), 0);
}

static void lim_done_cb(double value, void *user)
{
    const int v = (int)(intptr_t)user;
    if (s_sel >= s_r.n_points || !editable()) {
        return;
    }
    *lim_value(v / 3, v % 3) = (float)value;
    save();
    limits_show();
    update();
}

static void lim_cb(lv_event_t *e)
{
    const int v = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_sel < s_r.n_points) {
        const field_t *f = &s_lim_fields[v % 3];
        char t[64];
        snprintf(t, sizeof(t), "Check %d: %s", v / 3 + 1, f->name);
        hmi_keypad(t, f->unit, *lim_value(v / 3, v % 3), f->min, f->max, f->decimals, lim_done_cb, (void *)(intptr_t)v);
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

static void limits_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel >= s_r.n_points || s_l.ov) {
        return;
    }
    inspect_view(&s_v);
    s_l.ov = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_l.ov);
    lv_obj_set_size(s_l.ov, LV_PCT(100), LV_PCT(100));
    lv_obj_set_scrollable(s_l.ov, false);
    lv_obj_set_clickable(s_l.ov, true);
    lv_obj_set_style_bg_color(s_l.ov, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_l.ov, LV_OPA_30, 0);

    lv_obj_t *card = hmi_card(s_l.ov, 10, 16, 6);
    lv_obj_set_width(card, 770);
    lv_obj_center(card);
    char t[48];
    snprintf(t, sizeof(t), "P%d %s \xC2\xB7 force limits", s_sel + 1, s_r.pt[s_sel].name);
    hmi_label(card, t, HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);

    /* A header row, then a row per check: number, three fields, the force last measured */
    static const char *const heads[4] = {"Position, mm", "Min, gf", "Max, gf", "Last, gf"};
    for (int i = -1; i < INSPECT_CHECKS; i++) {
        lv_obj_t *r = hmi_box(card, LV_FLEX_FLOW_ROW, 12);
        lv_obj_set_width(r, LV_PCT(100));
        lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        snprintf(t, sizeof(t), "%d", i + 1);
        lv_obj_set_width(hmi_label(r, i < 0 ? "" : t, HMI_FS_LARGE, HMI_SEMIBOLD, HMI_TEXT), 24);
        for (int f = 0; f < 4; f++) {
            if (i < 0 || f == 3) {
                lv_obj_t *l = hmi_label(r, i < 0 ? heads[f] : "", i < 0 ? HMI_FS_SMALL : HMI_FS_LARGE,
                                        i < 0 ? HMI_REGULAR : HMI_SEMIBOLD, HMI_TEXT_2);
                lv_obj_set_width(l, 0);
                lv_obj_set_flex_grow(l, 1);
                lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
                lv_obj_set_style_pad_right(l, 12, 0);
                if (i >= 0) {
                    s_l.last[i] = l;
                }
                continue;
            }
            lv_obj_t *box = hmi_control(r, 0, HMI_TOUCH_H);
            lv_obj_set_flex_grow(box, 1);
            lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_hor(box, 12, 0);
            s_l.val[i][f] = hmi_label(box, "", HMI_FS_LARGE, HMI_REGULAR, HMI_TEXT);
            hmi_field_style(box, s_l.val[i][f], HMI_FIELD_EDIT);
            lv_obj_add_event_cb(box, lim_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(i * 3 + f));
        }
    }
    s_l.note = hmi_label(card, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_l.note, LV_PCT(100));

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_t *b = hmi_control(row, LV_SIZE_CONTENT, HMI_TOUCH_H);
    lv_obj_set_style_pad_hor(b, 16, 0);
    hmi_label(b, "Copy to every point", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_all_cb, LV_EVENT_CLICKED, (void *)(intptr_t)1);
    hmi_spacer(row);
    b = hmi_filled_button(row, HMI_TOUCH_H, HMI_ACCENT, 4);
    lv_obj_set_width(b, 170);
    hmi_label(b, "Close", HMI_FS_BODY, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, limits_close_cb, LV_EVENT_CLICKED, NULL);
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
    lv_obj_t *b = hmi_control(row, 0, HMI_TOUCH_H);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_BODY, HMI_REGULAR, enabled ? color : HMI_TEXT_OFF);
    if (enabled) {
        lv_obj_add_event_cb(b, edit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)act);
    }
}

static void edit_open_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel >= s_r.n_points || s_edit_ov) {
        return;
    }
    const inspect_point_t *p = &s_r.pt[s_sel];
    s_edit_ov = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_edit_ov);
    lv_obj_set_size(s_edit_ov, LV_PCT(100), LV_PCT(100));
    lv_obj_set_scrollable(s_edit_ov, false);
    lv_obj_set_clickable(s_edit_ov, true);
    lv_obj_set_style_bg_color(s_edit_ov, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_edit_ov, LV_OPA_30, 0);
    lv_obj_t *card = hmi_card(s_edit_ov, 16, 20, 10);
    lv_obj_set_width(card, 560);
    lv_obj_center(card);
    char t[48];
    snprintf(t, sizeof(t), "P%d \xC2\xB7 %s", s_sel + 1, p->name);
    hmi_label(card, t, HMI_FS_HEAD, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    edit_button(row, "Rename", EDIT_RENAME, HMI_TEXT, true);
    edit_button(row, p->enabled ? "Leave out of cycle" : "Put in the cycle", EDIT_ON, HMI_TEXT, true);
    row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    edit_button(row, "Move up", EDIT_UP, HMI_TEXT, s_sel > 0);
    edit_button(row, "Move down", EDIT_DOWN, HMI_TEXT, s_sel + 1 < s_r.n_points);
    row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_style_pad_top(row, 6, 0);
    edit_button(row, "Delete", EDIT_DELETE, HMI_CRITICAL, true);
    lv_obj_t *b = hmi_filled_button(row, HMI_TOUCH_H, HMI_ACCENT, 4);
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, "Close", HMI_FS_BODY, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, edit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)EDIT_CLOSE);
}

/* ---- Layout ---- */

static void build_list(void)
{
    if (s_t.list == NULL) {
        return;
    }
    inspect_recipe_get(&s_r);
    if (s_sel >= s_r.n_points) {
        s_sel = s_r.n_points ? s_r.n_points - 1 : 0;
    }
    s_t.list_sig = recipe_sig();
    lv_obj_clean(s_t.list);
    for (int i = 0; i < s_r.n_points; i++) {
        const inspect_point_t *p = &s_r.pt[i];
        const bool sel = i == s_sel;
        lv_obj_t *row = hmi_box(s_t.list, LV_FLEX_FLOW_ROW, 8);
        lv_obj_set_size(row, LV_PCT(100), ROW_H);
        lv_obj_set_clickable(row, true);
        lv_obj_set_style_pad_hor(row, 10, 0);
        lv_obj_set_style_radius(row, 6, 0);
        lv_obj_set_style_bg_color(row, sel ? lv_color_mix(HMI_C(HMI_ACCENT), HMI_C(HMI_WHITE), ACCENT_10_OPA)
                                           : HMI_C(HMI_WHITE), 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        if (i) {
            hmi_divider_top(row);
        }
        lv_obj_add_event_cb(row, row_clicked_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        const uint32_t fg = p->enabled ? HMI_TEXT : HMI_TEXT_OFF;
        char t[24];
        snprintf(t, sizeof(t), "%d", i + 1);
        lv_obj_t *no = hmi_label(row, t, HMI_FS_BODY, HMI_SEMIBOLD, sel ? HMI_ACCENT : fg);
        lv_obj_set_width(no, COL_NO_W);
        lv_obj_t *name = hmi_label(row, p->name, HMI_FS_BODY, sel ? HMI_SEMIBOLD : HMI_REGULAR, fg);
        lv_obj_set_width(name, 0);
        lv_obj_set_flex_grow(name, 1);
        lv_label_set_long_mode(name, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(name, lv_font_get_line_height(hmi_font(HMI_FS_BODY, HMI_REGULAR)));
        hmi_lamp_set(hmi_lamp(row), p->enabled, HMI_SUCCESS);
    }
    if (s_r.n_points == 0) {
        lv_obj_t *l = hmi_label(s_t.list, "No points yet. Jog X, A and Impact to the first button, then tap Add.",
                                HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_width(l, LV_PCT(100));
        lv_obj_set_style_pad_all(l, 8, 0);
    }
    char t[64];
    snprintf(t, sizeof(t), "%s \xC2\xB7 %u of %d points", s_r.name, s_r.n_points, INSPECT_MAX_POINTS);
    hmi_set_text(s_t.caption, t);
}

static lv_obj_t *small_button(lv_obj_t *row, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_TOUCH_H);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return b;
}

static void build_left(lv_obj_t *col)
{
    lv_obj_t *c = hmi_card(col, 6, 6, 0);
    lv_obj_set_size(c, LV_PCT(100), LV_PCT(100));
    s_t.list = hmi_box(c, LV_FLEX_FLOW_COLUMN, 0);
    hmi_scroll_area(s_t.list);
    lv_obj_set_width(s_t.list, LV_PCT(100));
    lv_obj_set_flex_grow(s_t.list, 1);
}

static lv_obj_t *pos_cell(lv_obj_t *row, const char *text, int px, hmi_weight_t wt, uint32_t color)
{
    lv_obj_t *l = hmi_label(row, text, px, wt, color);
    lv_obj_set_width(l, COL_POS_W);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
    return l;
}

static void build_right(lv_obj_t *col)
{
    lv_obj_t *c = hmi_card(col, 5, 12, 4);
    lv_obj_set_size(c, LV_PCT(100), LV_PCT(100));
    s_t.detail = c;

    /* Selected point (tap the name to rename), Press, Limits and Edit */
    lv_obj_t *head = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(head, LV_PCT(100));
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *name = hmi_box(head, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_clickable(name, true);
    lv_obj_set_width(name, 0);
    lv_obj_set_flex_grow(name, 1);
    lv_obj_set_height(name, TITLE_BTN_H);
    lv_obj_set_flex_align(name, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(name, rename_cb, LV_EVENT_CLICKED, NULL);
    s_t.sel_title = hmi_label(name, "", HMI_FS_LARGE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_t.sel_title, LV_PCT(100));
    lv_label_set_long_mode(s_t.sel_title, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.sel_title, lv_font_get_line_height(hmi_font(HMI_FS_LARGE, HMI_SEMIBOLD)));
    lv_obj_t *b = hmi_control(head, LV_SIZE_CONTENT, TITLE_BTN_H);
    lv_obj_set_style_pad_hor(b, 14, 0);
    hmi_label(b, "Press", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, press_cb, LV_EVENT_CLICKED, NULL);
    b = hmi_control(head, LV_SIZE_CONTENT, TITLE_BTN_H);
    lv_obj_set_style_pad_hor(b, 14, 0);
    hmi_label(b, "Limits", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, limits_cb, LV_EVENT_CLICKED, NULL);
    b = hmi_control(head, LV_SIZE_CONTENT, TITLE_BTN_H);
    lv_obj_set_style_pad_hor(b, 14, 0);
    hmi_label(b, "Edit", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, edit_open_cb, LV_EVENT_CLICKED, NULL);

    /* Point against the current positions (green when the axis stands on it) */
    lv_obj_t *h = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(h, LV_PCT(100));
    s_t.stroke = hmi_label(h, "", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_t.stroke, 0);
    lv_obj_set_flex_grow(s_t.stroke, 1);
    lv_label_set_long_mode(s_t.stroke, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.stroke, lv_font_get_line_height(hmi_font(HMI_FS_TINY, HMI_REGULAR)));
    pos_cell(h, "Point", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
    pos_cell(h, "Now", HMI_FS_TINY, HMI_REGULAR, HMI_TEXT_2);
    for (int k = 0; k < POS_ROWS; k++) {
        const int role = k < INSPECT_AX_IMPACT ? k : INSPECT_AX_IMPACT;
        double upp;
        const char *unit;
        inspect_axis_scale(role, &upp, &unit);
        char t[24];
        snprintf(t, sizeof(t), "%s %s", k < INSPECT_AX_IMPACT ? role_name(role) : k == POS_ROWS - 1 ? "End" : "Start",
                 unit);
        lv_obj_t *r = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
        lv_obj_set_size(r, LV_PCT(100), POS_ROW_H);
        lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        hmi_divider_top(r);
        lv_obj_set_flex_grow(hmi_label(r, t, HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT), 1);
        s_t.pt_val[k] = pos_cell(r, "", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
        s_t.cur_val[k] = pos_cell(r, "", HMI_FS_BODY, HMI_REGULAR, HMI_CAUTION);
    }

    hmi_spacer(c);
    s_t.message = hmi_label(c, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_t.message, LV_PCT(100));
    lv_label_set_long_mode(s_t.message, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_t.message, lv_font_get_line_height(hmi_font(HMI_FS_SMALL, HMI_REGULAR)));

    lv_obj_t *row = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_t *teach = hmi_filled_button(row, HMI_TOUCH_H, HMI_ACCENT, 4);
    lv_obj_set_width(teach, 0);
    lv_obj_set_flex_grow(teach, 1);
    hmi_label(teach, "Teach", HMI_FS_BODY, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(teach, teach_cb, LV_EVENT_CLICKED, NULL);
    small_button(row, "Go to", goto_cb, (void *)(intptr_t)false);
    small_button(row, "To Start", goto_cb, (void *)(intptr_t)true);

    /* Step jog of the three axes, step and speed from the Jog page */
    row = hmi_box(c, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_width(row, LV_PCT(100));
    static const char *const keys[INSPECT_AX_COUNT] = {"X", "A", "I"};
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        for (int d = 0; d < 2; d++) {
            lv_obj_t *j = hmi_control(row, 0, HMI_TOUCH_H);
            lv_obj_set_flex_grow(j, 1);
            char t[16];
            snprintf(t, sizeof(t), d ? "%s+" : "%s\xE2\x88\x92", keys[role]);
            hmi_label(j, t, HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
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
    const bool have = s_sel < s_r.n_points;
    const inspect_point_t *p = have ? &s_r.pt[s_sel] : NULL;
    const double upmm = impact_upmm();
    char t[64];
    if (have) {
        snprintf(t, sizeof(t), "P%d \xC2\xB7 %s%s", s_sel + 1, p->name, p->enabled ? "" : " (off)");
    } else {
        snprintf(t, sizeof(t), "No point selected");
    }
    hmi_set_text(s_t.sel_title, t);
    for (int k = 0; k < POS_ROWS; k++) {
        const int role = k < INSPECT_AX_IMPACT ? k : INSPECT_AX_IMPACT;
        const bool end = k == POS_ROWS - 1;
        const int32_t want = !have ? 0 : p->pos[role] + (end ? (int32_t)lround((double)p->press.stroke_mm * upmm) : 0);
        if (have && (!end || upmm != 0.0)) {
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
        const bool at = have && s_v.ax[role].present && near_pos(role, s_v.ax[role].pos, want);
        lv_obj_set_style_text_color(s_t.cur_val[k], HMI_C(at ? HMI_SUCCESS : HMI_CAUTION), 0);
    }
    if (!have) {
        t[0] = '\0';
    } else {
        int set = 0;
        for (int i = 0; i < INSPECT_CHECKS; i++) {
            set += inspect_check_set(&p->press.chk[i]);
        }
        if (set == INSPECT_CHECKS) {
            snprintf(t, sizeof(t), "Press %.3f mm", (double)p->press.stroke_mm);
        } else {
            snprintf(t, sizeof(t), "Limits not set");
        }
        lv_obj_set_style_text_color(s_t.stroke, HMI_C(set == INSPECT_CHECKS ? HMI_TEXT_2 : HMI_CRITICAL), 0);
    }
    hmi_set_text(s_t.stroke, t);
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
    memset(&s_t, 0, sizeof(s_t));
}

void hmi_teach_create(lv_obj_t *root)
{
    memset(&s_t, 0, sizeof(s_t));
    lv_obj_t *head = hmi_page_header(root, "Teaching", "", HMI_TEXT_2);
    s_t.caption = lv_obj_get_child(head, 1);
    lv_obj_t *add = hmi_control(head, LV_SIZE_CONTENT, HMI_HEADER_H);
    lv_obj_set_style_pad_hor(add, 16, 0);
    lv_obj_set_style_pad_column(add, 8, 0);
    hmi_icon(add, HMI_ICON_PLUS, 22, HMI_TEXT);
    hmi_label(add, "Add point", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(add, add_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *body = hmi_box(root, LV_FLEX_FLOW_ROW, HMI_GAP);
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
