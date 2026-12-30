/*
 * Teach, the second page of MANUAL (user, 2026-12-27; mockup "5-manual-day-diem"): the points of the active
 * recipe (components/inspect, inspect_recipe.h), one after the other.
 *
 * Left: the phone picture with its 12 numbers (hmi_phone.c): green taught, grey not yet, the one being taught in
 * the accent colour; a tap selects one. Below how many are taught, and "Ready" and "Hold phone".
 *
 * Right, the selected point: its Y and X as saved beside where the axes stand (the three steps written out there
 * were taken off again: user, 2026-12-28). How a point is taught:
 *   1. Y to the place on the key (the jog buttons, hmi_jog.c);
 *   2. "Find contact" (INSPECT_RUN_TOUCH): X goes in slowly and stops by itself where the probe touches;
 *   3. "Save point n": Y and X as they stand become the point's place and Start; X goes back to Ready by itself
 *      (INSPECT_RUN_BACK) and the next point is selected.
 * "Save" takes X and Y as they stand, touching or not: "Find contact" is a help, not a condition (user, 2026-12-28;
 * until then only while touching, or with the servos off. The force may well fall below the contact force after "Find
 * contact"). Saved without contact is said. With the servos off nothing moves after it. "Go to point" moves Y to a taught
 * point with X at Ready; "Test" measures it once (hmi_point_details()); "Press settings" holds how it is pressed and
 * judged, with "More" for the rest. Before the machine is homed "Find contact" is "ORG".
 *
 * By numbers (user, 2026-12-29): a tap on Y or X under "Saved" opens the keypad; a point not taught yet asks for Y,
 * then X. Nothing moves and the point stays selected. X is where the probe touches the key: a run goes fast to
 * approach_mm before it, so an X that would take that fast move past the contact known so far is said in red before
 * it is saved (type_ask()). Ready and the Clears are not typed: they are taught where the axes stand.
 *
 * The 12 points of the phone frame keep their number: point i is on key i / 3. Adding, moving, naming and
 * deleting points are left to the console (insp add, mv, name, del). Along the phone the points lie in the order
 * of their numbers: one saved out of that order is said at once (a point taught on the wrong key).
 *
 * How far the cycle presses from the contact is a setting in mm (Press settings), Start the place where the probe
 * touches. The search and the slow way in before it are settings of the machine (Settings).
 *
 * Ready (user, 2026-12-05): one taught position of X and Y where the phone goes in and out. The
 * machine setup keeps it as the Impact safe position and the Y load position: homing ends there, every change of
 * point starts with X back at its X (only then Y moves), and a cycle ends there. It belongs to the machine, not
 * to a recipe. A point whose Start is not in front of Ready is named in red.
 *
 * Clear far and Clear near (user, 2026-12-07, 2026-12-14; inspect_recipe.h): two X positions
 * in front of Ready. Cycles back X off only to Clear far between points; a move chosen for it ("More" of the point it
 * leaves) only to Clear near. What a cycle would refuse about them is said in red.
 *
 * Speed (user, 2026-12-07): how fast X and Y move between the points, in % of each axis' Max speed (machine
 * setup rapid_pct). The press keeps each point's speed and the ramps stay those of Settings > Servo, so the
 * measurement does not change; only the tact time does.
 *
 * Every change is saved at once (inspect_recipe_put, machine store). While a cycle or homing runs the editing
 * buttons are refused.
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

#define POLL_MS     100
#define LEFT_W      HMI_S(231)
#define FIELD_H     HMI_S(40)   /* value boxes of the dialogs */
#define READY       (-1)        /* s_sel: Ready */
#define SEG_H       HMI_S(34)
#define JOG_H       HMI_S(46)
#define BIG_H       HMI_S(54)   /* Find contact, Save */
#define LOW_H       HMI_S(48)   /* the bottom row */
#define TYPE_H      HMI_S(32)   /* Y and X under "Saved": tap to type */
#define TEXT_PX     HMI_S(13)
#define AMBER       0xB06C00    /* X towards the phone */
#define STOP_ORANGE 0xEA580C
#define NONE        "\xE2\x80\x94"

static int s_sel; /* kept while the firmware runs; READY or a point */

static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;

/* Ready: X, Y, Clear far, Clear near */
#define N_POS 4
/* A point: Y, X */
#define N_PT 2

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    hmi_phone_t phone;
    lv_obj_t *count, *bar;
    lv_obj_t *hold_label, *ready_label;
    lv_obj_t *title, *prev, *next, *force;
    lv_obj_t *point_box, *ready_box; /* the middle of the card */
    lv_obj_t *pt_val[N_PT], *pt_now[N_PT]; /* pt_val: in a box to tap, for typing the number */
    lv_obj_t *pos_val[N_POS], *pos_now[N_POS];
    hmi_strip_t strip;
    lv_obj_t *jog[4];
    lv_obj_t *find, *find_label, *save, *save_label;
    lv_obj_t *low[3], *low_label[3]; /* Go to point, Test, Press settings; Ready: Go to Ready, Back-off, Speed */
    int8_t looks;    /* what the buttons show, to draw them only on a change; -1 not drawn yet */
} s_t;

/* Press settings dialog */
static struct {
    lv_obj_t *ov;
    lv_obj_t *title;
    int8_t mode;       /* the method its fields are of */
    lv_obj_t *val[12]; /* N_FIELDS; NULL: not shown in this method */
    lv_obj_t *key;     /* Volume / Power and Function / Not judged (Click only), else NULL */
} s_d;

/* Speed dialog (Ready): X, Y (and A) between the points, in % of Max speed */
static struct {
    lv_obj_t *ov;
    lv_obj_t *val[INSPECT_AX_COUNT];
    lv_obj_t *real[INSPECT_AX_COUNT];
} s_sp;

static lv_obj_t *s_edit_ov;  /* More */
static lv_obj_t *s_teach_ov; /* Back-off */

/* A place being typed (type_cb): the point, and Y, A and X as they will be saved */
static struct {
    int8_t point;
    bool both; /* not taught yet: Y, then X */
    int32_t pos[INSPECT_AX_COUNT];
} s_ty;

static void update(void);

/* The axes in the order the user names them: X (Impact), Y, A */
static const uint8_t s_order[INSPECT_AX_COUNT] = {INSPECT_AX_IMPACT, INSPECT_AX_Y, INSPECT_AX_A};

/* ---- Helpers ---- */

/* The line above the jog buttons */
static void message(const char *text, bool error)
{
    if (s_t.root) {
        hmi_strip_say(&s_t.strip, text, error);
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
        message("The machine is running: press STOP first", true);
        return false;
    }
    return true;
}

static int taught_count(void)
{
    int n = 0;
    for (int i = 0; i < s_r.n_points; i++) {
        n += inspect_point_taught(&s_r.pt[i]);
    }
    return n;
}

static void fmt_pos(int role, int32_t units, char *out, size_t len)
{
    double upp;
    const char *unit;
    inspect_axis_scale(role, &upp, &unit);
    hmi_number(out, len, 3, (double)units / upp);
}

static bool save(void)
{
    const bool ok = inspect_recipe_put(&s_r) == ESP_OK;
    if (!ok) {
        message("Not saved: the settings memory is full", true);
    }
    inspect_recipe_get(&s_r); /* values as clamped */
    return ok;
}

static const char *role_name(int role)
{
    return inspect_axis_role_text(role);
}

/* What a run would refuse about point p; NULL: nothing */
static const char *point_problem(int p)
{
    inspect_machine_t m;
    inspect_machine_get(&m);
    return inspect_check(&s_r, &m, p, NULL);
}

/* The taught points must lie along Y in the order of their numbers. The first that does not, else -1 */
static int out_of_order(void)
{
    int first = -1, last = -1, prev = -1;
    for (int i = 0; i < s_r.n_points; i++) {
        if (inspect_point_taught(&s_r.pt[i])) {
            first = first < 0 ? i : first;
            last = i;
        }
    }
    if (first == last) {
        return -1;
    }
    const bool up = s_r.pt[last].pos[INSPECT_AX_Y] > s_r.pt[first].pos[INSPECT_AX_Y];
    for (int i = first; i <= last; i++) {
        if (!inspect_point_taught(&s_r.pt[i])) {
            continue;
        }
        if (prev >= 0) {
            const int64_t d = (int64_t)s_r.pt[i].pos[INSPECT_AX_Y] - s_r.pt[prev].pos[INSPECT_AX_Y];
            if (up ? d <= 0 : d >= 0) {
                return i;
            }
        }
        prev = i;
    }
    return -1;
}

/* The points whose Start is not in front of Impact position `from` ("1, 3" in `out`); how many. */
static int points_behind(const inspect_machine_t *m, int32_t from, char *out, size_t len)
{
    int n = 0;
    size_t used = 0;
    out[0] = '\0';
    for (int i = 0; i < s_r.n_points; i++) {
        if (!inspect_point_taught(&s_r.pt[i]) || inspect_impact_past(m, from, s_r.pt[i].pos[INSPECT_AX_IMPACT])) {
            continue; /* one not taught yet says so itself */
        }
        if (used < len) {
            used += (size_t)snprintf(out + used, len - used, "%s%d", n ? ", " : "", i + 1);
        }
        n++;
    }
    return n;
}

/* The points whose Start is not in front of Ready */
static int behind_ready(const inspect_machine_t *m, char *out, size_t len)
{
    return points_behind(m, m->safe_impact, out, len);
}

/* Clear far taught, and the points whose Start is not in front of it; how many. */
static int behind_clear(const inspect_machine_t *m, char *out, size_t len)
{
    out[0] = '\0';
    return m->use_clear ? points_behind(m, m->clear_impact, out, len) : 0;
}

/* Clear far or near taught behind Ready, or Clear near behind Clear far (one of them taught again
 * since): a cycle refuses that. NULL if neither. */
static const char *clear_problem(const inspect_machine_t *m)
{
    if (m->use_clear && inspect_impact_past(m, m->clear_impact, m->safe_impact)) {
        return "Clear far is behind Ready";
    }
    if (m->use_near && inspect_impact_past(m, m->near_impact, m->safe_impact)) {
        return "Clear near is behind Ready";
    }
    if (m->use_near && m->use_clear && inspect_impact_past(m, m->near_impact, m->clear_impact)) {
        return "Clear near is behind Clear far";
    }
    return NULL;
}

/* A Clear less than 1 mm behind the standby of a point it serves ("Clear near is too close to point 2" in
 * `out`): a cycle refuses that. */
static bool clear_too_close(const inspect_machine_t *m, char *out, size_t len)
{
    double upp;
    const char *unit;
    int bad = -1;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    const char *why = inspect_clear_check(&s_r, m, strcmp(unit, "mm") == 0 ? upp : 0.0, -1, &bad);
    if (why == NULL || bad < 0) {
        return false;
    }
    snprintf(out, len, "%s is too close to point %d", strncmp(why, "Clear far", 9) == 0 ? "Clear far" : "Clear near", bad + 1);
    return true;
}

/* After Ready, a Clear or the press direction changed: `done` if no point is left behind Ready or
 * Clear far and the Clears are fine, else what is wrong, after `prefix`. */
static void ready_message(const char *done, const char *prefix)
{
    inspect_machine_t m;
    inspect_machine_get(&m);
    char names[48], t[200];
    const char *bad = clear_problem(&m);
    if (behind_ready(&m, names, sizeof(names)) > 0) {
        snprintf(t, sizeof(t), "%sPoint %s is behind Ready: teach again", prefix, names);
    } else if (bad) {
        snprintf(t, sizeof(t), "%s%s: teach again", prefix, bad);
    } else if (behind_clear(&m, names, sizeof(names)) > 0) {
        snprintf(t, sizeof(t), "%sPoint %s is behind Clear far: teach again", prefix, names);
    } else if (clear_too_close(&m, names, sizeof(names))) {
        snprintf(t, sizeof(t), "%s%s: teach again", prefix, names);
    } else {
        message(done, false);
        return;
    }
    message(t, true);
}

/* ---- Which point ---- */

static void select_point(int i)
{
    s_sel = i;
    s_t.looks = -1;
    message("", false);
    if (s_sel == READY) {
        ready_message("", "");
    } else if (have_point() && inspect_point_taught(&s_r.pt[s_sel])) { /* say at once what a run would refuse */
        const char *why = point_problem(s_sel);
        if (why == NULL && s_r.pt[s_sel].near_next && !inspect_near_valid(&s_r, s_sel)) {
            why = "Y changed: choose Clear near again in Press settings › More";
        }
        if (why) {
            message(why, true);
        }
    }
    update();
}

static void phone_tap_cb(int point, void *user)
{
    (void)user;
    if (point < s_r.n_points) {
        hmi_jog_release();
        select_point(point);
    }
}

static void prev_next_cb(lv_event_t *e)
{
    const int dir = (int)(intptr_t)lv_event_get_user_data(e);
    const int n = s_r.n_points;
    if (n > 0) {
        select_point(s_sel == READY ? (dir > 0 ? 0 : n - 1) : (s_sel + dir + n) % n);
    }
}

static void ready_view_cb(lv_event_t *e)
{
    (void)e;
    select_point(READY); /* back to a point: its number on the picture, or the arrows of the title */
}

/* ---- Teaching a point ---- */

static bool all_homed(void)
{
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (s_v.ax[role].fitted && (!s_v.ax[role].present || !s_v.ax[role].homed)) {
            return false;
        }
    }
    return true;
}

/* Every servo off (and no fault): the axes are moved by hand, their positions still count */
static bool by_hand(void)
{
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (s_v.ax[role].fitted && (!s_v.ax[role].present || s_v.ax[role].enabled || s_v.ax[role].fault)) {
            return false;
        }
    }
    return true;
}

/* all_homed(), and says so if not */
static bool homed_or_say(void)
{
    if (!all_homed()) {
        message("The machine is not homed: press ORG first", true);
        return false;
    }
    return true;
}

/* Start a run of the selected point; a refusal goes to a dialog: what is missing and what to do */
static bool run(uint8_t kind, const char *refused)
{
    const inspect_request_t rq = {.run = kind, .point = (int8_t)s_sel};
    const char *why = "";
    hmi_jog_release();
    const inspect_err_t err = inspect_run(&rq, &why);
    if (err != INSPECT_ERR_NONE) {
        hmi_refusal_show(refused, err, why);
        return false;
    }
    message("", false);
    return true;
}

/* Find contact; ORG while the machine is not homed */
static void find_cb(lv_event_t *e)
{
    (void)e;
    if (!editable()) {
        return;
    }
    if (!all_homed()) {
        hmi_jog_release();
        hmi_home_ask();
        return;
    }
    if (have_point()) {
        run(INSPECT_RUN_TOUCH, "Cannot search");
    }
}

static void ready_teach(void);

/* A position is saved only with X and Y at rest (a step may still be on its way) */
static bool still_or_say(void)
{
    if (s_v.ax[INSPECT_AX_IMPACT].busy || s_v.ax[INSPECT_AX_Y].busy) {
        message("An axis is moving: wait until it stops, then save", true);
        return false;
    }
    return true;
}

static void save_go(void)
{
    if (!have_point() || !editable() || !homed_or_say() || !still_or_say()) {
        return;
    }
    const bool hand = by_hand(), touching = s_v.touching;
    const int p = s_sel;
    const bool near_before = inspect_near_valid(&s_r, p - 1) || inspect_near_valid(&s_r, p);
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        s_r.pt[p].pos[role] = s_v.ax[role].pos;
    }
    if (!save()) {
        return;
    }
    const char *why = point_problem(p);
    const bool near_lost = near_before && !(inspect_near_valid(&s_r, p - 1) || inspect_near_valid(&s_r, p));
    const int odd = out_of_order(), n = taught_count();
    char t[200];
    if (!hand) {
        (void)run(INSPECT_RUN_BACK, "Saved, but X could not move back");
    }
    if (why) {
        snprintf(t, sizeof(t), "Point %d saved, but: %s", p + 1, why);
        message(t, true); /* stay on it */
        return;
    }
    if (odd >= 0) {
        snprintf(t, sizeof(t), "Point %d saved, but point %d is out of order along the phone: was the wrong key "
                               "taught?", p + 1,
                 odd + 1);
        message(t, true);
        return;
    }
    if (p + 1 < s_r.n_points) {
        select_point(p + 1);
    }
    if (n >= s_r.n_points) {
        snprintf(t, sizeof(t), "Point %d saved. All %d points taught: tap AUTO to measure", p + 1, n);
    } else if (near_lost) {
        snprintf(t, sizeof(t), "Point %d saved. Choose Clear near again in Press settings › More", p + 1);
    } else {
        snprintf(t, sizeof(t),
                 hand       ? "Point %d saved. Move X out, then Y to point %d"
                 : touching ? "Point %d saved. Move Y to point %d"
                            : "Point %d saved without contact. Move Y to point %d",
                 p + 1, s_sel + 1);
    }
    message(t, near_lost);
}

static void save_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        save_go();
    }
}

static void save_cb(lv_event_t *e)
{
    (void)e;
    if (s_sel == READY) {
        ready_teach();
        return;
    }
    if (!have_point() || !editable() || !homed_or_say()) {
        return;
    }
    if (!inspect_point_taught(&s_r.pt[s_sel])) {
        save_go();
        return;
    }
    char title[48], t[200], x0[16], x1[16], y0[16], y1[16];
    const int32_t *pos = s_r.pt[s_sel].pos;
    fmt_pos(INSPECT_AX_IMPACT, pos[INSPECT_AX_IMPACT], x0, sizeof(x0));
    fmt_pos(INSPECT_AX_Y, pos[INSPECT_AX_Y], y0, sizeof(y0));
    fmt_pos(INSPECT_AX_IMPACT, s_v.ax[INSPECT_AX_IMPACT].pos, x1, sizeof(x1));
    fmt_pos(INSPECT_AX_Y, s_v.ax[INSPECT_AX_Y].pos, y1, sizeof(y1));
    snprintf(title, sizeof(title), "Teach point %d again?", s_sel + 1);
    snprintf(t, sizeof(t), "This point is already taught.\nOld: Y %s, X %s\nNew: Y %s, X %s%s", y0, x0, y1, x1,
             s_v.touching ? "" : "\nThe probe is not touching the key now.");
    hmi_confirm(title, t, "Save new", false, save_confirm_cb, NULL);
}

/* ---- A point by numbers (user, 2026-12-29) ---- */

#define TYPE_Y_MM 300.0 /* the keypad takes Y this far from Ready, either way: a slip of the finger, not a travel limit */
#define TYPE_X_MM 50.0  /* the same for X, from Ready towards the phone */

static const uint8_t s_pt_role[N_PT] = {INSPECT_AX_Y, INSPECT_AX_IMPACT};

static int32_t to_units(int role, double v)
{
    double upp;
    const char *unit;
    inspect_axis_scale(role, &upp, &unit);
    return (int32_t)llround(v * upp);
}

/* The contact known so far for point p: its own, else the shallowest of the points taught (the first the probe
 * would meet). false: none is taught */
static bool known_contact(const inspect_machine_t *m, int p, int32_t *x)
{
    if (inspect_point_taught(&s_r.pt[p])) {
        *x = s_r.pt[p].pos[INSPECT_AX_IMPACT];
        return true;
    }
    bool found = false;
    for (int i = 0; i < s_r.n_points; i++) {
        const int32_t xi = s_r.pt[i].pos[INSPECT_AX_IMPACT];
        if (inspect_point_taught(&s_r.pt[i]) && (!found || inspect_impact_past(m, xi, *x))) {
            *x = xi;
            found = true;
        }
    }
    return found;
}

static void type_go_cb(bool ok, void *user)
{
    (void)user;
    const int p = s_ty.point;
    if (!ok || s_t.root == NULL || p != s_sel || !have_point() || !editable()) {
        return;
    }
    const bool near_before = inspect_near_valid(&s_r, p - 1) || inspect_near_valid(&s_r, p);
    const bool in_order = out_of_order() < 0;
    memcpy(s_r.pt[p].pos, s_ty.pos, sizeof(s_r.pt[p].pos));
    if (!save()) {
        return;
    }
    const char *why = point_problem(p);
    const int odd = out_of_order();
    char t[200];
    if (why) {
        snprintf(t, sizeof(t), "Point %d saved, but: %s", p + 1, why);
    } else if (odd >= 0) { /* in order until now: this point is the odd one, whichever out_of_order() names */
        snprintf(t, sizeof(t), "Point %d saved, but point %d is out of order along the phone: check Y", p + 1,
                 (in_order ? p : odd) + 1);
    } else if (near_before && !(inspect_near_valid(&s_r, p - 1) || inspect_near_valid(&s_r, p))) {
        snprintf(t, sizeof(t), "Point %d saved. Choose Clear near again in Press settings › More", p + 1);
    } else {
        snprintf(t, sizeof(t), "Point %d saved. To check it: Go to point, then Find contact", p + 1);
        message(t, false);
        update();
        return;
    }
    message(t, true);
    update();
}

/* Old and new side by side, and what is odd about the new, before it is saved */
static void type_ask(void)
{
    const int p = s_ty.point;
    const int32_t *old = s_r.pt[p].pos, *now = s_ty.pos;
    const bool taught = inspect_point_taught(&s_r.pt[p]);
    inspect_machine_t m;
    inspect_machine_get(&m);
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);

    char title[48], t[320], y0[16], y1[16], x0[16], x1[16];
    fmt_pos(INSPECT_AX_Y, old[INSPECT_AX_Y], y0, sizeof(y0));
    fmt_pos(INSPECT_AX_Y, now[INSPECT_AX_Y], y1, sizeof(y1));
    fmt_pos(INSPECT_AX_IMPACT, old[INSPECT_AX_IMPACT], x0, sizeof(x0));
    fmt_pos(INSPECT_AX_IMPACT, now[INSPECT_AX_IMPACT], x1, sizeof(x1));
    size_t n = 0;
    if (taught) {
        snprintf(title, sizeof(title), "Change point %d?", p + 1);
        n = (size_t)snprintf(t, sizeof(t), "Old: Y %s, X %s\nNew: Y %s, X %s", y0, x0, y1, x1);
    } else {
        snprintf(title, sizeof(title), "Save point %d?", p + 1);
        n = (size_t)snprintf(t, sizeof(t), "Y %s, X %s", y1, x1);
    }
    /* How far the fast move (to approach_mm before X) would go past the contact known so far */
    int32_t known;
    bool danger = false;
    if (!taught || now[INSPECT_AX_IMPACT] != old[INSPECT_AX_IMPACT]) {
        if (!known_contact(&m, p, &known)) {
            snprintf(t + n, sizeof(t) - n, "\nNo contact is known yet to compare X with. Use Find contact before Test "
                                           "or AUTO.");
        } else {
            const double deeper = ((double)now[INSPECT_AX_IMPACT] - known) * (m.impact_dir < 0 ? -1.0 : 1.0) / upp;
            danger = deeper >= (double)m.approach_mm;
            if (danger) {
                snprintf(t + n, sizeof(t) - n, "\nX is %.3f %s deeper than %s: X would hit the key at full speed. "
                                               "Use Find contact instead.",
                         deeper, unit, taught ? "the old contact" : "the other points");
            }
        }
    }
    hmi_confirm(title, t, "Save", danger, type_go_cb, NULL);
}

static void type_open(int k);

static void typed_cb(double value, void *user)
{
    const int k = (int)(intptr_t)user, role = s_pt_role[k];
    if (s_t.root == NULL || s_ty.point != s_sel || !have_point() || !editable()) {
        return;
    }
    s_ty.pos[role] = to_units(role, value);
    if (s_ty.both && k + 1 < N_PT) {
        type_open(k + 1);
        return;
    }
    char was[16], is[16];
    fmt_pos(role, s_r.pt[s_sel].pos[role], was, sizeof(was));
    fmt_pos(role, s_ty.pos[role], is, sizeof(is));
    if (!s_ty.both && strcmp(was, is) == 0) { /* the number shown is rounded: leave what was taught */
        message("Same number as before: nothing changed", false);
        return;
    }
    type_ask();
}

/* The keypad for Y or X. A point not taught yet starts from where the axis stands. */
static void type_open(int k)
{
    const int role = s_pt_role[k];
    inspect_machine_t m;
    inspect_machine_get(&m);
    double upp, lo, hi;
    const char *unit;
    char title[48];
    inspect_axis_scale(role, &upp, &unit);
    if (role == INSPECT_AX_Y) {
        const double ready = m.load_pos[0] / upp;
        lo = ready - TYPE_Y_MM;
        hi = ready + TYPE_Y_MM;
    } else { /* in front of Ready, by the approach at least: X stops there before the slow press */
        const double dir = m.impact_dir < 0 ? -1.0 : 1.0, ready = m.safe_impact / upp;
        const double a = ready + dir * (double)m.approach_mm, b = ready + dir * TYPE_X_MM;
        lo = fmin(a, b);
        hi = fmax(a, b);
    }
    snprintf(title, sizeof(title), "Point %d: %s", s_sel + 1, role == INSPECT_AX_Y ? "Y" : "X contact");
    hmi_keypad(title, unit, s_ty.pos[role] / upp, lo, hi, 3, typed_cb, (void *)(intptr_t)k);
}

/* Y or X under "Saved" */
static void type_cb(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    hmi_jog_release();
    if (!have_point() || !editable()) {
        return;
    }
    s_ty.point = (int8_t)s_sel;
    s_ty.both = !inspect_point_taught(&s_r.pt[s_sel]);
    memcpy(s_ty.pos, s_r.pt[s_sel].pos, sizeof(s_ty.pos));
    if (s_ty.both) {
        for (int i = 0; i < N_PT; i++) {
            s_ty.pos[s_pt_role[i]] = s_v.ax[s_pt_role[i]].pos;
        }
    }
    type_open(s_ty.both ? 0 : k);
}

static void goto_cb(lv_event_t *e)
{
    (void)e;
    if (!editable()) {
        return;
    }
    if (s_sel != READY && (!have_point() || !inspect_point_taught(&s_r.pt[s_sel]))) {
        message("This point is not taught yet, so its place is unknown", true);
        return;
    }
    if (homed_or_say()) {
        run(INSPECT_RUN_GOTO, "Cannot go there");
    }
}

static void test_cb(lv_event_t *e)
{
    (void)e;
    if (have_point()) {
        hmi_jog_release();
        hmi_point_details(s_sel, true);
    }
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    hmi_stop_all();
    message("Stopped", false);
}

/* Hold phone: hold or release the phone as a cycle does (fix; clamp before it if used). */
static void hold_cb(lv_event_t *e)
{
    (void)e;
    panel_status_t p;
    panel_status(&p);
    inspect_view(&s_v);
    const bool held = s_v.seq.clamp || s_v.seq.fix;
    if (!p.link_ok) {
        message("IO board not answering: check its power and cable", true);
    } else if (inspect_hold(!held) != ESP_OK) {
        message("The machine is running: press STOP first", true);
    } else {
        message(held ? "Releasing the phone" : "Holding the phone", false);
    }
    update();
}

enum { TEACH_CANCEL, TEACH_FAR, TEACH_NEAR, TEACH_FAR_OFF, TEACH_NEAR_OFF };

static void clear_teach(bool near);
static void clear_off(bool near);

static void teach_pick_cb(lv_event_t *e)
{
    const int what = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_teach_ov) {
        lv_obj_delete_async(s_teach_ov);
        s_teach_ov = NULL;
    }
    inspect_view(&s_v);
    if (what == TEACH_FAR || what == TEACH_NEAR) {
        clear_teach(what == TEACH_NEAR);
    } else if (what == TEACH_FAR_OFF || what == TEACH_NEAR_OFF) {
        clear_off(what == TEACH_NEAR_OFF);
    }
}

static void teach_option(lv_obj_t *row, const char *title, const char *caption, int what)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_S(96));
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(b, HMI_S(10), 0);
    lv_obj_set_style_pad_row(b, HMI_S(4), 0);
    hmi_label(b, title, HMI_FS_STRONG, HMI_SEMIBOLD, HMI_ACCENT);
    lv_obj_t *c = hmi_label(b, caption, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(c, LV_PCT(100));
    lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)what);
}

/* ---- Ready: the machine setup's Impact safe and Y/A load position ---- */

static void machine_save(const inspect_machine_t *m, const char *done, const char *prefix)
{
    if (inspect_machine_put(m) != ESP_OK) {
        message("Not saved: the settings memory is full", true);
    } else {
        ready_message(done, prefix);
    }
    update();
}

static void ready_teach_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok || s_sel != READY || !editable() || !homed_or_say() || !still_or_say()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    m.safe_impact = s_v.ax[INSPECT_AX_IMPACT].pos;
    m.load_pos[0] = s_v.ax[INSPECT_AX_Y].pos;
    m.load_pos[1] = s_v.ax[INSPECT_AX_A].pos;
    machine_save(&m, "Ready saved", "Saved. ");
}

static void ready_teach(void)
{
    if (!editable() || !homed_or_say() || !still_or_say()) {
        return;
    }
    if (s_v.touching) {
        message("The probe is touching: move X away from the phone first", true);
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
             "X %s %s, Y %s %s%s%s. The phone goes in and out here. Homing and every cycle end here, and X backs off "
             "to here before Y moves. The probe must be well clear of the phone and the fixture.",
             v[INSPECT_AX_IMPACT], unit[INSPECT_AX_IMPACT], v[INSPECT_AX_Y], unit[INSPECT_AX_Y],
             s_v.ax[INSPECT_AX_A].fitted ? ", A " : "", s_v.ax[INSPECT_AX_A].fitted ? v[INSPECT_AX_A] : "");
    hmi_confirm("Save Ready here?", body, "Save", false, ready_teach_confirm_cb, NULL);
}

/* ---- Clear far and Clear near: the machine setup's Impact positions for the moves between points ---- */

static void clear_teach_confirm_cb(bool ok, void *user)
{
    const bool near = (bool)(intptr_t)user;
    if (!ok || s_sel != READY || !editable() || !homed_or_say() || !still_or_say()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    const int32_t now = s_v.ax[INSPECT_AX_IMPACT].pos;
    if (inspect_impact_past(&m, now, m.safe_impact)) {
        message(near ? "X is behind Ready: Clear near must be in front of it"
                     : "X is behind Ready: Clear far must be in front of it",
                true);
        return;
    }
    if (near && m.use_clear && inspect_impact_past(&m, now, m.clear_impact)) {
        message("X is behind Clear far: Clear near must be in front of it", true);
        return;
    }
    if (!near && m.use_near && inspect_impact_past(&m, m.near_impact, now)) {
        message("X is in front of Clear near: Clear far must be behind it", true);
        return;
    }
    if (near) {
        m.near_impact = now;
        m.use_near = 1;
        machine_save(&m, "Clear near saved", "Clear near saved. ");
    } else {
        m.clear_impact = now;
        m.use_clear = 1;
        machine_save(&m, "Clear far saved", "Clear far saved. ");
    }
}

static void clear_teach(bool near)
{
    if (!editable() || !homed_or_say()) {
        return;
    }
    double upp;
    const char *unit;
    char v[16], body[320];
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    fmt_pos(INSPECT_AX_IMPACT, s_v.ax[INSPECT_AX_IMPACT].pos, v, sizeof(v));
    if (near) {
        snprintf(body, sizeof(body),
                 "X %s %s. Only the moves chosen for it (Press settings › More of each point) back off just to here, "
                 "usually between points of the same key. Try each of them slowly first.",
                 v, unit);
    } else {
        snprintf(body, sizeof(body),
                 "X %s %s. While measuring, X backs off only to here before Y moves to another point, which is "
                 "faster. The probe must touch neither the phone nor the fixture here, wherever Y goes.",
                 v, unit);
    }
    hmi_confirm(near ? "Save Clear near here?" : "Save Clear far here?", body, "Save", false, clear_teach_confirm_cb,
                (void *)(intptr_t)near);
}

static void clear_off_confirm_cb(bool ok, void *user)
{
    const bool near = (bool)(intptr_t)user;
    if (!ok || !editable()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    if (near) {
        m.use_near = 0;
        machine_save(&m, "Clear near is off: those moves use Clear far", "Clear near is off. ");
    } else {
        m.use_clear = 0;
        machine_save(&m, "Clear far is off: X backs off to Ready", "Clear far is off. ");
    }
}

static void clear_off(bool near)
{
    if (!editable()) {
        return;
    }
    if (near) {
        hmi_confirm("Switch Clear near off?", "The moves chosen for Clear near then back off to Clear far, or to Ready.", "Off",
                    false, clear_off_confirm_cb, (void *)(intptr_t)true);
    } else {
        hmi_confirm("Switch Clear far off?", "Between points X then backs off to Ready, which is slower.", "Off",
                    false, clear_off_confirm_cb, (void *)(intptr_t)false);
    }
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
        if (s_sp.val[role] == NULL) {
            continue; /* not fitted */
        }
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
        message("Not saved: the settings memory is full", true);
    } else {
        char t[64];
        snprintf(t, sizeof(t), "%s at %u %% between points, from the next run", role_name(role),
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
    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
}

/* A value box of a dialog: tap to change it */
static lv_obj_t *field_box(lv_obj_t *parent, int32_t w, lv_obj_t **value, hmi_field_t kind, lv_event_cb_t cb,
                           void *user)
{
    lv_obj_t *box = hmi_control(parent, w, FIELD_H);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(box, HMI_S(12), 0);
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
    s_sp.ov = hmi_dialog(HMI_S(600), 0, &card, &foot);
    hmi_label(card, "Speed between points", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(row, LV_PCT(100));
    inspect_view(&s_v);
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const int role = s_order[i];
        s_sp.val[role] = s_sp.real[role] = NULL;
        if (!s_v.ax[role].fitted) {
            continue;
        }
        lv_obj_t *cell = hmi_box(row, LV_FLEX_FLOW_COLUMN, HMI_S(4));
        lv_obj_set_width(cell, 0);
        lv_obj_set_flex_grow(cell, 1);
        hmi_label(cell, role_name(role), HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        field_box(cell, LV_PCT(100), &s_sp.val[role], HMI_FIELD_EDIT, speed_cell_cb, (void *)(intptr_t)role);
        s_sp.real[role] = hmi_label(cell, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    }

    lv_obj_t *note = hmi_label(card,
                               "In % of the axis' Max speed (Settings › Servo). The speed on the key is set apart in "
                               "Press settings, so only the tact time changes, not the results.",
                               HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
    close_button(foot, speed_close_cb, NULL);
    speed_show();
}

/* A footer button of the dialog Back-off */
static void teach_foot_button(lv_obj_t *foot, const char *text, int what)
{
    lv_obj_t *b = hmi_control(foot, HMI_S(150), HMI_BTN_H);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, teach_pick_cb, LV_EVENT_CLICKED, (void *)(intptr_t)what);
}

/* Back-off: Clear far and Clear near */
static void clear_cb(lv_event_t *e)
{
    (void)e;
    if (s_teach_ov) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    lv_obj_t *card, *foot;
    s_teach_ov = hmi_dialog(HMI_S(640), 0, &card, &foot);
    hmi_label(card, "Short back-off between points", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *note = hmi_label(card, "Move X to the place, then choose. If none is set, X backs off to Ready.", HMI_FS_CAPTION,
                               HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_width(row, LV_PCT(100));
    teach_option(row, "Save Clear far", "For every move", TEACH_FAR);
    teach_option(row, "Save Clear near", "Only moves chosen in More", TEACH_NEAR);
    if (m.use_clear) {
        teach_foot_button(foot, "Clear far off", TEACH_FAR_OFF);
    }
    if (m.use_near) {
        teach_foot_button(foot, "Clear near off", TEACH_NEAR_OFF);
    }
    if (m.use_clear || m.use_near) {
        hmi_spacer(foot);
    }
    teach_foot_button(foot, "Cancel", TEACH_CANCEL);
}

static void press_cb(lv_event_t *e);

/* The two buttons beside STOP change with what is shown */
static void low_cb(lv_event_t *e)
{
    const int i = (int)(intptr_t)lv_event_get_user_data(e);
    hmi_jog_release();
    if (i == 0) {
        goto_cb(e);
    } else if (s_sel == READY) {
        i == 1 ? clear_cb(e) : speed_cb(e);
    } else {
        i == 1 ? test_cb(e) : press_cb(e);
    }
}

static void on_cb(lv_event_t *e)
{
    (void)e;
    if (!editable() || !have_point()) {
        return;
    }
    s_r.pt[s_sel].enabled = !s_r.pt[s_sel].enabled;
    char t[96];
    snprintf(t, sizeof(t), s_r.pt[s_sel].enabled ? "Point %d: measured" : "Point %d: skipped, not measured", s_sel + 1);
    if (save()) {
        message(t, false);
    }
    update();
}

/* ---- Press settings dialog ---- */

typedef struct {
    const char *name;
    const char *unit;
    int decimals;
    double min, max;
} field_t;

#define N_FIELDS  12
#define F_STROKE  0
#define F_SPEED   1
#define F_CONTACT 2
#define F_LIMIT   3
#define F_DWELL   4
#define F_REPEAT  5
#define F_CLICK   6
#define F_DROP    7
#define F_RISE    8
#define F_FMIN    9
#define F_FMAX    10
#define F_CMAX    11

_Static_assert(sizeof(s_d.val) / sizeof(s_d.val[0]) == N_FIELDS, "a value label per field");

static const field_t s_fields[N_FIELDS] = {
    {"Press depth", "mm", 3, 0.01, INSPECT_STROKE_MM_MAX},
    {"Press speed", "mm/s", 2, INSPECT_SPEED_MM_S_MIN, INSPECT_SPEED_MM_S_MAX},
    {"Contact force", "gf", 1, 0.5, INSPECT_FORCE_GF_MAX},
    {"Limit force", "gf", 1, 1, INSPECT_FORCE_GF_MAX},
    {"Hold time", "ms", 0, 0, INSPECT_DWELL_MS_MAX},
    {"Presses", "", 0, 1, INSPECT_REPEAT_MAX},
    {"Click rate from", "%", 1, 0, 100},
    {"Click drop", "gf", 1, 1, INSPECT_FORCE_GF_MAX},
    {"Rise after click", "gf", 1, 1, INSPECT_FORCE_GF_MAX},
    {"Max Force from", "gf", 0, 0, INSPECT_FORCE_GF_MAX},
    {"Max Force to", "gf", 0, 0, INSPECT_FORCE_GF_MAX},
    {"Click rate to", "%", 1, 0, 100},
};

/* The fields of each method, in the order of the dialog; NO_FIELD leaves a cell empty, -1 ends a list. Click backs
 * off fast at the end, so it has no dwell; its second row is what it is judged by. */
#define NO_FIELD 100
static const int8_t s_mode_fields[INSPECT_MODE_COUNT][N_FIELDS + 1] = {
    [INSPECT_MODE_CLICK] = {F_STROKE, F_SPEED, F_CONTACT, F_LIMIT, F_REPEAT, NO_FIELD, F_FMIN, F_FMAX, F_CLICK, F_CMAX,
                            F_DROP, F_RISE, -1},
    [INSPECT_MODE_LINEAR] = {F_STROKE, F_SPEED, F_CONTACT, F_LIMIT, F_DWELL, F_REPEAT, -1},
};

/* The press distance means something else in each method */
static const char *field_name(const inspect_press_t *q, int f)
{
    if (f == F_STROKE) {
        return q->mode == INSPECT_MODE_LINEAR ? "Press depth" : "Max depth";
    }
    return s_fields[f].name;
}

static double field_get(const inspect_press_t *q, int f)
{
    switch (f) {
    case F_STROKE: return q->stroke_mm;
    case F_SPEED: return q->press_mm_s;
    case F_CONTACT: return q->contact_gf;
    case F_LIMIT: return q->limit_gf;
    case F_DWELL: return q->dwell_ms;
    case F_CLICK: return q->click_min_pct;
    case F_CMAX: return q->click_max_pct;
    case F_FMIN: return q->force_min_gf;
    case F_FMAX: return q->force_max_gf;
    case F_DROP: return q->click_drop_gf;
    case F_RISE: return q->click_rise_gf;
    default: return q->repeat;
    }
}

static void field_set(inspect_press_t *q, int f, double v)
{
    switch (f) {
    case F_STROKE: q->stroke_mm = (float)v; break;
    case F_SPEED: q->press_mm_s = (float)v; break;
    case F_CONTACT: q->contact_gf = (float)v; break;
    case F_LIMIT: q->limit_gf = (float)v; break;
    case F_DWELL: q->dwell_ms = (uint16_t)lround(v); break;
    case F_CLICK: q->click_min_pct = (float)v; break;
    case F_CMAX: q->click_max_pct = (float)v; break;
    case F_FMIN: q->force_min_gf = (float)v; break;
    case F_FMAX: q->force_max_gf = (float)v; break;
    case F_DROP: q->click_drop_gf = (float)v; break;
    case F_RISE: q->click_rise_gf = (float)v; break;
    default: q->repeat = (uint8_t)lround(v); break;
    }
}

/* The kind of button, Volume key or Power and Function key: the range of Max Force (the top A) by the
 * customer's spec (user, 2026-12-27), or not judged */
static const char s_key_letter[] = {'v', 'p', 'n'};

/* The kind whose range a point has; -1: a range of its own */
static int key_index(const inspect_press_t *q)
{
    for (int i = 0; i < (int)sizeof(s_key_letter); i++) {
        inspect_press_t k = *q;
        inspect_press_set_key(&k, s_key_letter[i]);
        if (k.force_min_gf == q->force_min_gf && k.force_max_gf == q->force_max_gf) {
            return i;
        }
    }
    return -1;
}

static void dialog_show(void)
{
    if (s_d.ov == NULL || !have_point()) {
        return;
    }
    const inspect_press_t *q = &s_r.pt[s_sel].press;
    for (int f = 0; f < N_FIELDS; f++) {
        char t[32];
        if (s_d.val[f] == NULL) {
            continue; /* not a field of this method */
        }
        if (f == F_CMAX && !(q->click_max_pct > 0.0f)) {
            snprintf(t, sizeof(t), "No limit");
        } else {
            snprintf(t, sizeof(t), "%.*f %s", s_fields[f].decimals, field_get(q, f), s_fields[f].unit);
        }
        hmi_set_text(s_d.val[f], t);
    }
    char title[48];
    hmi_point_title(s_sel, title, sizeof(title));
    hmi_set_text(s_d.title, title);
    if (s_d.key) {
        hmi_segmented_select(s_d.key, key_index(q)); /* min / max typed in: a kind, or none for its own range */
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
    message(why ? why : "Saved", why != NULL); /* saved anyway: a run refuses it until fixed */
    dialog_show();
    update();
}

static void field_cb(lv_event_t *e)
{
    const int f = (int)(intptr_t)lv_event_get_user_data(e);
    if (have_point()) {
        const inspect_press_t *q = &s_r.pt[s_sel].press;
        hmi_keypad(f == F_CMAX ? "Click rate to (0: no limit)" : field_name(q, f), s_fields[f].unit, field_get(q, f), s_fields[f].min, s_fields[f].max,
                   s_fields[f].decimals, field_done_cb, (void *)(intptr_t)f);
    }
}

/* ---- Copy the settings of the point to others, chosen by number or by key (user, 2026-12-29) ---- */

static struct {
    lv_obj_t *ov;
    lv_obj_t *pt[INSPECT_MAX_POINTS], *key[INSPECT_MAX_POINTS], *all, *force, *go;
    uint32_t on;      /* the points chosen, by bit */
    bool with_force;  /* their Max Force range too */
} s_c;

enum { COPY_ALL = 100, COPY_FORCE, COPY_KEY = 200 }; /* below: a point */

/* The points a button stands for, without the one that is copied */
static uint32_t copy_bits(int what)
{
    uint32_t m = 0;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i != s_sel && (what == COPY_ALL || i == what || (what >= COPY_KEY && i / INSPECT_KEY_POINTS == what - COPY_KEY))) {
            m |= 1u << i;
        }
    }
    return m;
}

static void copy_look(lv_obj_t *b, bool on)
{
    if (b) {
        lv_obj_set_style_bg_color(b, HMI_C(on ? HMI_ACCENT : HMI_WHITE), 0);
        lv_obj_set_style_text_color(lv_obj_get_child(b, 0), HMI_C(on ? HMI_WHITE : HMI_TEXT), 0);
    }
}

static void copy_show(void)
{
    int n = 0;
    for (int i = 0; i < s_r.n_points; i++) {
        const bool on = s_c.on >> i & 1u;
        n += on;
        if (i != s_sel) {
            copy_look(s_c.pt[i], on);
        }
        if (i % INSPECT_KEY_POINTS == 0) {
            const uint32_t m = copy_bits(COPY_KEY + i / INSPECT_KEY_POINTS);
            copy_look(s_c.key[i / INSPECT_KEY_POINTS], m != 0 && (s_c.on & m) == m);
        }
    }
    copy_look(s_c.all, s_c.on != 0 && s_c.on == copy_bits(COPY_ALL));
    copy_look(s_c.force, s_c.with_force);
    char t[32];
    snprintf(t, sizeof(t), n == 0 ? "Choose points" : n == 1 ? "Copy to 1 point" : "Copy to %d points", n);
    hmi_set_text(lv_obj_get_child(s_c.go, 0), t);
    lv_obj_set_style_bg_color(s_c.go, HMI_C(n ? HMI_ACCENT : HMI_SUBTLE), 0);
    lv_obj_set_style_text_color(lv_obj_get_child(s_c.go, 0), HMI_C(n ? HMI_WHITE : HMI_TEXT_OFF), 0);
}

static void copy_tap_cb(lv_event_t *e)
{
    const int what = (int)(intptr_t)lv_event_get_user_data(e);
    if (what == COPY_FORCE) {
        s_c.with_force = !s_c.with_force;
    } else {
        const uint32_t m = copy_bits(what);
        s_c.on = (s_c.on & m) == m ? s_c.on & ~m : s_c.on | m;
    }
    copy_show();
}

static void copy_close(void)
{
    if (s_c.ov) {
        lv_obj_delete_async(s_c.ov);
        s_c.ov = NULL;
    }
}

static void copy_cancel_cb(lv_event_t *e)
{
    (void)e;
    copy_close();
}

static void copy_go_cb(lv_event_t *e)
{
    (void)e;
    if (s_c.on == 0) {
        return;
    }
    copy_close();
    if (!have_point() || !editable()) {
        return;
    }
    const inspect_press_t src = s_r.pt[s_sel].press;
    int n = 0;
    for (int i = 0; i < s_r.n_points; i++) {
        if (i == s_sel || !(s_c.on >> i & 1u)) {
            continue;
        }
        const float lo = s_r.pt[i].press.force_min_gf, hi = s_r.pt[i].press.force_max_gf;
        s_r.pt[i].press = src;
        if (!s_c.with_force) {
            s_r.pt[i].press.force_min_gf = lo;
            s_r.pt[i].press.force_max_gf = hi;
        }
        n++;
    }
    if (save()) {
        char t[96];
        snprintf(t, sizeof(t), "Settings of point %d copied to %d point%s, Max Force %s", s_sel + 1, n, n == 1 ? "" : "s",
                 s_c.with_force ? "too" : "not");
        message(t, false);
    }
    update();
}

static lv_obj_t *copy_button_of(lv_obj_t *parent, const char *text, int32_t h, int what)
{
    lv_obj_t *b = hmi_control(parent, LV_PCT(100), h);
    hmi_label(b, text, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_tap_cb, LV_EVENT_CLICKED, (void *)(intptr_t)what);
    return b;
}

static void copy_open_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point() || s_c.ov) {
        return;
    }
    memset(&s_c, 0, sizeof(s_c));
    lv_obj_t *card, *foot;
    s_c.ov = hmi_dialog(HMI_S(720), 0, &card, &foot);
    lv_obj_set_style_pad_ver(card, HMI_S(18), 0);
    char t[96], name[48];
    lv_obj_t *top = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(top, LV_PCT(100));
    lv_obj_set_flex_align(top, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    snprintf(t, sizeof(t), "Copy point %d to", s_sel + 1);
    hmi_label(top, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    hmi_spacer(top);
    s_c.all = copy_button_of(top, "All points", HMI_HDR_BTN_H, COPY_ALL);
    lv_obj_set_width(s_c.all, HMI_S(150));

    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_t *col = NULL;
    for (int i = 0; i < s_r.n_points; i++) {
        const int k = i / INSPECT_KEY_POINTS;
        if (i % INSPECT_KEY_POINTS == 0) {
            col = hmi_box(row, LV_FLEX_FLOW_COLUMN, HMI_S(8));
            lv_obj_set_width(col, 0);
            lv_obj_set_flex_grow(col, 1);
            snprintf(name, sizeof(name), "%s", inspect_key_name(k));
            if (name[0] == '\0') {
                snprintf(name, sizeof(name), "From %d", i + 1);
            }
            s_c.key[k] = copy_button_of(col, name, HMI_HDR_BTN_H, COPY_KEY + k);
        }
        snprintf(name, sizeof(name), "Point %d", i + 1);
        s_c.pt[i] = copy_button_of(col, name, HMI_BTN_H, i);
        if (i == s_sel) { /* the one that is copied */
            lv_obj_remove_event_cb(s_c.pt[i], copy_tap_cb);
            lv_obj_set_style_bg_color(s_c.pt[i], HMI_C(HMI_SUBTLE), 0);
            lv_obj_set_style_text_color(lv_obj_get_child(s_c.pt[i], 0), HMI_C(HMI_TEXT_OFF), 0);
        }
    }
    lv_obj_t *note = hmi_label(card, "Tap points, or a key for its three. The method and all press settings are copied; the "
                               "positions never, Max Force only when its button is blue.",
                               HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));

    const inspect_press_t *q = &s_r.pt[s_sel].press;
    if (q->mode == INSPECT_MODE_CLICK) {
        snprintf(t, sizeof(t), "Max Force %.0f-%.0f gf too", (double)q->force_min_gf, (double)q->force_max_gf);
        s_c.force = copy_button_of(foot, t, HMI_BTN_H, COPY_FORCE);
        lv_obj_set_width(s_c.force, HMI_S(260));
    }
    hmi_spacer(foot);
    s_c.go = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(s_c.go, HMI_S(210));
    hmi_label(s_c.go, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(s_c.go, copy_go_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *b = hmi_control(foot, HMI_S(150), HMI_BTN_H);
    hmi_label(b, "Cancel", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_cancel_cb, LV_EVENT_CLICKED, NULL);
    copy_show();
}

static void dialog_close_cb(lv_event_t *e)
{
    (void)e;
    if (s_d.ov) {
        lv_obj_delete(s_d.ov);
        s_d.ov = NULL;
    }
}

static void edit_open_cb(lv_event_t *e);

/* "Copy to points" and "More" at the left of a dialog footer */
static void copy_button(lv_obj_t *foot)
{
    lv_obj_t *b = hmi_control(foot, LV_SIZE_CONTENT, HMI_BTN_H);
    lv_obj_set_style_pad_hor(b, HMI_S(16), 0);
    hmi_label(b, "Copy to points", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, copy_open_cb, LV_EVENT_CLICKED, NULL);
    b = hmi_control(foot, HMI_S(110), HMI_BTN_H);
    hmi_label(b, "More", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, edit_open_cb, LV_EVENT_CLICKED, NULL);
    hmi_spacer(foot);
}

/* A tab of the method: the point takes it (Click and Linear with the customer's values) and the dialog is
 * built again with the fields of that method */
static void mode_cb(int index, void *user)
{
    (void)user;
    if (!have_point() || index < 0 || index >= INSPECT_MODE_COUNT || !editable()) {
        return;
    }
    inspect_press_t *q = &s_r.pt[s_sel].press;
    const int mode = index; /* the tabs are in the order of inspect_mode_t */
    if (mode == q->mode) {
        return;
    }
    inspect_press_set_mode(q, mode);
    save();
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
    char t[96];
    if (mode == INSPECT_MODE_CLICK) {
        snprintf(t, sizeof(t), "Click: at most %.1f mm deep, limit %.0f gf, OK from %.0f %%",
                 (double)q->stroke_mm, (double)q->limit_gf, (double)q->click_min_pct);
    } else {
        snprintf(t, sizeof(t), "Linear: %.1f mm deep, limit %.0f gf, not judged", (double)q->stroke_mm,
                 (double)q->limit_gf);
    }
    message(why ? why : t, why != NULL);
    if (s_d.ov) { /* this tab is part of it: deleted after the event */
        lv_obj_delete_async(s_d.ov);
        s_d.ov = NULL;
    }
    press_cb(NULL);
    update();
}

static void key_cb(int index, void *user)
{
    (void)user;
    if (!have_point() || index < 0 || index >= (int)sizeof(s_key_letter) || !editable()) {
        return;
    }
    inspect_press_t *q = &s_r.pt[s_sel].press;
    inspect_press_set_key(q, s_key_letter[index]);
    save();
    inspect_machine_t m;
    inspect_machine_get(&m);
    const char *why = inspect_recipe_check(&s_r, &m, s_sel, NULL);
    char t[96];
    if (index < 2) {
        snprintf(t, sizeof(t), "Max Force OK from %.0f to %.0f gf",
                 (double)q->force_min_gf, (double)q->force_max_gf);
    } else {
        snprintf(t, sizeof(t), "Max Force not judged, only the click rate");
    }
    message(why ? why : t, why != NULL);
    dialog_show();
    update();
}

/* The arrows beside the title: the settings of the next or the previous point, round from the last to the first
 * (user, 2026-12-29). The page behind goes along; nothing moves. */
static void press_step_cb(lv_event_t *e)
{
    prev_next_cb(e);
    if (s_d.ov == NULL || !have_point()) {
        return;
    }
    if (s_r.pt[s_sel].press.mode == s_d.mode) {
        dialog_show();
        return;
    }
    lv_obj_delete_async(s_d.ov); /* the other method has other fields; this button is part of it */
    s_d.ov = NULL;
    press_cb(NULL);
}

static lv_obj_t *press_step(lv_obj_t *row, hmi_icon_t icon, int dir)
{
    lv_obj_t *b = hmi_control(row, HMI_S(56), HMI_HDR_BTN_H);
    lv_obj_set_ext_click_area(b, HMI_S(6));
    hmi_icon(b, icon, HMI_S(20), HMI_TEXT);
    lv_obj_add_event_cb(b, press_step_cb, LV_EVENT_CLICKED, (void *)(intptr_t)dir);
    return b;
}

static void press_cb(lv_event_t *e)
{
    (void)e;
    if (!have_point()) {
        return;
    }
    const inspect_press_t *q = &s_r.pt[s_sel].press;
    const int mode = q->mode < INSPECT_MODE_COUNT ? q->mode : INSPECT_MODE_CLICK;
    memset(s_d.val, 0, sizeof(s_d.val));
    lv_obj_t *card, *foot;
    s_d.mode = (int8_t)mode;
    s_d.ov = hmi_dialog(HMI_S(820), 0, &card, &foot);
    lv_obj_set_style_pad_ver(card, HMI_S(18), 0);
    lv_obj_set_style_pad_row(card, HMI_S(10), 0);
    lv_obj_t *top = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(top, LV_PCT(100));
    lv_obj_set_flex_align(top, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    press_step(top, HMI_ICON_CHEVRON_LEFT, -1);
    s_d.title = hmi_label(top, "", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_d.title, HMI_S(300)); /* the arrows stay where they are, whatever the name */
    lv_obj_set_style_text_align(s_d.title, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_d.title, LV_LABEL_LONG_MODE_CLIP);
    press_step(top, HMI_ICON_CHEVRON_RIGHT, 1);
    hmi_spacer(top);
    /* The method: Click or Linear (user, 2026-12-08) */
    static const char *const tabs[INSPECT_MODE_COUNT] = {"Click", "Linear"};
    lv_obj_t *seg_box = hmi_box(top, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(seg_box, HMI_S(240));
    hmi_segmented(seg_box, tabs, INSPECT_MODE_COUNT, 0, HMI_HDR_BTN_H - HMI_S(6), mode, mode_cb, NULL);

    if (mode == INSPECT_MODE_CLICK) {
        lv_obj_t *krow = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
        lv_obj_set_width(krow, LV_PCT(100));
        lv_obj_set_flex_align(krow, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        hmi_label(krow, "Key type", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
        static const char *const keys[] = {"Volume 300-380", "Power, Function 330-410", "Not judged"};
        lv_obj_t *kbox = hmi_box(krow, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(kbox, 0);
        lv_obj_set_flex_grow(kbox, 1);
        s_d.key = hmi_segmented(kbox, keys, 3, 0, HMI_HDR_BTN_H - HMI_S(6), key_index(q), key_cb, NULL);
    } else {
        s_d.key = NULL;
    }

    /* Click: two rows of 6 columns, so the dialog stays within the height of the screen */
    static const int32_t cols4[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
    static const int32_t cols6[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_FR(1),
                                    LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};
    const int ncol = mode == INSPECT_MODE_CLICK ? 6 : 4;
    static const int32_t rows[] = {LV_GRID_CONTENT, LV_GRID_CONTENT, LV_GRID_CONTENT, LV_GRID_TEMPLATE_LAST};
    lv_obj_t *grid = hmi_box(card, -1, 0);
    lv_obj_set_size(grid, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_layout(grid, LV_LAYOUT_GRID);
    lv_obj_set_grid_dsc_array(grid, ncol == 6 ? cols6 : cols4, rows);
    lv_obj_set_style_pad_row(grid, HMI_S(8), 0);
    lv_obj_set_style_pad_column(grid, HMI_S(12), 0);
    for (int k = 0; s_mode_fields[mode][k] >= 0; k++) {
        const int f = s_mode_fields[mode][k];
        if (f == NO_FIELD) {
            continue;
        }
        lv_obj_t *cell = hmi_box(grid, LV_FLEX_FLOW_COLUMN, HMI_S(4));
        lv_obj_set_grid_cell(cell, LV_GRID_ALIGN_STRETCH, k % ncol, 1, LV_GRID_ALIGN_START, k / ncol, 1);
        hmi_label(cell, field_name(q, f), HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        field_box(cell, LV_PCT(100), &s_d.val[f], HMI_FIELD_EDIT, field_cb, (void *)(intptr_t)f);
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char note_t[448];
    if (mode == INSPECT_MODE_CLICK) {
        snprintf(note_t, sizeof(note_t),
                 "X moves slowly from %.2f mm before the contact until it feels the contact force (none by %.2f mm "
                 "past the contact: NG), presses through the click (top A, bottom B), then backs off fast. OK if "
                 "the click rate (A - B) / A and Max Force A are within their ranges (0: not judged).",
                 (double)m.approach_mm, (double)m.search_mm);
    } else {
        snprintf(note_t, sizeof(note_t),
                 "X moves slowly from %.2f mm before the contact until it feels the contact force (none by %.2f mm "
                 "past the contact: NG), goes on by Press depth, holds, then backs off at the press speed. "
                 "Measured only: the customer judges the curve.",
                 (double)m.approach_mm, (double)m.search_mm);
    }
    lv_obj_t *note = hmi_label(card, note_t, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));

    copy_button(foot);
    close_button(foot, dialog_close_cb, NULL);
    dialog_show();
}

/* ---- More: what is rarely needed ---- */

enum { EDIT_ON, EDIT_CLOSE, EDIT_FAR, EDIT_NEAR };

/* The move from the selected point to the next one by Clear near (on) or Clear far. */
static void near_choose(bool on)
{
    if (!editable() || !have_point() || !inspect_near_set(&s_r, s_sel, on)) {
        return;
    }
    save();
    inspect_machine_t m;
    inspect_machine_get(&m);
    char t[96];
    if (!on) {
        snprintf(t, sizeof(t), "Point %d to %d: Clear far", s_sel + 1, s_sel + 2);
    } else if (!m.use_near) {
        snprintf(t, sizeof(t), "Point %d to %d: Clear near, but Clear near is not taught", s_sel + 1, s_sel + 2);
    } else {
        snprintf(t, sizeof(t), "Point %d to %d: Clear near. Try it slowly first", s_sel + 1, s_sel + 2);
    }
    message(t, false);
    update();
}

static void near_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        near_choose(true);
    }
}

static void near_ask(void)
{
    if (!have_point() || s_sel + 1 >= s_r.n_points) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char title[48], v[16], body[320];
    snprintf(title, sizeof(title), "Point %d to %d by Clear near?", s_sel + 1, s_sel + 2);
    if (m.use_near) {
        fmt_pos(INSPECT_AX_IMPACT, m.near_impact, v, sizeof(v));
    } else {
        snprintf(v, sizeof(v), "not taught");
    }
    snprintf(body, sizeof(body),
             "Before Y moves from point %d to %d, X backs off only to Clear near (%s). Only for a short way with "
             "nothing near the probe. Teaching Y of either point again cancels this.",
             s_sel + 1, s_sel + 2, v);
    hmi_confirm(title, body, "Clear near", false, near_confirm_cb, NULL);
}

static void edit_cb(lv_event_t *e)
{
    const int act = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_edit_ov) {
        lv_obj_delete_async(s_edit_ov);
        s_edit_ov = NULL;
    }
    switch (act) {
    case EDIT_ON: on_cb(NULL); break;
    case EDIT_FAR: near_choose(false); break;
    case EDIT_NEAR: near_ask(); break;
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

/* One of two choices; the one in use semibold in the accent colour, framed. */
static void choice_button(lv_obj_t *row, const char *text, int act, bool current, bool enabled)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(b, 1);
    hmi_label(b, text, HMI_FS_TEXT, current && enabled ? HMI_SEMIBOLD : HMI_REGULAR,
              !enabled ? HMI_TEXT_OFF : current ? HMI_ACCENT : HMI_TEXT);
    if (current && enabled) {
        lv_obj_set_style_border_color(b, HMI_C(HMI_ACCENT), 0);
        lv_obj_set_style_border_width(b, HMI_S(2), 0);
    }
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
    s_edit_ov = hmi_dialog(HMI_S(520), 0, &card, &foot);
    char t[48];
    hmi_point_title(s_sel, t, sizeof(t));
    hmi_label(card, t, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(row, LV_PCT(100));
    edit_button(row, p->enabled ? "Skip this point" : "Measure this point again", EDIT_ON, HMI_TEXT, true);
    /* How Impact backs off for the move to the next point (a choice that no longer holds counts as
     * Clear far; choosing Clear near again renews it) */
    row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(row, LV_PCT(100));
    const bool next = s_sel + 1 < s_r.n_points;
    const bool near = inspect_near_valid(&s_r, s_sel);
    char tf[32], tn[32];
    snprintf(tf, sizeof(tf), next ? "To point %d: Clear far" : "Last point", s_sel + 2);
    snprintf(tn, sizeof(tn), next ? "To point %d: Clear near" : "No move after it", s_sel + 2);
    choice_button(row, tf, EDIT_FAR, !near, next);
    choice_button(row, tn, EDIT_NEAR, near, next);
    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, edit_cb, LV_EVENT_CLICKED, (void *)(intptr_t)EDIT_CLOSE);
}

/* ---- Layout ---- */

static lv_obj_t *flex1(lv_obj_t *o)
{
    lv_obj_set_width(o, 0);
    lv_obj_set_flex_grow(o, 1);
    return o;
}

static lv_obj_t *row_of(lv_obj_t *col, int32_t h)
{
    lv_obj_t *row = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_size(row, LV_PCT(100), h);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    return row;
}

static lv_obj_t *white_button(lv_obj_t *row, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = flex1(hmi_control(row, 0, LV_PCT(100)));
    lv_obj_t *l = hmi_label(b, text, HMI_S(14), HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return l;
}

static void build_left(lv_obj_t *root)
{
    lv_obj_t *card = hmi_card(root, HMI_S(9), HMI_S(11), HMI_S(5));
    lv_obj_set_size(card, LEFT_W, LV_PCT(100));
    hmi_label(card, "Tap a number to choose", HMI_S(14), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *area = hmi_box(card, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);

    s_t.count = hmi_label(card, "", HMI_S(13), HMI_SEMIBOLD, HMI_TEXT);
    s_t.bar = lv_bar_create(card);
    lv_obj_set_size(s_t.bar, LV_PCT(100), HMI_S(7));
    lv_obj_set_style_bg_color(s_t.bar, HMI_C(HMI_SUBTLE), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_t.bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_t.bar, HMI_C(HMI_SUCCESS), LV_PART_INDICATOR);
    lv_obj_t *row = row_of(card, HMI_S(40));
    s_t.ready_label = white_button(row, "Ready", ready_view_cb, NULL);
    s_t.hold_label = white_button(row, "", hold_cb, NULL);

    lv_obj_update_layout(card);
    hmi_phone_create(&s_t.phone, area, phone_tap_cb, NULL);
}

/* Rows of a position: its name, what is saved, where the axis stands. `edit`: called with the row when what is saved
 * is tapped, which then stands in a box; NULL: plain */
static void pos_table(lv_obj_t *col, const char *const *names, int n, int row_px, lv_event_cb_t edit, lv_obj_t **val,
                      lv_obj_t **now)
{
    for (int i = -1; i < n; i++) {
        lv_obj_t *row = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(8));
        lv_obj_set_width(row, LV_PCT(100));
        lv_obj_set_flex_grow(row, 1);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        const int px = i < 0 ? HMI_S(12) : row_px;
        const uint32_t c = i < 0 ? HMI_TEXT_2 : HMI_TEXT;
        flex1(hmi_label(row, i < 0 ? "" : names[i], px, HMI_REGULAR, c));
        lv_obj_t *cell = row;
        if (i >= 0 && edit) {
            cell = flex1(hmi_control(row, 0, TYPE_H));
            lv_obj_set_flex_align(cell, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_hor(cell, HMI_S(12), 0);
            lv_obj_add_event_cb(cell, edit, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        }
        lv_obj_t *v = hmi_label(cell, i < 0 && edit ? "Saved (tap to type)" : "Saved", px,
                                i < 0 ? HMI_REGULAR : HMI_SEMIBOLD, c);
        if (cell == row) {
            flex1(v);
        } else {
            hmi_field_style(cell, v, HMI_FIELD_EDIT);
        }
        lv_obj_t *w = flex1(hmi_label(row, "Now at", px, HMI_REGULAR, c));
        if (i >= 0) {
            val[i] = v;
            now[i] = w;
        }
    }
}

/* Ready: what it is, and what is taught beside where the axes stand */
static void build_ready(lv_obj_t *col)
{
    lv_obj_t *l = hmi_label(col, "Where the probe waits while the phone goes in and out. Save it with the probe well "
                                 "clear of the phone.",
                            HMI_S(12), HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(l, LV_PCT(100));
    static const char *const names[N_POS] = {"Ready X", "Ready Y", "Clear far X", "Clear near X"};
    pos_table(col, names, N_POS, HMI_S(14), NULL, s_t.pos_val, s_t.pos_now);
}

static void jog_button(lv_obj_t *row, hmi_jog_way_t way, const char *text)
{
    lv_obj_t *b = flex1(hmi_filled_button(row, LV_PCT(100), way == HMI_JOG_IN ? AMBER : HMI_ACCENT, HMI_S(6)));
    lv_obj_set_style_pad_column(b, HMI_S(6), 0);
    hmi_jog_arrow(b, way, HMI_S(14), HMI_WHITE);
    hmi_label(b, text, HMI_S(14), HMI_SEMIBOLD, HMI_WHITE);
    hmi_jog_attach(b, way, message);
    s_t.jog[way] = b;
}

static void step_len_cb(int index, void *user)
{
    (void)user;
    hmi_jog_set_step(index);
}

static lv_obj_t *round_button(lv_obj_t *row, hmi_icon_t icon, int dir)
{
    lv_obj_t *b = hmi_control(row, HMI_S(40), HMI_S(30));
    lv_obj_set_ext_click_area(b, HMI_S(6));
    hmi_icon(b, icon, HMI_S(16), HMI_TEXT);
    lv_obj_add_event_cb(b, prev_next_cb, LV_EVENT_CLICKED, (void *)(intptr_t)dir);
    return b;
}

static void build_right(lv_obj_t *root)
{
    lv_obj_t *card = hmi_card(root, HMI_S(9), HMI_S(13), HMI_S(7));
    lv_obj_set_height(card, LV_PCT(100));
    flex1(card);

    lv_obj_t *row = row_of(card, HMI_S(30));
    s_t.prev = round_button(row, HMI_ICON_CHEVRON_LEFT, -1);
    s_t.title = flex1(hmi_label(row, "", HMI_S(18), HMI_SEMIBOLD, HMI_TEXT));
    lv_obj_set_style_text_align(s_t.title, LV_TEXT_ALIGN_CENTER, 0);
    s_t.next = round_button(row, HMI_ICON_CHEVRON_RIGHT, 1);
    lv_obj_t *f = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(5));
    lv_obj_set_width(f, HMI_S(100));
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    hmi_label(f, "Force", TEXT_PX, HMI_REGULAR, HMI_TEXT_2);
    /* the number at the right of all the room there is: a minus sign or one more digit does not move "Force" */
    s_t.force = flex1(hmi_label(f, "", TEXT_PX, HMI_SEMIBOLD, HMI_TEXT));
    lv_label_set_long_mode(s_t.force, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_style_text_align(s_t.force, LV_TEXT_ALIGN_RIGHT, 0);

    s_t.point_box = hmi_box(card, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(s_t.point_box, LV_PCT(100));
    lv_obj_set_flex_grow(s_t.point_box, 1);
    static const char *const pt_names[N_PT] = {"Y (mm)", "X (mm)"};
    pos_table(s_t.point_box, pt_names, N_PT, HMI_S(18), type_cb, s_t.pt_val, s_t.pt_now);
    s_t.ready_box = hmi_box(card, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(s_t.ready_box, LV_PCT(100));
    lv_obj_set_flex_grow(s_t.ready_box, 1);
    build_ready(s_t.ready_box);

    hmi_strip_create(&s_t.strip, card);

    lv_obj_t *seg = hmi_segmented(card, hmi_jog_step_labels(), HMI_JOG_STEPS, 0, SEG_H, hmi_jog_step(), step_len_cb, NULL);
    hmi_segmented_set_px(seg, TEXT_PX);
    row = row_of(card, JOG_H);
    jog_button(row, HMI_JOG_UP, "Y up");
    jog_button(row, HMI_JOG_DOWN, "Y down");
    jog_button(row, HMI_JOG_OUT, "X out");
    jog_button(row, HMI_JOG_IN, "X in");

    row = row_of(card, BIG_H);
    s_t.find = flex1(hmi_filled_button(row, LV_PCT(100), HMI_ACCENT, HMI_S(6)));
    s_t.find_label = hmi_label(s_t.find, "", HMI_S(17), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(s_t.find, find_cb, LV_EVENT_CLICKED, NULL);
    s_t.save = flex1(hmi_filled_button(row, LV_PCT(100), HMI_SUCCESS, HMI_S(6)));
    s_t.save_label = hmi_label(s_t.save, "", HMI_S(17), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(s_t.save, save_cb, LV_EVENT_CLICKED, NULL);

    row = row_of(card, LOW_H);
    for (int i = 0; i < 3; i++) {
        s_t.low_label[i] = white_button(row, "", low_cb, (void *)(intptr_t)i);
        s_t.low[i] = lv_obj_get_parent(s_t.low_label[i]);
    }
    lv_obj_t *b = flex1(hmi_filled_button(row, LV_PCT(100), STOP_ORANGE, HMI_S(6)));
    hmi_label(b, "STOP", HMI_S(17), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, stop_cb, LV_EVENT_PRESSED, NULL); /* at the touch, not at the release */
}

/* ---- Update ---- */

/* A filled button that would do nothing now looks like a disabled one; a tap still says why */
static void filled_look(lv_obj_t *b, lv_obj_t *label, uint32_t bg, bool on)
{
    lv_obj_set_style_bg_color(b, HMI_C(on ? bg : HMI_BG), 0);
    lv_obj_set_style_border_opa(b, on ? LV_OPA_20 : LV_OPA_10, 0);
    lv_obj_set_style_text_color(label, HMI_C(on ? HMI_WHITE : HMI_TEXT_3), 0);
    hmi_elevation(b, on ? LV_OPA_40 : 0);
}

static void point_update(void)
{
    const uint8_t *role = s_pt_role;
    const inspect_point_t *p = &s_r.pt[s_sel];
    const bool taught = inspect_point_taught(p);
    char v[16], t[40];
    for (int i = 0; i < N_PT; i++) {
        fmt_pos(role[i], p->pos[role[i]], v, sizeof(v));
        hmi_set_text(s_t.pt_val[i], taught ? v : "not taught");
        lv_obj_set_style_text_color(s_t.pt_val[i], HMI_C(taught ? HMI_TEXT : HMI_TEXT_2), 0);
        const bool contact = role[i] == INSPECT_AX_IMPACT && s_v.touching;
        fmt_pos(role[i], s_v.ax[role[i]].pos, v, sizeof(v));
        snprintf(t, sizeof(t), contact ? "%s contact" : "%s", v);
        hmi_set_text(s_t.pt_now[i], t);
        lv_obj_set_style_text_color(s_t.pt_now[i], HMI_C(contact ? HMI_SUCCESS : HMI_TEXT), 0);
    }
}

static void ready_update(void)
{
    inspect_machine_t m;
    inspect_machine_get(&m);
    const int32_t pos[N_POS] = {m.safe_impact, m.load_pos[0], m.clear_impact, m.near_impact};
    const bool set[N_POS] = {true, true, m.use_clear, m.use_near};
    char v[16];
    for (int i = 0; i < N_POS; i++) {
        const int role = i == 1 ? INSPECT_AX_Y : INSPECT_AX_IMPACT;
        fmt_pos(role, pos[i], v, sizeof(v));
        hmi_set_text(s_t.pos_val[i], set[i] ? v : "not set");
        fmt_pos(role, s_v.ax[role].pos, v, sizeof(v));
        hmi_set_text(s_t.pos_now[i], v);
    }
}

static void update(void)
{
    inspect_view(&s_v);
    if (s_sel >= s_r.n_points) {
        s_sel = s_r.n_points > 0 ? 0 : READY;
        s_t.looks = -1;
    }
    const bool ready = s_sel == READY, homed = all_homed(), busy = s_v.seq.busy;
    char t[96];

    /* Left */
    uint8_t st[INSPECT_PHONE_POINTS];
    for (int i = 0; i < INSPECT_PHONE_POINTS; i++) {
        st[i] = i == s_sel              ? HMI_PT_SEL
                : i >= s_r.n_points     ? HMI_PT_OFF
                : !s_r.pt[i].enabled    ? HMI_PT_OFF
                : inspect_point_taught(&s_r.pt[i]) ? HMI_PT_OK
                                                   : HMI_PT_NONE;
    }
    hmi_phone_set(&s_t.phone, st);
    const int n = taught_count();
    snprintf(t, sizeof(t), n < s_r.n_points ? "%d of %u points taught" : "All points taught (%d/%u)", n, s_r.n_points);
    hmi_set_text(s_t.count, t);
    lv_bar_set_range(s_t.bar, 0, s_r.n_points > 0 ? s_r.n_points : 1);
    lv_bar_set_value(s_t.bar, n, LV_ANIM_OFF);
    hmi_set_text(s_t.hold_label, s_v.seq.fix || s_v.seq.clamp ? "Release phone" : "Hold phone");
    lv_obj_set_style_text_color(s_t.ready_label, HMI_C(ready ? HMI_ACCENT : HMI_TEXT), 0);
    lv_obj_set_style_border_color(lv_obj_get_parent(s_t.ready_label), HMI_C(ready ? HMI_ACCENT : HMI_STROKE), 0);

    /* Head */
    if (ready) {
        snprintf(t, sizeof(t), "Ready");
    } else {
        hmi_point_title(s_sel, t, sizeof(t));
    }
    hmi_set_text(s_t.title, t);
    if (s_v.force_ok) {
        hmi_number(t, sizeof(t) - 3, fabsf(s_v.force_gf) < 999.95f ? 1 : 0, (double)s_v.force_gf);
        strcat(t, " gf");
    } else {
        snprintf(t, sizeof(t), NONE);
    }
    hmi_set_text(s_t.force, t);
    lv_obj_set_style_text_color(s_t.force, HMI_C(s_v.touching ? HMI_CAUTION : HMI_TEXT), 0);

    hmi_show(s_t.point_box, !ready);
    hmi_show(s_t.ready_box, ready);
    if (ready) {
        ready_update();
    } else {
        point_update();
    }

    /* Buttons */
    const bool can_save = !busy && homed && (!ready || !s_v.touching);
    const int looks = ready | homed << 1 | busy << 2 | can_save << 3;
    if (looks != s_t.looks) {
        s_t.looks = (int8_t)looks;
        hmi_show(s_t.find, !ready || !homed);
        hmi_set_text(s_t.find_label, homed ? "Find contact" : "ORG");
        filled_look(s_t.find, s_t.find_label, HMI_ACCENT, !busy);
        filled_look(s_t.save, s_t.save_label, HMI_SUCCESS, can_save);
        static const char *const low[2][3] = {{"Go to point", "Test", "Press settings"}, {"Go to Ready", "Back-off", "Speed"}};
        for (int i = 0; i < 3; i++) {
            hmi_set_text(s_t.low_label[i], low[ready][i]);
        }
    }
    if (ready) {
        snprintf(t, sizeof(t), "Save Ready");
    } else {
        snprintf(t, sizeof(t), "Save point %d", s_sel + 1);
    }
    hmi_set_text(s_t.save_label, t);
    hmi_jog_pale(s_t.jog, &s_v);
    hmi_strip_update(&s_t.strip, &s_v);
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    inspect_recipe_get(&s_r); /* changed from the console or by a recipe switch */
    hmi_jog_poll(message);
    update();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    hmi_jog_release(); /* leaving the page while a button is held */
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
    dialog_close_cb(NULL);
    speed_close_cb(NULL);
    hmi_point_details_close();
    memset(&s_t, 0, sizeof(s_t));
}

void hmi_teach_create(lv_obj_t *root)
{
    memset(&s_t, 0, sizeof(s_t));
    lv_obj_set_flex_flow(root, LV_FLEX_FLOW_ROW);
    s_t.root = root;
    lv_obj_add_event_cb(root, deleted_cb, LV_EVENT_DELETE, NULL);
    inspect_view(&s_v);
    inspect_recipe_get(&s_r);
    build_left(root);
    build_right(root);
    hmi_jog_poll(message); /* a stop of the guard from before this page is not news */
    /* The first point not taught yet, else the one of last time */
    for (int i = 0; i < s_r.n_points && taught_count() < s_r.n_points; i++) {
        if (!inspect_point_taught(&s_r.pt[i])) {
            s_sel = i;
            break;
        }
    }
    select_point(s_sel);
    s_t.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
