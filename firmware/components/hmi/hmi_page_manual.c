/*
 * Jog, the first page of MANUAL (user, 2026-12-27). X presses the key, Y runs along the phone.
 * Laid out as the Manual page of the watch machine (project 8), as the user asked the same day, with Servo On,
 * Servo Off and Reset for each axis on its own:
 *   - header: All Reset, All Servo On, All ORG, All Servo Off (every drive), and the state of the bus;
 *   - left: X or Y, its position and state with the force on the probe, and the buttons of this axis: Servo On,
 *     Servo Off, Reset, ORG; STOP stops a run, a jog and both axes;
 *   - right: Mode (Continuous: runs while the button is held; Step), Step, Speed, the two buttons that move the
 *     axis (hmi_jog.c; "X in" in amber because it goes against the phone), then the clamps (both solenoids
 *     together, or one alone to test it; user, 2026-12-28), Zero (the force) and the check of the phone sensor (panel_cfg_t.use_watch; the operator cannot switch it off on Home);
 *   - bottom: one line that says what a tap does, or why nothing moves, and "Wrong way?", which turns the arrows
 *     round when the machine moves the other way.
 *
 * The guard (inspect_guard.h) watches every move: X stops by itself where the probe touches, Y is locked while
 * it does. ORG of Y alone needs X homed and at Ready, as the machine's own homing does it (All ORG). The page
 * only reads the state every POLL_MS and gives commands.
 *
 * hmi_page_manual_create() also makes the page of the menu item Teach (hmi_page_teach.c).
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
#define ON_MS       8000 /* Servo On gives up: fault reset and servo on */
#define CLAMP_MS    2000 /* a clamp reaches its sensor by then */
#define LEFT_W      HMI_S(292)
#define SEG_H       HMI_S(38)
#define CAPTION_W   HMI_S(48) /* Mode, Step, Speed left of their selector */
#define BTN_H       HMI_S(48)
#define TEXT_PX     HMI_S(13)
#define BTN_PX      HMI_S(15)
#define AMBER       0xB06C00 /* X towards the phone */
#define STOP_ORANGE 0xEA580C
#define NONE        "\xE2\x80\x94"

static hmi_manual_view_t s_view = HMI_MANUAL_JOG;

/* Kept while the firmware runs */
static int s_role = INSPECT_AX_IMPACT; /* the axis chosen: INSPECT_AX_IMPACT or INSPECT_AX_Y */
static int s_last_step = 1;            /* the step to come back to from Continuous */

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_obj_t *tag;
    lv_obj_t *value, *unit, *force, *state;
    lv_obj_t *lamp_on, *lamp_home, *lamp_alarm;
    lv_obj_t *on_btn, *on_label, *reset_label;
    lv_obj_t *step_seg;
    lv_obj_t *jog[4]; /* hmi_jog_way_t; the two of the axis chosen are shown */
    lv_obj_t *clamp[3]; /* labels of Clamp all, Clamp 1, Clamp 2 */
    lv_obj_t *sensor_sw;
    uint32_t clamp_at; /* a clamp was switched then: its sensors are waited for; 0: none */
    int clamp_watch;   /* bit 0 clamp 1, bit 1 clamp 2 */
    hmi_strip_t strip;
    /* Servo On waiting for a fault reset or the drive */
    uint32_t on_at;   /* 0: not */
    uint32_t on_mask; /* the drives, bit = index on the bus */
    int on_role;      /* one axis, or -1: All Servo On */
} s_m;

static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;

static void update(void);

/* ---- The line that says what is going on ---- */

/* ms since a time stamp taken as lv_tick_get() | 1; signed, so the stamp may be 1 ms ahead */
static int32_t since(uint32_t t)
{
    return (int32_t)(lv_tick_get() - t);
}

static void say(const char *text, bool bad)
{
    if (s_m.root == NULL) {
        return;
    }
    hmi_strip_say(&s_m.strip, text, bad);
    update();
}

/* ---- Servo on and off, Reset: one axis, or every drive of the bus ---- */

static bool in_fault(const ecat_axis_status_t *a)
{
    return a->cia_state == ECAT_CIA_FAULT || a->cia_state == ECAT_CIA_FAULT_REACTION;
}

static bool cmd(int i, uint8_t code)
{
    return hmi_axis_cmd(i, s_ax.axis[i].name, s_ax.axis[i].units_per_rev, code, 0, 0, 0);
}

/* The drive of a role: its index in s_ax, -1 if it is not there. Reads s_ax and s_v. */
static int drive_of(int role)
{
    inspect_view(&s_v);
    ecat_axes_read(&s_ax);
    for (int i = 0; s_ax.in_op && i < s_ax.n_axes; i++) {
        if (strncmp(s_ax.axis[i].name, s_v.ax[role].name, INSPECT_AXIS_NAME_LEN) == 0) {
            return s_ax.axis[i].available ? i : -1;
        }
    }
    return -1;
}

/* say() with the name of the axis: "X servo is on" */
static void say_axis(int role, const char *what, bool bad)
{
    char t[120];
    snprintf(t, sizeof(t), "%s %s", inspect_axis_role_text(role), what);
    say(t, bad);
}

/* One step of Servo On for the drives of on_mask: a drive in fault gets a fault reset first (as homing does),
 * then servo on once the reset is through.
 * @return true when all of them are on */
static bool on_step(bool first)
{
    bool all = true;
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        if (!(s_m.on_mask & (1u << i)) || !a->available || a->enabled) {
            continue;
        }
        all = false;
        if (a->job == ECAT_JOB_IDLE && (first || !in_fault(a))) {
            (void)cmd(i, in_fault(a) ? ECAT_AXIS_RESET : ECAT_AXIS_ENABLE);
        }
    }
    return all;
}

static void on_start(uint32_t mask, int role)
{
    s_m.on_mask = mask;
    s_m.on_role = role;
    s_m.on_at = lv_tick_get() | 1;
    (void)on_step(true);
    if (role < 0) {
        say("Switching all servos on...", false);
    } else {
        say_axis(role, "servo: switching on...", false);
    }
}

/* Poll: follow Servo On until the drives are on, or give up */
static void on_poll(void)
{
    if (!s_m.on_at) {
        return;
    }
    const char *why = hmi_axis_refusal(ECAT_AXIS_ENABLE, 0);
    if (why) { /* a run started or the emergency stop meanwhile */
        s_m.on_at = 0;
        say(why, true);
    } else if (on_step(false)) {
        s_m.on_at = 0;
        if (s_m.on_role < 0) {
            say("All servos are on", false);
        } else {
            say_axis(s_m.on_role, "servo is on", false);
        }
    } else if (since(s_m.on_at) > ON_MS) {
        s_m.on_at = 0;
        char t[96] = "Servo not switched on:";
        for (uint8_t i = 0; i < s_ax.n_axes; i++) {
            if ((s_m.on_mask & (1u << i)) && s_ax.axis[i].available && !s_ax.axis[i].enabled) {
                strlcat(t, " ", sizeof(t));
                strlcat(t, s_ax.axis[i].name, sizeof(t));
            }
        }
        strlcat(t, ". See Alarms", sizeof(t));
        say(t, true);
    }
}

/* All Servo On (user data not NULL) and All Servo Off */
static void all_servo_cb(lv_event_t *e)
{
    const bool on = lv_event_get_user_data(e) != NULL;
    hmi_jog_release();
    ecat_axes_read(&s_ax);
    const char *why = hmi_axis_refusal(on ? ECAT_AXIS_ENABLE : ECAT_AXIS_DISABLE, 0);
    s_m.on_at = 0;
    if (why || !s_ax.in_op || s_ax.n_axes == 0) {
        say(why ? why : "EtherCAT not running", true);
    } else if (on) {
        on_start(UINT32_MAX, -1);
    } else {
        for (uint8_t i = 0; i < s_ax.n_axes; i++) {
            (void)cmd(i, ECAT_AXIS_DISABLE);
        }
        say("All servos are off", false);
    }
}

/* Servo On (user data not NULL) and Servo Off of the axis chosen */
static void servo_cb(lv_event_t *e)
{
    const bool on = lv_event_get_user_data(e) != NULL;
    hmi_jog_release();
    const int i = drive_of(s_role);
    const char *why = hmi_axis_refusal(on ? ECAT_AXIS_ENABLE : ECAT_AXIS_DISABLE, 0);
    s_m.on_at = 0;
    if (why) {
        say(why, true);
    } else if (i < 0) {
        say_axis(s_role, "servo not found: see Settings \xE2\x80\xBA EtherCAT", true);
    } else if (on) {
        on_start(1u << i, s_role);
    } else if (cmd(i, ECAT_AXIS_DISABLE)) {
        say_axis(s_role, "servo is off", false);
    } else {
        say(hmi_axis_why(), true);
    }
}

/* May a fault be reset now? Says why not. */
static bool reset_ok(void)
{
    inspect_view(&s_v);
    if (s_v.emergency || s_v.seq.busy) {
        say(s_v.emergency ? "Release the emergency stop first" : "The machine is running: press STOP first", true);
        return false;
    }
    hmi_jog_release();
    s_m.on_at = 0;
    return true;
}

static void all_reset_cb(lv_event_t *e)
{
    (void)e;
    if (!reset_ok()) {
        return;
    }
    ecat_axes_read(&s_ax);
    inspect_reset(); /* the run's error; X and Y get their reset there too */
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        if (s_ax.axis[i].available && (in_fault(&s_ax.axis[i]) || s_ax.axis[i].error != ECAT_AXERR_NONE)) {
            (void)cmd(i, ECAT_AXIS_RESET);
        }
    }
    say("Reset sent to all axes", false);
}

/* Reset of the axis chosen: its drive fault. An error of the machine's run stays: that is All Reset. */
static void reset_cb(lv_event_t *e)
{
    (void)e;
    if (!reset_ok()) {
        return;
    }
    const int i = drive_of(s_role);
    if (i < 0) {
        say_axis(s_role, "servo not found: see Settings \xE2\x80\xBA EtherCAT", true);
    } else if (!cmd(i, ECAT_AXIS_RESET)) {
        say(hmi_axis_why(), true);
    } else if (s_v.seq.state == INSPECT_ST_ERROR) {
        say_axis(s_role, "reset. The machine still has an error: press All Reset", false);
    } else {
        say_axis(s_role, "reset sent", false);
    }
}

/* ---- ORG of one axis ---- */

/* Y runs along the phone only with X out of the way: homed and no further in than Ready */
static bool x_is_out(void)
{
    static EXT_RAM_BSS_ATTR inspect_machine_t m;
    double upp;
    const char *unit;
    const inspect_axis_view_t *x = &s_v.ax[INSPECT_AX_IMPACT];
    inspect_machine_get(&m);
    inspect_axis_scale(INSPECT_AX_IMPACT, &upp, &unit);
    const double past = ((double)x->pos - m.safe_impact) * (m.impact_dir < 0 ? -1 : 1);
    return x->present && x->homed && !x->busy && past <= (strcmp(unit, "mm") == 0 ? 0.2 : 0.02) * upp;
}

static void org_go(bool ok, void *user)
{
    const int role = (int)(intptr_t)user;
    if (!ok || s_m.root == NULL) {
        return;
    }
    const int i = drive_of(role);
    const char *why = hmi_axis_refusal(ECAT_AXIS_HOME, 0);
    if (why) {
        say(why, true);
    } else if (i < 0) {
        say_axis(role, "servo not found: see Settings \xE2\x80\xBA EtherCAT", true);
    } else if (!s_ax.axis[i].enabled) {
        say_axis(role, "servo is off: press Servo On first", true);
    } else if (role == INSPECT_AX_Y && !x_is_out()) {
        say("Home X first and keep it at Ready: the probe may be on the phone", true);
    } else if (!cmd(i, ECAT_AXIS_HOME)) {
        say(hmi_axis_why(), true);
    } else {
        say_axis(role, "is homing", false);
    }
}

static void org_cb(lv_event_t *e)
{
    (void)e;
    hmi_jog_release();
    s_m.on_at = 0;
    const bool x = s_role == INSPECT_AX_IMPACT;
    hmi_confirm(x ? "Home X?" : "Home Y?",
                x ? "Only X moves to its home position. Take the phone away from the probe and keep hands out of the "
                    "machine."
                  : "Only Y moves to its home position. X must be homed and at Ready. Keep hands out of the machine.",
                "ORG", false, org_go, (void *)(intptr_t)s_role);
}

/* ---- The other buttons ---- */

static void all_org_cb(lv_event_t *e)
{
    (void)e;
    hmi_jog_release();
    s_m.on_at = 0;
    hmi_home_ask();
}

/* The two solenoids: both together as a cycle switches them, or one alone to test it */
enum { CLAMP_ALL, CLAMP_1, CLAMP_2 };

static void clamp_cb(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    inspect_view(&s_v);
    panel_status_t p;
    panel_status(&p);
    const bool one = s_v.seq.clamp, two = s_v.seq.fix;
    const bool on = k == CLAMP_ALL ? !(one && two) : k == CLAMP_1 ? !one : !two;
    char t[80];
    if (!p.link_ok) {
        say("IO board not answering: check its power and cable", true);
        return;
    }
    if ((k == CLAMP_ALL ? inspect_hold(on) : inspect_valve(k == CLAMP_2, on)) != ESP_OK) {
        say("The machine is running: press STOP first", true);
        return;
    }
    s_m.clamp_at = lv_tick_get() | 1; /* clamp_poll() says whether it got there */
    s_m.clamp_watch = k == CLAMP_ALL ? 3 : k == CLAMP_1 ? 1 : 2;
    if (k == CLAMP_ALL) {
        const bool wired = panel_out_info(PANEL_OUT_CLAMP).ch >= 0 && panel_out_info(PANEL_OUT_FIX).ch >= 0;
        say(!wired ? "A clamp has no output on the IO board: see Settings > IO" : on ? "Both clamps on" : "Both clamps off",
            !wired);
        return;
    }
    const int ch = panel_out_info(k == CLAMP_1 ? PANEL_OUT_CLAMP : PANEL_OUT_FIX).ch;
    if (ch < 0) {
        snprintf(t, sizeof(t), "Clamp %d has no output on the IO board: see Settings > IO", k);
    } else {
        snprintf(t, sizeof(t), "Clamp %d %s (OUT%d)", k, on ? "on" : "off", ch);
    }
    say(t, ch < 0);
}

/* Where the sensors see clamp k (0, 1): as its solenoid stands? */
static bool clamp_there(const panel_status_t *p, int k)
{
    const bool on = k == 0 ? s_v.seq.clamp : s_v.seq.fix;
    const int b = k == 0 ? PANEL_IN_B1 : PANEL_IN_B3;
    return p->closed[b] == on && p->closed[b + 1] != on;
}

/* After a tap: say when the sensors see the clamps there, or that they do not */
static void clamp_poll(const panel_status_t *p, const panel_cfg_t *cfg)
{
    if (!s_m.clamp_at) {
        return;
    }
    int bad = -1;
    for (int k = 0; k < 2; k++) {
        if ((s_m.clamp_watch & (1 << k)) && !clamp_there(p, k)) {
            bad = k;
        }
    }
    const bool on = (s_m.clamp_watch & 1) ? s_v.seq.clamp : s_v.seq.fix;
    char t[80];
    if (!cfg->clamp_sw || !p->link_ok) {
        s_m.clamp_at = 0;
    } else if (bad < 0) {
        s_m.clamp_at = 0;
        if (s_m.clamp_watch == 3) {
            snprintf(t, sizeof(t), "Both clamps %s", on ? "closed" : "open");
        } else {
            snprintf(t, sizeof(t), "Clamp %d %s", s_m.clamp_watch, on ? "closed" : "open");
        }
        say(t, false);
    } else if (lv_tick_elaps(s_m.clamp_at) > CLAMP_MS) {
        s_m.clamp_at = 0;
        const bool want = bad == 0 ? s_v.seq.clamp : s_v.seq.fix;
        snprintf(t, sizeof(t), "Clamp %d is not %s: check the air and sensor B%d", bad + 1, want ? "closed" : "open",
                 2 * bad + (want ? 1 : 2));
        say(t, true);
    }
}

static void zero_cb(lv_event_t *e)
{
    (void)e;
    inspect_view(&s_v);
    if (!s_v.force_ok) {
        say("No load cell reading", true);
    } else if (inspect_force_zero() != ESP_OK) {
        say("The machine is running: press STOP first", true);
    } else {
        say("Force zeroed. The probe must touch nothing when you do this", false);
    }
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    s_m.on_at = 0;
    hmi_stop_all();
    say("Stopped", false);
}

void hmi_stop_all(void)
{
    hmi_jog_release();
    inspect_view(&s_v);
    if (s_v.seq.busy) {
        inspect_stop();
        return;
    }
    ecat_axes_read(&s_ax);
    for (uint8_t i = 0; s_ax.in_op && i < s_ax.n_axes; i++) {
        if (s_ax.axis[i].available) {
            (void)cmd(i, ECAT_AXIS_STOP);
        }
    }
}

static void sensor_cb(lv_event_t *e)
{
    (void)e;
    panel_cfg_t c;
    panel_cfg_get(&c);
    c.use_watch = !c.use_watch;
    if (panel_cfg_set(&c) != ESP_OK) {
        say("The machine is running: not changed", true);
        return;
    }
    say(c.use_watch ? "Sensor ON: the machine measures only with a phone in the fixture"
                    : "Sensor OFF: the machine measures without checking for a phone",
        false);
}

/* ---- "Wrong way?" ---- */

static void flip_x_cb(bool ok, void *user)
{
    (void)user;
    if (!ok) {
        return;
    }
    static EXT_RAM_BSS_ATTR inspect_machine_t m;
    inspect_machine_get(&m);
    m.impact_dir = m.impact_dir < 0 ? 1 : -1;
    const bool saved = inspect_machine_put(&m) == ESP_OK;
    say(saved ? "X direction changed. Teach Ready and all points again" : "Not changed: the machine is running or the "
                                        "memory is full", !saved);
}

/* Of the axis chosen */
static void flip_cb(lv_event_t *e)
{
    (void)e;
    hmi_jog_release();
    if (s_role == INSPECT_AX_IMPACT) {
        hmi_confirm("Reverse the X axis?",
                    "\"X in\" must move the probe towards the phone. Reverse it only if it moves away. Then teach "
                    "Ready and all 12 points again.",
                    "Reverse", true, flip_x_cb, NULL);
    } else if (hmi_jog_y_known()) {
        hmi_confirm("Y needs no change",
                    "The machine knows the Y direction from the taught points: VOL-UP at one end, FUNCTION at the "
                    "other. If the arrow is still wrong, a point was taught on the wrong key: check it in Teach.",
                    "OK", false, NULL, NULL);
    } else {
        const bool ok = hmi_jog_flip_y() == ESP_OK;
        say(ok ? "Y arrows reversed" : "Not saved: the settings memory is full", !ok);
    }
}

/* ---- Update ---- */

/* What the drive of the axis does, in a few words. @return true for a fault */
static bool state_text(const inspect_axis_view_t *v, char *t, size_t n)
{
    const ecat_axis_status_t *a = NULL;
    for (int i = 0; s_ax.in_op && i < s_ax.n_axes; i++) {
        if (strncmp(s_ax.axis[i].name, v->name, INSPECT_AXIS_NAME_LEN) == 0) {
            a = &s_ax.axis[i];
        }
    }
    if (!s_v.bus_ok || a == NULL || !a->available) {
        snprintf(t, n, "%s", s_v.bus_ok ? "Servo not found" : "EtherCAT not running");
        return false;
    }
    if (a->error != ECAT_AXERR_NONE || v->fault) {
        const char *what = ecat_axis_error_text(a->error != ECAT_AXERR_NONE ? a->error : ECAT_AXERR_FAULT);
        if (v->fault && a->error_code) {
            snprintf(t, n, "%s 0x%04X: press Reset", what, a->error_code);
        } else {
            snprintf(t, n, "%s", what);
        }
        return true;
    }
    snprintf(t, n, "%s", a->job != ECAT_JOB_IDLE ? ecat_axis_job_text(a->job) : v->enabled ? "Ready" : "Servo is off");
    return false;
}

static void axis_update(void)
{
    const inspect_axis_view_t *a = &s_v.ax[s_role];
    const bool there = s_v.bus_ok && a->present;
    double upp;
    const char *unit;
    char t[80];
    inspect_axis_scale(s_role, &upp, &unit);
    hmi_number(t, sizeof(t), 3, upp != 0.0 ? (double)a->pos / upp : 0.0);
    hmi_set_text(s_m.value, there ? t : NONE);
    hmi_set_text(s_m.unit, unit);
    hmi_lamp_set(s_m.lamp_on, there && a->enabled, HMI_SUCCESS);
    hmi_lamp_set(s_m.lamp_home, there && a->homed, HMI_SUCCESS);
    hmi_lamp_set(s_m.lamp_alarm, there && a->fault, HMI_CRITICAL);
    const bool bad = state_text(a, t, sizeof(t));
    hmi_set_text(s_m.state, t);
    lv_obj_set_style_text_color(s_m.state, HMI_C(bad ? HMI_CRITICAL : HMI_TEXT_2), 0);

    const bool on = there && a->enabled;
    lv_obj_set_style_bg_color(s_m.on_btn, HMI_C(on ? HMI_SUCCESS_BG : HMI_WHITE), 0);
    lv_obj_set_style_text_color(s_m.on_label, HMI_C(on ? HMI_SUCCESS : HMI_TEXT), 0);
    lv_obj_set_style_text_color(s_m.reset_label, HMI_C(there && a->fault ? HMI_CRITICAL : HMI_TEXT), 0);
}

static void force_update(void)
{
    char t[24] = NONE;
    if (s_v.force_ok) {
        hmi_number(t, sizeof(t), fabsf(s_v.force_gf) < 999.95f ? 1 : 0, (double)s_v.force_gf);
    }
    hmi_set_text(s_m.force, t);
    const uint32_t c = !s_v.touching ? HMI_TEXT : s_v.force_gf >= INSPECT_GUARD_LIMIT_GF ? HMI_CRITICAL : HMI_CAUTION;
    lv_obj_set_style_text_color(s_m.force, HMI_C(c), 0);
}

static void update(void)
{
    inspect_view(&s_v);
    char t[24];
    snprintf(t, sizeof(t), "%u %s", s_ax.n_axes, s_ax.n_axes == 1 ? "axis" : "axes");
    const bool ok = s_v.bus_ok && s_ax.in_op && s_ax.bus_ok;
    hmi_tag_set(s_m.tag, ok ? t : s_ax.in_op && !s_ax.bus_ok ? "Bus errors" : "No bus", ok ? HMI_SUCCESS_BG : HMI_CAUTION_BG,
                ok ? HMI_SUCCESS : HMI_CAUTION);
    axis_update();
    force_update();
    const bool on[3] = {[CLAMP_ALL] = s_v.seq.clamp && s_v.seq.fix, [CLAMP_1] = s_v.seq.clamp, [CLAMP_2] = s_v.seq.fix};
    panel_cfg_t pc;
    panel_cfg_get(&pc);
    panel_status_t ps;
    panel_status(&ps);
    const bool one = !pc.clamp_sw || clamp_there(&ps, 0), two = !pc.clamp_sw || clamp_there(&ps, 1);
    const bool there[3] = {[CLAMP_ALL] = one && two, [CLAMP_1] = one, [CLAMP_2] = two};
    for (int k = 0; k < 3; k++) { /* green: on, and the sensor sees it closed; amber: on, not seen (yet) */
        const uint32_t bg = !on[k] ? HMI_WHITE : there[k] ? HMI_SUCCESS_BG : HMI_CAUTION_BG;
        lv_obj_set_style_bg_color(lv_obj_get_parent(s_m.clamp[k]), HMI_C(bg), 0);
        lv_obj_set_style_text_color(s_m.clamp[k], HMI_C(!on[k] ? HMI_TEXT : there[k] ? HMI_SUCCESS : HMI_CAUTION), 0);
    }
    clamp_poll(&ps, &pc);
    hmi_switch_set(s_m.sensor_sw, pc.use_watch);
    hmi_jog_pale(s_m.jog, &s_v);
    hmi_strip_update(&s_m.strip, &s_v);
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    ecat_axes_read(&s_ax);
    hmi_jog_poll(say);
    on_poll();
    update();
}

/* ---- What is chosen ---- */

static void show_ways(void)
{
    for (int w = 0; w < 4; w++) {
        const bool y = w == HMI_JOG_UP || w == HMI_JOG_DOWN;
        lv_obj_set_hidden(s_m.jog[w], y != (s_role == INSPECT_AX_Y));
    }
}

static void axis_cb(int index, void *user)
{
    (void)user;
    hmi_jog_release();
    s_role = index == 0 ? INSPECT_AX_IMPACT : INSPECT_AX_Y;
    show_ways();
    say("", false);
}

static void mode_cb(int index, void *user)
{
    (void)user;
    if (index == 0 && hmi_jog_step() != HMI_JOG_HOLD) {
        s_last_step = hmi_jog_step();
    }
    hmi_jog_set_step(index == 0 ? HMI_JOG_HOLD : s_last_step);
    hmi_segmented_set_enabled(s_m.step_seg, index != 0);
    say("", false);
}

static void step_cb(int index, void *user)
{
    (void)user;
    s_last_step = index;
    hmi_jog_set_step(index);
    say("", false);
}

static void speed_cb(int index, void *user)
{
    (void)user;
    hmi_jog_set_speed(index);
    say("", false);
}

/* ---- Layout ---- */

static lv_obj_t *row_box(lv_obj_t *col, int32_t gap, lv_flex_align_t cross)
{
    lv_obj_t *r = hmi_box(col, LV_FLEX_FLOW_ROW, gap);
    lv_obj_set_width(r, LV_PCT(100));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, cross, cross);
    return r;
}

/* A white button as wide as the row leaves; returns its label */
static lv_obj_t *button(lv_obj_t *row, int32_t h, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_control(row, 0, h);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(b, HMI_S(4), 0);
    lv_obj_t *l = hmi_label(b, text, BTN_PX, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return l;
}

static void header_button(lv_obj_t *row, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_control(row, LV_SIZE_CONTENT, HMI_S(40));
    lv_obj_set_style_pad_hor(b, HMI_S(13), 0);
    hmi_label(b, text, BTN_PX, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
}

static void build_header(lv_obj_t *root)
{
    lv_obj_t *row = hmi_page_header(root, "Jog", NULL, HMI_TEXT_2);
    hmi_spacer(row);
    lv_obj_set_style_pad_column(row, HMI_S(7), 0);
    header_button(row, "All Reset", all_reset_cb, NULL);
    header_button(row, "All Servo On", all_servo_cb, (void *)1);
    header_button(row, "All ORG", all_org_cb, NULL);
    header_button(row, "All Servo Off", all_servo_cb, NULL);
    s_m.tag = hmi_tag(row, true);
}

static lv_obj_t *lamp(lv_obj_t *row, const char *text)
{
    lv_obj_t *r = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *l = hmi_lamp(r);
    lv_obj_set_size(l, HMI_S(12), HMI_S(12));
    hmi_label(r, text, HMI_S(14), HMI_REGULAR, HMI_TEXT);
    return l;
}

/* A caption over a value with its unit */
static lv_obj_t *reading(lv_obj_t *row, const char *caption, int32_t px, const char *u, lv_obj_t **unit)
{
    lv_obj_t *c = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0);
    hmi_label(c, caption, TEXT_PX, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *r = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_S(5));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_t *v = hmi_label(r, NONE, px, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *t = hmi_label(r, u, HMI_S(14), HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_bottom(t, px / 8, 0);
    if (unit) {
        *unit = t;
    }
    return v;
}

static void build_axis(lv_obj_t *body)
{
    static const char *const names[] = {"X \xC2\xB7 Impact", "Y \xC2\xB7 Travel"};
    lv_obj_t *col = hmi_box(body, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(col, LEFT_W, LV_PCT(100));
    lv_obj_t *seg = hmi_segmented(col, names, 2, 0, HMI_S(44), s_role == INSPECT_AX_Y, axis_cb, NULL);
    hmi_segmented_set_px(seg, HMI_S(16));

    lv_obj_t *c = hmi_card(col, HMI_S(10), HMI_S(14), 0);
    lv_obj_set_width(c, LV_PCT(100));
    lv_obj_set_flex_grow(c, 1);
    lv_obj_set_flex_align(c, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_t *r = row_box(c, 0, LV_FLEX_ALIGN_END);
    s_m.value = reading(r, "Position", HMI_S(32), "mm", &s_m.unit);
    hmi_spacer(r);
    s_m.force = reading(r, "Force", HMI_S(20), "gf", NULL);
    /* Room for "-999.9", the number at the right of it: a minus sign or one more digit moves nothing else */
    lv_obj_set_width(s_m.force, HMI_S(66));
    lv_label_set_long_mode(s_m.force, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_style_text_align(s_m.force, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_flex_align(lv_obj_get_parent(lv_obj_get_parent(s_m.force)), LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END,
                          LV_FLEX_ALIGN_END); /* the caption over the unit */
    r = row_box(c, HMI_S(16), LV_FLEX_ALIGN_CENTER);
    s_m.lamp_on = lamp(r, "Servo");
    s_m.lamp_home = lamp(r, "Homed");
    s_m.lamp_alarm = lamp(r, "Alarm");
    s_m.state = hmi_label(c, "", HMI_S(14), HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_size(s_m.state, LV_PCT(100), lv_font_get_line_height(hmi_font(HMI_S(14), HMI_REGULAR)));
    lv_label_set_long_mode(s_m.state, LV_LABEL_LONG_MODE_DOTS);

    r = row_box(col, HMI_GAP, LV_FLEX_ALIGN_CENTER);
    s_m.on_label = button(r, BTN_H, "Servo On", servo_cb, (void *)1);
    s_m.on_btn = lv_obj_get_parent(s_m.on_label);
    button(r, BTN_H, "Servo Off", servo_cb, NULL);
    s_m.reset_label = button(r, BTN_H, "Reset", reset_cb, NULL);

    r = row_box(col, HMI_GAP, LV_FLEX_ALIGN_CENTER);
    button(r, BTN_H, "ORG", org_cb, NULL);
    lv_obj_t *b = hmi_filled_button(r, BTN_H, STOP_ORANGE, HMI_S(6));
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 2);
    hmi_icon(b, (hmi_icon_t)(HMI_ICON_STOP | HMI_ICON_FILLED), HMI_S(18), HMI_WHITE);
    hmi_label(b, "STOP", HMI_S(19), HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, stop_cb, LV_EVENT_PRESSED, NULL); /* at the touch, not at the release */
}

/* A selector with its caption at the left */
static lv_obj_t *choice(lv_obj_t *col, const char *caption, const char *const *labels, int n, int selected, hmi_seg_cb_t cb)
{
    lv_obj_t *r = row_box(col, HMI_S(6), LV_FLEX_ALIGN_CENTER);
    lv_obj_t *l = hmi_label(r, caption, TEXT_PX, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(l, CAPTION_W);
    lv_obj_t *seg = hmi_segmented(r, labels, n, 0, SEG_H, selected, cb, NULL);
    lv_obj_set_width(seg, 0);
    lv_obj_set_flex_grow(seg, 1);
    hmi_segmented_set_px(seg, HMI_S(14));
    return seg;
}

static void jog_button(lv_obj_t *row, hmi_jog_way_t way, const char *text, const char *sub)
{
    lv_obj_t *b = hmi_filled_button(row, LV_PCT(100), way == HMI_JOG_IN ? AMBER : HMI_ACCENT, HMI_S(8));
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(b, HMI_S(3), 0);
    hmi_jog_arrow(b, way, HMI_S(34), HMI_WHITE);
    hmi_label(b, text, HMI_S(18), HMI_SEMIBOLD, HMI_WHITE);
    hmi_label(b, sub, HMI_S(12), HMI_REGULAR, HMI_WHITE);
    hmi_jog_attach(b, way, say);
    s_m.jog[way] = b;
}

static void build_jog(lv_obj_t *body)
{
    static const char *const modes[] = {"Continuous", "Step"};
    lv_obj_t *col = hmi_box(body, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(col, 0, LV_PCT(100));
    lv_obj_set_flex_grow(col, 1);
    const bool hold = hmi_jog_step() == HMI_JOG_HOLD;
    if (!hold) {
        s_last_step = hmi_jog_step(); /* set on the Teach page */
    }
    choice(col, "Mode", modes, 2, hold ? 0 : 1, mode_cb);
    s_m.step_seg = choice(col, "Step", hmi_jog_step_labels(), HMI_JOG_HOLD, s_last_step, step_cb);
    hmi_segmented_set_enabled(s_m.step_seg, !hold);
    choice(col, "Speed", hmi_jog_speed_labels, HMI_JOG_SPEEDS, hmi_jog_speed(), speed_cb);

    lv_obj_t *r = row_box(col, HMI_S(10), LV_FLEX_ALIGN_CENTER);
    lv_obj_set_flex_grow(r, 1);
    jog_button(r, HMI_JOG_OUT, "X out", "off the key");
    jog_button(r, HMI_JOG_IN, "X in", "onto the key");
    jog_button(r, HMI_JOG_UP, "Y up", "to VOL-UP");
    jog_button(r, HMI_JOG_DOWN, "Y down", "to FUNCTION");
    show_ways();

    r = row_box(col, HMI_GAP, LV_FLEX_ALIGN_CENTER);
    static const char *const clamps[] = {[CLAMP_ALL] = "Clamp all", [CLAMP_1] = "Clamp 1", [CLAMP_2] = "Clamp 2"};
    for (int k = 0; k < 3; k++) {
        s_m.clamp[k] = button(r, HMI_S(44), clamps[k], clamp_cb, (void *)(intptr_t)k);
    }
    button(r, HMI_S(44), "Zero", zero_cb, NULL);
    lv_obj_t *s = hmi_control(r, HMI_S(112), HMI_S(44));
    lv_obj_set_style_pad_hor(s, HMI_S(8), 0);
    lv_obj_set_flex_align(s, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(s, "Sensor", HMI_S(14), HMI_REGULAR, HMI_TEXT);
    s_m.sensor_sw = hmi_switch(s, true);
    lv_obj_add_event_cb(s, sensor_cb, LV_EVENT_CLICKED, NULL);
}

static void build(lv_obj_t *root)
{
    build_header(root);
    lv_obj_t *body = hmi_box(root, LV_FLEX_FLOW_ROW, HMI_S(14));
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);
    build_axis(body);
    build_jog(body);

    lv_obj_t *r = row_box(root, HMI_GAP, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *grow = hmi_box(r, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_width(grow, 0);
    lv_obj_set_flex_grow(grow, 1);
    hmi_strip_create(&s_m.strip, grow);
    lv_obj_t *f = hmi_control(r, LV_SIZE_CONTENT, HMI_S(28));
    lv_obj_set_style_pad_hor(f, HMI_S(10), 0);
    lv_obj_set_ext_click_area(f, HMI_S(6));
    hmi_label(f, "Wrong way?", HMI_S(12), HMI_REGULAR, HMI_TEXT_2);
    lv_obj_add_event_cb(f, flip_cb, LV_EVENT_CLICKED, NULL);
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    hmi_jog_release(); /* leaving the page while a button is held */
    if (s_m.poll) {
        lv_timer_delete(s_m.poll);
    }
    memset(&s_m, 0, sizeof(s_m));
}

void hmi_page_manual_create(lv_obj_t *page, hmi_manual_view_t view)
{
    s_view = view;
    lv_obj_t *root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(root, LV_PCT(100), LV_PCT(100));
    if (view == HMI_MANUAL_TEACH) {
        hmi_teach_create(root);
        return;
    }
    memset(&s_m, 0, sizeof(s_m));
    s_m.root = root;
    lv_obj_add_event_cb(root, deleted_cb, LV_EVENT_DELETE, NULL);
    ecat_axes_read(&s_ax);
    inspect_view(&s_v);
    build(root);
    hmi_jog_poll(say); /* a stop of the guard from before this page is not news */
    say("", false);
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}

/* After the event that asked for it: the old view (and the button that was tapped) is deleted. */
static void open_async(void *arg)
{
    s_view = (hmi_manual_view_t)(intptr_t)arg;
    hmi_shell_reshow(s_view == HMI_MANUAL_TEACH ? HMI_PAGE_TEACH : HMI_PAGE_JOG);
}

void hmi_manual_open(hmi_manual_view_t view)
{
    lv_async_call(open_async, (void *)(intptr_t)view);
}
