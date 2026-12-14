/*
 * Manual (mockup Manual.dc.html, own rail item on the 4" layout): pick an axis, see its position and
 * drive state, switch the servo on/off, reset alarms, home, and jog it (continuous or by steps).
 * v3 (user, 2026-12-08: the Windows 11 look): a caption left of each SelectorBar, jog buttons with
 * a minus and a plus icon; 18 px text and 54 px buttons since the first trial on the machine.
 * Step and Speed are shared with the jog buttons of Teaching, which sets them too (its Step button).
 * The header acts on every drive of the bus (user, 2026-12-05 .. 12-06, short names to save room):
 * All reset (as Reset on Main and the panel: leaves a stopped run's error, clears the alarm of every
 * drive), All on (resets a drive fault first, as homing does, and says which drive stayed off), All ORG
 * (the machine's homing, as ORG on Main: Impact first, then X and A, all three to Ready; asks first)
 * and All off.
 *
 * Axes come from ecat_axes_read() (the drives of the accepted topology, bus in OP); commands go
 * through ecat_axis_command(). Continuous jog is hold-to-run: the command is repeated every
 * JOG_REFRESH_MS while the button is held, and the cyclic task stops the axis by itself if the
 * repetition stops (ECAT_JOG_DEADMAN_MS), e.g. when the panel freezes or a release is lost.
 *
 * Units (hmi_axis.c): the axis' Unit of Settings > Servo (mm and mm/s, or deg and deg/s) once its
 * Distance/Rev is set, else motor revolutions and rpm. Pulse/Rev comes from the drive (0x608F, 0x6091, 0x6092); if it reports
 * none, HMI_ASSUMED_UNITS_PER_REV is used and the page says so.
 * Speeds: Low 10 and Mid 60 rpm, High is the axis' "Jog speed (high)", all limited by its Max
 * speed; moves ramp with its Acc/Dec times (hmi_axis_cmd()).
 * The Teaching view lives in hmi_page_teach.c.
 *
 * Brake (user, 2026-12-09): with the axis of the IO board's motor brake selected (panel.h, the Z axis
 * of the second machine), a hold-to-run "Release brake" button under the jog buttons opens it with the
 * servo off (hmi_brake.c); with the servo on it is open anyway.
 */

#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "ecat_axis.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_params.h"
#include "panel.h"

#define POLL_MS               50
#define JOG_REFRESH_MS        100
/* Two columns in the 692 x 362 body of the 4" screen (user, 2026-11-26: bare hands, 64 px
 * controls): left the axis, its position and the drive buttons; right the jog settings and the
 * two jog buttons. Pulses, drive error and Move to are left out (Teaching has Go to). */
#define LEFT_W                HMI_S(284)
#define SEG_H                 HMI_S(40)
#define SEG_CAPTION_W         HMI_S(52) /* Mode, Step, Speed left of their SelectorBar */
#define JOG_ICON              HMI_S(36)
#define NOTICE_MS             4000
#define ALL_ON_MS             5000 /* All servo on gives up on a drive still in fault after this */

static const double s_steps[] = {0.01, 0.1, 1.0, 10.0}; /* in the axis' position unit (mm or rev) */
const char *const hmi_jog_step_labels[HMI_JOG_STEPS] = {"0.01", "0.1", "1.0", "10"};
static const double s_speeds_rpm[] = {10.0, 60.0}; /* Low, Mid; High comes from the axis settings */
const char *const hmi_jog_speed_labels[HMI_JOG_SPEEDS] = {"Low", "Mid", "High"};
static const char *const s_mode_labels[] = {"Continuous", "Step"};

enum { MODE_CONTINUOUS, MODE_STEP };
enum { SPEED_LOW, SPEED_MID, SPEED_HIGH };

/* Operator choices: kept while the firmware runs, like the mockup. */
static hmi_manual_view_t s_view = HMI_MANUAL_JOG;
static int s_axis_sel;
static int s_mode = MODE_STEP;
static int s_step = 1;
static int s_speed = 1;

static struct {
    lv_obj_t *page;
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_timer_t *jog_timer;
    int jog_dir;
    /* Layout signature: rebuild when the axes change */
    bool in_op;
    uint8_t n_axes;
    char names[ECAT_MAX_AXES][ECAT_TOPO_NAME_LEN];
    /* Widgets of the jog view */
    lv_obj_t *status_tag;
    lv_obj_t *axis_name; /* label of the axis combo */
    lv_obj_t *pos_value;
    lv_obj_t *pos_unit;
    lv_obj_t *step_seg;
    lv_obj_t *speed_seg;
    lv_obj_t *lamp_on, *lamp_homed, *lamp_alarm;
    lv_obj_t *message;
    lv_obj_t *servo_label;
    lv_obj_t *plus_label, *minus_label;
    lv_obj_t *plus_btn, *minus_btn;
    lv_obj_t *hint;
    lv_obj_t *brake; /* hold-to-run brake button, NULL without a brake; shown for its axis */
    /* All servo on / off: what they did, shown on the message line for NOTICE_MS */
    char notice[64];
    bool notice_bad;
    uint32_t notice_at;  /* 0: none */
    uint32_t all_on_at;  /* All servo on waiting for fault resets, 0: not */
} s_m;

static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax; /* snapshot, ~1 KB, PSRAM: not on the LVGL stack */
static EXT_RAM_BSS_ATTR inspect_view_t s_iv;    /* All reset / All ORG: the machine's run */

static void build(void);

/* ---- Helpers ---- */

#define set_text hmi_set_text

static const ecat_axis_status_t *cur(void)
{
    return (s_axis_sel >= 0 && s_axis_sel < s_ax.n_axes) ? &s_ax.axis[s_axis_sel] : NULL;
}

static void scale(const ecat_axis_status_t *a, hmi_scale_t *sc)
{
    hmi_axis_scale(a->name, a->units_per_rev, sc);
}

double hmi_manual_step(void)
{
    return s_steps[s_step];
}

int hmi_manual_step_index(void)
{
    return s_step;
}

void hmi_manual_set_step(int index)
{
    if (index >= 0 && index < HMI_JOG_STEPS) {
        s_step = index;
    }
}

int hmi_manual_speed_index(void)
{
    return s_speed;
}

void hmi_manual_set_speed(int index)
{
    if (index >= 0 && index < HMI_JOG_SPEEDS) {
        s_speed = index;
    }
}

static double speed_rpm(const char *axis_name, int which)
{
    machine_axis_cfg_t cfg;
    machine_axis_get(axis_name, &cfg);
    double v = which == SPEED_HIGH ? cfg.jog_high_rpm : s_speeds_rpm[which];
    if (v > cfg.jog_high_rpm) {
        v = cfg.jog_high_rpm;
    }
    return v < cfg.max_rpm ? v : cfg.max_rpm;
}

double hmi_manual_speed_rpm(const char *axis_name)
{
    return speed_rpm(axis_name, s_speed);
}

static void send(uint8_t code, int8_t dir, int32_t position, double rpm)
{
    const ecat_axis_status_t *a = cur();
    const char *why = hmi_axis_refusal(code, dir);
    if (a && why) {
        set_text(s_m.message, why); /* a run or the emergency stop (review, 2026-12-13) */
    } else if (a && !hmi_axis_cmd(s_axis_sel, a->name, a->units_per_rev, code, dir, position, rpm)) {
        set_text(s_m.message, "Command not sent: queue full");
    }
}

/* ---- Jog ---- */

static void jog_send(void)
{
    const ecat_axis_status_t *a = cur();
    if (a && s_m.jog_dir) {
        send(ECAT_AXIS_JOG, (int8_t)s_m.jog_dir, 0, hmi_manual_speed_rpm(a->name));
    }
}

static void jog_timer_cb(lv_timer_t *t)
{
    (void)t;
    jog_send();
}

static void jog_stop(void)
{
    if (s_m.jog_timer) {
        lv_timer_delete(s_m.jog_timer);
        s_m.jog_timer = NULL;
    }
    if (s_m.jog_dir) {
        s_m.jog_dir = 0;
        send(ECAT_AXIS_JOG, 0, 0, 0);
    }
}

static void jog_event_cb(lv_event_t *e)
{
    const int dir = (int)(intptr_t)lv_event_get_user_data(e);
    const lv_event_code_t code = lv_event_get_code(e);
    const ecat_axis_status_t *a = cur();
    if (a == NULL) {
        return;
    }
    if (s_mode == MODE_CONTINUOUS) {
        if (code == LV_EVENT_PRESSED) {
            jog_stop();
            s_m.jog_dir = dir;
            jog_send();
            s_m.jog_timer = lv_timer_create(jog_timer_cb, JOG_REFRESH_MS, NULL);
        } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
            jog_stop();
        }
    } else if (code == LV_EVENT_CLICKED) {
        hmi_scale_t sc;
        scale(a, &sc);
        send(ECAT_AXIS_MOVE_REL, 0, hmi_from_pos(&sc, dir * s_steps[s_step]), hmi_manual_speed_rpm(a->name));
    }
}

/* ---- Buttons ---- */

static void servo_cb(lv_event_t *e)
{
    (void)e;
    const ecat_axis_status_t *a = cur();
    if (a) {
        send(a->enabled ? ECAT_AXIS_DISABLE : ECAT_AXIS_ENABLE, 0, 0, 0);
    }
}

static void home_cb(lv_event_t *e)
{
    (void)e;
    send(ECAT_AXIS_HOME, 0, 0, 0);
}

static void stop_cb(lv_event_t *e)
{
    (void)e;
    jog_stop();
    send(ECAT_AXIS_STOP, 0, 0, 0);
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    send(ECAT_AXIS_RESET, 0, 0, 0);
}

static void open_ethercat_cb(lv_event_t *e)
{
    (void)e;
    hmi_settings_open_ethercat();
}

static void update(void);

/* ---- All axes: servo on / off ---- */

/* ms since a time stamp taken as lv_tick_get() | 1; signed, so the stamp may be 1 ms ahead (the | 1
 * makes 0 mean "none"), where lv_tick_elaps() would wrap to almost 2^32 */
static int32_t since(uint32_t t)
{
    return (int32_t)(lv_tick_get() - t);
}

static bool in_fault(const ecat_axis_status_t *a)
{
    return a->cia_state == ECAT_CIA_FAULT || a->cia_state == ECAT_CIA_FAULT_REACTION;
}

static void notice(const char *text, bool bad)
{
    strlcpy(s_m.notice, text, sizeof(s_m.notice));
    s_m.notice_bad = bad;
    s_m.notice_at = lv_tick_get() | 1;
    update();
}

/* One step of All servo on: servo on for every available drive that is off and idle; a drive in fault
 * gets a fault reset first (as homing does), then servo on once the reset is through.
 * @return true when every available drive is on */
static bool all_on_step(bool first)
{
    bool all = true, queued = true;
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        if (!a->available || a->enabled) {
            continue;
        }
        all = false;
        if (a->job != ECAT_JOB_IDLE) {
            continue; /* resetting or switching on */
        }
        if (in_fault(a)) {
            if (first) {
                queued = hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_RESET, 0, 0, 0) && queued;
            }
        } else {
            queued = hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_ENABLE, 0, 0, 0) && queued;
        }
    }
    if (!queued) {
        notice("Command not sent: queue full", true);
    }
    return all;
}

/* The drives that are available and still off, as "AX1, AX3" */
static void names_off(char *t, size_t n)
{
    t[0] = '\0';
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        if (a->available && !a->enabled) {
            if (t[0]) {
                strlcat(t, ", ", n);
            }
            strlcat(t, a->name, n);
        }
    }
}

/* Poll: follow All servo on until every drive is on, or give up */
static void all_on_poll(void)
{
    if (!s_m.all_on_at) {
        return;
    }
    char t[64], names[40];
    const char *why = hmi_axis_refusal(ECAT_AXIS_ENABLE, 0);
    if (why) {
        s_m.all_on_at = 0; /* a run started or the emergency stop meanwhile: give up */
        notice(why, true);
    } else if (all_on_step(false)) {
        s_m.all_on_at = 0;
        notice("Servo on: every axis", false);
    } else if (since(s_m.all_on_at) > ALL_ON_MS) {
        s_m.all_on_at = 0;
        names_off(names, sizeof(names));
        snprintf(t, sizeof(t), "Still off: %s", names);
        notice(t, true);
    }
}

static void all_on_cb(lv_event_t *e)
{
    (void)e;
    const char *why = hmi_axis_refusal(ECAT_AXIS_ENABLE, 0);
    if (why) {
        notice(why, true); /* a run or the emergency stop (review, 2026-12-13) */
        return;
    }
    ecat_axes_read(&s_ax);
    if (all_on_step(true)) {
        notice("Every servo is on already", false);
        return;
    }
    s_m.all_on_at = lv_tick_get() | 1;
    notice("Switching every servo on...", false);
}

static void all_off_cb(lv_event_t *e)
{
    (void)e;
    jog_stop();
    s_m.all_on_at = 0;
    const char *why = hmi_axis_refusal(ECAT_AXIS_DISABLE, 0);
    if (why) {
        notice(why, true);
        return;
    }
    ecat_axes_read(&s_ax);
    bool queued = true;
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        queued = hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_DISABLE, 0, 0, 0) && queued;
    }
    notice(queued ? "Servo off: every axis" : "Command not sent: queue full", !queued);
}

/* ---- All axes: reset, ORG ---- */

static void all_reset_cb(lv_event_t *e)
{
    (void)e;
    inspect_view(&s_iv);
    if (s_iv.emergency) {
        notice("Release the emergency stop first", true);
        return;
    }
    if (s_iv.seq.busy) {
        notice("Not while a run is in progress", true);
        return;
    }
    jog_stop();
    s_m.all_on_at = 0;
    ecat_axes_read(&s_ax); /* before the reset: which drives were in alarm */
    inspect_reset();       /* the run's error; the machine's three axes get their reset there too */
    char names[40] = "", t[64];
    bool queued = true;
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        if (!a->available || (!in_fault(a) && a->error == ECAT_AXERR_NONE)) {
            continue;
        }
        queued = hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_RESET, 0, 0, 0) && queued;
        if (names[0]) {
            strlcat(names, ", ", sizeof(names));
        }
        strlcat(names, a->name, sizeof(names));
    }
    if (!queued) {
        snprintf(t, sizeof(t), "Command not sent: queue full");
    } else if (names[0]) {
        snprintf(t, sizeof(t), "Reset: %s", names);
    } else {
        snprintf(t, sizeof(t), "Reset: no axis in alarm");
    }
    notice(t, !queued);
}

static void all_home_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (!ok) {
        return;
    }
    jog_stop();
    s_m.all_on_at = 0;
    const inspect_request_t rq = {.run = INSPECT_RUN_HOME, .point = -1};
    const char *why = "";
    const inspect_err_t err = inspect_run(&rq, &why);
    char t[64];
    if (err == INSPECT_ERR_NONE) {
        snprintf(t, sizeof(t), "Homing: Impact first, then X and A");
    } else {
        snprintf(t, sizeof(t), "%s%s%s", inspect_err_text(err), why && *why ? ": " : "", why ? why : "");
    }
    notice(t, err != INSPECT_ERR_NONE);
}

static void all_home_cb(lv_event_t *e)
{
    (void)e;
    jog_stop();
    hmi_confirm("Home all axes?",
                "The servos switch on. Impact homes first and backs off to Ready, then X and A home and go to "
                "Ready. Keep hands out of the machine.",
                "Home", false, all_home_confirm_cb, NULL);
}

static void axis_pick_cb(int index, void *user)
{
    (void)user;
    jog_stop();
    s_axis_sel = index;
    update();
}

/* Axis combo: the list of axes on a roller (any number of axes, big touch targets). */
static void axis_combo_cb(lv_event_t *e)
{
    (void)e;
    static char opts[ECAT_MAX_AXES * (ECAT_TOPO_NAME_LEN + 1)];
    opts[0] = '\0';
    for (uint8_t i = 0; i < s_m.n_axes; i++) {
        if (i) {
            strlcat(opts, "\n", sizeof(opts));
        }
        strlcat(opts, s_m.names[i], sizeof(opts));
    }
    hmi_choice("Axis", opts, s_axis_sel, axis_pick_cb, NULL);
}

static void mode_pick_cb(int index, void *user)
{
    (void)user;
    jog_stop();
    s_mode = index;
    hmi_segmented_set_enabled(s_m.step_seg, s_mode == MODE_STEP);
    update();
}

static void step_pick_cb(int index, void *user)
{
    (void)user;
    s_step = index;
    update();
}

static void speed_pick_cb(int index, void *user)
{
    (void)user;
    s_speed = index;
    update();
}

/* ---- Update ---- */

static void update(void)
{
    const ecat_axis_status_t *a = cur();
    if (a == NULL || s_m.pos_value == NULL) {
        return;
    }
    char t[96];
    hmi_scale_t sc;
    scale(a, &sc);

    snprintf(t, sizeof(t), "%u axes", s_ax.n_axes);
    hmi_tag_set(s_m.status_tag, s_ax.bus_ok ? t : "Bus errors", s_ax.bus_ok ? HMI_SUCCESS_BG : HMI_CRITICAL_BG,
                s_ax.bus_ok ? HMI_SUCCESS : HMI_CRITICAL);

    set_text(s_m.axis_name, a->name);
    snprintf(t, sizeof(t), "%.3f", hmi_to_pos(&sc, a->position));
    set_text(s_m.pos_value, t);
    set_text(s_m.pos_unit, sc.pos);

    const bool alarm = a->cia_state == ECAT_CIA_FAULT || a->cia_state == ECAT_CIA_FAULT_REACTION;
    hmi_lamp_set(s_m.lamp_on, a->enabled, HMI_SUCCESS);
    hmi_lamp_set(s_m.lamp_homed, a->homed, HMI_SUCCESS);
    hmi_lamp_set(s_m.lamp_alarm, alarm, HMI_CRITICAL);

    if (!a->available) {
        strlcpy(t, "Drive unavailable", sizeof(t));
    } else if (a->error != ECAT_AXERR_NONE) {
        if (a->error == ECAT_AXERR_FAULT && a->error_code) {
            snprintf(t, sizeof(t), "%s 0x%04X", ecat_axis_error_text(a->error), a->error_code);
        } else {
            strlcpy(t, ecat_axis_error_text(a->error), sizeof(t));
        }
    } else if (a->job != ECAT_JOB_IDLE) {
        strlcpy(t, ecat_axis_job_text(a->job), sizeof(t));
    } else {
        strlcpy(t, a->enabled ? "Ready" : "Servo off", sizeof(t));
    }
    bool bad = a->error != ECAT_AXERR_NONE;
    if (s_m.notice_at && !s_m.all_on_at && since(s_m.notice_at) > NOTICE_MS) {
        s_m.notice_at = 0;
    }
    if (s_m.notice_at) { /* All servo on / off said something: it stands for a moment */
        strlcpy(t, s_m.notice, sizeof(t));
        bad = s_m.notice_bad;
    }
    set_text(s_m.message, t);
    lv_obj_set_style_text_color(s_m.message, HMI_C(bad ? HMI_CRITICAL : HMI_TEXT_2), 0);

    set_text(s_m.servo_label, a->enabled ? "Servo off" : "Servo on");

    const lv_opa_t opa = a->enabled ? LV_OPA_COVER : LV_OPA_40;
    lv_obj_set_style_opa(s_m.plus_btn, opa, 0);
    lv_obj_set_style_opa(s_m.minus_btn, opa, 0);
    const double v = hmi_rpm_to_speed(&sc, speed_rpm(a->name, s_speed));
    if (s_mode == MODE_STEP) {
        snprintf(t, sizeof(t), "Tap: %s %s at %.*f %s", hmi_jog_step_labels[s_step], sc.pos, sc.speed_decimals, v, sc.speed);
    } else {
        snprintf(t, sizeof(t), "Hold to move at %.*f %s", sc.speed_decimals, v, sc.speed);
    }
    set_text(s_m.hint, t);
    const char *brake_axis = panel_brake_axis();
    hmi_show(s_m.brake, brake_axis && strcmp(a->name, brake_axis) == 0);
}

static bool layout_changed(void)
{
    if (s_ax.in_op != s_m.in_op || s_ax.n_axes != s_m.n_axes) {
        return true;
    }
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        if (strcmp(s_ax.axis[i].name, s_m.names[i]) != 0) {
            return true;
        }
    }
    return false;
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    ecat_axes_read(&s_ax);
    if (layout_changed()) {
        build();
        return;
    }
    all_on_poll();
    update();
}

/* ---- Layout ---- */

static lv_obj_t *column(lv_obj_t *body, int32_t w)
{
    lv_obj_t *col = hmi_box(body, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_height(col, LV_PCT(100));
    if (w > 0) {
        lv_obj_set_width(col, w);
    } else {
        lv_obj_set_flex_grow(col, 1);
    }
    return col;
}

static lv_obj_t *button_row(lv_obj_t *col)
{
    lv_obj_t *row = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(row, LV_PCT(100));
    return row;
}

static lv_obj_t *action_button(lv_obj_t *row, const char *text, lv_event_cb_t cb)
{
    lv_obj_t *b = hmi_control(row, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_t *l = hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return l;
}

static lv_obj_t *jog_button(lv_obj_t *row, int dir, lv_obj_t **label)
{
    lv_obj_t *b = hmi_filled_button(row, LV_PCT(100), HMI_ACCENT, HMI_S(8));
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    *label = hmi_icon(b, (hmi_icon_t)((dir < 0 ? HMI_ICON_MINUS : HMI_ICON_PLUS) | HMI_ICON_FILLED), JOG_ICON, HMI_WHITE);
    lv_obj_add_event_cb(b, jog_event_cb, LV_EVENT_PRESSED, (void *)(intptr_t)dir);
    lv_obj_add_event_cb(b, jog_event_cb, LV_EVENT_RELEASED, (void *)(intptr_t)dir);
    lv_obj_add_event_cb(b, jog_event_cb, LV_EVENT_PRESS_LOST, (void *)(intptr_t)dir);
    lv_obj_add_event_cb(b, jog_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)dir);
    return b;
}

/* A SelectorBar with its caption at the left */
static lv_obj_t *seg_row(lv_obj_t *col, const char *caption, const char *const *labels, int n, int selected,
                         hmi_seg_cb_t cb)
{
    lv_obj_t *row = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(row, LV_PCT(100));
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *l = hmi_label(row, caption, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(l, SEG_CAPTION_W);
    lv_obj_t *seg = hmi_segmented(row, labels, n, 0, SEG_H, selected, cb, NULL);
    lv_obj_set_width(seg, 0);
    lv_obj_set_flex_grow(seg, 1);
    return seg;
}


lv_obj_t *hmi_manual_header(lv_obj_t *root, hmi_manual_view_t view)
{
    lv_obj_t *row = hmi_page_header(root, view == HMI_MANUAL_TEACH ? "Teaching" : "Manual", NULL, HMI_TEXT_2);
    hmi_spacer(row);
    return row;
}

static void header_button(lv_obj_t *row, const char *text, lv_event_cb_t cb)
{
    lv_obj_t *b = hmi_control(row, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(b, HMI_S(12), 0);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
}

static void header(void)
{
    lv_obj_t *row = hmi_manual_header(s_m.root, HMI_MANUAL_JOG);
    lv_obj_set_style_pad_column(row, HMI_S(6), 0);
    if (s_ax.in_op && s_ax.n_axes > 0) { /* every drive of the bus at once, in the order of use */
        header_button(row, "All reset", all_reset_cb);
        header_button(row, "All on", all_on_cb);
        header_button(row, "All ORG", all_home_cb);
        header_button(row, "All off", all_off_cb);
    }
    s_m.status_tag = hmi_tag(row, true);
}

static void build_no_axes(void)
{
    hmi_tag_set(s_m.status_tag, s_ax.in_op ? "No drives" : "Not in OP", HMI_CAUTION_BG, HMI_CAUTION);
    hmi_info_card(s_m.root, "No axes to move",
                  s_ax.in_op ? "The accepted topology has no servo or stepper drive."
                             : "The EtherCAT bus is not in OP. Scan the bus and accept the topology in "
                               "Settings \xE2\x80\xBA EtherCAT.",
                  "Open EtherCAT settings", open_ethercat_cb);
}

static void build_jog(void)
{
    lv_obj_t *body = hmi_box(s_m.root, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);

    /* Left: axis, position and state, drive buttons */
    lv_obj_t *left = column(body, LEFT_W);
    lv_obj_t *combo = hmi_control(left, LV_PCT(100), HMI_BTN_H);
    lv_obj_set_flex_align(combo, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(combo, HMI_S(14), 0);
    s_m.axis_name = hmi_label(combo, s_ax.axis[s_axis_sel].name, HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    hmi_icon(combo, HMI_ICON_CHEVRON_DOWN, HMI_S(16), HMI_TEXT_2);
    lv_obj_add_event_cb(combo, axis_combo_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *c = hmi_card(left, HMI_S(14), HMI_S(16), HMI_S(10));
    lv_obj_set_width(c, LV_PCT(100));
    lv_obj_set_flex_grow(c, 1);
    hmi_label(c, "Position", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *big = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_flex_align(big, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    s_m.pos_value = hmi_label(big, "", HMI_S(34), HMI_SEMIBOLD, HMI_TEXT);
    s_m.pos_unit = hmi_label(big, "rev", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_bottom(s_m.pos_unit, HMI_S(5), 0);
    lv_obj_t *lamps = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_S(16));
    lv_obj_set_flex_align(lamps, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    static const char *const lamp_names[] = {"Servo", "Homed", "Alarm"};
    lv_obj_t **lamp_obj[] = {&s_m.lamp_on, &s_m.lamp_homed, &s_m.lamp_alarm};
    for (int i = 0; i < 3; i++) {
        lv_obj_t *l = hmi_box(lamps, LV_FLEX_FLOW_ROW, HMI_S(6));
        lv_obj_set_flex_align(l, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        *lamp_obj[i] = hmi_lamp(l);
        hmi_label(l, lamp_names[i], HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT);
    }
    hmi_spacer(c);
    s_m.message = hmi_label(c, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_m.message, LV_PCT(100));
    lv_label_set_long_mode(s_m.message, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.message, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));

    lv_obj_t *row = button_row(left);
    s_m.servo_label = action_button(row, "Servo on", servo_cb);
    action_button(row, "Home", home_cb);
    row = button_row(left);
    lv_obj_t *stop = hmi_filled_button(row, HMI_BTN_H, HMI_CRITICAL, HMI_S(6));
    lv_obj_set_width(stop, 0);
    lv_obj_set_flex_grow(stop, 1);
    lv_obj_set_style_pad_column(stop, HMI_S(8), 0);
    hmi_icon(stop, (hmi_icon_t)(HMI_ICON_STOP | HMI_ICON_FILLED), HMI_S(18), HMI_WHITE);
    hmi_label(stop, "Stop", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(stop, stop_cb, LV_EVENT_CLICKED, NULL);
    action_button(row, "Reset", reset_cb);

    /* Right: mode, step and speed, then the jog buttons and what a tap does */
    lv_obj_t *right = column(body, 0);
    lv_obj_set_style_pad_row(right, HMI_S(10), 0);
    seg_row(right, "Mode", s_mode_labels, 2, s_mode, mode_pick_cb);
    s_m.step_seg = seg_row(right, "Step", hmi_jog_step_labels, HMI_JOG_STEPS, s_step, step_pick_cb);
    hmi_segmented_set_enabled(s_m.step_seg, s_mode == MODE_STEP);
    s_m.speed_seg = seg_row(right, "Speed", hmi_jog_speed_labels, HMI_JOG_SPEEDS, s_speed, speed_pick_cb);
    lv_obj_t *jog = hmi_box(right, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_width(jog, LV_PCT(100));
    lv_obj_set_flex_grow(jog, 1);
    s_m.minus_btn = jog_button(jog, -1, &s_m.minus_label);
    s_m.plus_btn = jog_button(jog, +1, &s_m.plus_label);
    s_m.brake = hmi_brake_button(right, LV_PCT(100), HMI_BTN_H, notice);
    hmi_show(s_m.brake, false); /* update() shows it for its axis */
    s_m.hint = hmi_label(right, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_m.hint, LV_PCT(100));
    lv_obj_set_style_text_align(s_m.hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_m.hint, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_m.hint, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
}

/* (Re)build the page for the current axes. Runs from the shell or the poll timer, never from an
 * event of an object it deletes. */
static void build(void)
{
    jog_stop();
    lv_obj_t *page = s_m.page;
    lv_obj_t *root = s_m.root;
    lv_timer_t *poll = s_m.poll;
    memset(&s_m, 0, sizeof(s_m));
    s_m.page = page;
    s_m.root = root;
    s_m.poll = poll;
    lv_obj_clean(s_m.root);

    s_m.in_op = s_ax.in_op;
    s_m.n_axes = s_ax.n_axes;
    for (uint8_t i = 0; i < s_ax.n_axes; i++) {
        strlcpy(s_m.names[i], s_ax.axis[i].name, sizeof(s_m.names[i]));
    }
    if (s_axis_sel >= s_ax.n_axes) {
        s_axis_sel = 0;
    }

    header();
    if (!s_ax.in_op || s_ax.n_axes == 0) {
        build_no_axes();
    } else {
        build_jog();
        update();
    }
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    jog_stop(); /* leaving the page while a jog button is held */
    if (s_m.poll) {
        lv_timer_delete(s_m.poll);
    }
    memset(&s_m, 0, sizeof(s_m));
}

static lv_obj_t *s_page; /* the shell's page area while Manual is shown */

static void page_deleted_cb(lv_event_t *e)
{
    (void)e;
    s_page = NULL;
}

static void create_view(lv_obj_t *page)
{
    lv_obj_t *root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(root, page_deleted_cb, LV_EVENT_DELETE, NULL);
    s_page = page;
    if (s_view == HMI_MANUAL_TEACH) {
        hmi_teach_create(root);
        return;
    }
    memset(&s_m, 0, sizeof(s_m));
    s_m.page = page;
    s_m.root = hmi_box(root, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_m.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_m.root, deleted_cb, LV_EVENT_DELETE, NULL);
    ecat_axes_read(&s_ax);
    build();
    s_m.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}

void hmi_page_manual_create(lv_obj_t *page, hmi_manual_view_t view)
{
    s_view = view;
    create_view(page);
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
