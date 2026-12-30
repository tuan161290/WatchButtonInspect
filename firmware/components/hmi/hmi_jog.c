/*
 * The jog of the two MANUAL pages, Jog (hmi_page_manual.c) and Teach (hmi_page_teach.c): the step or
 * "Hold", the speed, and the buttons that move X and Y (user, 2026-12-27).
 *
 * A button knows its axis by its role and which way the machine moves: X towards or away from the phone
 * (inspect_machine_t.impact_dir), Y towards VOL-UP or FUNCTION. Which sign of Y that is follows from the taught
 * points of the recipe; before two keys are taught it is a setting (hmi_jog_flip_y(), kept in the machine store).
 *
 * "Hold" repeats the jog command every JOG_REFRESH_MS while the button is held; the axis stops by itself
 * when the repetition stops (ECAT_JOG_DEADMAN_MS), e.g. when the screen freezes or a release is lost.
 *
 * The guard (inspect_guard.h) is asked by hmi_axis_cmd() before every command; when it stops an axis meanwhile
 * the button is let go here too, and the page says why (hmi_jog_poll()).
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ecat_axis.h"
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_params.h"
#include "machine_store.h"

#define JOG_REFRESH_MS 100
#define YDIR_KEY       "hmi_ydir"

static const double s_steps[HMI_JOG_HOLD] = {0.01, 0.1, 1.0, 10.0}; /* in the axis' position unit */
static const double s_speeds_rpm[] = {10.0, 60.0}; /* Low, Mid; High comes from the axis settings */
const char *const hmi_jog_speed_labels[HMI_JOG_SPEEDS] = {"Low", "Mid", "High"};

/* Kept while the firmware runs, the same on both pages */
static int s_step = 1, s_speed = 1;

static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax;
static EXT_RAM_BSS_ATTR inspect_view_t s_v;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_r;

static struct {
    lv_timer_t *timer; /* a button is held */
    int role, sign;
    hmi_say_t say;
    uint32_t stops;    /* inspect_view_t.guard_stops seen */
    bool stops_seen;
} s_j;

/* ---- Settings ---- */

const char *const *hmi_jog_step_labels(void)
{
    static const char *const mm[HMI_JOG_STEPS] = {"0.01 mm", "0.1 mm", "1 mm", "10 mm", "Hold"};
    static const char *const rev[HMI_JOG_STEPS] = {"0.01", "0.1", "1", "10", "Hold"};
    double upp;
    const char *unit;
    inspect_axis_scale(INSPECT_AX_Y, &upp, &unit);
    return strcmp(unit, "mm") == 0 ? mm : rev; /* no unit set yet in Settings > Servo: motor revolutions */
}

int hmi_jog_step(void)
{
    return s_step;
}

void hmi_jog_set_step(int index)
{
    if (index >= 0 && index < HMI_JOG_STEPS) {
        hmi_jog_release();
        s_step = index;
    }
}

int hmi_jog_speed(void)
{
    return s_speed;
}

void hmi_jog_set_speed(int index)
{
    if (index >= 0 && index < HMI_JOG_SPEEDS) {
        s_speed = index;
    }
}

double hmi_jog_rpm(const char *axis_name)
{
    machine_axis_cfg_t cfg;
    machine_axis_get(axis_name, &cfg);
    double v = s_speed == HMI_JOG_SPEEDS - 1 ? cfg.jog_high_rpm : s_speeds_rpm[s_speed];
    v = v > cfg.jog_high_rpm ? cfg.jog_high_rpm : v;
    return v < cfg.max_rpm ? v : cfg.max_rpm;
}

/* ---- Which way ---- */

/* +1 or -1 of Y towards VOL-UP from the taught points, 0 with less than two keys taught */
static int y_up_taught(void)
{
    inspect_recipe_get(&s_r);
    int first = -1, last = -1;
    for (int i = 0; i < s_r.n_points && i < INSPECT_PHONE_POINTS; i++) {
        if (inspect_point_taught(&s_r.pt[i])) {
            first = first < 0 ? i : first;
            last = i;
        }
    }
    if (first < 0 || first / INSPECT_KEY_POINTS == last / INSPECT_KEY_POINTS) {
        return 0;
    }
    const int32_t up = s_r.pt[first].pos[INSPECT_AX_Y], down = s_r.pt[last].pos[INSPECT_AX_Y];
    return up > down ? 1 : up < down ? -1 : 0;
}

static int8_t s_y_up; /* the setting, 0: not read yet */

static int8_t y_up_set(void)
{
    if (s_y_up == 0) {
        int8_t v = 0;
        s_y_up = machine_store_load(YDIR_KEY, &v, sizeof(v)) == ESP_OK && v == 1 ? 1 : -1; /* home: at VOL-UP */
    }
    return s_y_up;
}

int hmi_jog_sign(hmi_jog_way_t way)
{
    if (way == HMI_JOG_UP || way == HMI_JOG_DOWN) {
        const int t = y_up_taught(), up = t ? t : y_up_set();
        return way == HMI_JOG_UP ? up : -up;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    const int in = m.impact_dir < 0 ? -1 : 1;
    return way == HMI_JOG_IN ? in : -in;
}

bool hmi_jog_y_known(void)
{
    return y_up_taught() != 0;
}

esp_err_t hmi_jog_flip_y(void)
{
    const int8_t v = (int8_t)-y_up_set();
    const esp_err_t err = machine_store_save(YDIR_KEY, &v, sizeof(v));
    if (err == ESP_OK) {
        s_y_up = v;
    }
    return err;
}

/* ---- Moves ---- */

/* The drive of a role: its index on the bus, -1 if it is not there */
static int axis_index(int role)
{
    inspect_view(&s_v);
    ecat_axes_read(&s_ax);
    for (int i = 0; s_ax.in_op && i < s_ax.n_axes; i++) {
        if (strncmp(s_ax.axis[i].name, s_v.ax[role].name, INSPECT_AXIS_NAME_LEN) == 0) {
            return i;
        }
    }
    return -1;
}

/* What keeps the axis from moving at all, NULL: nothing */
static const char *blocked(int role, int i)
{
    if (i < 0 || !s_ax.axis[i].available) {
        return role == INSPECT_AX_Y ? "Y servo not found: see Settings › EtherCAT"
                                    : "X servo not found: see Settings › EtherCAT";
    }
    if (s_v.ax[role].fault) {
        return "Servo fault: press Reset on the Jog page";
    }
    if (!s_ax.axis[i].enabled) {
        return "Servo is off: press Servo On on the Jog page";
    }
    return NULL;
}

/* One command to the axis; `say` gets why not */
static bool send(int role, int sign, bool jog, hmi_say_t say)
{
    const int i = axis_index(role);
    const char *why = hmi_axis_refusal(ECAT_AXIS_MOVE_REL, 0);
    why = why ? why : blocked(role, i);
    if (why == NULL) {
        const ecat_axis_status_t *a = &s_ax.axis[i];
        hmi_scale_t sc;
        hmi_axis_scale(a->name, a->units_per_rev, &sc);
        const double rpm = hmi_jog_rpm(a->name);
        const bool ok = jog ? hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_JOG, (int8_t)sign, 0, rpm)
                            : hmi_axis_cmd(i, a->name, a->units_per_rev, ECAT_AXIS_MOVE_REL, 0,
                                           hmi_from_pos(&sc, sign * s_steps[s_step]), rpm);
        why = ok ? NULL : hmi_axis_why();
    }
    if (why && say) {
        say(why, true);
    }
    return why == NULL;
}

void hmi_jog_release(void)
{
    if (s_j.timer == NULL) {
        return;
    }
    lv_timer_delete(s_j.timer);
    s_j.timer = NULL;
    const int i = axis_index(s_j.role);
    if (i >= 0) {
        (void)hmi_axis_cmd(i, s_ax.axis[i].name, s_ax.axis[i].units_per_rev, ECAT_AXIS_JOG, 0, 0, 0);
    }
}

static bool guard_stopped(void)
{
    inspect_view(&s_v);
    const bool stopped = s_j.stops_seen && s_v.guard_stops != s_j.stops;
    s_j.stops = s_v.guard_stops;
    s_j.stops_seen = true;
    return stopped;
}

static void timer_cb(lv_timer_t *t)
{
    (void)t;
    if (guard_stopped()) {
        hmi_jog_release();
        if (s_j.say) {
            s_j.say(hmi_jog_guard_text((inspect_jog_t)s_v.guard_why), true);
        }
    } else if (!send(s_j.role, s_j.sign, true, s_j.say)) {
        hmi_jog_release();
    }
}

void hmi_jog_poll(hmi_say_t say)
{
    if (guard_stopped()) {
        hmi_jog_release();
        say(hmi_jog_guard_text((inspect_jog_t)s_v.guard_why), true);
    }
}

const char *hmi_jog_guard_text(inspect_jog_t why)
{
    switch (why) {
    case INSPECT_JOG_TOUCHING:
        return "Probe touched: X stopped. To press further use steps of 0.1 mm or less";
    case INSPECT_JOG_LIMIT:
        return "Force limit reached: X can only move back";
    case INSPECT_JOG_Y_LOCKED:
        return "Probe is touching: move X back before moving Y";
    case INSPECT_JOG_Y_HIT:
        return "Probe hit something: Y stopped. Move X back and check";
    default:
        return "";
    }
}

/* ---- The line of a MANUAL page: what was done or refused, else what the machine does, else a hint ---- */

#define NOTICE_MS 8000 /* what was done or refused stands that long */

void hmi_strip_create(hmi_strip_t *s, lv_obj_t *parent)
{
    memset(s, 0, sizeof(*s));
    s->box = hmi_box(parent, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(s->box, LV_PCT(100), HMI_S(26));
    lv_obj_set_style_radius(s->box, HMI_S(5), 0);
    lv_obj_set_style_bg_opa(s->box, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_hor(s->box, HMI_S(8), 0);
    lv_obj_set_flex_align(s->box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    const int32_t h = lv_font_get_line_height(hmi_font(HMI_S(12), HMI_SEMIBOLD));
    s->text = hmi_label(s->box, "", HMI_S(12), HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_set_size(s->text, LV_PCT(100), h);
    lv_obj_set_style_text_align(s->text, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s->text, LV_LABEL_LONG_MODE_DOTS);
}

static void strip_show(hmi_strip_t *s, const char *text, uint32_t bg, uint32_t fg)
{
    hmi_set_text(s->text, text);
    lv_obj_set_style_bg_color(s->box, HMI_C(bg), 0);
    lv_obj_set_style_text_color(s->text, HMI_C(fg), 0);
}

void hmi_strip_say(hmi_strip_t *s, const char *text, bool bad)
{
    strlcpy(s->notice, text, sizeof(s->notice));
    s->bad = bad;
    s->at = text[0] ? lv_tick_get() | 1 : 0;
    if (text[0] && s->text) {
        strip_show(s, s->notice, bad ? HMI_CRITICAL_BG : HMI_ACCENT_BG, bad ? HMI_CRITICAL : HMI_TEXT);
    }
}

/* What a tap on an arrow does: "One tap moves 0.1 mm \xC2\xB7 X 5.0 mm/s \xC2\xB7 Y 20.0 mm/s" */
static void hint(const inspect_view_t *v, char *t, size_t n)
{
    static const uint8_t roles[] = {INSPECT_AX_IMPACT, INSPECT_AX_Y};
    size_t k = (size_t)(s_step == HMI_JOG_HOLD
                            ? snprintf(t, n, "Hold the button to move, let go to stop")
                            : snprintf(t, n, "One tap moves %s", hmi_jog_step_labels()[s_step]));
    for (size_t i = 0; i < sizeof(roles) && k < n; i++) {
        const char *name = v->ax[roles[i]].name;
        hmi_scale_t sc;
        hmi_axis_scale(name, 0, &sc); /* speeds do not depend on Pulse/Rev */
        k += (size_t)snprintf(t + k, n - k, " \xC2\xB7 %s %.*f %s", inspect_axis_role_text(roles[i]), sc.speed_decimals,
                              hmi_rpm_to_speed(&sc, hmi_jog_rpm(name)), sc.speed);
    }
}

void hmi_strip_update(hmi_strip_t *s, const inspect_view_t *v)
{
    char t[200];
    if (s->at && (int32_t)(lv_tick_get() - s->at) > NOTICE_MS) {
        s->at = 0;
    }
    if (s->at) {
        return; /* hmi_strip_say() drew it */
    }
    if (v->emergency) {
        strip_show(s, "Emergency stop: release the button, then press All Reset", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (v->seq.state == INSPECT_ST_ERROR) {
        snprintf(t, sizeof(t), "Error: %s. Press All Reset on the Jog page", inspect_err_text(v->seq.error));
        strip_show(s, t, HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (v->seq.busy) {
        snprintf(t, sizeof(t), "%s. Keep hands out of the machine", inspect_state_text(v->seq.state));
        strip_show(s, t, HMI_ACCENT_BG, HMI_ACCENT);
    } else if (!v->bus_ok) {
        strip_show(s, "EtherCAT not running: check the servo power, or see Settings › EtherCAT", HMI_CAUTION_BG, HMI_CAUTION);
    } else if (v->touching) {
        strip_show(s, "Probe is touching: Y is locked, X moves in by 0.1 mm steps only", HMI_CAUTION_BG, HMI_CAUTION);
    } else {
        hint(v, t, sizeof(t));
        strip_show(s, t, HMI_BG, HMI_TEXT_2);
    }
}

/* ---- Buttons ---- */

void hmi_jog_pale(lv_obj_t *const jog[4], const inspect_view_t *v)
{
    for (int w = 0; w < 4; w++) {
        const bool y = w == HMI_JOG_UP || w == HMI_JOG_DOWN;
        const inspect_axis_view_t *a = &v->ax[y ? INSPECT_AX_Y : INSPECT_AX_IMPACT];
        const bool can = v->bus_ok && a->present && a->enabled && !a->fault && !v->seq.busy && !(y && v->touching) &&
                         !(w == HMI_JOG_IN && v->touching && v->force_gf >= INSPECT_GUARD_LIMIT_GF);
        lv_obj_set_style_opa(jog[w], can ? LV_OPA_COVER : LV_OPA_40, 0);
    }
}

static void event_cb(lv_event_t *e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *b = lv_event_get_current_target_obj(e);
    const hmi_jog_way_t way = (hmi_jog_way_t)(uintptr_t)lv_obj_get_user_data(b);
    const hmi_say_t say = (hmi_say_t)lv_event_get_user_data(e);
    const int role = way == HMI_JOG_UP || way == HMI_JOG_DOWN ? INSPECT_AX_Y : INSPECT_AX_IMPACT;
    if (s_step != HMI_JOG_HOLD) {
        if (code == LV_EVENT_CLICKED) {
            (void)guard_stopped(); /* a stop from before is not about this step */
            say("", false);
            (void)send(role, hmi_jog_sign(way), false, say);
        }
        return;
    }
    if (code == LV_EVENT_PRESSED) {
        hmi_jog_release();
        (void)guard_stopped();
        say("", false);
        s_j.role = role;
        s_j.sign = hmi_jog_sign(way);
        s_j.say = say;
        if (send(role, s_j.sign, true, say)) {
            s_j.timer = lv_timer_create(timer_cb, JOG_REFRESH_MS, NULL);
        }
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        hmi_jog_release();
    }
}

void hmi_jog_attach(lv_obj_t *button, hmi_jog_way_t way, hmi_say_t say)
{
    lv_obj_set_user_data(button, (void *)(uintptr_t)way);
    lv_obj_add_event_cb(button, event_cb, LV_EVENT_PRESSED, (void *)say);
    lv_obj_add_event_cb(button, event_cb, LV_EVENT_RELEASED, (void *)say);
    lv_obj_add_event_cb(button, event_cb, LV_EVENT_PRESS_LOST, (void *)say);
    lv_obj_add_event_cb(button, event_cb, LV_EVENT_CLICKED, (void *)say);
}

/* ---- The arrow on a button ---- */

static void arrow_cb(lv_event_t *e)
{
    const hmi_jog_way_t way = (hmi_jog_way_t)(uintptr_t)lv_event_get_user_data(e);
    lv_obj_t *o = lv_event_get_current_target_obj(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    const int32_t s = lv_area_get_width(&a), cx = a.x1 + s / 2, cy = a.y1 + s / 2, h = s / 2, w = s * 3 / 7, t = s / 6;
    /* Points right; turned for the others: along (u) and across (v) the arrow */
    const int32_t ux = way == HMI_JOG_IN ? 1 : way == HMI_JOG_OUT ? -1 : 0;
    const int32_t uy = way == HMI_JOG_DOWN ? 1 : way == HMI_JOG_UP ? -1 : 0;
    const lv_color_t c = lv_obj_get_style_text_color(o, 0);
    lv_draw_triangle_dsc_t d;
    lv_draw_triangle_dsc_init(&d);
    d.color = c;
    d.opa = LV_OPA_COVER;
    d.p[0] = (lv_point_precise_t){(lv_value_precise_t)(cx + ux * h), (lv_value_precise_t)(cy + uy * h)};
    d.p[1] = (lv_point_precise_t){(lv_value_precise_t)(cx - uy * w), (lv_value_precise_t)(cy + ux * w)};
    d.p[2] = (lv_point_precise_t){(lv_value_precise_t)(cx + uy * w), (lv_value_precise_t)(cy - ux * w)};
    lv_draw_triangle(lv_event_get_layer(e), &d);
    lv_draw_rect_dsc_t r;
    lv_draw_rect_dsc_init(&r);
    r.bg_color = c;
    r.bg_opa = LV_OPA_COVER;
    lv_area_t bar = {cx - (ux ? (ux > 0 ? h : 0) : t), cy - (uy ? (uy > 0 ? h : 0) : t),
                     cx + (ux ? (ux > 0 ? 0 : h) : t), cy + (uy ? (uy > 0 ? 0 : h) : t)};
    lv_draw_rect(lv_event_get_layer(e), &r, &bar);
}

lv_obj_t *hmi_jog_arrow(lv_obj_t *parent, hmi_jog_way_t way, int32_t size, uint32_t color)
{
    lv_obj_t *o = hmi_box(parent, -1, 0);
    lv_obj_set_size(o, size, size);
    lv_obj_set_style_text_color(o, HMI_C(color), 0);
    lv_obj_add_event_cb(o, arrow_cb, LV_EVENT_DRAW_MAIN, (void *)(uintptr_t)way);
    return o;
}
