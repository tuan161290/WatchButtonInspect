/*
 * Brake button (user, 2026-12-09): the vertical axis of the second machine has a motor brake whose
 * relay is on an IO board output (components/panel, panel.h: CONFIG_PANEL_BRAKE_OUT, axis
 * CONFIG_PANEL_BRAKE_AXIS). The brake opens by itself while that axis' servo is on; this button opens
 * it with the servo off, so the axis can be moved by hand while teaching.
 *
 * Hold-to-run, as the jog buttons: while the finger is on it panel_brake_hold() is called every
 * REFRESH_MS; let go, or slide off it (hmi_touch_slide_cancel), and the brake closes within
 * PANEL_BRAKE_HOLD_MS. The panel refuses it with no IO board, in an emergency stop, during a run and
 * after PANEL_BRAKE_MAX_S held: the reason goes to the page's message line. On this machine it is
 * refused always (user, 2026-12-13: Z falls without its servo; CONFIG_PANEL_BRAKE_BY_HAND), so the
 * button only says so; it still shows whether the brake is applied or released by the servo.
 *
 * Shown on Manual (with the brake's axis selected) and in the header of Teaching.
 */

#include <stdlib.h>
#include "hmi_internal.h"
#include "panel.h"

#define REFRESH_MS 100 /* well under PANEL_BRAKE_HOLD_MS */

enum { SHOW_NONE, SHOW_APPLIED, SHOW_HAND, SHOW_SERVO };

typedef struct {
    lv_obj_t *icon;
    lv_obj_t *label;
    lv_timer_t *timer;
    hmi_brake_say_t say;
    bool pressed;
    bool refused;  /* said why already, during this press */
    uint8_t shown; /* SHOW_* */
} brake_btn_t;

static void hold(brake_btn_t *b)
{
    const char *why = "";
    if (panel_brake_hold(&why) != ESP_OK && !b->refused) {
        b->refused = true; /* once per press: the message line stays readable */
        if (b->say) {
            b->say(why, true);
        }
    }
}

static void show(lv_obj_t *btn, brake_btn_t *b)
{
    panel_status_t p;
    panel_status(&p);
    const bool open = p.out[PANEL_OUT_BRAKE];
    const uint8_t s = !open ? SHOW_APPLIED : p.brake_manual ? SHOW_HAND : SHOW_SERVO;
    if (s == b->shown) {
        return;
    }
    b->shown = s;
    /* Applied: a plain button. Open by hand: amber, the axis is loose. Open by the servo: greyed, the
     * button would add nothing. */
    hmi_set_text(b->label, s == SHOW_APPLIED ? "Release brake" : s == SHOW_HAND ? "Brake released" : "Released (servo)");
    hmi_icon_set(b->icon, s == SHOW_APPLIED ? HMI_ICON_LOCK : (hmi_icon_t)(HMI_ICON_LOCK | HMI_ICON_FILLED));
    const uint32_t fg = s == SHOW_HAND ? HMI_CAUTION : s == SHOW_SERVO ? HMI_TEXT_3 : HMI_TEXT;
    lv_obj_set_style_text_color(b->label, HMI_C(fg), 0);
    hmi_icon_set_color(b->icon, fg);
    static const lv_style_selector_t sel[] = {LV_STATE_DEFAULT, LV_STATE_PRESSED}; /* amber while held too */
    for (size_t i = 0; i < sizeof(sel) / sizeof(sel[0]); i++) {
        if (s == SHOW_HAND) {
            lv_obj_set_style_bg_color(btn, HMI_C(HMI_CAUTION_BG), sel[i]);
            lv_obj_set_style_border_color(btn, HMI_C(HMI_CAUTION), sel[i]);
        } else { /* back to the control's own style */
            lv_obj_remove_local_style_prop(btn, LV_STYLE_BG_COLOR, sel[i]);
            lv_obj_remove_local_style_prop(btn, LV_STYLE_BORDER_COLOR, sel[i]);
        }
    }
}

static void timer_cb(lv_timer_t *t)
{
    lv_obj_t *btn = lv_timer_get_user_data(t);
    brake_btn_t *b = lv_obj_get_user_data(btn);
    if (b->pressed) {
        hold(b);
    }
    show(btn, b);
}

static void event_cb(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_current_target_obj(e);
    brake_btn_t *b = lv_obj_get_user_data(btn);
    switch (lv_event_get_code(e)) {
    case LV_EVENT_PRESSED:
        b->pressed = true;
        b->refused = false;
        hold(b);
        show(btn, b);
        break;
    case LV_EVENT_RELEASED:
    case LV_EVENT_PRESS_LOST:
        b->pressed = false; /* no more calls: the panel closes the brake PANEL_BRAKE_HOLD_MS later */
        break;
    case LV_EVENT_DELETE:
        lv_timer_delete(b->timer);
        lv_obj_set_user_data(btn, NULL);
        free(b);
        break;
    default:
        break;
    }
}

lv_obj_t *hmi_brake_button(lv_obj_t *parent, int32_t w, int32_t h, hmi_brake_say_t say)
{
    if (panel_brake_axis() == NULL) {
        return NULL;
    }
    brake_btn_t *b = calloc(1, sizeof(*b));
    if (b == NULL) {
        return NULL;
    }
    b->say = say;
    lv_obj_t *btn = hmi_control(parent, w, h);
    lv_obj_set_style_pad_hor(btn, HMI_S(12), 0);
    lv_obj_set_style_pad_column(btn, HMI_S(6), 0);
    b->icon = hmi_icon(btn, HMI_ICON_LOCK, HMI_S(18), HMI_TEXT);
    b->label = hmi_label(btn, "Release brake", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_user_data(btn, b);
    b->shown = SHOW_APPLIED;
    lv_obj_add_event_cb(btn, event_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(btn, event_cb, LV_EVENT_RELEASED, NULL);
    lv_obj_add_event_cb(btn, event_cb, LV_EVENT_PRESS_LOST, NULL);
    lv_obj_add_event_cb(btn, event_cb, LV_EVENT_DELETE, NULL);
    b->timer = lv_timer_create(timer_cb, REFRESH_MS, btn);
    show(btn, b);
    return btn;
}
