/*
 * Timers of the cycle (user, 2026-12-08: "the waits of the machine on the HMI", then "not in Teaching:
 * on the title bar, so a tap changes them at once"): the fixed waits of a cycle in the machine setup,
 * until then console 'insp machine' only.
 *   Settle  after Y and A reach a point, and again when Impact stands at the standby before a press;
 *   Tare    the load cell zeroes itself: at the start of a cycle and before each press;
 *   Fix     after the fix solenoid switches on (the watch held) and off (released);
 *   Clamp   the same for the clamp solenoid, around Fix; not used while the fix solenoid holds alone.
 * The dialog also shows how long a cycle waits in all with the recipe. Dwell at End is each point's own
 * (Teaching > Press). Left fixed: Y/A creeping onto a point (up to 0.7 s, only when they stop short),
 * the time-outs that find faults, the debounce of the panel buttons.
 * A change is saved at once and taken at the next start; refused while a run is in progress.
 */

#include <math.h>
#include <stdio.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"

#define TARE_MS_MIN 50 /* the load cell zeroes over 32 samples at 1000 per s */
#define FIELD_H     HMI_S(40)
#define FIELD_W     HMI_S(150)

enum { TM_SETTLE, TM_TARE, TM_FIX, TM_CLAMP, TM_COUNT };

static const char *const s_name[TM_COUNT] = {"Settle", "Zero force", "Clamp 2", "Clamp 1"};
static const char *const s_desc[TM_COUNT] = {
    "Y at a point; X at the standby",
    "Load cell to zero: at the start, before each press",
    "Clamp 2 on (hold) and off (release)",
    "Clamp 1 on and off, around Clamp 2",
};

static struct {
    lv_obj_t *ov;
    lv_obj_t *val[TM_COUNT];
    lv_obj_t *desc_clamp;
    lv_obj_t *sum; /* the waits of a cycle, or why a change was refused (red) */
} s_tm;

static EXT_RAM_BSS_ATTR inspect_recipe_t s_rec;
static EXT_RAM_BSS_ATTR inspect_view_t s_view;

static uint16_t *field(inspect_machine_t *m, int k)
{
    switch (k) {
    case TM_SETTLE: return &m->settle_ms;
    case TM_TARE: return &m->tare_ms;
    case TM_FIX: return &m->fix_ms;
    default: return &m->clamp_ms;
    }
}

/* The fixed waits of one cycle with the recipe, ms: the fixture on and off, the first tare, then per
 * enabled point the settle of Y/A and per press the settle at the standby, the tare and the dwell. */
static uint32_t cycle_waits_ms(const inspect_machine_t *m, int *points)
{
    inspect_recipe_get(&s_rec);
    const bool both = m->use_clamp == INSPECT_HOLD_TOGETHER; /* the longer wait counts */
    uint32_t ms = both ? 2u * (m->fix_ms > m->clamp_ms ? m->fix_ms : m->clamp_ms)
                       : 2u * m->fix_ms + (m->use_clamp ? 2u * m->clamp_ms : 0u);
    ms += m->tare_ms;
    *points = 0;
    for (int i = 0; i < s_rec.n_points; i++) {
        const inspect_point_t *p = &s_rec.pt[i];
        if (!p->enabled) {
            continue;
        }
        const uint32_t presses = p->press.repeat ? p->press.repeat : 1u;
        ms += m->settle_ms + presses * ((uint32_t)m->settle_ms + m->tare_ms + p->press.dwell_ms);
        (*points)++;
    }
    return ms;
}

static void show(void)
{
    if (s_tm.ov == NULL) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char t[400];
    for (int k = 0; k < TM_COUNT; k++) {
        snprintf(t, sizeof(t), "%u ms", (unsigned)*field(&m, k));
        hmi_set_text(s_tm.val[k], t);
    }
    hmi_set_text(s_tm.desc_clamp, m.use_clamp == INSPECT_HOLD_TOGETHER ? "Both switch together: the longer time counts"
                                  : m.use_clamp                          ? s_desc[TM_CLAMP]
                                                                         : "Not used: Clamp 2 alone holds");
    int points;
    const uint32_t ms = cycle_waits_ms(&m, &points);
    snprintf(t, sizeof(t),
             "For %d points the waits add up to about %.1f s; the rest is moving and pressing. Hold time at the end "
             "of the press is set per point in Teach › Press settings. Takes effect from the next cycle.",
             points, ms / 1000.0);
    hmi_set_text(s_tm.sum, t);
    lv_obj_set_style_text_color(s_tm.sum, HMI_C(HMI_TEXT_2), 0);
}

/* Shown in red in place of the summary until the next change */
static void refuse(const char *text)
{
    if (s_tm.sum) {
        hmi_set_text(s_tm.sum, text);
        lv_obj_set_style_text_color(s_tm.sum, HMI_C(HMI_CRITICAL), 0);
    }
}

static bool busy(void)
{
    inspect_view(&s_view);
    if (s_view.seq.busy) {
        refuse("The machine is running: stop it first.");
        return true;
    }
    return false;
}

static void done_cb(double value, void *user)
{
    const int k = (int)(intptr_t)user;
    if (s_tm.ov == NULL || busy()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    *field(&m, k) = (uint16_t)lround(value);
    if (inspect_machine_put(&m) != ESP_OK) {
        refuse("Not saved: the settings memory is full while EtherCAT runs.");
        return;
    }
    show();
}

static void cell_cb(lv_event_t *e)
{
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    if (busy()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char title[64];
    snprintf(title, sizeof(title), "%s", s_name[k]);
    hmi_keypad(title, "ms", *field(&m, k), k == TM_TARE ? TARE_MS_MIN : 0, INSPECT_SETTLE_MS_MAX, 0, done_cb,
               (void *)(intptr_t)k);
}

static void close_cb(lv_event_t *e)
{
    (void)e;
    if (s_tm.ov) {
        lv_obj_delete_async(s_tm.ov); /* called from an event of one of its children */
        s_tm.ov = NULL;
        s_tm.sum = NULL;
    }
}

void hmi_timers_open(void)
{
    if (s_tm.ov) {
        return;
    }
    lv_obj_t *card, *foot;
    s_tm.ov = hmi_dialog(HMI_S(600), 0, &card, &foot);
    hmi_label(card, "Timers of the cycle", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    for (int k = 0; k < TM_COUNT; k++) {
        lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
        lv_obj_set_width(row, LV_PCT(100));
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *text = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(text, 0);
        lv_obj_set_flex_grow(text, 1);
        hmi_label(text, s_name[k], HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_t *d = hmi_label(text, s_desc[k], HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_width(d, LV_PCT(100));
        lv_label_set_long_mode(d, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(d, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
        if (k == TM_CLAMP) {
            s_tm.desc_clamp = d;
        }
        /* The value box: tap to change it */
        lv_obj_t *box = hmi_control(row, FIELD_W, FIELD_H);
        lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_hor(box, HMI_S(12), 0);
        s_tm.val[k] = hmi_label(box, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        hmi_field_style(box, s_tm.val[k], HMI_FIELD_EDIT);
        lv_obj_add_event_cb(box, cell_cb, LV_EVENT_CLICKED, (void *)(intptr_t)k);
    }
    s_tm.sum = hmi_label(card, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_tm.sum, LV_PCT(100));

    lv_obj_t *b = hmi_filled_button(foot, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, close_cb, LV_EVENT_CLICKED, NULL);
    show();
}
