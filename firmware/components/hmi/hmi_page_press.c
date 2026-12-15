/*
 * Settings > Impact press (user, 2026-12-09: "the standby and the search on the HMI"): the two distances
 * of every press, for all points and models, in the machine setup (until then 'insp machine' only and
 * a fixed 2 mm search):
 *   Standby  Impact waits this far before the taught Start; the load cell is zeroed there and the
 *            measuring move starts there (approach_mm);
 *   Search   the contact is looked for up to this far past Start; nothing touched by then: NG, not
 *            touched (search_mm).
 * A change is saved at once and taken at the next start; refused while a run is in progress.
 */

#include <stdio.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"

#define FIELD_H HMI_S(54)
#define FIELD_W HMI_S(170)

enum { PR_STANDBY, PR_SEARCH, PR_COUNT };

static const char *const s_name[PR_COUNT] = {"Standby before Start", "Contact search past Start"};
static const char *const s_desc[PR_COUNT] = {
    "Impact waits here, the load cell zeroes, the press starts slowly from here",
    "Not touched by then: NG, not touched",
};
static const float s_max[PR_COUNT] = {INSPECT_APPROACH_MM_MAX, INSPECT_SEARCH_MM_MAX};

static struct {
    lv_obj_t *val[PR_COUNT];
    lv_obj_t *note; /* what a press does with them, or why a change was refused (red) */
} s_pr;

static EXT_RAM_BSS_ATTR inspect_view_t s_view;

static float *field(inspect_machine_t *m, int k)
{
    return k == PR_STANDBY ? &m->approach_mm : &m->search_mm;
}

static void show(void)
{
    if (s_pr.note == NULL) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    char t[240];
    for (int k = 0; k < PR_COUNT; k++) {
        snprintf(t, sizeof(t), "%.2f mm", (double)*field(&m, k));
        hmi_set_text(s_pr.val[k], t);
    }
    snprintf(t, sizeof(t),
             "Every point: Impact stops %.2f mm before Start, then presses slowly until the contact force, at most "
             "%.2f mm past Start. The standby must stay clear of the highest button, or the load cell is zeroed "
             "under load. Taken at the next start.",
             (double)m.approach_mm, (double)m.search_mm);
    hmi_set_text(s_pr.note, t);
    lv_obj_set_style_text_color(s_pr.note, HMI_C(HMI_TEXT_2), 0);
}

/* Shown in red in place of the note until the next change */
static void refuse(const char *text)
{
    if (s_pr.note) {
        hmi_set_text(s_pr.note, text);
        lv_obj_set_style_text_color(s_pr.note, HMI_C(HMI_CRITICAL), 0);
    }
}

static bool busy(void)
{
    inspect_view(&s_view);
    if (s_view.seq.busy) {
        refuse("A run is in progress: stop it first, then change the distances.");
        return true;
    }
    return false;
}

static void done_cb(double value, void *user)
{
    const int k = (int)(intptr_t)user;
    if (s_pr.note == NULL || busy()) {
        return;
    }
    inspect_machine_t m;
    inspect_machine_get(&m);
    *field(&m, k) = (float)value;
    if (inspect_machine_put(&m) != ESP_OK) {
        refuse("Not saved: the settings store is full while EtherCAT is in OP.");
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
    hmi_keypad(s_name[k], "mm", *field(&m, k), 0.0, s_max[k], 2, done_cb, (void *)(intptr_t)k);
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    s_pr.note = NULL;
}

static void timers_cb(lv_event_t *e)
{
    (void)e;
    hmi_timers_open();
}

void hmi_press_create(lv_obj_t *root, lv_obj_t *head)
{
    /* Timers of the cycle (hmi_timers.c): on the title bar until 2026-12-13, then here (user: a title
     * bar with only what is needed) */
    hmi_spacer(head);
    lv_obj_t *timers = hmi_control(head, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(timers, HMI_S(14), 0);
    lv_obj_set_style_pad_column(timers, HMI_S(8), 0);
    hmi_icon(timers, HMI_ICON_CLOCK, HMI_ICON_BTN, HMI_TEXT);
    hmi_label(timers, "Timers", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(timers, timers_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *card = hmi_card(root, HMI_S(12), HMI_S(16), HMI_S(14));
    lv_obj_set_width(card, LV_PCT(100));
    lv_obj_add_event_cb(card, deleted_cb, LV_EVENT_DELETE, NULL);
    for (int k = 0; k < PR_COUNT; k++) {
        lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
        lv_obj_set_width(row, LV_PCT(100));
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *text = hmi_box(row, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_width(text, 0);
        lv_obj_set_flex_grow(text, 1);
        hmi_label(text, s_name[k], HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_t *d = hmi_label(text, s_desc[k], HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        lv_obj_set_width(d, LV_PCT(100));
        /* The value box: tap to change it */
        lv_obj_t *box = hmi_control(row, FIELD_W, FIELD_H);
        lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_hor(box, HMI_S(12), 0);
        s_pr.val[k] = hmi_label(box, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        hmi_field_style(box, s_pr.val[k], HMI_FIELD_EDIT);
        lv_obj_add_event_cb(box, cell_cb, LV_EVENT_CLICKED, (void *)(intptr_t)k);
    }
    s_pr.note = hmi_label(card, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_pr.note, LV_PCT(100));
    show();
}
