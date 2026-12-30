/*
 * Shell of every page (user, 2026-12-27: AUTO and MANUAL apart; from the shell of the watch button machine,
 * the Windows 11 look of its mockup "v3").
 *
 * Title bar: the company logo, the switch AUTO | MANUAL, the machine name (set in Settings, kept in the machine
 * store), time and date (a tap sets them; "Set clock" on red until they are set).
 *
 * AUTO, for the operator: grey bar, no menu. The page is Home; "Results" and "Alarms" (with the number of
 * alarms) open their page and turn into "Back". A cycle that starts brings Home back.
 *
 * MANUAL, for the technician: amber bar with "START locked", and the menu at the left: Jog, Teach, Results, Alarms, Settings. It opens with the password (user, 2026-12-15: the menu is locked) and closes after
 * LOCK_IDLE_MS without a touch; the machine stays in MANUAL then, Home says so, and MANUAL asks the password
 * again.
 *
 * The mode itself is kept by components/inspect (inspect_auto_set(): only while the machine stands still); a
 * refusal is explained in a dialog. An error, axes not homed or points not taught do not keep anyone in MANUAL
 * (user, 2026-12-27): Home says what is missing, and START stays refused until it is done. The console can
 * change the mode too, so the shell follows inspect_auto().
 *
 * The page lies on the content layer: a stroke and a rounded corner at its top left.
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_lvgl_port.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_store.h"
#include "machine_alarm.h"
#include "machine_clock.h"
#include "panel.h"

#define NAV_ITEM_W    HMI_S(65)
#define NAV_ITEM_H    HMI_S(60)
#define NAV_ICON      HMI_S(20)
#define NAV_LABEL_PX  HMI_S(12)
#define DATE_PX       HMI_S(10)
#define NAME_PX       HMI_S(15)
#define LAYER_RADIUS  HMI_S(8)
#define MODE_W        HMI_S(88) /* AUTO, MANUAL */
#define MODE_H        HMI_S(30)
#define BAR_BTN_H     HMI_S(32) /* Results, Alarms */
#define BAR_PX        HMI_S(13)
#define AMBER         0xB06C00  /* MANUAL */
#define AMBER_LINE    0xD08A00
#define AMBER_NAV     0xFFE7AD  /* the menu item of the page shown */
#define LOCK_IDLE_MS  (5 * 60 * 1000) /* the menu closes after this long without a touch */
#define PW_KEY        "hmi_pw"
#define PW_VERSION    1
#define PW_DEFAULT    "1324" /* user, 2026-12-15 */

typedef struct {
    lv_obj_t *obj;
    lv_obj_t *icon;
    lv_obj_t *label;
} nav_item_t;

static const struct {
    const char *name;
    hmi_icon_t icon;
} s_pages[HMI_PAGE_COUNT] = {
    [HMI_PAGE_MAIN] = {"", HMI_ICON_PLAY_CIRCLE}, /* AUTO: not in the menu */
    [HMI_PAGE_RESULTS] = {"Results", HMI_ICON_HISTORY},
    [HMI_PAGE_TEACH] = {"Teach", HMI_ICON_TARGET},
    [HMI_PAGE_JOG] = {"Jog", HMI_ICON_MOVE},
    [HMI_PAGE_ALARMS] = {"Alarms", HMI_ICON_BELL},
    [HMI_PAGE_SETTINGS] = {"Settings", HMI_ICON_GEAR},
};

/* The menu of MANUAL, top to bottom */
static const uint8_t s_menu[] = {HMI_PAGE_JOG, HMI_PAGE_TEACH, HMI_PAGE_RESULTS, HMI_PAGE_ALARMS, HMI_PAGE_SETTINGS};
#define MENU_N (int)(sizeof(s_menu) / sizeof(s_menu[0]))

/* A number of alarms: on the menu item and on the button of the title bar */
typedef struct {
    lv_obj_t *obj, *label;
} badge_t;

/* Results and Alarms in the title bar */
typedef struct {
    lv_obj_t *obj, *icon, *label;
    hmi_page_t page;
} bar_btn_t;

static nav_item_t s_nav[HMI_PAGE_COUNT];
static badge_t s_badge[2]; /* menu, title bar */
static bar_btn_t s_bar_btn[2];
static lv_obj_t *s_page_area, *s_rail, *s_bar;
static lv_obj_t *s_mode_btn[2], *s_mode_label[2]; /* AUTO, MANUAL */
static lv_obj_t *s_locked; /* "START locked" */
static lv_obj_t *s_sensor_off; /* AUTO with the check of the phone sensor off (MANUAL > Jog) */
static int8_t s_mode_shown = -1; /* 1 AUTO, 0 MANUAL, -1 not drawn yet */
static bool s_rail_shown; /* the menu is open: the password was given */
static hmi_page_t s_page = HMI_PAGE_COUNT + 1; /* none yet */
static lv_obj_t *s_date, *s_clock;
#define CLOCK_ASK_MS 4000
static int s_clock_set = -1; /* what s_clock shows: 1 the time, 0 "Set clock", -1 nothing yet */

/* The machine name in the title bar; set in Settings, kept in the machine store */
#define NAME_KEY     "hmi_name"
#define NAME_VERSION 2 /* 2026-12-15: up to 64 characters; version 1 held 32 */
typedef struct {
    uint8_t version;
    char name[HMI_MACHINE_NAME_MAX + 1];
} name_blob_t;
typedef struct {
    uint8_t version;
    char name[33];
} name_blob_v1_t;
static char s_name_text[HMI_MACHINE_NAME_MAX + 1];
static lv_obj_t *s_name;

static EXT_RAM_BSS_ATTR inspect_view_t s_v;

/* The password of the menu, kept in the machine store; PW_DEFAULT until it is changed */
typedef struct {
    uint8_t version;
    char pw[HMI_MENU_PW_MAX + 1];
} pw_blob_t;
static char s_pw[HMI_MENU_PW_MAX + 1];

/* ---- Title bar ---- */

/* Date and time; "Set clock" on red until the clock is set, also while the machine runs (user, 2026-12-29) */
static void update_clock(void)
{
    char t[16] = "Set clock", d[16] = "";
    const int set = machine_clock_valid();
    if (set) {
        const time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(t, sizeof(t), "%H:%M", &tm);
        strftime(d, sizeof(d), "%d/%m/%Y", &tm);
    }
    hmi_set_text(s_date, d);
    hmi_set_text(s_clock, t);
    if (set != s_clock_set) {
        s_clock_set = set;
        lv_obj_set_style_text_color(s_clock, HMI_C(set ? HMI_TEXT : HMI_WHITE), 0);
        lv_obj_set_style_bg_color(s_clock, HMI_C(HMI_CRITICAL), 0);
        lv_obj_set_style_bg_opa(s_clock, set ? LV_OPA_TRANSP : LV_OPA_COVER, 0);
        lv_obj_set_style_radius(s_clock, HMI_S(4), 0);
        lv_obj_set_style_pad_hor(s_clock, set ? 0 : HMI_S(8), 0);
        lv_obj_set_style_pad_ver(s_clock, set ? 0 : HMI_S(4), 0);
        hmi_show(s_date, set);
    }
}

static void clock_done_cb(const struct tm *local, void *user)
{
    (void)user;
    (void)machine_clock_set_local(local);
    update_clock();
}

void hmi_clock_ask(void)
{
    struct tm tm = {.tm_year = 126, .tm_mday = 1};
    if (machine_clock_valid()) {
        const time_t now = time(NULL);
        localtime_r(&now, &tm);
    } else {
        (void)machine_clock_last(&tm); /* only the difference is left to set */
    }
    hmi_datetime("Set date and time", &tm, clock_done_cb, NULL);
}

/* A tap on the clock sets it (also in Settings > Results and USB) */
static void clock_cb(lv_event_t *e)
{
    (void)e;
    hmi_clock_ask();
}

/* Once after a power-on that lost the time. Cancel leaves it: START works, the results have no date */
static void clock_lost_tick(void)
{
    static bool done;
    if (done || lv_tick_get() < CLOCK_ASK_MS) { /* the clock is read from the RTC after the HMI is up */
        return;
    }
    if (machine_clock_valid()) {
        done = true;
    } else if (lv_obj_get_child_count(lv_layer_top()) == 0) {
        done = true;
        hmi_clock_ask();
    }
}

/* Number of alarms in the current list: red with errors, amber with warnings only. */
static void update_badge(void)
{
    int total, errors;
    machine_alarm_counts(&total, &errors, NULL);
    char t[8];
    snprintf(t, sizeof(t), total > 99 ? "99+" : "%d", total);
    for (int i = 0; i < 2; i++) {
        hmi_set_text(s_badge[i].label, t);
        lv_obj_set_style_bg_color(s_badge[i].obj, HMI_C(errors ? HMI_CRITICAL : HMI_CAUTION), 0);
        hmi_show(s_badge[i].obj, total > 0 && (i == 0 || s_page != HMI_PAGE_ALARMS));
    }
}

static badge_t badge_create(lv_obj_t *parent)
{
    badge_t b;
    b.obj = hmi_box(parent, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_hidden(b.obj, true);
    lv_obj_set_height(b.obj, HMI_S(17));
    lv_obj_set_style_min_width(b.obj, HMI_S(17), 0);
    lv_obj_set_style_pad_hor(b.obj, HMI_S(4), 0);
    lv_obj_set_style_radius(b.obj, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(b.obj, HMI_C(HMI_CRITICAL), 0);
    lv_obj_set_style_bg_opa(b.obj, LV_OPA_COVER, 0);
    lv_obj_set_flex_align(b.obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    b.label = hmi_label(b.obj, "", HMI_S(12), HMI_SEMIBOLD, HMI_WHITE);
    return b;
}

/* ---- AUTO and MANUAL ---- */

/* The title bar as the mode and the page have it */
static void bar_update(void)
{
    const bool automatic = inspect_auto();
    if (s_mode_shown != (int8_t)automatic) {
        s_mode_shown = (int8_t)automatic;
        lv_obj_set_style_bg_color(s_bar, HMI_C(automatic ? HMI_BG : HMI_CAUTION_BG), 0);
        lv_obj_set_style_border_width(s_bar, automatic ? 0 : HMI_S(2), 0);
        for (int i = 0; i < 2; i++) {
            const bool on = (i == 0) == automatic;
            lv_obj_set_style_bg_color(s_mode_btn[i], HMI_C(i ? AMBER : HMI_ACCENT), 0);
            lv_obj_set_style_bg_opa(s_mode_btn[i], on ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            lv_obj_set_style_text_color(s_mode_label[i], HMI_C(on ? HMI_WHITE : HMI_TEXT_2), 0);
        }
        hmi_show(s_locked, !automatic);
    }
    panel_cfg_t pc;
    panel_cfg_get(&pc);
    hmi_show(s_sensor_off, automatic && !pc.use_watch);
    for (int i = 0; i < 2; i++) { /* the operator's way to the two pages; the menu has them too */
        const bar_btn_t *b = &s_bar_btn[i];
        const bool open = s_page == b->page;
        hmi_show(b->obj, !s_rail_shown);
        hmi_icon_set(b->icon, open ? HMI_ICON_CHEVRON_LEFT : s_pages[b->page].icon);
        hmi_set_text(b->label, open ? "Back" : s_pages[b->page].name);
    }
}

static void bar_btn_cb(lv_event_t *e)
{
    const hmi_page_t page = (hmi_page_t)(uintptr_t)lv_event_get_user_data(e);
    hmi_shell_show(s_page == page ? HMI_PAGE_MAIN : page);
}

static void say(const char *title, const char *text)
{
    hmi_confirm(title, text, "OK", false, NULL, NULL);
}

static const char *menu_password(void);

static void unlock_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL) {
        return; /* Cancel */
    }
    if (strcmp(text, menu_password()) != 0) {
        say("Wrong password", "The mode is not changed. Tap MANUAL to try again.");
        return;
    }
    const char *why = "";
    const inspect_err_t err = inspect_auto_set(false, &why);
    if (err != INSPECT_ERR_NONE) {
        hmi_refusal_show("Cannot change to MANUAL", err, why);
        return;
    }
    hmi_shell_set_rail(true);
    hmi_shell_show(HMI_PAGE_JOG);
}

static void to_manual_cb(lv_event_t *e)
{
    (void)e;
    if (s_rail_shown) {
        return;
    }
    inspect_view(&s_v);
    if (s_v.seq.busy) {
        say("The machine is running", "Wait until it is done or press STOP, then tap MANUAL.");
        return;
    }
    hmi_text_input("Change to MANUAL", "Enter the password", "", true, 1, HMI_MENU_PW_MAX, unlock_cb, NULL);
}

static void to_auto_cb(lv_event_t *e)
{
    (void)e;
    if (inspect_auto()) {
        hmi_shell_show(HMI_PAGE_MAIN);
        return;
    }
    panel_status_t p;
    panel_status(&p);
    if (p.force) {
        say("Cannot change to AUTO", "The outputs are forced in Settings › IO board.\nSwitch Force outputs off first.");
        return;
    }
    const char *why = "";
    const inspect_err_t err = inspect_auto_set(true, &why);
    if (err == INSPECT_ERR_BUSY) {
        say("The machine is running", "Press STOP, wait until it stands still, then tap AUTO.");
        return;
    }
    if (err != INSPECT_ERR_NONE) {
        hmi_refusal_show("Cannot change to AUTO", err, why);
        return;
    }
    hmi_shell_set_rail(false);
    hmi_shell_show(HMI_PAGE_MAIN);
}

static void shell_timer_cb(lv_timer_t *t)
{
    (void)t;
    const bool automatic = inspect_auto();
    static bool s_cycle; /* a cycle ran at the last tick */
    inspect_view(&s_v);
    const bool cycle = s_v.seq.busy && s_v.seq.run == INSPECT_RUN_CYCLE;
    if (automatic && s_rail_shown) { /* changed on the console */
        hmi_shell_set_rail(false);
        hmi_shell_show(HMI_PAGE_MAIN);
    } else if ((s_rail_shown || s_page != HMI_PAGE_MAIN) && !s_v.seq.busy &&
               lv_display_get_inactive_time(NULL) > LOCK_IDLE_MS) {
        hmi_point_details_close(); /* nobody there: the menu closes, Home comes back */
        hmi_shell_set_rail(false);
        hmi_shell_show(HMI_PAGE_MAIN);
    } else if (automatic && s_page != HMI_PAGE_MAIN && cycle && !s_cycle) {
        hmi_shell_show(HMI_PAGE_MAIN); /* a start shows its measuring; other pages can be opened after it */
    }
    s_cycle = cycle;
    bar_update();
    update_clock();
    update_badge();
    clock_lost_tick();
    hmi_inspect_tick();
}

static const char *menu_password(void)
{
    if (s_pw[0] == '\0') {
        pw_blob_t b;
        if (machine_store_load(PW_KEY, &b, sizeof(b)) == ESP_OK && b.version == PW_VERSION) {
            b.pw[HMI_MENU_PW_MAX] = '\0';
            strlcpy(s_pw, b.pw, sizeof(s_pw));
        }
        if (s_pw[0] == '\0') {
            strlcpy(s_pw, PW_DEFAULT, sizeof(s_pw));
        }
    }
    return s_pw;
}

/* The machine name in the title bar: one line at the full size if it fits, else two lines, a size smaller
 * when two at the full size do not fit in the bar; what still does not fit ends in dots (2026-12-15: names
 * up to 64 characters) */
static void name_fit(void)
{
    if (s_name == NULL) {
        return;
    }
    static const struct {
        int px, lines;
    } k[] = {{NAME_PX, 1}, {HMI_S(13), 2}, {HMI_S(11), 2}};
    const int n = (int)(sizeof(k) / sizeof(k[0]));
    lv_label_set_long_mode(s_name, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_height(s_name, LV_SIZE_CONTENT);
    int32_t h = 0;
    for (int i = 0; i < n; i++) {
        const lv_font_t *font = hmi_font(k[i].px, HMI_SEMIBOLD);
        const int32_t need = lv_font_get_line_height(font) * k[i].lines;
        if (need > HMI_TITLE_H) {
            continue; /* two lines of this size are taller than the bar */
        }
        lv_obj_set_style_text_font(s_name, font, 0);
        h = need;
        lv_obj_update_layout(s_name);
        if (lv_obj_get_height(s_name) <= need) {
            break;
        }
    }
    lv_label_set_long_mode(s_name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_name, h);
}

/* The switch of the mode: a grey track, the mode that is on filled */
static void mode_switch_create(lv_obj_t *bar)
{
    static const char *const names[2] = {"AUTO", "MANUAL"};
    lv_obj_t *track = hmi_box(bar, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_style_pad_all(track, HMI_S(2), 0);
    lv_obj_set_style_radius(track, HMI_S(6), 0);
    lv_obj_set_style_bg_color(track, HMI_C(HMI_STROKE_CTRL), 0);
    lv_obj_set_style_bg_opa(track, LV_OPA_COVER, 0);
    for (int i = 0; i < 2; i++) {
        lv_obj_t *b = hmi_box(track, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_size(b, MODE_W, MODE_H);
        lv_obj_set_clickable(b, true);
        lv_obj_set_ext_click_area(b, HMI_S(5));
        lv_obj_set_style_radius(b, HMI_S(5), 0);
        lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_add_event_cb(b, i ? to_manual_cb : to_auto_cb, LV_EVENT_CLICKED, NULL);
        s_mode_label[i] = hmi_label(b, names[i], HMI_S(15), HMI_SEMIBOLD, HMI_TEXT_2);
        s_mode_btn[i] = b;
    }
}

static void bar_btn_create(lv_obj_t *bar, int i, hmi_page_t page)
{
    bar_btn_t *b = &s_bar_btn[i];
    b->page = page;
    b->obj = hmi_control(bar, LV_SIZE_CONTENT, BAR_BTN_H);
    lv_obj_set_style_pad_hor(b->obj, HMI_S(11), 0);
    lv_obj_set_style_pad_column(b->obj, HMI_S(6), 0);
    lv_obj_set_style_radius(b->obj, HMI_S(6), 0);
    b->icon = hmi_icon(b->obj, s_pages[page].icon, HMI_S(16), HMI_TEXT);
    b->label = hmi_label(b->obj, s_pages[page].name, BAR_PX, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b->obj, bar_btn_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)page);
}

static void title_bar_create(lv_obj_t *scr)
{
    lv_obj_t *bar = hmi_box(scr, LV_FLEX_FLOW_ROW, HMI_S(12));
    s_bar = bar;
    lv_obj_set_size(bar, BOARD_LCD_H_RES, HMI_TITLE_H);
    lv_obj_set_style_pad_left(bar, HMI_S(12), 0);
    lv_obj_set_style_pad_right(bar, HMI_S(14), 0);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(bar, HMI_C(AMBER_LINE), 0);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *logo = lv_image_create(bar);
    lv_image_set_src(logo, &hmi_logo_bar);
    mode_switch_create(bar);

    /* The name takes what the rest leaves: name_fit() sizes it once the clock is in */
    s_name = hmi_label(bar, hmi_machine_name(), NAME_PX, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_name, 0);
    lv_obj_set_flex_grow(s_name, 1);
    lv_obj_set_style_text_line_space(s_name, 0, 0);

    s_locked = hmi_label(bar, "START locked", BAR_PX, HMI_SEMIBOLD, AMBER);
    s_sensor_off = hmi_tag(bar, true);
    lv_obj_set_style_text_font(lv_obj_get_child(s_sensor_off, 1), hmi_font(HMI_S(12), HMI_SEMIBOLD), 0);
    hmi_tag_set(s_sensor_off, "Sensor: OFF", 0xFFE08A, HMI_CAUTION);
    bar_btn_create(bar, 0, HMI_PAGE_RESULTS);
    bar_btn_create(bar, 1, HMI_PAGE_ALARMS);
    s_badge[1] = badge_create(s_bar_btn[1].obj);

    /* The clock, the full height of the bar to be easy to tap */
    lv_obj_t *clock = hmi_box(bar, LV_FLEX_FLOW_COLUMN, -HMI_S(2));
    lv_obj_set_height(clock, LV_PCT(100));
    lv_obj_set_clickable(clock, true);
    lv_obj_set_flex_align(clock, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER);
    s_clock = hmi_label(clock, "", HMI_S(16), HMI_SEMIBOLD, HMI_TEXT);
    s_date = hmi_label(clock, "", DATE_PX, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_add_event_cb(clock, clock_cb, LV_EVENT_CLICKED, NULL);
}

/* ---- The menu of MANUAL ---- */

static void nav_clicked_cb(lv_event_t *e)
{
    hmi_shell_show((hmi_page_t)(uintptr_t)lv_event_get_user_data(e));
}

static void nav_item_create(nav_item_t *it, lv_obj_t *rail, hmi_page_t page)
{
    it->obj = hmi_box(rail, LV_FLEX_FLOW_COLUMN, HMI_S(4));
    lv_obj_set_clickable(it->obj, true);
    lv_obj_set_size(it->obj, NAV_ITEM_W, NAV_ITEM_H);
    lv_obj_set_style_radius(it->obj, HMI_S(6), 0);
    lv_obj_set_style_bg_color(it->obj, HMI_C(AMBER_NAV), 0);
    lv_obj_set_style_bg_color(it->obj, HMI_C(HMI_SUBTLE), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_flex_align(it->obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(it->obj, nav_clicked_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)page);

    it->icon = hmi_icon(it->obj, s_pages[page].icon, NAV_ICON, HMI_TEXT_2);
    it->label = hmi_label(it->obj, s_pages[page].name, NAV_LABEL_PX, HMI_REGULAR, HMI_TEXT_2);

    if (page == HMI_PAGE_ALARMS) { /* at the top right of the icon */
        s_badge[0] = badge_create(it->obj);
        lv_obj_set_ignore_layout(s_badge[0].obj, true);
        lv_obj_set_pos(s_badge[0].obj, NAV_ITEM_W / 2 + HMI_S(2), HMI_S(5));
    }
}

static void nav_select(hmi_page_t page)
{
    for (int i = 0; i < MENU_N; i++) {
        nav_item_t *it = &s_nav[s_menu[i]];
        const bool sel = s_menu[i] == page;
        lv_obj_set_style_bg_opa(it->obj, sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        hmi_icon_set_color(it->icon, sel ? HMI_TEXT : HMI_TEXT_2);
        lv_obj_set_style_text_font(it->label, hmi_font(NAV_LABEL_PX, sel ? HMI_SEMIBOLD : HMI_REGULAR), 0);
        lv_obj_set_style_text_color(it->label, HMI_C(sel ? HMI_TEXT : HMI_TEXT_2), 0);
    }
}

static void rail_create(lv_obj_t *scr)
{
    lv_obj_t *rail = hmi_box(scr, LV_FLEX_FLOW_COLUMN, HMI_S(4));
    s_rail = rail;
    lv_obj_set_hidden(rail, !s_rail_shown);
    lv_obj_set_pos(rail, 0, HMI_TITLE_H);
    lv_obj_set_size(rail, HMI_RAIL_W, BOARD_LCD_V_RES - HMI_TITLE_H);
    lv_obj_set_style_pad_ver(rail, HMI_S(8), 0);
    lv_obj_set_flex_align(rail, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = 0; i < MENU_N; i++) {
        nav_item_create(&s_nav[s_menu[i]], rail, (hmi_page_t)s_menu[i]);
    }
}

/* ---- Public ---- */

const char *hmi_machine_name(void)
{
    if (s_name_text[0] == '\0') { /* first use: the stored name, else the one built in */
        name_blob_t b;
        name_blob_v1_t b1;
        if (machine_store_load(NAME_KEY, &b, sizeof(b)) == ESP_OK && b.version == NAME_VERSION) {
            b.name[HMI_MACHINE_NAME_MAX] = '\0';
            strlcpy(s_name_text, b.name, sizeof(s_name_text));
        } else if (machine_store_load(NAME_KEY, &b1, sizeof(b1)) == ESP_OK && b1.version == 1) {
            b1.name[sizeof(b1.name) - 1] = '\0';
            strlcpy(s_name_text, b1.name, sizeof(s_name_text));
        }
        if (s_name_text[0] == '\0') {
            strlcpy(s_name_text, CONFIG_HMI_MACHINE_NAME, sizeof(s_name_text));
        }
    }
    return s_name_text;
}

esp_err_t hmi_menu_password_set(const char *pw)
{
    if (pw == NULL || strlen(pw) < HMI_MENU_PW_MIN || strlen(pw) > HMI_MENU_PW_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    pw_blob_t b = {.version = PW_VERSION};
    strlcpy(b.pw, pw, sizeof(b.pw));
    const esp_err_t err = machine_store_save(PW_KEY, &b, sizeof(b));
    if (err == ESP_OK) {
        strlcpy(s_pw, pw, sizeof(s_pw));
    }
    return err;
}

esp_err_t hmi_menu_password_reset(void)
{
    return hmi_menu_password_set(PW_DEFAULT);
}

esp_err_t hmi_machine_name_set(const char *name)
{
    if (name == NULL || name[0] == '\0' || strlen(name) > HMI_MACHINE_NAME_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    name_blob_t b = {.version = NAME_VERSION};
    strlcpy(b.name, name, sizeof(b.name));
    const esp_err_t err = machine_store_save(NAME_KEY, &b, sizeof(b));
    if (err == ESP_OK) {
        strlcpy(s_name_text, name, sizeof(s_name_text));
        if (s_name) {
            hmi_set_text(s_name, s_name_text);
            name_fit();
        }
    }
    return err;
}

lv_obj_t *hmi_page_header(lv_obj_t *page, const char *title, const char *caption, uint32_t caption_color)
{
    lv_obj_t *row = hmi_box(page, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_size(row, LV_PCT(100), HMI_HEADER_H);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(row, title, HMI_TITLE_PX, HMI_SEMIBOLD, HMI_TEXT);
    if (caption) {
        lv_obj_t *c = hmi_label(row, caption, HMI_FS_TEXT, HMI_REGULAR, caption_color);
        lv_obj_set_style_pad_top(c, HMI_S(5), 0);
        /* The caption takes what the actions leave and is cut with dots. */
        lv_obj_set_width(c, 0);
        lv_obj_set_flex_grow(c, 1);
        lv_label_set_long_mode(c, LV_LABEL_LONG_MODE_DOTS);
        /* One line plus the top pad: the height includes the pad, without it the descenders were cut. */
        lv_obj_set_height(c, lv_font_get_line_height(hmi_font(HMI_FS_TEXT, HMI_REGULAR)) + HMI_S(5));
    }
    return row;
}

static void show(hmi_page_t page, bool again)
{
    /* Selecting Settings again leaves its sub-page for the list, as in NavigationView. */
    if (page > HMI_PAGE_IO || (page == s_page && page != HMI_PAGE_SETTINGS && !again)) {
        return;
    }
    s_page = page;
    bar_update();
    update_badge();
    nav_select(page == HMI_PAGE_IO ? HMI_PAGE_SETTINGS : page); /* the IO monitor is under Settings */
    lv_obj_clean(s_page_area);
    if (page == HMI_PAGE_MAIN) {
        hmi_page_main_create(s_page_area);
    } else if (page == HMI_PAGE_RESULTS) {
        hmi_page_results_create(s_page_area);
    } else if (page == HMI_PAGE_TEACH) {
        hmi_page_manual_create(s_page_area, HMI_MANUAL_TEACH);
    } else if (page == HMI_PAGE_JOG) {
        hmi_page_manual_create(s_page_area, HMI_MANUAL_JOG);
    } else if (page == HMI_PAGE_IO) {
        hmi_page_io_create(s_page_area);
    } else if (page == HMI_PAGE_ALARMS) {
        hmi_page_alarms_create(s_page_area);
    } else {
        hmi_page_settings_create(s_page_area);
    }
}

void hmi_shell_show(hmi_page_t page)
{
    show(page, false);
}

void hmi_shell_reshow(hmi_page_t page)
{
    show(page, true);
}

hmi_page_t hmi_shell_page(void)
{
    return s_page;
}

/* The content layer right of the rail, or the full width while it is hidden */
static void page_area_place(void)
{
    const int32_t x = s_rail_shown ? HMI_RAIL_W : 0;
    lv_obj_set_pos(s_page_area, x, HMI_TITLE_H);
    lv_obj_set_size(s_page_area, BOARD_LCD_H_RES - x + LAYER_RADIUS, BOARD_LCD_V_RES - HMI_TITLE_H + LAYER_RADIUS);
}

void hmi_shell_set_rail(bool shown)
{
    if (s_rail == NULL || shown == s_rail_shown) {
        return;
    }
    s_rail_shown = shown;
    lv_obj_set_hidden(s_rail, !shown);
    page_area_place();
    bar_update();
    name_fit(); /* the room for the name changes with the buttons */
    if (s_page == HMI_PAGE_MAIN) {
        hmi_shell_reshow(HMI_PAGE_MAIN); /* its charts are drawn to the width they had */
    }
}

bool hmi_shell_rail_shown(void)
{
    return s_rail_shown;
}

/* ---- Page by name (console 'page' command, bench tests without touching the screen) ---- */

static const struct {
    const char *name;
    hmi_page_t page;
    int sub; /* hmi_settings_sub_t, or -1; for Manual: hmi_manual_view_t */
} s_page_names[] = {
    {"main", HMI_PAGE_MAIN, -1},
    {"results", HMI_PAGE_RESULTS, -1},
    {"manual", HMI_PAGE_JOG, HMI_MANUAL_JOG},
    {"jog", HMI_PAGE_JOG, HMI_MANUAL_JOG},
    {"teach", HMI_PAGE_TEACH, HMI_MANUAL_TEACH},
    {"io", HMI_PAGE_IO, -1},
    {"alarms", HMI_PAGE_ALARMS, -1},
    {"settings", HMI_PAGE_SETTINGS, -1},
    {"servo", HMI_PAGE_SETTINGS, HMI_SET_SERVO},
    {"ethercat", HMI_PAGE_SETTINGS, HMI_SET_ETHERCAT},
    {"system", HMI_PAGE_SETTINGS, HMI_SET_SYSTEM},
    {"info", HMI_PAGE_SETTINGS, HMI_SET_INFO},
    {"loadcell", HMI_PAGE_SETTINGS, HMI_SET_LOADCELL},
    {"result", HMI_PAGE_SETTINGS, HMI_SET_RESULT},
    {"press", HMI_PAGE_SETTINGS, HMI_SET_PRESS},
};

bool hmi_open_page(const char *name)
{
    size_t i = 0;
    while (i < sizeof(s_page_names) / sizeof(s_page_names[0]) && strcmp(s_page_names[i].name, name) != 0) {
        i++;
    }
    if (i == sizeof(s_page_names) / sizeof(s_page_names[0]) || s_page_area == NULL || !lvgl_port_lock(1000)) {
        return false;
    }
    if (s_page_names[i].page == HMI_PAGE_JOG || s_page_names[i].page == HMI_PAGE_TEACH) {
        hmi_manual_open((hmi_manual_view_t)s_page_names[i].sub);
    } else if (s_page_names[i].page == HMI_PAGE_SETTINGS && s_page_names[i].sub >= 0) {
        hmi_settings_open((hmi_settings_sub_t)s_page_names[i].sub);
    } else {
        hmi_shell_show(s_page_names[i].page);
    }
    lvgl_port_unlock();
    return true;
}

void hmi_shell_create(void)
{
    /* Mica under title bar and rail; the page lies on the content layer. */
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_style_all(scr);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, HMI_C(HMI_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    title_bar_create(scr);
    rail_create(scr);

    /* Content layer: it reaches past the right and bottom edges by its radius, so only its top-left
     * corner is round; the padding makes up for that. */
    s_page_area = hmi_box(scr, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    page_area_place();
    lv_obj_set_style_bg_color(s_page_area, HMI_C(HMI_PAGE_BG), 0);
    lv_obj_set_style_bg_opa(s_page_area, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_page_area, LAYER_RADIUS, 0);
    lv_obj_set_style_border_width(s_page_area, 1, 0);
    lv_obj_set_style_border_side(s_page_area, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT, 0);
    lv_obj_set_style_border_color(s_page_area, HMI_C(HMI_STROKE), 0);
    lv_obj_set_style_pad_top(s_page_area, HMI_PAGE_PAD_V, 0);
    lv_obj_set_style_pad_bottom(s_page_area, HMI_PAGE_PAD_V + LAYER_RADIUS, 0);
    lv_obj_set_style_pad_left(s_page_area, HMI_PAGE_PAD_H, 0);
    lv_obj_set_style_pad_right(s_page_area, HMI_PAGE_PAD_H + LAYER_RADIUS, 0);

    update_clock();
    update_badge();
    lv_timer_create(shell_timer_cb, 500, NULL);
    hmi_shell_show(HMI_PAGE_MAIN);
    name_fit();
}
