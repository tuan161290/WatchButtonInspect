/*
 * Shell of every page: v3, the Windows 11 look of the canvas mockup "v3" (user, 2026-12-07: "thanh
 * thoát như Windows"; 2026-12-08: no PIN, so no user button and no locks):
 *   title bar full width x 44 on Mica: the company logo (user, 2026-12-08), machine name, the current X, Y and A (user, 2026-12-07: seen
 *   on every page; Y is the Impact axis, AX1), the machine state pill, a Timers button (user,
 *   2026-12-08: the waits of the cycle a tap away, hmi_timers.c), EtherCAT and IO board icons and the
 *   clock (user, 2026-12-08: always shown, "Set clock" in amber until it is set; a tap sets it);
 *   navigation rail 76 px, as the Microsoft Store: icon over label, the selected item filled with an
 *   accent pill and a filled accent icon; Home, Teaching, Manual, and Alarms and Settings at the
 *   bottom (the IO monitor is a Settings sub-page);
 *   the page on the content layer: lighter than Mica, a stroke and a rounded corner at its top left.
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_lvgl_port.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_alarm.h"
#include "machine_clock.h"
#include "panel.h"

#define PILL_H        HMI_PX(32) /* machine state */
#define NAV_ITEM_W    HMI_PX(64)
#define NAV_ITEM_H    HMI_PX(58)
#define NAV_ICON      HMI_PX(24)
#define NAV_LABEL_PX  HMI_PX(15)
#define TRAY_ICON     HMI_PX(18)
#define POS_PERIOD_MS 250 /* refresh of the X, Y, A positions */
#define POS_PX        HMI_PX(18)
#define TITLE_BTN_H   HMI_PX(34) /* Timers */
#define NAME_PX       HMI_PX(16)
#define LAYER_RADIUS  HMI_PX(8)

typedef struct {
    lv_obj_t *obj;
    lv_obj_t *dot;
    lv_obj_t *label;
} pill_t;

typedef struct {
    lv_obj_t *obj;
    lv_obj_t *indicator;
    lv_obj_t *icon;
    lv_obj_t *label;
} nav_item_t;

static const struct {
    const char *name;
    hmi_icon_t icon;
} s_pages[HMI_PAGE_COUNT] = {
    [HMI_PAGE_MAIN] = {"Home", HMI_ICON_PLAY_CIRCLE},
    [HMI_PAGE_RESULTS] = {"Results", HMI_ICON_HISTORY},
    [HMI_PAGE_TEACH] = {"Teaching", HMI_ICON_TARGET},
    [HMI_PAGE_JOG] = {"Manual", HMI_ICON_MOVE},
    [HMI_PAGE_ALARMS] = {"Alarms", HMI_ICON_BELL},
    [HMI_PAGE_SETTINGS] = {"Settings", HMI_ICON_GEAR},
};

static nav_item_t s_nav[HMI_PAGE_COUNT];
static lv_obj_t *s_badge, *s_badge_label; /* alarm count on the Alarms item */
static lv_obj_t *s_page_area;
static hmi_page_t s_page = HMI_PAGE_COUNT + 1; /* none yet */
static pill_t s_state;
static lv_obj_t *s_bus_icon, *s_io_icon, *s_clock;
static int s_clock_set = -1; /* what s_clock shows: 1 the time, 0 "Set clock", -1 nothing yet */
static bool s_auto, s_running;
static char s_state_text[24] = "Stopped";
static hmi_status_t s_state_kind = HMI_STATUS_NEUTRAL;

/* Current positions in the title bar, in the order X, Y, A; Y is the Impact role (user's names) */
static const struct {
    int role;
    const char *letter;
    int16_t width; /* minimum of the value, so it does not shift as digits change */
} s_pos_ax[] = {
    {INSPECT_AX_X, "X", HMI_PX(54)},      /* "120.500" mm */
    {INSPECT_AX_IMPACT, "Y", HMI_PX(54)}, /* "11.482" mm */
    {INSPECT_AX_A, "A", HMI_PX(58)},      /* "-158.15" deg */
};
#define POS_N (int)(sizeof(s_pos_ax) / sizeof(s_pos_ax[0]))
static lv_obj_t *s_pos_label[POS_N];
static EXT_RAM_BSS_ATTR inspect_view_t s_pos_v;

/* ---- Title bar ---- */

/* Machine state pill: tinted fill and text of its kind; a ring for neutral, else a dot. */
static void update_state_pill(void)
{
    static const struct {
        uint32_t bg, fg;
    } k[] = {
        [HMI_STATUS_NEUTRAL] = {HMI_SUBTLE, HMI_TEXT},
        [HMI_STATUS_SUCCESS] = {HMI_SUCCESS_BG, HMI_SUCCESS},
        [HMI_STATUS_CAUTION] = {HMI_CAUTION_BG, HMI_CAUTION},
        [HMI_STATUS_CRITICAL] = {HMI_CRITICAL_BG, HMI_CRITICAL},
    };
    hmi_set_text(s_state.label, s_state_text);
    lv_obj_set_style_bg_color(s_state.obj, HMI_C(k[s_state_kind].bg), 0);
    lv_obj_set_style_text_color(s_state.label, HMI_C(k[s_state_kind].fg), 0);
    const bool ring = s_state_kind == HMI_STATUS_NEUTRAL;
    lv_obj_set_style_bg_opa(s_state.dot, ring ? LV_OPA_TRANSP : LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_state.dot, ring ? 2 : 0, 0);
    lv_obj_set_style_bg_color(s_state.dot, HMI_C(k[s_state_kind].fg), 0);
    lv_obj_set_style_border_color(s_state.dot, HMI_C(k[s_state_kind].fg), 0);
}

/* EtherCAT and IO board icons: grey while fine, amber or red otherwise. */
static void update_tray(void)
{
    hmi_bus_status_t st = {.state = HMI_BUS_STARTING};
    (void)hmi_bus_status_read(&st);
    uint32_t c = HMI_TEXT_OFF;
    switch (st.state) {
    case HMI_BUS_OP:
        c = HMI_TEXT_2;
        break;
    case HMI_BUS_OP_FAULT:
        c = HMI_CAUTION;
        break;
    case HMI_BUS_NO_LINK:
    case HMI_BUS_HELD:
        c = HMI_CRITICAL;
        break;
    case HMI_BUS_STARTING:
    default:
        break;
    }
    hmi_icon_set_color(s_bus_icon, c);

    panel_status_t ps;
    panel_status(&ps);
    hmi_icon_set_color(s_io_icon, ps.link_ok ? HMI_TEXT_2 : HMI_CRITICAL);

    char t[12] = "Set clock";
    const int set = machine_clock_valid();
    if (set) {
        const time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(t, sizeof(t), "%H:%M", &tm);
    }
    hmi_set_text(s_clock, t);
    if (set != s_clock_set) {
        s_clock_set = set;
        lv_obj_set_style_text_color(s_clock, HMI_C(set ? HMI_TEXT : HMI_CAUTION), 0);
    }
}

static void timers_cb(lv_event_t *e)
{
    (void)e;
    hmi_timers_open();
}

static void clock_done_cb(const struct tm *local, void *user)
{
    (void)user;
    (void)machine_clock_set_local(local);
    update_tray();
}

/* A tap on the clock sets it (also in Settings > Results and USB) */
static void clock_cb(lv_event_t *e)
{
    (void)e;
    struct tm tm = {.tm_year = 126, .tm_mday = 1};
    if (machine_clock_valid()) {
        const time_t now = time(NULL);
        localtime_r(&now, &tm);
    }
    hmi_datetime("Set date and time", &tm, clock_done_cb, NULL);
}

/* Number of alarms in the current list: a red InfoBadge with errors, amber with warnings only. */
static void update_badge(void)
{
    int total, errors;
    machine_alarm_counts(&total, &errors, NULL);
    if (total == 0) {
        hmi_show(s_badge, false);
        return;
    }
    char t[8];
    snprintf(t, sizeof(t), total > 99 ? "99+" : "%d", total);
    hmi_set_text(s_badge_label, t);
    lv_obj_set_style_bg_color(s_badge, HMI_C(errors ? HMI_CRITICAL : HMI_CAUTION), 0);
    hmi_show(s_badge, true);
}

/* X, Y, A: the value in the axis' unit; amber while not homed, red on a fault, a dash if absent */
static void update_positions(void)
{
    inspect_view(&s_pos_v);
    for (int i = 0; i < POS_N; i++) {
        const inspect_axis_view_t *a = &s_pos_v.ax[s_pos_ax[i].role];
        char t[24];
        uint32_t color = HMI_TEXT;
        if (!s_pos_v.bus_ok || !a->present) {
            snprintf(t, sizeof(t), "-");
            color = HMI_TEXT_3;
        } else {
            double upp;
            const char *unit;
            inspect_axis_scale(s_pos_ax[i].role, &upp, &unit);
            const int dec = strcmp(unit, "deg") == 0 ? 2 : 3;
            snprintf(t, sizeof(t), "%.*f", dec, upp != 0.0 ? (double)a->pos / upp : 0.0);
            color = a->fault ? HMI_CRITICAL : !a->homed ? HMI_CAUTION : HMI_TEXT;
        }
        hmi_set_text(s_pos_label[i], t);
        lv_obj_set_style_text_color(s_pos_label[i], HMI_C(color), 0);
    }
}

static void pos_timer_cb(lv_timer_t *t)
{
    (void)t;
    update_positions();
}

static void shell_timer_cb(lv_timer_t *t)
{
    (void)t;
    update_tray();
    update_badge();
    hmi_inspect_tick();
}

static void title_bar_create(lv_obj_t *scr)
{
    lv_obj_t *bar = hmi_box(scr, LV_FLEX_FLOW_ROW, HMI_PX(10));
    lv_obj_set_size(bar, BOARD_LCD_H_RES, HMI_TITLE_H);
    lv_obj_set_style_pad_left(bar, HMI_PX(14), 0);
    lv_obj_set_style_pad_right(bar, HMI_PX(14), 0);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_image_set_src(lv_image_create(bar), &hmi_logo_small);
    /* The name takes what the rest leaves, cut with dots (a long state text) */
    lv_obj_t *name = hmi_label(bar, CONFIG_HMI_MACHINE_NAME, NAME_PX, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(name, 0);
    lv_obj_set_flex_grow(name, 1);
    lv_label_set_long_mode(name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(name, lv_font_get_line_height(hmi_font(NAME_PX, HMI_REGULAR)));

    lv_obj_t *pos = hmi_box(bar, LV_FLEX_FLOW_ROW, HMI_PX(12));
    lv_obj_set_flex_align(pos, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    for (int i = 0; i < POS_N; i++) {
        lv_obj_t *item = hmi_box(pos, LV_FLEX_FLOW_ROW, HMI_PX(5));
        lv_obj_set_flex_align(item, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
        lv_obj_t *letter = hmi_label(item, s_pos_ax[i].letter, HMI_PX(15), HMI_SEMIBOLD, HMI_TEXT_3);
        lv_obj_set_style_pad_bottom(letter, HMI_PX(1), 0); /* on the baseline of the larger value */
        s_pos_label[i] = hmi_label(item, "", POS_PX, HMI_REGULAR, HMI_TEXT);
        lv_obj_set_style_min_width(s_pos_label[i], s_pos_ax[i].width, 0); /* a longer value widens it */
    }

    s_state.obj = hmi_box(bar, LV_FLEX_FLOW_ROW, HMI_PX(7));
    lv_obj_set_height(s_state.obj, PILL_H);
    lv_obj_set_style_pad_hor(s_state.obj, HMI_PX(11), 0);
    lv_obj_set_style_radius(s_state.obj, PILL_H / 2, 0);
    lv_obj_set_style_bg_opa(s_state.obj, LV_OPA_COVER, 0);
    lv_obj_set_flex_align(s_state.obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_state.dot = hmi_box(s_state.obj, -1, 0);
    lv_obj_set_size(s_state.dot, HMI_PX(8), HMI_PX(8));
    lv_obj_set_style_radius(s_state.dot, LV_RADIUS_CIRCLE, 0);
    s_state.label = hmi_label(s_state.obj, "", HMI_PX(16), HMI_SEMIBOLD, HMI_TEXT);

    lv_obj_t *timers = hmi_control(bar, LV_SIZE_CONTENT, TITLE_BTN_H);
    lv_obj_set_style_pad_hor(timers, HMI_PX(8), 0);
    lv_obj_set_style_pad_column(timers, HMI_PX(6), 0);
    hmi_icon(timers, HMI_ICON_CLOCK, TRAY_ICON, HMI_TEXT);
    hmi_label(timers, "Timers", HMI_PX(16), HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(timers, timers_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *tray = hmi_box(bar, LV_FLEX_FLOW_ROW, HMI_PX(8));
    s_bus_icon = hmi_icon(tray, HMI_ICON_NETWORK, TRAY_ICON, HMI_TEXT_OFF);
    s_io_icon = hmi_icon(tray, HMI_ICON_CHIP, TRAY_ICON, HMI_TEXT_OFF);
    /* The clock, the full height of the bar to be easy to tap */
    lv_obj_t *clock = hmi_box(bar, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_height(clock, HMI_TITLE_H);
    lv_obj_set_clickable(clock, true);
    lv_obj_set_flex_align(clock, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_clock = hmi_label(clock, "", POS_PX, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(clock, clock_cb, LV_EVENT_CLICKED, NULL);
}

/* ---- Navigation rail ---- */

static void nav_clicked_cb(lv_event_t *e)
{
    hmi_shell_show((hmi_page_t)(uintptr_t)lv_event_get_user_data(e));
}

static void nav_item_create(nav_item_t *it, lv_obj_t *rail, hmi_page_t page)
{
    it->obj = hmi_box(rail, LV_FLEX_FLOW_COLUMN, HMI_PX(3));
    lv_obj_set_clickable(it->obj, true);
    lv_obj_set_size(it->obj, NAV_ITEM_W, NAV_ITEM_H);
    lv_obj_set_style_radius(it->obj, HMI_PX(6), 0);
    lv_obj_set_style_bg_color(it->obj, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_flex_align(it->obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(it->obj, nav_clicked_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)page);

    it->indicator = hmi_box(it->obj, -1, 0);
    lv_obj_set_ignore_layout(it->indicator, true);
    lv_obj_set_hidden(it->indicator, true);
    lv_obj_set_size(it->indicator, HMI_PX(3), HMI_PX(16));
    lv_obj_set_pos(it->indicator, 0, (NAV_ITEM_H - HMI_PX(16)) / 2);
    lv_obj_set_style_radius(it->indicator, HMI_PX(2), 0);
    lv_obj_set_style_bg_color(it->indicator, HMI_C(HMI_ACCENT), 0);
    lv_obj_set_style_bg_opa(it->indicator, LV_OPA_COVER, 0);

    it->icon = hmi_icon(it->obj, s_pages[page].icon, NAV_ICON, HMI_TEXT);
    it->label = hmi_label(it->obj, s_pages[page].name, NAV_LABEL_PX, HMI_REGULAR, HMI_TEXT_2);

    if (page == HMI_PAGE_ALARMS) { /* InfoBadge at the top right of the icon */
        s_badge = hmi_box(it->obj, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_ignore_layout(s_badge, true);
        lv_obj_set_hidden(s_badge, true);
        lv_obj_set_pos(s_badge, NAV_ITEM_W / 2 + HMI_PX(2), HMI_PX(5));
        lv_obj_set_height(s_badge, HMI_PX(17));
        lv_obj_set_style_min_width(s_badge, HMI_PX(17), 0);
        lv_obj_set_style_pad_hor(s_badge, HMI_PX(4), 0);
        lv_obj_set_style_radius(s_badge, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(s_badge, HMI_C(HMI_CRITICAL), 0);
        lv_obj_set_style_bg_opa(s_badge, LV_OPA_COVER, 0);
        lv_obj_set_flex_align(s_badge, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        s_badge_label = hmi_label(s_badge, "", HMI_PX(13), HMI_SEMIBOLD, HMI_WHITE);
    }
}

static void nav_select(hmi_page_t page)
{
    for (int i = 0; i < HMI_PAGE_COUNT; i++) {
        nav_item_t *it = &s_nav[i];
        bool sel = i == (int)page;
        lv_obj_set_style_bg_opa(it->obj, sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_hidden(it->indicator, !sel);
        hmi_icon_set(it->icon, sel ? (hmi_icon_t)(s_pages[i].icon | HMI_ICON_FILLED) : s_pages[i].icon);
        hmi_icon_set_color(it->icon, sel ? HMI_ACCENT : HMI_TEXT);
        lv_obj_set_style_text_font(it->label, hmi_font(NAV_LABEL_PX, sel ? HMI_SEMIBOLD : HMI_REGULAR), 0);
        lv_obj_set_style_text_color(it->label, HMI_C(sel ? HMI_TEXT : HMI_TEXT_2), 0);
    }
}

static void rail_create(lv_obj_t *scr)
{
    lv_obj_t *rail = hmi_box(scr, LV_FLEX_FLOW_COLUMN, HMI_PX(2));
    lv_obj_set_pos(rail, 0, HMI_TITLE_H);
    lv_obj_set_size(rail, HMI_RAIL_W, BOARD_LCD_V_RES - HMI_TITLE_H);
    lv_obj_set_style_pad_top(rail, HMI_PX(2), 0);
    lv_obj_set_style_pad_bottom(rail, HMI_PX(8), 0);
    lv_obj_set_flex_align(rail, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = HMI_PAGE_MAIN; i < HMI_PAGE_ALARMS; i++) {
        nav_item_create(&s_nav[i], rail, (hmi_page_t)i);
    }
    hmi_spacer(rail);
    nav_item_create(&s_nav[HMI_PAGE_ALARMS], rail, HMI_PAGE_ALARMS);
    nav_item_create(&s_nav[HMI_PAGE_SETTINGS], rail, HMI_PAGE_SETTINGS);
}

/* ---- Public ---- */

lv_obj_t *hmi_page_header(lv_obj_t *page, const char *title, const char *caption, uint32_t caption_color)
{
    lv_obj_t *row = hmi_box(page, LV_FLEX_FLOW_ROW, HMI_PX(10));
    lv_obj_set_size(row, LV_PCT(100), HMI_HEADER_H);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(row, title, HMI_TITLE_PX, HMI_SEMIBOLD, HMI_TEXT);
    if (caption) {
        lv_obj_t *c = hmi_label(row, caption, HMI_FS_TEXT, HMI_REGULAR, caption_color);
        lv_obj_set_style_pad_top(c, HMI_PX(5), 0);
        /* The caption takes what the actions leave and is cut with dots. */
        lv_obj_set_width(c, 0);
        lv_obj_set_flex_grow(c, 1);
        lv_label_set_long_mode(c, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(c, lv_font_get_line_height(hmi_font(HMI_FS_TEXT, HMI_REGULAR)));
    }
    return row;
}

void hmi_shell_set_status(const char *text, hmi_status_t kind)
{
    snprintf(s_state_text, sizeof(s_state_text), "%s", text);
    s_state_kind = kind <= HMI_STATUS_CRITICAL ? kind : HMI_STATUS_NEUTRAL;
    s_running = kind == HMI_STATUS_SUCCESS;
    if (s_state.obj) {
        update_state_pill();
    }
}

void hmi_shell_set_machine(bool auto_mode, bool running)
{
    s_auto = auto_mode;
    hmi_shell_set_status(running ? "Running" : "Stopped", running ? HMI_STATUS_SUCCESS : HMI_STATUS_NEUTRAL);
}

bool hmi_shell_auto_mode(void)
{
    return s_auto;
}

bool hmi_shell_running(void)
{
    return s_running;
}

static void show(hmi_page_t page, bool again)
{
    /* Selecting Settings again leaves its sub-page for the list, as in NavigationView. */
    if (page > HMI_PAGE_IO || (page == s_page && page != HMI_PAGE_SETTINGS && !again)) {
        return;
    }
    s_page = page;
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
    lv_obj_set_pos(s_page_area, HMI_RAIL_W, HMI_TITLE_H);
    lv_obj_set_size(s_page_area, BOARD_LCD_H_RES - HMI_RAIL_W + LAYER_RADIUS,
                    BOARD_LCD_V_RES - HMI_TITLE_H + LAYER_RADIUS);
    lv_obj_set_style_bg_color(s_page_area, HMI_C(HMI_LAYER), 0);
    lv_obj_set_style_bg_opa(s_page_area, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_page_area, LAYER_RADIUS, 0);
    lv_obj_set_style_border_width(s_page_area, 1, 0);
    lv_obj_set_style_border_side(s_page_area, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT, 0);
    lv_obj_set_style_border_color(s_page_area, HMI_C(HMI_STROKE), 0);
    lv_obj_set_style_pad_top(s_page_area, HMI_PAGE_PAD_V, 0);
    lv_obj_set_style_pad_bottom(s_page_area, HMI_PAGE_PAD_V + LAYER_RADIUS, 0);
    lv_obj_set_style_pad_left(s_page_area, HMI_PAGE_PAD_H, 0);
    lv_obj_set_style_pad_right(s_page_area, HMI_PAGE_PAD_H + LAYER_RADIUS, 0);

#if CONFIG_HMI_DEMO_DATA
    hmi_shell_set_machine(true, true);
#else
    hmi_shell_set_machine(false, false);
#endif
    update_tray();
    update_badge();
    lv_timer_create(shell_timer_cb, 500, NULL);
    update_positions();
    lv_timer_create(pos_timer_cb, POS_PERIOD_MS, NULL);
    hmi_shell_show(HMI_PAGE_MAIN);
}
