/*
 * Shell of every page, after the EthercatHMI mockup (its docs/HMI_THEME.md section 1), fitted to
 * the 4" 800x480 display used bare-handed (user, 2026-11-26):
 *   title bar 800x56: app tile, machine name, the current X, Y and A in small type (user, 2026-12-07:
 *   seen on every page; Y is the Impact axis, AX1), status chips (machine state, EtherCAT); no clock
 *   (user, 2026-11-26), no mode, user or CPU chip (the CPU load is on the console, 'cpu');
 *   navigation rail 96 px: Main, Teaching, Jog, Alarms, and Settings at the bottom (the IO monitor
 *   is a Settings sub-page);
 *   page area 704x424, all on one solid grey background.
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_lvgl_port.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_alarm.h"

#define CHIP_H        40
#define NAV_ITEM_W    88
#define NAV_ITEM_H    78
#define NAV_ICON      30
#define NAV_LABEL_PX  HMI_FS_TINY
#define TILE          34 /* app tile of the title bar */
#define POS_PERIOD_MS 250 /* refresh of the X, Y, A positions */
#define POS_PX        HMI_FS_TINY
#define NAME_PX       20 /* machine name; was HMI_FS_LARGE before X, Y, A came into the title bar */

typedef enum {
    CHIP_NEUTRAL,
    CHIP_SUCCESS,
    CHIP_CAUTION,
    CHIP_CRITICAL,
} chip_kind_t;

typedef struct {
    lv_obj_t *obj;
    lv_obj_t *icon;   /* icon or dot */
    lv_obj_t *label;
} chip_t;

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
    [HMI_PAGE_MAIN] = {"Main", HMI_ICON_HOME},
    [HMI_PAGE_TEACH] = {"Teaching", HMI_ICON_DOCUMENT},
    [HMI_PAGE_JOG] = {"Jog", HMI_ICON_MOVE},
    [HMI_PAGE_ALARMS] = {"Alarms", HMI_ICON_BELL},
    [HMI_PAGE_SETTINGS] = {"Settings", HMI_ICON_GEAR},
};

static nav_item_t s_nav[HMI_PAGE_COUNT];
static lv_obj_t *s_badge, *s_badge_label; /* alarm count on the Alarms item */
static lv_obj_t *s_page_area;
static hmi_page_t s_page = HMI_PAGE_COUNT + 1; /* none yet */
static chip_t s_state_chip, s_bus_chip;
static bool s_auto, s_running;
static char s_state_text[24] = "Stopped";
static hmi_status_t s_state_kind = HMI_STATUS_NEUTRAL;

/* Current positions in the title bar, in the order X, Y, A; Y is the Impact role (user's names) */
static const struct {
    int role;
    const char *letter;
    int16_t width; /* minimum, so the values do not shift as digits change */
} s_pos_ax[] = {
    {INSPECT_AX_X, "X", 64},      /* "X 12.345" rev */
    {INSPECT_AX_IMPACT, "Y", 64}, /* "Y 46.695" mm */
    {INSPECT_AX_A, "A", 76},      /* "A -158.15" deg */
};
#define POS_N (int)(sizeof(s_pos_ax) / sizeof(s_pos_ax[0]))
static lv_obj_t *s_pos_label[POS_N];
static EXT_RAM_BSS_ATTR inspect_view_t s_pos_v;

/* ---- Chips ---- */

static void chip_style(chip_t *c, chip_kind_t kind)
{
    static const struct {
        uint32_t bg, fg;
        lv_opa_t stroke_opa;
    } k[] = {
        [CHIP_NEUTRAL] = {HMI_WHITE, HMI_TEXT, HMI_STROKE_OPA},
        [CHIP_SUCCESS] = {HMI_SUCCESS_BG, HMI_SUCCESS, LV_OPA_20},
        [CHIP_CAUTION] = {HMI_CAUTION_BG, HMI_CAUTION, LV_OPA_20},
        [CHIP_CRITICAL] = {HMI_CRITICAL_BG, HMI_CRITICAL, LV_OPA_20},
    };
    lv_obj_set_style_bg_color(c->obj, HMI_C(k[kind].bg), 0);
    lv_obj_set_style_border_color(c->obj, kind == CHIP_NEUTRAL ? lv_color_black() : HMI_C(k[kind].fg), 0);
    lv_obj_set_style_border_opa(c->obj, k[kind].stroke_opa, 0);
    lv_obj_set_style_text_color(c->label, HMI_C(k[kind].fg), 0);
}

static void dot_color(lv_obj_t *dot, uint32_t color)
{
    lv_obj_set_style_bg_color(dot, HMI_C(color), 0);
}

static void chip_create(chip_t *c, lv_obj_t *parent, bool with_icon)
{
    c->obj = hmi_box(parent, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_height(c->obj, CHIP_H);
    lv_obj_set_style_pad_hor(c->obj, 10, 0);
    lv_obj_set_style_radius(c->obj, CHIP_H / 2, 0);
    lv_obj_set_style_bg_opa(c->obj, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(c->obj, 1, 0);
    lv_obj_set_flex_align(c->obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    if (with_icon) {
        c->icon = hmi_icon(c->obj, HMI_ICON_SYNC, 22, HMI_TEXT);
    } else {
        c->icon = hmi_box(c->obj, -1, 0);
        lv_obj_set_size(c->icon, 12, 12);
        lv_obj_set_style_radius(c->icon, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(c->icon, LV_OPA_COVER, 0);
    }
    c->label = hmi_label(c->obj, "", HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT);
    chip_style(c, CHIP_NEUTRAL);
}

static void update_machine_chips(void)
{
    static const uint32_t dot[] = {
        [HMI_STATUS_NEUTRAL] = HMI_TEXT,
        [HMI_STATUS_SUCCESS] = HMI_SUCCESS,
        [HMI_STATUS_CAUTION] = HMI_CAUTION,
        [HMI_STATUS_CRITICAL] = HMI_CRITICAL,
    };
    hmi_set_text(s_state_chip.label, s_state_text);
    chip_style(&s_state_chip, (chip_kind_t)s_state_kind);
    dot_color(s_state_chip.icon, dot[s_state_kind]);
}

static void update_bus_chip(void)
{
    hmi_bus_status_t st = {.state = HMI_BUS_STARTING};
    (void)hmi_bus_status_read(&st);

    char text[40];
    uint32_t dot = HMI_RING;
    switch (st.state) {
    case HMI_BUS_NO_LINK:
        snprintf(text, sizeof(text), "No link");
        dot = HMI_CRITICAL;
        break;
    case HMI_BUS_HELD:
        snprintf(text, sizeof(text), "EtherCAT PRE-OP");
        dot = HMI_CRITICAL;
        break;
    case HMI_BUS_OP:
    case HMI_BUS_OP_FAULT:
        snprintf(text, sizeof(text), "EtherCAT OP"); /* the cycle time is on Settings > EtherCAT */
        dot = st.state == HMI_BUS_OP ? HMI_SUCCESS : HMI_CAUTION;
        break;
    case HMI_BUS_STARTING:
    default:
        snprintf(text, sizeof(text), "EtherCAT");
        break;
    }
    if (strcmp(lv_label_get_text(s_bus_chip.label), text) != 0) {
        lv_label_set_text(s_bus_chip.label, text);
    }
    dot_color(s_bus_chip.icon, dot);
}

/* Number of alarms in the current list; red with errors, amber with warnings only. */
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
            snprintf(t, sizeof(t), "%s -", s_pos_ax[i].letter);
            color = HMI_TEXT_2;
        } else {
            double upp;
            const char *unit;
            inspect_axis_scale(s_pos_ax[i].role, &upp, &unit);
            const int dec = strcmp(unit, "deg") == 0 ? 2 : 3;
            snprintf(t, sizeof(t), "%s %.*f", s_pos_ax[i].letter, dec, upp != 0.0 ? (double)a->pos / upp : 0.0);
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
    update_bus_chip();
    update_badge();
    hmi_inspect_tick();
}

/* ---- Title bar ---- */

static void title_bar_create(lv_obj_t *scr)
{
    lv_obj_t *bar = hmi_box(scr, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_size(bar, BOARD_LCD_H_RES, HMI_TITLE_H);
    lv_obj_set_style_pad_left(bar, (HMI_RAIL_W - TILE) / 2, 0); /* the tile sits over the rail icons */
    lv_obj_set_style_pad_right(bar, 12, 0);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *tile = hmi_box(bar, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(tile, TILE, TILE);
    lv_obj_set_style_radius(tile, 8, 0);
    lv_obj_set_style_bg_color(tile, HMI_C(HMI_ACCENT), 0);
    lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
    lv_obj_set_flex_align(tile, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_icon(tile, HMI_ICON_APP, 20, HMI_WHITE);
    /* The name takes what the positions and chips leave, cut with dots (a long state chip) */
    lv_obj_t *name = hmi_label(bar, CONFIG_HMI_MACHINE_NAME, NAME_PX, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(name, 0);
    lv_obj_set_flex_grow(name, 1);
    lv_label_set_long_mode(name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(name, lv_font_get_line_height(hmi_font(NAME_PX, HMI_SEMIBOLD)));

    lv_obj_t *chips = hmi_box(bar, LV_FLEX_FLOW_ROW, 6);
    lv_obj_set_flex_align(chips, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *pos = hmi_box(chips, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_style_pad_right(pos, 4, 0);
    lv_obj_set_flex_align(pos, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = 0; i < POS_N; i++) {
        s_pos_label[i] = hmi_label(pos, "", POS_PX, HMI_REGULAR, HMI_TEXT);
        lv_obj_set_style_min_width(s_pos_label[i], s_pos_ax[i].width, 0); /* a longer value widens it */
    }
    chip_create(&s_state_chip, chips, false);
    chip_create(&s_bus_chip, chips, false);

}

/* ---- Navigation rail ---- */

static void nav_clicked_cb(lv_event_t *e)
{
    hmi_shell_show((hmi_page_t)(uintptr_t)lv_event_get_user_data(e));
}

static void nav_item_create(nav_item_t *it, lv_obj_t *rail, hmi_page_t page)
{
    it->obj = hmi_box(rail, LV_FLEX_FLOW_COLUMN, 2);
    lv_obj_set_clickable(it->obj, true);
    lv_obj_set_size(it->obj, NAV_ITEM_W, NAV_ITEM_H);
    lv_obj_set_style_radius(it->obj, 8, 0);
    lv_obj_set_style_bg_color(it->obj, HMI_C(HMI_WHITE), 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_color(it->obj, lv_color_black(), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(it->obj, HMI_TINT_OPA, LV_STATE_PRESSED);
    lv_obj_set_flex_align(it->obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(it->obj, nav_clicked_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)page);

    it->indicator = hmi_box(it->obj, -1, 0);
    lv_obj_set_ignore_layout(it->indicator, true);
    lv_obj_set_hidden(it->indicator, true);
    lv_obj_set_size(it->indicator, 4, 30);
    lv_obj_set_pos(it->indicator, 0, (NAV_ITEM_H - 30) / 2);
    lv_obj_set_style_radius(it->indicator, 2, 0);
    lv_obj_set_style_bg_color(it->indicator, HMI_C(HMI_ACCENT), 0);
    lv_obj_set_style_bg_opa(it->indicator, LV_OPA_COVER, 0);

    it->icon = hmi_icon(it->obj, s_pages[page].icon, NAV_ICON, HMI_TEXT);
    it->label = hmi_label(it->obj, s_pages[page].name, NAV_LABEL_PX, HMI_REGULAR, HMI_TEXT_2);

    if (page == HMI_PAGE_ALARMS) {
        s_badge = hmi_box(it->obj, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_ignore_layout(s_badge, true);
        lv_obj_set_hidden(s_badge, true);
        lv_obj_set_pos(s_badge, NAV_ITEM_W / 2 + 6, 4);
        lv_obj_set_height(s_badge, 24);
        lv_obj_set_style_min_width(s_badge, 24, 0);
        lv_obj_set_style_pad_hor(s_badge, 6, 0);
        lv_obj_set_style_radius(s_badge, 12, 0);
        lv_obj_set_style_bg_color(s_badge, HMI_C(HMI_CRITICAL), 0);
        lv_obj_set_style_bg_opa(s_badge, LV_OPA_COVER, 0);
        lv_obj_set_flex_align(s_badge, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        s_badge_label = hmi_label(s_badge, "", HMI_FS_TINY, HMI_SEMIBOLD, HMI_WHITE);
    }
}

static void nav_select(hmi_page_t page)
{
    for (int i = 0; i < HMI_PAGE_COUNT; i++) {
        nav_item_t *it = &s_nav[i];
        bool sel = i == (int)page;
        lv_obj_set_style_bg_opa(it->obj, sel ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
        lv_obj_set_hidden(it->indicator, !sel);
        hmi_icon_set_color(it->icon, sel ? HMI_ACCENT : HMI_TEXT);
        lv_obj_set_style_text_font(it->label, hmi_font(NAV_LABEL_PX, sel ? HMI_SEMIBOLD : HMI_REGULAR), 0);
        lv_obj_set_style_text_color(it->label, HMI_C(sel ? HMI_TEXT : HMI_TEXT_2), 0);
    }
}

static void rail_create(lv_obj_t *scr)
{
    lv_obj_t *rail = hmi_box(scr, LV_FLEX_FLOW_COLUMN, 4);
    lv_obj_set_pos(rail, 0, HMI_TITLE_H);
    lv_obj_set_size(rail, HMI_RAIL_W, BOARD_LCD_V_RES - HMI_TITLE_H);
    lv_obj_set_style_pad_top(rail, 2, 0);
    lv_obj_set_style_pad_bottom(rail, 6, 0);
    lv_obj_set_flex_align(rail, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = HMI_PAGE_MAIN; i < HMI_PAGE_SETTINGS; i++) {
        nav_item_create(&s_nav[i], rail, (hmi_page_t)i);
    }
    hmi_spacer(rail);
    nav_item_create(&s_nav[HMI_PAGE_SETTINGS], rail, HMI_PAGE_SETTINGS);
}

/* ---- Public ---- */

lv_obj_t *hmi_page_header(lv_obj_t *page, const char *title, const char *caption, uint32_t caption_color)
{
    lv_obj_t *row = hmi_box(page, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_size(row, LV_PCT(100), HMI_HEADER_H);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(row, title, HMI_TITLE_PX, HMI_SEMIBOLD, HMI_TEXT);
    if (caption) {
        lv_obj_t *c = hmi_label(row, caption, HMI_FS_SMALL, HMI_REGULAR, caption_color);
        lv_obj_set_style_pad_top(c, 4, 0);
        /* The caption takes what the actions leave and is cut with dots. */
        lv_obj_set_width(c, 0);
        lv_obj_set_flex_grow(c, 1);
        lv_label_set_long_mode(c, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_height(c, lv_font_get_line_height(hmi_font(HMI_FS_SMALL, HMI_REGULAR)));
    }
    return row;
}

void hmi_shell_set_status(const char *text, hmi_status_t kind)
{
    snprintf(s_state_text, sizeof(s_state_text), "%s", text);
    s_state_kind = kind <= HMI_STATUS_CRITICAL ? kind : HMI_STATUS_NEUTRAL;
    s_running = kind == HMI_STATUS_SUCCESS;
    if (s_state_chip.obj) {
        update_machine_chips();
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
    {"manual", HMI_PAGE_JOG, HMI_MANUAL_JOG},
    {"jog", HMI_PAGE_JOG, HMI_MANUAL_JOG},
    {"teach", HMI_PAGE_TEACH, HMI_MANUAL_TEACH},
#if CONFIG_ECAT_PATH
    {"interp", HMI_PAGE_JOG, HMI_MANUAL_INTERP},
#endif
    {"io", HMI_PAGE_IO, -1},
    {"alarms", HMI_PAGE_ALARMS, -1},
    {"settings", HMI_PAGE_SETTINGS, -1},
    {"servo", HMI_PAGE_SETTINGS, HMI_SET_SERVO},
    {"ethercat", HMI_PAGE_SETTINGS, HMI_SET_ETHERCAT},
    {"system", HMI_PAGE_SETTINGS, HMI_SET_SYSTEM},
    {"info", HMI_PAGE_SETTINGS, HMI_SET_INFO},
    {"loadcell", HMI_PAGE_SETTINGS, HMI_SET_LOADCELL},
    {"result", HMI_PAGE_SETTINGS, HMI_SET_RESULT},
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
    /* Bottom layer: one solid grey under title bar, rail and page (user, 2026-10-10: no gradient,
     * no dithering). Cards are white on it, controls sit on the cards. */
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_style_all(scr);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, HMI_C(HMI_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    title_bar_create(scr);
    rail_create(scr);

    /* Page area: only a padding box on the background. */
    s_page_area = hmi_box(scr, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_pos(s_page_area, HMI_RAIL_W, HMI_TITLE_H);
    lv_obj_set_size(s_page_area, BOARD_LCD_H_RES - HMI_RAIL_W, BOARD_LCD_V_RES - HMI_TITLE_H);
    lv_obj_set_style_pad_top(s_page_area, 2, 0);
    lv_obj_set_style_pad_right(s_page_area, 8, 0);
    lv_obj_set_style_pad_bottom(s_page_area, 8, 0);
    lv_obj_set_style_pad_left(s_page_area, 4, 0);

#if CONFIG_HMI_DEMO_DATA
    hmi_shell_set_machine(true, true);
#else
    hmi_shell_set_machine(false, false);
#endif
    update_bus_chip();
    update_badge();
    lv_timer_create(shell_timer_cb, 500, NULL);
    update_positions();
    lv_timer_create(pos_timer_cb, POS_PERIOD_MS, NULL);
    hmi_shell_show(HMI_PAGE_MAIN);
}
