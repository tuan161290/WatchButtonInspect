/*
 * Shell of every page: v3, the Windows 11 look of the canvas mockup "v3" (user, 2026-12-07: "thanh
 * thoát như Windows"; 2026-12-08: no PIN, so no user button and no locks):
 *   the company logo, its mark over its name, in the top-left corner over the rail (the user's boss,
 *   2026-12-14); while the rail is hidden a smaller one at the left of the title bar;
 *   title bar 800x44 on Mica, kept to what is needed (user, 2026-12-13): the menu button, which hides
 *   and shows the rail (the user's boss, 2026-12-14; a dot on it while hidden and alarms are listed);
 *   since 2026-12-15 the rail is locked (user): hidden at start, the menu button asks a password to
 *   show it, and it hides again on Home, on the menu button, or after LOCK_IDLE_MS without a touch;
 *   the machine name (user, 2026-12-14: set in Settings, kept in the machine store; the X, Y and A
 *   positions of 2026-12-07 were taken off then) and the date and time (user, 2026-12-08: always
 *   shown, "Set clock" in amber until it is set; a tap sets it). The machine state pill (Home shows the state), the Timers button (now in
 *   Settings > Impact press) and the EtherCAT and IO board icons (their faults are alarms) were taken
 *   off; text a size smaller since 2026-12-14 ("thanh thoát");
 *   navigation rail 76 px under the logo, as the Microsoft Store: icon over label, the selected item
 *   filled with an accent pill and a filled accent icon; Home, Teaching, Manual, and Alarms and
 *   Settings at the bottom (the IO monitor is a Settings sub-page). Hidden, the page takes its place;
 *   the page on the content layer: lighter than Mica, a stroke and a rounded corner at its top left.
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_lvgl_port.h"
#include "hmi_internal.h"
#include "machine_store.h"
#include "machine_alarm.h"
#include "machine_clock.h"

#define NAV_ITEM_W    HMI_S(64)
#define NAV_ITEM_H    HMI_S(58)
#define NAV_ICON      HMI_S(22)
#define NAV_LABEL_PX  HMI_S(13)
#define DATE_PX       HMI_S(16)
#define NAME_PX       HMI_S(16)
#define LAYER_RADIUS  HMI_S(8)
#define LOGO_TOP      HMI_S(5)  /* the corner logo, from the top of the screen */
#define MENU_BTN      HMI_S(36) /* the menu button, square */
#define LOCK_IDLE_MS  (5 * 60 * 1000) /* the open menu locks again after this long without a touch */
#define PW_KEY        "hmi_pw"
#define PW_VERSION    1
#define PW_DEFAULT    "1324" /* user, 2026-12-15 */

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
static lv_obj_t *s_rail, *s_corner_logo, *s_brand, *s_bar_logo, *s_menu_dot;
static bool s_rail_shown; /* the rail is locked (hidden) until the password is given */
static hmi_page_t s_page = HMI_PAGE_COUNT + 1; /* none yet */
static lv_obj_t *s_date, *s_clock;
static int s_clock_set = -1; /* what s_clock shows: 1 the time, 0 "Set clock", -1 nothing yet */
static bool s_auto, s_running;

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

/* The password of the menu, kept in the machine store; PW_DEFAULT until it is changed */
typedef struct {
    uint8_t version;
    char pw[HMI_MENU_PW_MAX + 1];
} pw_blob_t;
static char s_pw[HMI_MENU_PW_MAX + 1];

/* ---- Title bar ---- */

/* Date and time; "Set clock" in amber until the clock is set */
static void update_clock(void)
{
    char t[12] = "Set clock", d[16] = "";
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
        lv_obj_set_style_text_color(s_clock, HMI_C(set ? HMI_TEXT : HMI_CAUTION), 0);
    }
}

static void clock_done_cb(const struct tm *local, void *user)
{
    (void)user;
    (void)machine_clock_set_local(local);
    update_clock();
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
    hmi_show(s_menu_dot, total > 0 && !s_rail_shown); /* the rail and its badge are hidden */
    if (total == 0) {
        hmi_show(s_badge, false);
        return;
    }
    lv_obj_set_style_bg_color(s_menu_dot, HMI_C(errors ? HMI_CRITICAL : HMI_CAUTION), 0);
    char t[8];
    snprintf(t, sizeof(t), total > 99 ? "99+" : "%d", total);
    hmi_set_text(s_badge_label, t);
    lv_obj_set_style_bg_color(s_badge, HMI_C(errors ? HMI_CRITICAL : HMI_CAUTION), 0);
    hmi_show(s_badge, true);
}

static void shell_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_rail_shown && lv_display_get_inactive_time(NULL) > LOCK_IDLE_MS) { /* nobody there: lock again */
        hmi_shell_set_rail(false);
        hmi_shell_show(HMI_PAGE_MAIN);
    }
    update_clock();
    update_badge();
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

static void unlock_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL) {
        return; /* Cancel */
    }
    if (strcmp(text, menu_password()) != 0) {
        hmi_confirm("Wrong password", "The menu stays locked.", "OK", false, NULL, NULL);
        return;
    }
    hmi_shell_set_rail(true);
}

/* Shown: hide (lock) the rail. Hidden: show it after the password */
static void menu_cb(lv_event_t *e)
{
    (void)e;
    if (s_rail_shown) {
        hmi_shell_set_rail(false);
        return;
    }
    hmi_text_input("Menu locked", "Enter the password to open the menu", "", true, 1, HMI_MENU_PW_MAX, unlock_cb,
                   NULL);
}

/* The menu button: three bars (Fluent's "navigation" icon is not in the icon font), a dot for alarms */
static void menu_button_create(lv_obj_t *bar)
{
    lv_obj_t *menu = hmi_box(bar, -1, 0);
    lv_obj_set_size(menu, MENU_BTN, MENU_BTN);
    lv_obj_set_clickable(menu, true);
    lv_obj_set_ext_click_area(menu, HMI_S(6));
    lv_obj_set_style_radius(menu, HMI_S(6), 0);
    lv_obj_set_style_bg_color(menu, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_bg_opa(menu, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(menu, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_add_event_cb(menu, menu_cb, LV_EVENT_CLICKED, NULL);
    for (int i = 0; i < 3; i++) {
        lv_obj_t *l = hmi_box(menu, -1, 0);
        lv_obj_set_size(l, HMI_S(16), HMI_S(2));
        lv_obj_set_style_radius(l, HMI_S(1), 0);
        lv_obj_set_style_bg_color(l, HMI_C(HMI_TEXT), 0);
        lv_obj_set_style_bg_opa(l, LV_OPA_COVER, 0);
        lv_obj_align(l, LV_ALIGN_CENTER, 0, (i - 1) * HMI_S(5));
    }
    s_menu_dot = hmi_box(menu, -1, 0);
    lv_obj_set_size(s_menu_dot, HMI_S(9), HMI_S(9));
    lv_obj_align(s_menu_dot, LV_ALIGN_TOP_RIGHT, -HMI_S(4), HMI_S(4));
    lv_obj_set_style_radius(s_menu_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(s_menu_dot, LV_OPA_COVER, 0);
    lv_obj_set_hidden(s_menu_dot, true);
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
    } k[] = {{NAME_PX, 1}, {NAME_PX, 2}, {HMI_S(14), 2}, {HMI_S(12), 2}};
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

/* Left of the title bar: the room of the corner logo over the rail, or the small logo while the rail is
 * hidden */
static void brand_place(void)
{
    lv_obj_set_hidden(s_corner_logo, !s_rail_shown);
    lv_obj_set_hidden(s_bar_logo, s_rail_shown);
    lv_obj_set_width(s_brand, s_rail_shown ? HMI_RAIL_W : LV_SIZE_CONTENT);
    name_fit(); /* the room for the name changes with it */
}

static void title_bar_create(lv_obj_t *scr)
{
    lv_obj_t *bar = hmi_box(scr, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_size(bar, BOARD_LCD_H_RES, HMI_TITLE_H);
    lv_obj_set_style_pad_right(bar, HMI_S(14), 0);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_brand = hmi_box(bar, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_height(s_brand, HMI_TITLE_H);
    lv_obj_set_style_pad_left(s_brand, HMI_S(12), 0);
    lv_obj_set_flex_align(s_brand, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_bar_logo = lv_image_create(s_brand);
    lv_image_set_src(s_bar_logo, &hmi_logo_bar);
    s_corner_logo = lv_image_create(scr); /* reaches below the title bar, over the top of the rail */
    lv_image_set_src(s_corner_logo, &hmi_logo_corner);
    lv_obj_set_pos(s_corner_logo, (HMI_RAIL_W - hmi_logo_corner.header.w) / 2, LOGO_TOP);
    brand_place();
    menu_button_create(bar);

    /* The name takes what the rest leaves: name_fit() sizes it once the clock is in */
    s_name = hmi_label(bar, hmi_machine_name(), NAME_PX, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_name, 0);
    lv_obj_set_flex_grow(s_name, 1);
    lv_obj_set_style_text_line_space(s_name, 0, 0);

    /* The clock, the full height of the bar to be easy to tap */
    lv_obj_t *clock = hmi_box(bar, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_height(clock, HMI_TITLE_H);
    lv_obj_set_style_pad_left(clock, HMI_S(14), 0);
    lv_obj_set_clickable(clock, true);
    lv_obj_set_flex_align(clock, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_date = hmi_label(clock, "", DATE_PX, HMI_REGULAR, HMI_TEXT_2);
    s_clock = hmi_label(clock, "", HMI_S(18), HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_add_event_cb(clock, clock_cb, LV_EVENT_CLICKED, NULL);
    name_fit();
}

/* ---- Navigation rail ---- */

static void nav_clicked_cb(lv_event_t *e)
{
    const hmi_page_t page = (hmi_page_t)(uintptr_t)lv_event_get_user_data(e);
    if (page == HMI_PAGE_MAIN) { /* back to production: the menu locks again */
        hmi_shell_set_rail(false);
    }
    hmi_shell_show(page);
}

static void nav_item_create(nav_item_t *it, lv_obj_t *rail, hmi_page_t page)
{
    it->obj = hmi_box(rail, LV_FLEX_FLOW_COLUMN, HMI_S(3));
    lv_obj_set_clickable(it->obj, true);
    lv_obj_set_size(it->obj, NAV_ITEM_W, NAV_ITEM_H);
    lv_obj_set_style_radius(it->obj, HMI_S(6), 0);
    lv_obj_set_style_bg_color(it->obj, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(it->obj, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_flex_align(it->obj, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(it->obj, nav_clicked_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)page);

    it->indicator = hmi_box(it->obj, -1, 0);
    lv_obj_set_ignore_layout(it->indicator, true);
    lv_obj_set_hidden(it->indicator, true);
    lv_obj_set_size(it->indicator, HMI_S(3), HMI_S(16));
    lv_obj_set_pos(it->indicator, 0, (NAV_ITEM_H - HMI_S(16)) / 2);
    lv_obj_set_style_radius(it->indicator, HMI_S(2), 0);
    lv_obj_set_style_bg_color(it->indicator, HMI_C(HMI_ACCENT), 0);
    lv_obj_set_style_bg_opa(it->indicator, LV_OPA_COVER, 0);

    it->icon = hmi_icon(it->obj, s_pages[page].icon, NAV_ICON, HMI_TEXT);
    it->label = hmi_label(it->obj, s_pages[page].name, NAV_LABEL_PX, HMI_REGULAR, HMI_TEXT_2);

    if (page == HMI_PAGE_ALARMS) { /* InfoBadge at the top right of the icon */
        s_badge = hmi_box(it->obj, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_ignore_layout(s_badge, true);
        lv_obj_set_hidden(s_badge, true);
        lv_obj_set_pos(s_badge, NAV_ITEM_W / 2 + HMI_S(2), HMI_S(5));
        lv_obj_set_height(s_badge, HMI_S(17));
        lv_obj_set_style_min_width(s_badge, HMI_S(17), 0);
        lv_obj_set_style_pad_hor(s_badge, HMI_S(4), 0);
        lv_obj_set_style_radius(s_badge, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(s_badge, HMI_C(HMI_CRITICAL), 0);
        lv_obj_set_style_bg_opa(s_badge, LV_OPA_COVER, 0);
        lv_obj_set_flex_align(s_badge, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        s_badge_label = hmi_label(s_badge, "", HMI_S(13), HMI_SEMIBOLD, HMI_WHITE);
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
    lv_obj_t *rail = hmi_box(scr, LV_FLEX_FLOW_COLUMN, HMI_S(2));
    s_rail = rail;
    lv_obj_set_hidden(rail, !s_rail_shown);
    lv_obj_set_pos(rail, 0, HMI_TITLE_H);
    lv_obj_set_size(rail, HMI_RAIL_W, BOARD_LCD_V_RES - HMI_TITLE_H);
    /* the items start under the corner logo */
    lv_obj_set_style_pad_top(rail, LOGO_TOP + hmi_logo_corner.header.h + HMI_S(6) - HMI_TITLE_H, 0);
    lv_obj_set_style_pad_bottom(rail, HMI_S(8), 0);
    lv_obj_set_flex_align(rail, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = HMI_PAGE_MAIN; i < HMI_PAGE_ALARMS; i++) {
        nav_item_create(&s_nav[i], rail, (hmi_page_t)i);
    }
    hmi_spacer(rail);
    nav_item_create(&s_nav[HMI_PAGE_ALARMS], rail, HMI_PAGE_ALARMS);
    nav_item_create(&s_nav[HMI_PAGE_SETTINGS], rail, HMI_PAGE_SETTINGS);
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

void hmi_shell_set_status(const char *text, hmi_status_t kind)
{
    (void)text; /* Home shows the state large; the title bar no longer has a pill */
    s_running = kind == HMI_STATUS_SUCCESS;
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
    brand_place();
    page_area_place();
    update_badge();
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

#if CONFIG_HMI_DEMO_DATA
    hmi_shell_set_machine(true, true);
#else
    hmi_shell_set_machine(false, false);
#endif
    update_clock();
    update_badge();
    lv_timer_create(shell_timer_cb, 500, NULL);
    hmi_shell_show(HMI_PAGE_MAIN);
}
