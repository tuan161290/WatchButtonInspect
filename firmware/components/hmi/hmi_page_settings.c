/*
 * Settings (v3, user 2026-12-08: the Windows 11 look, canvas mockup "v3"): a card with the machine,
 * its firmware and the state of the bus and the IO board, then SettingsCards (icon, name, what is in
 * it, chevron) in two columns so that every page is one tap away without scrolling. Built: Servo
 * (hmi_page_servo.c), EtherCAT (hmi_page_ethercat.c), Display (brightness, colour balance and screen
 * timeouts, here), About (hmi_page_info.c), Load cell (hmi_page_loadcell.c), Results and USB
 * (hmi_page_result.c, also the clock), Impact press (standby and contact search, hmi_page_press.c) and
 * the IO monitor (hmi_page_io.c, off the rail). No Network on
 * this machine (user, 2026-11-26: no Wi-Fi). Recipe, User & password, Maintenance and Backup /
 * restore have no page yet and get no card. Sub-pages keep Settings selected on the rail and show
 * the breadcrumb "Settings > Page" (docs/HMI_THEME.md section 1).
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "hmi_internal.h"
#include "panel.h"

#define ITEM_H        HMI_S(60) /* a SettingsCard */
#define ITEM_GAP      HMI_S(4)
#define MACHINE_H     HMI_S(64) /* the card with the machine at the top */
#define SLIDER_ROW_H  HMI_S(50)
#define LABEL_W       HMI_S(110)
#define VALUE_W       HMI_S(60)
#define FIELD_LABEL_W HMI_S(150)
#define SWATCH_H      HMI_S(40)
#define POLL_MS       500
#define LIST_POLL_MS  1000

typedef enum {
    SUB_LIST = -1,
    SUB_SERVO = HMI_SET_SERVO,
    SUB_ETHERCAT = HMI_SET_ETHERCAT,
    SUB_SYSTEM = HMI_SET_SYSTEM,
    SUB_INFO = HMI_SET_INFO,
    SUB_IO = HMI_SET_IO,
    SUB_LOADCELL = HMI_SET_LOADCELL,
    SUB_RESULT = HMI_SET_RESULT,
    SUB_PRESS = HMI_SET_PRESS,
    SUB_COUNT = HMI_SET_COUNT,
} sub_t;

static const struct {
    const char *title;   /* SettingsCard and breadcrumb */
    const char *caption; /* SettingsCard, one line */
    hmi_icon_t icon;
} s_subs[SUB_COUNT] = {
    [SUB_SERVO] = {"Servo", "Speed, limits and homing per axis", HMI_ICON_GAUGE},
    [SUB_ETHERCAT] = {"EtherCAT", "Bus state, topology, scan", HMI_ICON_NETWORK},
    [SUB_SYSTEM] = {"Display", "Brightness, colours, screen off", HMI_ICON_BRIGHTNESS},
    [SUB_INFO] = {"About", "Firmware, memory, uptime", HMI_ICON_INFO},
    [SUB_IO] = {"IO monitor", "Buttons, lamps, clamp, buzzer", HMI_ICON_CHIP},
    [SUB_LOADCELL] = {"Load cell", "Live force, calibration, filter", HMI_ICON_SCALES},
    [SUB_RESULT] = {"Results and USB", "USB disk, QR code, clock, counter", HMI_ICON_USB},
    [SUB_PRESS] = {"Impact press", "Standby, contact search, timers", HMI_ICON_WRENCH},
};

/* The list: two columns of sections, SUB_LIST ends a section (no page yet: no card) */
static const struct {
    const char *title;
    sub_t subs[4];
} s_sections[] = {
    {"Machine", {SUB_PRESS, SUB_IO, SUB_LOADCELL, SUB_RESULT}}, /* four to a column, as System: no scrolling */
    {"System", {SUB_ETHERCAT, SUB_SERVO, SUB_SYSTEM, SUB_INFO}},
};
#define N_SECTIONS ((int)(sizeof(s_sections) / sizeof(s_sections[0])))

typedef enum {
    CH_BRIGHTNESS,
    CH_RED,
    CH_GREEN,
    CH_BLUE,
    CH_COUNT,
} ch_t;

static lv_obj_t *s_root; /* the whole Settings page; NULL once the shell has cleared it */

/* System page only; cleared when it is deleted */
static struct {
    lv_obj_t *slider;
    lv_obj_t *value;
} s_ch[CH_COUNT];
static lv_obj_t *s_dim_val, *s_off_val; /* screen timeouts */
static lv_obj_t *s_unsaved;
static lv_timer_t *s_poll;

/* List only: the machine card */
static struct {
    lv_obj_t *name, *caption, *bus, *io;
    lv_timer_t *poll;
} s_list;

static void show(sub_t sub);

/* ---- Navigation: rows and the breadcrumb sit inside s_root, so switch after their event ---- */

static void show_async_cb(void *arg)
{
    if (s_root) {
        show((sub_t)(intptr_t)arg);
    }
}

static void io_async_cb(void *arg)
{
    (void)arg;
    hmi_shell_show(HMI_PAGE_IO);
}

static void go_cb(lv_event_t *e)
{
    const sub_t sub = (sub_t)(intptr_t)lv_event_get_user_data(e);
    lv_async_call(sub == SUB_IO ? io_async_cb : show_async_cb, (void *)(intptr_t)sub);
}

static void root_deleted_cb(lv_event_t *e)
{
    (void)e;
    s_root = NULL;
}

/* ---- Pieces ---- */



/** "Settings › Page" in the page title row; "Settings" goes back to the list. */
static lv_obj_t *crumb_create(lv_obj_t *root, sub_t sub)
{
    lv_obj_t *row = hmi_box(root, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_size(row, LV_PCT(100), HMI_HEADER_H);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *back = hmi_box(row, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_clickable(back, true);
    lv_obj_set_height(back, HMI_HEADER_H);
    lv_obj_set_style_pad_right(back, HMI_S(6), 0);
    lv_obj_set_style_radius(back, HMI_S(6), 0);
    lv_obj_set_style_bg_color(back, HMI_C(HMI_SUBTLE), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(back, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_flex_align(back, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(back, go_cb, LV_EVENT_CLICKED, (void *)(intptr_t)SUB_LIST);
    hmi_label(back, "Settings", HMI_TITLE_PX, HMI_SEMIBOLD, HMI_TEXT_2);

    hmi_icon(row, HMI_ICON_CHEVRON_RIGHT, HMI_S(18), HMI_TEXT_2);
    hmi_label(row, s_subs[sub].title, HMI_TITLE_PX, HMI_SEMIBOLD, HMI_TEXT);
    return row;
}

/* ---- The list ---- */



/* SettingsCard: icon, name and what is in it, chevron */
static void item_create(lv_obj_t *col, sub_t sub)
{
    lv_obj_t *t = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(14));
    lv_obj_set_size(t, LV_PCT(100), ITEM_H);
    lv_obj_set_clickable(t, true);
    lv_obj_add_style(t, &hmi_st_card, 0);
    lv_obj_set_style_radius(t, HMI_S(6), 0);
    lv_obj_set_style_bg_color(t, HMI_C(HMI_LAYER), LV_STATE_PRESSED);
    lv_obj_set_style_pad_left(t, HMI_S(16), 0);
    lv_obj_set_style_pad_right(t, HMI_S(12), 0);
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(t, go_cb, LV_EVENT_CLICKED, (void *)(intptr_t)sub);

    hmi_icon(t, s_subs[sub].icon, HMI_S(22), HMI_TEXT);
    lv_obj_t *text = hmi_box(t, LV_FLEX_FLOW_COLUMN, 1);
    lv_obj_set_width(text, 0);
    lv_obj_set_flex_grow(text, 1);
    lv_obj_t *title = hmi_label(text, s_subs[sub].title, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(title, LV_PCT(100));
    lv_obj_t *cap = hmi_label(text, s_subs[sub].caption, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(cap, LV_PCT(100));
    lv_label_set_long_mode(cap, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(cap, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
    hmi_icon(t, HMI_ICON_CHEVRON_RIGHT, HMI_S(14), HMI_TEXT_2);
}

static void section_create(lv_obj_t *col, int i)
{
    lv_obj_t *h = hmi_label(col, s_sections[i].title, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_style_pad_left(h, HMI_S(2), 0);
    lv_obj_set_style_pad_bottom(h, HMI_S(4), 0);
    for (int k = 0; k < 4 && s_sections[i].subs[k] != SUB_LIST; k++) {
        item_create(col, s_sections[i].subs[k]);
    }
}

/* "up 3 h 12 min" */
static void uptime_text(char *t, size_t n)
{
    const int64_t s = esp_timer_get_time() / 1000000;
    const int d = (int)(s / 86400), h = (int)(s / 3600 % 24), m = (int)(s / 60 % 60);
    if (d > 0) {
        snprintf(t, n, "up %d d %d h", d, h);
    } else if (h > 0) {
        snprintf(t, n, "up %d h %d min", h, m);
    } else {
        snprintf(t, n, "up %d min", m);
    }
}

/* The machine card: firmware and uptime, bus and IO board */
static void machine_update(void)
{
    char up[24], t[96];
    uptime_text(up, sizeof(up));
    snprintf(t, sizeof(t), "Firmware %s \xC2\xB7 ESP32-P4 \xC2\xB7 %s", esp_app_get_description()->version, up);
    hmi_set_text(s_list.caption, t);

    hmi_bus_status_t st = {.state = HMI_BUS_STARTING};
    (void)hmi_bus_status_read(&st);
    switch (st.state) {
    case HMI_BUS_OP: hmi_tag_set(s_list.bus, "EtherCAT OP", HMI_SUCCESS_BG, HMI_SUCCESS); break;
    case HMI_BUS_OP_FAULT: hmi_tag_set(s_list.bus, "EtherCAT errors", HMI_CAUTION_BG, HMI_CAUTION); break;
    case HMI_BUS_NO_LINK: hmi_tag_set(s_list.bus, "EtherCAT no link", HMI_CRITICAL_BG, HMI_CRITICAL); break;
    case HMI_BUS_HELD: hmi_tag_set(s_list.bus, "EtherCAT held", HMI_CRITICAL_BG, HMI_CRITICAL); break;
    case HMI_BUS_STARTING:
    default: hmi_tag_set(s_list.bus, "EtherCAT starting", HMI_SUBTLE, HMI_TEXT_2); break;
    }
    panel_status_t ps;
    panel_status(&ps);
    if (ps.link_ok) {
        hmi_tag_set(s_list.io, "IO board", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else {
        hmi_tag_set(s_list.io, "IO board offline", HMI_CRITICAL_BG, HMI_CRITICAL);
    }
}

static void list_poll_cb(lv_timer_t *t)
{
    (void)t;
    machine_update();
}

static void list_deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_list.poll) {
        lv_timer_delete(s_list.poll);
    }
    memset(&s_list, 0, sizeof(s_list));
}

static void rename_done_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL) {
        return; /* Cancel */
    }
    while (*text == ' ') {
        text++;
    }
    if (*text == '\0') {
        return;
    }
    if (hmi_machine_name_set(text) != ESP_OK) {
        hmi_confirm("Name not saved", "The machine store could not be written. Try again.", "OK", false, NULL, NULL);
        return;
    }
    if (s_list.name) {
        hmi_set_text(s_list.name, hmi_machine_name());
    }
}

/* Machine name: shown in the title bar and here, kept over a restart (user, 2026-12-14) */
static void rename_cb(lv_event_t *e)
{
    (void)e;
    hmi_text_input("Machine name", "Shown in the title bar, up to 64 characters", hmi_machine_name(), false, 1,
                   HMI_MACHINE_NAME_MAX, rename_done_cb, NULL);
}

/* Menu password: the new one twice (the menu is open, so the old one was given) */
static char s_new_pw[HMI_MENU_PW_MAX + 1];

static void pw_again_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL) {
        return;
    }
    if (strcmp(text, s_new_pw) != 0) {
        hmi_confirm("Password not changed", "The two entries differ.", "OK", false, NULL, NULL);
    } else if (hmi_menu_password_set(text) != ESP_OK) {
        hmi_confirm("Password not changed", "The machine store could not be written. Try again.", "OK", false, NULL,
                    NULL);
    } else {
        hmi_confirm("Password changed", "The menu now opens with the new password.", "OK", false, NULL, NULL);
    }
    memset(s_new_pw, 0, sizeof(s_new_pw));
}

static void pw_new_cb(const char *text, void *user)
{
    (void)user;
    if (text == NULL) {
        return;
    }
    strlcpy(s_new_pw, text, sizeof(s_new_pw));
    hmi_text_input("Menu password", "The same password again", "", true, HMI_MENU_PW_MIN, HMI_MENU_PW_MAX,
                   pw_again_cb, NULL);
}

static void pw_cb(lv_event_t *e)
{
    (void)e;
    hmi_text_input("Menu password", "New password, 4 to 15 characters", "", true, HMI_MENU_PW_MIN, HMI_MENU_PW_MAX,
                   pw_new_cb, NULL);
}

/* A Rename or Password button of the machine card */
static void card_button(lv_obj_t *c, hmi_icon_t icon, const char *text, lv_event_cb_t cb)
{
    lv_obj_t *b = hmi_control(c, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(b, HMI_S(12), 0);
    lv_obj_set_style_pad_column(b, HMI_S(6), 0);
    hmi_icon(b, icon, HMI_S(16), HMI_TEXT);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
}

static void machine_card(lv_obj_t *root)
{
    lv_obj_t *c = hmi_card(root, 0, HMI_S(16), 0);
    lv_obj_set_size(c, LV_PCT(100), MACHINE_H);
    lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(c, HMI_S(14), 0);
    lv_obj_set_flex_align(c, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_event_cb(c, list_deleted_cb, LV_EVENT_DELETE, NULL);
    lv_image_set_src(lv_image_create(c), &hmi_logo_mark); /* the company logo */
    lv_obj_t *text = hmi_box(c, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(text, 0);
    lv_obj_set_flex_grow(text, 1);
    s_list.name = hmi_label(text, hmi_machine_name(), HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_width(s_list.name, LV_PCT(100));
    lv_label_set_long_mode(s_list.name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_list.name, lv_font_get_line_height(hmi_font(HMI_FS_STRONG, HMI_SEMIBOLD)));
    /* under the name: firmware and uptime, then the bus and the IO board (2026-12-15: the name keeps its
     * room beside Rename and Password) */
    lv_obj_t *line = hmi_box(text, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(line, LV_PCT(100));
    lv_obj_set_flex_align(line, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_list.caption = hmi_label(line, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_list.caption, 0);
    lv_obj_set_flex_grow(s_list.caption, 1);
    lv_label_set_long_mode(s_list.caption, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s_list.caption, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
    s_list.bus = hmi_tag(line, false);
    s_list.io = hmi_tag(line, false);
    card_button(c, HMI_ICON_EDIT, "Rename", rename_cb);
    card_button(c, HMI_ICON_LOCK, "Password", pw_cb);
    machine_update();
    s_list.poll = lv_timer_create(list_poll_cb, LIST_POLL_MS, NULL);
}

static void list_create(lv_obj_t *root)
{
    hmi_page_header(root, "Settings", NULL, HMI_TEXT_2);
    machine_card(root);
    lv_obj_t *cols = hmi_box(root, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(cols, LV_PCT(100));
    lv_obj_set_flex_grow(cols, 1);
    lv_obj_t *col[2];
    for (int k = 0; k < 2; k++) {
        col[k] = hmi_box(cols, LV_FLEX_FLOW_COLUMN, ITEM_GAP);
        lv_obj_set_width(col[k], 0);
        lv_obj_set_flex_grow(col[k], 1);
    }
    for (int i = 0; i < N_SECTIONS; i++) {
        lv_obj_t *c = col[i == N_SECTIONS - 1]; /* System on the right, the rest on the left */
        if (i > 0 && i < N_SECTIONS - 1) { /* between two sections of the left column */
            lv_obj_t *gap = hmi_box(c, -1, 0);
            lv_obj_set_size(gap, 1, HMI_S(8));
        }
        section_create(c, i);
    }
}

/* ---- System: display ---- */

static uint8_t *ch_field(hmi_display_t *d, ch_t ch)
{
    switch (ch) {
    case CH_RED:
        return &d->red;
    case CH_GREEN:
        return &d->green;
    case CH_BLUE:
        return &d->blue;
    case CH_BRIGHTNESS:
    default:
        return &d->brightness;
    }
}

static void ch_show(ch_t ch, int v)
{
    if (lv_slider_get_value(s_ch[ch].slider) != v) {
        lv_slider_set_value(s_ch[ch].slider, v, LV_ANIM_OFF);
    }
    lv_label_set_text_fmt(s_ch[ch].value, "%d %%", v);
}

static void unsaved_update(void)
{
    lv_obj_set_hidden(s_unsaved, !hmi_display_save_pending());
}

static void slider_cb(lv_event_t *e)
{
    const ch_t ch = (ch_t)(uintptr_t)lv_event_get_user_data(e);
    const int v = lv_slider_get_value(s_ch[ch].slider);
    lv_label_set_text_fmt(s_ch[ch].value, "%d %%", v);

    hmi_display_t d;
    hmi_display_get(&d);
    *ch_field(&d, ch) = (uint8_t)v;
    /* Live while dragging; written to NVS on release (only if it changed). */
    (void)hmi_display_set(&d, lv_event_get_code(e) == LV_EVENT_RELEASED);
    unsaved_update();
}

/* Brightness and colour balance only; the screen timeouts have their own card. */
static void reset_cb(lv_event_t *e)
{
    (void)e;
    hmi_display_t d, cur;
    hmi_display_get(&cur);
    hmi_display_defaults(&d);
    d.dim_s = cur.dim_s;
    d.off_s = cur.off_s;
    (void)hmi_display_set(&d, true);
    for (int ch = 0; ch < CH_COUNT; ch++) {
        ch_show((ch_t)ch, *ch_field(&d, (ch_t)ch));
    }
    unsaved_update();
}

/* ---- System: screen timeouts ---- */

static const uint16_t s_timeouts[] = {0, 30, 60, 120, 300, 600, 900, 1800, 3600}; /* s, 0 = never */
#define N_TIMEOUTS ((int)(sizeof(s_timeouts) / sizeof(s_timeouts[0])))
static const char s_timeout_opts[] = "Never\n30 s\n1 min\n2 min\n5 min\n10 min\n15 min\n30 min\n1 hour";

static void timeout_text(uint16_t s, char *out, size_t len)
{
    if (s == 0) {
        snprintf(out, len, "Never");
    } else if (s % 3600 == 0) {
        snprintf(out, len, "%u hour", s / 3600u);
    } else if (s % 60 == 0) {
        snprintf(out, len, "%u min", s / 60u);
    } else {
        snprintf(out, len, "%u s", s);
    }
}

/* Option to preselect: the set value, or the next longer one (the console takes any value). */
static int timeout_index(uint16_t s)
{
    for (int i = 0; i < N_TIMEOUTS; i++) {
        if (s_timeouts[i] >= s) {
            return i;
        }
    }
    return N_TIMEOUTS - 1;
}

static void timeouts_show(const hmi_display_t *d)
{
    char t[16];
    timeout_text(d->dim_s, t, sizeof(t));
    hmi_set_text(s_dim_val, t);
    timeout_text(d->off_s, t, sizeof(t));
    hmi_set_text(s_off_val, t);
}

/* `user` != NULL: Turn off after; else Dim after. */
static void timeout_set_cb(int index, void *user)
{
    if (index < 0 || index >= N_TIMEOUTS) {
        return;
    }
    hmi_display_t d;
    hmi_display_get(&d);
    if (user) {
        d.off_s = s_timeouts[index];
    } else {
        d.dim_s = s_timeouts[index];
    }
    (void)hmi_display_set(&d, true);
    if (s_dim_val) {
        timeouts_show(&d);
        unsaved_update();
    }
}

static void timeout_cb(lv_event_t *e)
{
    void *off = lv_event_get_user_data(e);
    hmi_display_t d;
    hmi_display_get(&d);
    hmi_choice(off ? "Turn off after" : "Dim after", s_timeout_opts, timeout_index(off ? d.off_s : d.dim_s),
               timeout_set_cb, off);
}

/* Name and a combo (as Time zone on the Time page). @return the value label */
static lv_obj_t *timeout_field(lv_obj_t *card, const char *name, bool off)
{
    lv_obj_t *r = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(r, LV_PCT(100));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_width(hmi_label(r, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT), FIELD_LABEL_W);
    lv_obj_t *b = hmi_control(r, 0, HMI_BTN_H);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_set_flex_align(b, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(b, HMI_S(12), 0);
    lv_obj_t *v = hmi_label(b, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    hmi_icon(b, HMI_ICON_CHEVRON_DOWN, HMI_S(16), HMI_TEXT_2);
    lv_obj_add_event_cb(b, timeout_cb, LV_EVENT_CLICKED, off ? (void *)1 : NULL);
    return v;
}

static void screen_card(lv_obj_t *side)
{
    lv_obj_t *card = hmi_card(side, HMI_S(14), HMI_S(16), HMI_S(10));
    lv_obj_set_width(card, LV_PCT(100));
    lv_obj_t *head = hmi_box(card, LV_FLEX_FLOW_COLUMN, HMI_S(2));
    lv_obj_set_width(head, LV_PCT(100));
    hmi_label(head, "Screen", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *note = hmi_label(head, "Counted from the last touch. A touch on a dimmed or dark screen only lights it.",
                               HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
    s_dim_val = timeout_field(card, "Dim after", false);
    s_off_val = timeout_field(card, "Turn off after", true);
}

/* Follows changes made from the console ('display' command) and the deferred save. */
static void poll_cb(lv_timer_t *t)
{
    (void)t;
    hmi_display_t d;
    hmi_display_get(&d);
    for (int ch = 0; ch < CH_COUNT; ch++) {
        if (!lv_obj_has_state(s_ch[ch].slider, LV_STATE_PRESSED)) {
            ch_show((ch_t)ch, *ch_field(&d, (ch_t)ch));
        }
    }
    timeouts_show(&d);
    unsaved_update();
}

static void system_deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_poll) {
        lv_timer_delete(s_poll);
        s_poll = NULL;
    }
    s_unsaved = NULL;
    s_dim_val = NULL;
    s_off_val = NULL;
    for (int ch = 0; ch < CH_COUNT; ch++) {
        s_ch[ch].slider = NULL;
        s_ch[ch].value = NULL;
    }
}

/* Fluent slider: 4 px rail, coloured fill, white 20 px thumb with a coloured centre. */
/* Fluent slider: 4 px rail, coloured fill, white 22 px thumb with a coloured centre. */
static void slider_row(lv_obj_t *card, ch_t ch, const char *name, uint32_t color, int min)
{
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(16));
    lv_obj_set_size(row, LV_PCT(100), SLIDER_ROW_H);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_divider_top(row);

    lv_obj_t *label = hmi_label(row, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(label, LABEL_W);

    lv_obj_t *s = lv_slider_create(row);
    lv_obj_remove_style_all(s);
    lv_obj_set_height(s, HMI_S(4));
    lv_obj_set_flex_grow(s, 1);
    lv_obj_set_ext_click_area(s, HMI_S(22));
    lv_slider_set_range(s, min, 100);
    lv_obj_set_style_radius(s, HMI_S(2), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s, HMI_C(HMI_RING), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(s, HMI_S(2), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s, HMI_C(color), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_pad_all(s, HMI_S(9), LV_PART_KNOB); /* 4 px rail + 2 x 9 = 22 px thumb */
    lv_obj_set_style_radius(s, LV_RADIUS_CIRCLE, LV_PART_KNOB);
    lv_obj_set_style_bg_color(s, HMI_C(color), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(s, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_border_width(s, HMI_S(5), LV_PART_KNOB);
    lv_obj_set_style_border_color(s, HMI_C(HMI_WHITE), LV_PART_KNOB);
    lv_obj_set_style_border_opa(s, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_outline_width(s, 1, LV_PART_KNOB);
    lv_obj_set_style_outline_color(s, HMI_C(HMI_STROKE_CTRL), LV_PART_KNOB);
    lv_obj_set_style_outline_opa(s, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_border_width(s, HMI_S(6), LV_PART_KNOB | LV_STATE_PRESSED);
    lv_obj_add_event_cb(s, slider_cb, LV_EVENT_VALUE_CHANGED, (void *)(uintptr_t)ch);
    lv_obj_add_event_cb(s, slider_cb, LV_EVENT_RELEASED, (void *)(uintptr_t)ch);

    lv_obj_t *value = hmi_label(row, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(value, VALUE_W);
    lv_obj_set_style_text_align(value, LV_TEXT_ALIGN_RIGHT, 0);

    s_ch[ch].slider = s;
    s_ch[ch].value = value;
}

static void display_card(lv_obj_t *body)
{
    lv_obj_t *card = hmi_card(body, HMI_S(14), HMI_S(16), 0);
    lv_obj_set_width(card, LV_PCT(100));

    lv_obj_t *title = hmi_label(card, "Display", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_set_style_pad_bottom(title, HMI_S(6), 0);
    slider_row(card, CH_BRIGHTNESS, "Brightness", HMI_ACCENT, HMI_BRIGHTNESS_MIN);

    lv_obj_t *sec = hmi_box(card, LV_FLEX_FLOW_COLUMN, HMI_S(2));
    lv_obj_set_style_pad_top(sec, HMI_S(12), 0);
    lv_obj_set_style_pad_bottom(sec, HMI_S(6), 0);
    hmi_label(sec, "Colour balance", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    hmi_label(sec, "Lower a channel to take a colour tint out of white.", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    slider_row(card, CH_RED, "Red", HMI_CRITICAL, HMI_GAIN_MIN);
    slider_row(card, CH_GREEN, "Green", HMI_SUCCESS, HMI_GAIN_MIN);
    slider_row(card, CH_BLUE, "Blue", 0x005FB8, HMI_GAIN_MIN);

    lv_obj_t *reset = hmi_control(card, LV_SIZE_CONTENT, HMI_BTN_H);
    lv_obj_set_style_margin_top(reset, HMI_S(8), 0);
    lv_obj_set_style_pad_hor(reset, HMI_S(14), 0);
    lv_obj_set_style_pad_column(reset, HMI_S(8), 0);
    lv_obj_add_event_cb(reset, reset_cb, LV_EVENT_CLICKED, NULL);
    hmi_icon(reset, HMI_ICON_RESET, HMI_ICON_BTN, HMI_TEXT);
    hmi_label(reset, "Reset to default", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
}

static void swatch_row(lv_obj_t *card, const uint32_t *colors, int n)
{
    lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, 0);
    lv_obj_set_size(row, LV_PCT(100), SWATCH_H);
    lv_obj_set_style_border_width(row, 1, 0);
    lv_obj_set_style_border_color(row, HMI_C(HMI_STROKE), 0);
    for (int i = 0; i < n; i++) {
        lv_obj_t *s = hmi_box(row, -1, 0);
        lv_obj_set_height(s, LV_PCT(100));
        lv_obj_set_flex_grow(s, 1);
        lv_obj_set_style_bg_color(s, HMI_C(colors[i]), 0);
        lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
    }
}

static void pattern_card(lv_obj_t *side)
{
    static const uint32_t greys[] = {0xFFFFFF, 0xDADADA, 0xB6B6B6, 0x919191, 0x6D6D6D, 0x484848, 0x242424, 0x000000};
    static const uint32_t colors[] = {0xFF0000, 0x00FF00, 0x0000FF, 0x00FFFF, 0xFF00FF, 0xFFFF00};

    lv_obj_t *card = hmi_card(side, HMI_S(14), HMI_S(16), HMI_S(10));
    lv_obj_set_width(card, LV_PCT(100));
    hmi_label(card, "Test pattern", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT);
    swatch_row(card, greys, sizeof(greys) / sizeof(greys[0]));
    swatch_row(card, colors, sizeof(colors) / sizeof(colors[0]));
    lv_obj_t *note = hmi_label(card, "White and the greys should look neutral, without a colour tint.", HMI_FS_CAPTION, HMI_REGULAR,
                               HMI_TEXT_2);
    lv_obj_set_width(note, LV_PCT(100));
}

static void system_create(lv_obj_t *root)
{
    lv_obj_t *head = crumb_create(root, SUB_SYSTEM);
    hmi_spacer(head);
    s_unsaved = hmi_unsaved_tag(head, "Not saved yet (OP)");

    /* One column that scrolls: display, screen timeouts, test pattern */
    lv_obj_t *body = hmi_box(root, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    hmi_scroll_area(body);
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);
    lv_obj_add_event_cb(body, system_deleted_cb, LV_EVENT_DELETE, NULL);
    display_card(body);
    screen_card(body);
    pattern_card(body);

    s_poll = lv_timer_create(poll_cb, POLL_MS, NULL);
    poll_cb(NULL);
}

/* ---- Public ---- */

static void show(sub_t sub)
{
    lv_obj_clean(s_root);
    if (sub == SUB_LIST) {
        list_create(s_root);
    } else if (sub == SUB_SYSTEM) {
        system_create(s_root);
    } else if (sub == SUB_ETHERCAT) {
        hmi_ethercat_create(s_root, crumb_create(s_root, sub));
    } else if (sub == SUB_SERVO) {
        hmi_servo_create(s_root, crumb_create(s_root, sub));
    } else if (sub == SUB_INFO) {
        hmi_info_create(s_root, crumb_create(s_root, sub));
    } else if (sub == SUB_LOADCELL) {
        hmi_loadcell_create(s_root, crumb_create(s_root, sub));
    } else if (sub == SUB_RESULT) {
        hmi_result_create(s_root, crumb_create(s_root, sub));
    } else if (sub == SUB_PRESS) {
        hmi_press_create(s_root, crumb_create(s_root, sub));
    } else {
        list_create(s_root); /* SUB_IO is a page of its own (go_cb) */
    }
}

/* After the event that asked for it: the shell clears the page the caller lives in. */
static void open_async(void *arg)
{
    hmi_shell_show(HMI_PAGE_SETTINGS);
    if (s_root) {
        show((sub_t)(intptr_t)arg);
    }
}

void hmi_settings_open(hmi_settings_sub_t sub)
{
    if (sub == HMI_SET_IO) {
        lv_async_call(io_async_cb, NULL);
    } else if (sub >= 0 && sub < HMI_SET_COUNT) {
        lv_async_call(open_async, (void *)(intptr_t)sub);
    }
}

void hmi_page_settings_create(lv_obj_t *page)
{
    s_root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_S(12));
    lv_obj_set_size(s_root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_root, root_deleted_cb, LV_EVENT_DELETE, NULL);
    show(SUB_LIST);
}
