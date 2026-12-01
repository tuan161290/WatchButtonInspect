/*
 * IO monitor of the watch button machine: the operator panel on the IO board (STM32, Modbus RTU
 * over UART1, components/panel), not the EtherCAT remote IO of the EthercatHMI page (this machine
 * has none; user, 2026-11-27).
 *
 * Header: whether the IO board answers. Inputs: START 1, START 2, STOP, EMG STOP; the lamp shows
 * the contact closed (24 V on the board input), the text what it means for the machine; with the
 * board not answering every input reads as open. Outputs: the three button lamps and the vacuum.
 *
 * Force mode, for checking the wiring of the outputs:
 *   - refused while a run is in progress, confirmed in a dialog;
 *   - every output row then toggles its output, and the START buttons start nothing;
 *   - it ends when switched off or when the page is left; the outputs go back to the machine.
 */

#include <stdio.h>
#include <string.h>
#include "hmi_internal.h"
#include "panel.h"

#define POLL_MS   100
#define ROW_H     60
#define FORCE_BG  0x9D5D00

typedef struct {
    lv_obj_t *row, *lamp, *state;
    int8_t shown; /* last state drawn, -1: none */
} io_row_t;

static struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_obj_t *force_sw, *banner, *out_card;
    lv_obj_t *link_lamp, *link_text;
    io_row_t in[PANEL_IN_COUNT];
    io_row_t out[PANEL_OUT_COUNT];
    int8_t force_shown, link_shown;
} s_io;

/* ---- Rows ---- */

static void row_tappable(io_row_t *r, bool on)
{
    if (on) {
        lv_obj_add_style(r->row, &hmi_st_control, 0);
        lv_obj_add_style(r->row, &hmi_st_pressed, LV_STATE_PRESSED);
    } else {
        lv_obj_remove_style(r->row, &hmi_st_control, 0);
        lv_obj_remove_style(r->row, &hmi_st_pressed, LV_STATE_PRESSED);
        lv_obj_set_style_bg_opa(r->row, LV_OPA_TRANSP, 0);
    }
    lv_obj_set_clickable(r->row, on);
}

static void io_row(lv_obj_t *card, io_row_t *r, const char *name, const char *kind, panel_io_info_t info)
{
    r->row = hmi_box(card, LV_FLEX_FLOW_ROW, 12);
    lv_obj_set_size(r->row, LV_PCT(100), ROW_H);
    lv_obj_set_style_pad_hor(r->row, 10, 0);
    lv_obj_set_style_radius(r->row, 6, 0);
    lv_obj_set_flex_align(r->row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_divider_top(r->row);
    r->lamp = hmi_lamp(r->row);
    lv_obj_t *col = hmi_box(r->row, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(col, 0);
    lv_obj_set_flex_grow(col, 1);
    hmi_label(col, name, HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    char t[48];
    snprintf(t, sizeof(t), "IO board %s%d", kind, info.ch);
    hmi_label(col, t, HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    r->state = hmi_label(r->row, "", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT_2);
    r->shown = -1;
}

static lv_obj_t *io_card(lv_obj_t *body, const char *title, const char *note)
{
    lv_obj_t *card = hmi_card(body, 10, 12, 0);
    lv_obj_set_width(card, 0);
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_t *t = hmi_box(card, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_style_pad_bottom(t, 6, 0);
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    hmi_card_title(t, title);
    hmi_label(t, note, HMI_FS_SMALL, HMI_REGULAR, HMI_TEXT_2);
    return card;
}

static void out_clicked_cb(lv_event_t *e)
{
    const int o = (int)(intptr_t)lv_event_get_user_data(e);
    panel_status_t p;
    panel_status(&p);
    if (p.force) {
        (void)panel_force_set((panel_out_t)o, !p.out[o]);
    }
}

/* ---- Force mode ---- */

static void force_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok && s_io.root && panel_force_mode(true) != ESP_OK) {
        hmi_confirm("Force mode not available", "A run is in progress: stop it first.", "OK", false, NULL, NULL);
    }
}

static void force_cb(lv_event_t *e)
{
    (void)e;
    panel_status_t p;
    panel_status(&p);
    if (p.force) {
        (void)panel_force_mode(false);
        return;
    }
    hmi_confirm("Force outputs?",
                "The lamps and the vacuum follow this page until force mode is switched off or you leave the "
                "page; the START buttons start nothing meanwhile. Keep hands off the fixture: the vacuum may "
                "release the watch.",
                "Force outputs", true, force_confirm_cb, NULL);
}

static void force_show(bool on)
{
    if (s_io.force_shown == (int8_t)on) {
        return;
    }
    s_io.force_shown = (int8_t)on;
    hmi_switch_set(s_io.force_sw, on);
    hmi_show(s_io.banner, on);
    lv_obj_set_style_border_width(s_io.out_card, on ? 2 : 1, 0);
    lv_obj_set_style_border_color(s_io.out_card, on ? HMI_C(FORCE_BG) : lv_color_black(), 0);
    lv_obj_set_style_border_opa(s_io.out_card, on ? LV_OPA_COVER : HMI_STROKE_OPA, 0);
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        row_tappable(&s_io.out[o], on);
    }
}

/* ---- Update ---- */

static void state_show(io_row_t *r, int code, bool lamp, const char *text, uint32_t color)
{
    if (r->shown == code) {
        return;
    }
    r->shown = (int8_t)code;
    hmi_lamp_set(r->lamp, lamp, HMI_SUCCESS);
    hmi_set_text(r->state, text);
    lv_obj_set_style_text_color(r->state, HMI_C(color), 0);
}

static void link_show(bool ok)
{
    if (s_io.link_shown == (int8_t)ok) {
        return;
    }
    s_io.link_shown = (int8_t)ok;
    hmi_lamp_set(s_io.link_lamp, true, ok ? HMI_SUCCESS : HMI_CRITICAL);
    hmi_set_text(s_io.link_text, ok ? "IO board online" : "IO board not answering");
    lv_obj_set_style_text_color(s_io.link_text, HMI_C(ok ? HMI_TEXT_2 : HMI_CRITICAL), 0);
}

static void update(void)
{
    panel_status_t p;
    panel_status(&p);
    force_show(p.force);
    link_show(p.link_ok);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        const bool nc = panel_in_info(i).nc;
        const bool closed = p.closed[i];
        if (!nc) {
            state_show(&s_io.in[i], closed, closed, closed ? "Pressed" : "Released", closed ? HMI_TEXT : HMI_TEXT_2);
        } else {
            state_show(&s_io.in[i], closed, closed, closed ? "Closed" : "Open", closed ? HMI_TEXT_2 : HMI_CRITICAL);
        }
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        state_show(&s_io.out[o], p.out[o], p.out[o], p.out[o] ? "On" : "Off", p.out[o] ? HMI_TEXT : HMI_TEXT_2);
    }
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    update();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_io.poll) {
        lv_timer_delete(s_io.poll);
    }
    (void)panel_force_mode(false); /* leaving the page ends force mode */
    memset(&s_io, 0, sizeof(s_io));
}

/* ---- Page ---- */

void hmi_page_io_create(lv_obj_t *page)
{
    memset(&s_io, 0, sizeof(s_io));
    s_io.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_io.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_io.root, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *row = hmi_page_header(s_io.root, "IO monitor", NULL, HMI_TEXT_2);
    lv_obj_t *link = hmi_box(row, LV_FLEX_FLOW_ROW, 8);
    lv_obj_set_flex_align(link, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(link, 12, 0);
    lv_obj_set_flex_grow(link, 1); /* keeps Force at the right edge */
    s_io.link_lamp = hmi_lamp(link);
    s_io.link_text = hmi_label(link, "", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *force = hmi_control(row, LV_SIZE_CONTENT, HMI_HEADER_H);
    lv_obj_set_style_pad_hor(force, 12, 0);
    lv_obj_set_style_pad_column(force, 10, 0);
    hmi_label(force, "Force", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    s_io.force_sw = hmi_switch(force, false);
    lv_obj_add_event_cb(force, force_cb, LV_EVENT_CLICKED, NULL);

    s_io.banner = hmi_box(s_io.root, LV_FLEX_FLOW_ROW, 10);
    lv_obj_set_size(s_io.banner, LV_PCT(100), 44);
    lv_obj_set_style_pad_hor(s_io.banner, 12, 0);
    lv_obj_set_style_radius(s_io.banner, 8, 0);
    lv_obj_set_style_bg_color(s_io.banner, HMI_C(HMI_CAUTION_BG), 0);
    lv_obj_set_style_bg_opa(s_io.banner, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_io.banner, 1, 0);
    lv_obj_set_style_border_color(s_io.banner, HMI_C(HMI_CAUTION), 0);
    lv_obj_set_style_border_opa(s_io.banner, LV_OPA_20, 0);
    lv_obj_set_flex_align(s_io.banner, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_icon(s_io.banner, HMI_ICON_WARNING, 24, HMI_CAUTION);
    hmi_label(s_io.banner, "Force active", HMI_FS_BODY, HMI_SEMIBOLD, HMI_TEXT);
    hmi_label(s_io.banner, "Tap an output to switch it.", HMI_FS_BODY, HMI_REGULAR, HMI_TEXT);
    hmi_show(s_io.banner, false);

    lv_obj_t *body = hmi_box(s_io.root, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);

    lv_obj_t *card = io_card(body, "Inputs", "lamp = contact closed");
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        const panel_io_info_t info = panel_in_info(i);
        char name[32];
        snprintf(name, sizeof(name), "%s (%s)", panel_in_name(i), info.nc ? "NC" : "NO");
        io_row(card, &s_io.in[i], name, "IN", info);
    }
    s_io.out_card = io_card(body, "Outputs", "24 V through the driver");
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        io_row(s_io.out_card, &s_io.out[o], panel_out_name(o), "OUT", panel_out_info(o));
        lv_obj_add_event_cb(s_io.out[o].row, out_clicked_cb, LV_EVENT_CLICKED, (void *)(intptr_t)o);
        row_tappable(&s_io.out[o], false);
    }

    s_io.force_shown = -1;
    s_io.link_shown = -1;
    update();
    s_io.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
