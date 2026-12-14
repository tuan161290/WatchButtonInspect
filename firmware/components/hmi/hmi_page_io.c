/*
 * IO monitor of the watch button machine: the operator panel on the IO board (STM32, Modbus RTU
 * over UART1, components/panel), not the EtherCAT remote IO of the EthercatHMI page (this machine
 * has none; user, 2026-11-27).
 *
 * Header: whether the IO board answers. Inputs: the buttons, EMG STOP and the watch sensor; the lamp
 * shows the contact closed (24 V on the board input); with the board not answering every input reads
 * as open. A tap on STOP changes between NC and NO, a tap on WATCH whether a start needs it. Outputs in
 * two cards: lamps, and buzzer with the solenoids and the motor brake (released or applied; on a
 * machine without one its row is left out). An output on no channel (FIX until 'mio fix') says so.
 *
 * Force mode, for checking the wiring of the outputs:
 *   - refused while a run is in progress, confirmed in a dialog;
 *   - every output row then toggles its output, the header says so, and the START buttons start nothing;
 *     not the brake, which follows its servo and the brake button only (panel.h);
 *   - it ends when switched off or when the page is left; the outputs go back to the machine.
 */

#include <stdio.h>
#include <string.h>
#include "hmi_internal.h"
#include "panel.h"

#define POLL_MS   100
#define ROW_H     HMI_S(50)
#define IN_ROW_H  HMI_S(44)
#define FORCE_BG  0x9D5D00

typedef struct {
    lv_obj_t *row, *lamp, *state, *sub;
    int8_t shown; /* last state drawn, -1: none */
} io_row_t;

static struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_obj_t *force_sw, *out_card[2];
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

/* An output: name over its channel ("Not wired" if none). An input (six of them): one line. */
static void io_row(lv_obj_t *card, io_row_t *r, const char *name, int ch, bool input)
{
    r->row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_size(r->row, LV_PCT(100), input ? IN_ROW_H : ROW_H);
    lv_obj_set_style_pad_hor(r->row, HMI_S(8), 0);
    lv_obj_set_style_radius(r->row, HMI_S(6), 0);
    lv_obj_set_flex_align(r->row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_divider_top(r->row);
    r->lamp = hmi_lamp(r->row);
    lv_obj_t *col = hmi_box(r->row, input ? LV_FLEX_FLOW_ROW : LV_FLEX_FLOW_COLUMN, input ? HMI_S(8) : 0);
    lv_obj_set_width(col, 0);
    lv_obj_set_flex_grow(col, 1);
    if (input) {
        lv_obj_set_flex_align(col, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    }
    hmi_label(col, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    char t[16];
    if (ch < 0) {
        strlcpy(t, "Not wired", sizeof(t));
    } else {
        snprintf(t, sizeof(t), "%s%d", input ? "IN" : "OUT", ch);
    }
    r->sub = hmi_label(col, t, input ? HMI_FS_CAPTION : HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    r->state = hmi_label(r->row, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT_2);
    r->shown = -1;
}

static lv_obj_t *io_card(lv_obj_t *body, const char *title, int grow)
{
    lv_obj_t *card = hmi_card(body, HMI_S(10), HMI_S(10), 0);
    lv_obj_set_width(card, 0);
    lv_obj_set_flex_grow(card, grow);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_t *t = hmi_card_title(card, title);
    lv_obj_set_style_pad_left(t, HMI_S(8), 0);
    lv_obj_set_style_pad_bottom(t, HMI_S(6), 0);
    return card;
}

/* ---- Settings behind two of the inputs ---- */

static void cfg_done_cb(bool ok, void *user)
{
    if (!ok) {
        return;
    }
    panel_cfg_t c;
    panel_cfg_get(&c);
    bool *v = user ? &c.use_watch : &c.stop_nc;
    *v = !*v;
    if (panel_cfg_set(&c) == ESP_ERR_INVALID_STATE) {
        hmi_confirm("Not changed", "A run is in progress: stop it first.", "OK", false, NULL, NULL);
    }
}

static void in_clicked_cb(lv_event_t *e)
{
    const bool watch = lv_event_get_user_data(e) != NULL;
    panel_cfg_t c;
    panel_cfg_get(&c);
    if (watch) {
        hmi_confirm(c.use_watch ? "Start without the watch sensor?" : "Use the watch sensor?",
                    c.use_watch ? "A cycle will then start with an empty fixture too."
                                : "A cycle then starts only with a watch on the sensor.",
                    c.use_watch ? "Do not use" : "Use", c.use_watch, cfg_done_cb, (void *)1);
    } else {
        hmi_confirm(c.stop_nc ? "STOP is normally open?" : "STOP is normally closed?",
                    c.stop_nc ? "Only if the button closes its contact when pressed. A broken wire is then not noticed."
                              : "The button opens its contact when pressed. A broken wire reads as STOP.",
                    c.stop_nc ? "Set to NO" : "Set to NC", c.stop_nc, cfg_done_cb, NULL);
    }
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
                "The outputs follow this page until force mode is switched off or you leave the page; the START "
                "buttons start nothing meanwhile. Keep hands out of the fixture: clamp and fix move at once.",
                "Force outputs", true, force_confirm_cb, NULL);
}

static void force_show(bool on)
{
    if (s_io.force_shown == (int8_t)on) {
        return;
    }
    s_io.force_shown = (int8_t)on;
    hmi_switch_set(s_io.force_sw, on);
    s_io.link_shown = -1; /* the header line says it */
    for (int k = 0; k < 2; k++) {
        lv_obj_set_style_border_width(s_io.out_card[k], on ? HMI_S(2) : 1, 0);
        lv_obj_set_style_border_color(s_io.out_card[k], HMI_C(on ? FORCE_BG : HMI_STROKE), 0);
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        if (s_io.out[o].row && o != PANEL_OUT_BRAKE) { /* never forced */
            row_tappable(&s_io.out[o], on);
        }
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

static void link_show(bool ok, bool force)
{
    if (s_io.link_shown == (int8_t)ok) {
        return;
    }
    s_io.link_shown = (int8_t)ok;
    hmi_lamp_set(s_io.link_lamp, true, ok ? HMI_SUCCESS : HMI_CRITICAL);
    hmi_set_text(s_io.link_text, !ok ? "IO board not answering" : force ? "Force: tap an output" : "IO board online");
    lv_obj_set_style_text_color(s_io.link_text, HMI_C(!ok ? HMI_CRITICAL : force ? HMI_CAUTION : HMI_TEXT_2), 0);
}

static void update(void)
{
    panel_status_t p;
    panel_status(&p);
    force_show(p.force);
    link_show(p.link_ok, p.force);
    panel_cfg_t cfg;
    panel_cfg_get(&cfg);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        const bool nc = panel_in_info(i).nc;
        const bool closed = p.closed[i];
        const int code = closed + 2 * nc + (i == PANEL_IN_WATCH ? 4 * cfg.use_watch : 0);
        if (nc) {
            state_show(&s_io.in[i], code, closed, closed ? "Closed" : "Open", closed ? HMI_TEXT_2 : HMI_CRITICAL);
        } else if (i == PANEL_IN_WATCH && !cfg.use_watch) {
            state_show(&s_io.in[i], code, closed, "Not used", HMI_TEXT_2);
        } else {
            state_show(&s_io.in[i], code, closed, closed ? "On" : "Off", closed ? HMI_TEXT : HMI_TEXT_2);
        }
    }
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        if (s_io.out[o].row == NULL) {
            continue;
        }
        if (o == PANEL_OUT_BRAKE) { /* on = released: the axis is loose unless its servo holds it */
            state_show(&s_io.out[o], p.out[o] + 2 * p.brake_manual, p.out[o], p.out[o] ? "Released" : "Applied",
                       p.out[o] ? (p.brake_manual ? HMI_CAUTION : HMI_TEXT) : HMI_TEXT_2);
        } else {
            state_show(&s_io.out[o], p.out[o], p.out[o], p.out[o] ? "On" : "Off", p.out[o] ? HMI_TEXT : HMI_TEXT_2);
        }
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
    lv_obj_t *link = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_flex_align(link, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(link, HMI_S(12), 0);
    lv_obj_set_flex_grow(link, 1); /* keeps Force at the right edge */
    s_io.link_lamp = hmi_lamp(link);
    lv_obj_set_style_pad_top(link, HMI_S(5), 0);
    s_io.link_text = hmi_label(link, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_t *force = hmi_control(row, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(force, HMI_S(12), 0);
    lv_obj_set_style_pad_column(force, HMI_S(10), 0);
    hmi_label(force, "Force", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    s_io.force_sw = hmi_switch(force, false);
    lv_obj_add_event_cb(force, force_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *body = hmi_box(s_io.root, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);

    lv_obj_t *card = io_card(body, "Inputs", 5);
    for (int i = 0; i < PANEL_IN_COUNT; i++) {
        io_row(card, &s_io.in[i], panel_in_name(i), panel_in_info(i).ch, true);
        if (i == PANEL_IN_STOP || i == PANEL_IN_WATCH) {
            lv_obj_add_event_cb(s_io.in[i].row, in_clicked_cb, LV_EVENT_CLICKED, i == PANEL_IN_WATCH ? (void *)1 : NULL);
            lv_obj_add_style(s_io.in[i].row, &hmi_st_pressed, LV_STATE_PRESSED);
            lv_obj_set_clickable(s_io.in[i].row, true);
        }
    }
    s_io.out_card[0] = io_card(body, "Lamps", 4);
    s_io.out_card[1] = io_card(body, "Outputs", 4);
    for (int o = 0; o < PANEL_OUT_COUNT; o++) {
        if (o == PANEL_OUT_BRAKE && panel_brake_axis() == NULL) {
            continue; /* no brake on this machine's IO board */
        }
        char name[16];
        snprintf(name, sizeof(name), "%s", panel_out_name(o));
        char *lamp = strstr(name, " lamp"); /* the card's title says it */
        if (lamp) {
            *lamp = '\0';
        }
        io_row(s_io.out_card[o <= PANEL_OUT_RESET_LAMP ? 0 : 1], &s_io.out[o], name, panel_out_info(o).ch, false);
        lv_obj_add_event_cb(s_io.out[o].row, out_clicked_cb, LV_EVENT_CLICKED, (void *)(intptr_t)o);
        row_tappable(&s_io.out[o], false);
    }

    s_io.force_shown = -1;
    s_io.link_shown = -1;
    update();
    s_io.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
