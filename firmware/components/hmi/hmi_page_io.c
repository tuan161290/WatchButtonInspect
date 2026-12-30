/*
 * IO monitor: every terminal of the IO board (STM32, Modbus RTU, components/panel) in two tables, by number
 * (user, 2026-12-28: all of them, to force and check them), and whether the board answers.
 *
 * Inputs: the lamp shows the contact closed (24 V on the terminal); with the board not answering every input
 * reads as open. They are only shown: a forced sensor or E-stop would let the machine run blind. A tap on STOP
 * changes between NC and NO, a tap on the phone sensor whether a start needs it. IN6 and IN8 do not exist.
 * Outputs: OUT13 and OUT15 are the board's own TX and RX lamps. A terminal nothing uses reads "Spare".
 *
 * "Servo drives" in the header changes to the limit and home inputs of the drives (hmi_page_io_drives.c);
 * force mode ends with it.
 *
 * Force mode, for checking the wiring of the outputs:
 *   - refused while a run is in progress, confirmed in a dialog;
 *   - every output row then toggles its terminal, spare ones too, the header says so, and the START buttons
 *     start nothing; not the brake, which follows its servo and the brake button only (panel.h), nor OUT13 and OUT15;
 *   - it ends when switched off or when the page is left; the outputs go back to the machine, spare ones off.
 */

#include <stdio.h>
#include <string.h>
#include "board_pins.h"
#include "hmi_internal.h"
#include "panel.h"

#define POLL_MS   100
#define N_CH      16 /* terminals of the board, each way */
#define ROWS      8  /* in a column */
#define FORCE_BG  0x9D5D00
#define STR_(x)   #x
#define STR(x)    STR_(x)

typedef struct {
    lv_obj_t *row, *lamp, *state, *sub; /* row NULL: no such terminal */
    int8_t use;   /* panel_in_t or panel_out_t on it, -1: spare */
    int8_t shown; /* last state drawn, -1: none */
} io_row_t;

static struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_obj_t *force_sw, *out_card;
    lv_obj_t *link, *force, *board, *drives; /* drives: NULL while the board is shown */
    lv_obj_t *link_lamp, *link_text;
    io_row_t in[N_CH], out[N_CH]; /* by terminal */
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

/* panel_in_name() and panel_out_name() are for the console */
static const char *const s_in_name[PANEL_IN_COUNT] = {
    [PANEL_IN_EMG] = "E-stop",       [PANEL_IN_START_L] = "START left",  [PANEL_IN_START_R] = "START right",
    [PANEL_IN_STOP] = "STOP",        [PANEL_IN_RESET] = "RESET",         [PANEL_IN_WATCH] = "Phone sensor",
    [PANEL_IN_B1] = "Clamp 1 closed", [PANEL_IN_B2] = "Clamp 1 open",    [PANEL_IN_B3] = "Clamp 2 closed",
    [PANEL_IN_B4] = "Clamp 2 open",
};
static const char *const s_out_name[PANEL_OUT_COUNT] = {
    [PANEL_OUT_OK] = "OK lamp",
    [PANEL_OUT_NG] = "NG lamp",
    [PANEL_OUT_START_LAMP] = "START left lamp",
    [PANEL_OUT_STOP_LAMP] = "STOP lamp",
    [PANEL_OUT_START_R_LAMP] = "START right lamp",
    [PANEL_OUT_BUZZER] = "Buzzer",
    [PANEL_OUT_CLAMP] = "Clamp 1",
    [PANEL_OUT_FIX] = "Clamp 2",
    [PANEL_OUT_BRAKE] = "Brake",
};

static bool own_lamp(int ch) /* driven by the IO board itself */
{
    return ch == BOARD_IOB_OUT_LINK_TX || ch == BOARD_IOB_OUT_LINK_RX;
}

/* One terminal: its lamp, the name over the terminal, its state */
static void io_row(lv_obj_t *col, io_row_t *r, int ch, bool input)
{
    r->use = -1;
    for (int i = 0; i < (input ? (int)PANEL_IN_COUNT : (int)PANEL_OUT_COUNT); i++) {
        if ((input ? panel_in_info((panel_in_t)i).ch : panel_out_info((panel_out_t)i).ch) == ch) {
            r->use = (int8_t)i;
        }
    }
    const char *name = r->use >= 0                          ? (input ? s_in_name : s_out_name)[r->use]
                       : !input && own_lamp(ch) ? (ch == BOARD_IOB_OUT_LINK_TX ? "Board TX lamp" : "Board RX lamp")
                                                            : "Spare";
    r->row = hmi_box(col, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(r->row, LV_PCT(100));
    lv_obj_set_flex_grow(r->row, 1);
    lv_obj_set_style_pad_hor(r->row, HMI_S(6), 0);
    lv_obj_set_style_radius(r->row, HMI_S(6), 0);
    lv_obj_set_flex_align(r->row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_divider_top(r->row);
    r->lamp = hmi_lamp(r->row);
    lv_obj_t *t = hmi_box(r->row, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(t, 0);
    lv_obj_set_flex_grow(t, 1);
    hmi_label(t, name, HMI_S(13), HMI_REGULAR, r->use >= 0 ? HMI_TEXT : HMI_TEXT_2);
    char no[16];
    snprintf(no, sizeof(no), "%s%d", input ? "IN" : "OUT", ch);
    r->sub = hmi_label(t, no, HMI_S(11), HMI_REGULAR, HMI_TEXT_2);
    r->state = hmi_label(r->row, "", HMI_S(13), HMI_SEMIBOLD, HMI_TEXT_2);
    r->shown = -1;
}

/* A card with the terminals 0 to 7 in its left column, 8 to 15 in the right one */
static lv_obj_t *io_card(lv_obj_t *body, const char *title, bool input)
{
    lv_obj_t *card = hmi_card(body, HMI_S(8), HMI_S(8), 0);
    lv_obj_set_width(card, 0);
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_t *t = hmi_card_title(card, title);
    lv_obj_set_style_pad_left(t, HMI_S(6), 0);
    lv_obj_set_style_pad_bottom(t, HMI_S(4), 0);
    lv_obj_t *cols = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(cols, LV_PCT(100));
    lv_obj_set_flex_grow(cols, 1);
    for (int k = 0; k < N_CH / ROWS; k++) {
        lv_obj_t *col = hmi_box(cols, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_size(col, 0, LV_PCT(100));
        lv_obj_set_flex_grow(col, 1);
        for (int ch = k * ROWS; ch < (k + 1) * ROWS; ch++) {
            if (!input || !((BOARD_IOB_IN_NONE >> ch) & 1)) {
                io_row(col, input ? &s_io.in[ch] : &s_io.out[ch], ch, input);
            }
        }
    }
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
        hmi_confirm(c.use_watch ? "Start without the phone sensor?" : "Use the phone sensor?",
                    c.use_watch ? "A cycle will then start with an empty fixture too."
                                : "A cycle then starts only with a phone on the sensor.",
                    c.use_watch ? "Do not use" : "Use", c.use_watch, cfg_done_cb, (void *)1);
    } else {
        hmi_confirm(c.stop_nc ? "STOP is normally open?" : "STOP is normally closed?",
                    c.stop_nc ? "Only if the button closes its contact when pressed. A broken wire is then not "
                                "noticed."
                              : "The button opens its contact when pressed. A broken wire reads as STOP.",
                    c.stop_nc ? "Set to NO" : "Set to NC", c.stop_nc, cfg_done_cb, NULL);
    }
}

static void out_clicked_cb(lv_event_t *e)
{
    const int ch = (int)(intptr_t)lv_event_get_user_data(e);
    panel_link_t l;
    panel_link(&l);
    (void)panel_force_ch(ch, !((l.outputs >> ch) & 1)); /* refused unless forced */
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
                "buttons start nothing meanwhile. Keep hands out of the fixture: the clamps move at once, and so does whatever is wired to a spare output.",
                "Force", true, force_confirm_cb, NULL);
}

static void force_show(bool on)
{
    if (s_io.force_shown == (int8_t)on) {
        return;
    }
    s_io.force_shown = (int8_t)on;
    hmi_switch_set(s_io.force_sw, on);
    s_io.link_shown = -1; /* the header line says it */
    lv_obj_set_style_border_width(s_io.out_card, on ? HMI_S(2) : 1, 0);
    lv_obj_set_style_border_color(s_io.out_card, HMI_C(on ? FORCE_BG : HMI_STROKE), 0);
    for (int ch = 0; ch < N_CH; ch++) {
        if (s_io.out[ch].use != PANEL_OUT_BRAKE && !own_lamp(ch)) { /* never forced */
            row_tappable(&s_io.out[ch], on);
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
    hmi_set_text(s_io.link_text, !ok ? "Offline, check cable" : force ? "Forced: tap an output" : "Online");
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
    panel_link_t l;
    panel_link(&l);
    for (int ch = 0; ch < N_CH; ch++) {
        io_row_t *r = &s_io.in[ch];
        if (r->row == NULL) {
            continue;
        }
        const bool closed = p.link_ok && ((l.inputs >> ch) & 1);
        const bool nc = r->use >= 0 && panel_in_info((panel_in_t)r->use).nc;
        if (r->use == PANEL_IN_WATCH) {
            hmi_set_text(r->sub, cfg.use_watch ? "IN" STR(BOARD_IOB_IN_WATCH) : "IN" STR(BOARD_IOB_IN_WATCH) " · not used");
        }
        if (nc) {
            state_show(r, closed + 2, closed, closed ? "Closed" : "Open", closed ? HMI_TEXT_2 : HMI_CRITICAL);
        } else {
            state_show(r, closed, closed, closed ? "On" : "Off", closed ? HMI_TEXT : HMI_TEXT_2);
        }
    }
    for (int ch = 0; ch < N_CH; ch++) {
        io_row_t *r = &s_io.out[ch];
        const bool on = (l.outputs >> ch) & 1;
        if (own_lamp(ch)) {
            state_show(r, 2, false, "Auto", HMI_TEXT_2);
        } else if (r->use == PANEL_OUT_BRAKE) { /* on = released: the axis is loose unless its servo holds it */
            state_show(r, on + 2 * p.brake_manual, on, on ? "Released" : "Applied",
                       on ? (p.brake_manual ? HMI_CAUTION : HMI_TEXT) : HMI_TEXT_2);
        } else {
            state_show(r, on, on, on ? "On" : "Off", on ? HMI_TEXT : HMI_TEXT_2);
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

static void view_cb(int index, void *user)
{
    (void)user;
    const bool drives = index == 1;
    if (drives == (s_io.drives != NULL)) {
        return;
    }
    if (drives) {
        (void)panel_force_mode(false); /* its switch is out of sight */
        s_io.drives = hmi_io_drives_create(s_io.root);
    } else {
        lv_obj_delete(s_io.drives);
        s_io.drives = NULL;
    }
    hmi_show(s_io.board, !drives);
    hmi_show(s_io.link, !drives);
    hmi_show(s_io.force, !drives);
}

void hmi_page_io_create(lv_obj_t *page)
{
    memset(&s_io, 0, sizeof(s_io));
    s_io.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_GAP);
    lv_obj_set_size(s_io.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_io.root, deleted_cb, LV_EVENT_DELETE, NULL);

    lv_obj_t *row = hmi_page_header(s_io.root, "IO", NULL, HMI_TEXT_2);
    static const char *const views[] = {"IO board", "Servo drives"};
    lv_obj_t *seg = hmi_segmented(row, views, 2, 0, HMI_HDR_BTN_H - HMI_S(4), 0, view_cb, NULL);
    lv_obj_set_width(seg, HMI_S(250));
    lv_obj_t *link = hmi_box(row, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_flex_align(link, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(link, HMI_S(12), 0);
    lv_obj_set_flex_grow(link, 1); /* keeps Force at the right edge */
    s_io.link_lamp = hmi_lamp(link);
    lv_obj_set_style_pad_top(link, HMI_S(5), 0);
    s_io.link_text = hmi_label(link, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    s_io.link = link;
    lv_obj_t *force = hmi_control(row, LV_SIZE_CONTENT, HMI_HDR_BTN_H);
    lv_obj_set_style_pad_hor(force, HMI_S(12), 0);
    lv_obj_set_style_pad_column(force, HMI_S(10), 0);
    hmi_label(force, "Force outputs", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    s_io.force_sw = hmi_switch(force, false);
    lv_obj_add_event_cb(force, force_cb, LV_EVENT_CLICKED, NULL);

    s_io.force = force;
    lv_obj_t *body = hmi_box(s_io.root, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);

    s_io.board = body;
    (void)io_card(body, "Inputs", true);
    s_io.out_card = io_card(body, "Outputs", false);
    for (int ch = 0; ch < N_CH; ch++) {
        io_row_t *r = &s_io.in[ch];
        if (r->row && (r->use == PANEL_IN_STOP || r->use == PANEL_IN_WATCH)) {
            lv_obj_add_event_cb(r->row, in_clicked_cb, LV_EVENT_CLICKED, r->use == PANEL_IN_WATCH ? (void *)1 : NULL);
            lv_obj_add_style(r->row, &hmi_st_pressed, LV_STATE_PRESSED);
            lv_obj_set_clickable(r->row, true);
        }
        lv_obj_add_event_cb(s_io.out[ch].row, out_clicked_cb, LV_EVENT_CLICKED, (void *)(intptr_t)ch);
        row_tappable(&s_io.out[ch], false);
    }

    s_io.force_shown = -1;
    s_io.link_shown = -1;
    update();
    s_io.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
