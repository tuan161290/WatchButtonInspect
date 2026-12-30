/*
 * IO monitor, second view: the inputs IN1..IN6 of the two servo drives, to wire the limit and home sensors
 * to the inputs the drive expects them on (user, 2026-12-28: fix the wires, do not write to the driver).
 *
 * One card per drive: the inputs with their factory function, on or off now, and which came on since the view
 * was opened, so that a sensor can be blocked at the machine and looked up afterwards. Below them, the
 * verdict of ecat_din_check(). Limit + is the end where the position counts up, whatever its label says:
 * the position stands in the card so that a jog shows which end is which.
 *
 * The levels are cyclic data (0x60FD). The functions of the inputs and the homing method are read once per
 * drive with an SDO job; nothing here writes to a drive.
 */

#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "ecat_axis.h"
#include "ecat_busview.h"
#include "ecat_drive_in.h"
#include "ecat_sdo_service.h"
#include "hmi_internal.h"

#define POLL_MS   100
#define RETRY_MS  1000 /* a read refused by a busy bus is asked again */
#define DRIVES    2
#define ROW_H     HMI_S(37)

typedef struct {
    lv_obj_t *title, *pos, *verdict, *method;
    lv_obj_t *lamp[ECAT_DIN_COUNT], *name[ECAT_DIN_COUNT], *state[ECAT_DIN_COUNT];
    char axis[ECAT_TOPO_NAME_LEN]; /* the drive the values below belong to, "" for none */
    bool read;                     /* fn[] and home_method are from the drive */
    int32_t fn[ECAT_DIN_COUNT];
    int home_method;
    uint8_t seen;
    int shown; /* what the rows show, -1: nothing yet */
} drive_card_t;

static struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    drive_card_t d[DRIVES];
    int reading; /* card the SDO job is for, -1: none */
    uint32_t ticket, asked_at;
} s_v;

static EXT_RAM_BSS_ATTR ecat_axes_status_t s_ax;

static const char *fn_name(int32_t fn)
{
    switch (fn & 0x7F) {
    case ECAT_DIN_LIMIT_POS: return "Limit +";
    case ECAT_DIN_LIMIT_NEG: return "Limit \xE2\x88\x92";
    case ECAT_DIN_HOME:      return "Home";
    case ECAT_DIN_PROBE1:    return "Probe 1";
    case ECAT_DIN_PROBE2:    return "Probe 2";
    case ECAT_DIN_QUICKSTOP: return "Quick stop";
    case ECAT_DIN_GPIO:      return "Not used";
    default:                 return "Other";
    }
}

/* "IN3, IN4" */
static void pins_text(uint8_t pins, char *t, size_t len)
{
    t[0] = '\0';
    for (int in = 1; in <= ECAT_DIN_COUNT; in++) {
        if (pins & ECAT_DIN_BIT(in)) {
            const size_t n = strlen(t);
            snprintf(t + n, len - n, "%sIN%d", n ? ", " : "", in);
        }
    }
}

/* ---- What the drive is set to ---- */

static bool ask(int k, const ecat_axis_status_t *a)
{
    static EXT_RAM_BSS_ATTR ecat_busview_t bv;
    static EXT_RAM_BSS_ATTR ecat_sdo_job_t job;
    ecat_busview_read(&bv);
    memset(&job, 0, sizeof(job));
    for (uint16_t i = 0; i < bv.bus.n_slaves; i++) {
        if (bv.bus.slave[i].position == a->slave) {
            job.slave = a->slave;
            job.vendor = bv.bus.slave[i].vendor;
            job.product = bv.bus.slave[i].product;
        }
    }
    if (job.slave == 0) {
        return false;
    }
    for (int i = 0; i < ECAT_DIN_COUNT; i++) {
        job.item[job.n++] = (ecat_sdo_item_t){.index = 0x2152, .sub = (uint8_t)(i + 1), .size = 4, .is_signed = true};
    }
    job.item[job.n++] = (ecat_sdo_item_t){.index = 0x6098, .size = 1, .is_signed = true};
    if (!ecat_sdo_submit(&job, &s_v.ticket)) {
        return false;
    }
    s_v.reading = k;
    return true;
}

static void read_poll(void)
{
    if (s_v.reading >= 0) {
        static EXT_RAM_BSS_ATTR ecat_sdo_job_t job;
        const ecat_sdo_state_t st = ecat_sdo_poll(s_v.ticket, &job);
        if (st == ECAT_SDO_BUSY) {
            return;
        }
        drive_card_t *c = &s_v.d[s_v.reading];
        s_v.reading = -1;
        bool ok = st == ECAT_SDO_DONE && job.n == ECAT_DIN_COUNT + 1;
        for (int i = 0; ok && i < job.n; i++) {
            ok = job.item[i].ok;
        }
        if (ok && c->axis[0]) {
            for (int i = 0; i < ECAT_DIN_COUNT; i++) {
                c->fn[i] = job.item[i].value;
            }
            c->home_method = (int)job.item[ECAT_DIN_COUNT].value;
            c->read = true;
            c->shown = -1;
        }
        return;
    }
    if (s_v.asked_at && lv_tick_elaps(s_v.asked_at) < RETRY_MS) {
        return;
    }
    for (int k = 0; k < DRIVES && s_ax.in_op && k < s_ax.n_axes; k++) {
        if (s_v.d[k].axis[0] && !s_v.d[k].read) {
            if (!ask(k, &s_ax.axis[k])) {
                s_v.asked_at = lv_tick_get() | 1u;
            }
            return;
        }
    }
}

/* ---- Update ---- */

static void verdict_show(drive_card_t *c, uint8_t on)
{
    char t[200], p[40];
    uint8_t pins;
    uint32_t color = HMI_CAUTION;
    const uint8_t homing = ecat_din_homing(c->home_method);
    const ecat_din_verdict_t v = ecat_din_check(c->fn, c->home_method, on, c->seen, &pins);
    pins_text(pins, p, sizeof(p));
    switch (v) {
    case ECAT_DIN_NOT_DEFAULT:
        snprintf(t, sizeof(t), "The drive is not at its factory setting on %s.", p);
        break;
    case ECAT_DIN_WRONG:
        color = HMI_CRITICAL;
        snprintf(t, sizeof(t), "Wrong input: %s. Move that wire to IN4 (Limit +)%s IN5 (Limit \xE2\x88\x92)%s", p,
                 homing & ECAT_DIN_BIT(3) ? "," : " or", homing & ECAT_DIN_BIT(3) ? " or IN3 (Home)" : "");
        break;
    case ECAT_DIN_BOTH_ON:
        color = HMI_CRITICAL;
        snprintf(t, sizeof(t), "Both limits are on. With no sensor blocked, they are NC types or a wire is wrong.");
        break;
    case ECAT_DIN_WAITING:
        color = HMI_TEXT_2;
        snprintf(t, sizeof(t), "Servo off, then block each sensor by hand. Not seen yet: %s.", p);
        break;
    default:
        color = HMI_SUCCESS;
        snprintf(t, sizeof(t), "Every sensor is on an input the drive expects.");
        break;
    }
    hmi_set_text(c->verdict, t);
    lv_obj_set_style_text_color(c->verdict, HMI_C(color), 0);
    pins_text(homing, p, sizeof(p));
    if (homing) {
        snprintf(t, sizeof(t), "ORG method %d uses %s", c->home_method, p);
    } else {
        snprintf(t, sizeof(t), "ORG method %d uses no sensor here", c->home_method);
    }
    hmi_set_text(c->method, t);
}

static void card_update(int k)
{
    drive_card_t *c = &s_v.d[k];
    const ecat_axis_status_t *a = s_ax.in_op && k < s_ax.n_axes && s_ax.axis[k].available ? &s_ax.axis[k] : NULL;
    if (strcmp(c->axis, a ? a->name : "") != 0) { /* another drive, or the bus came back: read it again */
        strlcpy(c->axis, a ? a->name : "", sizeof(c->axis));
        c->read = false;
        c->seen = 0;
        c->shown = -1;
        char label[HMI_AXIS_LABEL_LEN];
        hmi_axis_label(a ? a->name : "Drive", label);
        hmi_set_text(c->title, label);
    }
    uint8_t on = 0;
    if (a) {
        hmi_scale_t sc;
        hmi_axis_scale(a->name, a->units_per_rev, &sc);
        char t[32];
        snprintf(t, sizeof(t), "Position %.3f %s", hmi_to_pos(&sc, a->position), sc.pos);
        hmi_set_text(c->pos, t);
        on = c->read && s_ax.bus_ok ? ecat_din_levels(a->digital_inputs, c->fn) : 0;
    } else {
        hmi_set_text(c->pos, "");
    }
    c->seen |= on;
    const int code = on | c->seen << 8 | c->read << 16 | (a != NULL) << 17;
    if (c->shown == code) {
        return;
    }
    c->shown = code;
    /* a signal where homing does not look for one stands out */
    const uint8_t used = ECAT_DIN_BIT(4) | ECAT_DIN_BIT(5) | (c->read ? ecat_din_homing(c->home_method) : 0);
    for (int i = 0; i < ECAT_DIN_COUNT; i++) {
        const uint8_t bit = ECAT_DIN_BIT(i + 1);
        char t[48];
        const int32_t fn = c->read ? c->fn[i] : ecat_din_default(i + 1);
        snprintf(t, sizeof(t), "%s%s", fn_name(fn), fn & 0x80 ? " (NC)" : "");
        hmi_set_text(c->name[i], t);
        hmi_lamp_set(c->lamp[i], on & bit, used & bit ? HMI_SUCCESS : HMI_CRITICAL);
        hmi_set_text(c->state[i], !c->read ? "\xE2\x80\x93" : on & bit ? "On" : c->seen & bit ? "Off, was on" : "Off");
        lv_obj_set_style_text_color(c->state[i], HMI_C(!(c->seen & bit) ? HMI_TEXT_2 : used & bit ? HMI_TEXT : HMI_CRITICAL), 0);
    }
    if (c->read) {
        verdict_show(c, on);
        return;
    }
    hmi_set_text(c->verdict, a ? "Reading the drive" : "The drive does not answer: check its power and the EtherCAT cable.");
    lv_obj_set_style_text_color(c->verdict, HMI_C(a ? HMI_TEXT_2 : HMI_CRITICAL), 0);
    hmi_set_text(c->method, "");
}

static void update(void)
{
    ecat_axes_read(&s_ax);
    read_poll();
    for (int k = 0; k < DRIVES; k++) {
        card_update(k);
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
    if (s_v.poll) {
        lv_timer_delete(s_v.poll);
    }
    memset(&s_v, 0, sizeof(s_v));
}

/* ---- View ---- */

static void card_create(lv_obj_t *root, drive_card_t *c)
{
    lv_obj_t *card = hmi_card(root, HMI_S(10), HMI_S(10), 0);
    lv_obj_set_width(card, 0);
    lv_obj_set_flex_grow(card, 1);
    lv_obj_set_height(card, LV_PCT(100));
    lv_obj_t *head = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(head, LV_PCT(100));
    lv_obj_set_style_pad_hor(head, HMI_S(8), 0);
    lv_obj_set_style_pad_bottom(head, HMI_S(6), 0);
    lv_obj_set_flex_align(head, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    c->title = hmi_label(head, "Drive", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
    c->pos = hmi_label(head, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    for (int i = 0; i < ECAT_DIN_COUNT; i++) {
        lv_obj_t *row = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(10));
        lv_obj_set_size(row, LV_PCT(100), ROW_H);
        lv_obj_set_style_pad_hor(row, HMI_S(8), 0);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        hmi_divider_top(row);
        c->lamp[i] = hmi_lamp(row);
        char t[8];
        snprintf(t, sizeof(t), "IN%d", i + 1);
        lv_obj_t *pin = hmi_label(row, t, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
        lv_obj_set_width(pin, HMI_S(40));
        c->name[i] = hmi_label(row, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        const int fn = ecat_din_default(i + 1);
        hmi_label(row, fn == ECAT_DIN_LIMIT_POS ? "position goes up" : fn == ECAT_DIN_LIMIT_NEG ? "position goes down" : "",
                  HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        hmi_spacer(row);
        c->state[i] = hmi_label(row, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT_2);
    }
    lv_obj_t *foot = hmi_box(card, LV_FLEX_FLOW_COLUMN, HMI_S(4));
    lv_obj_set_width(foot, LV_PCT(100));
    lv_obj_set_style_pad_hor(foot, HMI_S(8), 0);
    lv_obj_set_style_pad_top(foot, HMI_S(8), 0);
    hmi_divider_top(foot);
    c->verdict = hmi_label(foot, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT_2);
    lv_obj_set_width(c->verdict, LV_PCT(100));
    lv_label_set_long_mode(c->verdict, LV_LABEL_LONG_MODE_WRAP);
    c->method = hmi_label(foot, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    c->shown = -1;
}

lv_obj_t *hmi_io_drives_create(lv_obj_t *parent)
{
    memset(&s_v, 0, sizeof(s_v));
    s_v.reading = -1;
    s_v.root = hmi_box(parent, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(s_v.root, LV_PCT(100));
    lv_obj_set_flex_grow(s_v.root, 1);
    lv_obj_add_event_cb(s_v.root, deleted_cb, LV_EVENT_DELETE, NULL);
    for (int k = 0; k < DRIVES; k++) {
        card_create(s_v.root, &s_v.d[k]);
    }
    update();
    s_v.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
    return s_v.root;
}
