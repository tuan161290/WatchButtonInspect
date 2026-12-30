/*
 * Settings > Results and USB (components/result; user, 2026-12-04). Left: save the results to the USB flash
 * disk, QR code required, the scanner's baud rate and the code it sent last. Right: the disk (state,
 * free space, results waiting, Eject), the clock and the counter. Everything is stored at once.
 * Under them the history in the machine's flash (user, 2026-12-15): how many watches, from when to when,
 * how full, and Copy new / Copy all to the flash disk, folder HISTORY. On a board with a memory card slot a row
 * for the card above it: saving on or off, state, Copy to USB (folder RESULTS) and Eject (user, 2026-12-28).
 */

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "machine_clock.h"
#include "result.h"

#define POLL_MS 250
#define NONE    "\xE2\x80\x94"
#define BTN_W   HMI_S(96)
#define ROW_H   (s_st.card_fitted ? HMI_S(54) : HMI_S(62)) /* one row more with a memory card */

static EXT_RAM_BSS_ATTR result_status_t s_st;
static result_cfg_t s_cfg;

static struct {
    lv_obj_t *save, *need;
    lv_obj_t *baud, *qr;
    lv_obj_t *tag, *disk, *wait;
    lv_obj_t *clock, *count, *count_sub;
    lv_obj_t *hist, *hist_sub, *copy_new, *copy_all;
    lv_obj_t *card_save, *card_sub, *card_tag, *card_copy, *card_eject; /* NULL without a slot */
    lv_timer_t *poll;
} s_p;

static const uint32_t s_bauds[] = {4800, 9600, 19200, 38400, 57600, 115200};
#define N_BAUDS ((int)(sizeof(s_bauds) / sizeof(s_bauds[0])))
static const char s_baud_opts[] = "4800\n9600\n19200\n38400\n57600\n115200";

static void update(void);

/* ---- Actions ---- */

static void switch_cb(lv_event_t *e)
{
    const bool need = lv_event_get_user_data(e) != NULL;
    result_cfg_get(&s_cfg);
    bool *v = need ? &s_cfg.need_qr : &s_cfg.save_usb;
    *v = !*v;
    (void)result_cfg_set(&s_cfg);
    update();
}

static void card_switch_cb(lv_event_t *e)
{
    (void)e;
    result_cfg_get(&s_cfg);
    s_cfg.save_card = !s_cfg.save_card;
    (void)result_cfg_set(&s_cfg);
    update();
}

static void card_copy_cb(lv_event_t *e)
{
    (void)e;
    result_copy_card();
}

static void card_eject_cb(lv_event_t *e)
{
    (void)e;
    result_card_eject();
}

static void baud_done_cb(int index, void *user)
{
    (void)user;
    if (index >= 0 && index < N_BAUDS) {
        result_cfg_get(&s_cfg);
        s_cfg.baud = s_bauds[index];
        (void)result_cfg_set(&s_cfg);
    }
}

static void baud_cb(lv_event_t *e)
{
    (void)e;
    int sel = 1;
    for (int i = 0; i < N_BAUDS; i++) {
        sel = s_bauds[i] == s_cfg.baud ? i : sel;
    }
    hmi_choice("Scanner baud rate", s_baud_opts, sel, baud_done_cb, NULL);
}

static void clear_cb(lv_event_t *e)
{
    (void)e;
    result_qr_set("");
    update();
}

static void eject_cb(lv_event_t *e)
{
    (void)e;
    result_eject();
}

static void clock_cb(lv_event_t *e)
{
    (void)e;
    hmi_clock_ask();
}

static void reset_confirm_cb(bool ok, void *user)
{
    (void)user;
    if (ok) {
        result_counter_reset();
    }
}

static void copy_cb(lv_event_t *e)
{
    result_copy(lv_event_get_user_data(e) != NULL);
}

static void reset_cb(lv_event_t *e)
{
    (void)e;
    hmi_confirm("Reset the counter?", "Total, OK and NG go back to 0. The files on the USB disk stay as they are.",
                "Clear", true, reset_confirm_cb, NULL);
}

/* ---- Layout ---- */

static lv_obj_t *row(lv_obj_t *card, bool divider)
{
    lv_obj_t *r = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_size(r, LV_PCT(100), ROW_H);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    if (divider) {
        hmi_divider_top(r);
    }
    return r;
}

/* Name with a small line under it, filling the row. @return the small line (or `name`'s label in *big) */
static lv_obj_t *two_lines(lv_obj_t *r, const char *name, const char *sub, lv_obj_t **big)
{
    lv_obj_t *c = hmi_box(r, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(c, 0);
    lv_obj_set_flex_grow(c, 1);
    lv_obj_t *n = hmi_label(c, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_t *s = hmi_label(c, sub, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s, LV_PCT(100));
    lv_label_set_long_mode(s, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(s, lv_font_get_line_height(hmi_font(HMI_FS_CAPTION, HMI_REGULAR)));
    if (big) {
        *big = n;
    }
    return s;
}

static lv_obj_t *button_ud(lv_obj_t *r, const char *text, lv_event_cb_t cb, void *user)
{
    lv_obj_t *b = hmi_control(r, BTN_W, HMI_HDR_BTN_H + HMI_S(2));
    lv_obj_t *l = hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
    return l;
}

static lv_obj_t *button(lv_obj_t *r, const char *text, lv_event_cb_t cb)
{
    return button_ud(r, text, cb, NULL);
}

/* A Copy button: dimmed and not tappable without a disk or while a copy runs */
static void copy_enable(lv_obj_t *label, bool on)
{
    lv_obj_t *b = lv_obj_get_parent(label);
    if (lv_obj_is_clickable(b) == on) {
        return;
    }
    lv_obj_set_clickable(b, on);
    lv_obj_set_style_opa(b, on ? LV_OPA_COVER : LV_OPA_40, 0);
}

/* "15/12/2026", or a dash without a date */
static void day_text(const struct tm *tm, char *t, size_t n)
{
    if (tm->tm_year == 0) {
        snprintf(t, n, NONE);
    } else {
        snprintf(t, n, "%02d/%02d/%04d", tm->tm_mday, tm->tm_mon + 1, tm->tm_year + 1900);
    }
}

static void history_update(void)
{
    char t[240], a[40], b[40];
    if (!s_st.hist_ok) {
        hmi_set_text(s_p.hist, "History on this machine");
        hmi_set_text(s_p.hist_sub, "Not available: the firmware was flashed without its partition table");
        copy_enable(s_p.copy_new, false);
        copy_enable(s_p.copy_all, false);
        return;
    }
    snprintf(t, sizeof(t), "History on this machine: %lu phones", (unsigned long)s_st.hist_count);
    hmi_set_text(s_p.hist, t);
    uint32_t color = HMI_TEXT_2;
    const uint8_t copy = s_st.copy_card ? RESULT_COPY_IDLE : s_st.copy; /* the card's copy is shown in its row */
    if (copy == RESULT_COPY_RUNNING) {
        snprintf(t, sizeof(t), "Copying to the USB disk: %lu of %lu phones...", (unsigned long)s_st.copy_done,
                 (unsigned long)s_st.copy_total);
        color = HMI_ACCENT;
    } else if (copy == RESULT_COPY_FAILED) {
        snprintf(t, sizeof(t), "Copy failed after %lu phones: %s", (unsigned long)s_st.copy_done, s_st.copy_why);
        color = HMI_CRITICAL;
    } else if (copy == RESULT_COPY_DONE && s_st.disk == RESULT_DISK_OK) {
        snprintf(t, sizeof(t), "Copied %lu phones to the folder HISTORY. Eject the disk, then pull it out.",
                 (unsigned long)s_st.copy_done);
        color = HMI_SUCCESS;
    } else {
        day_text(&s_st.hist_first, a, sizeof(a));
        day_text(&s_st.hist_last, b, sizeof(b));
        snprintf(t, sizeof(t), "%s to %s · %u %% used · %lu not copied%s", a, b,
                 s_st.hist_used_pct, (unsigned long)s_st.hist_new, s_st.hist_full ? " · FULL" : "");
        color = s_st.hist_full ? HMI_CRITICAL : HMI_TEXT_2;
    }
    hmi_set_text(s_p.hist_sub, t);
    lv_obj_set_style_text_color(s_p.hist_sub, HMI_C(color), 0);
    const bool can = s_st.disk == RESULT_DISK_OK && s_st.copy != RESULT_COPY_RUNNING;
    copy_enable(s_p.copy_new, can && s_st.hist_new > 0);
    copy_enable(s_p.copy_all, can && s_st.hist_count > 0);
}

static void card_update(void)
{
    if (s_p.card_sub == NULL) {
        return;
    }
    char t[200];
    const bool ok = s_st.card == RESULT_DISK_OK, running = s_st.copy == RESULT_COPY_RUNNING;
    hmi_switch_set(s_p.card_save, s_cfg.save_card);
    if (ok && s_st.card_error) {
        hmi_tag_set(s_p.card_tag, s_st.card_full ? "Full" : "Write error", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (ok) {
        hmi_tag_set(s_p.card_tag, "Ready", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (s_st.card == RESULT_DISK_BAD) {
        hmi_tag_set(s_p.card_tag, "Not FAT32", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (s_st.card == RESULT_DISK_EJECTED) {
        hmi_tag_set(s_p.card_tag, "Ejected", HMI_SUBTLE, HMI_TEXT_2);
    } else {
        hmi_tag_set(s_p.card_tag, "No card", s_cfg.save_card ? HMI_CAUTION_BG : HMI_SUBTLE,
                    s_cfg.save_card ? HMI_CAUTION : HMI_TEXT_2);
    }

    char wait[48] = "";
    if (s_cfg.save_card && s_st.card_waiting > 0) {
        snprintf(wait, sizeof(wait), " · %lu phones wait", (unsigned long)s_st.card_waiting);
    }
    uint32_t color = HMI_TEXT_2;
    if (s_st.copy_card && running) {
        snprintf(t, sizeof(t), "Copying to the USB disk: %lu of %lu files...", (unsigned long)s_st.copy_done,
                 (unsigned long)s_st.copy_total);
        color = HMI_ACCENT;
    } else if (s_st.copy_card && s_st.copy == RESULT_COPY_FAILED) {
        snprintf(t, sizeof(t), "%s", s_st.copy_why);
        color = HMI_CRITICAL;
    } else if (s_st.copy_card && s_st.copy == RESULT_COPY_DONE && s_st.disk == RESULT_DISK_OK) {
        snprintf(t, sizeof(t), "On the USB disk, folder RESULTS: %lu new of %lu files", (unsigned long)s_st.copy_written,
                 (unsigned long)s_st.copy_total);
        color = HMI_SUCCESS;
    } else if (ok && !s_st.card_error) {
        snprintf(t, sizeof(t), "%.1f of %.1f GB free%s%s", s_st.card_free_mb / 1024.0, s_st.card_total_mb / 1024.0,
                 wait[0] ? wait : s_st.card_file[0] ? " · " : "", wait[0] ? "" : s_st.card_file);
    } else {
        snprintf(t, sizeof(t), "%s%s",
                 ok && s_st.card_full                ? "Put in another card"
                 : ok                                ? "Tried again; write protected?"
                 : s_st.card == RESULT_DISK_EJECTED  ? "It can be taken out"
                                                     : "Put in a FAT32 card", wait);
    }
    hmi_set_text(s_p.card_sub, t);
    lv_obj_set_style_text_color(s_p.card_sub, HMI_C(color), 0);
    copy_enable(s_p.card_copy, ok && s_st.disk == RESULT_DISK_OK && !running);
    copy_enable(s_p.card_eject, ok && !running);
}

static lv_obj_t *switch_row(lv_obj_t *card, const char *name, const char *sub, bool need)
{
    lv_obj_t *r = row(card, need);
    two_lines(r, name, sub, NULL);
    lv_obj_set_clickable(r, true);
    lv_obj_add_event_cb(r, switch_cb, LV_EVENT_CLICKED, need ? (void *)1 : NULL);
    return hmi_switch(r, false);
}

static lv_obj_t *half(lv_obj_t *body)
{
    lv_obj_t *c = hmi_card(body, HMI_S(4), HMI_S(16), 0);
    lv_obj_set_size(c, 0, LV_PCT(100));
    lv_obj_set_flex_grow(c, 1);
    return c;
}

/* ---- Update ---- */

static void update(void)
{
    char t[120];
    result_status(&s_st);
    result_cfg_get(&s_cfg);
    hmi_switch_set(s_p.save, s_cfg.save_usb);
    hmi_switch_set(s_p.need, s_cfg.need_qr);
    snprintf(t, sizeof(t), "%lu", (unsigned long)s_cfg.baud);
    hmi_set_text(s_p.baud, t);
    hmi_set_text(s_p.qr, s_st.qr[0] ? s_st.qr : "None scanned");

    if (s_st.disk == RESULT_DISK_OK && s_st.write_error) {
        hmi_tag_set(s_p.tag, "Write error", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (s_st.disk == RESULT_DISK_OK) {
        hmi_tag_set(s_p.tag, "Ready", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (s_st.disk == RESULT_DISK_BAD) {
        hmi_tag_set(s_p.tag, "Not FAT32", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (s_st.disk == RESULT_DISK_EJECTED) {
        hmi_tag_set(s_p.tag, "Ejected", HMI_SUBTLE, HMI_TEXT_2);
    } else {
        hmi_tag_set(s_p.tag, "No disk", s_cfg.save_usb ? HMI_CAUTION_BG : HMI_SUBTLE, s_cfg.save_usb ? HMI_CAUTION : HMI_TEXT_2);
    }
    if (s_st.disk == RESULT_DISK_OK) {
        snprintf(t, sizeof(t), "%.1f of %.1f GB free", s_st.free_mb / 1024.0, s_st.total_mb / 1024.0);
    } else {
        snprintf(t, sizeof(t), "%s", s_st.disk == RESULT_DISK_EJECTED ? "It can be pulled out" : "Plug in a FAT32 disk");
    }
    hmi_set_text(s_p.disk, t);
    if (s_st.waiting || s_st.lost) {
        snprintf(t, sizeof(t), "%lu waiting, %lu lost", (unsigned long)s_st.waiting, (unsigned long)s_st.lost);
    } else {
        snprintf(t, sizeof(t), "%s", s_st.file[0] ? s_st.file : "Nothing written yet");
    }
    hmi_set_text(s_p.wait, t);
    lv_obj_set_style_text_color(s_p.wait, HMI_C(s_st.waiting || s_st.lost ? HMI_CRITICAL : HMI_TEXT_2), 0);

    if (machine_clock_valid()) {
        const time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(t, sizeof(t), "%d/%m/%Y %H:%M:%S", &tm);
        hmi_set_text(s_p.clock, t);
    } else {
        hmi_set_text(s_p.clock, "Not set");
    }
    snprintf(t, sizeof(t), "Counter %lu", (unsigned long)s_st.total);
    hmi_set_text(s_p.count, t);
    snprintf(t, sizeof(t), "OK %lu \xC2\xB7 NG %lu", (unsigned long)s_st.ok, (unsigned long)s_st.ng);
    hmi_set_text(s_p.count_sub, t);
    history_update();
    card_update();
}

static void poll_cb(lv_timer_t *t)
{
    (void)t;
    update();
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_p.poll) {
        lv_timer_delete(s_p.poll);
    }
    memset(&s_p, 0, sizeof(s_p));
}

void hmi_result_create(lv_obj_t *root, lv_obj_t *head)
{
    (void)head;
    result_status(&s_st); /* card_fitted: ROW_H */
    lv_obj_t *page = hmi_box(root, LV_FLEX_FLOW_COLUMN, HMI_S(12));
    lv_obj_set_width(page, LV_PCT(100));
    lv_obj_set_flex_grow(page, 1);
    lv_obj_add_event_cb(page, deleted_cb, LV_EVENT_DELETE, NULL);
    lv_obj_t *body = hmi_box(page, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(body, LV_PCT(100));
    lv_obj_set_flex_grow(body, 1);

    lv_obj_t *c = half(body);
    s_p.save = switch_row(c, "Save to USB", "One Excel file per day, model", false);
    s_p.need = switch_row(c, "QR code required", "No cycle without a code", true);
    lv_obj_t *r = row(c, true);
    two_lines(r, "Scanner", "Baud, 8N1, LF", NULL);
    s_p.baud = button(r, "", baud_cb);
    r = row(c, true);
    s_p.qr = two_lines(r, "QR code", "", NULL);
    button(r, "Clear", clear_cb);

    c = half(body);
    r = row(c, false);
    two_lines(r, "USB", "", NULL);
    s_p.disk = lv_obj_get_child(lv_obj_get_child(r, 0), 1);
    s_p.tag = hmi_tag(r, false);
    r = row(c, true);
    s_p.wait = two_lines(r, "Last file", "", NULL);
    button(r, "Eject", eject_cb);
    r = row(c, true);
    s_p.clock = two_lines(r, "Date and time", "", NULL);
    button(r, "Set", clock_cb);
    r = row(c, true);
    s_p.count_sub = two_lines(r, "", "", &s_p.count);
    button(r, "Clear", reset_cb);

    /* The memory card and the history in flash, across the page */
    c = hmi_card(page, HMI_S(4), HMI_S(16), 0);
    lv_obj_set_width(c, LV_PCT(100));
    if (s_st.card_fitted) {
        r = row(c, false);
        s_p.card_sub = two_lines(r, "Save to memory card", "", NULL);
        lv_obj_set_clickable(r, true);
        lv_obj_add_event_cb(r, card_switch_cb, LV_EVENT_CLICKED, NULL);
        s_p.card_tag = hmi_tag(r, false);
        s_p.card_save = hmi_switch(r, false);
        s_p.card_copy = button(r, "Copy to USB", card_copy_cb);
        lv_obj_set_width(lv_obj_get_parent(s_p.card_copy), HMI_S(118));
        s_p.card_eject = button(r, "Eject", card_eject_cb);
    }
    r = row(c, s_st.card_fitted);
    s_p.hist_sub = two_lines(r, "", "", &s_p.hist);
    lv_obj_set_style_text_font(s_p.hist, hmi_font(HMI_FS_TEXT, HMI_SEMIBOLD), 0);
    s_p.copy_new = button_ud(r, "Copy new", copy_cb, NULL);
    s_p.copy_all = button_ud(r, "Copy all", copy_cb, (void *)1);

    update();
    s_p.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
