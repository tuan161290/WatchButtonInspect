/*
 * Results page (v3, user 2026-12-08): the last watches since power on, newest first, from the
 * history of result.h (RESULT_HIST_MAX of them, RAM only; the USB disk keeps everything).
 *
 * - SelectorBar All / OK / NG with how many of each the history holds. The arrows page through
 *   the list ROWS at a time: no scrolling, so a glove works too.
 * - A row: result, time, QR code, where it was NG, tact time and the counter after it.
 * - A tap on a row: that watch in a dialog, every point with its method (user, 2026-12-08, the
 *   customer's method): Click with A, B and (A - B) / A, Linear with its peak and travel; what made a
 *   point NG red. Newer / Older go along the list as filtered.
 * The list follows new watches: it is read again whenever result_hist_seq() changes.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "machine_clock.h"
#include "result.h"

#define NONE    "\xE2\x80\x94"
#define ROWS    8
#define ROW_H   HMI_S(40)
#define HEAD_H  HMI_S(32)
#define POLL_MS 500

/* Columns of the list, px; the QR code takes the rest */
#define COL_RES  HMI_S(70)
#define COL_TIME HMI_S(104) /* "12-08 11:20" fits */
#define COL_NG   HMI_S(156)
#define COL_TACT HMI_S(72)
#define COL_NO   HMI_S(70)
#define COL_GAP  HMI_S(12)

/* Columns of the dialog */
#define DT_NAME  HMI_S(144) /* "10 · FUNCTION" fits */
#define DT_NAME_PX HMI_S(15)
#define DT_RES   HMI_S(100) /* "Measured" fits */
#define DT_MODE  HMI_S(60)
#define DT_ROW_H HMI_S(36)

enum { F_ALL, F_OK, F_NG, F_COUNT };

typedef struct {
    lv_obj_t *obj, *badge, *time, *qr, *ng, *tact, *no;
} row_t;

static EXT_RAM_BSS_ATTR struct {
    lv_obj_t *root, *bar, *range, *up, *down, *card, *empty, *empty_title, *empty_text;
    row_t row[ROWS];
    lv_timer_t *poll;
    uint32_t seq;                     /* history read at this seq */
    int filter;
    int first;                        /* list position of the top row */
    int n;                            /* watches listed */
    uint32_t list[RESULT_HIST_MAX];   /* seq of each, newest first */
    int count[F_COUNT];
    /* Dialog */
    lv_obj_t *ov, *dt_title, *dt_badge, *dt_line, *dt_qr, *dt_table, *dt_newer, *dt_older;
    uint32_t dt_seq;
} s_h;

static EXT_RAM_BSS_ATTR result_rec_t s_rec;
static EXT_RAM_BSS_ATTR inspect_recipe_t s_rcp;

/* ---- Text ---- */

static void add(char *t, size_t len, size_t *n, const char *fmt, ...)
{
    if (*n + 1 >= len) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int k = vsnprintf(t + *n, len - *n, fmt, ap);
    va_end(ap);
    *n = k < 0 ? *n : *n + (size_t)k >= len ? len - 1 : *n + (size_t)k;
}

/* The settings of point `no` of a record, NULL when its recipe is not the active one */
static const inspect_point_t *rec_point(const result_rec_t *r, int no)
{
    return strcmp(r->model, s_rcp.name) == 0 && no >= 1 && no <= s_rcp.n_points ? &s_rcp.pt[no - 1] : NULL;
}

/* An NG click point: was it Max Force (A), the Click Rate, or both? The history has no limits, so this
 * goes by the recipe as it is now; when that explains nothing (another recipe, limits changed since), the
 * rate. */
static void ng_why(const result_rec_t *r, const result_pt_t *p, bool *force, bool *rate)
{
    const inspect_point_t *q = rec_point(r, p->no);
    *force = q && ((q->press.force_min_gf > 0.0f && p->a_gf < q->press.force_min_gf) ||
                   (q->press.force_max_gf > 0.0f && p->a_gf > q->press.force_max_gf));
    *rate = (q && p->click && !inspect_press_rate_ok(&q->press, p->pct)) || !*force;
}

/* Where a phone was NG: "P1 291 gf", "P1 click 29.6 %", "P1 no click", "P2 not touched", "P2 limit"; points
 * joined with ", " */
static void ng_text(const result_rec_t *r, char *t, size_t len)
{
    size_t n = 0;
    t[0] = '\0';
    for (int i = 0; i < r->n; i++) {
        const result_pt_t *p = &r->pt[i];
        if (p->verdict != INSPECT_V_NG) {
            continue;
        }
        add(t, len, &n, "%sP%u", n ? ", " : "", p->no);
        if (p->no_contact) {
            add(t, len, &n, " not touched");
        } else if (p->limit_hit) {
            add(t, len, &n, " limit");
        } else if (p->mode == INSPECT_MODE_CLICK && !p->click) {
            add(t, len, &n, " no click");
        } else if (p->mode == INSPECT_MODE_CLICK) {
            bool force, rate;
            ng_why(r, p, &force, &rate);
            if (force) {
                add(t, len, &n, " %.1f gf", (double)p->a_gf);
            }
            if (rate) {
                add(t, len, &n, " click %.1f %%", (double)p->pct);
            }
        }
    }
}

/* Today's watches with the time only, older ones with the date; `full` always both */
static void time_text(const struct tm *tm, bool full, char *t, size_t len)
{
    if (tm->tm_year == 0) {
        snprintf(t, len, full ? "No date (clock not set)" : NONE);
        return;
    }
    bool today = false;
    if (!full && machine_clock_valid()) {
        const time_t now = time(NULL);
        struct tm n;
        localtime_r(&now, &n);
        today = n.tm_year == tm->tm_year && n.tm_mon == tm->tm_mon && n.tm_mday == tm->tm_mday;
    }
    strftime(t, len, full ? "%d/%m/%Y %H:%M:%S" : today ? "%H:%M:%S" : "%d/%m %H:%M", tm);
}

static void verdict_badge(lv_obj_t *b, uint8_t v)
{
    if (v == INSPECT_V_OK) {
        hmi_tag_set(b, "OK", HMI_SUCCESS_BG, HMI_SUCCESS);
    } else if (v == INSPECT_V_NG) {
        hmi_tag_set(b, "NG", HMI_CRITICAL, HMI_WHITE);
    } else { /* every point Linear: the customer judges */
        hmi_tag_set(b, "Measured", HMI_SUBTLE, HMI_TEXT);
    }
}

static void gf_text(char *t, size_t n, float v)
{
    snprintf(t, n, v < 99.95f && v > -99.95f ? "%.1f" : "%.0f", (double)v);
}

/* ---- History ---- */

static bool rec_get(uint32_t seq, result_rec_t *out)
{
    const uint32_t now = result_hist_seq();
    return seq > 0 && seq <= now && result_hist_get(now - seq, out) && out->seq == seq;
}

static bool match(int f, uint8_t v)
{
    return f == F_ALL || (f == F_OK && v == INSPECT_V_OK) || (f == F_NG && v == INSPECT_V_NG);
}

/* Position of `seq` in the list, -1 not in it */
static int list_pos(uint32_t seq)
{
    for (int i = 0; i < s_h.n; i++) {
        if (s_h.list[i] == seq) {
            return i;
        }
    }
    return -1;
}

static void reload(void)
{
    s_h.seq = result_hist_seq();
    memset(s_h.count, 0, sizeof(s_h.count));
    s_h.n = 0;
    for (uint32_t i = 0; i < RESULT_HIST_MAX && result_hist_get(i, &s_rec); i++) {
        s_h.count[F_ALL]++;
        s_h.count[F_OK] += s_rec.verdict == INSPECT_V_OK;
        s_h.count[F_NG] += s_rec.verdict == INSPECT_V_NG;
        if (match(s_h.filter, s_rec.verdict)) {
            s_h.list[s_h.n++] = s_rec.seq;
        }
    }
    if (s_h.first >= s_h.n) {
        s_h.first = s_h.n > 0 ? (s_h.n - 1) / ROWS * ROWS : 0;
    }
}

/* ---- List ---- */

/* A button with an icon (and a label): greyed out and not taking a tap when off */
static void pager_set(lv_obj_t *b, bool on)
{
    lv_obj_set_state(b, LV_STATE_DISABLED, !on);
    hmi_icon_set_color(lv_obj_get_child(b, 0), on ? HMI_TEXT : HMI_TEXT_OFF);
    lv_obj_t *label = lv_obj_get_child(b, 1);
    if (label) {
        lv_obj_set_style_text_color(label, HMI_C(on ? HMI_TEXT : HMI_TEXT_OFF), 0);
    }
}

static void show(void)
{
    static const char *const names[F_COUNT] = {"All", "OK", "NG"};
    char t[160];
    inspect_recipe_get(&s_rcp); /* the limits, for ng_text() */
    for (int f = 0; f < F_COUNT; f++) {
        snprintf(t, sizeof(t), "%s %d", names[f], s_h.count[f]);
        hmi_selector_bar_set_text(s_h.bar, f, t);
    }
    if (s_h.n > 0) {
        const int last = s_h.first + ROWS < s_h.n ? s_h.first + ROWS : s_h.n;
        snprintf(t, sizeof(t), "%d\xE2\x80\x93%d / %d", s_h.first + 1, last, s_h.n);
    } else {
        t[0] = '\0';
    }
    hmi_set_text(s_h.range, t);
    pager_set(s_h.up, s_h.first > 0);
    pager_set(s_h.down, s_h.first + ROWS < s_h.n);

    for (int k = 0; k < ROWS; k++) {
        row_t *w = &s_h.row[k];
        const int j = s_h.first + k;
        const bool on = j < s_h.n && rec_get(s_h.list[j], &s_rec);
        lv_obj_set_hidden(w->obj, !on);
        if (!on) {
            continue;
        }
        verdict_badge(w->badge, s_rec.verdict);
        time_text(&s_rec.local, false, t, sizeof(t));
        hmi_set_text(w->time, t);
        hmi_set_text(w->qr, s_rec.qr[0] ? s_rec.qr : NONE);
        ng_text(&s_rec, t, sizeof(t));
        hmi_set_text(w->ng, t);
        snprintf(t, sizeof(t), "%.1f s", s_rec.tact_ms / 1000.0);
        hmi_set_text(w->tact, t);
        snprintf(t, sizeof(t), "%" PRIu32, s_rec.counter);
        hmi_set_text(w->no, t);
    }

    const bool empty = s_h.n == 0;
    hmi_show(s_h.empty, empty);
    if (empty) {
        if (s_h.count[F_ALL] == 0) {
            hmi_set_text(s_h.empty_title, "No phone measured since start-up");
        } else {
            snprintf(t, sizeof(t), "No %s phone among the last %d", names[s_h.filter], s_h.count[F_ALL]);
            hmi_set_text(s_h.empty_title, t);
        }
    }
}

static void filter_cb(lv_event_t *e)
{
    s_h.filter = (int)lv_obj_get_index(lv_event_get_current_target_obj(e));
    s_h.first = 0;
    reload();
    show();
}

static void page_cb(lv_event_t *e)
{
    const int dir = (int)(intptr_t)lv_event_get_user_data(e);
    const int first = s_h.first + dir * ROWS;
    if (first >= 0 && first < s_h.n) {
        s_h.first = first;
        show();
    }
}

static lv_obj_t *pager_button(lv_obj_t *parent, hmi_icon_t icon, int dir)
{
    lv_obj_t *b = hmi_control(parent, HMI_S(46), HMI_S(40));
    hmi_icon(b, icon, HMI_S(16), HMI_TEXT);
    lv_obj_add_event_cb(b, page_cb, LV_EVENT_CLICKED, (void *)(intptr_t)dir);
    return b;
}

/* A cell of a row: fixed width (0: the rest), one line cut with dots */
static lv_obj_t *cell(lv_obj_t *row, int32_t w, const char *text, int px, hmi_weight_t weight, uint32_t color,
                      bool right)
{
    lv_obj_t *l = hmi_label(row, text, px, weight, color);
    lv_obj_set_width(l, w);
    if (w == 0) {
        lv_obj_set_flex_grow(l, 1);
    }
    lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_height(l, lv_font_get_line_height(hmi_font(px, weight)));
    if (right) {
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
    }
    return l;
}

static lv_obj_t *list_row(lv_obj_t *card, int32_t h)
{
    lv_obj_t *r = hmi_box(card, LV_FLEX_FLOW_ROW, COL_GAP);
    lv_obj_set_size(r, LV_PCT(100), h);
    lv_obj_set_style_pad_hor(r, HMI_S(16), 0);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_side(r, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_width(r, 1, 0);
    lv_obj_set_style_border_color(r, HMI_C(HMI_SUBTLE), 0);
    return r;
}

static void dt_open(uint32_t seq);

static void row_cb(lv_event_t *e)
{
    const int j = s_h.first + (int)(intptr_t)lv_event_get_user_data(e);
    if (j < s_h.n) {
        dt_open(s_h.list[j]);
    }
}

/* ---- Dialog: one watch ---- */

static void dt_close(void)
{
    if (s_h.ov) {
        lv_obj_delete(s_h.ov);
        s_h.ov = NULL;
    }
}

static void dt_close_cb(lv_event_t *e)
{
    (void)e;
    dt_close();
}

/* Newer / Older: is there one along the list (it moves when a watch is added) */
static void dt_nav(void)
{
    const int pos = list_pos(s_h.dt_seq);
    pager_set(s_h.dt_newer, pos > 0);
    pager_set(s_h.dt_older, pos >= 0 && pos + 1 < s_h.n);
}

static const char *point_name(const result_rec_t *r, int no)
{
    const inspect_point_t *p = rec_point(r, no);
    return p ? p->name : "";
}

/* "5 · VOL-DOWN": the points of a phone are named "VOL-DOWN 5", the number once is enough */
static void point_text(const result_rec_t *r, int no, char *t, size_t n)
{
    const char *name = point_name(r, no);
    char tail[8];
    const int m = snprintf(tail, sizeof(tail), " %d", no);
    int len = (int)strlen(name);
    if (len > m && strcmp(name + len - m, tail) == 0) {
        len -= m;
    }
    snprintf(t, n, len > 0 ? "%d · %.*s" : "%d", no, len, name);
}

/* A value of the dialog table, centred: red on light red for what made the point NG, green for an OK
 * click; grey for a dash */
static void dt_cell(lv_obj_t *r, const char *text, bool bad, bool good)
{
    const bool none = strcmp(text, NONE) == 0;
    lv_obj_t *c = cell(r, 0, text, HMI_FS_TEXT, bad || good ? HMI_SEMIBOLD : HMI_REGULAR,
                       bad ? HMI_CRITICAL : good ? HMI_SUCCESS : none ? HMI_TEXT_3 : HMI_TEXT, false);
    lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_height(c, HMI_S(26));
    lv_obj_set_style_pad_top(c, HMI_S(3), 0);
    if (bad) {
        lv_obj_set_style_bg_color(c, HMI_C(HMI_CRITICAL_BG), 0);
        lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(c, HMI_S(4), 0);
    }
}

static void dt_fill(void)
{
    if (!rec_get(s_h.dt_seq, &s_rec)) {
        dt_close(); /* dropped out of the history */
        return;
    }
    char t[200];
    snprintf(t, sizeof(t), "Phone %" PRIu32, s_rec.counter);
    hmi_set_text(s_h.dt_title, t);
    verdict_badge(s_h.dt_badge, s_rec.verdict);
    time_text(&s_rec.local, true, t, sizeof(t));
    size_t n = strlen(t);
    add(t, sizeof(t), &n, " · %s · Tact %.1f s", s_rec.model, s_rec.tact_ms / 1000.0);
    hmi_set_text(s_h.dt_line, t);
    snprintf(t, sizeof(t), s_rec.qr[0] ? "QR %s" : "No QR code", s_rec.qr);
    hmi_set_text(s_h.dt_qr, t);

    /* The table: a header, then a row per point with its method; Click gives A, B and (A - B) / A, both
     * the peak and the travel past the contact */
    lv_obj_clean(s_h.dt_table);
    lv_obj_t *h = list_row(s_h.dt_table, HMI_S(28));
    lv_obj_set_style_pad_hor(h, HMI_S(4), 0);
    lv_obj_set_style_pad_column(h, HMI_S(4), 0);
    lv_obj_set_style_border_color(h, HMI_C(HMI_STROKE), 0);
    cell(h, DT_NAME, "Point", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, DT_RES, "Result", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, DT_MODE, "Method", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    /* "Click Rate": (A - B) / A, named as on Home (user, 2026-12-15) */
    static const char *const heads[] = {"A, gf", "B, gf", "Click Rate", "Peak, gf", "Depth"};
    for (size_t k = 0; k < sizeof(heads) / sizeof(heads[0]); k++) {
        lv_obj_t *c = cell(h, 0, heads[k], HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
        lv_obj_set_style_text_align(c, LV_TEXT_ALIGN_CENTER, 0);
    }

    for (int i = 0; i < s_rec.n; i++) {
        const result_pt_t *p = &s_rec.pt[i];
        lv_obj_t *r = list_row(s_h.dt_table, DT_ROW_H);
        lv_obj_set_style_pad_hor(r, HMI_S(4), 0);
        lv_obj_set_style_pad_column(r, HMI_S(4), 0);
        point_text(&s_rec, p->no, t, sizeof(t));
        cell(r, DT_NAME, t, DT_NAME_PX, HMI_SEMIBOLD, HMI_TEXT, false);
        lv_obj_t *bc = hmi_box(r, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_width(bc, DT_RES);
        verdict_badge(hmi_badge(bc), p->verdict);
        const bool click = p->mode == INSPECT_MODE_CLICK, touched = !p->no_contact;
        const bool ng = p->verdict == INSPECT_V_NG;
        cell(r, DT_MODE, click ? "Click" : "Linear", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2, false);
        char a[16] = "", b[16] = "", pct[16] = "", peak[16], travel[16];
        if (click && touched) {
            gf_text(a, sizeof(a), p->a_gf);
            if (p->click) {
                gf_text(b, sizeof(b), p->b_gf);
                snprintf(pct, sizeof(pct), "%.1f %%", (double)p->pct);
            } else {
                snprintf(b, sizeof(b), NONE);
                snprintf(pct, sizeof(pct), "No click");
            }
        } else if (click) {
            snprintf(a, sizeof(a), NONE);
            snprintf(b, sizeof(b), NONE);
            snprintf(pct, sizeof(pct), NONE);
        }
        if (touched) {
            gf_text(peak, sizeof(peak), p->peak_gf);
            snprintf(travel, sizeof(travel), "%.3f", (double)p->travel_mm);
        } else {
            snprintf(peak, sizeof(peak), "No contact");
            snprintf(travel, sizeof(travel), NONE);
        }
        bool force = false, rate = false;
        if (click && touched && ng && !p->limit_hit) {
            ng_why(&s_rec, p, &force, &rate);
        }
        dt_cell(r, a, force, false);
        dt_cell(r, b, false, false);
        dt_cell(r, pct, rate, click && p->verdict == INSPECT_V_OK);
        dt_cell(r, peak, ng && (!touched || p->limit_hit), false);
        dt_cell(r, travel, false, false);
    }
    dt_nav();
}

static void dt_step_cb(lv_event_t *e)
{
    const int pos = list_pos(s_h.dt_seq) + (int)(intptr_t)lv_event_get_user_data(e);
    if (pos >= 0 && pos < s_h.n) {
        s_h.dt_seq = s_h.list[pos];
        if (pos < s_h.first || pos >= s_h.first + ROWS) { /* the list follows, under the dialog */
            s_h.first = pos / ROWS * ROWS;
            show();
        }
        dt_fill();
    }
}

static lv_obj_t *dt_button(lv_obj_t *row, const char *text, hmi_icon_t icon, int dir)
{
    lv_obj_t *b = hmi_control(row, HMI_S(150), HMI_BTN_H);
    hmi_icon(b, icon, HMI_S(16), HMI_TEXT);
    hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(b, dt_step_cb, LV_EVENT_CLICKED, (void *)(intptr_t)dir);
    return b;
}

static void dt_open(uint32_t seq)
{
    if (s_h.ov) {
        return;
    }
    inspect_recipe_get(&s_rcp); /* names of the points */
    s_h.dt_seq = seq;
    lv_obj_t *top, *row;
    s_h.ov = hmi_dialog(HMI_S(780), HMI_S(466), &top, &row);
    lv_obj_set_style_pad_row(top, HMI_S(6), 0);
    lv_obj_set_style_pad_hor(top, HMI_S(20), 0);
    lv_obj_set_style_pad_ver(top, HMI_S(16), 0);
    lv_obj_set_style_pad_hor(row, HMI_S(20), 0);
    lv_obj_set_style_pad_ver(row, HMI_S(12), 0);

    lv_obj_t *t = hmi_box(top, LV_FLEX_FLOW_ROW, HMI_S(10));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    s_h.dt_title = hmi_label(t, "", HMI_FS_VALUE, HMI_SEMIBOLD, HMI_TEXT);
    s_h.dt_badge = hmi_badge(t);
    s_h.dt_line = hmi_label(top, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    s_h.dt_qr = hmi_label(top, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_set_width(s_h.dt_qr, LV_PCT(100));
    lv_label_set_long_mode(s_h.dt_qr, LV_LABEL_LONG_MODE_DOTS);

    s_h.dt_table = hmi_box(top, LV_FLEX_FLOW_COLUMN, 0);
    lv_obj_set_width(s_h.dt_table, LV_PCT(100));
    lv_obj_set_flex_grow(s_h.dt_table, 1);
    lv_obj_set_style_pad_top(s_h.dt_table, HMI_S(8), 0);
    hmi_scroll_area(s_h.dt_table); /* up to 16 points */

    s_h.dt_newer = dt_button(row, "Newer", HMI_ICON_CHEVRON_LEFT, -1);
    s_h.dt_older = dt_button(row, "Older", HMI_ICON_CHEVRON_RIGHT, 1);
    lv_obj_t *b = hmi_filled_button(row, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
    lv_obj_set_width(b, HMI_S(150));
    hmi_label(b, "Close", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    lv_obj_add_event_cb(b, dt_close_cb, LV_EVENT_CLICKED, NULL);
    dt_fill();
}

/* ---- Page ---- */

static void poll_cb(lv_timer_t *tm)
{
    (void)tm;
    if (result_hist_seq() != s_h.seq) {
        reload();
        show();
        if (s_h.ov) {
            dt_nav();
        }
    }
}

static void deleted_cb(lv_event_t *e)
{
    (void)e;
    if (s_h.poll) {
        lv_timer_delete(s_h.poll);
        s_h.poll = NULL;
    }
    dt_close(); /* it lies on the top layer, not on the page */
}

void hmi_page_results_create(lv_obj_t *page)
{
    memset(&s_h, 0, sizeof(s_h));
    s_h.root = hmi_box(page, LV_FLEX_FLOW_COLUMN, HMI_S(10));
    lv_obj_set_size(s_h.root, LV_PCT(100), LV_PCT(100));
    lv_obj_add_event_cb(s_h.root, deleted_cb, LV_EVENT_DELETE, NULL);

    /* Toolbar: filter, range, page up / down */
    lv_obj_t *bar = hmi_box(s_h.root, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(bar, LV_PCT(100));
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    static const char *const names[F_COUNT] = {"All", "OK", "NG"};
    s_h.bar = hmi_selector_bar(bar, names, F_COUNT, F_ALL, filter_cb, NULL);
    hmi_spacer(bar);
    s_h.range = hmi_label(bar, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_right(s_h.range, HMI_S(4), 0);
    s_h.up = pager_button(bar, HMI_ICON_CHEVRON_UP, -1);
    s_h.down = pager_button(bar, HMI_ICON_CHEVRON_DOWN, 1);

    /* The list */
    s_h.card = hmi_card(s_h.root, 0, 0, 0);
    lv_obj_set_width(s_h.card, LV_PCT(100));
    lv_obj_set_flex_grow(s_h.card, 1);
    lv_obj_set_style_clip_corner(s_h.card, true, 0);
    lv_obj_t *h = list_row(s_h.card, HEAD_H);
    lv_obj_set_style_border_color(h, HMI_C(HMI_STROKE), 0);
    cell(h, COL_RES, "Result", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, COL_TIME, "Time", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, 0, "QR code", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, COL_NG, "NG at", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, false);
    cell(h, COL_TACT, "Tact", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, true);
    cell(h, COL_NO, "No.", HMI_FS_CAPTION, HMI_SEMIBOLD, HMI_TEXT_2, true);
    for (int k = 0; k < ROWS; k++) {
        row_t *w = &s_h.row[k];
        w->obj = list_row(s_h.card, ROW_H);
        lv_obj_set_clickable(w->obj, true);
        lv_obj_set_style_bg_color(w->obj, HMI_C(HMI_SUBTLE), LV_STATE_PRESSED);
        lv_obj_set_style_bg_opa(w->obj, LV_OPA_COVER, LV_STATE_PRESSED);
        lv_obj_add_event_cb(w->obj, row_cb, LV_EVENT_CLICKED, (void *)(intptr_t)k);
        lv_obj_t *bc = hmi_box(w->obj, LV_FLEX_FLOW_ROW, 0);
        lv_obj_set_width(bc, COL_RES);
        w->badge = hmi_badge(bc);
        w->time = cell(w->obj, COL_TIME, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT, false);
        w->qr = cell(w->obj, 0, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT, false);
        w->ng = cell(w->obj, COL_NG, "", HMI_FS_TEXT, HMI_REGULAR, HMI_CRITICAL, false);
        w->tact = cell(w->obj, COL_TACT, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2, true);
        w->no = cell(w->obj, COL_NO, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_3, true);
    }

    /* Nothing to list: said in the middle of the card */
    s_h.empty = hmi_box(s_h.card, LV_FLEX_FLOW_COLUMN, HMI_S(6));
    lv_obj_set_ignore_layout(s_h.empty, true);
    lv_obj_set_width(s_h.empty, HMI_S(420));
    lv_obj_align(s_h.empty, LV_ALIGN_CENTER, 0, HEAD_H / 2);
    lv_obj_set_flex_align(s_h.empty, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_icon(s_h.empty, HMI_ICON_HISTORY, HMI_S(48), HMI_TEXT_3);
    s_h.empty_title = hmi_label(s_h.empty, "", HMI_FS_STRONG, HMI_SEMIBOLD, HMI_TEXT_2);
    char t[200];
    snprintf(t, sizeof(t), "Shows the last %d phones, cleared at power-off. The USB disk keeps all.", RESULT_HIST_MAX);
    s_h.empty_text = hmi_label(s_h.empty, t, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_3);
    lv_obj_set_width(s_h.empty_text, LV_PCT(100));
    lv_obj_set_style_text_align(s_h.empty_text, LV_TEXT_ALIGN_CENTER, 0);
    hmi_show(s_h.empty, false);

    reload();
    show();
    s_h.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
