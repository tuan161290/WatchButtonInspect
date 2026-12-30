/*
 * Settings > Load cell (user, 2026-11-27): live reading and calibration of the load cell
 * (components/loadcell), the same as the console 'lc'.
 *
 * Left: force, raw counts, noise, sample rate and scale; Tare and Invert (when a push reads
 * negative). Right:
 *   - Graph (user, 2026-11-27): the force against time over 1, 5 or 30 s, each sample as taken
 *     and the live force (moving average), with the length of that average (stored);
 * and two ways to calibrate:
 *   - Data sheet, no weight needed: capacity and rated output printed on the cell give the scale
 *     (loadcell_calibrate_sheet); the zero is the reading at that moment, with no load on the probe;
 *   - Known weight: Set zero with no load, then put a known force on the probe and Calibrate.
 * Averages of 500 samples (about 0.5 s) are taken without blocking the HMI
 * (loadcell_measure_begin / _poll). Everything is stored at once.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hmi_internal.h"
#include "loadcell.h"

#define POLL_MS     200
#define GRAPH_MS    40  /* well inside the 256 samples the load cell keeps */
#define G_POINTS    240
#define AVG_SAMPLES 500
#define LEFT_W      HMI_S(250)
#define ROW_H       HMI_S(34)
#define FIELD_W     HMI_S(160)
#define FIELD_H     HMI_S(40)

enum { M_GRAPH, M_SHEET, M_WEIGHT };
enum { OP_NONE, OP_ZERO, OP_CAL };

static struct {
    lv_obj_t *root;
    lv_timer_t *poll;
    lv_obj_t *tag, *force, *raw, *noise, *rate, *scale;
    lv_obj_t *body;     /* right card content below the segmented control */
    lv_obj_t *message;
    lv_obj_t *cap_val, *mv_val, *sheet_scale, *weight_val, *zero_state; /* zero_state: label of Set zero */
    int mode;
    int op;
    float cap_gf, mv_per_v, weight_gf;
    float stored_cap, stored_mv; /* the stored data the two fields were last filled from */
    bool zero_set;
    int32_t zero;
} s_lc = {.weight_gf = 500.0f};

static void build_body(void);

/* Graph view; its objects exist only while it is shown. */
static struct {
    lv_obj_t *chart, *ymax, *ymin, *span, *empty, *pause, *filter;
    lv_chart_series_t *raw, *avg;
    lv_timer_t *timer;
    uint32_t next;   /* loadcell_samples() counter */
    uint32_t due_us; /* time of the next chart point */
    bool due_ok;
    bool paused;
    int window;      /* index into s_window_ms */
    int count, head; /* points in v_raw / v_avg (ring) */
    float v_raw[G_POINTS], v_avg[G_POINTS];
} s_g = {.window = 1};

static const char *const s_windows[] = {"1 s", "5 s", "30 s"};
static const uint32_t s_window_ms[] = {1000, 5000, 30000};

#define ZERO_WARN_GF 20.0 /* a new zero this far from the current one: probably a load on the probe */

/* ---- Helpers ---- */

static void message(const char *text, bool error)
{
    hmi_set_text(s_lc.message, text);
    lv_obj_set_style_text_color(s_lc.message, HMI_C(error ? HMI_CRITICAL : HMI_TEXT_2), 0);
}

static lv_obj_t *value_row(lv_obj_t *card, const char *name)
{
    lv_obj_t *r = hmi_box(card, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_size(r, LV_PCT(100), ROW_H);
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_divider_top(r);
    hmi_label(r, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    return hmi_label(r, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
}

/* Name left, a value box to tap right (opens the keypad). */
static lv_obj_t *field_row(lv_obj_t *parent, const char *name, lv_event_cb_t cb)
{
    lv_obj_t *r = hmi_box(parent, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(r, LV_PCT(100));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_label(r, name, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_t *box = hmi_control(r, FIELD_W, FIELD_H);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(box, HMI_S(12), 0);
    lv_obj_t *v = hmi_label(box, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    hmi_field_style(box, v, HMI_FIELD_EDIT);
    lv_obj_add_event_cb(box, cb, LV_EVENT_CLICKED, NULL);
    return v;
}

static lv_obj_t *wide_button(lv_obj_t *parent, const char *text, bool filled, lv_event_cb_t cb)
{
    lv_obj_t *b;
    if (filled) {
        b = hmi_filled_button(parent, HMI_BTN_H, HMI_ACCENT, HMI_S(6));
        hmi_label(b, text, HMI_FS_TEXT, HMI_SEMIBOLD, HMI_WHITE);
    } else {
        b = hmi_control(parent, 0, HMI_BTN_H);
        hmi_label(b, text, HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    }
    lv_obj_set_width(b, 0);
    lv_obj_set_flex_grow(b, 1);
    lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    return b;
}

static void show_fields(void)
{
    char t[48];
    if (s_lc.cap_val) {
        snprintf(t, sizeof(t), "%.3f kgf", (double)s_lc.cap_gf / 1000.0);
        hmi_set_text(s_lc.cap_val, t);
        snprintf(t, sizeof(t), "%.4f mV/V", (double)s_lc.mv_per_v);
        hmi_set_text(s_lc.mv_val, t);
        snprintf(t, sizeof(t), "Scale %.2f counts/gf", (double)loadcell_scale_from_sheet(s_lc.cap_gf, s_lc.mv_per_v));
        hmi_set_text(s_lc.sheet_scale, t);
    }
    if (s_lc.weight_val) {
        snprintf(t, sizeof(t), "%.1f gf", (double)s_lc.weight_gf);
        hmi_set_text(s_lc.weight_val, t);
        hmi_set_text(s_lc.zero_state, s_lc.zero_set ? "Zero set" : "Set zero");
        lv_obj_set_style_text_color(s_lc.zero_state, HMI_C(s_lc.zero_set ? HMI_SUCCESS : HMI_TEXT), 0);
    }
}

#define RUN_REFUSED "Not while a run is in progress: the press uses this load cell"

static bool ready(void)
{
    if (hmi_run_in_progress()) { /* review, 2026-12-13 */
        message(RUN_REFUSED, true);
        return false;
    }
    loadcell_status_t s;
    loadcell_status(&s);
    if (!s.running) {
        message(s.found ? "No samples from the ADS1220." : "ADS1220 not found: check the wiring.", true);
        return false;
    }
    if (s.saturated) { /* zeroing now would show 0 gf and hide the fault */
        message("No signal from the load cell: check its wires.", true);
        return false;
    }
    if (s_lc.op != OP_NONE) {
        message("Measuring, wait a moment.", true);
        return false;
    }
    return true;
}

/* ---- Actions ---- */

static void tare_cb(lv_event_t *e)
{
    (void)e;
    if (ready()) {
        loadcell_tare();
        message("Zeroed (not stored: the cycle zeroes before every press anyway).", false);
    }
}

static void invert_cb(lv_event_t *e)
{
    (void)e;
    if (hmi_run_in_progress()) {
        message(RUN_REFUSED, true);
        return;
    }
    loadcell_status_t s;
    loadcell_status(&s);
    if (!s.calibrated) {
        message("Calibrate first.", true);
        return;
    }
    const esp_err_t err = loadcell_set_calibration(-s.counts_per_gf, s.zero);
    message(err == ESP_OK ? "Sign inverted and stored: a push must now read positive." : "Inverted, but not stored.",
            err != ESP_OK);
}

static void cap_done_cb(double v, void *user)
{
    (void)user;
    s_lc.cap_gf = (float)(v * 1000.0);
    show_fields();
}

static void cap_cb(lv_event_t *e)
{
    (void)e;
    hmi_keypad("Capacity", "kgf", s_lc.cap_gf / 1000.0, 0.1, 500.0, 3, cap_done_cb, NULL);
}

static void mv_done_cb(double v, void *user)
{
    (void)user;
    s_lc.mv_per_v = (float)v;
    show_fields();
}

static void mv_cb(lv_event_t *e)
{
    (void)e;
    hmi_keypad("Rated output", "mV/V", s_lc.mv_per_v, 0.1, 10.0, 4, mv_done_cb, NULL);
}

static void weight_done_cb(double v, void *user)
{
    (void)user;
    s_lc.weight_gf = (float)v;
    show_fields();
}

static void weight_cb(lv_event_t *e)
{
    (void)e;
    hmi_keypad("Weight", "gf", s_lc.weight_gf, 1.0, 50000.0, 1, weight_done_cb, NULL);
}

static void apply_sheet_cb(lv_event_t *e)
{
    (void)e;
    if (!ready()) {
        return;
    }
    loadcell_status_t s;
    loadcell_status(&s);
    const esp_err_t err = loadcell_calibrate_sheet(s_lc.cap_gf, s_lc.mv_per_v, s.counts_per_gf < 0.0f);
    if (err == ESP_ERR_INVALID_ARG) {
        message("Capacity and rated output must be above 0.", true);
    } else {
        message(err == ESP_OK ? "Stored. Push the probe by hand: the force must go up, else tap Invert."
                              : "Set, but not stored (settings store busy).", err != ESP_OK);
    }
}

static void zero_cb(lv_event_t *e)
{
    (void)e;
    if (ready() && loadcell_measure_begin(AVG_SAMPLES) == ESP_OK) {
        s_lc.op = OP_ZERO;
        message("Measuring the zero, keep the probe free...", false);
    }
}

static void calibrate_cb(lv_event_t *e)
{
    (void)e;
    if (!s_lc.zero_set) {
        message("Set zero first, with no load on the probe.", true);
        return;
    }
    if (ready() && loadcell_measure_begin(AVG_SAMPLES) == ESP_OK) {
        s_lc.op = OP_CAL;
        message("Measuring the known force, keep it still...", false);
    }
}

static void measured(int32_t avg)
{
    char t[240];
    const int op = s_lc.op;
    s_lc.op = OP_NONE;
    if (op == OP_ZERO) {
        s_lc.zero = avg;
        s_lc.zero_set = true;
        show_fields();
        loadcell_status_t z;
        loadcell_status(&z);
        const double off = z.calibrated ? fabs((double)(avg - z.zero) / z.counts_per_gf) : 0.0;
        if (off > ZERO_WARN_GF) {
            snprintf(t, sizeof(t), "Zero set with %.0f gf on it. Is the probe free? If not, take the load off and "
                                   "set it again.", off);
            message(t, true);
        } else {
            message("Zero set. Put the known force on the probe, then Calibrate.", false);
        }
        return;
    }
    const double scale = (double)(avg - s_lc.zero) / s_lc.weight_gf;
    loadcell_status_t s;
    loadcell_status(&s);
    if (fabs((double)(avg - s_lc.zero)) < 10.0 * fmax(s.noise_counts, 1.0f)) {
        message("Same reading as at zero. Take the load off, set zero, put the load on, then Calibrate.", true);
        return;
    }
    const esp_err_t err = loadcell_set_calibration((float)scale, s_lc.zero);
    const double sheet = loadcell_scale_from_sheet(s_lc.cap_gf, s_lc.mv_per_v);
    snprintf(t, sizeof(t), "%s: %.2f counts/gf (data sheet %.2f, %+.1f %%).", err == ESP_OK ? "Stored" : "Not stored",
             fabs(scale), sheet, sheet > 0 ? (fabs(scale) / sheet - 1.0) * 100.0 : 0.0);
    message(t, err != ESP_OK);
}

/* ---- Graph ---- */

static void graph_clear(void)
{
    s_g.count = 0;
    s_g.head = 0;
    s_g.due_ok = false;
    if (s_g.chart) {
        lv_chart_set_all_values(s_g.chart, s_g.raw, LV_CHART_POINT_NONE);
        lv_chart_set_all_values(s_g.chart, s_g.avg, LV_CHART_POINT_NONE);
    }
}

static void graph_push(float raw, float avg)
{
    s_g.v_raw[s_g.head] = raw;
    s_g.v_avg[s_g.head] = avg;
    s_g.head = (s_g.head + 1) % G_POINTS;
    s_g.count += s_g.count < G_POINTS;
    lv_chart_set_next_value(s_g.chart, s_g.raw, (int32_t)lroundf(raw * 10.0f));
    lv_chart_set_next_value(s_g.chart, s_g.avg, (int32_t)lroundf(avg * 10.0f));
}

/* The force scale follows what is on the chart: noise of a free probe or a whole press. */
static void graph_scale(void)
{
    if (s_g.count == 0) {
        return;
    }
    float lo = s_g.v_raw[0], hi = lo;
    for (int i = 0; i < s_g.count; i++) {
        lo = fminf(lo, fminf(s_g.v_raw[i], s_g.v_avg[i]));
        hi = fmaxf(hi, fmaxf(s_g.v_raw[i], s_g.v_avg[i]));
    }
    if (hi - lo < 2.0f) {
        const float mid = (hi + lo) / 2.0f;
        lo = mid - 1.0f;
        hi = mid + 1.0f;
    }
    const float pad = (hi - lo) * 0.06f;
    lo -= pad;
    hi += pad;
    lv_chart_set_axis_range(s_g.chart, LV_CHART_AXIS_PRIMARY_Y, (int32_t)lroundf(lo * 10.0f),
                            (int32_t)lroundf(hi * 10.0f));
    char t[24];
    const int dec = hi - lo < 20.0f ? 1 : 0;
    snprintf(t, sizeof(t), "%.*f gf", dec, (double)hi);
    hmi_set_text(s_g.ymax, t);
    snprintf(t, sizeof(t), "%.*f", dec, (double)lo);
    hmi_set_text(s_g.ymin, t);
}

/* Every GRAPH_MS: take the new samples, put one on the chart every window / G_POINTS. */
static void graph_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    const uint32_t interval = s_window_ms[s_g.window] * 1000u / G_POINTS;
    loadcell_sample_t buf[64];
    bool any = false;
    for (int round = 0; round < 8; round++) {
        const int n = loadcell_samples(&s_g.next, buf, 64);
        for (int i = 0; i < n && !s_g.paused; i++) {
            const uint32_t t = buf[i].t_us;
            if (!s_g.due_ok || (int32_t)(t - s_g.due_us) > (int32_t)(4 * interval)) {
                s_g.due_us = t; /* first sample, or after a gap */
                s_g.due_ok = true;
            }
            if ((int32_t)(t - s_g.due_us) >= 0) {
                graph_push(buf[i].gf, buf[i].avg_gf);
                s_g.due_us += interval;
                any = true;
            }
        }
        if (n < 64) {
            break;
        }
    }
    if (any) {
        graph_scale();
    }
}

static void show_filter(void)
{
    if (s_g.filter == NULL) {
        return;
    }
    loadcell_status_t s;
    loadcell_status(&s);
    const int n = loadcell_filter();
    char t[40];
    snprintf(t, sizeof(t), "%d (%.0f ms)", n, n * 1000.0 / (s.rate_sps ? s.rate_sps : 1000));
    hmi_set_text(s_g.filter, t);
}

static void filter_done_cb(double v, void *user)
{
    (void)user;
    const esp_err_t err = loadcell_set_filter((int)lround(v));
    show_filter();
    message(err == ESP_OK ? "Filter stored. Results of a press use every sample, not this filter."
                          : "Filter set, but not stored.", err != ESP_OK);
}

static void filter_cb(lv_event_t *e)
{
    (void)e;
    hmi_keypad("Live force filter", "samples", loadcell_filter(), 1, 64, 0, filter_done_cb, NULL);
}

static void window_cb(int index, void *user)
{
    (void)user;
    s_g.window = index;
    char t[16];
    snprintf(t, sizeof(t), "-%s", s_windows[index]);
    hmi_set_text(s_g.span, t);
    graph_clear();
}

static void pause_cb(lv_event_t *e)
{
    (void)e;
    s_g.paused = !s_g.paused;
    hmi_set_text(s_g.pause, s_g.paused ? "Run" : "Stop");
    s_g.due_ok = false;
}

static lv_obj_t *corner_label(lv_obj_t *parent, lv_align_t align, int32_t y)
{
    lv_obj_t *l = hmi_label(parent, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(l, align, 0, y);
    return l;
}

static void legend(lv_obj_t *row, const char *text, uint32_t color)
{
    lv_obj_t *k = hmi_box(row, -1, 0);
    lv_obj_set_size(k, HMI_S(14), HMI_S(3));
    lv_obj_set_style_bg_color(k, HMI_C(color), 0);
    lv_obj_set_style_bg_opa(k, LV_OPA_COVER, 0);
    hmi_label(row, text, HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
}

static void build_graph(lv_obj_t *b)
{
    lv_obj_t *r = hmi_box(b, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(r, LV_PCT(100));
    lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_t *seg = hmi_segmented(r, s_windows, 3, 0, HMI_S(36), s_g.window, window_cb, NULL);
    lv_obj_set_width(seg, HMI_S(200));
    hmi_spacer(r);
    lv_obj_t *p = hmi_control(r, HMI_S(90), HMI_S(36));
    s_g.pause = hmi_label(p, s_g.paused ? "Run" : "Stop", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
    lv_obj_add_event_cb(p, pause_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *area = hmi_box(b, -1, 0);
    lv_obj_set_width(area, LV_PCT(100));
    lv_obj_set_flex_grow(area, 1);
    s_g.chart = lv_chart_create(area);
    lv_obj_t *c = s_g.chart;
    lv_obj_set_size(c, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_pad_all(c, 0, 0);
    lv_obj_set_style_pad_top(c, HMI_S(18), 0);    /* room for the legend */
    lv_obj_set_style_pad_bottom(c, HMI_S(18), 0); /* room for the time labels */
    lv_obj_set_style_radius(c, 0, 0);
    lv_obj_set_style_bg_opa(c, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(c, 0, 0);
    lv_obj_set_style_line_color(c, HMI_C(HMI_SUBTLE), 0);
    lv_obj_set_style_line_opa(c, LV_OPA_COVER, 0);
    lv_obj_set_style_line_width(c, HMI_S(2), LV_PART_ITEMS);
    lv_obj_set_style_width(c, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(c, 0, LV_PART_INDICATOR);
    lv_obj_set_clickable(c, false);
    lv_chart_set_type(c, LV_CHART_TYPE_LINE);
    lv_chart_set_update_mode(c, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_point_count(c, G_POINTS);
    lv_chart_set_div_line_count(c, 5, 7);
    s_g.raw = lv_chart_add_series(c, HMI_C(HMI_RING), LV_CHART_AXIS_PRIMARY_Y);
    s_g.avg = lv_chart_add_series(c, HMI_C(HMI_ACCENT), LV_CHART_AXIS_PRIMARY_Y);
    s_g.ymax = corner_label(area, LV_ALIGN_TOP_LEFT, 0);
    s_g.ymin = corner_label(area, LV_ALIGN_BOTTOM_LEFT, -HMI_S(18));
    s_g.span = corner_label(area, LV_ALIGN_BOTTOM_LEFT, 0);
    lv_obj_t *now = corner_label(area, LV_ALIGN_BOTTOM_RIGHT, 0);
    hmi_set_text(now, "now");
    lv_obj_t *lg = hmi_box(area, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_flex_align(lg, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    legend(lg, "Each sample", HMI_RING);
    legend(lg, "Live force", HMI_ACCENT);
    lv_obj_align(lg, LV_ALIGN_TOP_RIGHT, 0, 0);
    s_g.empty = hmi_label(area, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_align(s_g.empty, LV_ALIGN_CENTER, 0, 0);

    s_g.filter = field_row(b, "Filter, samples", filter_cb);
    lv_obj_set_height(lv_obj_get_parent(s_g.filter), HMI_S(42));
    window_cb(s_g.window, NULL);
    show_filter();
    s_g.next = 0;
    graph_clear();
    s_g.timer = lv_timer_create(graph_timer_cb, GRAPH_MS, NULL);
}

static void graph_drop(void)
{
    if (s_g.timer) {
        lv_timer_delete(s_g.timer);
    }
    s_g.timer = NULL;
    s_g.chart = s_g.ymax = s_g.ymin = s_g.span = s_g.empty = s_g.pause = s_g.filter = NULL;
}

static void mode_cb(int index, void *user)
{
    (void)user;
    s_lc.mode = index;
    build_body();
}

/* ---- Layout ---- */

static void build_left(lv_obj_t *row)
{
    lv_obj_t *c = hmi_card(row, HMI_S(14), HMI_S(16), HMI_S(6));
    lv_obj_set_size(c, LEFT_W, LV_PCT(100));
    lv_obj_t *t = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_S(8));
    lv_obj_set_width(t, LV_PCT(100));
    lv_obj_set_flex_align(t, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    hmi_card_title(t, "Force");
    s_lc.tag = hmi_tag(t, false);
    lv_obj_t *f = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_S(6));
    lv_obj_set_width(f, LV_PCT(100));
    lv_obj_set_flex_align(f, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    s_lc.force = hmi_label(f, "", HMI_FS_HERO, HMI_SEMIBOLD, HMI_TEXT);
    lv_obj_t *u = hmi_label(f, "gf", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_style_pad_bottom(u, HMI_S(7), 0);
    s_lc.raw = value_row(c, "Raw");
    s_lc.noise = value_row(c, "Noise");
    s_lc.rate = value_row(c, "Rate");
    s_lc.scale = value_row(c, "Scale");
    hmi_spacer(c);
    lv_obj_t *b = hmi_box(c, LV_FLEX_FLOW_ROW, HMI_GAP);
    lv_obj_set_width(b, LV_PCT(100));
    wide_button(b, "Zero", false, tare_cb);
    wide_button(b, "Invert", false, invert_cb);
}

static void build_body(void)
{
    graph_drop();
    lv_obj_clean(s_lc.body);
    s_lc.cap_val = s_lc.mv_val = s_lc.sheet_scale = s_lc.weight_val = s_lc.zero_state = NULL;
    lv_obj_t *b = s_lc.body;
    if (s_lc.mode == M_GRAPH) {
        build_graph(b);
    } else if (s_lc.mode == M_SHEET) {
        hmi_label(b, "From the cell's label, no weight needed.", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        s_lc.cap_val = field_row(b, "Capacity", cap_cb);
        s_lc.mv_val = field_row(b, "Rated output", mv_cb);
        s_lc.sheet_scale = hmi_label(b, "", HMI_FS_TEXT, HMI_SEMIBOLD, HMI_TEXT);
        hmi_spacer(b);
        lv_obj_t *r = hmi_box(b, LV_FLEX_FLOW_ROW, HMI_GAP);
        lv_obj_set_width(r, LV_PCT(100));
        wide_button(r, "Apply (no load on the probe)", true, apply_sheet_cb);
    } else {
        lv_obj_t *r = hmi_box(b, LV_FLEX_FLOW_ROW, HMI_GAP);
        lv_obj_set_width(r, LV_PCT(100));
        lv_obj_set_flex_align(r, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_t *l = hmi_label(r, "1. No load on it", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_set_flex_grow(l, 1);
        lv_obj_t *z = hmi_control(r, FIELD_W, FIELD_H);
        s_lc.zero_state = hmi_label(z, "", HMI_FS_TEXT, HMI_REGULAR, HMI_TEXT);
        lv_obj_add_event_cb(z, zero_cb, LV_EVENT_CLICKED, NULL);
        s_lc.weight_val = field_row(b, "2. Known force", weight_cb);
        hmi_label(b, "N grams = N gf, pushing as the cycle does.", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
        hmi_spacer(b);
        r = hmi_box(b, LV_FLEX_FLOW_ROW, HMI_GAP);
        lv_obj_set_width(r, LV_PCT(100));
        wide_button(r, "Calibrate", true, calibrate_cb);
    }
    show_fields();
}

static void build_right(lv_obj_t *row)
{
    lv_obj_t *c = hmi_card(row, HMI_S(14), HMI_S(16), HMI_S(8));
    lv_obj_set_width(c, 0);
    lv_obj_set_flex_grow(c, 1);
    lv_obj_set_height(c, LV_PCT(100));
    static const char *const modes[] = {"Graph", "Data sheet", "Weight"};
    hmi_segmented(c, modes, 3, 0, HMI_S(40), s_lc.mode, mode_cb, NULL);
    s_lc.body = hmi_box(c, LV_FLEX_FLOW_COLUMN, HMI_S(4));
    lv_obj_set_width(s_lc.body, LV_PCT(100));
    lv_obj_set_flex_grow(s_lc.body, 1);
    s_lc.message = hmi_label(c, "", HMI_FS_CAPTION, HMI_REGULAR, HMI_TEXT_2);
    lv_obj_set_width(s_lc.message, LV_PCT(100));
    lv_label_set_long_mode(s_lc.message, LV_LABEL_LONG_MODE_WRAP); /* two lines for the longer ones */
    build_body();
}

/* ---- Update ---- */

static void update(void)
{
    loadcell_status_t s;
    loadcell_status(&s);
    char t[48];
    if (!s.found || !s.running) {
        hmi_tag_set(s_lc.tag, s.found ? "No samples" : "No ADS1220", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (s.saturated) {
        hmi_tag_set(s_lc.tag, "No signal", HMI_CRITICAL_BG, HMI_CRITICAL);
    } else if (!s.calibrated) {
        hmi_tag_set(s_lc.tag, "Not calibrated", HMI_CAUTION_BG, HMI_CAUTION);
    } else {
        hmi_tag_set(s_lc.tag, "Calibrated", HMI_SUCCESS_BG, HMI_SUCCESS);
    }
    if (s.calibrated && s.running && !s.saturated) {
        snprintf(t, sizeof(t), "%.1f", (double)s.gf);
    } else {
        snprintf(t, sizeof(t), "\xE2\x80\x94");
    }
    hmi_set_text(s_lc.force, t);
    snprintf(t, sizeof(t), "%ld", (long)s.average);
    hmi_set_text(s_lc.raw, s.running ? t : "\xE2\x80\x94");
    if (s.calibrated) {
        snprintf(t, sizeof(t), "%.2f gf rms", (double)fabsf(s.noise_avg_counts / s.counts_per_gf));
    } else {
        snprintf(t, sizeof(t), "%.0f counts", (double)s.noise_avg_counts);
    }
    hmi_set_text(s_lc.noise, t);
    snprintf(t, sizeof(t), "%lu SPS", (unsigned long)s.rate_sps);
    hmi_set_text(s_lc.rate, t);
    if (s.calibrated) {
        snprintf(t, sizeof(t), "%.2f /gf", (double)s.counts_per_gf);
    } else {
        snprintf(t, sizeof(t), "\xE2\x80\x94");
    }
    hmi_set_text(s_lc.scale, t);
    if (s_g.empty) {
        hmi_set_text(s_g.empty, !s.running ? "No samples" : !s.calibrated ? "Calibrate first: the graph is in gf" : "");
        show_filter();
    }

    /* Stored from somewhere else (console 'lc sheet') while the page is open: show it, or Apply
     * would write the old values back. */
    float cap, mv;
    loadcell_sheet(&cap, &mv);
    if (cap != s_lc.stored_cap || mv != s_lc.stored_mv) {
        s_lc.cap_gf = s_lc.stored_cap = cap;
        s_lc.mv_per_v = s_lc.stored_mv = mv;
        show_fields();
    }

    int32_t avg;
    if (s_lc.op != OP_NONE && loadcell_measure_poll(&avg)) {
        measured(avg);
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
    if (s_lc.poll) {
        lv_timer_delete(s_lc.poll);
    }
    s_lc.poll = NULL;
    graph_drop();
    s_lc.root = NULL;
    s_lc.op = OP_NONE;
}

void hmi_loadcell_create(lv_obj_t *root, lv_obj_t *head)
{
    (void)head;
    s_lc.op = OP_NONE;
    loadcell_sheet(&s_lc.cap_gf, &s_lc.mv_per_v);
    s_lc.stored_cap = s_lc.cap_gf;
    s_lc.stored_mv = s_lc.mv_per_v;
    s_lc.root = hmi_box(root, LV_FLEX_FLOW_ROW, HMI_S(12));
    lv_obj_set_width(s_lc.root, LV_PCT(100));
    lv_obj_set_flex_grow(s_lc.root, 1);
    lv_obj_add_event_cb(s_lc.root, deleted_cb, LV_EVENT_DELETE, NULL);
    build_left(s_lc.root);
    build_right(s_lc.root);
    update();
    s_lc.poll = lv_timer_create(poll_cb, POLL_MS, NULL);
}
