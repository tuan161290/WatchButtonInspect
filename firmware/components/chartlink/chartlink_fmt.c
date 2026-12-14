/*
 * Lines of the chart link: see chartlink_fmt.h. A number is written with one decimal (null for NAN),
 * clamped so that a line never needs more than CHARTLINK_LINE_MAX.
 */

#include "chartlink_fmt.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

typedef struct {
    char *buf;
    size_t n;   /* size of buf */
    size_t len; /* written so far */
    bool full;  /* something did not fit */
} out_t;

static void put(out_t *o, const char *fmt, ...)
{
    if (o->full) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int k = vsnprintf(o->buf + o->len, o->n - o->len, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= o->n - o->len) {
        o->full = true;
        return;
    }
    o->len += (size_t)k;
}

/* A force or a time with one decimal, at most "-99999.9"; a distance (mm) with three, at most "-999.999" */
static void num_d(out_t *o, float v, bool mm)
{
    if (isnan(v) || isinf(v)) {
        put(o, "null");
        return;
    }
    const float lim = mm ? 999.0f : 99999.0f;
    v = v < -lim ? -lim : v > lim ? lim : v;
    put(o, mm ? "%.3f" : "%.1f", (double)v);
}

static void num(out_t *o, float v)
{
    num_d(o, v, false);
}

static void num_list_d(out_t *o, const char *key, const float *v, int count, bool mm)
{
    put(o, ",\"%s\":[", key);
    for (int i = 0; i < count; i++) {
        if (i) {
            put(o, ",");
        }
        num_d(o, v[i], mm);
    }
    put(o, "]");
}

static void num_list(out_t *o, const char *key, const float *v, int count)
{
    num_list_d(o, key, v, count, false);
}

/* A name as a JSON string: quotes, backslashes and control characters escaped */
static void str(out_t *o, const char *s, size_t max)
{
    put(o, "\"");
    for (size_t i = 0; i < max && s[i]; i++) {
        const unsigned char ch = (unsigned char)s[i];
        if (ch == '"' || ch == '\\') {
            put(o, "\\%c", ch);
        } else if (ch < 0x20) {
            put(o, "\\u%04x", ch);
        } else {
            put(o, "%c", ch);
        }
    }
    put(o, "\"");
}

static size_t finish(out_t *o)
{
    put(o, "}\n");
    if (o->full) {
        if (o->n) {
            o->buf[0] = '\0';
        }
        return 0;
    }
    return o->len;
}

size_t chartlink_hb_line(char *buf, size_t n, uint32_t ms, const inspect_status_t *st, const inspect_recipe_t *r)
{
    out_t o = {buf, n, 0, n == 0};
    put(&o, "{\"t\":\"hb\",\"v\":%d,\"ms\":%lu,\"busy\":%d,\"point\":%d,\"test\":%d,\"model\":", CHARTLINK_VERSION,
        (unsigned long)ms, st->busy ? 1 : 0, (int)st->point, st->test ? 1 : 0);
    str(&o, r->name, sizeof(r->name));
    put(&o, ",\"on\":[");
    for (int i = 0, k = 0; i < r->n_points && i < INSPECT_MAX_POINTS; i++) {
        if (r->pt[i].enabled) {
            put(&o, k++ ? ",%d" : "%d", i);
        }
    }
    put(&o, "]");
    return finish(&o);
}

size_t chartlink_pt_line(char *buf, size_t n, int i, const inspect_recipe_t *r, const inspect_status_t *st,
                         const inspect_curve_t *c)
{
    out_t o = {buf, n, 0, n == 0};
    if (i < 0 || i >= r->n_points || i >= INSPECT_MAX_POINTS) {
        if (n) {
            buf[0] = '\0';
        }
        return 0;
    }
    const inspect_point_t *p = &r->pt[i];
    const inspect_press_t *q = &p->press;
    const inspect_result_t *res = &st->res[i];

    put(&o, "{\"t\":\"pt\",\"i\":%d,\"name\":", i);
    str(&o, p->name, sizeof(p->name));
    put(&o, ",\"en\":%d", p->enabled ? 1 : 0);
    /* settings */
    put(&o, ",\"contact\":");
    num(&o, q->contact_gf);
    put(&o, ",\"dwell\":%u,\"limit\":", (unsigned)q->dwell_ms);
    num(&o, q->limit_gf);
    /* method (inspect_mode_t: 0 Click, 1 Linear), the most past the contact and the click settings */
    put(&o, ",\"mode\":%u,\"stroke\":", (unsigned)q->mode);
    num_d(&o, q->stroke_mm, true);
    /* cmin: OK at this click ratio or above; fmin / fmax: range of the top A, 0 not judged (2026-12-13; until
       then cmax: OK below it) */
    put(&o, ",\"cmin\":");
    num(&o, q->click_min_pct);
    put(&o, ",\"fmin\":");
    num(&o, q->force_min_gf);
    put(&o, ",\"fmax\":");
    num(&o, q->force_max_gf);
    put(&o, ",\"cdrop\":");
    num(&o, q->click_drop_gf);
    put(&o, ",\"crise\":");
    num(&o, q->click_rise_gf);
    /* result */
    put(&o, ",\"st\":%u,\"verdict\":%u,\"nc\":%d,\"lim\":%d,\"cmm\":", (unsigned)res->status,
        (unsigned)res->verdict, res->no_contact ? 1 : 0, res->limit_hit ? 1 : 0);
    num_d(&o, res->contact_mm, true);
    put(&o, ",\"lmm\":");
    num_d(&o, res->limit_mm, true);
    put(&o, ",\"tmm\":"); /* travel past the contact */
    num_d(&o, res->travel_mm, true);
    put(&o, ",\"peak\":");
    num(&o, res->peak_gf);
    /* the click of the result (rmode: the method it was measured with): found, A and B (gf, mm past the taught
       Start, ms on the curve), the ratio in % */
    const bool ck = res->mode == INSPECT_MODE_CLICK && res->verdict != INSPECT_V_NONE;
    put(&o, ",\"rmode\":%u,\"ck\":%d,\"ca\":", (unsigned)res->mode, ck && res->click ? 1 : 0);
    num(&o, ck ? res->click_a_gf : NAN);
    put(&o, ",\"cb\":");
    num(&o, ck ? res->click_b_gf : NAN);
    put(&o, ",\"cpct\":");
    num(&o, ck ? res->click_pct : NAN);
    put(&o, ",\"camm\":");
    num_d(&o, ck ? res->click_a_mm : NAN, true);
    put(&o, ",\"cbmm\":");
    num_d(&o, ck ? res->click_b_mm : NAN, true);
    put(&o, ",\"cams\":");
    num(&o, c->click_ms[0]);
    put(&o, ",\"cbms\":");
    num(&o, c->click_ms[1]);
    /* curve */
    put(&o, ",\"bin\":%.4f,\"end\":", (double)(isnan(c->bin_ms) ? 0.0f : c->bin_ms));
    num(&o, c->end_ms);
    put(&o, ",\"at_end\":");
    num(&o, c->at_end_ms);
    put(&o, ",\"back\":");
    num(&o, c->back_ms);
    num_list(&o, "press", c->press, INSPECT_CURVE_BINS);
    num_list(&o, "release", c->release, INSPECT_CURVE_BINS);
    num_list_d(&o, "pos", c->pos, INSPECT_CURVE_BINS, true);
    return finish(&o);
}
