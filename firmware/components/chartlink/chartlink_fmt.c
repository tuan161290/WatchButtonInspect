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
    const int nz = q->n_zones > INSPECT_ZONES_N_MAX ? INSPECT_ZONES_N_MAX : q->n_zones;
    /* Time between two zones on the same way, ms (the Main page draws the boxes half as wide) */
    const float step_ms = q->press_mm_s > 0.0f ? inspect_zone_step_mm(q) / q->press_mm_s * 1000.0f : 0.0f;

    put(&o, "{\"t\":\"pt\",\"i\":%d,\"name\":", i);
    str(&o, p->name, sizeof(p->name));
    put(&o, ",\"en\":%d", p->enabled ? 1 : 0);
    /* settings */
    put(&o, ",\"contact\":");
    num(&o, q->contact_gf);
    put(&o, ",\"dwell\":%u,\"step\":", (unsigned)q->dwell_ms);
    num(&o, step_ms);
    put(&o, ",\"nz\":%d,\"zin\":%d", nz, inspect_zones_in(q));
    /* options: stop force (0: off), zones and End from the contact (1) or from Start (0) */
    put(&o, ",\"stop\":");
    num(&o, q->stop_gf);
    put(&o, ",\"fc\":%d", q->from_contact ? 1 : 0);
    float lo[INSPECT_ZONES_MAX] = {0}, hi[INSPECT_ZONES_MAX] = {0}, at[INSPECT_ZONES_MAX] = {0};
    float gf[INSPECT_ZONES_MAX] = {0};
    for (int z = 0; z < nz; z++) {
        lo[z] = q->zone[z].min_gf;
        hi[z] = q->zone[z].max_gf; /* 0: not set, measured only (inspect_zone_set) */
        at[z] = inspect_zone_mm(q, z, NULL);
        /* the force measured there, of the press the result is of */
        gf[z] = res->n_zones == q->n_zones && (res->zone_have & (1u << z)) ? res->zone_gf[z] : NAN;
    }
    num_list(&o, "zmin", lo, nz);
    num_list(&o, "zmax", hi, nz);
    num_list_d(&o, "zmm", at, nz, true); /* where the zones lie, mm past the taught Start (fc: the contact) */
    num_list(&o, "zgf", gf, nz);
    /* result */
    put(&o, ",\"st\":%u,\"verdict\":%u,\"rnz\":%u,\"bad\":%u,\"nc\":%d,\"lim\":%d,\"cmm\":", (unsigned)res->status,
        (unsigned)res->verdict, (unsigned)res->n_zones, (unsigned)res->zone_bad, res->no_contact ? 1 : 0,
        res->limit_hit ? 1 : 0);
    num_d(&o, res->contact_mm, true);
    put(&o, ",\"lmm\":");
    num_d(&o, res->limit_mm, true);
    put(&o, ",\"sh\":%d,\"tmm\":", res->stop_hit ? 1 : 0); /* ended at the stop force; travel past the contact */
    num_d(&o, res->travel_mm, true);
    put(&o, ",\"peak\":");
    num(&o, res->peak_gf);
    /* curve */
    put(&o, ",\"bin\":%.4f,\"end\":", (double)(isnan(c->bin_ms) ? 0.0f : c->bin_ms));
    num(&o, c->end_ms);
    put(&o, ",\"at_end\":");
    num(&o, c->at_end_ms);
    put(&o, ",\"back\":");
    num(&o, c->back_ms);
    num_list(&o, "zms", c->zone_ms, nz);
    num_list(&o, "press", c->press, INSPECT_CURVE_BINS);
    num_list(&o, "release", c->release, INSPECT_CURVE_BINS);
    num_list_d(&o, "pos", c->pos, INSPECT_CURVE_BINS, true);
    return finish(&o);
}
