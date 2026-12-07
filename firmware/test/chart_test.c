/*
 * PC test of the chart link lines (components/chartlink/chartlink_fmt.c).
 *
 *   chart_test            the checks
 *   chart_test FILE       the checks, then a demo stream for tools/chart_web (--replay FILE): a cycle of
 *                         three points, the curves growing as the presses go on, with {"t":"wait"} lines
 *                         where the page should wait
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "chartlink_fmt.h"

static int s_fail, s_pass;

#define CHECK(cond, ...)                                       \
    do {                                                       \
        if (cond) {                                            \
            s_pass++;                                          \
        } else {                                               \
            s_fail++;                                          \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);        \
            printf(__VA_ARGS__);                               \
            printf("\n");                                      \
        }                                                      \
    } while (0)

static char s_line[CHARTLINK_LINE_MAX];

/* ---- A press of a button, in time (like the sequence records it) ---- */

typedef struct {
    float contact_ms, at_end_ms, back_ms, end_ms; /* the press reaches the button, End, backs off, ends */
    float speed;                                 /* mm/ms */
    float scale;                                 /* force of this button against the first */
} press_t;

/* Force at a depth past the contact, mm: rises, the click drops it, rises again */
static float button_gf(float d, float scale)
{
    float f;
    if (d <= 0.0f) {
        f = 0.0f;
    } else if (d < 0.25f) {
        f = 600.0f * d;
    } else if (d < 0.33f) {
        f = 150.0f - 875.0f * (d - 0.25f);
    } else {
        f = 80.0f + 1000.0f * (d - 0.33f);
    }
    return f * scale;
}

static float depth(const press_t *p, float t)
{
    if (t < p->at_end_ms) {
        return (t - p->contact_ms) * p->speed;
    }
    if (t < p->back_ms) {
        return (p->at_end_ms - p->contact_ms) * p->speed;
    }
    return (p->at_end_ms - p->contact_ms) * p->speed - (t - p->back_ms) * p->speed;
}

/* Small noise, the same every run */
static float noise(int b)
{
    return 1.5f * sinf((float)b * 2.3f) + 0.8f * sinf((float)b * 7.1f);
}

/* The curve as far as `now` ms */
static void curve_at(inspect_curve_t *c, const press_t *p, const inspect_press_t *q, float now)
{
    memset(c, 0, sizeof(*c));
    c->bin_ms = 1.25f * p->end_ms / (float)INSPECT_CURVE_BINS;
    c->end_ms = p->end_ms;
    c->at_end_ms = now >= p->at_end_ms ? p->at_end_ms : NAN;
    c->back_ms = now >= p->back_ms ? p->back_ms : NAN;
    const float step = inspect_zone_step_mm(q);
    const int m = inspect_zones_in(q);
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        float t = NAN;
        if (i < q->n_zones) {
            const float d = step * (float)(i < m ? i + 1 : 2 * m - 1 - i); /* past Start = the contact */
            t = i < m ? p->contact_ms + d / p->speed : p->back_ms + (step * (float)m - d) / p->speed;
        }
        c->zone_ms[i] = t;
    }
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const float t = ((float)b + 0.5f) * c->bin_ms;
        const bool have = t <= now && t <= p->end_ms;
        const float d = depth(p, t);
        const bool back = t >= p->back_ms;
        float f = button_gf(d, p->scale) * (back ? 0.75f : 1.0f) + noise(b);
        c->press[b] = have && !back ? f : NAN;
        c->release[b] = have && back ? f : NAN;
        c->pos[b] = have ? d : NAN; /* Start is where the button is touched */
    }
    c->seq = (uint32_t)now;
}

static void recipe(inspect_recipe_t *r)
{
    inspect_recipe_init(r, "Demo \"A\"");
    for (int i = 0; i < 3; i++) {
        inspect_recipe_add(r, -1, NULL, NULL);
        inspect_press_t *q = &r->pt[i].press;
        q->press_mm_s = 1.0f;
        q->contact_gf = 5.0f;
        q->stroke_mm = 0.6f;
        q->dwell_ms = 200;
        q->n_zones = 5;
        static const float lo[5] = {90, 20, 140, 60, 0}, hi[5] = {150, 100, 220, 120, 60};
        for (int z = 0; z < 5; z++) {
            q->zone[z] = (inspect_zone_t){lo[z], hi[z]};
        }
    }
}

static press_t press_of(int i)
{
    /* standby 0.5 mm before the contact at 1 mm/s; End 0.6 mm past it; the release as long */
    const press_t p = {500.0f, 1100.0f, 1300.0f, 2400.0f, 0.001f, i == 2 ? 1.35f : i == 1 ? 0.95f : 1.0f};
    return p;
}

/* ---- Checks ---- */

static void test_hb(void)
{
    inspect_recipe_t r;
    inspect_status_t st;
    memset(&st, 0, sizeof(st));
    recipe(&r);
    r.pt[1].enabled = 0;
    st.busy = true;
    st.point = 2;
    const size_t n = chartlink_hb_line(s_line, sizeof(s_line), 1234, &st, &r);
    CHECK(n > 0 && s_line[n - 1] == '\n' && strlen(s_line) == n, "hb line ends with LF: %s", s_line);
    CHECK(strstr(s_line, "\"on\":[0,2]") != NULL, "enabled points 0 and 2: %s", s_line);
    CHECK(strstr(s_line, "\"busy\":1,\"point\":2") != NULL, "busy, point 2: %s", s_line);
    CHECK(strstr(s_line, "\"model\":\"Demo \\\"A\\\"\"") != NULL, "name escaped: %s", s_line);
    CHECK(chartlink_hb_line(s_line, 20, 1234, &st, &r) == 0 && s_line[0] == '\0', "too small: 0");
}

static void test_pt(void)
{
    inspect_recipe_t r;
    inspect_status_t st;
    inspect_curve_t c;
    memset(&st, 0, sizeof(st));
    recipe(&r);
    const press_t p = press_of(0);
    curve_at(&c, &p, &r.pt[0].press, 800.0f); /* half way in */
    size_t n = chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(n > 0 && s_line[n - 1] == '\n' && strlen(s_line) == n, "pt line ends with LF");
    CHECK(strstr(s_line, "\"at_end\":null,\"back\":null") != NULL, "not at End yet: null");
    CHECK(strstr(s_line, "\"step\":200.0,\"nz\":5,\"zin\":3") != NULL, "zone step 0.2 mm at 1 mm/s = 200 ms");
    CHECK(strstr(s_line, "\"zmin\":[90.0,20.0,140.0,60.0,0.0]") != NULL, "zone limits");
    CHECK(strstr(s_line, "\"zms\":[700.0,900.0,1100.0,1500.0,1700.0]") != NULL, "zone times");
    CHECK(strstr(s_line, "\"release\":[null,null") != NULL, "no release yet");
    CHECK(strstr(s_line, "\"zmm\":[0.200,0.400,0.600,0.400,0.200]") != NULL, "zone positions, mm past Start");
    CHECK(strstr(s_line, "\"zgf\":[null,null,null,null,null]") != NULL, "no zone force before a result");
    CHECK(strstr(s_line, "\"pos\":[-0.494,") != NULL, "position of the first bin: 0.5 mm before Start");
    st.res[0].n_zones = 5;
    st.res[0].zone_have = 0x05;
    st.res[0].zone_gf[0] = 123.4f;
    st.res[0].zone_gf[2] = 222.2f;
    chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(strstr(s_line, "\"zgf\":[123.4,null,222.2,null,null]") != NULL, "zone force where measured");
    st.res[0].n_zones = 3;
    chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(strstr(s_line, "\"zgf\":[null,null,null,null,null]") != NULL, "none from a result of other zones");
    CHECK(chartlink_pt_line(s_line, sizeof(s_line), 3, &r, &st, &c) == 0, "point out of range: 0");
    CHECK(chartlink_pt_line(s_line, 100, 0, &r, &st, &c) == 0, "too small: 0");

    /* the longest line fits */
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        c.press[b] = -1e9f;
        c.release[b] = 1e9f;
        c.pos[b] = -1e9f;
    }
    for (int z = 0; z < INSPECT_ZONES_MAX; z++) {
        c.zone_ms[z] = -1e9f;
    }
    for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
        r.pt[0].press.zone[z] = (inspect_zone_t){-1e9f, 1e9f};
    }
    r.pt[0].press.n_zones = INSPECT_ZONES_N_MAX;
    r.pt[0].press.stop_gf = -1e9f;
    memset(r.pt[0].name, 0x01, sizeof(r.pt[0].name)); /* escaped as \u0001: 6 times as long */
    c.end_ms = c.at_end_ms = c.back_ms = INFINITY;
    st.res[0].contact_mm = st.res[0].limit_mm = st.res[0].peak_gf = -1e9f;
    st.res[0].n_zones = INSPECT_ZONES_MAX;
    st.res[0].zone_have = 0xFFFF;
    for (int z = 0; z < INSPECT_ZONES_MAX; z++) {
        st.res[0].zone_gf[z] = -1e9f;
    }
    n = chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(n > 0, "the longest line fits in CHARTLINK_LINE_MAX (%u)", (unsigned)CHARTLINK_LINE_MAX);
    CHECK(strstr(s_line, "\"press\":[-99999.0,") != NULL && strstr(s_line, "\"end\":null") != NULL &&
              strstr(s_line, "\"pos\":[-999.000,") != NULL,
          "clamped, infinity is null");
    printf("chart_test: longest pt line %u bytes\n", (unsigned)n);
}

/* ---- Demo stream ---- */

static void demo(const char *path)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        printf("cannot write %s\n", path);
        s_fail++;
        return;
    }
    static inspect_recipe_t r;
    static inspect_status_t st;
    static inspect_curve_t c[3];
    recipe(&r);
    uint32_t ms = 0;
    for (int cycle = 0; cycle < 2; cycle++) {
        memset(&st, 0, sizeof(st));
        memset(c, 0, sizeof(c));
        st.busy = true;
        for (int i = 0; i < 3; i++) {
            st.point = (int8_t)i;
            const press_t p = press_of(i);
            for (float now = 0.0f;; now += 200.0f) {
                curve_at(&c[i], &p, &r.pt[i].press, now);
                const bool last = now >= p.end_ms;
                if (last) {
                    inspect_result_t *res = &st.res[i];
                    res->status = INSPECT_RES_DONE;
                    res->n_zones = r.pt[i].press.n_zones;
                    res->verdict = i == 2 ? INSPECT_V_NG : INSPECT_V_OK; /* P3 presses too hard */
                    res->zone_bad = i == 2 ? 0x07 : 0;
                    for (int z = 0; z < res->n_zones; z++) {
                        const inspect_curve_t *cc = &c[i];
                        const int b = (int)(cc->zone_ms[z] / cc->bin_ms);
                        res->zone_have |= (uint16_t)(1u << z);
                        res->zone_gf[z] = isnan(cc->press[b]) ? cc->release[b] : cc->press[b];
                    }
                    st.busy = i < 2;
                    st.point = (int8_t)(i < 2 ? i + 1 : -1);
                }
                chartlink_hb_line(s_line, sizeof(s_line), ms, &st, &r);
                fputs(s_line, f);
                for (int k = 0; k < 3; k++) {
                    chartlink_pt_line(s_line, sizeof(s_line), k, &r, &st, &c[k]);
                    fputs(s_line, f);
                }
                fputs("{\"t\":\"wait\",\"ms\":200}\n", f);
                ms += 200;
                if (last) {
                    break;
                }
            }
        }
        fputs("{\"t\":\"wait\",\"ms\":3000}\n", f);
        ms += 3000;
    }
    fclose(f);
    printf("chart_test: demo stream in %s\n", path);
}

int main(int argc, char **argv)
{
    test_hb();
    test_pt();
    if (argc > 1) {
        s_line[0] = '\0';
        demo(argv[1]);
    }
    printf("chart_test: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
