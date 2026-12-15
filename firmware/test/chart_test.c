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
    float fall;                                  /* the click falls from 150 gf by this */
    float back_speed;                            /* mm/ms backing off (Click: fast) */
} press_t;

/* Force at a depth past the contact, mm: rises to 150 gf at 0.25 mm, the click drops it by `fall` until
 * 0.33 mm, then it rises again */
static float button_gf(float d, float scale, float fall)
{
    float f;
    if (d <= 0.0f) {
        f = 0.0f;
    } else if (d < 0.25f) {
        f = 600.0f * d;
    } else if (d < 0.33f) {
        f = 150.0f - fall / 0.08f * (d - 0.25f);
    } else {
        f = 150.0f - fall + 1000.0f * (d - 0.33f);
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
    return (p->at_end_ms - p->contact_ms) * p->speed - (t - p->back_ms) * p->back_speed;
}

/* Small noise, the same every run */
static float noise(int b)
{
    return 1.5f * sinf((float)b * 2.3f) + 0.8f * sinf((float)b * 7.1f);
}

/* The curve as far as `now` ms */
static void curve_at(inspect_curve_t *c, const press_t *p, float now)
{
    memset(c, 0, sizeof(*c));
    c->bin_ms = 1.25f * p->end_ms / (float)INSPECT_CURVE_BINS;
    c->end_ms = p->end_ms;
    c->at_end_ms = now >= p->at_end_ms ? p->at_end_ms : NAN;
    c->back_ms = now >= p->back_ms ? p->back_ms : NAN;
    c->click_ms[0] = NAN;
    c->click_ms[1] = NAN;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const float t = ((float)b + 0.5f) * c->bin_ms;
        const bool have = t <= now && t <= p->end_ms;
        const float d = depth(p, t);
        const bool back = t >= p->back_ms;
        float f = button_gf(d, p->scale, p->fall) * (back ? 0.75f : 1.0f) + noise(b);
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
    }
}

static press_t press_of(int i)
{
    /* standby 0.5 mm before the contact at 1 mm/s; End 0.6 mm past it; the release as long */
    const press_t p = {500.0f, 1100.0f, 1300.0f, 2400.0f, 0.001f, i == 2 ? 1.35f : i == 1 ? 0.95f : 1.0f, 70.0f, 0.001f};
    return p;
}

/* The demo: P1 Click (falls 20 %, stops 0.35 mm past the contact, backs off fast), P2 Linear (1 mm past the
 * contact, 200 ms dwell), P3 Click falling 47 % (NG) */
static press_t demo_press(int i)
{
    if (i == 1) {
        const press_t p = {500.0f, 1500.0f, 1700.0f, 3200.0f, 0.001f, 0.95f, 70.0f, 0.001f};
        return p;
    }
    const press_t p = {500.0f, 850.0f, 850.0f, 900.0f, 0.001f, i == 2 ? 1.35f : 1.0f, i == 2 ? 70.0f : 30.0f, 0.017f};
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
    curve_at(&c, &p, 800.0f); /* half way in */
    size_t n = chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(n > 0 && s_line[n - 1] == '\n' && strlen(s_line) == n, "pt line ends with LF");
    CHECK(strstr(s_line, "\"at_end\":null,\"back\":null") != NULL, "not at End yet: null");
    CHECK(strstr(s_line, "\"release\":[null,null") != NULL, "no release yet");
    CHECK(strstr(s_line, "\"pos\":[-0.494,") != NULL, "position of the first bin: 0.5 mm before Start");
    CHECK(strstr(s_line, "\"contact\":5.0,\"dwell\":200,\"limit\":1000.0,\"mode\":0,\"stroke\":0.600,"
                         "\"cmin\":35.0,\"fmin\":0.0,\"fmax\":0.0,\"cdrop\":10.0,\"crise\":20.0") != NULL,
          "Click: 0.6 mm past the contact, limit 1000 gf, OK from 35 %%, Max Force off, drop 10, rise 20: %s", s_line);
    CHECK(strstr(s_line, "\"nz\"") == NULL && strstr(s_line, "\"zm") == NULL && strstr(s_line, "\"stop\"") == NULL,
          "no zone fields");
    CHECK(strstr(s_line, "\"rmode\":0,\"ck\":0,\"ca\":null,\"cb\":null,\"cpct\":null") != NULL,
          "no click before a result");
    /* the click of the result */
    st.res[0].verdict = INSPECT_V_OK;
    st.res[0].mode = INSPECT_MODE_CLICK;
    st.res[0].click = true;
    st.res[0].click_a_gf = 150.0f;
    st.res[0].click_b_gf = 120.0f;
    st.res[0].click_pct = 20.0f;
    st.res[0].click_a_mm = 0.25f;
    st.res[0].click_b_mm = 0.28f;
    c.click_ms[0] = 750.0f;
    c.click_ms[1] = 780.0f;
    chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(strstr(s_line, "\"rmode\":0,\"ck\":1,\"ca\":150.0,\"cb\":120.0,\"cpct\":20.0,\"camm\":0.250,"
                         "\"cbmm\":0.280,\"cams\":750.0,\"cbms\":780.0") != NULL,
          "the click of the result: A, B, ratio, where and when");
    inspect_press_set_mode(&r.pt[0].press, INSPECT_MODE_LINEAR);
    st.res[0].verdict = INSPECT_V_MEASURED;
    st.res[0].mode = INSPECT_MODE_LINEAR;
    chartlink_pt_line(s_line, sizeof(s_line), 0, &r, &st, &c);
    CHECK(strstr(s_line, "\"mode\":1,\"stroke\":1.000") != NULL &&
              strstr(s_line, "\"rmode\":1,\"ck\":0,\"ca\":null,\"cb\":null,\"cpct\":null") != NULL,
          "Linear: 1 mm past the contact, a result without a click");
    CHECK(chartlink_pt_line(s_line, sizeof(s_line), 3, &r, &st, &c) == 0, "point out of range: 0");
    CHECK(chartlink_pt_line(s_line, 100, 0, &r, &st, &c) == 0, "too small: 0");

    /* the longest line fits */
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        c.press[b] = -1e9f;
        c.release[b] = 1e9f;
        c.pos[b] = -1e9f;
    }
    memset(r.pt[0].name, 0x01, sizeof(r.pt[0].name)); /* escaped as \u0001: 6 times as long */
    c.end_ms = c.at_end_ms = c.back_ms = INFINITY;
    st.res[0].contact_mm = st.res[0].limit_mm = st.res[0].peak_gf = st.res[0].travel_mm = -1e9f;
    st.res[0].mode = INSPECT_MODE_CLICK;
    st.res[0].click_a_gf = st.res[0].click_b_gf = st.res[0].click_pct = -1e9f;
    st.res[0].click_a_mm = st.res[0].click_b_mm = -1e9f;
    c.click_ms[0] = c.click_ms[1] = -1e9f;
    r.pt[0].press.stroke_mm = r.pt[0].press.click_min_pct = -1e9f;
    r.pt[0].press.force_min_gf = r.pt[0].press.force_max_gf = -1e9f;
    r.pt[0].press.click_drop_gf = r.pt[0].press.click_rise_gf = r.pt[0].press.limit_gf = r.pt[0].press.contact_gf = -1e9f;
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
    inspect_press_set_mode(&r.pt[1].press, INSPECT_MODE_LINEAR);
    uint32_t ms = 0;
    for (int cycle = 0; cycle < 2; cycle++) {
        memset(&st, 0, sizeof(st));
        memset(c, 0, sizeof(c));
        st.busy = true;
        for (int i = 0; i < 3; i++) {
            st.point = (int8_t)i;
            const press_t p = demo_press(i);
            for (float now = 0.0f;; now += 200.0f) {
                curve_at(&c[i], &p, now);
                const bool last = now >= p.end_ms;
                if (last) {
                    inspect_result_t *res = &st.res[i];
                    res->status = INSPECT_RES_DONE;
                    res->mode = r.pt[i].press.mode;
                    res->peak_gf = i == 1 ? 0.95f * button_gf(1.0f, 1.0f, 70.0f) : 150.0f * p.scale;
                    res->travel_mm = i == 1 ? 1.0f : 0.35f; /* past the contact (see demo_press) */
                    if (i != 1) { /* A at 0.25 mm, B at 0.33 mm: P1 falls 20 % (NG), P3 47 % (OK; OK from 35 %) */
                        res->click = true;
                        res->click_a_gf = 150.0f * p.scale;
                        res->click_b_gf = (150.0f - p.fall) * p.scale;
                        res->click_pct = 100.0f * p.fall / 150.0f;
                        res->verdict = res->click_pct >= r.pt[i].press.click_min_pct ? INSPECT_V_OK : INSPECT_V_NG;
                        res->click_a_mm = 0.25f;
                        res->click_b_mm = 0.33f;
                        c[i].click_ms[0] = 750.0f;
                        c[i].click_ms[1] = 830.0f;
                    } else {
                        res->verdict = INSPECT_V_MEASURED;
                    }
                    st.busy = i < 2;
                    st.point = (int8_t)(i < 2 ? i + 1 : -1);
                    st.verdict = i < 2 ? INSPECT_V_NONE : INSPECT_V_NG;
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
