/*
 * Inspection sequence (inspect_seq.h). Portable C: no ESP-IDF, no allocation, no blocking.
 *
 * Axis commands are queued by the port and taken by the EtherCAT cycle a moment later, so right
 * after a command the status still shows the axis as it was before. A move counts as taken once
 * the axis' move count goes on (inspect_axis_in_t.moves), however long the step that sent it took:
 * the time of a step is when it began, and a step that ran 63 ms made a move queued at its end look
 * 63 ms old to the next step, before the axis layer had seen it (machine, 2026-12-06). The other
 * waits (enable, homing, stop) ignore the status for CMD_LATENCY_MS after the command; their steps
 * are short.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "inspect_seq.h"

#define CMD_LATENCY_MS     5      /* a queued command shows in the axis status within this time */
#define ENABLE_TIMEOUT_MS  5000
#define HOME_SERVO_MS      3000   /* ORG that switched a servo on homes this long after the servo on: Z
                                     stands a while with its brake open first, as All on, wait, All ORG on
                                     Manual did without trouble (user, 2026-12-13) */
#define HOME_TIMEOUT_MS    130000 /* above the axis layer's own homing time-out (120 s) */
#define STOP_TIMEOUT_MS    6000   /* above the axis layer's stop time-out (5 s) */
#define MOVE_MARGIN_MS     3000
#define TAKE_TIMEOUT_MS    500    /* a move not taken by the axis layer within this is lost */
#define YA_EXACT_UNITS     1      /* cycle: Y and A this close to the point before Impact leaves safe, */
#define YA_EXACT_WAIT_MS   700    /* given this long after the settle time to creep onto the point; */
#define YA_NEAR_UNITS      4      /* then one still this close is left there (the drives' position window
                                     0x6067): a move sent again makes it jerk back first (A, 2026-12-08) */
#define YA_EXACT_TRIES     2      /* one farther off is sent to the point again, at most this often */
#define TOUCH_BACK_MM      2.0f   /* Find contact: Impact backs off this far first, */
#define TOUCH_MM_S         2.0f   /* goes in this fast (a stop 20 ms late is 0.04 mm on the key), */
#define TOUCH_MAX_MM       25.0f  /* this far at most, */
#define TOUCH_MIN_GF       30.0f  /* and touches at the contact force of the point, but not below this: the
                                     moving axis shakes the load cell more than at the measuring speed, and
                                     the guard of the jog must see the probe touch (INSPECT_GUARD_TOUCH_GF) */
#define YA_KNOWN_UNITS     50     /* Y and A this close to the load position or a point of the run start from
                                     where the run goes: they may move with Impact at a Clear */

#define AX_Y INSPECT_AX_Y
#define AX_A INSPECT_AX_A
#define AX_I INSPECT_AX_IMPACT

typedef enum { MV_RUN, MV_DONE, MV_FAIL } mv_res_t;

/* ---- Small helpers ---- */

static uint32_t since(const inspect_seq_t *s, uint32_t t)
{
    return s->now - t; /* wraps correctly */
}

/* Second half of a hold or release by hand (inspect_seq_hold): fix on, or clamp off, once the first
 * solenoid had its time. */
static void hand_step(inspect_seq_t *s)
{
    if (s->hand && since(s, s->hand_t) >= s->hand_ms) {
        *(s->hand_on ? &s->st.fix : &s->st.clamp) = s->hand_on;
        s->hand = false;
    }
}

static void go(inspect_seq_t *s, uint8_t state)
{
    s->st.state = state;
    s->t_state = s->now;
    s->entered = false;
    if (s->hist_n < INSPECT_HIST_LEN) {
        s->hist[s->hist_n] = state;
        s->hist_t[s->hist_n] = s->now;
        s->hist_n++;
    }
}

static int64_t dist(int32_t a, int32_t b)
{
    const int64_t d = (int64_t)a - b;
    return d < 0 ? -d : d;
}

static bool at(const inspect_seq_t *s, const inspect_in_t *in, int ax, int32_t pos)
{
    return dist(in->ax[ax].pos, pos) <= s->sc.ax[ax].inpos;
}

static int32_t mm_to_units(const inspect_seq_t *s, float mm)
{
    const double u = (double)mm * s->sc.impact_units_per_mm;
    return (int32_t)(u < 0 ? u - 0.5 : u + 0.5);
}

static uint32_t mm_s_to_units(const inspect_seq_t *s, float mm_s)
{
    const double u = (double)mm_s * s->sc.impact_units_per_mm;
    return u < 1.0 ? 1u : u > 2.0e9 ? 2000000000u : (uint32_t)(u + 0.5);
}

/* Position `units` further towards the button than `from`. */
static int32_t forward(const inspect_seq_t *s, int32_t from, int32_t units)
{
    const int64_t p = (int64_t)from + (int64_t)units * s->m.impact_dir;
    return p > INT32_MAX ? INT32_MAX : p < INT32_MIN ? INT32_MIN : (int32_t)p;
}

static const inspect_point_t *cur_point(const inspect_seq_t *s)
{
    return &s->r.pt[s->st.point];
}

/* Where Impact waits before a press: approach_mm before Start, never behind safe. */
static int32_t standby_pos(const inspect_seq_t *s, const inspect_point_t *p)
{
    const int32_t start = p->pos[AX_I];
    const int32_t sb = forward(s, start, -mm_to_units(s, s->m.approach_mm));
    return ((int64_t)sb - s->m.safe_impact) * s->m.impact_dir < 0 ? s->m.safe_impact : sb;
}

/* Where the press move is sent: far enough for a contact search_mm (machine) past Start and stroke_mm past
 * it; it is stopped stroke_mm past the contact, or search_mm past Start untouched (press_short). */
static int32_t end_pos(const inspect_seq_t *s, const inspect_point_t *p)
{
    return forward(s, p->pos[AX_I], mm_to_units(s, s->m.search_mm + p->press.stroke_mm));
}

/* Where the press is expected to end, for the size of the curve's bins, with a contact near Start: Click
 * stroke_mm past Start (it stops at the click), Linear 2 x stroke_mm */
static int32_t expect_pos(const inspect_seq_t *s, const inspect_point_t *p)
{
    const float k = p->press.mode == INSPECT_MODE_CLICK ? 1.0f : 2.0f;
    return forward(s, p->pos[AX_I], mm_to_units(s, k * p->press.stroke_mm));
}

/* `pos` lies deeper than `ref` (further towards the button). */
static bool deeper(const inspect_seq_t *s, int32_t pos, int32_t ref)
{
    return ((int64_t)pos - ref) * s->m.impact_dir > 0;
}

/* ---- Clear far and Clear near (inspect_recipe.h) ---- */

/* Where Impact stands while Y and A make the coming move: in a cycle or a dry run with Y and A starting
 * from where the run goes, Clear near for a move chosen for it, else Clear far; safe otherwise, and
 * for a Clear not taught. */
static int32_t travel_pos(const inspect_seq_t *s)
{
    if (!s->clear_ok || !s->ya_known) {
        return s->m.safe_impact;
    }
    if (s->near) {
        return s->m.near_impact;
    }
    return s->m.use_clear ? s->m.clear_impact : s->m.safe_impact;
}

/* Impact stands between safe and `far`, both included (within its in-position window). */
static bool impact_between(const inspect_seq_t *s, const inspect_in_t *in, int32_t far)
{
    const int64_t d = s->m.impact_dir;
    const int64_t p = (int64_t)in->ax[AX_I].pos * d;
    int64_t lo = (int64_t)s->m.safe_impact * d;
    int64_t hi = (int64_t)far * d;
    if (lo > hi) {
        const int64_t t = lo;
        lo = hi;
        hi = t;
    }
    return p >= lo - s->sc.ax[AX_I].inpos && p <= hi + s->sc.ax[AX_I].inpos;
}

/* The machine has this axis: the phone button machine has no A (inspect_recipe.h) */
static bool fitted(const inspect_seq_t *s, int ax)
{
    return inspect_axis_fitted(&s->m, ax);
}

static bool near_ya(const inspect_seq_t *s, const inspect_in_t *in, int32_t y, int32_t a)
{
    return dist(in->ax[AX_Y].pos, y) <= YA_KNOWN_UNITS &&
           (!fitted(s, AX_A) || dist(in->ax[AX_A].pos, a) <= YA_KNOWN_UNITS);
}

/* Y and A stand at the load position or at a point this run visits. */
static bool ya_at_known(const inspect_seq_t *s, const inspect_in_t *in)
{
    if (near_ya(s, in, s->m.load_pos[0], s->m.load_pos[1])) {
        return true;
    }
    for (int i = 0; i < s->r.n_points; i++) {
        const bool visits = s->rq.point >= 0 ? i == s->rq.point : s->r.pt[i].enabled;
        if (visits && near_ya(s, in, s->r.pt[i].pos[AX_Y], s->r.pt[i].pos[AX_A])) {
            return true;
        }
    }
    return false;
}

/* ---- Force curve of the press, against time ---- */

static void curve_clear(inspect_curve_t *c)
{
    for (int i = 0; i < INSPECT_CURVE_BINS; i++) {
        c->press[i] = NAN;
        c->release[i] = NAN;
        c->pos[i] = NAN;
    }
    c->click_ms[0] = NAN;
    c->click_ms[1] = NAN;
    c->bin_ms = 0.0f;
    c->end_ms = 0.0f;
    c->at_end_ms = NAN;
    c->back_ms = NAN;
    c->seq++;
}

/* Distance between two Impact positions, mm */
static float gap_mm(const inspect_seq_t *s, int32_t a, int32_t b)
{
    return (float)(fabs((double)a - (double)b) / s->sc.impact_units_per_mm);
}

/* Time Impact needs for `mm` at the measuring speed of point p, ms */
static float press_ms(const inspect_point_t *p, float mm)
{
    return mm / p->press.press_mm_s * 1000.0f;
}

/* ms since the press started (time 0 of the curve) */
static float curve_ms(const inspect_seq_t *s, uint32_t t_us)
{
    return (float)(int32_t)(t_us - s->curve_t0) / 1000.0f;
}

/* Start the curve of the current point as its press starts from the standby (time 0), after
 * press_begin. The bins cover the expected press - in to End (expect_pos), the dwell, back to the
 * standby - with a quarter to spare; a longer one halves them (curve_halve). The end of the release is
 * expected from the measuring speed until it is seen. */
static void curve_begin(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    const inspect_press_t *q = &p->press;
    const int32_t sb = standby_pos(s, p), end = expect_pos(s, p);
    curve_clear(c);
    s->curve_t0 = in->t_us;
    memset(s->curve_n, 0, sizeof(s->curve_n));
    memset(s->curve_back, 0, sizeof(s->curve_back));
    memset(s->curve_pn, 0, sizeof(s->curve_pn));
    const float t_end = press_ms(p, gap_mm(s, sb, end));
    /* Click backs off fast, without a dwell: a fifth of the way in is plenty for it */
    const float t_all = q->mode == INSPECT_MODE_CLICK ? 1.2f * t_end : 2.0f * t_end + (float)q->dwell_ms;
    c->bin_ms = 1.25f * t_all / (float)INSPECT_CURVE_BINS;
    c->end_ms = t_all;
}

/* Mean of two bin values (NAN: none), weighted by their samples */
static float mean2(float a, uint32_t na, float b, uint32_t nb)
{
    if (isnan(a)) {
        return b;
    }
    if (isnan(b)) {
        return a;
    }
    na = na ? na : 1;
    nb = nb ? nb : 1;
    return (float)(((double)a * na + (double)b * nb) / (double)(na + nb));
}

/* The press went on past the bins (a late contact): every two bins become one, twice as long. */
static void curve_halve(inspect_seq_t *s)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    for (int i = 0; i < INSPECT_CURVE_BINS / 2; i++) {
        const int a = 2 * i, b = a + 1;
        /* curve_n counts the samples of the array curve_back names; the other one has at least one */
        const uint32_t pa = s->curve_back[a] ? 1 : s->curve_n[a], pb = s->curve_back[b] ? 1 : s->curve_n[b];
        const uint32_t ra = s->curve_back[a] ? s->curve_n[a] : 1, rb = s->curve_back[b] ? s->curve_n[b] : 1;
        c->press[i] = mean2(c->press[a], pa, c->press[b], pb);
        c->release[i] = mean2(c->release[a], ra, c->release[b], rb);
        c->pos[i] = mean2(c->pos[a], s->curve_pn[a], c->pos[b], s->curve_pn[b]);
        const uint8_t back = s->curve_back[b]; /* the later one: where new samples of this time go */
        uint32_t n = (s->curve_back[a] == back ? s->curve_n[a] : 0) + s->curve_n[b];
        s->curve_n[i] = (uint16_t)(n < UINT16_MAX ? n : UINT16_MAX);
        s->curve_back[i] = back;
        n = (uint32_t)s->curve_pn[a] + s->curve_pn[b];
        s->curve_pn[i] = (uint16_t)(n < UINT16_MAX ? n : UINT16_MAX);
    }
    for (int i = INSPECT_CURVE_BINS / 2; i < INSPECT_CURVE_BINS; i++) {
        c->press[i] = NAN;
        c->release[i] = NAN;
        c->pos[i] = NAN;
        s->curve_n[i] = 0;
        s->curve_back[i] = 0;
        s->curve_pn[i] = 0;
    }
    c->bin_ms *= 2.0f;
    c->seq++;
}

/* A load-cell sample taken at t_us into its bin: the average of the samples there. A bin Impact
 * passes in and back (the turn at End) starts over on the way back, in release[]. */
static void curve_put(inspect_seq_t *s, uint32_t t_us, float gf, int32_t pos, bool back)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    const float ms = curve_ms(s, t_us);
    if (ms < 0.0f || !(c->bin_ms > 0.0f)) {
        return;
    }
    int b = (int)(ms / c->bin_ms);
    for (int k = 0; b >= INSPECT_CURVE_BINS && k < 8; k++) { /* 8 halvings: 256 x as long as expected */
        curve_halve(s);
        b = (int)(ms / c->bin_ms);
    }
    if (b >= INSPECT_CURVE_BINS) {
        return;
    }
    if (s->curve_back[b] != (uint8_t)back) {
        s->curve_back[b] = (uint8_t)back;
        s->curve_n[b] = 0;
    }
    float *v = back ? &c->release[b] : &c->press[b];
    const uint16_t n = s->curve_n[b] < UINT16_MAX ? (uint16_t)(s->curve_n[b] + 1) : s->curve_n[b];
    *v = n == 1 || isnan(*v) ? gf : *v + (gf - *v) / (float)n;
    s->curve_n[b] = n;
    /* the Impact position, mm past the taught Start: the average of every sample of the bin */
    const float mm = (float)((double)((int64_t)pos - cur_point(s)->pos[AX_I]) * s->m.impact_dir /
                             s->sc.impact_units_per_mm);
    const uint16_t pn = s->curve_pn[b] < UINT16_MAX ? (uint16_t)(s->curve_pn[b] + 1) : s->curve_pn[b];
    c->pos[b] = pn == 1 || isnan(c->pos[b]) ? mm : c->pos[b] + (mm - c->pos[b]) / (float)pn;
    s->curve_pn[b] = pn;
    if (ms > c->end_ms) {
        c->end_ms = ms;
    }
    c->seq++;
}

typedef enum { WAY_IN, WAY_END, WAY_BACK } way_t; /* pressing, at End (dwell), releasing */

/* ---- The samples of the press: into the curve, and into the trace if there is one ---- */

static void press_begin(inspect_seq_t *s, const inspect_in_t *in)
{
    s->trace_n = 0;
    s->trace_full = false;
    s->trace_on = s->trace != NULL && s->trace_cap > 0;
    s->tr_t = in->t_us; /* the samples of this step are from before the move */
    s->tr_pos = in->ax[AX_I].pos;
}

/* Samples since the last step, each at the Impact position of its time: linear between the
 * positions of the last step and of this one; into the curve. A load cell without a
 * sample stream gives the filtered force of the step instead. The trace takes the way in and the
 * dwell. */
static void press_feed(inspect_seq_t *s, const inspect_in_t *in, way_t way)
{
    if (in->t_us == s->tr_t) {
        return; /* this step is in already (two states in one step) */
    }
    const int32_t pos = in->ax[AX_I].pos;
    if (in->force_ok && in->samples == NULL) {
        curve_put(s, in->t_us, in->force_gf, pos, way == WAY_BACK);
    }
    const double span = (double)(int32_t)(in->t_us - s->tr_t);
    for (int i = 0; i < in->n_samples && in->force_ok; i++) {
        double f = span > 0 ? (double)(int32_t)(in->samples[i].t_us - s->tr_t) / span : 1.0;
        f = f < 0 ? 0 : f > 1 ? 1 : f;
        const int32_t sp = (int32_t)lround(s->tr_pos + ((double)pos - s->tr_pos) * f);
        curve_put(s, in->samples[i].t_us, in->samples[i].gf, sp, way == WAY_BACK);
        if (!s->trace_on || way == WAY_BACK) {
            continue;
        }
        if (s->trace_n >= s->trace_cap) {
            s->trace_full = true;
            continue;
        }
        inspect_trace_pt_t *t = &s->trace[s->trace_n++];
        t->pos = sp;
        t->gf = in->samples[i].gf;
        t->ms = curve_ms(s, in->samples[i].t_us);
    }
    s->tr_t = in->t_us;
    s->tr_pos = pos;
}

/* ---- Click: the top A, the click, the bottom B, the force rising again ---- */

enum { CK_RISE, CK_FALL, CK_DONE };

static void click_reset(inspect_seq_t *s)
{
    s->ck_phase = CK_RISE;
    s->ck_a = 0.0f;
    s->ck_b = 0.0f;
    s->ck_a_pos = 0;
    s->ck_b_pos = 0;
    s->ck_a_ms = NAN;
    s->ck_b_ms = NAN;
}

/* The next force of the way in past the contact, at Impact position `pos`, `ms` on the curve. */
static void click_put(inspect_seq_t *s, const inspect_press_t *q, float gf, int32_t pos, float ms)
{
    switch (s->ck_phase) {
    case CK_RISE:
        if (isnan(s->ck_a_ms) || gf > s->ck_a) {
            s->ck_a = gf;
            s->ck_a_pos = pos;
            s->ck_a_ms = ms;
        } else if (gf <= s->ck_a - q->click_drop_gf) {
            s->ck_phase = CK_FALL; /* the click */
            s->ck_b = gf;
            s->ck_b_pos = pos;
            s->ck_b_ms = ms;
        }
        break;
    case CK_FALL:
        if (gf < s->ck_b) {
            s->ck_b = gf;
            s->ck_b_pos = pos;
            s->ck_b_ms = ms;
        } else if (gf >= s->ck_b + q->click_rise_gf) {
            s->ck_phase = CK_DONE; /* risen again: the button bottoms out, B is found */
        }
        break;
    default:
        break;
    }
}

/* mm past the taught Start of point p, + = deeper */
static float past_start_mm(const inspect_seq_t *s, const inspect_point_t *p, int32_t pos)
{
    return (float)((double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
}

/* A (i 0) or B (i 1) of the click into the curve: a bin holds the average of its samples, which cuts off
 * the top and the bottom of a click; their bins take A and B (the smoothed force of the trace), and their
 * times the middle of the bin, so the marks sit on the line (user, 2026-12-08: the dots were beside it). */
static void curve_mark(inspect_curve_t *c, int i, bool on, float ms, float gf)
{
    c->click_ms[i] = NAN;
    if (!on || isnan(ms) || !(c->bin_ms > 0.0f)) {
        return;
    }
    const int b = (int)(ms / c->bin_ms);
    if (b < 0 || b >= INSPECT_CURVE_BINS || isnan(c->press[b])) {
        c->click_ms[i] = ms;
        return;
    }
    c->press[b] = gf;
    c->click_ms[i] = ((float)b + 0.5f) * c->bin_ms;
}

/* Whether the top A of a click lies within the point's range (a bound of 0 is not judged) */
static bool force_in_range(const inspect_press_t *q, float a)
{
    return !(q->force_min_gf > 0.0f && !(a >= q->force_min_gf)) && !(q->force_max_gf > 0.0f && !(a <= q->force_max_gf));
}

/* The result of a Click press: OK with a click whose ratio lies within click_min_pct .. click_max_pct and whose
 * top A lies within force_min_gf .. force_max_gf */
static void judge_click(inspect_seq_t *s, const inspect_point_t *p, inspect_result_t *res)
{
    const inspect_press_t *q = &p->press;
    const bool top = s->contact && !isnan(s->ck_a_ms);
    res->click = top && s->ck_phase != CK_RISE;
    res->click_a_gf = top ? s->ck_a : NAN;
    res->click_a_mm = top ? past_start_mm(s, p, s->ck_a_pos) : NAN;
    res->click_b_gf = res->click ? s->ck_b : NAN;
    res->click_b_mm = res->click ? past_start_mm(s, p, s->ck_b_pos) : NAN;
    res->click_pct = res->click && s->ck_a > 0.0f ? 100.0f * (s->ck_a - s->ck_b) / s->ck_a : NAN;
    inspect_curve_t *c = &s->curve[s->st.point];
    curve_mark(c, 0, top, s->ck_a_ms, s->ck_a);
    curve_mark(c, 1, res->click, s->ck_b_ms, s->ck_b);
    c->seq++;
    res->verdict = res->click && inspect_press_rate_ok(q, res->click_pct) && force_in_range(q, res->click_a_gf)
                       ? INSPECT_V_OK
                       : INSPECT_V_NG;
}

static void judge(inspect_seq_t *s, const inspect_point_t *p, inspect_result_t *res)
{
    if (res->verdict == INSPECT_V_NG) {
        return; /* an earlier press of this point: keep what was wrong */
    }
    res->mode = p->press.mode;
    res->stroke_mm = p->press.stroke_mm;
    res->no_contact = !s->contact;
    if (p->press.mode == INSPECT_MODE_CLICK) {
        judge_click(s, p, res);
    } else {
        res->verdict = INSPECT_V_MEASURED; /* Linear: the customer judges */
    }
    if (!s->contact) {
        res->verdict = INSPECT_V_NG;
    }
}

/* Smooth the trace (Savitzky-Golay, quadratic, centred: no lag, a rounded peak keeps its height),
 * then take the contact, travel and peak from it. Nothing changes if the trace is
 * missing or too short: the step-by-step values stay. */
static void trace_analyze(inspect_seq_t *s, const inspect_point_t *p, inspect_result_t *res)
{
    s->trace_on = false;
    const int n = (int)s->trace_n;
    if (s->trace == NULL || s->trace_full || n < 2 * INSPECT_TRACE_HALF + 1) {
        return;
    }
    inspect_trace_pt_t *t = s->trace;
    for (int i = 0; i < n; i++) {
        int m = INSPECT_TRACE_HALF;
        m = i < m ? i : m;
        m = n - 1 - i < m ? n - 1 - i : m; /* narrower at the ends */
        if (m < 2) {
            t[i].sm = t[i].gf; /* a quadratic through 3 points is the points */
            continue;
        }
        /* c_k = 3 (3m^2 + 3m - 1 - 5k^2) / ((2m + 3)(2m + 1)(2m - 1)). In float, which the chip
           computes in hardware: in double (emulated) 2300 samples took tens of ms. Off by about
           0.001 gf at 2000 gf. */
        const int base = 3 * m * m + 3 * m - 1;
        float acc = 0.0f;
        for (int k = -m; k <= m; k++) {
            acc += (float)(base - 5 * k * k) * t[i + k].gf;
        }
        t[i].sm = acc * 3.0f / (float)((2 * m + 3) * (2 * m + 1) * (2 * m - 1));
    }
    float peak = t[0].sm;
    int contact = -1;
    for (int i = 0; i < n; i++) {
        peak = t[i].sm > peak ? t[i].sm : peak;
        if (contact < 0 && t[i].sm >= p->press.contact_gf) {
            contact = i;
        }
    }
    if (contact < 0) {
        return; /* the filtered force saw a contact the smoothed one does not: keep that */
    }
    int32_t cpos = t[contact].pos;
    if (contact > 0 && t[contact].sm > t[contact - 1].sm) {
        const double f = (p->press.contact_gf - t[contact - 1].sm) / (double)(t[contact].sm - t[contact - 1].sm);
        cpos = (int32_t)lround(t[contact - 1].pos + ((double)t[contact].pos - t[contact - 1].pos) * f);
    }
    const double upm = s->sc.impact_units_per_mm;
    if (p->press.mode == INSPECT_MODE_CLICK) {
        /* A and B again, on the smoothed force from the contact on; if it finds no click where the filtered
           force saw one, the live values stay */
        const uint8_t ph = s->ck_phase;
        const float a = s->ck_a, b = s->ck_b, ams = s->ck_a_ms, bms = s->ck_b_ms;
        const int32_t apos = s->ck_a_pos, bpos = s->ck_b_pos;
        click_reset(s);
        for (int i = contact; i < n && s->ck_phase != CK_DONE; i++) {
            click_put(s, &p->press, t[i].sm, t[i].pos, t[i].ms);
        }
        if (s->ck_phase == CK_RISE && ph != CK_RISE) {
            s->ck_phase = ph;
            s->ck_a = a;
            s->ck_b = b;
            s->ck_a_ms = ams;
            s->ck_b_ms = bms;
            s->ck_a_pos = apos;
            s->ck_b_pos = bpos;
        }
    }
    s->contact = true;
    s->contact_pos = cpos;
    s->peak_gf = peak;
    res->contact_pos = cpos;
    res->contact_mm = (float)((double)((int64_t)cpos - p->pos[AX_I]) * s->m.impact_dir / upm);
    res->travel_mm = (float)((double)((int64_t)t[n - 1].pos - cpos) * s->m.impact_dir / upm);
}

static bool pressing_state(uint8_t state)
{
    return state >= INSPECT_ST_PRESS && state <= INSPECT_ST_RELEASE;
}

/* ---- Ending a run ---- */

static void stop_all(inspect_seq_t *s)
{
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        if (fitted(s, i)) {
            (void)s->port.stop(s->port.ctx, i);
        }
        s->mv[i].active = false;
    }
}

static bool impact_can_move(const inspect_in_t *in)
{
    const inspect_axis_in_t *a = &in->ax[AX_I];
    return in->bus_ok && a->present && a->enabled && !a->fault && a->homed;
}

/* Stop the axes; then Impact goes back to safe if it still can; then ERROR. The first error wins. */
static void fail_axis(inspect_seq_t *s, const inspect_in_t *in, uint8_t err, int axis, uint8_t axis_error)
{
    if (!s->st.busy) {
        return;
    }
    if (s->pending_err == INSPECT_ERR_NONE) {
        s->pending_err = err;
        s->pending_axis = (int8_t)axis;
        s->pending_axis_error = axis_error;
        s->pending_state = s->st.state;
        if (s->st.run == INSPECT_RUN_CYCLE && s->st.point >= 0) {
            s->st.res[s->st.point].status = INSPECT_RES_FAILED;
        }
    }
    /* No second try if the recovery itself failed; never after homing (positions unknown). */
    s->recover = s->st.state != INSPECT_ST_RECOVER && s->st.state != INSPECT_ST_STOPPING && !s->homes &&
                 impact_can_move(in);
    stop_all(s);
    go(s, INSPECT_ST_STOPPING);
}

static void fail(inspect_seq_t *s, const inspect_in_t *in, uint8_t err, int axis)
{
    fail_axis(s, in, err, axis, 0);
}

static void finish(inspect_seq_t *s, bool done)
{
    s->st.busy = false;
    s->st.done = done;
    s->st.run_ms = since(s, s->t_run);
    s->stop_req = false;
    if (s->pending_err != INSPECT_ERR_NONE) {
        s->st.error = s->pending_err;
        s->st.err_axis = s->pending_axis;
        s->st.axis_error = s->pending_axis_error;
        s->st.done = false;
        go(s, INSPECT_ST_ERROR);
        return;
    }
    if (done && s->st.run == INSPECT_RUN_CYCLE) {
        /* NG if a point is; else OK if a (Click) point is; else Measured (Linear points only: the customer
           judges them) */
        bool ng = false, ok = false, measured = false;
        for (int i = 0; i < s->r.n_points; i++) {
            const inspect_result_t *res = &s->st.res[i];
            if (res->status != INSPECT_RES_DONE) {
                continue;
            }
            ng = ng || res->verdict == INSPECT_V_NG;
            ok = ok || res->verdict == INSPECT_V_OK;
            measured = measured || res->verdict == INSPECT_V_MEASURED;
        }
        const uint8_t v = ng ? INSPECT_V_NG : ok ? INSPECT_V_OK : measured ? INSPECT_V_MEASURED : INSPECT_V_OK;
        s->st.verdict = v;
        if (s->rq.point < 0) {
            s->st.n_ok += v == INSPECT_V_OK;
            s->st.n_ng += v == INSPECT_V_NG;
            s->st.tact_ms = s->st.run_ms;
        }
        if (!s->st.test) {
            s->st.cycles++;
        }
    }
    go(s, INSPECT_ST_IDLE);
}

/* ---- Moves ---- */

static bool mv_send(inspect_seq_t *s, const inspect_in_t *in, int ax, int32_t pos, uint32_t vel)
{
    if (!fitted(s, ax)) {
        s->mv[ax].active = false; /* nothing to move: mv_poll() says done */
        return true;
    }
    const inspect_axis_scale_t *sc = &s->sc.ax[ax];
    if (vel < 1) {
        vel = 1;
    }
    const uint32_t acc = sc->acc ? sc->acc : 1;
    const uint32_t dec = sc->dec ? sc->dec : 1;
    if (!s->port.move(s->port.ctx, ax, pos, vel, acc, dec)) {
        fail(s, in, INSPECT_ERR_COMMAND, ax);
        return false;
    }
    /* Twice the time of the move at that speed plus its ramps, and a margin. */
    const double t_ms = 1000.0 * ((double)dist(pos, in->ax[ax].pos) / vel + (double)vel / acc + (double)vel / dec);
    inspect_move_t *mv = &s->mv[ax];
    mv->active = true;
    mv->taken = false;
    mv->target = pos;
    mv->moves = in->ax[ax].moves;
    mv->t_sent = s->now;
    mv->timeout_ms = t_ms > 1.0e9 ? 2000000000u : (uint32_t)(2.0 * t_ms) + MOVE_MARGIN_MS;
    return true;
}

static mv_res_t mv_poll(inspect_seq_t *s, const inspect_in_t *in, int ax)
{
    inspect_move_t *mv = &s->mv[ax];
    const inspect_axis_in_t *a = &in->ax[ax];
    if (!mv->active) {
        return MV_DONE;
    }
    if (!mv->taken) {
        /* Until the move count goes on, the status is from before the move. */
        if (a->moves != mv->moves) {
            mv->taken = true;
        } else if (a->error && since(s, mv->t_sent) >= CMD_LATENCY_MS) {
            fail_axis(s, in, INSPECT_ERR_AXIS_ERROR, ax, a->error); /* refused (busy, servo off) */
            return MV_FAIL;
        } else if (since(s, mv->t_sent) > TAKE_TIMEOUT_MS) {
            fail(s, in, INSPECT_ERR_COMMAND, ax);
            return MV_FAIL;
        } else {
            return MV_RUN;
        }
    }
    if (a->error) {
        fail_axis(s, in, INSPECT_ERR_AXIS_ERROR, ax, a->error);
        return MV_FAIL;
    }
    if (a->busy) {
        if (since(s, mv->t_sent) > mv->timeout_ms) {
            fail(s, in, INSPECT_ERR_TIMEOUT, ax);
            return MV_FAIL;
        }
        return MV_RUN;
    }
    if (!at(s, in, ax, mv->target)) {
        fail(s, in, INSPECT_ERR_INTERRUPTED, ax); /* halted by someone else */
        return MV_FAIL;
    }
    mv->active = false;
    return MV_DONE;
}

/* Both Y and A: MV_DONE when both arrived. */
static mv_res_t mv_poll_ya(inspect_seq_t *s, const inspect_in_t *in)
{
    const mv_res_t y = mv_poll(s, in, AX_Y);
    if (y == MV_FAIL) {
        return MV_FAIL;
    }
    const mv_res_t a = mv_poll(s, in, AX_A);
    if (a == MV_FAIL) {
        return MV_FAIL;
    }
    return (y == MV_DONE && a == MV_DONE) ? MV_DONE : MV_RUN;
}

/* Y and A may only be commanded while Impact stands between safe and travel_pos() (safe, outside a cycle
 * or a dry run). */
static bool move_ya(inspect_seq_t *s, const inspect_in_t *in, int32_t y, int32_t a)
{
    if (in->ax[AX_I].busy || !impact_between(s, in, travel_pos(s))) {
        fail(s, in, INSPECT_ERR_INTERRUPTED, AX_I);
        return false;
    }
    return mv_send(s, in, AX_Y, y, s->sc.ax[AX_Y].vel) && mv_send(s, in, AX_A, a, s->sc.ax[AX_A].vel);
}

/* Send Y or A, whichever is more than YA_NEAR_UNITS off, to the point again; one nearer is left alone:
 * a move sent to an axis standing near its target makes the drive drop the correction it was making, so
 * the axis first falls back and then creeps on again - A from 1 unit short to 8, back only to 3
 * (2026-12-06), from 2 short to 7 and from 3 to 8 (2026-12-08, the jerk back the user saw from Ready
 * to P1). s->ya_sent tells which went, for the run log. */
static bool resend_ya(inspect_seq_t *s, const inspect_in_t *in)
{
    if (in->ax[AX_I].busy || !impact_between(s, in, travel_pos(s))) {
        fail(s, in, INSPECT_ERR_INTERRUPTED, AX_I);
        return false;
    }
    const inspect_point_t *p = cur_point(s);
    s->ya_sent = 0;
    for (int ax = AX_Y; ax <= AX_A; ax++) {
        if (fitted(s, ax) && dist(in->ax[ax].pos, p->pos[ax]) > YA_NEAR_UNITS) {
            if (!mv_send(s, in, ax, p->pos[ax], s->sc.ax[ax].vel)) {
                return false;
            }
            s->ya_sent |= (uint8_t)(1u << ax);
        }
    }
    return true;
}

/* Y and A must keep the point while the probe is near the button. */
static bool ya_hold(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    for (int ax = AX_Y; ax <= AX_A; ax++) {
        if (fitted(s, ax) && (in->ax[ax].busy || !at(s, in, ax, p->pos[ax]))) {
            fail(s, in, INSPECT_ERR_YA_MOVED, ax);
            return false;
        }
    }
    return true;
}

/* ---- Points ---- */

static int next_point(const inspect_seq_t *s, int after)
{
    if (s->rq.point >= 0) {
        return after < 0 ? s->rq.point : -1;
    }
    for (int i = after + 1; i < s->r.n_points; i++) {
        if (s->r.pt[i].enabled) {
            return i;
        }
    }
    return -1;
}

/* After the last press of a point: the next point, or the end of the cycle. The move to the next one
 * goes by Clear near if the user chose it for that move and the run goes there straight. */
static void advance(inspect_seq_t *s)
{
    const int n = next_point(s, s->st.point);
    const int from = s->st.point;
    s->near_from = (int8_t)(s->clear_ok && s->m.use_near && s->rq.point < 0 && from >= 0 && n == from + 1 &&
                                    inspect_near_used(&s->r, from)
                                ? from
                                : -1);
    if (s->st.point >= 0) {
        s->st.res[s->st.point].ms = since(s, s->t_point);
    }
    s->t_point = s->now;
    if (n >= 0) {
        s->st.point = (int8_t)n;
        s->st.press = 0;
        go(s, INSPECT_ST_RETRACT);
    } else {
        s->st.point = -1; /* a later error is not about the last point */
        go(s, INSPECT_ST_END_RETRACT);
    }
}

/* limit_gf reached while pressing (a Test or a cycle): Impact halts, then RELEASE backs off to standby
 * once Impact stands; the point is NG. */
static void test_limit(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    inspect_result_t *res = &s->st.res[s->st.point];
    const int32_t pos = in->ax[AX_I].pos;
    (void)s->port.stop(s->port.ctx, AX_I);
    s->mv[AX_I].active = false;
    s->halt_first = true;
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!s->contact) { /* the force shot past the contact force and the limit within one step: touched all the same */
        s->contact = true;
        s->contact_pos = pos;
        res->contact_pos = pos;
        res->contact_mm = (float)((double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    }
    res->travel_mm = (float)((double)((int64_t)pos - s->contact_pos) * s->m.impact_dir / s->sc.impact_units_per_mm);
    trace_analyze(s, p, res);
    res->limit_hit = true;
    res->limit_mm = (float)((double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    go(s, INSPECT_ST_RELEASE);
}

/* ---- Watches that run in every state ---- */

#define GRIP_MAX_MS  3000 /* the clamps reach their sensors at most this long after the wait */
#define GRIP_LOST_MS 100  /* a sensor may miss a clamp this long during the cycle */

/* The clamps that do not stand where they should, bit 0 clamp 1, bit 1 clamp 2 */
static uint8_t grip_bad(const inspect_in_t *in, bool on)
{
    uint8_t bad = 0;
    for (int k = 0; k < 2 && in->grip.used; k++) {
        if (in->grip.closed[k] != on || in->grip.open[k] == on) {
            bad |= (uint8_t)(1u << k);
        }
    }
    return bad;
}

static void grip_fail(inspect_seq_t *s, const inspect_in_t *in, uint8_t bad, bool on)
{
    s->gripped = false;
    s->st.grip_bad = bad;
    s->st.grip_on = on;
    fail(s, in, INSPECT_ERR_CLAMP, -1);
}

static bool health(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!in->bus_ok) {
        fail(s, in, INSPECT_ERR_BUS, -1);
        return false;
    }
    const bool init = s->st.run == INSPECT_RUN_INIT && s->st.state == INSPECT_ST_PREPARE;
    const bool enabling = init || (s->st.run == INSPECT_RUN_HOME && s->st.state == INSPECT_ST_PREPARE);
    /* Bringing Impact back to safe after an error only needs Impact: Y or A may be what failed. */
    const bool impact_only = s->st.state == INSPECT_ST_RECOVER;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        const inspect_axis_in_t *a = &in->ax[ax];
        if (!fitted(s, ax) || (impact_only && ax != AX_I)) {
            continue;
        }
        const uint8_t err = !a->present ? INSPECT_ERR_AXIS_MISSING
                            : (a->fault && !(init && s->clearing)) ? INSPECT_ERR_AXIS_FAULT
                            : (!a->enabled && !enabling) ? INSPECT_ERR_AXIS_OFF
                            : INSPECT_ERR_NONE;
        if (err != INSPECT_ERR_NONE) {
            fail(s, in, err, ax);
            return false;
        }
    }
    if (s->gripped && !impact_only) { /* the phone must stay held: air lost, a cylinder pushed back */
        const uint8_t bad = grip_bad(in, true);
        if (!bad) {
            s->t_grip = s->now;
        } else if (since(s, s->t_grip) > GRIP_LOST_MS) {
            grip_fail(s, in, bad, true);
            return false;
        }
    }
    return true;
}

#define HIGH_MAX_MS 500 /* a cycle: X is stopped and backing off, so the force is below 1.5 x the limit again by then */

/* The force while a point is pressed. Above limit_gf the press stops, Impact backs off and the point is NG. Above
 * 1.5 x limit_gf a single point (Test) ends with an error; the cycle over all points does the same as at the limit
 * and goes on with the next point (user, 2026-12-29), unless the force does not fall although Impact backs off. */
static bool press_watch(inspect_seq_t *s, const inspect_in_t *in)
{
    const float limit = cur_point(s)->press.limit_gf;
    const bool high = in->force_gf > 1.5f * limit;
    if (high && !s->high) {
        s->t_high = s->now;
    }
    s->high = high;
    if (high && (s->st.run != INSPECT_RUN_CYCLE || s->rq.point >= 0 || since(s, s->t_high) > HIGH_MAX_MS)) {
        fail(s, in, INSPECT_ERR_OVERLOAD, AX_I);
        return false;
    }
    if (in->force_gf > limit) {
        if (s->st.state != INSPECT_ST_RELEASE) {
            test_limit(s, in); /* stop pressing, back off; backing off may start above the limit */
        } else if (high && !s->st.res[s->st.point].limit_hit) { /* the press had ended, the force shot up after it */
            inspect_result_t *res = &s->st.res[s->st.point];
            res->limit_hit = true;
            res->limit_mm = (float)((double)((int64_t)in->ax[AX_I].pos - cur_point(s)->pos[AX_I]) * s->m.impact_dir /
                                    s->sc.impact_units_per_mm);
        }
        if (in->force_gf > s->peak_gf) {
            s->peak_gf = in->force_gf;
        }
    }
    return true;
}

/* In a cycle over all points: X ran into the key on its fast way to the point, not more than HIT_NEAR_MM before the
 * taught Start (user, 2026-12-29: VOL-DOWN stood 0.65 .. 0.9 mm nearer than taught; the cycle must go on). A force
 * further out is no key: something lies in the way, and that stops the cycle as before. */
#define HIT_NEAR_MM 2.0

static bool hit_near(const inspect_seq_t *s, const inspect_in_t *in)
{
    if (s->st.run != INSPECT_RUN_CYCLE || s->rq.point >= 0 || s->st.point < 0 ||
        (s->st.state != INSPECT_ST_APPROACH && s->st.state != INSPECT_ST_TARE) || !(in->force_gf > s->m.collision_gf)) {
        return false;
    }
    const int64_t before = ((int64_t)s->r.pt[s->st.point].pos[AX_I] - in->ax[AX_I].pos) * s->m.impact_dir;
    return (double)before <= HIT_NEAR_MM * s->sc.impact_units_per_mm;
}

/* The point is NG without a press: X halts now, st_hit() does the rest */
static void hit_begin(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    inspect_result_t *res = &s->st.res[s->st.point];
    const int32_t pos = in->ax[AX_I].pos;
    (void)s->port.stop(s->port.ctx, AX_I);
    s->mv[AX_I].active = false;
    s->contact = true;
    s->contact_pos = pos;
    s->peak_gf = in->force_gf;
    res->contact_pos = pos;
    res->contact_mm = (float)((double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    res->limit_mm = res->contact_mm;
    s->hit_phase = 0;
    go(s, INSPECT_ST_HIT);
}

static bool force_watch(inspect_seq_t *s, const inspect_in_t *in)
{
    if (s->st.run == INSPECT_RUN_HOME) {
        return true;
    }
    if (!in->force_ok) {
        if (s->st.run == INSPECT_RUN_CYCLE || s->st.run == INSPECT_RUN_TOUCH) {
            fail(s, in, INSPECT_ERR_NO_FORCE, -1);
            return false;
        }
        return true;
    }
    if (!s->tared) {
        return true; /* the reading still has its offset */
    }
    if (pressing_state(s->st.state)) {
        return press_watch(s, in);
    }
    s->high = false;
    if (s->st.state == INSPECT_ST_HIT) { /* X halts and backs off; st_hit() checks the force at Ready */
        if (in->force_gf > s->peak_gf) {
            s->peak_gf = in->force_gf;
        }
        return true;
    }
    if (hit_near(s, in)) {
        hit_begin(s, in);
        return true;
    }
    if (s->st.state == INSPECT_ST_TOUCH) {
        if (in->force_gf > cur_point(s)->press.limit_gf) { /* it should have stopped long before */
            fail(s, in, INSPECT_ERR_OVERLOAD, AX_I);
            return false;
        }
    } else if (in->force_gf > s->m.collision_gf) {
        fail(s, in, INSPECT_ERR_COLLISION, AX_I);
        return false;
    }
    return true;
}

/* ---- States ---- */

/* An Init clears errors and drive faults first and waits until they are gone. @return false: not yet, or failed */
static bool init_cleared(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered) {
        s->entered = true;
        s->clearing = true;
        for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
            if (fitted(s, ax) && (in->ax[ax].error || in->ax[ax].fault) && !s->port.clear(s->port.ctx, ax)) {
                fail(s, in, INSPECT_ERR_COMMAND, ax);
                return false;
            }
        }
        return false;
    }
    if (since(s, s->t_state) < CMD_LATENCY_MS) {
        return false;
    }
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        const inspect_axis_in_t *a = &in->ax[ax];
        if (fitted(s, ax) && (a->fault || a->busy)) {
            if ((a->fault && !a->busy) || since(s, s->t_state) > ENABLE_TIMEOUT_MS) { /* the reset did not help */
                fail(s, in, a->fault ? INSPECT_ERR_AXIS_FAULT : INSPECT_ERR_TIMEOUT, ax);
            }
            return false;
        }
    }
    s->clearing = false;
    s->entered = false; /* now the servos, as a homing does it */
    s->t_state = s->now;
    return true;
}

static void st_prepare(inspect_seq_t *s, const inspect_in_t *in)
{
    const bool init = s->st.run == INSPECT_RUN_INIT;
    const bool home = s->st.run == INSPECT_RUN_HOME || init; /* the servos may be off */
    if (init && s->clearing && !init_cleared(s, in)) {
        return;
    }
    if (!s->entered) {
        s->entered = true;
        s->switched_on = false;
        for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
            if (!fitted(s, ax)) {
                continue;
            }
            /* An old error (a jog time-out, a refused command) would look like a failed move. */
            if (in->ax[ax].error && !s->port.clear(s->port.ctx, ax)) {
                fail(s, in, INSPECT_ERR_COMMAND, ax);
                return;
            }
            if (home && !in->ax[ax].enabled) {
                if (!s->port.enable(s->port.ctx, ax)) {
                    fail(s, in, INSPECT_ERR_COMMAND, ax);
                    return;
                }
                s->switched_on = true;
            }
        }
        return;
    }
    if (since(s, s->t_state) < CMD_LATENCY_MS) {
        return;
    }
    bool all_on = true;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        if (!fitted(s, ax)) {
            continue;
        }
        if (in->ax[ax].error) {
            fail_axis(s, in, INSPECT_ERR_AXIS_ERROR, ax, in->ax[ax].error);
            return;
        }
        if (!in->ax[ax].enabled || in->ax[ax].busy) {
            all_on = false;
            if (since(s, s->t_state) > ENABLE_TIMEOUT_MS) {
                fail(s, in, in->ax[ax].enabled ? INSPECT_ERR_TIMEOUT : INSPECT_ERR_AXIS_OFF, ax);
                return;
            }
        }
    }
    if (all_on && !(s->switched_on && since(s, s->t_state) < HOME_SERVO_MS)) {
        const bool hold = s->st.run == INSPECT_RUN_CYCLE || s->st.run == INSPECT_RUN_TOUCH;
        for (int ax = 0; init && ax < INSPECT_AX_COUNT; ax++) {
            s->homes = s->homes || (fitted(s, ax) && !in->ax[ax].homed);
        }
        go(s, s->homes                                   ? INSPECT_ST_HOME_IMPACT
              : hold                                     ? INSPECT_ST_CLAMP
              : init || s->st.run == INSPECT_RUN_BACK    ? INSPECT_ST_END_RETRACT
                                                         : INSPECT_ST_FIRST_TARE);
    }
}

/* Home the axes of `mask` (bit per role) together. */
static mv_res_t home_axes(inspect_seq_t *s, const inspect_in_t *in, unsigned mask)
{
    if (!s->entered) {
        s->entered = true;
        for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
            if ((mask & (1u << ax)) && fitted(s, ax) && !s->port.home(s->port.ctx, ax)) {
                fail(s, in, INSPECT_ERR_COMMAND, ax);
                return MV_FAIL;
            }
        }
        return MV_RUN;
    }
    if (since(s, s->t_state) < CMD_LATENCY_MS) {
        return MV_RUN;
    }
    bool all = true;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        if (!(mask & (1u << ax)) || !fitted(s, ax)) {
            continue;
        }
        const inspect_axis_in_t *a = &in->ax[ax];
        if (a->error) {
            fail_axis(s, in, INSPECT_ERR_AXIS_ERROR, ax, a->error);
            return MV_FAIL;
        }
        if (a->busy) {
            all = false;
            if (since(s, s->t_state) > HOME_TIMEOUT_MS) {
                fail(s, in, INSPECT_ERR_TIMEOUT, ax);
                return MV_FAIL;
            }
        } else if (!a->homed) {
            fail(s, in, INSPECT_ERR_NOT_HOMED, ax); /* halted before it found home */
            return MV_FAIL;
        }
    }
    return all ? MV_DONE : MV_RUN;
}

/* One solenoid of the fixture: switch it, wait, go on. No wait if it already stood that way. */
static void st_fixture(inspect_seq_t *s, bool *out, bool on, uint16_t ms, uint8_t next)
{
    if (!s->entered) {
        s->entered = true;
        if (*out == on) {
            s->t_state = s->now - ms;
        }
        *out = on;
        return;
    }
    if (since(s, s->t_state) < ms) {
        return;
    }
    if (next == INSPECT_ST_IDLE) {
        finish(s, true);
    } else {
        go(s, next);
    }
}

/* INSPECT_HOLD_TOGETHER: both solenoids at once, then the longer of the two waits and the sensors */
static void st_together(inspect_seq_t *s, const inspect_in_t *in, bool on, uint8_t next)
{
    s->gripped = false;
    const uint16_t ms = s->m.clamp_ms > s->m.fix_ms ? s->m.clamp_ms : s->m.fix_ms;
    if (!s->entered && s->st.fix != on) {
        s->st.clamp = !on; /* one of them switches: the wait counts */
    }
    s->st.fix = on;
    if (s->entered && since(s, s->t_state) >= ms) {
        const uint8_t bad = grip_bad(in, on);
        if (bad) {
            if (since(s, s->t_state) >= (uint32_t)ms + GRIP_MAX_MS) {
                grip_fail(s, in, bad, on);
            }
            return;
        }
        s->gripped = on && in->grip.used;
        s->t_grip = s->now;
    }
    st_fixture(s, &s->st.clamp, on, ms, next);
}

static void st_first_tare(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered) {
        s->entered = true;
        if (!in->force_ok) {
            s->t_state = s->now - s->m.tare_ms; /* no load cell (dry run, go-to): nothing to wait for */
        } else {
            s->port.tare(s->port.ctx);
        }
        return;
    }
    if (since(s, s->t_state) < s->m.tare_ms) {
        return;
    }
    s->tared = in->force_ok;
    s->near_from = -1;
    if (s->st.run == INSPECT_RUN_GOTO) {
        s->st.point = s->rq.point;
    } else {
        s->st.point = (int8_t)next_point(s, -1);
        s->st.press = 0;
    }
    s->t_point = s->now;
    go(s, INSPECT_ST_RETRACT);
}

/* Impact to `pos` at the speed of the moves between points; then state `next`. */
static mv_res_t impact_rapid(inspect_seq_t *s, const inspect_in_t *in, int32_t pos)
{
    if (!s->entered) {
        s->entered = true;
        if (!mv_send(s, in, AX_I, pos, s->sc.ax[AX_I].vel)) {
            return MV_FAIL;
        }
    }
    return mv_poll(s, in, AX_I);
}

/* Impact back far enough for Y and A to move: to travel_pos() if it stands in front of it. Already
 * between safe and there, it stays (st_move_ya brings it on to Clear meanwhile). Then state `next`. */
static void st_retract(inspect_seq_t *s, const inspect_in_t *in, uint8_t next)
{
    if (!s->entered) {
        s->ya_known = ya_at_known(s, in);
        s->near = s->near_from >= 0 &&
                  near_ya(s, in, s->r.pt[s->near_from].pos[AX_Y], s->r.pt[s->near_from].pos[AX_A]);
        if (!in->ax[AX_I].busy && impact_between(s, in, travel_pos(s))) {
            go(s, next);
            return;
        }
    }
    if (impact_rapid(s, in, travel_pos(s)) == MV_DONE) {
        go(s, next);
    }
}

/* Y and A to the point (or the load position). With Clear far, Impact goes from safe to Clear far (to
 * the load position: from there to safe) at the same time; it stays between the two all along. By
 * Clear near it stands there. */
static void st_move_ya(inspect_seq_t *s, const inspect_in_t *in, bool to_load, uint8_t next)
{
    if (!s->entered) {
        s->entered = true;
        const int32_t y = to_load ? s->m.load_pos[0] : cur_point(s)->pos[AX_Y];
        const int32_t a = to_load ? s->m.load_pos[1] : cur_point(s)->pos[AX_A];
        if (!move_ya(s, in, y, a)) {
            return;
        }
        const int32_t im = to_load ? s->m.safe_impact : travel_pos(s);
        if (travel_pos(s) != s->m.safe_impact && !at(s, in, AX_I, im) &&
            !mv_send(s, in, AX_I, im, s->sc.ax[AX_I].vel)) {
            return;
        }
    }
    const mv_res_t ya = mv_poll_ya(s, in);
    if (ya == MV_FAIL) {
        return;
    }
    if (mv_poll(s, in, AX_I) == MV_DONE && ya == MV_DONE) {
        if (next == INSPECT_ST_IDLE) {
            finish(s, true);
        } else {
            go(s, next);
        }
    }
}

/* Y or A, whichever is more than `tol` units from the point; -1: neither */
static int ya_off(const inspect_seq_t *s, const inspect_in_t *in, int64_t tol)
{
    const inspect_point_t *p = cur_point(s);
    for (int ax = AX_Y; ax <= AX_A; ax++) {
        if (fitted(s, ax) && dist(in->ax[ax].pos, p->pos[ax]) > tol) {
            return ax;
        }
    }
    return -1;
}

/* The settle time; in a cycle then Y and A on the point (see the top of inspect_seq.h). */
static void st_ya_settle(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered) {
        s->entered = true;
        s->ya_phase = 0;
        s->ya_tries = 0;
        s->ya_sent = 0;
    }
    switch (s->ya_phase) {
    case 0: /* the settle time */
        if (since(s, s->t_state) < s->m.settle_ms) {
            return;
        }
        if (s->st.run == INSPECT_RUN_CYCLE && ya_off(s, in, YA_EXACT_UNITS) >= 0) {
            s->ya_phase = 1;
            s->t_state = s->now;
            return;
        }
        break;
    case 1: /* waiting for Y and A to come within YA_EXACT_UNITS (they creep there after a move) */
        if (ya_off(s, in, YA_EXACT_UNITS) < 0) {
            break;
        }
        if (since(s, s->t_state) < YA_EXACT_WAIT_MS) {
            return;
        }
        if (ya_off(s, in, YA_NEAR_UNITS) < 0) {
            break; /* the drive stopped correcting a few units short: left there, see resend_ya() */
        }
        if (s->ya_tries >= YA_EXACT_TRIES) {
            fail(s, in, INSPECT_ERR_YA_OFF, ya_off(s, in, YA_NEAR_UNITS));
            return;
        }
        if (resend_ya(s, in)) {
            s->ya_tries++;
            s->ya_phase = 2;
        }
        return;
    default: /* the move sent again: then the settle time again */
        if (mv_poll_ya(s, in) == MV_DONE) {
            s->ya_phase = 0;
            s->t_state = s->now;
        }
        return;
    }
    if (s->st.run == INSPECT_RUN_GOTO && !(s->st.point >= 0 && s->rq.standby)) {
        finish(s, true);
    } else {
        go(s, INSPECT_ST_APPROACH);
    }
}

static void st_approach(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered && !ya_hold(s, in)) {
        return;
    }
    if (impact_rapid(s, in, standby_pos(s, cur_point(s))) != MV_DONE) {
        return;
    }
    if (s->st.run == INSPECT_RUN_GOTO) {
        finish(s, true);
    } else {
        s->sent_tare = false;
        go(s, INSPECT_ST_TARE);
    }
}

static void st_tare(inspect_seq_t *s, const inspect_in_t *in)
{
    (void)in;
    if (!s->sent_tare) {
        if (since(s, s->t_state) < s->m.settle_ms) {
            return;
        }
        if (s->st.run == INSPECT_RUN_DRY) {
            advance(s); /* the dry run never goes past standby */
            return;
        }
        s->port.tare(s->port.ctx);
        s->sent_tare = true;
        s->t_state = s->now;
        return;
    }
    if (since(s, s->t_state) >= s->m.tare_ms) {
        s->st.press++;
        go(s, INSPECT_ST_PRESS);
    }
}

/* The press ends before the target of its move: Click past the click; also stroke_mm past the contact,
 * or search_mm past Start with nothing touched. */
static bool press_short(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p)
{
    const inspect_press_t *q = &p->press;
    if (q->mode == INSPECT_MODE_CLICK && s->ck_phase == CK_DONE) {
        return true;
    }
    const int32_t lim = s->contact ? forward(s, s->contact_pos, mm_to_units(s, q->stroke_mm))
                                   : forward(s, p->pos[AX_I], mm_to_units(s, s->m.search_mm));
    return !deeper(s, lim, in->ax[AX_I].pos);
}

/* Standby to End at measuring speed, in one move. The contact is where the force first reaches
 * contact_gf on the way; the limit force is watched by force_watch(). The move is stopped short of its
 * target (press_short): where Impact then stands is the End of this press. */
static void st_press(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    const inspect_press_t *q = &p->press;
    inspect_result_t *res = &s->st.res[s->st.point];
    if (!ya_hold(s, in)) {
        return;
    }
    if (!s->entered) {
        s->entered = true;
        s->contact = false;
        s->press_halt = false;
        s->peak_gf = in->force_gf;
        click_reset(s);
        press_begin(s, in);
        curve_begin(s, in, p);
        if (!mv_send(s, in, AX_I, end_pos(s, p), mm_s_to_units(s, q->press_mm_s))) {
            return;
        }
    } else {
        press_feed(s, in, WAY_IN);
    }
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!s->contact && in->force_gf >= q->contact_gf) {
        s->contact = true;
        s->contact_pos = in->ax[AX_I].pos;
        res->contact_pos = s->contact_pos;
        res->contact_mm =
            (float)((double)((int64_t)s->contact_pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    }
    if (q->mode == INSPECT_MODE_CLICK && s->contact && !s->press_halt) {
        click_put(s, q, in->force_gf, in->ax[AX_I].pos, curve_ms(s, in->t_us));
    }
    if (!s->press_halt && press_short(s, in, p)) {
        (void)s->port.stop(s->port.ctx, AX_I);
        s->mv[AX_I].active = false;
        s->press_halt = true;
        s->t_halt = s->now;
    }
    if (s->press_halt) { /* the samples go on into the curve until Impact stands */
        if (since(s, s->t_halt) < CMD_LATENCY_MS || in->ax[AX_I].busy) {
            if (since(s, s->t_halt) > STOP_TIMEOUT_MS) {
                fail(s, in, INSPECT_ERR_TIMEOUT, AX_I);
            }
            return;
        }
    } else if (mv_poll(s, in, AX_I) != MV_DONE) {
        return;
    }
    res->travel_mm = !s->contact ? 0.0f : (float)((double)((int64_t)in->ax[AX_I].pos - s->contact_pos) *
                                                  s->m.impact_dir / s->sc.impact_units_per_mm);
    go(s, INSPECT_ST_DWELL);
}

static void st_dwell(inspect_seq_t *s, const inspect_in_t *in)
{
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!ya_hold(s, in)) {
        return;
    }
    press_feed(s, in, WAY_END);
    inspect_curve_t *c = &s->curve[s->st.point];
    if (isnan(c->at_end_ms)) {
        c->at_end_ms = curve_ms(s, in->t_us);
    }
    const inspect_press_t *q = &cur_point(s)->press;
    if (since(s, s->t_state) >= (q->mode == INSPECT_MODE_CLICK ? 0u : q->dwell_ms)) { /* Click: no dwell */
        go(s, INSPECT_ST_RELEASE); /* it sends the release, then analyses the trace */
    }
}

/* End back to standby (Click fast, Linear at measuring speed); then the point is judged. The next press
 * of the point starts there. */
static void st_release(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    if (!ya_hold(s, in)) {
        return;
    }
    press_feed(s, in, s->entered ? WAY_BACK : WAY_END); /* not yet backing off: at End, or halting */
    if (!s->entered) {
        if (s->halt_first) { /* Test, limit reached: Impact stands before it backs off */
            if (since(s, s->t_state) < CMD_LATENCY_MS || in->ax[AX_I].busy) {
                if (since(s, s->t_state) > STOP_TIMEOUT_MS) {
                    fail(s, in, INSPECT_ERR_TIMEOUT, AX_I);
                }
                return;
            }
            s->halt_first = false;
        }
        s->entered = true;
        /* Click backs off fast, at the speed between the points (user, 2026-12-08) */
        const bool fast = p->press.mode == INSPECT_MODE_CLICK;
        const uint32_t vel = fast ? s->sc.ax[AX_I].vel : mm_s_to_units(s, p->press.press_mm_s);
        if (!mv_send(s, in, AX_I, standby_pos(s, p), vel)) {
            return;
        }
        inspect_curve_t *c = &s->curve[s->st.point];
        c->back_ms = curve_ms(s, in->t_us);
        c->end_ms = c->back_ms + (fast ? (float)(1000.0 * (double)dist(in->ax[AX_I].pos, standby_pos(s, p)) / (vel ? vel : 1))
                                       : press_ms(p, gap_mm(s, in->ax[AX_I].pos, standby_pos(s, p))));
        c->seq++;
        if (s->trace_on) { /* not yet analysed (a press that reached the limit analysed it there) */
            trace_analyze(s, p, &s->st.res[s->st.point]); /* after the move: the axis starts meanwhile */
        }
    }
    if (mv_poll(s, in, AX_I) != MV_DONE) {
        return;
    }
    inspect_result_t *res = &s->st.res[s->st.point];
    judge(s, p, res);
    if (res->limit_hit) {
        res->verdict = INSPECT_V_NG; /* the press stopped at the limit */
    }
    res->peak_gf = s->peak_gf;
    res->presses = s->st.press;
    res->status = INSPECT_RES_DONE;
    if (s->st.press < p->press.repeat && !res->limit_hit) {
        s->sent_tare = false;
        go(s, INSPECT_ST_TARE);
    } else {
        advance(s);
    }
}

/* X ran into the key before the press (hit_begin()): it halts, goes back to Ready, and once the force is gone the
 * next point follows. A force that stays is not the key: error. */
static void st_hit(inspect_seq_t *s, const inspect_in_t *in)
{
    switch (s->hit_phase) {
    case 0:
        if (since(s, s->t_state) < CMD_LATENCY_MS || in->ax[AX_I].busy) {
            if (since(s, s->t_state) > STOP_TIMEOUT_MS) {
                fail(s, in, INSPECT_ERR_TIMEOUT, AX_I);
            }
            return;
        }
        s->hit_phase = 1;
        break;
    case 1:
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            s->hit_phase = 2;
            s->t_state = s->now;
        }
        break;
    default: {
        if (since(s, s->t_state) < s->m.settle_ms) {
            return;
        }
        if (in->force_gf > s->m.collision_gf) {
            fail(s, in, INSPECT_ERR_COLLISION, AX_I);
            return;
        }
        inspect_result_t *res = &s->st.res[s->st.point];
        click_reset(s);
        judge(s, cur_point(s), res);
        res->verdict = INSPECT_V_NG;
        res->limit_hit = true;
        res->peak_gf = s->peak_gf;
        res->presses = 0; /* tells it from a press stopped at the limit */
        res->status = INSPECT_RES_DONE;
        advance(s);
        s->near_from = -1; /* this phone's keys stand out: to the next point by Clear far */
        break;
    }
    }
}

/* ---- Find contact (INSPECT_RUN_TOUCH) ---- */

/* Impact off the key, never further back than safe; one at or behind safe stays. */
static void st_touch_back(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered) {
        s->st.point = s->rq.point;
        const int32_t pos = in->ax[AX_I].pos;
        if (!deeper(s, pos, s->m.safe_impact)) {
            s->sent_tare = false;
            go(s, INSPECT_ST_TOUCH_ZERO);
            return;
        }
        const int32_t back = forward(s, pos, -mm_to_units(s, TOUCH_BACK_MM));
        s->entered = true;
        if (!mv_send(s, in, AX_I, deeper(s, back, s->m.safe_impact) ? back : s->m.safe_impact, s->sc.ax[AX_I].vel)) {
            return;
        }
    }
    if (mv_poll(s, in, AX_I) == MV_DONE) {
        s->sent_tare = false;
        go(s, INSPECT_ST_TOUCH_ZERO);
    }
}

static void st_touch_zero(inspect_seq_t *s)
{
    if (!s->sent_tare) {
        if (since(s, s->t_state) >= s->m.settle_ms) {
            s->port.tare(s->port.ctx);
            s->sent_tare = true;
            s->t_state = s->now;
        }
        return;
    }
    if (since(s, s->t_state) >= s->m.tare_ms) {
        s->tared = true;
        go(s, INSPECT_ST_TOUCH);
    }
}

/* Slowly in until the force says Impact touches; it stops and stays there. */
static void st_touch(inspect_seq_t *s, const inspect_in_t *in)
{
    if (in->ax[AX_Y].busy) { /* somebody moves Y: not with the probe going in */
        fail(s, in, INSPECT_ERR_YA_MOVED, AX_Y);
        return;
    }
    if (!s->entered) {
        s->entered = true;
        s->contact = false;
        if (!mv_send(s, in, AX_I, forward(s, in->ax[AX_I].pos, mm_to_units(s, TOUCH_MAX_MM)),
                     mm_s_to_units(s, TOUCH_MM_S))) {
            return;
        }
    }
    if (!s->contact) {
        const float gf = cur_point(s)->press.contact_gf;
        if (in->force_gf >= (gf > TOUCH_MIN_GF ? gf : TOUCH_MIN_GF)) {
            (void)s->port.stop(s->port.ctx, AX_I);
            s->mv[AX_I].active = false;
            s->contact = true;
            s->t_halt = s->now;
        } else if (mv_poll(s, in, AX_I) == MV_DONE) {
            go(s, INSPECT_ST_END_RETRACT); /* nothing there */
        }
        return;
    }
    if (since(s, s->t_halt) < CMD_LATENCY_MS || in->ax[AX_I].busy) {
        if (since(s, s->t_halt) > STOP_TIMEOUT_MS) {
            fail(s, in, INSPECT_ERR_TIMEOUT, AX_I);
        }
        return;
    }
    s->st.touch = true;
    finish(s, true);
}

static void st_stopping(inspect_seq_t *s, const inspect_in_t *in)
{
    if (since(s, s->t_state) < CMD_LATENCY_MS) {
        return;
    }
    bool moving = false;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        moving = moving || (in->ax[ax].present && in->ax[ax].busy);
    }
    if (moving && since(s, s->t_state) <= STOP_TIMEOUT_MS) {
        return;
    }
    if (moving) {
        if (s->pending_err == INSPECT_ERR_NONE) {
            s->pending_err = INSPECT_ERR_TIMEOUT;
            s->pending_axis = -1;
        }
        s->recover = false;
    }
    /* Impact back to safe, unless it already stands there or cannot move any more. */
    if (s->recover && impact_can_move(in) && !at(s, in, AX_I, s->m.safe_impact)) {
        go(s, INSPECT_ST_RECOVER);
    } else {
        finish(s, false);
    }
}

static void run_state(inspect_seq_t *s, const inspect_in_t *in)
{
    switch (s->st.state) {
    case INSPECT_ST_PREPARE:
        st_prepare(s, in);
        break;
    case INSPECT_ST_HOME_IMPACT:
        if (home_axes(s, in, 1u << AX_I) == MV_DONE) {
            go(s, INSPECT_ST_HOME_IMPACT_SAFE);
        }
        break;
    case INSPECT_ST_HOME_IMPACT_SAFE:
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            go(s, INSPECT_ST_HOME_YA);
        }
        break;
    case INSPECT_ST_HOME_YA:
        if (home_axes(s, in, (1u << AX_Y) | (1u << AX_A)) == MV_DONE) {
            if (in->force_ok) {
                s->port.tare(s->port.ctx); /* Impact stands at safe, nothing touches it: the force shown and
                                              the guard of the jog (inspect_guard.h) start from 0 */
            }
            go(s, INSPECT_ST_HOME_LOAD);
        }
        break;
    case INSPECT_ST_HOME_LOAD:
        st_move_ya(s, in, true, s->st.run == INSPECT_RUN_INIT ? INSPECT_ST_UNFIX : INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_UNLOAD:
        st_move_ya(s, in, true, s->st.run == INSPECT_RUN_CYCLE || s->st.run == INSPECT_RUN_INIT ? INSPECT_ST_UNFIX
                                                                                               : INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_CLAMP:
        if (s->m.use_clamp == INSPECT_HOLD_TOGETHER) {
            st_together(s, in, true, s->st.run == INSPECT_RUN_TOUCH ? INSPECT_ST_TOUCH_BACK : INSPECT_ST_FIRST_TARE);
            break;
        }
        if (s->m.use_clamp == INSPECT_HOLD_FIX) {
            go(s, INSPECT_ST_FIX); /* fix only; UNCLAMP does not wait for a clamp that is off */
            break;
        }
        st_fixture(s, &s->st.clamp, true, s->m.clamp_ms, INSPECT_ST_FIX);
        break;
    case INSPECT_ST_FIX:
        st_fixture(s, &s->st.fix, true, s->m.fix_ms,
                   s->st.run == INSPECT_RUN_TOUCH ? INSPECT_ST_TOUCH_BACK : INSPECT_ST_FIRST_TARE);
        break;
    case INSPECT_ST_UNFIX:
        if (s->m.use_clamp == INSPECT_HOLD_TOGETHER) {
            st_together(s, in, false, INSPECT_ST_IDLE);
            break;
        }
        st_fixture(s, &s->st.fix, false, s->m.fix_ms, INSPECT_ST_UNCLAMP);
        break;
    case INSPECT_ST_UNCLAMP:
        st_fixture(s, &s->st.clamp, false, s->m.clamp_ms, INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_FIRST_TARE:
        st_first_tare(s, in);
        break;
    case INSPECT_ST_RETRACT:
        st_retract(s, in, INSPECT_ST_MOVE_YA);
        break;
    case INSPECT_ST_MOVE_YA:
        st_move_ya(s, in, s->st.point < 0, INSPECT_ST_YA_SETTLE);
        break;
    case INSPECT_ST_YA_SETTLE:
        st_ya_settle(s, in);
        break;
    case INSPECT_ST_APPROACH:
        st_approach(s, in);
        break;
    case INSPECT_ST_TARE:
        st_tare(s, in);
        break;
    case INSPECT_ST_PRESS:
        st_press(s, in);
        break;
    case INSPECT_ST_DWELL:
        st_dwell(s, in);
        break;
    case INSPECT_ST_RELEASE:
        st_release(s, in);
        break;
    case INSPECT_ST_END_RETRACT:
        if (s->st.run == INSPECT_RUN_TOUCH || s->st.run == INSPECT_RUN_BACK) {
            if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
                finish(s, true); /* Y and A stay, the phone stays held */
            }
        } else if (s->st.run == INSPECT_RUN_INIT) {
            if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
                if (in->force_ok) {
                    s->port.tare(s->port.ctx); /* as after homing: nothing touches it here (user, 2026-12-29) */
                }
                go(s, INSPECT_ST_UNLOAD);
            }
        } else if (!s->st.test) {
            st_retract(s, in, INSPECT_ST_UNLOAD); /* UNLOAD brings Impact on from Clear to safe */
        } else if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            finish(s, true); /* Y and A stay on the point, the phone stays held */
        }
        break;
    case INSPECT_ST_HIT:
        st_hit(s, in);
        break;
    case INSPECT_ST_TOUCH_BACK:
        st_touch_back(s, in);
        break;
    case INSPECT_ST_TOUCH_ZERO:
        st_touch_zero(s);
        break;
    case INSPECT_ST_TOUCH:
        st_touch(s, in);
        break;
    case INSPECT_ST_STOPPING:
        st_stopping(s, in);
        break;
    case INSPECT_ST_RECOVER:
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            finish(s, false);
        }
        break;
    default:
        break;
    }
}

/* ---- API ---- */

void inspect_seq_init(inspect_seq_t *s, const inspect_port_t *port)
{
    memset(s, 0, sizeof(*s));
    s->port = *port;
    for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
        curve_clear(&s->curve[i]);
    }
    s->st.state = INSPECT_ST_IDLE;
    s->st.err_axis = -1;
    s->st.point = -1;
}

void inspect_seq_set_trace(inspect_seq_t *s, inspect_trace_pt_t *buf, uint32_t cap)
{
    s->trace = buf;
    s->trace_cap = buf != NULL ? cap : 0;
    s->trace_on = false;
}

inspect_err_t inspect_seq_start(inspect_seq_t *s, const inspect_request_t *rq, const inspect_machine_t *m,
                                const inspect_recipe_t *r, const inspect_scale_t *sc, const inspect_in_t *in,
                                uint32_t now_ms)
{
    const bool init = rq->run == INSPECT_RUN_INIT;
    if (s->st.busy || (s->st.state == INSPECT_ST_ERROR && !init) || s->hand) { /* hand: the fixture is switching */
        return INSPECT_ERR_BUSY;
    }
    if (rq->run < INSPECT_RUN_HOME || rq->run > INSPECT_RUN_INIT) {
        return INSPECT_ERR_RECIPE;
    }
    if (!in->bus_ok) {
        return INSPECT_ERR_BUS;
    }
    const bool home = rq->run == INSPECT_RUN_HOME;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        if (!inspect_axis_fitted(m, ax)) {
            continue;
        }
        const inspect_axis_in_t *a = &in->ax[ax];
        const inspect_err_t err = !a->present ? INSPECT_ERR_AXIS_MISSING
                                  : a->fault && !init ? INSPECT_ERR_AXIS_FAULT
                                  : a->busy ? INSPECT_ERR_BUSY
                                  : home || init ? INSPECT_ERR_NONE
                                  : !a->enabled ? INSPECT_ERR_AXIS_OFF
                                  : !a->homed ? INSPECT_ERR_NOT_HOMED
                                  : INSPECT_ERR_NONE;
        if (err != INSPECT_ERR_NONE) {
            return err;
        }
    }
    if (rq->run == INSPECT_RUN_CYCLE || rq->run == INSPECT_RUN_DRY) {
        if (inspect_recipe_check(r, m, rq->point, NULL) != NULL) {
            return INSPECT_ERR_RECIPE;
        }
        if (!(sc->impact_units_per_mm > 0.0)) {
            return INSPECT_ERR_SCALE;
        }
        if (inspect_clear_check(r, m, sc->impact_units_per_mm, rq->point, NULL) != NULL) {
            return INSPECT_ERR_RECIPE;
        }
        if (rq->run == INSPECT_RUN_CYCLE && !in->force_ok) {
            return INSPECT_ERR_NO_FORCE;
        }
        if (rq->run == INSPECT_RUN_CYCLE && rq->point >= 0 && rq->test && !inspect_seq_held(s, m, in)) {
            return INSPECT_ERR_NOT_HELD;
        }
    } else if (rq->run == INSPECT_RUN_GOTO) {
        if (rq->point >= r->n_points || (rq->point >= 0 && !inspect_point_taught(&r->pt[rq->point]))) {
            return INSPECT_ERR_RECIPE;
        }
        if (rq->point >= 0 && rq->standby &&
            ((int64_t)r->pt[rq->point].pos[AX_I] - m->safe_impact) * (m->impact_dir < 0 ? -1 : 1) <= 0) {
            return INSPECT_ERR_RECIPE; /* Start not in front of safe */
        }
        if (rq->point >= 0 && rq->standby && !(sc->impact_units_per_mm > 0.0)) {
            return INSPECT_ERR_SCALE; /* the standby is given in mm */
        }
    } else if (rq->run == INSPECT_RUN_TOUCH) {
        if (rq->point < 0 || rq->point >= r->n_points) {
            return INSPECT_ERR_RECIPE;
        }
        if (!(sc->impact_units_per_mm > 0.0)) {
            return INSPECT_ERR_SCALE;
        }
        if (!in->force_ok) {
            return INSPECT_ERR_NO_FORCE;
        }
    }

    s->m = *m;
    s->m.impact_dir = m->impact_dir < 0 ? -1 : 1;
    s->r = *r;
    s->sc = *sc;
    s->rq = *rq;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        s->mv[ax].active = false;
        if (s->sc.ax[ax].inpos < 1) {
            s->sc.ax[ax].inpos = 1;
        }
    }
    s->now = now_ms;
    s->t_run = now_ms;
    s->t_point = now_ms;
    s->stop_req = false;
    s->tared = false;
    s->gripped = false;
    s->st.grip_bad = 0;
    s->sent_tare = false;
    s->recover = false;
    s->homes = home;
    s->clearing = init;
    s->clear_ok = (s->m.use_clear || s->m.use_near) && (rq->run == INSPECT_RUN_CYCLE || rq->run == INSPECT_RUN_DRY);
    s->ya_known = false;
    s->near = false;
    s->near_from = -1;
    s->pending_err = INSPECT_ERR_NONE;
    s->pending_axis = -1;
    s->pending_axis_error = 0;
    s->st.run = rq->run;
    s->st.test = rq->run == INSPECT_RUN_CYCLE && rq->point >= 0 && rq->test;
    s->st.touch = false;
    s->halt_first = false;
    s->press_halt = false;
    s->st.error = INSPECT_ERR_NONE;
    s->st.err_axis = -1;
    s->st.axis_error = 0;
    s->st.point = -1;
    s->st.press = 0;
    s->st.busy = true;
    s->st.done = false;
    s->st.verdict = INSPECT_V_NONE;
    s->st.run_ms = 0;
    if (s->st.test) { /* the other points keep their results and curves */
        memset(&s->st.res[rq->point], 0, sizeof(s->st.res[0]));
        curve_clear(&s->curve[rq->point]);
    } else if (rq->run == INSPECT_RUN_CYCLE || init) {
        memset(s->st.res, 0, sizeof(s->st.res));
        for (int i = 0; i < INSPECT_MAX_POINTS; i++) {
            curve_clear(&s->curve[i]);
        }
    }
    go(s, INSPECT_ST_PREPARE);
    return INSPECT_ERR_NONE;
}

void inspect_seq_stop(inspect_seq_t *s)
{
    if (s->st.busy) {
        s->stop_req = true;
    }
}

void inspect_seq_emergency(inspect_seq_t *s, const inspect_in_t *in)
{
    (void)in;
    if (!s->st.busy) {
        s->st.error = INSPECT_ERR_EMERGENCY;
        s->st.err_axis = -1;
        s->st.axis_error = 0;
        s->st.done = false;
        go(s, INSPECT_ST_ERROR);
        return;
    }
    /* The emergency is what the operator must see, whatever failed before it. */
    s->pending_err = INSPECT_ERR_EMERGENCY;
    s->pending_axis = -1;
    s->pending_axis_error = 0;
    s->pending_state = s->st.state;
    if (s->st.run == INSPECT_RUN_CYCLE && s->st.point >= 0) {
        s->st.res[s->st.point].status = INSPECT_RES_FAILED;
    }
    s->recover = false;
    s->stop_req = false;
    stop_all(s);
    go(s, INSPECT_ST_STOPPING);
}

bool inspect_seq_hold(inspect_seq_t *s, bool on, const inspect_machine_t *m)
{
    if (s->st.busy) {
        return false;
    }
    if (m->use_clamp == INSPECT_HOLD_TOGETHER) {
        s->st.clamp = s->st.fix = on;
        s->hand = false;
        return true;
    }
    if (m->use_clamp == INSPECT_HOLD_FIX) { /* fix only; a clamp left on from before goes off with the release */
        s->st.fix = on;
        if (!on) {
            s->st.clamp = false;
        }
        s->hand = false;
        return true;
    }
    /* Holding: clamp first. Releasing: fix first. No wait if the first already stood that way. */
    bool *first = on ? &s->st.clamp : &s->st.fix;
    s->hand_ms = *first == on ? 0 : on ? m->clamp_ms : m->fix_ms;
    *first = on;
    s->hand = true;
    s->hand_on = on;
    s->hand_t = s->now;
    hand_step(s);
    return true;
}

bool inspect_seq_held(const inspect_seq_t *s, const inspect_machine_t *m, const inspect_in_t *in)
{
    return !s->hand && s->st.fix && (s->st.clamp || m->use_clamp == INSPECT_HOLD_FIX) && grip_bad(in, true) == 0;
}

bool inspect_seq_valve(inspect_seq_t *s, bool fix, bool on)
{
    if (s->st.busy) {
        return false;
    }
    s->hand = false; /* a hold still switching ends here */
    *(fix ? &s->st.fix : &s->st.clamp) = on;
    return true;
}

void inspect_seq_reset(inspect_seq_t *s, const inspect_in_t *in)
{
    if (s->st.busy) {
        return;
    }
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        if (in->ax[ax].present && (in->ax[ax].error || in->ax[ax].fault)) {
            (void)s->port.clear(s->port.ctx, ax);
        }
    }
    s->st.error = INSPECT_ERR_NONE;
    s->st.err_axis = -1;
    s->st.axis_error = 0;
    s->st.state = INSPECT_ST_IDLE;
}

void inspect_seq_step(inspect_seq_t *s, const inspect_in_t *in, uint32_t now_ms)
{
    s->now = now_ms;
    if (!s->st.busy) {
        hand_step(s);
        return;
    }
    s->st.run_ms = since(s, s->t_run);
    if (s->st.run == INSPECT_RUN_CYCLE && s->st.point >= 0) {
        s->st.res[s->st.point].ms = since(s, s->t_point); /* counts while the point is worked on */
    }

    if (s->st.state != INSPECT_ST_STOPPING) {
        if (health(s, in) && s->st.state != INSPECT_ST_RECOVER) {
            if (s->stop_req) {
                s->stop_req = false;
                s->recover = !s->homes && impact_can_move(in);
                stop_all(s);
                go(s, INSPECT_ST_STOPPING);
            } else {
                (void)force_watch(s, in);
            }
        }
    }
    /* A state that ends starts the next one in the same step (its entry action only). */
    for (int i = 0; i < 4 && s->st.busy; i++) {
        const uint8_t before = s->st.state;
        run_state(s, in);
        if (s->st.state == before) {
            break;
        }
    }
}

/* ---- Texts ---- */

const char *inspect_state_text(uint8_t state)
{
    static const char *const t[INSPECT_ST_COUNT] = {
        [INSPECT_ST_IDLE] = "Idle",
        [INSPECT_ST_ERROR] = "Error",
        [INSPECT_ST_PREPARE] = "Preparing",
        [INSPECT_ST_CLAMP] = "Clamping the phone",
        [INSPECT_ST_FIX] = "Fixing the phone",
        [INSPECT_ST_UNFIX] = "Releasing the phone",
        [INSPECT_ST_UNCLAMP] = "Releasing the phone",
        [INSPECT_ST_HOME_IMPACT] = "Homing X",
        [INSPECT_ST_HOME_IMPACT_SAFE] = "X to Ready",
        [INSPECT_ST_HOME_YA] = "Homing Y",
        [INSPECT_ST_HOME_LOAD] = "Y to Ready",
        [INSPECT_ST_FIRST_TARE] = "Zeroing force",
        [INSPECT_ST_RETRACT] = "X backing off",
        [INSPECT_ST_MOVE_YA] = "Moving Y",
        [INSPECT_ST_YA_SETTLE] = "Settling",
        [INSPECT_ST_APPROACH] = "X to standby",
        [INSPECT_ST_TARE] = "Zeroing force",
        [INSPECT_ST_PRESS] = "Pressing",
        [INSPECT_ST_DWELL] = "Holding at End",
        [INSPECT_ST_RELEASE] = "Releasing",
        [INSPECT_ST_END_RETRACT] = "X backing off",
        [INSPECT_ST_UNLOAD] = "Y to Ready",
        [INSPECT_ST_STOPPING] = "Stopping",
        [INSPECT_ST_RECOVER] = "X back to Ready",
        [INSPECT_ST_TOUCH_BACK] = "X backing off",
        [INSPECT_ST_TOUCH_ZERO] = "Zeroing force",
        [INSPECT_ST_TOUCH] = "X finding the key",
        [INSPECT_ST_HIT] = "Key hit early, X to Ready",
    };
    return state < INSPECT_ST_COUNT && t[state] ? t[state] : "?";
}

const char *inspect_err_text(uint8_t err)
{
    static const char *const t[INSPECT_ERR_COUNT] = {
        [INSPECT_ERR_NONE] = "OK",
        [INSPECT_ERR_BUS] = "EtherCAT is not running",
        [INSPECT_ERR_AXIS_MISSING] = "Axis not found on the bus",
        [INSPECT_ERR_AXIS_FAULT] = "Drive fault",
        [INSPECT_ERR_AXIS_OFF] = "Servo is off",
        [INSPECT_ERR_AXIS_ERROR] = "Axis refused or aborted a command",
        [INSPECT_ERR_NOT_HOMED] = "Axis not homed",
        [INSPECT_ERR_COMMAND] = "Axis command not taken",
        [INSPECT_ERR_TIMEOUT] = "Step timed out",
        [INSPECT_ERR_INTERRUPTED] = "Axis stopped away from its target",
        [INSPECT_ERR_RECIPE] = "Recipe or machine setup not valid",
        [INSPECT_ERR_SCALE] = "X axis has no mm scale",
        [INSPECT_ERR_NO_FORCE] = "No load cell reading",
        [INSPECT_ERR_COLLISION] = "Force on the probe during a move",
        [INSPECT_ERR_NO_CONTACT] = "No contact force by End",
        [INSPECT_ERR_OVERLOAD] = "Force above the limit",
        [INSPECT_ERR_YA_MOVED] = "Y left the point during the press",
        [INSPECT_ERR_BUSY] = "Busy, or an error waits for reset",
        [INSPECT_ERR_EMERGENCY] = "Emergency stop",
        [INSPECT_ERR_NO_CODE] = "Scan the QR code first",
        [INSPECT_ERR_NO_WATCH] = "No phone in the fixture",
        [INSPECT_ERR_YA_OFF] = "Y not exactly on the point",
        [INSPECT_ERR_CLAMP] = "A clamp is not where it should be (air pressure, sensor)",
        [INSPECT_ERR_NOT_HELD] = "The phone is not clamped",
        [INSPECT_ERR_STOP_ON] = "STOP is on (pressed, or its wire open)",
        [INSPECT_ERR_MANUAL] = "The machine is in MANUAL",
    };
    return err < INSPECT_ERR_COUNT && t[err] ? t[err] : "?";
}

const char *inspect_run_text(uint8_t run)
{
    switch (run) {
    case INSPECT_RUN_HOME:  return "Homing";
    case INSPECT_RUN_CYCLE: return "Cycle";
    case INSPECT_RUN_DRY:   return "Dry run";
    case INSPECT_RUN_GOTO:  return "Go to";
    case INSPECT_RUN_TOUCH: return "Find contact";
    case INSPECT_RUN_BACK:  return "X to Ready";
    case INSPECT_RUN_INIT:  return "Init";
    default:                return "None";
    }
}

const char *inspect_verdict_text(uint8_t verdict)
{
    switch (verdict) {
    case INSPECT_V_OK:       return "OK";
    case INSPECT_V_NG:       return "NG";
    case INSPECT_V_MEASURED: return "Measured (limits not set)";
    default:                 return "";
    }
}

const char *inspect_result_why(const inspect_press_t *q, const inspect_result_t *r, char *buf, size_t n)
{
    if (n == 0) {
        return buf;
    }
    buf[0] = '\0';
    if (r->verdict != INSPECT_V_NG) {
        return buf;
    }
    size_t k = 0;
#define WHY(...)                                                                              \
    do {                                                                                      \
        if (k < n) {                                                                          \
            const int w = snprintf(buf + k, n - k, "%s", k ? ", " : "");                      \
            k += w > 0 ? (size_t)w : 0;                                                       \
        }                                                                                     \
        if (k < n) {                                                                          \
            const int w = snprintf(buf + k, n - k, __VA_ARGS__);                              \
            k += w > 0 ? (size_t)w : 0;                                                       \
        }                                                                                     \
    } while (0)
    if (r->no_contact) {
        WHY("not touched");
    } else if (r->limit_hit) {
        WHY(r->presses ? "limit force" : "hit before the press");
    } else if (r->mode == INSPECT_MODE_CLICK && !r->click) {
        WHY("no click");
    } else if (r->mode == INSPECT_MODE_CLICK) {
        if (q->force_min_gf > 0.0f && !(r->click_a_gf >= q->force_min_gf)) {
            WHY("A %.0f gf < %.0f", (double)r->click_a_gf, (double)q->force_min_gf);
        }
        if (q->force_max_gf > 0.0f && !(r->click_a_gf <= q->force_max_gf)) {
            WHY("A %.0f gf > %.0f", (double)r->click_a_gf, (double)q->force_max_gf);
        }
        if (!(r->click_pct >= q->click_min_pct)) {
            WHY("click %.1f %% < %.0f", (double)r->click_pct, (double)q->click_min_pct);
        } else if (!inspect_press_rate_ok(q, r->click_pct)) {
            WHY("click %.1f %% > %.0f", (double)r->click_pct, (double)q->click_max_pct);
        }
    }
#undef WHY
    return buf;
}

const char *inspect_axis_role_text(int role)
{
    switch (role) {
    case INSPECT_AX_Y:      return "Y";
    case INSPECT_AX_A:      return "A";
    case INSPECT_AX_IMPACT: return "X";
    default:                return "";
    }
}
