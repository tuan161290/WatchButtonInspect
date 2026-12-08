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
#include <string.h>
#include "inspect_seq.h"

#define CMD_LATENCY_MS     5      /* a queued command shows in the axis status within this time */
#define ENABLE_TIMEOUT_MS  5000
#define HOME_TIMEOUT_MS    130000 /* above the axis layer's own homing time-out (120 s) */
#define STOP_TIMEOUT_MS    6000   /* above the axis layer's stop time-out (5 s) */
#define MOVE_MARGIN_MS     3000
#define TAKE_TIMEOUT_MS    500    /* a move not taken by the axis layer within this is lost */
#define XA_EXACT_UNITS     1      /* cycle: X and A this close to the point before Impact leaves safe, */
#define XA_EXACT_WAIT_MS   700    /* given this long after the settle time to creep onto the point; */
#define XA_NEAR_UNITS      4      /* then one still this close is left there (the drives' position window
                                     0x6067): a move sent again makes it jerk back first (A, 2026-12-08) */
#define XA_EXACT_TRIES     2      /* one farther off is sent to the point again, at most this often */

#define AX_X INSPECT_AX_X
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

/* Where the press move is sent: stroke_mm past Start; from_contact 2 x stroke_mm, and it is stopped
 * stroke_mm past the contact (press_short). */
static int32_t end_pos(const inspect_seq_t *s, const inspect_point_t *p)
{
    const float mm = p->press.from_contact ? 2.0f * p->press.stroke_mm : p->press.stroke_mm;
    return forward(s, p->pos[AX_I], mm_to_units(s, mm));
}

/* `pos` lies deeper than `ref` (further towards the button). */
static bool deeper(const inspect_seq_t *s, int32_t pos, int32_t ref)
{
    return ((int64_t)pos - ref) * s->m.impact_dir > 0;
}

/* ---- Force curve of the press, against time ---- */

static void curve_clear(inspect_curve_t *c)
{
    for (int i = 0; i < INSPECT_CURVE_BINS; i++) {
        c->press[i] = NAN;
        c->release[i] = NAN;
        c->pos[i] = NAN;
    }
    for (int i = 0; i < INSPECT_ZONES_MAX; i++) {
        c->zone_ms[i] = NAN;
    }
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

/* When Impact will pass each zone (s->zn_pos), from the measuring speed: in from `from` at t_from ms to
 * `end`, the dwell, and back. */
static void curve_zones_expect(inspect_seq_t *s, const inspect_point_t *p, int32_t from, float t_from, int32_t end)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    const inspect_press_t *q = &p->press;
    const float t_end = t_from + press_ms(p, gap_mm(s, from, end));
    for (int i = 0; i < q->n_zones && i < INSPECT_ZONES_N_MAX; i++) {
        bool back = false;
        (void)inspect_zone_mm(q, i, &back);
        const int32_t z = s->zn_pos[i];
        c->zone_ms[i] = back ? t_end + (float)q->dwell_ms + press_ms(p, gap_mm(s, end, z)) : t_from + press_ms(p, gap_mm(s, from, z));
    }
}

/* Start the curve of the current point as its press starts from the standby (time 0), after
 * press_begin. The bins cover the press - in to End, the dwell, back to the standby - with a quarter to
 * spare. The end of the release and the zones are expected from the measuring speed until they are
 * seen (from_contact: the zones once the button is touched). */
static void curve_begin(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    const inspect_press_t *q = &p->press;
    const int32_t sb = standby_pos(s, p), end = end_pos(s, p);
    curve_clear(c);
    s->curve_t0 = in->t_us;
    memset(s->curve_n, 0, sizeof(s->curve_n));
    memset(s->curve_back, 0, sizeof(s->curve_back));
    memset(s->curve_pn, 0, sizeof(s->curve_pn));
    const float t_end = press_ms(p, gap_mm(s, sb, end));
    c->bin_ms = 1.25f * (2.0f * t_end + (float)q->dwell_ms) / (float)INSPECT_CURVE_BINS;
    c->end_ms = 2.0f * t_end + (float)q->dwell_ms;
    if (s->zn_ready) {
        curve_zones_expect(s, p, sb, 0.0f, end);
    }
}

/* The release starts at `turn` at t_turn ms: the zones on the way back are expected from there, and a
 * zone the press did not come to (zn_off) is never passed. */
static void curve_zones_turn(inspect_seq_t *s, const inspect_point_t *p, int32_t turn, float t_turn)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    const inspect_press_t *q = &p->press;
    for (int i = 0; i < q->n_zones && i < INSPECT_ZONES_N_MAX; i++) {
        bool back = false;
        (void)inspect_zone_mm(q, i, &back);
        if (!s->zn_ready || (s->zn_off & (1u << i))) {
            c->zone_ms[i] = NAN;
        } else if (back) {
            c->zone_ms[i] = t_turn + press_ms(p, gap_mm(s, turn, s->zn_pos[i]));
        }
    }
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
    const int b = (int)(ms / c->bin_ms);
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

/* ---- Zones: the average force around each position, on its way ---- */

/* The zones of point p counted from `base` (Start, or the contact). */
static void zones_place(inspect_seq_t *s, const inspect_point_t *p, int32_t base)
{
    const inspect_press_t *q = &p->press;
    for (int i = 0; i < q->n_zones && i < INSPECT_ZONES_N_MAX; i++) {
        s->zn_pos[i] = forward(s, base, mm_to_units(s, inspect_zone_mm(q, i, NULL)));
    }
    s->zn_ready = true;
}

/* How close a sample must be to a zone to count; where the zones lie, unless they are counted from the
 * contact (then zones_place once the button is touched). */
static void zones_begin(inspect_seq_t *s, const inspect_point_t *p)
{
    const inspect_press_t *q = &p->press;
    memset(s->zn_sum, 0, sizeof(s->zn_sum));
    memset(s->zn_n, 0, sizeof(s->zn_n));
    memset(s->zn_tsum, 0, sizeof(s->zn_tsum));
    s->zn_off = 0;
    s->zn_ready = false;
    if (!q->from_contact) {
        zones_place(s, p, p->pos[AX_I]);
    }
    const float quarter = 0.25f * inspect_zone_step_mm(q);
    s->zn_win = mm_to_units(s, INSPECT_ZONE_WIN_MM < quarter ? INSPECT_ZONE_WIN_MM : quarter);
}

/* The press ended short of its target at `turn`: the zones deeper than that were not come to. Samples
 * near one of them (within its window, on the near side) do not measure it. */
static void zones_cut(inspect_seq_t *s, const inspect_point_t *p, int32_t turn)
{
    const inspect_press_t *q = &p->press;
    for (int i = 0; i < q->n_zones && i < INSPECT_ZONES_N_MAX && s->zn_ready; i++) {
        if (deeper(s, s->zn_pos[i], turn)) {
            s->zn_off |= (uint16_t)(1u << i);
            s->zn_sum[i] = 0;
            s->zn_n[i] = 0;
            s->zn_tsum[i] = 0;
        }
    }
}

typedef enum { WAY_IN, WAY_END, WAY_BACK } way_t; /* pressing, at End (dwell), releasing */

/* Force `gf` at Impact position `pos`, taken at t_us: into each zone of that way it is near, and when
 * it was into the curve's time of the zone. Standing at End adds nothing. */
static void zone_add(inspect_seq_t *s, int32_t pos, float gf, uint32_t t_us, way_t way)
{
    const inspect_press_t *q = &cur_point(s)->press;
    const int m = inspect_zones_in(q);
    const int n = q->n_zones < INSPECT_ZONES_N_MAX ? q->n_zones : INSPECT_ZONES_N_MAX;
    if (way == WAY_END || !s->zn_ready) {
        return;
    }
    for (int i = way == WAY_BACK ? m : 0; i < (way == WAY_BACK ? n : m); i++) {
        if (!(s->zn_off & (1u << i)) && dist(pos, s->zn_pos[i]) <= s->zn_win) {
            s->zn_sum[i] += gf;
            s->zn_n[i]++;
            s->zn_tsum[i] += curve_ms(s, t_us);
            s->curve[s->st.point].zone_ms[i] = (float)(s->zn_tsum[i] / s->zn_n[i]);
        }
    }
}

/* ---- The samples of the press: into the zones, and into the trace if there is one ---- */

static void press_begin(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p)
{
    s->trace_n = 0;
    s->trace_full = false;
    s->trace_on = s->trace != NULL && s->trace_cap > 0;
    s->tr_t = in->t_us; /* the samples of this step are from before the move */
    s->tr_pos = in->ax[AX_I].pos;
    zones_begin(s, p);
}

/* Samples since the last step, each at the Impact position of its time: linear between the
 * positions of the last step and of this one; into the zones and the curve. A load cell without a
 * sample stream gives the filtered force of the step instead. The trace takes the way in and the
 * dwell. */
static void press_feed(inspect_seq_t *s, const inspect_in_t *in, way_t way)
{
    if (in->t_us == s->tr_t) {
        return; /* this step is in already (two states in one step) */
    }
    const int32_t pos = in->ax[AX_I].pos;
    if (in->force_ok && in->samples == NULL) {
        zone_add(s, pos, in->force_gf, in->t_us, way);
        curve_put(s, in->t_us, in->force_gf, pos, way == WAY_BACK);
    }
    const double span = (double)(int32_t)(in->t_us - s->tr_t);
    for (int i = 0; i < in->n_samples && in->force_ok; i++) {
        double f = span > 0 ? (double)(int32_t)(in->samples[i].t_us - s->tr_t) / span : 1.0;
        f = f < 0 ? 0 : f > 1 ? 1 : f;
        const int32_t sp = (int32_t)lround(s->tr_pos + ((double)pos - s->tr_pos) * f);
        zone_add(s, sp, in->samples[i].gf, in->samples[i].t_us, way);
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
    }
    s->tr_t = in->t_us;
    s->tr_pos = pos;
}

static void judge(inspect_seq_t *s, const inspect_point_t *p, inspect_result_t *res)
{
    if (res->verdict == INSPECT_V_NG) {
        return; /* an earlier press of this point: keep what was wrong */
    }
    const int n = p->press.n_zones < INSPECT_ZONES_N_MAX ? p->press.n_zones : INSPECT_ZONES_N_MAX;
    uint16_t have = 0, bad = 0;
    bool all_set = true;
    memset(res->zone_gf, 0, sizeof(res->zone_gf));
    for (int i = 0; i < n; i++) {
        if (s->zn_n[i] > 0) {
            res->zone_gf[i] = (float)(s->zn_sum[i] / s->zn_n[i]);
            have |= (uint16_t)(1u << i);
        }
        const inspect_zone_t *z = &p->press.zone[i];
        if (!inspect_zone_set(z)) {
            all_set = false;
            continue;
        }
        const float gf = res->zone_gf[i];
        if (!(have & (1u << i)) || !(gf <= z->max_gf) || (z->min_gf > 0.0f && !(gf >= z->min_gf))) {
            bad |= (uint16_t)(1u << i);
        }
    }
    res->n_zones = (uint8_t)n;
    res->stroke_mm = p->press.stroke_mm;
    res->zone_have = have;
    res->zone_bad = bad;
    res->no_contact = !s->contact;
    res->verdict = bad || !s->contact ? INSPECT_V_NG : all_set ? INSPECT_V_OK : INSPECT_V_MEASURED;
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
        (void)s->port.stop(s->port.ctx, i);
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
    s->recover = s->st.state != INSPECT_ST_RECOVER && s->st.state != INSPECT_ST_STOPPING &&
                 s->st.run != INSPECT_RUN_HOME && impact_can_move(in);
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
        uint8_t v = INSPECT_V_OK;
        for (int i = 0; i < s->r.n_points; i++) {
            const inspect_result_t *res = &s->st.res[i];
            if (res->status == INSPECT_RES_DONE && (res->verdict == INSPECT_V_NG || v == INSPECT_V_OK)) {
                v = res->verdict;
            }
        }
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

/* Both X and A: MV_DONE when both arrived. */
static mv_res_t mv_poll_xa(inspect_seq_t *s, const inspect_in_t *in)
{
    const mv_res_t x = mv_poll(s, in, AX_X);
    if (x == MV_FAIL) {
        return MV_FAIL;
    }
    const mv_res_t a = mv_poll(s, in, AX_A);
    if (a == MV_FAIL) {
        return MV_FAIL;
    }
    return (x == MV_DONE && a == MV_DONE) ? MV_DONE : MV_RUN;
}

/* X and A may only be commanded while Impact stands at safe. */
static bool move_xa(inspect_seq_t *s, const inspect_in_t *in, int32_t x, int32_t a)
{
    if (in->ax[AX_I].busy || !at(s, in, AX_I, s->m.safe_impact)) {
        fail(s, in, INSPECT_ERR_INTERRUPTED, AX_I);
        return false;
    }
    return mv_send(s, in, AX_X, x, s->sc.ax[AX_X].vel) && mv_send(s, in, AX_A, a, s->sc.ax[AX_A].vel);
}

/* Send X or A, whichever is more than XA_NEAR_UNITS off, to the point again; one nearer is left alone:
 * a move sent to an axis standing near its target makes the drive drop the correction it was making, so
 * the axis first falls back and then creeps on again - A from 1 unit short to 8, back only to 3
 * (2026-12-06), from 2 short to 7 and from 3 to 8 (2026-12-08, the jerk back the user saw from Ready
 * to P1). s->xa_sent tells which went, for the run log. */
static bool resend_xa(inspect_seq_t *s, const inspect_in_t *in)
{
    if (in->ax[AX_I].busy || !at(s, in, AX_I, s->m.safe_impact)) {
        fail(s, in, INSPECT_ERR_INTERRUPTED, AX_I);
        return false;
    }
    const inspect_point_t *p = cur_point(s);
    s->xa_sent = 0;
    for (int ax = AX_X; ax <= AX_A; ax++) {
        if (dist(in->ax[ax].pos, p->pos[ax]) > XA_NEAR_UNITS) {
            if (!mv_send(s, in, ax, p->pos[ax], s->sc.ax[ax].vel)) {
                return false;
            }
            s->xa_sent |= (uint8_t)(1u << ax);
        }
    }
    return true;
}

/* X and A must keep the point while the probe is near the button. */
static bool xa_hold(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    for (int ax = AX_X; ax <= AX_A; ax++) {
        if (in->ax[ax].busy || !at(s, in, ax, p->pos[ax])) {
            fail(s, in, INSPECT_ERR_XA_MOVED, ax);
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

/* After the last press of a point: the next point, or the end of the cycle. */
static void advance(inspect_seq_t *s)
{
    const int n = next_point(s, s->st.point);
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
 * once Impact stands; the zones it came to are judged when the release ends, and the point is NG. */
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
    if (s->contact) {
        res->travel_mm = (float)((double)((int64_t)pos - s->contact_pos) * s->m.impact_dir / s->sc.impact_units_per_mm);
    }
    trace_analyze(s, p, res);
    res->limit_hit = true;
    res->limit_mm = (float)((double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    go(s, INSPECT_ST_RELEASE);
}

/* ---- Watches that run in every state ---- */

static bool health(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!in->bus_ok) {
        fail(s, in, INSPECT_ERR_BUS, -1);
        return false;
    }
    const bool enabling = s->st.run == INSPECT_RUN_HOME && s->st.state == INSPECT_ST_PREPARE;
    /* Bringing Impact back to safe after an error only needs Impact: X or A may be what failed. */
    const bool impact_only = s->st.state == INSPECT_ST_RECOVER;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        const inspect_axis_in_t *a = &in->ax[ax];
        if (impact_only && ax != AX_I) {
            continue;
        }
        const uint8_t err = !a->present ? INSPECT_ERR_AXIS_MISSING
                            : a->fault ? INSPECT_ERR_AXIS_FAULT
                            : (!a->enabled && !enabling) ? INSPECT_ERR_AXIS_OFF
                            : INSPECT_ERR_NONE;
        if (err != INSPECT_ERR_NONE) {
            fail(s, in, err, ax);
            return false;
        }
    }
    return true;
}

static bool force_watch(inspect_seq_t *s, const inspect_in_t *in)
{
    if (s->st.run == INSPECT_RUN_HOME) {
        return true;
    }
    if (!in->force_ok) {
        if (s->st.run == INSPECT_RUN_CYCLE) {
            fail(s, in, INSPECT_ERR_NO_FORCE, -1);
            return false;
        }
        return true;
    }
    if (!s->tared) {
        return true; /* the reading still has its offset */
    }
    if (pressing_state(s->st.state)) {
        const float limit = cur_point(s)->press.limit_gf;
        if (in->force_gf <= 1.5f * limit) {
            if (in->force_gf > limit && s->st.state != INSPECT_ST_RELEASE) {
                test_limit(s, in); /* stop pressing, back off; backing off may start above the limit */
            }
            return true;
        }
        if (in->force_gf > limit) {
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

static void st_prepare(inspect_seq_t *s, const inspect_in_t *in)
{
    const bool home = s->st.run == INSPECT_RUN_HOME;
    if (!s->entered) {
        s->entered = true;
        for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
            /* An old error (a jog time-out, a refused command) would look like a failed move. */
            if (in->ax[ax].error && !s->port.clear(s->port.ctx, ax)) {
                fail(s, in, INSPECT_ERR_COMMAND, ax);
                return;
            }
            if (home && !in->ax[ax].enabled && !s->port.enable(s->port.ctx, ax)) {
                fail(s, in, INSPECT_ERR_COMMAND, ax);
                return;
            }
        }
        return;
    }
    if (since(s, s->t_state) < CMD_LATENCY_MS) {
        return;
    }
    bool all_on = true;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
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
    if (all_on) {
        go(s, home ? INSPECT_ST_HOME_IMPACT : s->st.run == INSPECT_RUN_CYCLE ? INSPECT_ST_CLAMP : INSPECT_ST_FIRST_TARE);
    }
}

/* Home the axes of `mask` (bit per role) together. */
static mv_res_t home_axes(inspect_seq_t *s, const inspect_in_t *in, unsigned mask)
{
    if (!s->entered) {
        s->entered = true;
        for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
            if ((mask & (1u << ax)) && !s->port.home(s->port.ctx, ax)) {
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
        if (!(mask & (1u << ax))) {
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
    if (s->st.run == INSPECT_RUN_GOTO) {
        s->st.point = s->rq.point;
    } else {
        s->st.point = (int8_t)next_point(s, -1);
        s->st.press = 0;
    }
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

static void st_move_xa(inspect_seq_t *s, const inspect_in_t *in, bool to_load, uint8_t next)
{
    if (!s->entered) {
        s->entered = true;
        const int32_t x = to_load ? s->m.load_pos[0] : cur_point(s)->pos[AX_X];
        const int32_t a = to_load ? s->m.load_pos[1] : cur_point(s)->pos[AX_A];
        if (!move_xa(s, in, x, a)) {
            return;
        }
    }
    if (mv_poll_xa(s, in) == MV_DONE) {
        if (next == INSPECT_ST_IDLE) {
            finish(s, true);
        } else {
            go(s, next);
        }
    }
}

/* X or A, whichever is more than `tol` units from the point; -1: neither */
static int xa_off(const inspect_seq_t *s, const inspect_in_t *in, int64_t tol)
{
    const inspect_point_t *p = cur_point(s);
    for (int ax = AX_X; ax <= AX_A; ax++) {
        if (dist(in->ax[ax].pos, p->pos[ax]) > tol) {
            return ax;
        }
    }
    return -1;
}

/* The settle time; in a cycle then X and A on the point (see the top of inspect_seq.h). */
static void st_xa_settle(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->entered) {
        s->entered = true;
        s->xa_phase = 0;
        s->xa_tries = 0;
        s->xa_sent = 0;
    }
    switch (s->xa_phase) {
    case 0: /* the settle time */
        if (since(s, s->t_state) < s->m.settle_ms) {
            return;
        }
        if (s->st.run == INSPECT_RUN_CYCLE && xa_off(s, in, XA_EXACT_UNITS) >= 0) {
            s->xa_phase = 1;
            s->t_state = s->now;
            return;
        }
        break;
    case 1: /* waiting for X and A to come within XA_EXACT_UNITS (they creep there after a move) */
        if (xa_off(s, in, XA_EXACT_UNITS) < 0) {
            break;
        }
        if (since(s, s->t_state) < XA_EXACT_WAIT_MS) {
            return;
        }
        if (xa_off(s, in, XA_NEAR_UNITS) < 0) {
            break; /* the drive stopped correcting a few units short: left there, see resend_xa() */
        }
        if (s->xa_tries >= XA_EXACT_TRIES) {
            fail(s, in, INSPECT_ERR_XA_OFF, xa_off(s, in, XA_NEAR_UNITS));
            return;
        }
        if (resend_xa(s, in)) {
            s->xa_tries++;
            s->xa_phase = 2;
        }
        return;
    default: /* the move sent again: then the settle time again */
        if (mv_poll_xa(s, in) == MV_DONE) {
            s->xa_phase = 0;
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
    if (!s->entered && !xa_hold(s, in)) {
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

/* The press ends before the target of its move: at the stop force; from_contact also stroke_mm past the
 * contact, or stroke_mm past Start with nothing touched. */
static bool press_short(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p, inspect_result_t *res)
{
    const inspect_press_t *q = &p->press;
    if (s->contact && q->stop_gf > 0.0f && in->force_gf >= q->stop_gf) {
        res->stop_hit = true;
        return true;
    }
    if (!q->from_contact) {
        return false;
    }
    const int32_t lim = forward(s, s->contact ? s->contact_pos : p->pos[AX_I], mm_to_units(s, q->stroke_mm));
    return !deeper(s, lim, in->ax[AX_I].pos);
}

/* Standby to End at measuring speed, in one move. The contact is where the force first reaches
 * contact_gf on the way; the limit force is watched by force_watch(). The move is stopped short of its
 * target by the options of the press (press_short): where Impact then stands is the End of this press. */
static void st_press(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    const inspect_press_t *q = &p->press;
    inspect_result_t *res = &s->st.res[s->st.point];
    if (!xa_hold(s, in)) {
        return;
    }
    if (!s->entered) {
        s->entered = true;
        s->contact = false;
        s->press_halt = false;
        res->stop_hit = false;
        s->peak_gf = in->force_gf;
        press_begin(s, in, p);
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
        if (q->from_contact) {
            zones_place(s, p, s->contact_pos);
            curve_zones_expect(s, p, s->contact_pos, curve_ms(s, in->t_us),
                               forward(s, s->contact_pos, mm_to_units(s, q->stroke_mm)));
        }
    }
    if (!s->press_halt && press_short(s, in, p, res)) {
        (void)s->port.stop(s->port.ctx, AX_I);
        s->mv[AX_I].active = false;
        s->press_halt = true;
        s->t_halt = s->now;
    }
    if (s->press_halt) { /* the samples go on into the zones until Impact stands */
        if (since(s, s->t_halt) < CMD_LATENCY_MS || in->ax[AX_I].busy) {
            if (since(s, s->t_halt) > STOP_TIMEOUT_MS) {
                fail(s, in, INSPECT_ERR_TIMEOUT, AX_I);
            }
            return;
        }
        zones_cut(s, p, in->ax[AX_I].pos);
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
    if (!xa_hold(s, in)) {
        return;
    }
    press_feed(s, in, WAY_END);
    inspect_curve_t *c = &s->curve[s->st.point];
    if (isnan(c->at_end_ms)) {
        c->at_end_ms = curve_ms(s, in->t_us);
    }
    if (since(s, s->t_state) >= cur_point(s)->press.dwell_ms) {
        go(s, INSPECT_ST_RELEASE); /* it sends the release, then analyses the trace */
    }
}

/* End back to standby at measuring speed, the zones of the way back on the way; then the point is
 * judged. The next press of the point starts there. */
static void st_release(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    if (!xa_hold(s, in)) {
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
            zones_cut(s, p, in->ax[AX_I].pos);
        }
        s->entered = true;
        if (!mv_send(s, in, AX_I, standby_pos(s, p), mm_s_to_units(s, p->press.press_mm_s))) {
            return;
        }
        inspect_curve_t *c = &s->curve[s->st.point];
        c->back_ms = curve_ms(s, in->t_us);
        c->end_ms = c->back_ms + press_ms(p, gap_mm(s, in->ax[AX_I].pos, standby_pos(s, p)));
        curve_zones_turn(s, p, in->ax[AX_I].pos, c->back_ms);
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
            go(s, INSPECT_ST_HOME_XA);
        }
        break;
    case INSPECT_ST_HOME_XA:
        if (home_axes(s, in, (1u << AX_X) | (1u << AX_A)) == MV_DONE) {
            go(s, INSPECT_ST_HOME_LOAD);
        }
        break;
    case INSPECT_ST_HOME_LOAD:
        st_move_xa(s, in, true, INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_UNLOAD:
        st_move_xa(s, in, true, s->st.run == INSPECT_RUN_CYCLE ? INSPECT_ST_UNFIX : INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_CLAMP:
        if (!s->m.use_clamp) {
            go(s, INSPECT_ST_FIX); /* fix only; UNCLAMP does not wait for a clamp that is off */
            break;
        }
        st_fixture(s, &s->st.clamp, true, s->m.clamp_ms, INSPECT_ST_FIX);
        break;
    case INSPECT_ST_FIX:
        st_fixture(s, &s->st.fix, true, s->m.fix_ms, INSPECT_ST_FIRST_TARE);
        break;
    case INSPECT_ST_UNFIX:
        st_fixture(s, &s->st.fix, false, s->m.fix_ms, INSPECT_ST_UNCLAMP);
        break;
    case INSPECT_ST_UNCLAMP:
        st_fixture(s, &s->st.clamp, false, s->m.clamp_ms, INSPECT_ST_IDLE);
        break;
    case INSPECT_ST_FIRST_TARE:
        st_first_tare(s, in);
        break;
    case INSPECT_ST_RETRACT:
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            go(s, INSPECT_ST_MOVE_XA);
        }
        break;
    case INSPECT_ST_MOVE_XA:
        st_move_xa(s, in, s->st.point < 0, INSPECT_ST_XA_SETTLE);
        break;
    case INSPECT_ST_XA_SETTLE:
        st_xa_settle(s, in);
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
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            if (s->st.test) {
                go(s, INSPECT_ST_UNFIX); /* X and A stay on the point; the watch is released */
            } else {
                go(s, INSPECT_ST_UNLOAD);
            }
        }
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
    if (s->st.busy || s->st.state == INSPECT_ST_ERROR || s->hand) { /* hand: the fixture is switching */
        return INSPECT_ERR_BUSY;
    }
    if (rq->run < INSPECT_RUN_HOME || rq->run > INSPECT_RUN_GOTO) {
        return INSPECT_ERR_RECIPE;
    }
    if (!in->bus_ok) {
        return INSPECT_ERR_BUS;
    }
    const bool home = rq->run == INSPECT_RUN_HOME;
    for (int ax = 0; ax < INSPECT_AX_COUNT; ax++) {
        const inspect_axis_in_t *a = &in->ax[ax];
        const inspect_err_t err = !a->present ? INSPECT_ERR_AXIS_MISSING
                                  : a->fault ? INSPECT_ERR_AXIS_FAULT
                                  : a->busy ? INSPECT_ERR_BUSY
                                  : home ? INSPECT_ERR_NONE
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
        if (rq->run == INSPECT_RUN_CYCLE && !in->force_ok) {
            return INSPECT_ERR_NO_FORCE;
        }
    } else if (rq->run == INSPECT_RUN_GOTO) {
        if (rq->point >= r->n_points) {
            return INSPECT_ERR_RECIPE;
        }
        if (rq->point >= 0 && rq->standby &&
            ((int64_t)r->pt[rq->point].pos[AX_I] - m->safe_impact) * (m->impact_dir < 0 ? -1 : 1) <= 0) {
            return INSPECT_ERR_RECIPE; /* Start not in front of safe */
        }
        if (rq->point >= 0 && rq->standby && !(sc->impact_units_per_mm > 0.0)) {
            return INSPECT_ERR_SCALE; /* the standby is given in mm */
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
    s->stop_req = false;
    s->tared = false;
    s->sent_tare = false;
    s->recover = false;
    s->pending_err = INSPECT_ERR_NONE;
    s->pending_axis = -1;
    s->pending_axis_error = 0;
    s->st.run = rq->run;
    s->st.test = rq->run == INSPECT_RUN_CYCLE && rq->point >= 0 && rq->test;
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
    } else if (rq->run == INSPECT_RUN_CYCLE) {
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
    if (!m->use_clamp) { /* fix only; a clamp left on from before goes off with the release */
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

    if (s->st.state != INSPECT_ST_STOPPING) {
        if (health(s, in) && s->st.state != INSPECT_ST_RECOVER) {
            if (s->stop_req) {
                s->stop_req = false;
                s->recover = s->st.run != INSPECT_RUN_HOME && impact_can_move(in);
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
        [INSPECT_ST_CLAMP] = "Clamping the watch",
        [INSPECT_ST_FIX] = "Fixing the watch",
        [INSPECT_ST_UNFIX] = "Releasing the watch",
        [INSPECT_ST_UNCLAMP] = "Releasing the watch",
        [INSPECT_ST_HOME_IMPACT] = "Homing Impact",
        [INSPECT_ST_HOME_IMPACT_SAFE] = "Impact to safe",
        [INSPECT_ST_HOME_XA] = "Homing X and A",
        [INSPECT_ST_HOME_LOAD] = "X/A to load position",
        [INSPECT_ST_FIRST_TARE] = "Zeroing force",
        [INSPECT_ST_RETRACT] = "Impact to safe",
        [INSPECT_ST_MOVE_XA] = "Moving X/A",
        [INSPECT_ST_XA_SETTLE] = "Settling",
        [INSPECT_ST_APPROACH] = "Impact to standby",
        [INSPECT_ST_TARE] = "Zeroing force",
        [INSPECT_ST_PRESS] = "Pressing",
        [INSPECT_ST_DWELL] = "Holding at End",
        [INSPECT_ST_RELEASE] = "Releasing",
        [INSPECT_ST_END_RETRACT] = "Impact to safe",
        [INSPECT_ST_UNLOAD] = "X/A to load position",
        [INSPECT_ST_STOPPING] = "Stopping",
        [INSPECT_ST_RECOVER] = "Impact back to safe",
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
        [INSPECT_ERR_SCALE] = "Impact axis has no mm scale",
        [INSPECT_ERR_NO_FORCE] = "No load cell reading",
        [INSPECT_ERR_COLLISION] = "Force on the probe during a move",
        [INSPECT_ERR_NO_CONTACT] = "No contact force by End",
        [INSPECT_ERR_OVERLOAD] = "Force above the limit",
        [INSPECT_ERR_XA_MOVED] = "X or A left the point during the press",
        [INSPECT_ERR_BUSY] = "Busy, or an error waits for reset",
        [INSPECT_ERR_EMERGENCY] = "Emergency stop",
        [INSPECT_ERR_NO_CODE] = "Scan the QR code first",
        [INSPECT_ERR_NO_WATCH] = "No watch in the fixture",
        [INSPECT_ERR_XA_OFF] = "X or A not exactly on the point",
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

const char *inspect_axis_role_text(int role)
{
    switch (role) {
    case INSPECT_AX_X:      return "X";
    case INSPECT_AX_A:      return "A";
    case INSPECT_AX_IMPACT: return "Impact";
    default:                return "";
    }
}
