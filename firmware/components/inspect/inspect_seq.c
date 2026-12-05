/*
 * Inspection sequence (inspect_seq.h). Portable C: no ESP-IDF, no allocation, no blocking.
 *
 * Axis commands are queued by the port and taken by the EtherCAT cycle a moment later, so right
 * after a command the status still shows the axis as it was before. Every wait on an axis
 * therefore ignores its status for CMD_LATENCY_MS after the command.
 */

#include <math.h>
#include <string.h>
#include "inspect_seq.h"

#define CMD_LATENCY_MS     5      /* a queued command shows in the axis status within this time */
#define ENABLE_TIMEOUT_MS  5000
#define HOME_TIMEOUT_MS    130000 /* above the axis layer's own homing time-out (120 s) */
#define STOP_TIMEOUT_MS    6000   /* above the axis layer's stop time-out (5 s) */
#define MOVE_MARGIN_MS     3000
#define CHECK_TOL_MM       0.02   /* Impact may rest this far short of a check position at End */

#define AX_X INSPECT_AX_X
#define AX_A INSPECT_AX_A
#define AX_I INSPECT_AX_IMPACT

typedef enum { MV_RUN, MV_DONE, MV_FAIL } mv_res_t;

/* ---- Small helpers ---- */

static uint32_t since(const inspect_seq_t *s, uint32_t t)
{
    return s->now - t; /* wraps correctly */
}

static void go(inspect_seq_t *s, uint8_t state)
{
    s->st.state = state;
    s->t_state = s->now;
    s->entered = false;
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

/* stroke_mm past Start. */
static int32_t end_pos(const inspect_seq_t *s, const inspect_point_t *p)
{
    return forward(s, p->pos[AX_I], mm_to_units(s, p->press.stroke_mm));
}

/* Impact position in mm from Start, + towards the button. */
static double from_start_mm(const inspect_seq_t *s, const inspect_point_t *p, int32_t pos)
{
    return (double)((int64_t)pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm;
}

/* ---- Force curve of the press ---- */

static void curve_clear(inspect_curve_t *c)
{
    for (int i = 0; i < INSPECT_CURVE_BINS; i++) {
        c->press[i] = NAN;
        c->release[i] = NAN;
    }
    c->seq++;
}

/* Start the curve of the current point: bins from the standby to End. */
static void curve_begin(inspect_seq_t *s, const inspect_point_t *p)
{
    inspect_curve_t *c = &s->curve[s->st.point];
    s->curve_from = standby_pos(s, p);
    s->curve_to = end_pos(s, p);
    const double upm = s->sc.impact_units_per_mm;
    c->x0_mm = (float)((double)((int64_t)s->curve_from - p->pos[AX_I]) * s->m.impact_dir / upm);
    c->x1_mm = (float)((double)((int64_t)s->curve_to - p->pos[AX_I]) * s->m.impact_dir / upm);
    curve_clear(c);
}

static void curve_add(inspect_seq_t *s, const inspect_in_t *in, bool release)
{
    const int64_t span = ((int64_t)s->curve_to - s->curve_from) * s->m.impact_dir;
    if (span <= 0 || !in->force_ok) {
        return;
    }
    const int64_t d = ((int64_t)in->ax[AX_I].pos - s->curve_from) * s->m.impact_dir;
    int64_t bin = (d * (INSPECT_CURVE_BINS - 1) + span / 2) / span;
    bin = bin < 0 ? 0 : bin > INSPECT_CURVE_BINS - 1 ? INSPECT_CURVE_BINS - 1 : bin;
    inspect_curve_t *c = &s->curve[s->st.point];
    float *v = release ? &c->release[bin] : &c->press[bin];
    if (release || isnan(*v) || in->force_gf > *v) {
        *v = in->force_gf;
    }
    c->seq++;
}

/* ---- Press trace: every load-cell sample of the press and the dwell ---- */

static void trace_begin(inspect_seq_t *s, const inspect_in_t *in)
{
    s->trace_n = 0;
    s->trace_full = false;
    s->trace_on = s->trace != NULL && s->trace_cap > 0;
    s->tr_t = in->t_us; /* the samples of this step are from before the move */
    s->tr_pos = in->ax[AX_I].pos;
}

/* Samples since the last step, each at the Impact position of its time: linear between the
 * positions of the last step and of this one. */
static void trace_feed(inspect_seq_t *s, const inspect_in_t *in)
{
    if (!s->trace_on) {
        return;
    }
    const int32_t pos = in->ax[AX_I].pos;
    const double span = (double)(int32_t)(in->t_us - s->tr_t);
    for (int i = 0; i < in->n_samples && in->force_ok; i++) {
        double f = span > 0 ? (double)(int32_t)(in->samples[i].t_us - s->tr_t) / span : 1.0;
        f = f < 0 ? 0 : f > 1 ? 1 : f;
        if (s->trace_n >= s->trace_cap) {
            s->trace_full = true;
            break;
        }
        inspect_trace_pt_t *t = &s->trace[s->trace_n++];
        t->pos = (int32_t)lround(s->tr_pos + ((double)pos - s->tr_pos) * f);
        t->gf = in->samples[i].gf;
    }
    s->tr_t = in->t_us;
    s->tr_pos = pos;
}

/* ---- Forces at the check positions ---- */

static void check_put(inspect_seq_t *s, int i, float gf, double mm)
{
    s->ck_gf[i] = gf;
    s->ck_mm[i] = (float)mm;
    s->ck_have |= (uint8_t)(1u << i);
}

/* One move: the filtered force where Impact passes a position. Only used if the trace cannot be. */
static void check_steps(inspect_seq_t *s, const inspect_in_t *in, const inspect_point_t *p, double tol_mm)
{
    if (p->press.stop || !in->force_ok) {
        return;
    }
    const double x = from_start_mm(s, p, in->ax[AX_I].pos);
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        if (!(s->ck_have & (1u << i)) && x >= p->press.chk[i].at_mm - tol_mm) {
            check_put(s, i, in->force_gf, x);
        }
    }
}

/* One move: the smoothed force where the trace passes each position, between two samples. */
static void check_trace(inspect_seq_t *s, const inspect_point_t *p, int n)
{
    const inspect_trace_pt_t *t = s->trace;
    for (int c = 0; c < INSPECT_CHECKS && !p->press.stop; c++) {
        const double at = p->press.chk[c].at_mm;
        int i = 0;
        while (i < n && from_start_mm(s, p, t[i].pos) < at) {
            i++;
        }
        if (i == n) { /* the drive came to rest just short of End */
            if (from_start_mm(s, p, t[n - 1].pos) >= at - CHECK_TOL_MM) {
                check_put(s, c, t[n - 1].sm, at);
            }
            continue;
        }
        float gf = t[i].sm;
        if (i > 0) {
            const double a = from_start_mm(s, p, t[i - 1].pos), b = from_start_mm(s, p, t[i].pos);
            gf = (float)(t[i - 1].sm + ((double)t[i].sm - t[i - 1].sm) * (b > a ? (at - a) / (b - a) : 1.0));
        }
        check_put(s, c, gf, at);
    }
}

static void judge(inspect_seq_t *s, const inspect_point_t *p, inspect_result_t *res)
{
    if (res->verdict == INSPECT_V_NG) {
        return; /* an earlier press of this point: keep what was wrong */
    }
    uint8_t bad = 0;
    bool all_set = true;
    for (int i = 0; i < INSPECT_CHECKS; i++) {
        const inspect_check_t *c = &p->press.chk[i];
        if (!inspect_check_set(c)) {
            all_set = false;
            continue;
        }
        const bool have = (s->ck_have & (1u << i)) != 0;
        if (!have || !(s->ck_gf[i] <= c->max_gf) || (c->min_gf > 0.0f && !(s->ck_gf[i] >= c->min_gf))) {
            bad |= (uint8_t)(1u << i);
        }
    }
    memcpy(res->chk_gf, s->ck_gf, sizeof(res->chk_gf));
    memcpy(res->chk_mm, s->ck_mm, sizeof(res->chk_mm));
    res->chk_have = s->ck_have;
    res->chk_bad = bad;
    res->no_contact = !s->contact;
    res->verdict = bad || !s->contact ? INSPECT_V_NG : all_set ? INSPECT_V_OK : INSPECT_V_MEASURED;
}

/* Smooth the trace (Savitzky-Golay, quadratic, centred: no lag, a rounded peak keeps its height),
 * then take the contact, travel, peak and press curve from it. Nothing changes if the trace is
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
        /* c_k = 3 (3m^2 + 3m - 1 - 5k^2) / ((2m + 3)(2m + 1)(2m - 1)) */
        const double base = 3.0 * m * m + 3.0 * m - 1.0;
        double acc = 0;
        for (int k = -m; k <= m; k++) {
            acc += (base - 5.0 * k * k) * t[i + k].gf;
        }
        t[i].sm = (float)(acc * 3.0 / ((2.0 * m + 3) * (2.0 * m + 1) * (2.0 * m - 1)));
    }
    check_trace(s, p, n);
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
    s->peak_gf = p->press.stop ? fmaxf(peak, s->peak_gf) : peak; /* the trace has no standing samples */
    res->contact_pos = cpos;
    res->contact_mm = (float)((double)((int64_t)cpos - p->pos[AX_I]) * s->m.impact_dir / upm);
    res->travel_mm = (float)((double)((int64_t)t[n - 1].pos - cpos) * s->m.impact_dir / upm);

    const int64_t span = ((int64_t)s->curve_to - s->curve_from) * s->m.impact_dir;
    if (span <= 0) {
        return;
    }
    inspect_curve_t *c = &s->curve[s->st.point];
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        c->press[b] = NAN;
    }
    for (int i = 0; i < n; i++) {
        const int64_t d = ((int64_t)t[i].pos - s->curve_from) * s->m.impact_dir;
        int64_t bin = (d * (INSPECT_CURVE_BINS - 1) + span / 2) / span;
        bin = bin < 0 ? 0 : bin > INSPECT_CURVE_BINS - 1 ? INSPECT_CURVE_BINS - 1 : bin;
        float *v = &c->press[bin];
        if (isnan(*v) || t[i].sm > *v) {
            *v = t[i].sm;
        }
    }
    c->seq++;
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
        }
        s->st.cycles++;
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
    mv->target = pos;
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
    if (since(s, mv->t_sent) < CMD_LATENCY_MS) {
        return MV_RUN;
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
        if (in->force_gf > cur_point(s)->press.limit_gf) {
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

static void st_xa_settle(inspect_seq_t *s, const inspect_in_t *in)
{
    (void)in;
    if (since(s, s->t_state) < s->m.settle_ms) {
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
        s->press_on = false;
        go(s, INSPECT_ST_PRESS);
    }
}

/* Standby to End at measuring speed: in one move, or with press.stop from one check position to the
 * next. The contact is where the force first reaches contact_gf on the way; the limit force is
 * watched by force_watch(). */
static void st_press(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    inspect_result_t *res = &s->st.res[s->st.point];
    if (!xa_hold(s, in)) {
        return;
    }
    if (!s->press_on) {
        s->press_on = true;
        s->leg = p->press.stop ? 0 : INSPECT_CHECKS;
        s->contact = false;
        s->peak_gf = in->force_gf;
        s->ck_have = 0;
        curve_begin(s, p);
        trace_begin(s, in);
    } else {
        trace_feed(s, in);
    }
    if (!s->entered) {
        s->entered = true;
        const int32_t to = s->leg < INSPECT_CHECKS
                               ? forward(s, p->pos[AX_I], mm_to_units(s, p->press.chk[s->leg].at_mm))
                               : end_pos(s, p);
        if (!mv_send(s, in, AX_I, to, mm_s_to_units(s, p->press.press_mm_s))) {
            return;
        }
    }
    check_steps(s, in, p, 0.0);
    curve_add(s, in, false);
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!s->contact && in->force_gf >= p->press.contact_gf) {
        s->contact = true;
        s->contact_pos = in->ax[AX_I].pos;
        res->contact_pos = s->contact_pos;
        res->contact_mm =
            (float)((double)((int64_t)s->contact_pos - p->pos[AX_I]) * s->m.impact_dir / s->sc.impact_units_per_mm);
    }
    if (mv_poll(s, in, AX_I) != MV_DONE) {
        return;
    }
    if (s->leg < INSPECT_CHECKS) {
        s->ck_sum = 0;
        s->ck_n = 0;
        go(s, INSPECT_ST_CHECK);
        return;
    }
    check_steps(s, in, p, CHECK_TOL_MM);
    res->travel_mm = !s->contact ? 0.0f : (float)((double)((int64_t)in->ax[AX_I].pos - s->contact_pos) *
                                                  s->m.impact_dir / s->sc.impact_units_per_mm);
    go(s, INSPECT_ST_DWELL);
}

/* Standing at a check position: wait stop_ms, average the force, go on. The samples of the wait are
 * not part of the trace (they would fill it and bend the smoothing). */
static void st_check(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    if (!xa_hold(s, in)) {
        return;
    }
    s->tr_t = in->t_us;
    s->tr_pos = in->ax[AX_I].pos;
    curve_add(s, in, false);
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!s->contact && in->force_gf >= p->press.contact_gf) { /* first seen while standing */
        s->contact = true;
        s->contact_pos = in->ax[AX_I].pos;
        s->st.res[s->st.point].contact_pos = s->contact_pos;
        s->st.res[s->st.point].contact_mm = (float)from_start_mm(s, p, s->contact_pos);
    }
    if (since(s, s->t_state) <= p->press.stop_ms) {
        return;
    }
    if (in->n_samples > 0) {
        for (int i = 0; i < in->n_samples; i++) {
            s->ck_sum += in->samples[i].gf;
        }
        s->ck_n += in->n_samples;
    } else if (s->ck_n == 0 || s->trace == NULL) {
        s->ck_sum += in->force_gf; /* a load cell without a sample stream */
        s->ck_n++;
    }
    if (since(s, s->t_state) < (uint32_t)p->press.stop_ms + INSPECT_STOP_READ_MS) {
        return;
    }
    check_put(s, s->leg, (float)(s->ck_sum / s->ck_n), from_start_mm(s, p, in->ax[AX_I].pos));
    s->leg++;
    go(s, INSPECT_ST_PRESS);
}

static void st_dwell(inspect_seq_t *s, const inspect_in_t *in)
{
    if (in->force_gf > s->peak_gf) {
        s->peak_gf = in->force_gf;
    }
    if (!xa_hold(s, in)) {
        return;
    }
    trace_feed(s, in);
    curve_add(s, in, false);
    if (since(s, s->t_state) >= cur_point(s)->press.dwell_ms) {
        trace_analyze(s, cur_point(s), &s->st.res[s->st.point]);
        judge(s, cur_point(s), &s->st.res[s->st.point]);
        go(s, INSPECT_ST_RELEASE);
    }
}

/* End back to standby at measuring speed; the next press of the point starts there. */
static void st_release(inspect_seq_t *s, const inspect_in_t *in)
{
    const inspect_point_t *p = cur_point(s);
    if (!xa_hold(s, in)) {
        return;
    }
    if (!s->entered) {
        s->entered = true;
        if (!mv_send(s, in, AX_I, standby_pos(s, p), mm_s_to_units(s, p->press.press_mm_s))) {
            return;
        }
    }
    curve_add(s, in, true);
    if (mv_poll(s, in, AX_I) != MV_DONE) {
        return;
    }
    inspect_result_t *res = &s->st.res[s->st.point];
    res->peak_gf = s->peak_gf;
    res->presses = s->st.press;
    res->status = INSPECT_RES_DONE;
    if (s->st.press < p->press.repeat) {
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
    case INSPECT_ST_CHECK:
        st_check(s, in);
        break;
    case INSPECT_ST_DWELL:
        st_dwell(s, in);
        break;
    case INSPECT_ST_RELEASE:
        st_release(s, in);
        break;
    case INSPECT_ST_END_RETRACT:
        if (impact_rapid(s, in, s->m.safe_impact) == MV_DONE) {
            go(s, INSPECT_ST_UNLOAD);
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
    if (s->st.busy || s->st.state == INSPECT_ST_ERROR) {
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
    s->st.error = INSPECT_ERR_NONE;
    s->st.err_axis = -1;
    s->st.axis_error = 0;
    s->st.point = -1;
    s->st.press = 0;
    s->st.busy = true;
    s->st.done = false;
    s->st.verdict = INSPECT_V_NONE;
    s->st.run_ms = 0;
    if (rq->run == INSPECT_RUN_CYCLE) {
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
    if (s->st.run == INSPECT_RUN_CYCLE && s->st.point >= 0) {
        s->st.res[s->st.point].status = INSPECT_RES_FAILED;
    }
    s->recover = false;
    s->stop_req = false;
    stop_all(s);
    go(s, INSPECT_ST_STOPPING);
}

bool inspect_seq_hold(inspect_seq_t *s, bool on)
{
    if (s->st.busy) {
        return false;
    }
    s->st.clamp = s->st.fix = on;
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
        [INSPECT_ST_CHECK] = "Reading the force",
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
        [INSPECT_ERR_COMMAND] = "Axis command queue full",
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
