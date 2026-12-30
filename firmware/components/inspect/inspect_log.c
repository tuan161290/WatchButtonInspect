/*
 * Run log (inspect_log.h).
 *
 * Text ring of LOG_BYTES in PSRAM. An entry (a run or a refused start) begins with a "====" line;
 * the ring keeps where the last ENTRIES entries begin, so 'insp log 3' prints the last three. The
 * oldest text is overwritten first.
 *
 * Times in a run are seconds since its start (+0.000); positions are in the units of the header
 * (as set in Settings > Servo), X = the Impact role, Y = along the phone, A only on a machine that has
 * it; forces in gf since the last tare.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "inspect_log.h"

#define LOG_BYTES (256 * 1024)
#define ENTRIES   128
#define BB_N      64  /* black box: the last steps, 2 ms each */
#define BB_DUMP   40  /* of them in a failure report: 80 ms */
#define LINE_LEN  320

#define AX_Y INSPECT_AX_Y
#define AX_A INSPECT_AX_A
#define AX_I INSPECT_AX_IMPACT

typedef struct {
    uint32_t t;
    uint8_t state;
    uint8_t busy; /* bit per role: the axis moves */
    uint16_t sw[INSPECT_AX_COUNT];
    int32_t pos[INSPECT_AX_COUNT];
    float gf;
} snap_t;

static EXT_RAM_BSS_ATTR char s_buf[LOG_BYTES];
static EXT_RAM_BSS_ATTR snap_t s_bb[BB_N];
static uint32_t s_bb_n;
static uint32_t s_total;              /* bytes written since the log was cleared */
static uint32_t s_entry_at[ENTRIES];  /* s_total where each entry began, by entry number % ENTRIES */
static uint32_t s_entries;
static SemaphoreHandle_t s_mx;

static double s_upp[INSPECT_AX_COUNT] = {1.0, 1.0, 1.0};
static const char *s_unit[INSPECT_AX_COUNT] = {"units", "units", "units"};

/* The run being followed. */
static struct {
    bool busy;
    uint32_t t0;
    uint32_t runs;
    bool fail_logged;
    bool fix, clamp;
    bool sent_tare;
    bool tare_open; /* a tare was sent: the force after it goes on the next state line */
    float pre_tare;
    uint8_t last_state;
    int8_t press_point;
    uint32_t printed; /* bit per point: its result line is written (after the release) */
    uint32_t move_n[INSPECT_AX_COUNT];
    uint8_t ya_tries; /* how often the sequence sent Y or A to the point again (inspect_seq_t) */
} L;

/* ---- The ring ---- */

static void put(const char *p, size_t n)
{
    if (s_mx == NULL || n == 0) {
        return;
    }
    xSemaphoreTake(s_mx, portMAX_DELAY);
    const uint32_t at = s_total % LOG_BYTES;
    const size_t first = n < LOG_BYTES - at ? n : LOG_BYTES - at;
    memcpy(s_buf + at, p, first);
    memcpy(s_buf, p + first, n - first);
    s_total += (uint32_t)n;
    xSemaphoreGive(s_mx);
}

static void lprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void lprintf(const char *fmt, ...)
{
    char line[LINE_LEN];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 1, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    if (n > (int)sizeof(line) - 2) {
        n = (int)sizeof(line) - 2;
    }
    line[n++] = '\n';
    put(line, (size_t)n);
}

static void new_entry(void)
{
    if (s_mx == NULL) {
        return;
    }
    xSemaphoreTake(s_mx, portMAX_DELAY);
    s_entry_at[s_entries % ENTRIES] = s_total;
    s_entries++;
    xSemaphoreGive(s_mx);
}

/* ---- Formatting ---- */

static double P(int role, int32_t units)
{
    return (double)units / s_upp[role];
}

static double T(uint32_t now)
{
    return (double)(int32_t)(now - L.t0) / 1000.0;
}

static void wall(char *b, size_t n)
{
    const time_t t = time(NULL);
    struct tm tm;
    if (t < 1700000000 || localtime_r(&t, &tm) == NULL) {
        snprintf(b, n, "clock not set");
        return;
    }
    strftime(b, n, "%Y-%m-%d %H:%M:%S", &tm);
}

static void kind_text(const inspect_request_t *rq, const inspect_recipe_t *r, char *b, size_t n)
{
    const int p = rq->point;
    char plain[8];
    snprintf(plain, sizeof(plain), "P%d", p + 1);
    const char *name = r && p >= 0 && p < r->n_points && strcmp(r->pt[p].name, plain) != 0 ? r->pt[p].name : "";
    switch (rq->run) {
    case INSPECT_RUN_HOME:
        snprintf(b, n, "Homing");
        break;
    case INSPECT_RUN_CYCLE:
        if (p < 0) {
            snprintf(b, n, "Cycle, every point");
        } else {
            snprintf(b, n, "%s P%d%s%s", rq->test ? "Test" : "Cycle of", p + 1, name[0] ? " " : "", name);
        }
        break;
    case INSPECT_RUN_DRY:
        if (p < 0) {
            snprintf(b, n, "Dry run, every point");
        } else {
            snprintf(b, n, "Dry run P%d%s%s", p + 1, name[0] ? " " : "", name);
        }
        break;
    case INSPECT_RUN_GOTO:
        if (p < 0) {
            snprintf(b, n, "Go to the load position");
        } else {
            snprintf(b, n, "Go to P%d%s%s%s", p + 1, name[0] ? " " : "", name, rq->standby ? ", X to standby" : "");
        }
        break;
    case INSPECT_RUN_TOUCH:
        snprintf(b, n, "Find contact P%d%s%s", p + 1, name[0] ? " " : "", name);
        break;
    case INSPECT_RUN_BACK:
        snprintf(b, n, "X to Ready");
        break;
    case INSPECT_RUN_INIT:
        snprintf(b, n, "Init");
        break;
    default:
        snprintf(b, n, "Run %u", rq->run);
        break;
    }
}

static void low_text(const ecat_move_diag_t *m, char *b, size_t n)
{
    if (m->tr_low_us == UINT32_MAX) {
        snprintf(b, n, "never");
    } else {
        snprintf(b, n, "%.1f ms", m->tr_low_us / 1000.0);
    }
}

/* "P2", or "P2 Home" when the point has a name of its own. */
static const char *pname(const inspect_recipe_t *r, int i, char *b, size_t n)
{
    snprintf(b, n, "P%d", i + 1);
    if (strcmp(r->pt[i].name, b) != 0) {
        snprintf(b, n, "P%d %s", i + 1, r->pt[i].name);
    }
    return b;
}

/* The A part of a line, "" on a machine without that axis; `form` has one %f. */
static const char *a_part(const inspect_seq_t *s, char b[24], const char *form, double v)
{
    b[0] = '\0';
    if (inspect_axis_fitted(&s->m, AX_A)) {
        snprintf(b, 24, form, v);
    }
    return b;
}

static void point_line(const inspect_seq_t *s, int i)
{
    char nm[INSPECT_NAME_LEN + 8];
    const inspect_point_t *p = &s->r.pt[i];
    const inspect_press_t *q = &p->press;
    char opt[160];
    if (q->mode == INSPECT_MODE_CLICK) {
        char rng[48] = "A not judged";
        if (q->force_min_gf > 0.0f || q->force_max_gf > 0.0f) {
            const char *k = inspect_press_key_text(q);
            snprintf(rng, sizeof(rng), "%s%sA %.0f..%.0f gf", k, *k ? " " : "", (double)q->force_min_gf,
                     (double)q->force_max_gf);
        }
        char rate[32] = "or above";
        if (q->click_max_pct > 0.0f) {
            snprintf(rate, sizeof(rate), "to %.1f %%", (double)q->click_max_pct);
        }
        snprintf(opt, sizeof(opt), "Click: OK at %.1f %% %s, %s, drop %.1f, rise %.1f gf",
                 (double)q->click_min_pct, rate, rng, (double)q->click_drop_gf, (double)q->click_rise_gf);
    } else {
        snprintf(opt, sizeof(opt), "Linear, dwell %u ms", q->dwell_ms);
    }
    const char *near = !p->near_next                   ? ""
                       : !inspect_near_valid(&s->r, i) ? "; Clear near chosen, but Y changed since: not used"
                       : !inspect_near_used(&s->r, i)  ? "; Clear near to the next point (not in this run)"
                       : s->m.use_near                 ? "; to the next point by Clear near"
                                                       : "; Clear near chosen, not taught: by Clear far";
    char a[24];
    lprintf("  %s%s: Y %.4f%s, Start %.4f, %s, at most %.3f mm past the contact at %.2f mm/s, contact "
            "%.1f gf, limit %.0f gf, x%u%s",
            pname(&s->r, i, nm, sizeof(nm)), p->enabled ? "" : " (off)", P(AX_Y, p->pos[AX_Y]),
            a_part(s, a, ", A %.4f", P(AX_A, p->pos[AX_A])), P(AX_I, p->pos[AX_I]), opt, (double)q->stroke_mm, (double)q->press_mm_s, (double)q->contact_gf,
            (double)q->limit_gf, q->repeat, near);
}

/* Y (and A) from the point being worked on, units: "Y +0, A -3" */
static void ya_from_point(const inspect_seq_t *s, const inspect_in_t *in, char *b, size_t n)
{
    const inspect_point_t *p = &s->r.pt[s->st.point];
    char a[24];
    snprintf(b, n, "Y %+" PRId32 "%s", in->ax[AX_Y].pos - p->pos[AX_Y],
             a_part(s, a, ", A %+.0f", (double)in->ax[AX_A].pos - p->pos[AX_A]));
}

static void result_line(const inspect_seq_t *s, int i)
{
    if (i < 0 || i >= s->r.n_points) {
        return;
    }
    static const char *const status[] = {"-", "done", "FAILED"};
    const inspect_result_t *r = &s->st.res[i];
    char lim[40] = "", what[96] = "";
    if (r->limit_hit) {
        snprintf(lim, sizeof(lim), ", limit reached at %+.3f mm", (double)r->limit_mm);
    }
    if (r->mode == INSPECT_MODE_CLICK && r->verdict != INSPECT_V_NONE) {
        if (r->click) {
            snprintf(what, sizeof(what), "; click A %.1f gf at %+.3f, B %.1f gf at %+.3f mm, %.1f %%",
                     (double)r->click_a_gf, (double)r->click_a_mm, (double)r->click_b_gf, (double)r->click_b_mm,
                     (double)r->click_pct);
        } else if (!r->no_contact) {
            snprintf(what, sizeof(what), "; no click (top %.1f gf)", (double)r->click_a_gf);
        }
    } else if (r->mode == INSPECT_MODE_LINEAR && r->verdict != INSPECT_V_NONE) {
        snprintf(what, sizeof(what), "; Linear");
    }
    const char *v = inspect_verdict_text(r->verdict);
    char nm[INSPECT_NAME_LEN + 8], why[80];
    inspect_result_why(&s->r.pt[i].press, r, why, sizeof(why));
    lprintf("    %s %s: contact %+.3f mm from Start, travel %.3f mm, peak %.1f gf, %u press(es), %s%s%s%s%s%s%s",
            pname(&s->r, i, nm, sizeof(nm)), status[r->status < 3 ? r->status : 0], (double)r->contact_mm,
            (double)r->travel_mm, (double)r->peak_gf, r->presses, v[0] ? v : "not judged", why[0] ? " (" : "", why,
            why[0] ? ")" : "", r->no_contact ? ", not touched" : "", lim, what);
}

/* ---- What happens in a run ---- */

static void run_begin(const inspect_seq_t *s, const inspect_in_t *in, const ecat_axes_status_t *ax,
                      const int idx[INSPECT_AX_COUNT], uint32_t now)
{
    L.busy = true;
    L.t0 = s->t_run; /* inspect_seq_start() set it, a step before this one */
    L.runs++;
    L.fail_logged = false;
    L.fix = s->st.fix;
    L.clamp = s->st.clamp;
    L.sent_tare = s->sent_tare;
    L.tare_open = false;
    L.last_state = INSPECT_ST_IDLE;
    L.press_point = -1;
    L.printed = 0;
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        L.move_n[role] = idx[role] >= 0 ? ax->axis[idx[role]].move.n : 0;
    }
    char kind[64], w[24], force[24];
    kind_text(&s->rq, &s->r, kind, sizeof(kind));
    wall(w, sizeof(w));
    new_entry();
    lprintf("==== Run %" PRIu32 ": %s ==== %s, up %.1f s", L.runs, kind, w, now / 1000.0);
    const bool has_a = inspect_axis_fitted(&s->m, AX_A);
    lprintf("  Recipe \"%s\"; axes X = %s, Y = %s%s%s; positions X %s, Y %s%s%s", s->r.name, s->m.axis[AX_I],
            s->m.axis[AX_Y], has_a ? ", A = " : "", has_a ? s->m.axis[AX_A] : "", s_unit[AX_I], s_unit[AX_Y],
            has_a ? ", A " : "", has_a ? s_unit[AX_A] : "");
    if (s->rq.run != INSPECT_RUN_HOME && s->rq.run != INSPECT_RUN_INIT) {
        for (int i = 0; i < s->r.n_points; i++) {
            if (s->rq.point >= 0 ? i == s->rq.point : s->r.pt[i].enabled) {
                point_line(s, i);
            }
        }
    }
    char fixture[40], a[24];
    char clear[64];
    const size_t k = (size_t)(s->m.use_clear ? snprintf(clear, sizeof(clear), ", clear far %.4f", P(AX_I, s->m.clear_impact))
                                             : snprintf(clear, sizeof(clear), ", no clear far"));
    if (s->m.use_near) {
        snprintf(clear + k, sizeof(clear) - k, ", clear near %.4f", P(AX_I, s->m.near_impact));
    } else {
        snprintf(clear + k, sizeof(clear) - k, ", no clear near");
    }
    if (s->m.use_clamp == INSPECT_HOLD_TOGETHER) {
        snprintf(fixture, sizeof(fixture), "clamp and fix together, %u ms",
                 s->m.clamp_ms > s->m.fix_ms ? s->m.clamp_ms : s->m.fix_ms);
    } else if (s->m.use_clamp) {
        snprintf(fixture, sizeof(fixture), "clamp %u ms + fix %u ms", s->m.clamp_ms, s->m.fix_ms);
    } else {
        snprintf(fixture, sizeof(fixture), "fix only, %u ms", s->m.fix_ms);
    }
    lprintf("  Machine: settle %u ms, tare %u ms, standby %.3f mm before Start, contact searched up to %.3f mm past "
            "Start, collision %.0f gf, %s; speed X %u%%, Y %u%%%s; X %+d towards the button, "
            "safe %.4f%s",
            s->m.settle_ms, s->m.tare_ms, (double)s->m.approach_mm, (double)s->m.search_mm, (double)s->m.collision_gf,
            fixture,
            s->m.rapid_pct[AX_I], s->m.rapid_pct[AX_Y], a_part(s, a, ", A %.0f%%", s->m.rapid_pct[AX_A]), s->m.impact_dir,
            P(AX_I, s->m.safe_impact), clear);
    if (in->force_ok) {
        snprintf(force, sizeof(force), "%.1f gf", (double)in->force_gf);
    } else {
        snprintf(force, sizeof(force), "no reading");
    }
    lprintf("  Now: X %.4f, Y %.4f%s; force %s; fix %s, clamp %s", P(AX_I, in->ax[AX_I].pos),
            P(AX_Y, in->ax[AX_Y].pos), a_part(s, a, ", A %.4f", P(AX_A, in->ax[AX_A].pos)), force, s->st.fix ? "on" : "off",
            s->st.clamp ? "on" : "off");
    lprintf("  time     state                  point   X          Y          %sforce (gf)", has_a ? "A          " : "");
}

static void state_line(const inspect_seq_t *s, const inspect_in_t *in, uint8_t state, uint32_t t)
{
    char extra[112] = "";
    if (L.tare_open && state != INSPECT_ST_TARE && state != INSPECT_ST_FIRST_TARE) {
        snprintf(extra, sizeof(extra), " | tare: %+.1f gf before, %+.1f gf after", (double)L.pre_tare,
                 (double)in->force_gf);
        L.tare_open = false;
    } else if (state == INSPECT_ST_APPROACH && s->st.point >= 0 && s->st.point < s->r.n_points) {
        char ya[40];
        ya_from_point(s, in, ya, sizeof(ya));
        snprintf(extra, sizeof(extra), " | %s units from the point", ya);
    } else if (state == INSPECT_ST_DWELL && L.press_point >= 0) {
        const inspect_result_t *r = &s->st.res[L.press_point];
        if (s->contact) {
            snprintf(extra, sizeof(extra), " | at End: contact %+.3f mm from Start, peak %.1f gf so far",
                     (double)r->contact_mm, (double)s->peak_gf);
        } else {
            snprintf(extra, sizeof(extra), " | at End: no contact (below %.1f gf), peak %.1f gf",
                     (double)s->r.pt[L.press_point].press.contact_gf, (double)s->peak_gf);
        }
    }
    char where[16] = "";
    if (s->st.point >= 0 && s->st.point < s->r.n_points) {
        snprintf(where, sizeof(where), "P%d#%u", s->st.point + 1, s->st.press);
    }
    char a[24];
    lprintf("  %+8.3f %-22s %-7s %-10.4f %-10.4f %s%.1f%s", T(t), inspect_state_text(state), where,
            P(AX_I, in->ax[AX_I].pos), P(AX_Y, in->ax[AX_Y].pos),
            a_part(s, a, "%-10.4f ", P(AX_A, in->ax[AX_A].pos)), (double)in->force_gf, extra);
}

static void move_lines(const ecat_axes_status_t *ax, const int idx[INSPECT_AX_COUNT], uint32_t now)
{
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (idx[role] < 0) {
            continue;
        }
        const ecat_axis_status_t *a = &ax->axis[idx[role]];
        const ecat_move_diag_t *m = &a->move;
        if (m->n == L.move_n[role] || m->end < ECAT_MOVE_REACHED) {
            continue;
        }
        L.move_n[role] = m->n;
        char low[16];
        low_text(m, low, sizeof(low));
        lprintf("  %+8.3f   %s %s move %.4f -> %.4f: %s after %.1f ms at %.4f (set-point ack %.1f ms, "
                "target-reached low after %s, SW %04X)",
                T(now), inspect_axis_role_text(role), a->name, P(role, m->from), P(role, m->target),
                ecat_move_end_text(m->end), m->done_us / 1000.0, P(role, m->end_pos), m->ack_us / 1000.0, low,
                m->sw_end);
    }
}

static void axis_detail(const inspect_seq_t *s, const ecat_axes_status_t *ax, const int idx[INSPECT_AX_COUNT],
                        int role)
{
    if (!inspect_axis_fitted(&s->m, role)) {
        return;
    }
    if (idx[role] < 0) {
        lprintf("       %-6s not on the bus", inspect_axis_role_text(role));
        return;
    }
    const ecat_axis_status_t *a = &ax->axis[idx[role]];
    const inspect_move_t *mv = &s->mv[role];
    lprintf("       %-6s %s: at %.4f, drive target %.4f, sequence target %.4f, SW %04X, %s, job %s%s, error %s",
            inspect_axis_role_text(role), a->name, P(role, a->position), P(role, a->target), P(role, mv->target),
            a->statusword, ecat_cia_state_text(a->cia_state), ecat_axis_job_text(a->job), a->busy ? " (busy)" : "",
            ecat_axis_error_text(a->error));
    const ecat_move_diag_t *m = &a->move;
    if (m->end == ECAT_MOVE_RUNNING) {
        lprintf("              last move #%" PRIu32 " %.4f -> %.4f: still running, set-point ack %.1f ms", m->n,
                P(role, m->from), P(role, m->target), m->ack_us / 1000.0);
    } else if (m->n) {
        char low[16];
        low_text(m, low, sizeof(low));
        lprintf("              last move #%" PRIu32 " %.4f -> %.4f: %s after %.1f ms at %.4f, set-point ack %.1f ms, "
                "target-reached low after %s, SW %04X",
                m->n, P(role, m->from), P(role, m->target), ecat_move_end_text(m->end), m->done_us / 1000.0,
                P(role, m->end_pos), m->ack_us / 1000.0, low, m->sw_end);
    }
}

static void fail_block(const inspect_seq_t *s, const inspect_in_t *in, const ecat_axes_status_t *ax,
                       const int idx[INSPECT_AX_COUNT], uint32_t now)
{
    L.fail_logged = true;
    const int er = s->pending_axis;
    lprintf("  %+8.3f !! %s, in \"%s\"%s%s%s", T(now), inspect_err_text(s->pending_err),
            inspect_state_text(s->pending_state), er >= 0 ? " (" : "", er >= 0 ? inspect_axis_role_text(er) : "",
            er >= 0 ? ")" : "");
    if (s->pending_axis_error) {
        lprintf("       axis layer error: %s", ecat_axis_error_text(s->pending_axis_error));
    }
    if (er >= 0 && er < INSPECT_AX_COUNT) {
        axis_detail(s, ax, idx, er);
    }
    for (int role = 0; role < INSPECT_AX_COUNT; role++) {
        if (role != er) {
            axis_detail(s, ax, idx, role);
        }
    }
    lprintf("       force %.1f gf%s, peak of the press %.1f gf", (double)in->force_gf, in->force_ok ? "" : " (no reading)",
            (double)s->peak_gf);
    const uint32_t n = s_bb_n < BB_DUMP ? s_bb_n : BB_DUMP;
    lprintf("       last %" PRIu32 " steps, newest last (time, state, X and its statusword, Y, force; "
            "* = the axis moves):", n);
    for (uint32_t j = n; j > 0; j--) {
        const snap_t *b = &s_bb[(s_bb_n - j) % BB_N];
        char a[24];
        lprintf("       %+8.3f %-20.20s X %.4f %04X%s Y %.4f%s%s F %.1f", T(b->t), inspect_state_text(b->state),
                P(AX_I, b->pos[AX_I]), b->sw[AX_I], (b->busy & (1u << AX_I)) ? "*" : " ", P(AX_Y, b->pos[AX_Y]),
                (b->busy & (1u << AX_Y)) ? "*" : " ",
                a_part(s, a, (b->busy & (1u << AX_A)) ? " A %.4f*" : " A %.4f", P(AX_A, b->pos[AX_A])),
                (double)b->gf);
    }
}

static void run_end(const inspect_seq_t *s, uint32_t now)
{
    L.busy = false;
    const inspect_status_t *st = &s->st;
    if (st->error != INSPECT_ERR_NONE) {
        lprintf("  %+8.3f END: ERROR %s%s%s%s after %" PRIu32 " ms", T(now), inspect_err_text(st->error),
                st->err_axis >= 0 ? " (" : "", st->err_axis >= 0 ? inspect_axis_role_text(st->err_axis) : "",
                st->err_axis >= 0 ? ")" : "", st->run_ms);
    } else {
        const char *v = inspect_verdict_text(st->verdict);
        lprintf("  %+8.3f END: %s after %" PRIu32 " ms%s%s", T(now), st->done ? "done" : "stopped", st->run_ms,
                v[0] ? ", " : "", v);
    }
    if (s->rq.run == INSPECT_RUN_CYCLE) {
        for (int i = 0; i < s->r.n_points; i++) {
            if ((s->rq.point < 0 || i == s->rq.point) && st->res[i].status != INSPECT_RES_NONE &&
                !(L.printed & (1u << i))) {
                result_line(s, i);
            }
        }
    }
}

/* ---- API ---- */

void inspect_log_init(void)
{
    if (s_mx == NULL) {
        s_mx = xSemaphoreCreateMutex();
    }
}

void inspect_log_scale(int role, double units_per_pos, const char *unit)
{
    if (role >= 0 && role < INSPECT_AX_COUNT && units_per_pos != 0.0) {
        s_upp[role] = units_per_pos;
        s_unit[role] = unit;
    }
}

void inspect_log_step(inspect_seq_t *s, const inspect_in_t *in, const ecat_axes_status_t *ax,
                      const int idx[INSPECT_AX_COUNT], uint32_t now_ms)
{
    if (s->st.busy || L.busy) {
        snap_t *b = &s_bb[s_bb_n % BB_N];
        b->t = now_ms;
        b->state = s->st.state;
        b->busy = 0;
        for (int role = 0; role < INSPECT_AX_COUNT; role++) {
            b->pos[role] = in->ax[role].pos;
            b->sw[role] = idx[role] >= 0 ? ax->axis[idx[role]].statusword : 0;
            b->busy |= in->ax[role].busy ? (uint8_t)(1u << role) : 0;
        }
        b->gf = in->force_gf;
        s_bb_n++;
    }
    if (!L.busy && s->st.busy) {
        run_begin(s, in, ax, idx, now_ms);
    }
    if (L.busy) {
        if (s->ya_tries > L.ya_tries && s->st.state == INSPECT_ST_YA_SETTLE && s->st.point >= 0) {
            char ya[40];
            ya_from_point(s, in, ya, sizeof(ya));
            const bool y = s->ya_sent & (1u << INSPECT_AX_Y), a = s->ya_sent & (1u << INSPECT_AX_A);
            lprintf("  %+8.3f   Not exactly on the point (%s units): %s sent to it again%s", T(now_ms), ya,
                    y && a ? "Y and A" : y ? "Y" : "A", s->ya_tries > 1 ? " (once more)" : "");
        }
        L.ya_tries = s->ya_tries;
        move_lines(ax, idx, now_ms);
        if (s->sent_tare && !L.sent_tare && s->st.state == INSPECT_ST_TARE && in->force_ok) {
            L.pre_tare = in->force_gf; /* read before this step, so before the tare */
            L.tare_open = true;
        }
        for (int i = 0; i < s->hist_n && i < INSPECT_HIST_LEN; i++) {
            const uint8_t st = s->hist[i];
            if (st == INSPECT_ST_STOPPING && !L.fail_logged) {
                if (s->pending_err != INSPECT_ERR_NONE) {
                    fail_block(s, in, ax, idx, now_ms);
                } else {
                    L.fail_logged = true;
                    lprintf("  %+8.3f -- Stop asked (Stop on the screen, the cabinet STOP or the console)", T(now_ms));
                }
            }
            if (L.last_state == INSPECT_ST_RELEASE && st != INSPECT_ST_RELEASE && L.press_point >= 0 &&
                st != INSPECT_ST_STOPPING) {
                result_line(s, L.press_point);
                L.printed |= 1u << L.press_point;
            }
            if (st == INSPECT_ST_HIT) {
                lprintf("  %+8.3f !! X ran into the key %.3f mm before Start: %s is NG, the cycle goes on", T(now_ms),
                        -(double)s->st.res[s->st.point].limit_mm, s->r.pt[s->st.point].name);
            }
            if (st == INSPECT_ST_PRESS) {
                L.press_point = s->st.point;
                L.printed &= ~(1u << L.press_point); /* a further press of the point: its line again */
            }
            if (st == INSPECT_ST_FIRST_TARE && in->force_ok) {
                L.pre_tare = in->force_gf; /* the tare is sent by this very step */
                L.tare_open = true;
            }
            state_line(s, in, st, s->hist_t[i]);
            L.last_state = st;
        }
        if (s->st.fix != L.fix || s->st.clamp != L.clamp) {
            lprintf("  %+8.3f   fix %s, clamp %s", T(now_ms), s->st.fix ? "on" : "off", s->st.clamp ? "on" : "off");
            L.fix = s->st.fix;
            L.clamp = s->st.clamp;
        }
        L.sent_tare = s->sent_tare;
        if (!s->st.busy) {
            run_end(s, now_ms);
        }
    }
    s->hist_n = 0;
}

void inspect_log_timing(uint32_t now_ms, uint32_t step_us, uint32_t gap_us)
{
    if (!L.busy) {
        return;
    }
    if (gap_us > INSPECT_LOG_GAP_US) {
        lprintf("  %+8.3f   no step for %.1f ms before this one (the inspection task was held up)", T(now_ms),
                gap_us / 1000.0);
    }
    if (step_us > INSPECT_LOG_SLOW_US) {
        lprintf("  %+8.3f   slow step: the sequence took %.1f ms", T(now_ms), step_us / 1000.0);
    }
}

void inspect_log_refused(const inspect_request_t *rq, uint8_t err, const char *why, uint32_t now_ms)
{
    char kind[64], w[24];
    kind_text(rq, NULL, kind, sizeof(kind));
    wall(w, sizeof(w));
    new_entry();
    lprintf("==== Refused: %s ==== %s, up %.1f s: %s%s%s", kind, w, now_ms / 1000.0, inspect_err_text(err),
            why && why[0] ? ": " : "", why ? why : "");
}

void inspect_log_note(uint32_t now_ms, const char *fmt, ...)
{
    char line[LINE_LEN];
    const int k = snprintf(line, sizeof(line), "  [up %.1f s] ", now_ms / 1000.0);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line + k, sizeof(line) - (size_t)k, fmt, ap);
    va_end(ap);
    lprintf("%s", line);
}

void inspect_log_print(int entries)
{
    if (s_mx == NULL) {
        return;
    }
    xSemaphoreTake(s_mx, portMAX_DELAY);
    const uint32_t total = s_total;
    const uint32_t n = s_entries;
    const uint32_t kept = n < ENTRIES ? n : ENTRIES;
    const uint32_t want = entries <= 0 || (uint32_t)entries > kept ? kept : (uint32_t)entries;
    uint32_t from = want ? s_entry_at[(n - want) % ENTRIES] : total;
    xSemaphoreGive(s_mx);
    if (n == 0) {
        printf("The run log is empty (it starts again at every start-up).\n");
        return;
    }
    if (total - from > LOG_BYTES) {
        printf("(the beginning was overwritten)\n");
        from = total - LOG_BYTES;
    }
    char chunk[256];
    while (from < total) {
        const size_t k = total - from < sizeof(chunk) ? total - from : sizeof(chunk);
        xSemaphoreTake(s_mx, portMAX_DELAY);
        if (s_total - from > LOG_BYTES) { /* overwritten while printing */
            xSemaphoreGive(s_mx);
            from = total; /* nothing sensible left to print */
            printf("\n(overwritten while printing)\n");
            break;
        }
        const uint32_t at = from % LOG_BYTES;
        const size_t first = k < LOG_BYTES - at ? k : LOG_BYTES - at;
        memcpy(chunk, s_buf + at, first);
        memcpy(chunk + first, s_buf, k - first);
        xSemaphoreGive(s_mx);
        fwrite(chunk, 1, k, stdout);
        from += (uint32_t)k;
    }
    printf("(%" PRIu32 " of %" PRIu32 " entries since start-up)\n", want, n);
}

void inspect_log_clear(void)
{
    if (s_mx == NULL) {
        return;
    }
    xSemaphoreTake(s_mx, portMAX_DELAY);
    s_total = 0;
    s_entries = 0;
    xSemaphoreGive(s_mx);
}
