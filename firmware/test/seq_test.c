/*
 * PC test of the inspection sequence (inspect_seq.c, inspect_recipe.c) against three simulated
 * axes and a simulated button. Build and run: python firmware/test/run_test.py
 *
 * The simulated axes behave like ecat_axis.c as far as the sequence can see: commands are taken
 * one tick (1 ms) after they are queued, a move or homing makes the axis busy, a stop keeps it
 * busy for a moment, a refused command leaves an error.
 *
 * The load cell gives a sample every tick (1000 SPS) for the press trace, noise-free unless a
 * scenario adds noise; the filtered force of the steps is exact.
 *
 * Checked on every tick, whatever the scenario:
 *   - X and A never move while Impact is away from the safe position;
 *   - Impact never goes past End of the point (stroke_mm past Start).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "inspect_seq.h"

#define UPM        1000.0 /* Impact and X: units per mm */
#define STEP_MS    2      /* the sequence runs every 2 ms, the axes every 1 ms */
#define N_BUTTONS  4

enum { JOB_IDLE, JOB_MOVE, JOB_HOME, JOB_STOPPING };
enum { C_ENABLE, C_CLEAR, C_HOME, C_MOVE, C_STOP };

typedef struct {
    bool present, enabled, homed, fault;
    uint8_t error;
    int job;
    double pos, target, vel;
    int wait;        /* ticks left: enable, stop */
    bool enabling;
    /* queued command, taken on the next tick */
    bool q_valid[4];
    int q_code[4];
    double q_pos[4], q_vel[4];
} sim_axis_t;

typedef struct {
    bool present;      /* a watch with this button is loaded */
    int32_t x, a;      /* where X and A put it in front of the probe */
    double surface;    /* Impact position of the button surface */
    double k_gf_mm;    /* stiffness */
    double click_mm;   /* > 0: at this depth the dome snaps, the force falls 40 % over 30 um, then rises at k/6 */
} sim_button_t;

static sim_axis_t g_ax[INSPECT_AX_COUNT];
static sim_button_t g_btn[N_BUTTONS];
static double g_force_offset = 37.0; /* untared load cell */
static double g_tare;
static bool g_force_ok = true;
static bool g_bus_ok = true;
static int g_tares;
static uint32_t g_now;
static inspect_seq_t g_seq;
static inspect_machine_t g_m;
static inspect_recipe_t g_r;
static inspect_scale_t g_sc;
static int g_fail, g_checks;
static bool g_xa_moved_unsafe;
static inspect_trace_pt_t g_trace[8192];
static inspect_sample_t g_smp[64], g_smp_in[64];
static int g_nsmp;
static double g_noise_gf;        /* rms noise of the samples */
static uint32_t g_rng = 12345;
static double g_impact_max;      /* farthest Impact went in this scenario */
static int g_home_order_bad;     /* X or A homing while Impact was not homed */

static void check(bool ok, const char *what)
{
    g_checks++;
    if (!ok) {
        g_fail++;
    }
    printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* ---- Port ---- */

static bool q_push(int ax, int code, double pos, double vel)
{
    sim_axis_t *a = &g_ax[ax];
    for (int i = 0; i < 4; i++) {
        if (!a->q_valid[i]) {
            a->q_valid[i] = true;
            a->q_code[i] = code;
            a->q_pos[i] = pos;
            a->q_vel[i] = vel;
            return true;
        }
    }
    return false;
}

static bool p_enable(void *c, int ax) { (void)c; return q_push(ax, C_ENABLE, 0, 0); }
static bool p_clear(void *c, int ax) { (void)c; return q_push(ax, C_CLEAR, 0, 0); }
static bool p_home(void *c, int ax) { (void)c; return q_push(ax, C_HOME, 0, 0); }
static bool p_stop(void *c, int ax) { (void)c; return q_push(ax, C_STOP, 0, 0); }
static bool p_move(void *c, int ax, int32_t pos, uint32_t vel, uint32_t acc, uint32_t dec)
{
    (void)c;
    (void)acc;
    (void)dec;
    return q_push(ax, C_MOVE, pos, vel);
}

static double raw_force(void)
{
    double f = g_force_offset;
    for (int i = 0; i < N_BUTTONS; i++) {
        const sim_button_t *b = &g_btn[i];
        if (b->present && fabs(g_ax[INSPECT_AX_X].pos - b->x) < 30 && fabs(g_ax[INSPECT_AX_A].pos - b->a) < 30) {
            const double depth = (g_ax[INSPECT_AX_IMPACT].pos - b->surface) / UPM;
            const double c = b->click_mm, w = 0.030;
            if (depth > 0 && (c <= 0 || depth < c)) {
                f += depth * b->k_gf_mm;
            } else if (depth > 0 && depth < c + w) {
                f += c * b->k_gf_mm * (1.0 - 0.4 * (depth - c) / w);
            } else if (depth > 0) {
                f += 0.6 * c * b->k_gf_mm + (depth - c - w) * b->k_gf_mm / 6; /* softer after the click */
            }
        }
    }
    return f;
}

static void p_tare(void *c)
{
    (void)c;
    g_tare = raw_force();
    g_tares++;
}

/* ---- Simulated axes ---- */

static void axis_apply(sim_axis_t *a, int code, double pos, double vel)
{
    switch (code) {
    case C_ENABLE:
        if (a->fault) {
            a->error = 3;
        } else if (!a->enabled) {
            a->enabling = true;
            a->wait = 40;
            a->error = 0;
        }
        break;
    case C_CLEAR:
        a->error = 0;
        if (a->fault) {
            a->fault = false;
            a->enabled = false;
        }
        break;
    case C_HOME:
    case C_MOVE:
        if (!a->enabled) {
            a->error = 5;
        } else if (a->job != JOB_IDLE) {
            a->error = 6;
        } else {
            a->error = 0;
            a->job = code == C_HOME ? JOB_HOME : JOB_MOVE;
            a->target = code == C_HOME ? 0 : pos;
            a->vel = code == C_HOME ? 20000 : vel;
            if (code == C_HOME) {
                a->homed = false;
            }
        }
        break;
    case C_STOP:
        if (a->job == JOB_MOVE || a->job == JOB_HOME) {
            a->job = JOB_STOPPING;
            a->wait = 12;
            a->error = 0;
        }
        break;
    }
}

static void sim_tick(void)
{
    g_now++;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        sim_axis_t *a = &g_ax[i];
        for (int k = 0; k < 4; k++) {
            if (a->q_valid[k]) {
                a->q_valid[k] = false;
                axis_apply(a, a->q_code[k], a->q_pos[k], a->q_vel[k]);
            }
        }
        const double before = a->pos;
        if (a->fault) {
            a->job = JOB_IDLE;
            a->enabled = false;
            a->enabling = false;
        }
        if (a->enabling && --a->wait <= 0) {
            a->enabling = false;
            a->enabled = true;
        }
        if (a->job == JOB_MOVE || a->job == JOB_HOME) {
            const double step = a->vel / 1000.0;
            if (fabs(a->target - a->pos) <= step) {
                a->pos = a->target;
                if (a->job == JOB_HOME) {
                    a->homed = true;
                }
                a->job = JOB_IDLE;
            } else {
                a->pos += a->target > a->pos ? step : -step;
            }
        } else if (a->job == JOB_STOPPING && --a->wait <= 0) {
            a->job = JOB_IDLE;
        }
        if (i != INSPECT_AX_IMPACT && a->pos != before && g_ax[INSPECT_AX_IMPACT].homed &&
            fabs(g_ax[INSPECT_AX_IMPACT].pos - g_m.safe_impact) > g_sc.ax[INSPECT_AX_IMPACT].inpos) {
            g_xa_moved_unsafe = true;
        }
        if (i != INSPECT_AX_IMPACT && a->job == JOB_HOME && !g_ax[INSPECT_AX_IMPACT].homed) {
            g_home_order_bad++;
        }
    }
    /* a load-cell sample at the end of the tick (Gaussian noise: sum of 4 uniforms) */
    if (g_nsmp < 64) {
        double u = 0;
        for (int k = 0; k < 4; k++) {
            g_rng = g_rng * 1103515245u + 12345u;
            u += (double)(g_rng >> 8) / 16777216.0 - 0.5;
        }
        g_smp[g_nsmp++] = (inspect_sample_t){.t_us = g_now * 1000u, .gf = (float)(raw_force() - g_tare + u * g_noise_gf * 1.732)};
    }
    if (g_ax[INSPECT_AX_IMPACT].pos > g_impact_max) {
        g_impact_max = g_ax[INSPECT_AX_IMPACT].pos;
    }
}

static void read_in(inspect_in_t *in)
{
    memset(in, 0, sizeof(*in));
    in->bus_ok = g_bus_ok;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const sim_axis_t *a = &g_ax[i];
        in->ax[i] = (inspect_axis_in_t){
            .present = a->present, .enabled = a->enabled, .homed = a->homed, .busy = a->job != JOB_IDLE,
            .fault = a->fault, .error = a->error, .pos = (int32_t)lround(a->pos),
        };
    }
    in->force_ok = g_force_ok;
    in->force_gf = (float)(raw_force() - g_tare);
    in->t_us = g_now * 1000u;
    memcpy(g_smp_in, g_smp, sizeof(g_smp[0]) * (size_t)g_nsmp);
    in->samples = g_smp_in;
    in->n_samples = (uint16_t)g_nsmp;
    g_nsmp = 0;
}

/* Run until the sequence is no longer busy (or `until` says stop). @return false on time-out */
static bool run(int max_ms, bool (*until)(void))
{
    inspect_in_t in;
    for (int t = 0; t < max_ms; t++) {
        sim_tick();
        if (t % STEP_MS == 0) {
            read_in(&in);
            inspect_seq_step(&g_seq, &in, g_now);
            if (!g_seq.st.busy || (until && until())) {
                return true;
            }
        }
    }
    return false;
}

static inspect_err_t start(uint8_t run_kind, int point, bool standby)
{
    inspect_in_t in;
    read_in(&in);
    const inspect_request_t rq = {.run = run_kind, .point = (int8_t)point, .standby = standby};
    g_xa_moved_unsafe = false;
    g_impact_max = g_ax[INSPECT_AX_IMPACT].pos;
    return inspect_seq_start(&g_seq, &rq, &g_m, &g_r, &g_sc, &in, g_now);
}

static void reset(void)
{
    inspect_in_t in;
    read_in(&in);
    inspect_seq_reset(&g_seq, &in);
    run(20, NULL);
}

static bool impact_at(double pos)
{
    return fabs(g_ax[INSPECT_AX_IMPACT].pos - pos) <= g_sc.ax[INSPECT_AX_IMPACT].inpos;
}

static bool at_load(void)
{
    return impact_at(g_m.safe_impact) && fabs(g_ax[INSPECT_AX_X].pos - g_m.load_pos[0]) < 1 &&
           fabs(g_ax[INSPECT_AX_A].pos - g_m.load_pos[1]) < 1;
}

static bool in_press(void) { return g_seq.st.state == INSPECT_ST_PRESS; }
static bool in_check2(void) { return g_seq.st.state == INSPECT_ST_CHECK && g_seq.leg == 1; }
static bool in_move_xa(void) { return g_seq.st.state == INSPECT_ST_MOVE_XA; }
static bool in_approach(void) { return g_seq.st.state == INSPECT_ST_APPROACH; }

/* ---- Set-up ---- */

static int add_button(int b)
{
    const int32_t pos[3] = {g_btn[b].x, g_btn[b].a, (int32_t)g_btn[b].surface};
    const int i = inspect_recipe_add(&g_r, -1, NULL, pos);
    if (i >= 0) {
        g_r.pt[i].press.stroke_mm = 0.5f;
        g_r.pt[i].press.stop = 0;
    }
    return i;
}

static void setup(void)
{
    static const inspect_port_t port = {
        .enable = p_enable, .clear = p_clear, .home = p_home, .move = p_move, .stop = p_stop, .tare = p_tare,
    };
    memset(g_ax, 0, sizeof(g_ax));
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        g_ax[i].present = true;
        g_ax[i].pos = 1234.0 * (i + 1); /* somewhere, encoders are incremental */
    }
    inspect_seq_init(&g_seq, &port);
    inspect_seq_set_trace(&g_seq, g_trace, sizeof(g_trace) / sizeof(g_trace[0]));

    inspect_machine_defaults(&g_m);
    g_m.safe_impact = 2000;   /* 2 mm in front of home */
    g_m.load_pos[0] = 5000;
    g_m.load_pos[1] = 0;
    g_m.settle_ms = 20;
    g_m.tare_ms = 20;

    g_sc = (inspect_scale_t){
        .ax = {
            [INSPECT_AX_X] = {.vel = 100000, .acc = 1000000, .dec = 1000000, .inpos = 20},
            [INSPECT_AX_A] = {.vel = 9000, .acc = 90000, .dec = 90000, .inpos = 20},
            [INSPECT_AX_IMPACT] = {.vel = 30000, .acc = 1000000, .dec = 1000000, .inpos = 20},
        },
        .impact_units_per_mm = UPM,
    };

    /* Two buttons; Start taught on the surface, End 0.5 mm deeper (300 gf at 600 gf/mm). */
    inspect_recipe_init(&g_r, "Watch 2B");
    g_btn[0] = (sim_button_t){.present = true, .x = 20000, .a = 3000, .surface = 11000, .k_gf_mm = 600};
    g_btn[1] = (sim_button_t){.present = true, .x = 26000, .a = 6000, .surface = 11500, .k_gf_mm = 600};
    g_btn[2] = (sim_button_t){.present = true, .x = 20000, .a = 12000, .surface = 11200, .k_gf_mm = 600};
    g_btn[3] = (sim_button_t){.present = true, .x = 26000, .a = 15000, .surface = 11300, .k_gf_mm = 600};
    for (int i = 0; i < 2; i++) {
        add_button(i);
    }
}

static double point_limit(int i)
{
    return g_r.pt[i].pos[INSPECT_AX_IMPACT] + g_r.pt[i].press.stroke_mm * UPM + 1; /* rounding of the simulated position */
}

static double standby_of(int i)
{
    return g_r.pt[i].pos[INSPECT_AX_IMPACT] - g_m.approach_mm * UPM;
}

/* ---- Scenarios ---- */

static void test_recipe_edit(void)
{
    printf("Recipe editing\n");
    inspect_recipe_t r;
    inspect_recipe_init(&r, "T");
    const int32_t p0[3] = {1, 2, 3};
    check(inspect_recipe_add(&r, -1, "HOME", p0) == 0 && r.n_points == 1 && r.pt[0].press.repeat == 1,
          "first point gets the default press settings");
    r.pt[0].press.limit_gf = 777;
    check(inspect_recipe_add(&r, -1, NULL, p0) == 1 && r.pt[1].press.limit_gf == 777 && strcmp(r.pt[1].name, "P2") == 0,
          "a new point copies the press settings of the point before it");
    check(inspect_recipe_add(&r, 0, "FIRST", p0) == 0 && strcmp(r.pt[1].name, "HOME") == 0 && r.n_points == 3,
          "insert before point 1");
    check(inspect_recipe_move(&r, 0, 2) && strcmp(r.pt[2].name, "FIRST") == 0 && strcmp(r.pt[0].name, "HOME") == 0,
          "move a point to the end");
    check(inspect_recipe_move(&r, 2, 0) && strcmp(r.pt[0].name, "FIRST") == 0 && strcmp(r.pt[1].name, "HOME") == 0,
          "move it back to the front");
    check(inspect_recipe_remove(&r, 1) && r.n_points == 2 && strcmp(r.pt[1].name, "P2") == 0, "remove a point");
    check(!inspect_recipe_remove(&r, 2) && !inspect_recipe_move(&r, 0, 2) && inspect_recipe_add(&r, 5, NULL, p0) < 0,
          "out-of-range indexes are refused");
    while (inspect_recipe_add(&r, -1, NULL, p0) >= 0) {
    }
    check(r.n_points == INSPECT_MAX_POINTS, "the recipe holds INSPECT_MAX_POINTS points, then refuses");

    inspect_machine_t m;
    inspect_machine_defaults(&m);
    int bad = -2;
    inspect_recipe_init(&r, "T");
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "an empty recipe may not run");
    inspect_recipe_add(&r, -1, NULL, p0);
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL, "one point with Start may run (limits not set)");
    r.pt[0].press.stroke_mm = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "a press distance of 0 is refused");
    r.pt[0].press.stroke_mm = 0.3f;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "a check position past the press distance is refused");
    r.pt[0].press.stroke_mm = 0.4f;
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL, "a check position at End is fine");
    r.pt[0].press.chk[1].at_mm = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "check positions that do not rise are refused");
    r.pt[0].press.chk[1] = (inspect_check_t){.at_mm = 0.2f, .min_gf = 100, .max_gf = 90};
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "Max below Min is refused");
    r.pt[0].press.chk[1].max_gf = r.pt[0].press.limit_gf;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "Max not below the limit force is refused");
    r.pt[0].press.chk[1].max_gf = 200;
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL && inspect_recipe_add(&r, -1, NULL, p0) == 1 &&
          r.pt[1].press.chk[1].at_mm == 0.2f && !inspect_check_set(&r.pt[1].press.chk[1]) && inspect_recipe_remove(&r, 1),
          "a new point copies the check positions, not the limits");
    r.pt[0].press.limit_gf = r.pt[0].press.contact_gf;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "limit force not above the contact force is refused");
    r.pt[0].enabled = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == -1, "a recipe with every point disabled may not run");
    inspect_press_defaults(&r.pt[0].press);
    r.pt[0].enabled = 1;
    m.impact_dir = -1;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "Start behind safe is refused");
}

static void test_home(void)
{
    printf("Homing\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_AXIS_OFF, "cycle refused while the servos are off");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE, "homing starts with the servos off");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "a second start is refused while running");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.done, "homing ends");
    check(g_ax[0].homed && g_ax[1].homed && g_ax[2].homed && g_ax[0].enabled && g_ax[1].enabled && g_ax[2].enabled,
          "all three axes are on and homed");
    check(g_home_order_bad == 0, "X and A homed only after Impact");
    check(at_load(), "Impact at safe, X and A at the load position");
}

static void test_cycle_two(void)
{
    printf("Cycle, 2 points\n");
    g_tares = 0;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.done && g_seq.st.cycles == 1, "cycle ends");
    bool ok = true;
    for (int i = 0; i < 2; i++) {
        const inspect_result_t *res = &g_seq.st.res[i];
        /* contact 5 gf at 600 gf/mm = 8 um past the surface (= Start); press at 0.5 mm/s, 2 ms steps */
        ok = ok && res->status == INSPECT_RES_DONE && res->presses == 1 &&
             fabs(res->contact_pos - (g_btn[i].surface + 8)) < 4 && fabs(res->contact_mm - 0.008) < 0.004 &&
             fabs(res->travel_mm - (0.5 - 0.008)) < 0.004 && res->peak_gf >= 299 && res->peak_gf < 302;
    }
    check(ok, "both points: contact at Start, pressed to End (0.5 mm, 300 gf)");
    check(g_tares == 3, "force zeroed once at the start and once per press");
    {
        const inspect_curve_t *c = &g_seq.curve[0];
        const int last = INSPECT_CURVE_BINS - 1;
        int filled = 0, back = 0;
        for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
            filled += !isnan(c->press[b]);
            back += !isnan(c->release[b]);
        }
        check(fabs(c->x0_mm + 0.5) < 0.001 && fabs(c->x1_mm - 0.5) < 0.001 && filled == INSPECT_CURVE_BINS &&
              back == INSPECT_CURVE_BINS && fabs(c->press[last] - 300) < 3 && fabs(c->press[40]) < 1 &&
              fabs(c->press[96] - 150) < 6 && c->release[0] < 1,
              "curve: standby -0.5 mm to End +0.5 mm, 0 gf before Start, 150 gf half way, 300 gf at End");
    }
    check(!g_xa_moved_unsafe, "X and A never moved while Impact was away from safe");
    check(g_impact_max < point_limit(1), "Impact never went past End");
    check(at_load(), "ends with Impact at safe and X/A at the load position");
}

static void test_four_points(void)
{
    printf("Cycle, 4 points, one disabled, 3 presses on one\n");
    for (int i = 2; i < 4; i++) {
        check(add_button(i) == i, "point added");
    }
    g_r.pt[1].enabled = 0;
    g_r.pt[2].press.repeat = 3;
    g_tares = 0;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(120000, NULL) && g_seq.st.done && g_seq.st.cycles == 2, "cycle ends");
    const inspect_result_t *res = g_seq.st.res;
    check(res[0].status == INSPECT_RES_DONE && res[2].status == INSPECT_RES_DONE && res[3].status == INSPECT_RES_DONE,
          "the three enabled points were measured");
    check(res[1].status == INSPECT_RES_NONE, "the disabled point was skipped");
    check(res[2].presses == 3 && g_tares == 1 + 1 + 3 + 1, "the point with repeat 3 was pressed three times");
    check(!g_xa_moved_unsafe && at_load(), "interlock kept, ends at the load position");
    g_r.pt[1].enabled = 1;
    g_r.pt[2].press.repeat = 1;

    check(start(INSPECT_RUN_CYCLE, 3, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          g_seq.st.res[3].status == INSPECT_RES_DONE && g_seq.st.res[0].status == INSPECT_RES_NONE,
          "a single point can be run alone");
}

static void test_contact_offset(void)
{
    printf("Watch sits 0.2 mm deeper than taught\n");
    g_btn[0].surface += 200;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "cycle ends");
    const inspect_result_t *res = &g_seq.st.res[0];
    check(res->status == INSPECT_RES_DONE && fabs(res->contact_mm - 0.208) < 0.004 &&
          fabs(res->travel_mm - 0.292) < 0.004 && fabs(res->peak_gf - 180) < 2,
          "contact 0.208 mm after Start, 0.292 mm to End, 180 gf");
    check(g_impact_max < point_limit(0), "still pressed only to End");
    g_btn[0].surface -= 200;
}

static void test_trace_click(void)
{
    printf("Press trace: a button that clicks, noisy load cell\n");
    /* Click at 0.25 mm: 150 gf, falls to 90 gf; 1 gf rms noise per sample. */
    g_btn[0].click_mm = 0.25;
    g_noise_gf = 1.0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "cycle ends");
    const inspect_result_t *res = &g_seq.st.res[0];
    printf("    contact %+.4f mm, travel %.4f mm, peak %.2f gf\n", (double)res->contact_mm, (double)res->travel_mm,
           (double)res->peak_gf);
    /* contact 5 gf at 600 gf/mm: 8.3 um past the surface */
    check(res->status == INSPECT_RES_DONE && fabs(res->contact_mm - 0.0083) < 0.003, "contact within 3 um, noise or not");
    check(fabs(res->peak_gf - 150) < 3, "peak within 3 gf of the click force (150 gf)");
    const inspect_curve_t *c = &g_seq.curve[0];
    float before = 0, after = 1e9f;
    for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
        const double x = c->x0_mm + (c->x1_mm - c->x0_mm) * b / (INSPECT_CURVE_BINS - 1);
        if (fabs(x - 0.24) < 0.004) {
            before = c->press[b];
        }
        if (fabs(x - 0.285) < 0.004) {
            after = c->press[b];
        }
    }
    check(before > 140 && after < 100, "the curve shows the drop of the click (from the trace)");
    g_btn[0].click_mm = 0;
    g_noise_gf = 0;
}

/* 600 gf/mm from Start: 0, 120 and 240 gf at 0, 0.2 and 0.4 mm. */
static void limits(int i, float lo2, float hi2)
{
    inspect_press_t *q = &g_r.pt[i].press;
    q->chk[0] = (inspect_check_t){.at_mm = 0.0f, .min_gf = 0, .max_gf = 10};
    q->chk[1] = (inspect_check_t){.at_mm = 0.2f, .min_gf = 110, .max_gf = 130};
    q->chk[2] = (inspect_check_t){.at_mm = 0.4f, .min_gf = lo2, .max_gf = hi2};
}

static bool forces_ok(const inspect_result_t *r, double tol)
{
    return r->chk_have == 7 && fabs(r->chk_gf[0]) < tol && fabs(r->chk_gf[1] - 120) < tol && fabs(r->chk_gf[2] - 240) < tol;
}

static uint32_t g_t_check;
static bool count_check(void)
{
    g_t_check += g_seq.st.state == INSPECT_ST_CHECK ? STEP_MS : 0;
    return false;
}

static void test_checks(void)
{
    const inspect_result_t *res = g_seq.st.res;
    const int n = g_r.n_points;
    printf("Force at three positions, one move\n");
    for (int i = 0; i < n; i++) {
        limits(i, 230, 250);
    }
    g_noise_gf = 0.5;
    uint32_t ok = g_seq.st.n_ok;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done, "cycle ends");
    printf("    %.2f  %.2f  %.2f gf\n", (double)res[0].chk_gf[0], (double)res[0].chk_gf[1], (double)res[0].chk_gf[2]);
    bool all = true;
    for (int i = 0; i < n; i++) {
        all = all && forces_ok(&res[i], 1.5) && res[i].verdict == INSPECT_V_OK && res[i].chk_bad == 0;
    }
    check(all, "0, 120 and 240 gf within 1.5 gf at every point, all OK");
    check(g_seq.st.verdict == INSPECT_V_OK && g_seq.st.n_ok == ok + 1, "cycle OK and counted");

    printf("One position out of range\n");
    limits(1, 250, 260);
    uint32_t ng = g_seq.st.n_ng;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done, "cycle ends");
    check(res[1].verdict == INSPECT_V_NG && res[1].chk_bad == 4 && res[0].verdict == INSPECT_V_OK,
          "point 2 NG at position 3 (below Min), point 1 OK");
    check(res[n - 1].verdict == INSPECT_V_OK && g_seq.st.verdict == INSPECT_V_NG && g_seq.st.n_ng == ng + 1,
          "the points after it were still measured, cycle NG");
    limits(1, 200, 235);
    check(start(INSPECT_RUN_CYCLE, 1, false) == INSPECT_ERR_NONE && run(60000, NULL) && res[1].chk_bad == 4 &&
          g_seq.st.n_ng == ng + 1, "above Max: NG too; a point run alone is not counted");
    limits(1, 0, 250);
    check(start(INSPECT_RUN_CYCLE, 1, false) == INSPECT_ERR_NONE && run(60000, NULL) && res[1].verdict == INSPECT_V_OK,
          "Min 0 is no lower limit");
    limits(1, 0, 0);
    check(start(INSPECT_RUN_CYCLE, 1, false) == INSPECT_ERR_NONE && run(60000, NULL) && res[1].verdict == INSPECT_V_MEASURED &&
          g_seq.st.verdict == INSPECT_V_MEASURED && forces_ok(&res[1], 1.5), "limits not set: measured, not judged OK");
    limits(1, 230, 250);

    printf("The positions count from the taught Start, not from the contact\n");
    g_btn[0].surface += 100;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          fabs(res[0].chk_gf[1] - 60) < 1.5 && fabs(res[0].chk_gf[2] - 180) < 1.5 && res[0].chk_bad == 6,
          "watch 0.1 mm deeper: 60 gf less at 0.2 and 0.4 mm, NG");
    g_btn[0].surface -= 100;

    printf("Stop at each position\n");
    for (int i = 0; i < n; i++) {
        g_r.pt[i].press.stop = 1;
        g_r.pt[i].press.stop_ms = 200;
    }
    g_t_check = 0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, count_check) && g_seq.st.done &&
          forces_ok(&res[0], 1.0) && res[0].verdict == INSPECT_V_OK, "0, 120 and 240 gf within 1 gf, OK");
    check(g_t_check >= 3 * 220 && g_t_check < 3 * 235, "stood 200 ms + 20 ms reading three times");
    check(fabs(res[0].chk_mm[2] - 0.4) < 0.002 && fabs(res[0].peak_gf - 300) < 3 && fabs(res[0].travel_mm - 0.492) < 0.004 &&
          g_impact_max < point_limit(0) && g_impact_max > point_limit(0) - 3, "then pressed on to End (300 gf)");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done &&
          g_seq.st.verdict == INSPECT_V_OK && !g_xa_moved_unsafe && at_load(), "whole cycle with stops OK");
    g_r.pt[0].press.stroke_mm = 0.4f;
    g_r.pt[0].press.stop_ms = 0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          forces_ok(&res[0], 1.0), "last position at End, no delay");
    g_r.pt[0].press.stop = 0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          forces_ok(&res[0], 2.0), "the same in one move");
    const float approach = g_m.approach_mm;
    g_m.approach_mm = 0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          forces_ok(&res[0], 2.0), "standby on Start itself (approach 0)");
    g_r.pt[0].press.stop = 1;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          forces_ok(&res[0], 1.0), "and with stops");
    g_m.approach_mm = approach;

    printf("Force limit and stop while standing at a position\n");
    g_r.pt[0].press.stop_ms = 1000;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_check2), "standing at position 2");
    const double off = g_force_offset;
    g_force_offset += 600;
    check(run(60000, NULL) && g_seq.st.error == INSPECT_ERR_OVERLOAD, "overload seen while standing");
    g_force_offset = off;
    reset();
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_check2), "standing again");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.error == INSPECT_ERR_NONE && !g_seq.st.done && g_seq.st.verdict == INSPECT_V_NONE &&
          impact_at(g_m.safe_impact), "stopped by the operator: no verdict, Impact at safe");

    printf("No sample stream: the filtered force is used\n");
    inspect_seq_set_trace(&g_seq, NULL, 0);
    g_r.pt[0].press.stop = 0;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          forces_ok(&res[0], 2.0), "three forces without a trace");
    inspect_seq_set_trace(&g_seq, g_trace, sizeof(g_trace) / sizeof(g_trace[0]));

    g_noise_gf = 0;
    for (int i = 0; i < n; i++) {
        inspect_press_t *q = &g_r.pt[i].press;
        q->stroke_mm = 0.5f;
        q->stop = 0;
        for (int k = 0; k < INSPECT_CHECKS; k++) {
            q->chk[k].min_gf = q->chk[k].max_gf = 0;
        }
    }
}

static void test_no_part(void)
{
    printf("No watch loaded\n");
    g_btn[0].present = false;
    const uint32_t ng = g_seq.st.n_ng;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
          g_seq.st.error == INSPECT_ERR_NONE, "the button of point 1 is missing: the cycle still ends");
    check(g_seq.st.res[0].verdict == INSPECT_V_NG && g_seq.st.res[0].no_contact && g_seq.st.verdict == INSPECT_V_NG &&
          g_seq.st.n_ng == ng + 1, "point 1 NG (not touched), cycle NG");
    check(g_seq.st.res[1].status == INSPECT_RES_DONE && g_seq.st.res[1].verdict == INSPECT_V_MEASURED &&
          !g_seq.st.res[1].no_contact, "the other points were measured (no limits: not judged)");
    check(at_load() && !g_xa_moved_unsafe, "ends at the load position");
    g_btn[0].present = true;
}

static void test_collision(void)
{
    printf("Obstacle in front of standby\n");
    const double keep = g_btn[0].surface;
    g_btn[0].surface = standby_of(0) - 500; /* 0.5 mm before standby, stiff */
    g_btn[0].k_gf_mm = 3000;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COLLISION,
          "stops with 'force during a move'");
    check(impact_at(g_m.safe_impact) && g_impact_max < standby_of(0), "stopped before standby, back at safe");
    reset();
    g_btn[0].surface = keep;
    g_btn[0].k_gf_mm = 600;
}

static void test_overload(void)
{
    printf("Button far stiffer than expected\n");
    g_btn[0].k_gf_mm = 800000; /* 2 ms at 0.5 mm/s = 800 gf: jumps over contact and limit */
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_OVERLOAD,
          "stops with 'force above the limit'");
    check(impact_at(g_m.safe_impact), "Impact went back to safe");
    reset();
    g_btn[0].k_gf_mm = 600;
}

static void test_operator_stop(void)
{
    printf("Stop during the press\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && !g_seq.st.done && g_seq.st.error == INSPECT_ERR_NONE,
          "stops without an error");
    check(impact_at(g_m.safe_impact) && !g_xa_moved_unsafe, "Impact back at safe, X/A did not move");

    printf("Stop while X and A move\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_xa) && in_move_xa(), "moving X/A");
    run(30, in_press);
    inspect_seq_stop(&g_seq);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_ax[0].job == JOB_IDLE && g_ax[1].job == JOB_IDLE,
          "X and A halted, idle");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done,
          "the next cycle runs from wherever the axes stopped");
}

static void test_drive_fault(void)
{
    printf("Drive fault of A while Impact approaches\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach(), "approaching");
    run(6, in_press);
    g_ax[INSPECT_AX_A].fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_AXIS_FAULT &&
          g_seq.st.err_axis == INSPECT_AX_A, "stops with 'drive fault' of A");
    check(impact_at(g_m.safe_impact), "Impact, still healthy, went back to safe");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "nothing starts before reset");
    reset();
    check(!g_ax[INSPECT_AX_A].fault && g_seq.st.state == INSPECT_ST_IDLE, "reset clears the drive fault");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_AXIS_OFF, "cycle refused: A is off after the fault");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load(),
          "homing brings the machine back");

    printf("Drive fault of Impact during the press\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    g_ax[INSPECT_AX_IMPACT].fault = true;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.err_axis == INSPECT_AX_IMPACT,
          "stops with the fault of Impact");
    check(!impact_at(g_m.safe_impact) && !g_xa_moved_unsafe, "no recovery move is tried; X and A stay");
    reset();
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
          !g_xa_moved_unsafe, "homing from on the button: Impact leaves first");
}

static void test_bus_and_force_loss(void)
{
    printf("EtherCAT lost during the cycle\n");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_xa), "running");
    g_bus_ok = false;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_BUS, "stops with a bus error");
    g_bus_ok = true;
    reset();

    printf("Load cell lost\n");
    g_force_ok = false;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NO_FORCE, "cycle refused without a load cell");
    g_force_ok = true;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_press) && in_press(), "pressing");
    g_force_ok = false;
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_NO_FORCE &&
          impact_at(g_m.safe_impact), "reading lost during the press: error, Impact back at safe");
    reset();
}

static void test_dry_and_goto(void)
{
    printf("Dry run without a load cell\n");
    g_force_ok = false;
    g_tares = 0;
    check(start(INSPECT_RUN_DRY, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done, "dry run ends");
    double far = 0;
    for (int i = 0; i < g_r.n_points; i++) {
        far = fmax(far, standby_of(i));
    }
    check(g_impact_max <= far + 1 && g_tares == 0 && !g_xa_moved_unsafe && at_load(),
          "Impact never went past standby; ends at the load position");

    printf("Go to a point (teaching)\n");
    check(start(INSPECT_RUN_GOTO, 2, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          fabs(g_ax[0].pos - g_r.pt[2].pos[0]) < 1 && fabs(g_ax[1].pos - g_r.pt[2].pos[1]) < 1 && impact_at(g_m.safe_impact),
          "X/A at point 3, Impact stays at safe");
    check(start(INSPECT_RUN_GOTO, 1, true) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done &&
          impact_at(standby_of(1)) && fabs(g_ax[0].pos - g_r.pt[1].pos[0]) < 1 && !g_xa_moved_unsafe,
          "with standby: Impact retracts, X/A move, Impact waits 0.5 mm before Start of point 2");
    check(start(INSPECT_RUN_GOTO, 1, true) == INSPECT_ERR_NONE && run(60000, in_move_xa) && in_move_xa() &&
          impact_at(g_m.safe_impact) && run(60000, NULL) && g_seq.st.done && impact_at(standby_of(1)),
          "go-to the point X/A already stand on: Impact still goes back to safe first");
    check(start(INSPECT_RUN_GOTO, -1, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && at_load() &&
          !g_xa_moved_unsafe, "go to the load position from there");
    check(start(INSPECT_RUN_GOTO, 9, false) == INSPECT_ERR_RECIPE, "a point that does not exist is refused");
    g_force_ok = true;
}

static bool in_first_tare(void) { return g_seq.st.state == INSPECT_ST_FIRST_TARE; }
static bool fix_changed(void)
{
    static bool was;
    const bool c = g_seq.st.fix != was;
    was = g_seq.st.fix;
    return c;
}

static void test_fixture(void)
{
    printf("Fixture: clamp, then fix; released the other way round\n");
    inspect_seq_hold(&g_seq, false);
    (void)fix_changed();
    g_m.clamp_ms = 200;
    g_m.fix_ms = 100;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "cycle starts");
    const uint32_t t0 = g_now;
    check(run(5000, fix_changed) && g_seq.st.clamp && g_seq.st.fix && g_now - t0 >= 200 && g_now - t0 < 230,
          "fix comes on 200 ms after clamp");
    const uint32_t t1 = g_now;
    check(run(5000, in_first_tare) && g_now - t1 >= 100 && g_now - t1 < 110 && impact_at(g_m.safe_impact),
          "the cycle goes on 100 ms after that");
    check(run(60000, fix_changed) && g_seq.st.clamp && !g_seq.st.fix && at_load(), "at the load position: fix off first");
    const uint32_t t2 = g_now;
    check(run(5000, NULL) && g_seq.st.done && !g_seq.st.clamp && !g_seq.st.fix && g_now - t2 >= 300 && g_now - t2 < 320,
          "then clamp off, then the cycle is done");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && !g_seq.st.clamp,
          "a dry run leaves the fixture alone");
    g_m.clamp_ms = g_m.fix_ms = 300;
}

static void test_hold_and_emergency(void)
{
    printf("Fixture and emergency stop\n");
    /* The tests before ended in errors, which keep the watch held. */
    check(g_seq.st.clamp && g_seq.st.fix && inspect_seq_hold(&g_seq, false) && !g_seq.st.clamp && !g_seq.st.fix,
          "after an error the watch stays held until released by hand");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(60000, in_move_xa) && g_seq.st.clamp && g_seq.st.fix,
          "clamp and fix on before X and A move");
    run(60000, in_press);
    inspect_in_t in;
    read_in(&in);
    const double at = g_ax[INSPECT_AX_IMPACT].pos;
    inspect_seq_emergency(&g_seq, &in);
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_EMERGENCY,
          "emergency during the press: ERROR 'Emergency stop'");
    check(fabs(g_ax[INSPECT_AX_IMPACT].pos - at) < 50 && !g_xa_moved_unsafe, "no recovery move: Impact stays");
    check(g_seq.st.clamp && g_seq.st.fix, "the watch stays held");
    check(inspect_seq_hold(&g_seq, false) && !g_seq.st.clamp, "released by hand when stopped");
    reset();
    read_in(&in);
    inspect_seq_emergency(&g_seq, &in);
    check(g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_EMERGENCY && !g_seq.st.busy,
          "emergency while idle: ERROR too");
    reset();
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
          !g_seq.st.clamp && !g_seq.st.fix, "next cycle runs and releases the watch at the end");
}

static void test_not_homed(void)
{
    printf("Axis lost its home (bus restart)\n");
    g_ax[INSPECT_AX_X].homed = false;
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NOT_HOMED && start(INSPECT_RUN_GOTO, 0, false) == INSPECT_ERR_NOT_HOMED,
          "cycle and go-to refused until homed again");
    g_ax[INSPECT_AX_X].homed = true;

    printf("Old axis error left from a manual jog\n");
    g_ax[INSPECT_AX_A].error = 12;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done,
          "cleared at the start, the cycle runs");
}

int main(void)
{
    setup();
    test_recipe_edit();
    test_home();
    test_cycle_two();
    test_four_points();
    test_contact_offset();
    test_trace_click();
    test_checks();
    test_no_part();
    test_collision();
    test_overload();
    test_operator_stop();
    test_drive_fault();
    test_bus_and_force_loss();
    test_dry_and_goto();
    test_hold_and_emergency();
    test_fixture();
    test_not_homed();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
