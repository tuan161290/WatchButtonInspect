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
#include <stddef.h>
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
    int miss;        /* the next miss_moves moves end this many units beside their target */
    int miss_moves;
    int creep_ms;    /* > 0: after such a miss, the axis creeps 1 unit towards the target every creep_ms
                        (A on the machine, 2026-12-06) */
    bool creeping;
    int moves;       /* moves taken */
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
    double bottom_mm;  /* > 0: at this depth the button bottoms out: k_hard gf/mm more from there (the case) */
    double k_hard;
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
static bool g_no_samples;        /* a load cell without a sample stream: only the filtered force */
static double g_back_factor = 1; /* the button pushes back this much less while Impact backs off */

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
            const sim_axis_t *im = &g_ax[INSPECT_AX_IMPACT];
            const double depth = (im->pos - b->surface) / UPM;
            const double c = b->click_mm, w = 0.030;
            const double k = im->job == JOB_MOVE && im->target < im->pos ? g_back_factor : 1.0;
            if (depth > 0 && (c <= 0 || depth < c)) {
                f += k * depth * b->k_gf_mm;
            } else if (depth > 0 && depth < c + w) {
                f += k * c * b->k_gf_mm * (1.0 - 0.4 * (depth - c) / w);
            } else if (depth > 0) {
                f += k * (0.6 * c * b->k_gf_mm + (depth - c - w) * b->k_gf_mm / 6); /* softer after the click */
            }
            if (b->bottom_mm > 0 && depth > b->bottom_mm) {
                f += k * (depth - b->bottom_mm) * b->k_hard;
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
            a->moves += code == C_MOVE;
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
                if (a->job == JOB_MOVE && a->miss_moves > 0) {
                    a->pos += a->miss;
                    a->miss_moves--;
                    a->creeping = a->creep_ms > 0;
                }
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
        if (a->job != JOB_IDLE || fabs(a->target - a->pos) < 1) {
            a->creeping = false;
        } else if (a->creeping && g_now % (uint32_t)a->creep_ms == 0) {
            a->pos += a->target > a->pos ? 1 : -1;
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

/* log_test (SEQ_LOG): the run log follows every step, with an axis layer status made from the fake
 * axes; SEQ_LOG_PRINT=1 prints it at the end. */
#ifdef SEQ_LOG
#include "inspect_log.h"
static ecat_axes_status_t g_axs;
static const int g_idx[INSPECT_AX_COUNT] = {0, 1, 2};
static int g_last_job[INSPECT_AX_COUNT];
static uint32_t g_move_t0[INSPECT_AX_COUNT];

static void log_step(const inspect_in_t *in)
{
    g_axs.in_op = true;
    g_axs.bus_ok = g_bus_ok;
    g_axs.n_axes = INSPECT_AX_COUNT;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const sim_axis_t *f = &g_ax[i];
        ecat_axis_status_t *a = &g_axs.axis[i];
        snprintf(a->name, sizeof(a->name), "AX%d", i + 1);
        a->available = f->present;
        a->enabled = f->enabled;
        a->homed = f->homed;
        a->busy = f->job != JOB_IDLE;
        a->job = f->job == JOB_MOVE ? ECAT_JOB_MOVING : f->job == JOB_STOPPING ? ECAT_JOB_STOPPING : ECAT_JOB_IDLE;
        a->cia_state = f->enabled ? ECAT_CIA_OP_ENABLED : ECAT_CIA_SWITCH_ON_DISABLED;
        a->position = (int32_t)lround(f->pos);
        a->target = (int32_t)lround(f->target);
        a->statusword = (uint16_t)(f->enabled ? (a->busy ? 0x0237 : 0x0637) : 0x0240);
        a->error = f->error;
        if (f->job == JOB_MOVE && g_last_job[i] != JOB_MOVE) {
            a->move = (ecat_move_diag_t){.n = a->move.n + 1, .end = ECAT_MOVE_RUNNING, .from = a->position,
                                         .target = a->target, .ack_us = 1000, .tr_low_us = 1000};
            g_move_t0[i] = g_now;
        } else if (f->job != JOB_MOVE && g_last_job[i] == JOB_MOVE) {
            a->move.end = f->job == JOB_STOPPING ? ECAT_MOVE_HALTED : ECAT_MOVE_REACHED;
            a->move.end_pos = a->position;
            a->move.sw_end = a->statusword;
            a->move.done_us = (g_now - g_move_t0[i]) * 1000u;
        }
        g_last_job[i] = f->job;
    }
    inspect_log_scale(INSPECT_AX_IMPACT, UPM, "mm");
    inspect_log_scale(INSPECT_AX_X, UPM, "mm");
    inspect_log_scale(INSPECT_AX_A, 1.0, "units");
    inspect_log_step(&g_seq, in, &g_axs, g_idx, g_now);
}
#define LOG_STEP(in) log_step(in)
#else
#define LOG_STEP(in) ((void)0)
#endif

static void read_in(inspect_in_t *in)
{
    memset(in, 0, sizeof(*in));
    in->bus_ok = g_bus_ok;
    for (int i = 0; i < INSPECT_AX_COUNT; i++) {
        const sim_axis_t *a = &g_ax[i];
        in->ax[i] = (inspect_axis_in_t){
            .present = a->present, .enabled = a->enabled, .homed = a->homed, .busy = a->job != JOB_IDLE,
            .fault = a->fault, .error = a->error, .pos = (int32_t)lround(a->pos), .moves = (uint32_t)a->moves,
        };
    }
    in->force_ok = g_force_ok;
    in->force_gf = (float)(raw_force() - g_tare);
    in->t_us = g_now * 1000u;
    memcpy(g_smp_in, g_smp, sizeof(g_smp[0]) * (size_t)g_nsmp);
    in->samples = g_no_samples ? NULL : g_smp_in;
    in->n_samples = g_no_samples ? 0 : (uint16_t)g_nsmp;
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
            LOG_STEP(&in);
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

/* Let the sequence run `ms` while idle (run() returns as soon as nothing runs). Always true. */
static bool idle(int ms)
{
    inspect_in_t in;
    for (int t = 0; t < ms; t++) {
        sim_tick();
        if (t % STEP_MS == 0) {
            read_in(&in);
            inspect_seq_step(&g_seq, &in, g_now);
            LOG_STEP(&in);
        }
    }
    return true;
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
static bool in_move_xa(void) { return g_seq.st.state == INSPECT_ST_MOVE_XA; }
static bool in_approach(void) { return g_seq.st.state == INSPECT_ST_APPROACH; }

/* ---- Set-up ---- */

static int add_button(int b)
{
    const int32_t pos[3] = {g_btn[b].x, g_btn[b].a, (int32_t)g_btn[b].surface};
    const int i = inspect_recipe_add(&g_r, -1, NULL, pos);
    if (i >= 0) {
        g_r.pt[i].press.stroke_mm = 0.5f;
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
    g_m.use_clamp = 1;        /* clamp and fix: test_fixture also runs without the clamp */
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
    inspect_press_t *q = &r.pt[0].press;
    q->stroke_mm = 0.4f;
    bool b3 = true, b5 = true, b6 = false, b9 = false;
    const float z3 = inspect_zone_mm(q, 2, &b3), z5 = inspect_zone_mm(q, 4, &b5);
    const float z6 = inspect_zone_mm(q, 5, &b6), z9 = inspect_zone_mm(q, 8, &b9);
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL && q->n_zones == 9 && inspect_zones_in(q) == 5 &&
              fabsf(z3 - 0.24f) < 1e-6f && !b3 && fabsf(z5 - 0.4f) < 1e-6f && !b5 && fabsf(z6 - 0.32f) < 1e-6f && b6 &&
              fabsf(z9 - 0.08f) < 1e-6f && b9,
          "9 zones by default; over 0.4 mm: 0.08 0.16 0.24 0.32 0.40 in, 0.32 0.24 0.16 0.08 back");
    q->n_zones = 0;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL && bad == 0, "0 zones are refused");
    q->n_zones = 11;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "more than 9 zones are refused");
    q->n_zones = 4;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "an even number of zones is refused");
    q->n_zones = 9;
    q->stroke_mm = 0.04f;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "zones closer than 0.01 mm are refused");
    inspect_press_set_zones(q, 7);
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL, "7 zones 0.01 mm apart are fine");
    q->stroke_mm = 0.4f;
    inspect_press_set_zones(q, 9);
    q->zone[3] = (inspect_zone_t){.min_gf = 100, .max_gf = 90};
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "Max below Min is refused");
    q->zone[3].max_gf = q->limit_gf;
    check(inspect_recipe_check(&r, &m, -1, &bad) != NULL, "Max not below the limit force is refused");
    q->zone[3].max_gf = 200;
    q->zone[8] = (inspect_zone_t){.min_gf = 0, .max_gf = 300};
    check(inspect_recipe_check(&r, &m, -1, &bad) == NULL && inspect_recipe_add(&r, -1, NULL, p0) == 1 &&
          r.pt[1].press.n_zones == 9 && !inspect_zone_set(&r.pt[1].press.zone[3]) && inspect_recipe_remove(&r, 1),
          "a new point copies the number of zones, not the limits");
    inspect_press_set_zones(q, 5);
    check(q->n_zones == 5 && inspect_zone_set(&q->zone[3]) && !inspect_zone_set(&q->zone[8]),
          "fewer zones: the limits past them are cleared");
    inspect_press_set_zones(q, 4);
    const bool up = q->n_zones == 5;
    inspect_press_set_zones(q, 0);
    const bool low = q->n_zones == 1;
    inspect_press_set_zones(q, 99);
    const bool high = q->n_zones == 9;
    q->n_zones = 10; /* a recipe stored before the zones became a hill */
    inspect_recipe_sanitize(&r);
    check(up && low && high && q->n_zones == 9, "an even number goes one up; kept within 1 to 9, also by sanitize");
    inspect_press_set_zones(q, 9);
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

/* The force curve of point 0 at `ms` after the press started, on the way in (and at End) or back;
 * NAN: nothing there */
static float curve_at_ms(double ms, bool back)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    const int b = c->bin_ms > 0 ? (int)(ms / c->bin_ms) : -1;
    if (b < 0 || b >= INSPECT_CURVE_BINS) {
        return NAN;
    }
    return back ? c->release[b] : c->press[b];
}

/* Impact position in point 0's curve at `ms` after the press started, mm past Start; NAN: none */
static float curve_pos_at_ms(double ms)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    const int b = c->bin_ms > 0 ? (int)(ms / c->bin_ms) : -1;
    return b < 0 || b >= INSPECT_CURVE_BINS ? NAN : c->pos[b];
}

/* Bins of point 0's curve without a sample from `from` to `to` ms on one way */
static int curve_gaps(double from, double to, bool back)
{
    const inspect_curve_t *c = &g_seq.curve[0];
    int gaps = 0;
    for (int b = (int)(from / c->bin_ms); b <= (int)(to / c->bin_ms) && b < INSPECT_CURVE_BINS; b++) {
        gaps += isnan(back ? c->release[b] : c->press[b]);
    }
    return gaps;
}

static void test_cycle_two(void)
{
    printf("Cycle, 2 points\n");
    g_tares = 0;
    check(g_seq.st.tact_ms == 0, "no tact time before the first cycle");
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE, "cycle starts");
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.done && g_seq.st.cycles == 1, "cycle ends");
    check(g_seq.st.tact_ms > 0 && g_seq.st.tact_ms == g_seq.st.run_ms, "tact time: the duration of that cycle");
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
        /* From the standby 0.5 mm before Start at 0.5 mm/s: Start at 1.0 s, End (0.5 mm) at 2.0 s, back to
           the standby at 4.0 s; bins of 1.25 x 4.0 s / 256 */
        const inspect_curve_t *c = &g_seq.curve[0];
        float top = 0;
        for (int b = 0; b < INSPECT_CURVE_BINS; b++) {
            top = isnan(c->press[b]) ? top : fmaxf(top, c->press[b]);
        }
        printf("    curve: bin %.2f ms, End at %.0f ms, back at %.0f ms, end %.0f ms, top %.1f gf" "\n", (double)c->bin_ms,
               (double)c->at_end_ms, (double)c->back_ms, (double)c->end_ms, (double)top);
        check(fabs(c->bin_ms - 5000.0 / 256) < 0.01 && fabs(c->at_end_ms - 2000) < 30 &&
                  c->back_ms >= c->at_end_ms && c->back_ms - c->at_end_ms < 10 && fabs(c->end_ms - 4000) < 40,
              "curve against time: End at 2.0 s, back at once, back at the standby at 4.0 s");
        check(curve_gaps(0, c->at_end_ms - 1, false) == 0 && curve_gaps(c->back_ms + c->bin_ms, c->end_ms - 1, true) == 0,
              "every bin filled, in and back");
        check(fabs(curve_at_ms(500, false)) < 1 && fabs(curve_at_ms(1500, false) - 150) < 6 &&
                  fabs(curve_at_ms(2500, true) - 150) < 6 && fabs(top - 300) < 6 && fabs(curve_at_ms(3900, true)) < 1,
              "0 gf before Start, 150 gf half way in and back, 300 gf at End, 0 gf at the end");
        check(fabs(c->zone_ms[0] - 1000 - 1000.0 * 0.1 / 0.5) < 30 && fabs(c->zone_ms[4] - 2000) < 30 &&
                  fabs(c->zone_ms[8] - 2000 - 1000.0 * 0.4 / 0.5) < 30,
              "the zones at the times Impact passed them");
        /* 0.5 mm/s from 0.5 mm before Start; a bin is 0.01 mm of travel */
        printf("    position: %.3f %.3f %.3f %.3f %.3f mm" "\n", (double)curve_pos_at_ms(10), (double)curve_pos_at_ms(500),
               (double)curve_pos_at_ms(1500), (double)curve_pos_at_ms(2005), (double)curve_pos_at_ms(2500));
        check(fabs(curve_pos_at_ms(10) + 0.5) < 0.02 && fabs(curve_pos_at_ms(500) + 0.25) < 0.02 &&
                  fabs(curve_pos_at_ms(1500) - 0.25) < 0.02 && fabs(curve_pos_at_ms(2005) - 0.5) < 0.02 &&
                  fabs(curve_pos_at_ms(2500) - 0.25) < 0.02,
              "the Impact position in the curve: -0.5 mm at the standby, Start at 1 s, End at 2 s, back");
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
    /* depth x mm is reached (x + 0.5) / 0.5 s after the press started */
    const float before = curve_at_ms((0.235 + 0.5) / 0.5e-3, false), after = curve_at_ms((0.29 + 0.5) / 0.5e-3, false);
    printf("    curve before the click %.1f gf, after %.1f gf" "\n", (double)before, (double)after);
    check(before > 130 && after < 100, "the curve shows the drop of the click");
    g_btn[0].click_mm = 0;
    g_noise_gf = 0;
}

/* 600 gf/mm from the taught Start: the force at zone z is 600 gf/mm x its position, times the release
 * factor on the way back. At End only the last INSPECT_ZONE_WIN_MM of the way in counts (Impact does not
 * go past End): there the average is half a window short. 9 zones over 0.4 mm: 48 96 144 192 237 in,
 * 192 144 96 48 back. */
static double zone_expect(int z, const inspect_press_t *q)
{
    bool back;
    double mm = inspect_zone_mm(q, z, &back);
    if (z == inspect_zones_in(q) - 1) {
        mm -= 0.5 * fmin(INSPECT_ZONE_WIN_MM, 0.25 * inspect_zone_step_mm(q));
    }
    return 600.0 * mm * (back ? g_back_factor : 1.0);
}

/* Every zone of point i: the expected force +/- band */
static void zone_limits(int i, double band)
{
    inspect_press_t *q = &g_r.pt[i].press;
    for (int z = 0; z < q->n_zones; z++) {
        const double e = zone_expect(z, q);
        q->zone[z] = (inspect_zone_t){.min_gf = (float)fmax(0.0, e - band), .max_gf = (float)(e + band)};
    }
}

static bool zones_ok(const inspect_result_t *r, const inspect_press_t *q, double tol)
{
    if (r->n_zones != q->n_zones || r->zone_have != (1u << q->n_zones) - 1) {
        return false;
    }
    for (int z = 0; z < q->n_zones; z++) {
        if (fabs(r->zone_gf[z] - zone_expect(z, q)) > tol) {
            return false;
        }
    }
    return true;
}

static void zones_print(const inspect_result_t *r)
{
    printf("   ");
    for (int z = 0; z < r->n_zones; z++) {
        printf(" %.2f", (double)r->zone_gf[z]);
    }
    printf(" gf\n");
}

static bool cycle(int point)
{
    return start(INSPECT_RUN_CYCLE, point, false) == INSPECT_ERR_NONE && run(200000, NULL) && g_seq.st.done;
}

static void test_zones(void)
{
    const inspect_result_t *res = g_seq.st.res;
    const int n = g_r.n_points;
    printf("Force at 9 zones over 0.4 mm, 5 in and 4 back (a hill), one move each way\n");
    for (int i = 0; i < n; i++) {
        g_r.pt[i].press.stroke_mm = 0.4f;
        inspect_press_set_zones(&g_r.pt[i].press, 9);
        zone_limits(i, 10);
    }
    g_noise_gf = 0.5;
    const uint32_t ok = g_seq.st.n_ok;
    check(cycle(-1), "cycle ends");
    zones_print(&res[0]);
    bool all = true;
    for (int i = 0; i < n; i++) {
        all = all && zones_ok(&res[i], &g_r.pt[i].press, 1.0) && res[i].verdict == INSPECT_V_OK && res[i].zone_bad == 0;
    }
    check(all, "48 96 144 192 237 in, 192 144 96 48 back, within 1 gf at every point, all OK");
    check(g_seq.st.verdict == INSPECT_V_OK && g_seq.st.n_ok == ok + 1, "cycle OK and counted");
    double deepest = 0;
    for (int i = 0; i < n; i++) {
        deepest = fmax(deepest, point_limit(i));
    }
    check(!g_xa_moved_unsafe && g_impact_max < deepest && at_load(), "interlock kept, pressed only to End");

    printf("The button pushes back 30 %% less while Impact backs off\n");
    g_back_factor = 0.7;
    check(cycle(0), "cycle ends");
    zones_print(&res[0]);
    check(res[0].verdict == INSPECT_V_NG && res[0].zone_bad == 0x1E0 && fabs(res[0].zone_gf[5] - 134.4) < 1 &&
              fabs(res[0].zone_gf[3] - 192) < 1,
          "the zones on the way back are measured on the way back: 134 gf at zone 6 against 192 gf at zone 4, "
          "NG in 6-9");
    zone_limits(0, 10);
    check(cycle(0) && zones_ok(&res[0], &g_r.pt[0].press, 1.0) && res[0].verdict == INSPECT_V_OK,
          "with limits for that: OK");
    g_back_factor = 1;
    zone_limits(0, 10);

    printf("One zone out of range\n");
    inspect_press_t *q1 = &g_r.pt[1].press;
    q1->zone[6] = (inspect_zone_t){.min_gf = 170, .max_gf = 200}; /* 144 gf there (0.24 mm back) */
    const uint32_t ng = g_seq.st.n_ng;
    check(cycle(-1), "cycle ends");
    check(res[1].verdict == INSPECT_V_NG && res[1].zone_bad == 1u << 6 && res[0].verdict == INSPECT_V_OK,
          "point 2 NG in zone 7 (below Min), point 1 OK");
    check(res[n - 1].verdict == INSPECT_V_OK && g_seq.st.verdict == INSPECT_V_NG && g_seq.st.n_ng == ng + 1,
          "the points after it were still measured, cycle NG");
    q1->zone[6] = (inspect_zone_t){.min_gf = 100, .max_gf = 130};
    check(cycle(1) && res[1].zone_bad == 1u << 6 && g_seq.st.n_ng == ng + 1,
          "above Max: NG too; a point run alone is not counted");
    q1->zone[6] = (inspect_zone_t){.min_gf = 0, .max_gf = 170};
    check(cycle(1) && res[1].verdict == INSPECT_V_OK, "Min 0 is no lower limit");
    for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
        q1->zone[z] = (inspect_zone_t){0};
    }
    check(cycle(1) && res[1].verdict == INSPECT_V_MEASURED && g_seq.st.verdict == INSPECT_V_MEASURED &&
          zones_ok(&res[1], q1, 1.0) && res[1].zone_bad == 0, "limits not set (0 0): measured, not judged OK");
    q1->zone[6] = (inspect_zone_t){.min_gf = 134, .max_gf = 154};
    check(cycle(1) && res[1].verdict == INSPECT_V_MEASURED, "one zone set and in range, the others not: measured");
    zone_limits(1, 10);

    printf("The zones count from the taught Start, not from the contact\n");
    g_btn[0].surface += 100;
    check(cycle(0), "cycle ends");
    zones_print(&res[0]);
    check(fabs(res[0].zone_gf[0]) < 1 && fabs(res[0].zone_gf[1] - 36) < 1 && fabs(res[0].zone_gf[5] - 132) < 1 &&
              fabs(res[0].zone_gf[8]) < 1 && res[0].zone_bad == 0x1FF && res[0].verdict == INSPECT_V_NG,
          "watch 0.1 mm deeper: 0 gf at 0.08 mm both ways, 60 gf less from 0.16 mm on, NG");
    g_btn[0].surface -= 100;

    printf("Number of zones\n");
    inspect_press_t *q0 = &g_r.pt[0].press;
    inspect_press_set_zones(q0, 5);
    zone_limits(0, 10);
    check(cycle(0) && zones_ok(&res[0], q0, 1.0) && res[0].zone_have == 0x1F && res[0].verdict == INSPECT_V_OK,
          "5 zones: 80 160 237 in, 160 80 back, OK");
    inspect_press_set_zones(q0, 1);
    zone_limits(0, 10);
    check(cycle(0) && zones_ok(&res[0], q0, 1.0) && res[0].verdict == INSPECT_V_OK, "1 zone: the force at End");
    inspect_press_set_zones(q0, 9);
    zone_limits(0, 10);

    printf("Dwell at End, two presses\n");
    q0->dwell_ms = 300;
    q0->repeat = 2;
    check(cycle(0) && res[0].presses == 2 && zones_ok(&res[0], q0, 1.0) && res[0].verdict == INSPECT_V_OK,
          "standing at End adds nothing to the zone there");
    q0->dwell_ms = 0;
    q0->repeat = 1;

    printf("Standby on Start itself (approach 0)\n");
    const float approach = g_m.approach_mm;
    g_m.approach_mm = 0;
    check(cycle(0) && zones_ok(&res[0], q0, 1.0) && res[0].verdict == INSPECT_V_OK &&
              fabs(g_seq.curve[0].at_end_ms - 1000.0 * q0->stroke_mm / q0->press_mm_s) < 30,
          "the zones all the same; the curve starts at the standby (Start)");
    g_m.approach_mm = approach;

    printf("No trace buffer, then no sample stream\n");
    inspect_seq_set_trace(&g_seq, NULL, 0);
    check(cycle(0) && zones_ok(&res[0], q0, 1.0), "zones from the samples, without the trace buffer");
    inspect_seq_set_trace(&g_seq, g_trace, sizeof(g_trace) / sizeof(g_trace[0]));
    g_no_samples = true;
    check(cycle(0) && zones_ok(&res[0], q0, 2.0), "zones from the filtered force of each step");
    zones_print(&res[0]);
    g_no_samples = false;

    g_noise_gf = 0;
    for (int i = 0; i < n; i++) {
        inspect_press_t *q = &g_r.pt[i].press;
        q->stroke_mm = 0.5f;
        inspect_press_set_zones(q, 9);
        for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
            q->zone[z] = (inspect_zone_t){0};
        }
    }
}

/* X or A stops a few units beside the point (user, 2026-12-06: A stood 3 units short through a press) */
/* The options of a press (2026-12-07): the force of a button that bottoms out ranged from 500 to 1800 gf
 * between watches on the machine, as their buttons sat higher or lower. */
static void test_stop_force(void)
{
    const inspect_result_t *res = g_seq.st.res;
    inspect_press_t *q = &g_r.pt[0].press;
    const inspect_point_t keep_p = g_r.pt[0];
    const sim_button_t keep_b = g_btn[0];
    const double start = g_r.pt[0].pos[INSPECT_AX_IMPACT];
    g_noise_gf = 0;
    q->stroke_mm = 0.5f;
    q->limit_gf = 2500;
    inspect_press_set_zones(q, 9);
    for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
        q->zone[z] = (inspect_zone_t){0};
    }
    g_btn[0].bottom_mm = 0.2;
    g_btn[0].k_hard = 5000;

    printf("A button that bottoms out 0.2 mm in (5000 gf/mm more from there), pressed 0.5 mm past Start\n");
    check(cycle(0) && fabs(res[0].peak_gf - 1800) < 15 && !res[0].stop_hit && res[0].zone_have == 0x1FF,
          "to End: 1800 gf, every zone measured");

    printf("Stop force 300 gf\n");
    q->stop_gf = 300;
    check(cycle(0), "cycle ends");
    printf("    contact %+.4f mm, travel %.4f mm, peak %.1f gf, deepest %+.4f mm, zones measured 0x%03X\n",
           (double)res[0].contact_mm, (double)res[0].travel_mm, (double)res[0].peak_gf, (g_impact_max - start) / UPM,
           res[0].zone_have);
    check(res[0].stop_hit && res[0].peak_gf >= 300 && res[0].peak_gf < 315 &&
              fabs(res[0].contact_mm + res[0].travel_mm - 0.232) < 0.003 && (g_impact_max - start) / UPM < 0.240,
          "the press ended at 300 gf, 0.232 mm past Start (600 + 5000 gf/mm past 0.2), and went no deeper");
    check(res[0].zone_have == 0x183 && res[0].zone_bad == 0 && res[0].verdict == INSPECT_V_MEASURED,
          "zones at 0.1 and 0.2 mm measured in and back, the deeper ones not");
    check(isnan(g_seq.curve[0].zone_ms[2]) && isnan(g_seq.curve[0].zone_ms[6]) && !isnan(g_seq.curve[0].zone_ms[7]) &&
              !isnan(g_seq.curve[0].zone_ms[1]),
          "the curve has no time for the zones never passed");
    q->zone[2] = (inspect_zone_t){.min_gf = 0, .max_gf = 400};
    check(cycle(0) && res[0].verdict == INSPECT_V_NG && res[0].zone_bad == 1u << 2,
          "a zone with limits that the press did not come to: NG");
    q->zone[2] = (inspect_zone_t){0};

    printf("Zones from the contact, 0.15 mm: the button sticking out 0.1 mm, then sitting 0.05 mm low\n");
    q->stop_gf = 0;
    q->from_contact = 1;
    q->stroke_mm = 0.15f;
    g_btn[0].bottom_mm = 0;
    double zg[2][INSPECT_ZONES_N_MAX] = {{0}};
    const double off[2] = {-0.1, 0.05}, c0 = 5.0 / 600.0; /* the contact force 5 gf is 8 um in */
    bool ran = true, where = true;
    for (int k = 0; k < 2; k++) {
        g_btn[0].surface = start + off[k] * UPM;
        ran = cycle(0) && ran;
        printf("    contact %+.4f mm, travel %.4f mm, deepest %+.4f mm;", (double)res[0].contact_mm,
               (double)res[0].travel_mm, (g_impact_max - start) / UPM);
        zones_print(&res[0]);
        for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
            zg[k][z] = res[0].zone_gf[z];
        }
        where = where && fabs(res[0].contact_mm - (off[k] + c0)) < 0.003 && fabs(res[0].travel_mm - 0.15) < 0.004 &&
                fabs((g_impact_max - start) / UPM - (off[k] + c0 + 0.15)) < 0.004 && res[0].zone_have == 0x1FF &&
                res[0].verdict == INSPECT_V_MEASURED;
    }
    bool same = fabs(zg[0][0] - (5.0 + 18.0)) < 2.0;
    for (int z = 0; z < INSPECT_ZONES_N_MAX; z++) {
        same = same && fabs(zg[0][z] - zg[1][z]) < 1.5;
    }
    check(ran && where, "each pressed 0.15 mm past its own contact, every zone measured");
    check(same, "the zones measure the same forces on both (23 gf 0.03 mm past the contact)");

    printf("Zones from the contact, nothing to touch within 0.15 mm past Start\n");
    g_btn[0].surface = start + 0.4 * UPM;
    check(cycle(0) && res[0].no_contact && res[0].verdict == INSPECT_V_NG && res[0].zone_have == 0 &&
              (g_impact_max - start) / UPM < 0.155,
          "not touched: NG, and Impact went no further than 0.15 mm past Start");

    printf("Zones from the contact and stop force 200 gf: sticking out 0.1 mm, bottoms out 0.05 mm in\n");
    g_btn[0].surface = start - 0.1 * UPM;
    g_btn[0].bottom_mm = 0.05;
    q->stop_gf = 200;
    q->stroke_mm = 0.3f;
    check(cycle(0) && res[0].stop_hit && res[0].peak_gf < 215 &&
              fabs(res[0].contact_mm + res[0].travel_mm - (-0.1 + 0.080)) < 0.003,
          "stopped at 200 gf, 0.080 mm into the button");

    printf("Checks of the options\n");
    q->stop_gf = 4;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "a stop force not above the contact force is refused");
    q->stop_gf = q->limit_gf;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) != NULL, "a stop force not below the limit is refused");
    q->stop_gf = 0;
    check(inspect_recipe_check(&g_r, &g_m, 0, NULL) == NULL, "0: off");
    static inspect_recipe_t r;
    r = g_r;
    r.pt[0].press.stop_gf = NAN;
    r.pt[0].press.from_contact = 7;
    r.pt[0].press.reserved[1] = 9;
    inspect_recipe_sanitize(&r);
    check(r.pt[0].press.stop_gf == 0 && r.pt[0].press.from_contact == 1 && r.pt[0].press.reserved[1] == 0,
          "sanitized: NaN stop force off, from_contact 0 or 1");
    check(offsetof(inspect_press_t, stop_gf) == offsetof(inspect_press_t, zone) + 9 * sizeof(inspect_zone_t),
          "the options lie where recipe version 5 kept its unused 10th zone");

    g_r.pt[0] = keep_p;
    g_btn[0] = keep_b;
}

static bool in_xa_settle(void) { return g_seq.st.state == INSPECT_ST_XA_SETTLE; }

static void test_xa_exact(void)
{
    sim_axis_t *a = &g_ax[INSPECT_AX_A];
    const int32_t want = g_r.pt[0].pos[INSPECT_AX_A];
    /* Machine, 2026-12-08: A stopped 2 and 3 units short; sent again, it jerked back to 7 and 8 short
     * before it crept onto the point. The user does not want that jerk. */
    printf("A stops 4 units short of the point and stays there\n");
    a->miss = -4;
    a->miss_moves = 1;
    int moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_xa_settle) && in_xa_settle(),
          "X and A at the point: settling");
    const uint32_t t_settle = g_now;
    check(run(60000, in_approach) && in_approach() && g_now - t_settle >= (uint32_t)g_m.settle_ms + 700 &&
              fabs(a->pos - (want - 4)) < 0.5 && a->moves == moves + 1,
          "A gets the settle time and 700 ms to creep on, then stays 4 units short: within the drive's "
          "window, so no move is sent again (A would jerk back first)");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A stops 5 units short of the point\n");
    a->miss = -5;
    a->miss_moves = 1;
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              fabs(a->pos - want) <= 1 && a->moves == moves + 2,
          "outside the window: A is sent to the point once more; Impact leaves safe only when A is on it");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A stays off\n");
    a->miss = 5;
    a->miss_moves = 3; /* the move to the point and both moves sent again (XA_EXACT_TRIES) */
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) &&
              g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_XA_OFF &&
              g_seq.st.err_axis == INSPECT_AX_A && a->moves == moves + 3,
          "still 5 units off after it was sent twice more: error 'not exactly on the point', about A");
    check(g_impact_max <= g_m.safe_impact + 1 && impact_at(g_m.safe_impact), "Impact never left safe");
    reset();

    /* Machine, 2026-12-06: after P1, X stood 2 units short and A 1; both were sent again, and the
     * move put A 8 units short; it crept back only to 3 and the cycle stopped. */
    printf("X 2 units off, A 1 unit off\n");
    sim_axis_t *x = &g_ax[INSPECT_AX_X];
    x->miss = -2;
    x->miss_moves = 1;
    a->miss = -1;
    a->miss_moves = 1;
    moves = a->moves;
    int x_moves = x->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              x->moves == x_moves + 1 && a->moves == moves + 1,
          "both within the window: neither is sent to the point again");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("X 6 units off, A 3 units off\n");
    x->miss = -6;
    x->miss_moves = 1;
    a->miss = -3;
    a->miss_moves = 1;
    moves = a->moves;
    x_moves = x->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              x->moves == x_moves + 2 && a->moves == moves + 1 && fabs(a->pos - (want - 3)) < 0.5,
          "only X is sent to the point again; A, within the window, is left alone");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");

    printf("A ends 6 units short and creeps onto the point, 1 unit every 100 ms\n");
    a->miss = -6;
    a->miss_moves = 1;
    a->creep_ms = 100;
    moves = a->moves;
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_approach) && in_approach() &&
              fabs(a->pos - want) <= 1 && a->moves == moves + 1,
          "the sequence waits for it: no second move");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.res[0].status == INSPECT_RES_DONE, "the cycle ends");
    a->creep_ms = 0;

    printf("A 1 unit off is close enough\n");
    a->miss = 1;
    a->miss_moves = 1;
    moves = a->moves;
    check(cycle(0) && a->moves == moves + 2 && a->miss_moves == 0, "no second move (to the point and back to load)");

    printf("A dry run does not wait for it\n");
    a->miss = -3;
    a->miss_moves = 1;
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done, "dry run ends");
    a->miss_moves = 0;
}

static bool in_release(void) { return g_seq.st.state == INSPECT_ST_RELEASE; }

/* The step that ends the press ran 63 ms on the machine (2026-12-06: the trace analysis in double,
 * which the chip emulates): the next step looked before the axis layer had taken the release move,
 * saw Impact standing at End and stopped with "Axis stopped away from its target". */
static void test_slow_step(void)
{
    sim_axis_t *im = &g_ax[INSPECT_AX_IMPACT];
    inspect_in_t in;
    printf("The step that sends the release takes 63 ms\n");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_release) && in_release(), "releasing");
    check(im->q_valid[0] && im->q_code[0] == C_MOVE && !g_seq.trace_on,
          "the step that ends the press sends the release move and analyses the trace");
#ifdef SEQ_LOG
    inspect_log_timing(g_now, 63000, 0); /* what inspect_task writes after such a step */
#endif
    g_now += 63; /* the axis layer has not run since the move was queued */
    read_in(&in);
    inspect_seq_step(&g_seq, &in, g_now);
    LOG_STEP(&in);
    check(in_release() && g_seq.st.error == INSPECT_ERR_NONE, "the next step waits until the axis has taken the move");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.error == INSPECT_ERR_NONE &&
              g_seq.st.res[0].status == INSPECT_RES_DONE && at_load(),
          "the cycle ends normally");

    printf("The axis layer never takes the release move\n");
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE && run(60000, in_release) && in_release(), "releasing");
    memset(im->q_valid, 0, sizeof(im->q_valid)); /* the command is lost */
    check(run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR && g_seq.st.error == INSPECT_ERR_COMMAND &&
              g_seq.st.err_axis == INSPECT_AX_IMPACT,
          "error 'axis command not taken', about Impact");
    check(impact_at(g_m.safe_impact), "Impact went back to safe");
    reset();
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
static bool fix_off(void) { return !g_seq.st.fix; }
static bool fix_changed(void)
{
    static bool was;
    const bool c = g_seq.st.fix != was;
    was = g_seq.st.fix;
    return c;
}

static inspect_err_t start_test(int point)
{
    inspect_in_t in;
    read_in(&in);
    const inspect_request_t rq = {.run = INSPECT_RUN_CYCLE, .point = (int8_t)point, .test = true};
    g_xa_moved_unsafe = false;
    g_impact_max = g_ax[INSPECT_AX_IMPACT].pos;
    return inspect_seq_start(&g_seq, &rq, &g_m, &g_r, &g_sc, &in, g_now);
}

static void test_test_point(void)
{
    printf("Test of one point (Main page)\n");
    const uint32_t cycles = g_seq.st.cycles;
    const uint32_t tact = g_seq.st.tact_ms;
    g_seq.st.res[0].status = INSPECT_RES_DONE; /* a result of point 1 from before */
    g_seq.st.res[0].peak_gf = 123.0f;
    check(start_test(1) == INSPECT_ERR_NONE && g_seq.st.test, "test of point 2 starts");
    check(run(60000, in_first_tare) && g_seq.st.fix && run(60000, fix_off) && g_seq.st.busy &&
              impact_at(g_m.safe_impact),
          "the watch is released only once Impact is back at safe");
    check(run(60000, NULL) && g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE, "it ends without an error");
    const inspect_result_t *r = &g_seq.st.res[1];
    check(r->status == INSPECT_RES_DONE && !r->no_contact && !r->limit_hit && fabs(r->contact_mm - 0.008) < 0.01,
          "point 2 measured, contact on Start");
    check(impact_at(g_m.safe_impact) && fabs(g_ax[0].pos - g_r.pt[1].pos[0]) < 1 &&
              fabs(g_ax[1].pos - g_r.pt[1].pos[1]) < 1 && !g_xa_moved_unsafe,
          "Impact back at safe, X and A stay on point 2");
    check(!g_seq.st.fix && !g_seq.st.clamp, "then the watch is released: fix off, clamp off");
    check(g_seq.st.res[0].status == INSPECT_RES_DONE && g_seq.st.res[0].peak_gf == 123.0f && g_seq.st.cycles == cycles,
          "point 1 keeps its result; a test is not counted");
    check(tact > 0 && g_seq.st.tact_ms == tact, "the tact time stays that of the last cycle");

    /* Start taught too deep: the limit is reached on the way to End */
    const inspect_press_t keep = g_r.pt[1].press;
    memset(g_r.pt[1].press.zone, 0, sizeof(g_r.pt[1].press.zone));
    g_r.pt[1].press.limit_gf = 90.0f; /* 0.15 mm into the button at 600 gf/mm */
    check(start_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && g_seq.st.state == INSPECT_ST_IDLE &&
              g_seq.st.error == INSPECT_ERR_NONE,
          "limit reached in a test: no error");
    check(r->limit_hit && r->verdict == INSPECT_V_NG && fabs(r->limit_mm - 0.15) < 0.03 && r->peak_gf >= 90.0f &&
              r->peak_gf < 105.0f,
          "the press stopped at the limit, about 0.15 mm past Start (NG)");
    check(g_impact_max < g_r.pt[1].pos[INSPECT_AX_IMPACT] + 0.2 * UPM, "Impact did not go on to End");
    check(r->zone_have == ((1u << 0) | (1u << 8)) && fabs(r->zone_gf[0] - 60) < 2 && fabs(r->zone_gf[8] - 60) < 2,
          "zones only where Impact came: 0.1 mm in and back (60 gf), not the others");
    check(impact_at(g_m.safe_impact) && !g_seq.st.fix && r->presses == 1, "backed off to safe, watch released, no second press");
    /* The same in a cycle, on the first point: NG, and the cycle goes on (user, 2026-12-07) */
    const inspect_press_t keep0 = g_r.pt[0].press;
    const inspect_press_t lim1 = g_r.pt[1].press;
    g_r.pt[1].press = keep;
    g_r.pt[0].press = lim1;
    const inspect_result_t *r0 = &g_seq.st.res[0];
    check(start(INSPECT_RUN_CYCLE, -1, false) == INSPECT_ERR_NONE && run(120000, NULL) && g_seq.st.done &&
              g_seq.st.state == INSPECT_ST_IDLE && g_seq.st.error == INSPECT_ERR_NONE,
          "the limit in a cycle: no error, the cycle ends");
    check(r0->limit_hit && r0->verdict == INSPECT_V_NG && r0->peak_gf < 105.0f && g_seq.st.verdict == INSPECT_V_NG,
          "the point stopped at the limit is NG, and so is the cycle");
    check(r->status == INSPECT_RES_DONE && !r->limit_hit && r->presses == 1,
          "the next point is still measured");
    check(impact_at(g_m.safe_impact) && !g_seq.st.fix, "the cycle ends as usual: Impact at safe, watch released");
    g_r.pt[0].press = keep0;
    g_r.pt[1].press = lim1;
    g_btn[1].k_gf_mm = 800000; /* jumps far above the limit within one step */
    check(start_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.state == INSPECT_ST_ERROR &&
              g_seq.st.error == INSPECT_ERR_OVERLOAD,
          "a test above 1.5 x the limit: error after all");
    check(g_seq.st.clamp && g_seq.st.fix, "a test that ends in an error keeps the watch held");
    reset();
    g_btn[1].k_gf_mm = 600;
    g_r.pt[1].press = keep;
    check(start_test(1) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.done && !r->limit_hit && !g_seq.st.clamp &&
              !g_seq.st.fix,
          "back to normal: a test on a watch held from before also releases it");
}

static void test_fixture(void)
{
    printf("Fixture: clamp, then fix; released the other way round\n");
    inspect_seq_hold(&g_seq, false, &g_m);
    idle(400);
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
    /* By hand (teaching with the watch held): the same order and waits */
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.clamp && !g_seq.st.fix, "hold by hand: clamp on at once");
    check(start(INSPECT_RUN_HOME, -1, false) == INSPECT_ERR_BUSY, "no run starts while the fixture switches");
    check(idle(190) && g_seq.st.clamp && !g_seq.st.fix, "fix still off 190 ms later");
    check(idle(20) && g_seq.st.clamp && g_seq.st.fix, "fix on 200 ms after clamp");
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.clamp && g_seq.st.fix, "held again: nothing switches");
    check(inspect_seq_hold(&g_seq, false, &g_m) && g_seq.st.clamp && !g_seq.st.fix, "release by hand: fix off first");
    check(idle(90) && g_seq.st.clamp && idle(20) && !g_seq.st.clamp, "clamp off 100 ms after fix");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL), "then runs start again");
    check(inspect_seq_hold(&g_seq, true, &g_m) && idle(400) && start(INSPECT_RUN_GOTO, 1, false) == INSPECT_ERR_NONE &&
              run(60000, NULL) && g_seq.st.done && g_seq.st.clamp && g_seq.st.fix,
          "held by hand, a go-to keeps the watch held");
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp && !g_seq.st.fix, "released again");

    /* Fix only (machine.use_clamp 0, user 2026-12-06): the clamp output never comes on */
    g_m.use_clamp = 0;
    (void)fix_changed();
    check(start(INSPECT_RUN_CYCLE, 0, false) == INSPECT_ERR_NONE, "without the clamp: cycle starts");
    const uint32_t t3 = g_now;
    check(run(5000, fix_changed) && g_seq.st.fix && !g_seq.st.clamp && g_now - t3 < 20, "fix comes on at once");
    const uint32_t t4 = g_now;
    check(run(5000, in_first_tare) && g_now - t4 >= 100 && g_now - t4 < 110 && !g_seq.st.clamp,
          "the cycle goes on fix_ms after that");
    check(run(60000, fix_changed) && !g_seq.st.fix && !g_seq.st.clamp && at_load(), "at the load position: fix off");
    const uint32_t t5 = g_now;
    check(run(5000, NULL) && g_seq.st.done && !g_seq.st.clamp && g_now - t5 >= 100 && g_now - t5 < 120,
          "then the cycle is done fix_ms later (no clamp to wait for)");
    check(inspect_seq_hold(&g_seq, true, &g_m) && g_seq.st.fix && !g_seq.st.clamp, "hold by hand: fix on at once");
    check(start(INSPECT_RUN_DRY, 0, false) == INSPECT_ERR_NONE && run(60000, NULL) && g_seq.st.fix && !g_seq.st.clamp,
          "nothing left switching: a run may start at once, the watch stays held");
    check(inspect_seq_hold(&g_seq, false, &g_m) && !g_seq.st.fix && !g_seq.st.clamp, "release by hand: fix off at once");
    g_m.use_clamp = 1;
    g_m.clamp_ms = g_m.fix_ms = 300;
}

static void test_hold_and_emergency(void)
{
    printf("Fixture and emergency stop\n");
    /* An error keeps the watch held (test_test_point); the last test released it at its end. */
    check(!g_seq.st.clamp && !g_seq.st.fix && inspect_seq_hold(&g_seq, true, &g_m) && idle(400) && g_seq.st.clamp &&
              g_seq.st.fix && inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp && !g_seq.st.fix,
          "held and released by hand");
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
    check(inspect_seq_hold(&g_seq, false, &g_m) && idle(400) && !g_seq.st.clamp, "released by hand when stopped");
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
#ifdef SEQ_LOG
    inspect_log_init();
#endif
    setup();
    test_recipe_edit();
    test_home();
    test_cycle_two();
    test_four_points();
    test_contact_offset();
    test_trace_click();
    test_zones();
    test_stop_force();
    test_xa_exact();
    test_slow_step();
    test_no_part();
    test_collision();
    test_overload();
    test_operator_stop();
    test_drive_fault();
    test_bus_and_force_loss();
    test_dry_and_goto();
    test_test_point();
    test_hold_and_emergency();
    test_fixture();
    test_not_homed();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
#ifdef SEQ_LOG
    if (getenv("SEQ_LOG_PRINT")) {
        inspect_log_print(0);
    }
#endif
    return g_fail ? 1 : 0;
}
